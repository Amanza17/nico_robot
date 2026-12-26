#include "social_bt_nodes/bt_nodes/motion/navigate_to.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace social_bt_nodes
{

NavigateTo::NavigateTo(
  const std::string & action_name,
  const BT::NodeConfig & conf)
: BT::StatefulActionNode(action_name, conf)
{
  // Get ROS node from blackboard
  auto node_any = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_any) {
    throw BT::RuntimeError("NavigateTo: 'node' not found in blackboard");
  }
  node_ = node_any;

  // Get action name from input port
  std::string nav_action_name;
  if (!getInput("action_name", nav_action_name)) {
    nav_action_name = "navigate_to_pose";
  }

  // Create action client
  goal_ = std::make_unique<PausableGoal<NavigateToPose>>(node_, nav_action_name);

  // Create TF buffer and listener for frame-based navigation
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

BT::NodeStatus NavigateTo::fail(const std::string & error)
{
  error_msg_ = error;
  RCLCPP_ERROR(node_->get_logger(), "NavigateTo: %s", error_msg_.c_str());
  setOutput("error_msg", error_msg_);
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus NavigateTo::onStart()
{
  // Reset state
  error_msg_ = "";

  // Get timeout
  if (!getInput("timeout", timeout_)) {
    timeout_ = 300.0;  // 5 minutes default
  }

  // Wait for action server
  if (!goal_->wait_for_server(std::chrono::seconds(5))) {
    error_msg_ = "Nav2 action server not available";
    RCLCPP_ERROR(node_->get_logger(), "NavigateTo: %s", error_msg_.c_str());
    setOutput("error_msg", error_msg_);
    return BT::NodeStatus::FAILURE;
  }

  // Create goal pose
  geometry_msgs::msg::PoseStamped goal_pose;
  std::string target_frame;
  
  // Check if using TF frame or coordinates
  if (getInput("target_frame", target_frame) && !target_frame.empty()) {
    // Navigate to TF frame
    std::string frame_id;
    if (!getInput("frame_id", frame_id)) {
      frame_id = "World";
    }

    try {
      goal_pose = create_goal_pose_from_tf(target_frame, frame_id);
      RCLCPP_INFO(node_->get_logger(), 
        "NavigateTo: Navigating to frame '%s' at [%.2f, %.2f, %.2f]",
        target_frame.c_str(),
        goal_pose.pose.position.x,
        goal_pose.pose.position.y,
        goal_pose.pose.position.z);
    } catch (const std::exception & e) {
      error_msg_ = std::string("Failed to get transform: ") + e.what();
      RCLCPP_ERROR(node_->get_logger(), "NavigateTo: %s", error_msg_.c_str());
      setOutput("error_msg", error_msg_);
      return BT::NodeStatus::FAILURE;
    }
  } else {
    // Navigate to coordinates
    double x, y, yaw;
    if (!getInput("x", x) || !getInput("y", y)) {
      error_msg_ = "Missing required inputs 'x' and 'y' or 'target_frame'";
      RCLCPP_ERROR(node_->get_logger(), "NavigateTo: %s", error_msg_.c_str());
      setOutput("error_msg", error_msg_);
      return BT::NodeStatus::FAILURE;
    }

    if (!getInput("yaw", yaw)) {
      yaw = 0.0;
    }

    std::string frame_id;
    if (!getInput("frame_id", frame_id)) {
      frame_id = "World";
    }

    goal_pose = create_goal_pose_from_coordinates(x, y, yaw, frame_id);
    RCLCPP_INFO(node_->get_logger(), 
      "NavigateTo: Navigating to [%.2f, %.2f] with yaw %.2f rad",
      x, y, yaw);
  }

  // Prepare and send goal
  auto goal_msg = NavigateToPose::Goal();
  goal_msg.pose = goal_pose;

  goal_->start(goal_msg, timeout_, [node = node_](NavigateToPose::Goal & goal) {
      goal.pose.header.stamp = node->now();
    });
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateTo::onRunning()
{
  using Status = PausableGoal<NavigateToPose>::Status;
  switch (goal_->poll()) {
    case Status::RUNNING:
      return BT::NodeStatus::RUNNING;
    case Status::SUCCEEDED:
      RCLCPP_INFO(node_->get_logger(), "NavigateTo: Successfully reached goal");
      return BT::NodeStatus::SUCCESS;
    case Status::REJECTED:
      return fail("Goal rejected by Nav2");
    case Status::USER_CANCELED:
      return fail("Canceled by the user");
    case Status::TIMEOUT:
      return fail("Navigation timeout exceeded");
    default:
      return fail("Goal aborted by Nav2");
  }
}

void NavigateTo::onHalted()
{
  RCLCPP_WARN(node_->get_logger(), "NavigateTo: Halted, canceling goal");
  goal_->stop();
}

geometry_msgs::msg::PoseStamped NavigateTo::create_goal_pose_from_coordinates(
  double x, double y, double yaw, const std::string & frame_id)
{
  geometry_msgs::msg::PoseStamped goal_pose;
  goal_pose.header.frame_id = frame_id;
  goal_pose.header.stamp = node_->now();
  
  goal_pose.pose.position.x = x;
  goal_pose.pose.position.y = y;
  goal_pose.pose.position.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  goal_pose.pose.orientation = tf2::toMsg(q);

  return goal_pose;
}

geometry_msgs::msg::PoseStamped NavigateTo::create_goal_pose_from_tf(
  const std::string & target_frame, const std::string & frame_id)
{
  geometry_msgs::msg::TransformStamped transform;
  
  try {
    // Wait for transform to be available
    if (!tf_buffer_->canTransform(frame_id, target_frame, tf2::TimePointZero, 
                                   std::chrono::seconds(1))) {
      throw std::runtime_error("Transform not available within timeout");
    }

    transform = tf_buffer_->lookupTransform(
      frame_id, target_frame, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    throw std::runtime_error(std::string("TF lookup failed: ") + ex.what());
  }

  geometry_msgs::msg::PoseStamped goal_pose;
  goal_pose.header = transform.header;
  goal_pose.pose.position.x = transform.transform.translation.x;
  goal_pose.pose.position.y = transform.transform.translation.y;
  goal_pose.pose.position.z = transform.transform.translation.z;
  goal_pose.pose.orientation = transform.transform.rotation;

  return goal_pose;
}

}  // namespace social_bt_nodes
