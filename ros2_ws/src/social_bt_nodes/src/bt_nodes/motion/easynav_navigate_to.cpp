#include "social_bt_nodes/bt_nodes/motion/easynav_navigate_to.hpp"

#include <chrono>
#include <stdexcept>

#include <nav_msgs/msg/goals.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace social_bt_nodes
{

EasyNavNavigateTo::EasyNavNavigateTo(
  const std::string & action_name,
  const BT::NodeConfig & conf)
: BT::StatefulActionNode(action_name, conf)
{
  auto node_any = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_any) {
    throw BT::RuntimeError("EasyNavNavigateTo: 'node' not found in blackboard");
  }
  node_ = node_any;

  gm_client_ = std::make_shared<easynav::GoalManagerClient>(node_);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

EasyNavNavigateTo::~EasyNavNavigateTo()
{
  if (goal_sent_ && gm_client_) {
    RCLCPP_INFO(node_->get_logger(), "EasyNavNavigateTo: canceling active goal on destruction");
    gm_client_->cancel();
  }
}

BT::NodeStatus EasyNavNavigateTo::onStart()
{
  error_msg_.clear();
  setOutput("error_msg", error_msg_);
  goal_sent_ = false;

  if (!getInput("timeout", timeout_)) {
    timeout_ = 300.0;
  }

  start_time_ = node_->now();

  geometry_msgs::msg::PoseStamped goal_pose;
  std::string target_frame;

  if (getInput("target_frame", target_frame) && !target_frame.empty()) {
    std::string frame_id;
    if (!getInput("frame_id", frame_id)) {
      frame_id = "World";
    }

    try {
      goal_pose = create_goal_pose_from_tf(target_frame, frame_id);
      RCLCPP_INFO(
        node_->get_logger(),
        "EasyNavNavigateTo: navigating to frame '%s' at [%.2f, %.2f, %.2f]",
        target_frame.c_str(),
        goal_pose.pose.position.x,
        goal_pose.pose.position.y,
        goal_pose.pose.position.z);
    } catch (const std::exception & e) {
      error_msg_ = std::string("Failed to get transform: ") + e.what();
      RCLCPP_ERROR(node_->get_logger(), "EasyNavNavigateTo: %s", error_msg_.c_str());
      setOutput("error_msg", error_msg_);
      return BT::NodeStatus::FAILURE;
    }
  } else {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    if (!getInput("x", x) || !getInput("y", y)) {
      error_msg_ = "Missing required inputs 'x' and 'y' or 'target_frame'";
      RCLCPP_ERROR(node_->get_logger(), "EasyNavNavigateTo: %s", error_msg_.c_str());
      setOutput("error_msg", error_msg_);
      return BT::NodeStatus::FAILURE;
    }

    getInput("yaw", yaw);

    std::string frame_id;
    if (!getInput("frame_id", frame_id)) {
      frame_id = "World";
    }

    goal_pose = create_goal_pose_from_coordinates(x, y, yaw, frame_id);
    RCLCPP_INFO(
      node_->get_logger(),
      "EasyNavNavigateTo: sending goal [%.2f, %.2f] yaw %.2f in frame '%s'",
      x, y, yaw, frame_id.c_str());
  }

  nav_msgs::msg::Goals goals;
  goals.header = goal_pose.header;
  goals.goals.push_back(goal_pose);

  gm_client_->send_goals(goals);
  goal_sent_ = true;

  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus EasyNavNavigateTo::onRunning()
{
  const auto elapsed = (node_->now() - start_time_).seconds();
  if (elapsed > timeout_) {
    error_msg_ = "Navigation timeout exceeded";
    RCLCPP_ERROR(node_->get_logger(), "EasyNavNavigateTo: %s", error_msg_.c_str());
    setOutput("error_msg", error_msg_);
    gm_client_->cancel();
    goal_sent_ = false;
    return BT::NodeStatus::FAILURE;
  }

  switch (gm_client_->get_state()) {
    case easynav::GoalManagerClient::State::NAVIGATION_FINISHED:
      RCLCPP_INFO(node_->get_logger(), "EasyNavNavigateTo: goal finished");
      gm_client_->reset();
      goal_sent_ = false;
      return BT::NodeStatus::SUCCESS;

    case easynav::GoalManagerClient::State::NAVIGATION_REJECTED:
      error_msg_ = "Goal rejected by EasyNav";
      break;

    case easynav::GoalManagerClient::State::NAVIGATION_FAILED:
      error_msg_ = gm_client_->get_result().status_message;
      if (error_msg_.empty()) {
        error_msg_ = "Navigation failed in EasyNav";
      }
      break;

    case easynav::GoalManagerClient::State::NAVIGATION_CANCELLED:
      error_msg_ = "Navigation cancelled by EasyNav";
      break;

    case easynav::GoalManagerClient::State::ERROR:
      error_msg_ = gm_client_->get_result().status_message;
      if (error_msg_.empty()) {
        error_msg_ = "EasyNav goal manager error";
      }
      break;

    case easynav::GoalManagerClient::State::ACCEPTED_AND_NAVIGATING: {
      const auto feedback = gm_client_->get_feedback();
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        2000,
        "EasyNavNavigateTo: navigating, remaining %.2f m",
        feedback.distance_to_goal);
      return BT::NodeStatus::RUNNING;
    }

    case easynav::GoalManagerClient::State::IDLE:
    case easynav::GoalManagerClient::State::SENT_GOAL:
    case easynav::GoalManagerClient::State::SENT_PREEMPT:
      return BT::NodeStatus::RUNNING;
  }

  RCLCPP_ERROR(node_->get_logger(), "EasyNavNavigateTo: %s", error_msg_.c_str());
  setOutput("error_msg", error_msg_);
  gm_client_->reset();
  goal_sent_ = false;
  return BT::NodeStatus::FAILURE;
}

void EasyNavNavigateTo::onHalted()
{
  RCLCPP_WARN(node_->get_logger(), "EasyNavNavigateTo: halted, canceling goal");

  if (goal_sent_ && gm_client_) {
    gm_client_->cancel();
    goal_sent_ = false;
  }
}

geometry_msgs::msg::PoseStamped EasyNavNavigateTo::create_goal_pose_from_coordinates(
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

geometry_msgs::msg::PoseStamped EasyNavNavigateTo::create_goal_pose_from_tf(
  const std::string & target_frame, const std::string & frame_id)
{
  geometry_msgs::msg::TransformStamped transform;

  try {
    if (!tf_buffer_->canTransform(
        frame_id, target_frame, tf2::TimePointZero, std::chrono::seconds(1)))
    {
      throw std::runtime_error("Transform not available within timeout");
    }

    transform = tf_buffer_->lookupTransform(frame_id, target_frame, tf2::TimePointZero);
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
