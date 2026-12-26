#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__EASYNAV_NAVIGATE_TO_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__EASYNAV_NAVIGATE_TO_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "easynav_system/GoalManagerClient.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace social_bt_nodes
{

class EasyNavNavigateTo : public BT::StatefulActionNode
{
public:
  EasyNavNavigateTo(
    const std::string & action_name,
    const BT::NodeConfig & conf);

  EasyNavNavigateTo() = delete;

  ~EasyNavNavigateTo() override;

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("x", "X coordinate in meters"),
      BT::InputPort<double>("y", "Y coordinate in meters"),
      BT::InputPort<double>("yaw", 0.0, "Yaw orientation in radians"),
      BT::InputPort<std::string>(
        "target_frame", "Target TF frame to navigate to (alternative to x,y,yaw)"),
      BT::InputPort<std::string>("frame_id", "World", "Frame ID for the goal pose"),
      BT::InputPort<double>("timeout", 300.0, "Timeout for navigation in seconds"),
      BT::OutputPort<std::string>("error_msg", "Error message if navigation fails")
    };
  }

private:
  geometry_msgs::msg::PoseStamped create_goal_pose_from_coordinates(
    double x, double y, double yaw, const std::string & frame_id);
  geometry_msgs::msg::PoseStamped create_goal_pose_from_tf(
    const std::string & target_frame, const std::string & frame_id);

  rclcpp::Node::SharedPtr node_;
  easynav::GoalManagerClient::SharedPtr gm_client_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Time start_time_;
  double timeout_ {300.0};
  std::string error_msg_;
  bool goal_sent_ {false};
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__EASYNAV_NAVIGATE_TO_HPP_
