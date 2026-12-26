#ifndef SOCIAL_BT_NODES__GET_OBJECT_APPROACH_HPP_
#define SOCIAL_BT_NODES__GET_OBJECT_APPROACH_HPP_

#include <chrono>
#include <deque>
#include <mutex>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/static_transform_broadcaster.h"

namespace social_bt_nodes
{
class GetObjectApproach : public BT::StatefulActionNode
{
public:
  GetObjectApproach(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;
private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detections_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  struct Observations
  {
    std::mutex mutex;
    std::deque<vision_msgs::msg::Detection3DArray::SharedPtr> detections;
    nav_msgs::msg::OccupancyGrid::SharedPtr map;
  };
  std::shared_ptr<Observations> observations_ {std::make_shared<Observations>()};
  rclcpp::Time started_;  // node clock: simulated time in Isaac
  // Distinct frames in which the object appeared at the same place.
  int sightings_ {0};
  double last_x_ {0.0}, last_y_ {0.0};
  int64_t last_stamp_ {0};
  double timeout_ {10.0};
  std::string error_;
};
}
#endif
