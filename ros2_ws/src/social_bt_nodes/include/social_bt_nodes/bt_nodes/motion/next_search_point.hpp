#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__NEXT_SEARCH_POINT_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__NEXT_SEARCH_POINT_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "behaviortree_cpp/action_node.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace social_bt_nodes
{
using Point2 = std::pair<double, double>;

/// Next best view: reachable free point that reveals most unseen area per metre walked.
/// Returns false when nothing new can be seen. Exposed for testing.
bool next_viewpoint(
  const nav_msgs::msg::OccupancyGrid & grid, const Point2 & robot,
  const std::vector<Point2> & visited, double view_range, double max_distance, Point2 & result);

/// Chooses where to look next, indoors or outdoors, from the current costmap.
class NextSearchPoint : public BT::StatefulActionNode
{
public:
  NextSearchPoint(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("costmap_topic", "/global_costmap/costmap", "OccupancyGrid"),
      BT::InputPort<std::string>("base_frame", "base", "Robot frame"),
      BT::InputPort<double>("view_range", 5.0, "Metres at which objects are recognised"),
      BT::InputPort<double>("max_distance", 15.0, "Maximum walking distance in metres"),
      BT::BidirectionalPort<std::string>("visited", "Viewpoints already used: x,y;x,y"),
      BT::OutputPort<double>("x"), BT::OutputPort<double>("y"), BT::OutputPort<double>("yaw"),
      BT::OutputPort<std::string>("frame_id"), BT::OutputPort<std::string>("error_msg")};
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {subscription_.reset();}

private:
  struct Data {std::mutex mutex; nav_msgs::msg::OccupancyGrid::SharedPtr map;};
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;
  std::shared_ptr<Data> data_ {std::make_shared<Data>()};
  rclcpp::Time started_;  // node clock: simulated time in Isaac
};
}  // namespace social_bt_nodes
#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__NEXT_SEARCH_POINT_HPP_
