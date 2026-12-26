#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__GET_ROUTE_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__GET_ROUTE_HPP_

#include <string>
#include <chrono>
#include <mutex>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"

namespace social_bt_nodes
{

class GetRoute : public BT::StatefulActionNode
{
public:
  GetRoute(const std::string & name, const BT::NodeConfig & conf);
  GetRoute() = delete;
  ~GetRoute() override = default;

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("lat", "destination latitude"),
      BT::InputPort<std::string>("lon", "destination longitude"),
      BT::InputPort<double>("gps_timeout", 10.0, "Seconds to wait for GPS"),
      BT::OutputPort<std::string>("coords", "route coords"),


      BT::OutputPort<std::string>("error_msg", "Error message if the place cannot be resolved")
    };
  }

private:
  BT::NodeStatus requestRoute(const geometry_msgs::msg::Point & origin);
  std::chrono::steady_clock::time_point gps_deadline_;
  std::mutex gps_mutex_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr gps_sub_;
  geometry_msgs::msg::Point last_gps_location_;
  bool has_gps_location_ = false;
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__GET_ROUTE_HPP_
