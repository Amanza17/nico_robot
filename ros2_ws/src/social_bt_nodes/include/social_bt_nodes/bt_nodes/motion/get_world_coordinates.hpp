#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__GET_WORLD_COORDINATES_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__GET_WORLD_COORDINATES_HPP_

#include <mutex>
#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"

namespace social_bt_nodes
{

/// Address or kind of place -> coordinates. With GPS, the nearest one within walking distance goes first.
class GetWorldCoordinates : public BT::SyncActionNode
{
public:
  GetWorldCoordinates(const std::string & name, const BT::NodeConfig & conf);
  GetWorldCoordinates() = delete;
  ~GetWorldCoordinates() override = default;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("place", "Place name to get coordinates"),
      BT::InputPort<std::string>("city", "Soria", "City/context used to disambiguate the place"),
      BT::InputPort<double>("near", 1500.0, "Metres around /gps_location searched first; 0 disables it"),
      BT::OutputPort<std::string>("lat", "Goal latitude"),
      BT::OutputPort<std::string>("lon", "Goal longitude"),
      BT::OutputPort<std::string>("full_name", "Full location name"),

      BT::OutputPort<std::string>("error_msg", "Error message if the place cannot be resolved")
    };
  }

private:
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr gps_sub_;
  std::mutex gps_mutex_;
  std::optional<geometry_msgs::msg::Point> gps_;  // x = longitude, y = latitude
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__GET_WORLD_COORDINATES_HPP_
