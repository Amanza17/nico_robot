#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__NAVIGATE_OUTDOOR_ROUTE_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__NAVIGATE_OUTDOOR_ROUTE_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "outdoor_navigation_interfaces/action/navigate_outdoor_route.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "social_bt_nodes/bt_nodes/support/pausable_goal.hpp"

namespace social_bt_nodes
{

class NavigateOutdoorRoute : public BT::StatefulActionNode
{
public:
  using Action = outdoor_navigation_interfaces::action::NavigateOutdoorRoute;

  NavigateOutdoorRoute(const std::string & name, const BT::NodeConfig & conf);
  NavigateOutdoorRoute() = delete;

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("route", "Raw route coordinates string"),
      BT::InputPort<std::string>("action_name", "/navigate_outdoor_route", "ROS action name"),
      BT::InputPort<double>("server_timeout", 2.0, "Seconds to wait for action server"),
      BT::InputPort<double>("timeout", 30.0, "Action execution timeout in seconds"),
      BT::OutputPort<std::string>("error_msg", "Error message if the action fails")
    };
  }

private:
  BT::NodeStatus fail(const std::string & error);

  rclcpp::Node::SharedPtr node_;
  // The route server itself pauses and resumes, so its goal must stay active.
  std::unique_ptr<PausableGoal<Action>> goal_;
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__NAVIGATE_OUTDOOR_ROUTE_HPP_
