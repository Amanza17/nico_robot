#ifndef SOCIAL_BT_NODES__BT_NODES__MOTION__NAV_SPIN_HPP_
#define SOCIAL_BT_NODES__BT_NODES__MOTION__NAV_SPIN_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "nav2_msgs/action/spin.hpp"
#include "social_bt_nodes/bt_nodes/support/pausable_goal.hpp"

namespace social_bt_nodes
{
/// Turn in place by a relative angle with the Nav2 spin behaviour.
class NavSpin : public BT::StatefulActionNode
{
public:
  using Spin = nav2_msgs::action::Spin;
  NavSpin(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("angle", 0.8, "Relative angle in radians"),
      BT::InputPort<double>("timeout", 15.0, "Seconds allowed while moving"),
      BT::OutputPort<std::string>("error_msg")};
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {goal_->stop();}

private:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<PausableGoal<Spin>> goal_;
};
}  // namespace social_bt_nodes
#endif  // SOCIAL_BT_NODES__BT_NODES__MOTION__NAV_SPIN_HPP_
