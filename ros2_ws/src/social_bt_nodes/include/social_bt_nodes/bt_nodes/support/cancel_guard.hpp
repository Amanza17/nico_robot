#ifndef SOCIAL_BT_NODES__BT_NODES__SUPPORT__CANCEL_GUARD_HPP_
#define SOCIAL_BT_NODES__BT_NODES__SUPPORT__CANCEL_GUARD_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/decorator_node.h"
#include "social_bt_nodes/bt_nodes/support/pausable_goal.hpp"

namespace social_bt_nodes
{
/// Halts its whole branch and fails when the person cancels the mission.
class CancelGuard : public BT::DecoratorNode
{
public:
  CancelGuard(const std::string & name, const BT::NodeConfig & config)
  : BT::DecoratorNode(name, config)
  {
    auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    if (!node) {throw BT::RuntimeError("CancelGuard requires blackboard node");}
    owner_ = std::make_unique<MotionOwner>(node);
  }
  static BT::PortsList providedPorts() {return {};}

private:
  BT::NodeStatus tick() override
  {
    if (status() == BT::NodeStatus::IDLE) {cancels_ = owner_->cancels();}
    setStatus(BT::NodeStatus::RUNNING);
    if (owner_->cancels() != cancels_) {
      resetChild();
      return BT::NodeStatus::FAILURE;
    }
    const auto result = child_node_->executeTick();
    if (BT::isStatusCompleted(result)) {resetChild();}
    return result;
  }
  std::unique_ptr<MotionOwner> owner_;
  unsigned cancels_ {0};
};
}  // namespace social_bt_nodes
#endif  // SOCIAL_BT_NODES__BT_NODES__SUPPORT__CANCEL_GUARD_HPP_
