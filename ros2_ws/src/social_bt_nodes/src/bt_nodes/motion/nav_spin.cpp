#include "social_bt_nodes/bt_nodes/motion/nav_spin.hpp"

#include <cmath>

namespace social_bt_nodes
{
NavSpin::NavSpin(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {throw BT::RuntimeError("NavSpin requires blackboard node");}
  goal_ = std::make_unique<PausableGoal<Spin>>(node_, "/spin");
}

BT::NodeStatus NavSpin::onStart()
{
  double angle = 0.8, timeout = 15.0;
  getInput("angle", angle);
  getInput("timeout", timeout);
  if (!std::isfinite(angle) || !goal_->wait_for_server(std::chrono::seconds(2))) {
    setOutput("error_msg", std::string("Nav2 spin not available"));
    return BT::NodeStatus::FAILURE;
  }
  Spin::Goal goal;
  goal.target_yaw = static_cast<float>(angle);
  goal.time_allowance = rclcpp::Duration::from_seconds(timeout);
  goal_->start(goal, timeout);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavSpin::onRunning()
{
  using Status = PausableGoal<Spin>::Status;
  const auto status = goal_->poll();
  if (status == Status::RUNNING) {return BT::NodeStatus::RUNNING;}
  if (status == Status::SUCCEEDED) {return BT::NodeStatus::SUCCESS;}
  setOutput("error_msg", std::string(
      status == Status::USER_CANCELED ? "Canceled by the user" : "Turn failed"));
  return BT::NodeStatus::FAILURE;
}
}  // namespace social_bt_nodes
