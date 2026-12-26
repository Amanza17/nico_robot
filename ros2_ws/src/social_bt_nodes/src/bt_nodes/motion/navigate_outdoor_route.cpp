#include "social_bt_nodes/bt_nodes/motion/navigate_outdoor_route.hpp"

#include <chrono>

namespace social_bt_nodes
{

NavigateOutdoorRoute::NavigateOutdoorRoute(const std::string & name, const BT::NodeConfig & conf)
: BT::StatefulActionNode(name, conf)
{
  node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {
    throw BT::RuntimeError("NavigateOutdoorRoute: 'node' not found in blackboard");
  }
  std::string action_name;
  if (!getInput("action_name", action_name) || action_name.empty()) {
    action_name = "/navigate_outdoor_route";
  }
  goal_ = std::make_unique<PausableGoal<Action>>(node_, action_name, false);
}

BT::NodeStatus NavigateOutdoorRoute::fail(const std::string & error)
{
  const std::string message = "NavigateOutdoorRoute: " + error;
  setOutput("error_msg", message);
  RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus NavigateOutdoorRoute::onStart()
{
  setOutput("error_msg", std::string());
  Action::Goal goal;
  if (!getInput("route", goal.route) || goal.route.empty()) {
    return fail("missing required input 'route'");
  }
  double server_timeout = 2.0, timeout = 30.0;
  getInput("server_timeout", server_timeout);
  getInput("timeout", timeout);
  if (!goal_->wait_for_server(std::chrono::duration<double>(server_timeout))) {
    return fail("action server not available");
  }
  goal_->start(goal, timeout);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NavigateOutdoorRoute::onRunning()
{
  // Callbacks run in the executor that owns node_; spinning it here would throw.
  using Status = PausableGoal<Action>::Status;
  const auto status = goal_->poll();
  if (status == Status::RUNNING) {return BT::NodeStatus::RUNNING;}
  if (status == Status::REJECTED) {return fail("goal rejected by the route server");}
  if (status == Status::USER_CANCELED) {return fail("canceled by the user");}
  if (status == Status::TIMEOUT) {return fail("timeout exceeded");}
  const auto result = goal_->result();
  const std::string message = result ? result->message : "action failed";
  if (status != Status::SUCCEEDED || !result || !result->success) {return fail(message);}
  RCLCPP_INFO(node_->get_logger(), "NavigateOutdoorRoute: %s", message.c_str());
  return BT::NodeStatus::SUCCESS;
}

void NavigateOutdoorRoute::onHalted()
{
  goal_->stop();
}

}  // namespace social_bt_nodes
