#include "social_bt_nodes/bt_nodes/interaction/wakeword_detected.hpp"

namespace social_bt_nodes
{

WakewordDetected::WakewordDetected(const std::string & name, const BT::NodeConfig & conf)
: BT::SyncActionNode(name, conf)
{
  auto node_any = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_any) {
    throw BT::RuntimeError("WakewordDetected: 'node' not found in blackboard");
  }
  node_ = node_any;

  wakeword_sub_ = node_->create_subscription<speech_action_interfaces::msg::Wakeword>(
    "/speech_detect/wakeword",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&WakewordDetected::wakewordCallback, this, std::placeholders::_1));
}

void WakewordDetected::wakewordCallback(
  const speech_action_interfaces::msg::Wakeword::SharedPtr msg)
{
  last_word_ = msg->word;
  last_stamp_ = msg->stamp;
  has_wakeword_ = true;

  RCLCPP_INFO(node_->get_logger(), "WakewordDetected: detected '%s'", last_word_.c_str());
}

BT::NodeStatus WakewordDetected::tick()
{
  double since_sec = 4.0;
  bool clear = true;
  std::ignore = getInput("since_sec", since_sec);
  std::ignore = getInput("clear", clear);

  if (!has_wakeword_ || last_word_.empty()) {
    setOutput("error_msg", "WakewordDetected: no wakeword received");
    return BT::NodeStatus::FAILURE;
  }

  const auto word = last_word_;
  const auto stamp = last_stamp_;

  if (clear) {
    last_word_.clear();
    has_wakeword_ = false;
  }

  const double age = (node_->now() - stamp).seconds();
  if (age > since_sec) {
    setOutput("error_msg", "WakewordDetected: wakeword is too old");
    return BT::NodeStatus::FAILURE;
  }

  setOutput("word", word);
  setOutput("error_msg", "");
  return BT::NodeStatus::SUCCESS;
}

}  // namespace social_bt_nodes
