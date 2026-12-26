#ifndef SOCIAL_BT_NODES__BT_NODES__INTERACTION__WAKEWORD_DETECTED_HPP_
#define SOCIAL_BT_NODES__BT_NODES__INTERACTION__WAKEWORD_DETECTED_HPP_

#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "speech_action_interfaces/msg/wakeword.hpp"

namespace social_bt_nodes
{

class WakewordDetected : public BT::SyncActionNode
{
public:
  WakewordDetected(const std::string & name, const BT::NodeConfig & conf);
  WakewordDetected() = delete;
  ~WakewordDetected() override = default;

  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("since_sec", 4.0, "Maximum age in seconds for a wakeword detection"),
      BT::InputPort<bool>("clear", true, "Clear the stored wakeword after checking it"),
      BT::OutputPort<std::string>("word", "Detected wakeword"),
      BT::OutputPort<std::string>("error_msg", "Error message if no recent wakeword is available")
    };
  }

private:
  void wakewordCallback(const speech_action_interfaces::msg::Wakeword::SharedPtr msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<speech_action_interfaces::msg::Wakeword>::SharedPtr wakeword_sub_;

  std::string last_word_;
  rclcpp::Time last_stamp_;
  bool has_wakeword_ = false;
};

}  // namespace social_bt_nodes

#endif  // SOCIAL_BT_NODES__BT_NODES__INTERACTION__WAKEWORD_DETECTED_HPP_
