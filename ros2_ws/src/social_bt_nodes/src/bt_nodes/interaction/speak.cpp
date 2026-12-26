#include "social_bt_nodes/bt_nodes/interaction/speak.hpp"

namespace social_bt_nodes
{

Speak::Speak(
  const std::string & name,
  const BT::NodeConfig & conf)
: BT::StatefulActionNode(name, conf),
  waiting_for_speech_completion_(false)
{
  // Get ROS node from blackboard
  auto node_any = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_any) {
    throw BT::RuntimeError("Speak: 'node' not found in blackboard");
  }
  node_ = node_any;
}

BT::NodeStatus Speak::onStart()
{
  // Get input parameters
  if (!getInput("text", text_)) {
    RCLCPP_ERROR(node_->get_logger(), "Speak: missing required input 'text'");
    return BT::NodeStatus::FAILURE;
  }
  
  if (!getInput("service_name", service_name_)) {
    service_name_ = "/tts_service";
  }
  
  if (!getInput("timeout", timeout_ms_)) {
    timeout_ms_ = 5000;
  }
  
  repeated_ = false;
  return ask();
}

BT::NodeStatus Speak::ask()
{
  // Create service client if not already created or if service name changed
  if (!client_ || client_->get_service_name() != service_name_) {
    client_ = node_->create_client<simple_hri_interfaces::srv::Speech>(service_name_);
  }
  
  // Wait for service to be available
  if (!client_->wait_for_service(std::chrono::milliseconds(1000))) {
    RCLCPP_WARN(node_->get_logger(), 
      "Speak: Service '%s' not available yet", service_name_.c_str());
    return BT::NodeStatus::FAILURE;
  }
  
  // Prepare and send request
  auto request = std::make_shared<simple_hri_interfaces::srv::Speech::Request>();
  request->text = text_;
  
  RCLCPP_INFO(node_->get_logger(), "Speak: Speaking '%s'", text_.c_str());
  
  future_result_ = std::make_shared<
    rclcpp::Client<simple_hri_interfaces::srv::Speech>::FutureAndRequestId>(
    client_->async_send_request(request));
  
  waiting_for_speech_completion_ = false;
  speech_start_time_ = std::chrono::steady_clock::now();
  
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Speak::onRunning()
{
  // First, wait for service call to complete
  if (!waiting_for_speech_completion_) {
    if (!future_result_) {
      return BT::NodeStatus::FAILURE;
    }
    
    auto status = future_result_->wait_for(std::chrono::milliseconds(0));
    
    if (status == std::future_status::ready) {
      auto result = future_result_->get();
      
      if (!result->success) {
        RCLCPP_ERROR(node_->get_logger(), 
          "Speak: Speech failed: %s", result->debug.c_str());
        return BT::NodeStatus::FAILURE;
      }
      
      // Service call succeeded, now calculate speech duration
      // Estimate: ~150 words per minute for Spanish speech
      // Average word length: ~5 characters
      // So roughly 750 characters per minute, or 12.5 chars per second
      // Formula: duration (ms) = text_length * 80 (ms per character)
      // This gives approximately 12.5 chars/sec or 150 wpm
      int text_length = text_.length();
      int duration_ms = text_length * 80 + 500;  // +500ms for padding
      
      speech_duration_ = std::chrono::milliseconds(duration_ms);
      speech_start_time_ = std::chrono::steady_clock::now();
      waiting_for_speech_completion_ = true;
      
      RCLCPP_INFO(node_->get_logger(), 
        "Speak: TTS service responded, waiting %d ms for speech completion", 
        duration_ms);
    } else if (std::chrono::steady_clock::now() - speech_start_time_ >
      std::chrono::milliseconds(timeout_ms_ + 10000))
    {
      // The answer can get lost while everything starts, and a sentence may wait for the previous one (10 s).
      // A client that did not get connected never does: with the same one Nico stayed mute.
      future_result_.reset();
      client_.reset();
      if (!repeated_) {
        RCLCPP_WARN(node_->get_logger(), "Speak: no answer from the TTS service; connecting again");
        repeated_ = true;
        return ask();
      }
      // Whatever happened to it, Nico must go on: before, it stayed here for ever and stopped listening.
      RCLCPP_WARN(node_->get_logger(), "Speak: no answer from the TTS service; going on");
      return BT::NodeStatus::SUCCESS;
    }
    
    return BT::NodeStatus::RUNNING;
  }
  
  // Now wait for the calculated speech duration to elapse
  auto elapsed = std::chrono::steady_clock::now() - speech_start_time_;
  
  if (elapsed >= speech_duration_) {
    RCLCPP_INFO(node_->get_logger(), "Speak: Speech completed");
    return BT::NodeStatus::SUCCESS;
  }
  
  return BT::NodeStatus::RUNNING;
}

void Speak::onHalted()
{
  RCLCPP_WARN(node_->get_logger(), "Speak: Halted");
  future_result_.reset();
}

}  // namespace social_bt_nodes
