#include "social_bt_nodes/bt_nodes/interaction/extract.hpp"

#include <nlohmann/json.hpp>

namespace social_bt_nodes
{

Extract::Extract(
  const std::string & name,
  const BT::NodeConfig & conf)
: BT::StatefulActionNode(name, conf)
{
  // Get ROS node from blackboard
  auto node_any = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_any) {
    throw BT::RuntimeError("Extract: 'node' not found in blackboard");
  }
  node_ = node_any;
}

BT::NodeStatus Extract::onStart()
{
  // Get input parameters
  if (!getInput("interest", interest_)) {
    RCLCPP_ERROR(node_->get_logger(), "Extract: missing required input 'interest'");
    return BT::NodeStatus::FAILURE;
  }
  
  if (!getInput("text", text_)) {
    RCLCPP_ERROR(node_->get_logger(), "Extract: missing required input 'text'");
    return BT::NodeStatus::FAILURE;
  }
  
  if (!getInput("service_name", service_name_)) {
    service_name_ = "/extract_service";
  }
  
  if (!getInput("timeout", timeout_ms_)) {
    timeout_ms_ = 10000;
  }
  
  // Create service client if not already created or if service name changed
  if (!client_ || client_->get_service_name() != service_name_) {
    client_ = node_->create_client<simple_hri_interfaces::srv::Extract>(service_name_);
  }
  
  // Wait for service to be available
  if (!client_->wait_for_service(std::chrono::milliseconds(1000))) {
    RCLCPP_WARN(node_->get_logger(), 
      "Extract: Service '%s' not available yet", service_name_.c_str());
    return BT::NodeStatus::FAILURE;
  }
  
  // Prepare and send request
  auto request = std::make_shared<simple_hri_interfaces::srv::Extract::Request>();
  request->interest = interest_;
  request->text = text_;
  
  RCLCPP_INFO(node_->get_logger(), 
    "Extract: Extracting '%s' from text", interest_.c_str());
  
  future_result_ = std::make_shared<
    rclcpp::Client<simple_hri_interfaces::srv::Extract>::FutureAndRequestId>(
    client_->async_send_request(request));
  request_started_ = std::chrono::steady_clock::now();
  
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus Extract::onRunning()
{
  // Check if service call is complete
  if (!future_result_) {
    return BT::NodeStatus::FAILURE;
  }

  const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - request_started_).count();
  if (timeout_ms_ > 0 && elapsed >= timeout_ms_) {
    RCLCPP_ERROR(
      node_->get_logger(), "Extract: request timed out after %d ms", timeout_ms_);
    future_result_.reset();
    client_.reset();  // maybe it never got connected
    return BT::NodeStatus::FAILURE;
  }
  
  auto status = future_result_->wait_for(std::chrono::milliseconds(0));
  
  if (status == std::future_status::ready) {
    auto result = future_result_->get();
    
    std::string extracted_info = result->result;
    RCLCPP_INFO(node_->get_logger(), 
      "Extract: Extracted info: '%s'", extracted_info.c_str());

    if (extracted_info.rfind("ERROR_", 0) == 0) {
      RCLCPP_ERROR(node_->get_logger(), "Extract: service returned an error: %s", extracted_info.c_str());
      future_result_.reset();
      return BT::NodeStatus::FAILURE;
    }

    // Keep the legacy output and additionally unpack joint JSON responses when
    // the corresponding optional ports are present in the XML node.
    if (config().output_ports.find("extracted_info") != config().output_ports.end()) {
      setOutput("extracted_info", extracted_info);
    }

    if (config().output_ports.find("question") != config().output_ports.end()) {
      setOutput("question", std::string());
    }

    try {
      const auto data = nlohmann::json::parse(extracted_info);
      const auto set_json_output = [&](const char * port, const char * key) {
        if (config().output_ports.find(port) == config().output_ports.end()) {
          return;
        }
        if (data.contains(key) && data[key].is_string()) {
          setOutput(port, data[key].get<std::string>());
        }
      };

      set_json_output("action", "action");
      set_json_output("place", "place");
      set_json_output("mode", "environment");
      set_json_output("question", "question");
    } catch (const nlohmann::json::exception &) {
      // Plain-text responses remain valid for existing single-field BTs.
    }

    future_result_.reset();
    
    return BT::NodeStatus::SUCCESS;
  }
  
  return BT::NodeStatus::RUNNING;
}

void Extract::onHalted()
{
  RCLCPP_WARN(node_->get_logger(), "Extract: Halted");
  future_result_.reset();
}

}  // namespace social_bt_nodes
