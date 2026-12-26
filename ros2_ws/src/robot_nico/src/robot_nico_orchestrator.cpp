// Copyright 2025 Your Name
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "robot_nico/robot_nico_orchestrator.hpp"
#include "behavior_architecture/behavior_config.hpp"
#include "behavior_architecture/behavior_runner.hpp"
#include "behavior_architecture/orchestrator_factory.hpp"
#include "robot_nico/bt_nodes/log_message_action.hpp"

namespace robot_nico
{

// Register this orchestrator with the factory
static behavior_architecture::OrchestratorRegistrar<RobotNicoOrchestrator> 
  robot_nico_registrar("robot_nico");

RobotNicoOrchestrator::RobotNicoOrchestrator(BT::Blackboard::Ptr blackboard)
: BaseOrchestrator("robot_nico_orchestrator", blackboard),
  state_(State::INIT)
{
  RCLCPP_INFO(get_logger(), "RobotNicoOrchestrator created");
  control_ = create_publisher<std_msgs::msg::String>("/nico/control", 10);
  mode_ = create_publisher<std_msgs::msg::String>("/nico/modo", rclcpp::QoS(1).transient_local());
  const auto object_frame = declare_parameter<std::string>("object_navigation_frame", "World");
  const auto object_base = declare_parameter<std::string>("object_base_frame", "base");
  const auto city = declare_parameter<std::string>("outdoor_city", "Fuenlabrada");
  std::string configured;
  if (!blackboard_->get("outdoor_city", configured)) {
    blackboard_->set("outdoor_city", city);
  }
  if (!blackboard_->get("object_navigation_frame", configured)) {
    blackboard_->set("object_navigation_frame", object_frame);
  }
  if (!blackboard_->get("object_base_frame", configured)) {
    blackboard_->set("object_base_frame", object_base);
  }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNicoOrchestrator::on_configure(const rclcpp_lifecycle::State & state)
{
  if (runners_.empty()) {
    auto registrar = [](BT::BehaviorTreeFactory & factory) {
      factory.registerNodeType<bt_nodes::LogMessageAction>("LogMessage");
    };

    // Prefer config from blackboard (set by mission_executor or main)
    std::vector<behavior_architecture::BehaviorConfig> behaviors;
    std::vector<std::string> plugins;
    std::string pkg_name = "robot_nico";

    if (!blackboard_->get("behaviors_config", behaviors) ||
      !blackboard_->get("plugin_libraries", plugins))
    {
      // Standalone fallback — hardcoded defaults
      behaviors = {
        {"idle_runner", "behaviors/dummy_idle.xml", "robot_nico", 50},
        {"guide_runner", "behaviors/dummy_guide.xml", "robot_nico", 50},
        {"recognise_runner", "behaviors/dummy_recognise.xml", "robot_nico", 50},
        {"search_runner", "behaviors/dummy_search.xml", "robot_nico", 50},
        {"cross_runner", "behaviors/dummy_cross.xml", "robot_nico", 50},
        {"debug_local_nav_runner", "behaviors/debug_local_navigation.xml", "robot_nico", 50},
      };
    } else {
      std::ignore = blackboard_->get("package_name", pkg_name);
    }

    for (auto & bc : behaviors) {
      auto runner = std::make_shared<behavior_architecture::BehaviorRunner>(
        blackboard_, bc.name, bc.behavior_file, plugins,
        bc.package_name.empty() ? pkg_name : bc.package_name,
        bc.control_period_ms, registrar);
      register_runner(bc.name, runner);
    }
  }
  return BaseOrchestrator::on_configure(state);
}

void RobotNicoOrchestrator::control_cycle()
{
  switch (state_) {
    case State::INIT:
      RCLCPP_INFO(get_logger(), "State: INIT");
      go_to_state(static_cast<int>(State::IDLE));
      break;

    case State::IDLE:
      if (check_behavior_finished()) {
        RCLCPP_INFO(get_logger(), "State 1 behavior finished with status: %s", 
          last_status_.c_str());
        if (last_status_ == "SUCCESS") {
          std::string action;

          if (blackboard_->get("action", action)) {
            RCLCPP_INFO(get_logger(), "Detected action: %s", action.c_str());

            if (action == "guiado") {
              go_to_state(static_cast<int>(State::GUIDE));
            } else if (action == "pseudo_guiado") {
              // The person drives with the ring; motion_gate keeps the obstacles away.
              std_msgs::msg::String order;
              order.data = "guided";
              control_->publish(order);
              go_to_state(static_cast<int>(State::INIT));
            } else if (action == "reposo") {
              greeting_ = "Vale, me quedo en reposo. Llámame cuando me necesites.";
              go_to_state(static_cast<int>(State::INIT));
            } else if (action == "reconocimiento" || action == "deteccion") {
              go_to_state(static_cast<int>(State::RECOGNISE));
            } else if (action == "busqueda") {
              go_to_state(static_cast<int>(State::SEARCH));
            } else if (action == "debug_local_nav" || action == "debug local nav") {
              go_to_state(static_cast<int>(State::DEBUG_LOCAL_NAV));
            } else {
              RCLCPP_WARN(get_logger(), "Unknown action: %s", action.c_str());
              greeting_ = "Eso no sé hacerlo. Puedo llevarte a un sitio, buscar un objeto, "
                "contarte lo que veo o dejar que me dirijas tú.";
              go_to_state(static_cast<int>(State::IDLE));
            }
          } else {
            RCLCPP_WARN(get_logger(), "No action extracted");
            go_to_state(static_cast<int>(State::IDLE));
          }

        } else {
          RCLCPP_INFO(get_logger(), "Nothing understood: waiting to be called again");
          greeting_ = "Si me necesitas, llámame.";
          go_to_state(static_cast<int>(State::IDLE));
        }
      }
      break;

    case State::GUIDE:
      if (check_behavior_finished()) {
        RCLCPP_INFO(get_logger(), "State 2 behavior finished with status: %s", 
          last_status_.c_str());
        if (last_status_ == "SUCCESS") {
          go_to_state(static_cast<int>(State::INIT));
        } else {
          // Repeating it forever would trap a person who cancelled or an impossible request.
          RCLCPP_WARN(get_logger(), "Behavior failed, returning to idle");
          go_to_state(static_cast<int>(State::INIT));
        }
      }
      break;
    case State::CROSS:
      if (check_behavior_finished()) {
        RCLCPP_INFO(get_logger(), "State 2 behavior finished with status: %s", 
          last_status_.c_str());
        if (last_status_ == "SUCCESS") {
          go_to_state(static_cast<int>(State::INIT));
        } else {
          // Repeating it forever would trap a person who cancelled or an impossible request.
          RCLCPP_WARN(get_logger(), "Behavior failed, returning to idle");
          go_to_state(static_cast<int>(State::INIT));
        }
      }
      break;

    case State::RECOGNISE:
      if (check_behavior_finished()) {
        RCLCPP_INFO(get_logger(), "State 2 behavior finished with status: %s", 
          last_status_.c_str());
        if (last_status_ == "SUCCESS") {
          go_to_state(static_cast<int>(State::INIT));
        } else {
          // Repeating it forever would trap a person who cancelled or an impossible request.
          RCLCPP_WARN(get_logger(), "Behavior failed, returning to idle");
          go_to_state(static_cast<int>(State::INIT));
        }
      }
      break;
    case State::SEARCH:
      if (check_behavior_finished()) {
        RCLCPP_INFO(get_logger(), "State 2 behavior finished with status: %s", 
          last_status_.c_str());
        if (last_status_ == "SUCCESS") {
          go_to_state(static_cast<int>(State::INIT));
        } else {
          // Repeating it forever would trap a person who cancelled or an impossible request.
          RCLCPP_WARN(get_logger(), "Behavior failed, returning to idle");
          go_to_state(static_cast<int>(State::INIT));
        }
      }
      break;
    case State::DEBUG_LOCAL_NAV:
      if (check_behavior_finished()) {
        RCLCPP_INFO(get_logger(), "Debug local nav behavior finished with status: %s",
          last_status_.c_str());
        go_to_state(static_cast<int>(State::INIT));
      }
      break;
    case State::STOP:
      RCLCPP_INFO_ONCE(get_logger(), "State: STOP - All behaviors completed");
      break;
  }
}

void RobotNicoOrchestrator::publish_mode(const std::string & mode)
{
  std_msgs::msg::String message;
  message.data = mode;
  mode_->publish(message);
}

void RobotNicoOrchestrator::take_over()
{
  // After the pseudo-guided mode the ring still had the control and the trip never began.
  std_msgs::msg::String order;
  order.data = "mission";
  control_->publish(order);
}

void RobotNicoOrchestrator::go_to_state(int state)
{
  state_ = static_cast<State>(state);

  switch (state_) {
    case State::INIT:
      RCLCPP_INFO(get_logger(), "Transitioning to INIT");
      deactivate_all_runners();
      break;

    case State::IDLE:
      RCLCPP_INFO(get_logger(), "Transitioning to IDLE");
      deactivate_all_runners();
      blackboard_->set("greeting", greeting_);
      greeting_.clear();
      publish_mode("escuchando");
      activate_runner("idle_runner"); //TODO cambiar por idle runner, esto eso solo de debug
      break;

    case State::GUIDE:
      RCLCPP_INFO(get_logger(), "Transitioning to GUIDE");
      deactivate_all_runners();
      publish_mode("guiado");
      take_over();
      activate_runner("guide_runner");
      break;
    case State::CROSS:
      RCLCPP_INFO(get_logger(), "Transitioning to CROSS");
      deactivate_all_runners();
      activate_runner("cross_runner");
      break;

    case State::RECOGNISE:
      RCLCPP_INFO(get_logger(), "Transitioning to RECOGNISE");
      deactivate_all_runners();
      publish_mode("deteccion");
      activate_runner("recognise_runner");
      break;

    case State::SEARCH:
      RCLCPP_INFO(get_logger(), "Transitioning to SEARCH");
      deactivate_all_runners();
      publish_mode("busqueda");
      take_over();
      activate_runner("search_runner");
      break;

    case State::DEBUG_LOCAL_NAV:
      RCLCPP_INFO(get_logger(), "Transitioning to DEBUG_LOCAL_NAV");
      deactivate_all_runners();
      activate_runner("debug_local_nav_runner");
      break;

    case State::STOP:
      RCLCPP_INFO(get_logger(), "Transitioning to STOP");
      deactivate_all_runners();
      break;
  }
}

}  // namespace robot_nico
