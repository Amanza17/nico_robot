#ifndef SOCIAL_BT_NODES__BT_NODES__CROSSING__CROSSWALK_NODES_HPP_
#define SOCIAL_BT_NODES__BT_NODES__CROSSING__CROSSWALK_NODES_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_cpp/control_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace social_bt_nodes
{

/// Connection with crossing_supervisor.py, shared by all the crosswalk nodes of a tree.
/// The supervisor stops the robot and measures; the tree compares and answers wait, offer or go.
class CrossingLink
{
public:
  struct Facts
  {
    double sensors {0}, blinking {0}, green_new {0}, green_for {0}, clear_for {0}, yielding {0};
    double view_deg {0}, sight_m {0}, needed_m {1e9};
    std::string light {"unknown"}, green_rule, traffic;
  };

  static std::shared_ptr<CrossingLink> get(const BT::NodeConfig & config);
  explicit CrossingLink(const rclcpp::Node::SharedPtr & node);

  /// Current phase, or "" if the supervisor is not running.
  std::string phase() const;
  /// Stopped at a crossing or walking on it.
  bool active() const;
  Facts facts() const;
  /// How many times the person has pressed the confirmation button.
  unsigned confirms() const;
  void decide(const std::string & order, const std::string & reason = "");
  rclcpp::Logger logger() const {return node_->get_logger();}

private:
  using Clock = std::chrono::steady_clock;
  bool fresh() const {return Clock::now() - received_ < std::chrono::seconds(2);}

  rclcpp::Node::SharedPtr node_;
  mutable std::mutex mutex_;  // callbacks may run in another executor thread
  std::string phase_;
  Facts facts_;
  Clock::time_point received_ {};
  unsigned confirms_ {0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr decision_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub_, event_sub_;
};

/// Two children: the navigation and the crosswalk mode. When a crossing is detected the crosswalk mode takes over
/// until the other side; then the navigation goes on where it was. Meanwhile the navigation is paused (motion_gate
/// holds the robot) but not halted, because that would throw its route and maps away.
class CrosswalkInterrupt : public BT::ControlNode
{
public:
  CrosswalkInterrupt(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts() {return {};}
  void halt() override;

private:
  BT::NodeStatus tick() override;
  std::shared_ptr<CrossingLink> link_;
  bool interrupted_ {false};
};

/// Writes the measurements of the supervisor in the blackboard, to be compared by the tree.
class ReadCrossing : public BT::SyncActionNode
{
public:
  ReadCrossing(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts();

private:
  BT::NodeStatus tick() override;
  std::shared_ptr<CrossingLink> link_;
};

/// RUNNING while the robot looks at both sides.
class LookBothWays : public BT::StatefulActionNode
{
public:
  LookBothWays(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  std::shared_ptr<CrossingLink> link_;
};

/// Always RUNNING: it keeps the robot at the kerb and says why, until the comparison before it changes.
class StayAtKerb : public BT::StatefulActionNode
{
public:
  StayAtKerb(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("reason", "Key of SPEECH in crossing_supervisor.py")};
  }
  BT::NodeStatus onStart() override {return onRunning();}
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  std::shared_ptr<CrossingLink> link_;
};

/// Offers to cross. SUCCESS when the person confirms after having heard the offer.
class OfferToCross : public BT::StatefulActionNode
{
public:
  OfferToCross(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  std::shared_ptr<CrossingLink> link_;
  bool offered_ {false};
  std::chrono::steady_clock::time_point since_;
  unsigned confirms_ {0};
};

/// Lets the route go on across the road. FAILURE if the supervisor stops it before stepping on the road.
class CrossTheRoad : public BT::StatefulActionNode
{
public:
  CrossTheRoad(const std::string & name, const BT::NodeConfig & config);
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override {}

private:
  std::shared_ptr<CrossingLink> link_;
  bool crossing_ {false};
  std::chrono::steady_clock::time_point since_;
};

}  // namespace social_bt_nodes
#endif  // SOCIAL_BT_NODES__BT_NODES__CROSSING__CROSSWALK_NODES_HPP_
