#include "social_bt_nodes/bt_nodes/crossing/crosswalk_nodes.hpp"

#include "behaviortree_cpp/contrib/json.hpp"

namespace social_bt_nodes
{
using std_msgs::msg::String;
using BT::NodeStatus;

// --- CrossingLink ---------------------------------------------------------------------------
std::shared_ptr<CrossingLink> CrossingLink::get(const BT::NodeConfig & config)
{
  static std::mutex mutex;
  static std::weak_ptr<CrossingLink> shared;
  auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node) {throw BT::RuntimeError("The crosswalk nodes require blackboard node");}
  std::lock_guard<std::mutex> lock(mutex);
  auto link = shared.lock();
  if (!link || link->node_ != node) {
    link = std::make_shared<CrossingLink>(node);
    shared = link;
  }
  return link;
}

CrossingLink::CrossingLink(const rclcpp::Node::SharedPtr & node)
: node_(node)
{
  decision_ = node->create_publisher<String>("/nico/crossing/decision", 10);
  // Only the last one: with a queue, what piled up at the start made every decision one second late.
  status_sub_ = node->create_subscription<String>(
    "/nico/crossing/status", 1, [this](String::ConstSharedPtr msg) {
      const auto data = nlohmann::json::parse(msg->data, nullptr, false);
      if (!data.is_object()) {return;}
      Facts facts;
      std::string phase;
      try {
        phase = data.value("phase", "");
        const auto f = data.value("facts", nlohmann::json::object());
        facts.sensors = f.value("sensors", facts.sensors);
        facts.blinking = f.value("blinking", facts.blinking);
        facts.green_new = f.value("green_new", facts.green_new);
        facts.green_for = f.value("green_for", facts.green_for);
        facts.clear_for = f.value("clear_for", facts.clear_for);
        facts.yielding = f.value("yielding", facts.yielding);
        facts.view_deg = f.value("view_deg", facts.view_deg);
        facts.sight_m = f.value("sight_m", facts.sight_m);
        facts.needed_m = f.value("needed_m", facts.needed_m);
        facts.light = f.value("light", facts.light);
        facts.green_rule = f.value("green_rule", facts.green_rule);
        facts.traffic = f.value("traffic", facts.traffic);
      } catch (const nlohmann::json::exception & error) {
        RCLCPP_ERROR_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 5000, "Bad crossing status: %s", error.what());
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      phase_ = phase;
      facts_ = facts;
      received_ = Clock::now();
    });
  event_sub_ = node->create_subscription<String>(
    "/nico/ring/event", 10, [this](String::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (msg->data == "confirm") {++confirms_;}
    });
}

std::string CrossingLink::phase() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return fresh() ? phase_ : "";
}

bool CrossingLink::active() const
{
  const auto now = phase();
  return now == "inspect" || now == "waiting" || now == "ready" || now == "crossing";
}

CrossingLink::Facts CrossingLink::facts() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return fresh() ? facts_ : Facts();
}

unsigned CrossingLink::confirms() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return confirms_;
}

void CrossingLink::decide(const std::string & order, const std::string & reason)
{
  String msg;
  msg.data = nlohmann::json({{"order", order}, {"reason", reason}}).dump();
  decision_->publish(msg);
}

// --- CrosswalkInterrupt ---------------------------------------------------------------------
CrosswalkInterrupt::CrosswalkInterrupt(const std::string & name, const BT::NodeConfig & config)
: BT::ControlNode(name, config), link_(CrossingLink::get(config)) {}

NodeStatus CrosswalkInterrupt::tick()
{
  if (childrenCount() != 2) {
    throw BT::RuntimeError("CrosswalkInterrupt needs two children: navigation and crosswalk mode");
  }
  setStatus(NodeStatus::RUNNING);
  // Paused, but still ticked: it has to withdraw its goal, send it again and notice a cancelled mission.
  const auto navigation = children_nodes_[0]->executeTick();
  if (BT::isStatusCompleted(navigation)) {
    interrupted_ = false;
    resetChildren();
    return navigation;
  }
  const bool active = link_->active();
  if (active != interrupted_) {
    RCLCPP_INFO(
      link_->logger(), active ? "Crossing detected: navigation -> crosswalk mode" :
      "Crossing finished: crosswalk mode -> navigation");
    interrupted_ = active;
    if (!active) {haltChild(1);}
  }
  // Any ending while still at the crossing means that everything must be compared again.
  if (active && BT::isStatusCompleted(children_nodes_[1]->executeTick())) {haltChild(1);}
  return NodeStatus::RUNNING;
}

void CrosswalkInterrupt::halt()
{
  interrupted_ = false;
  BT::ControlNode::halt();
}

// --- Measurements ---------------------------------------------------------------------------
ReadCrossing::ReadCrossing(const std::string & name, const BT::NodeConfig & config)
: BT::SyncActionNode(name, config), link_(CrossingLink::get(config)) {}

BT::PortsList ReadCrossing::providedPorts()
{
  return {
    BT::OutputPort<double>("sensors", "1 if camera, traffic and pose are up to date"),
    BT::OutputPort<std::string>("light", "none, unknown, red, green or conflict"),
    BT::OutputPort<double>("blinking", "1 if the green is blinking"),
    BT::OutputPort<double>("green_new", "1 if it was seen turning from red to green"),
    BT::OutputPort<double>("green_for", "Seconds of uninterrupted green"),
    BT::OutputPort<std::string>("green_rule", "Reason of the optional learnt-green rule, or empty"),
    BT::OutputPort<std::string>("traffic", "Vehicle that forbids crossing, or empty"),
    BT::OutputPort<double>("clear_for", "Seconds without such a vehicle"),
    BT::OutputPort<double>("yielding", "1 if a car was seen to brake and stop for us"),
    BT::OutputPort<double>("view_deg", "Degrees seen at each side"),
    BT::OutputPort<double>("sight_m", "Metres at which a car is detected"),
    BT::OutputPort<double>("needed_m", "Metres at which it should be, to finish crossing in time")};
}

NodeStatus ReadCrossing::tick()
{
  const auto f = link_->facts();
  setOutput("sensors", f.sensors);
  setOutput("light", f.light);
  setOutput("blinking", f.blinking);
  setOutput("green_new", f.green_new);
  setOutput("green_for", f.green_for);
  setOutput("green_rule", f.green_rule);
  setOutput("traffic", f.traffic);
  setOutput("clear_for", f.clear_for);
  setOutput("yielding", f.yielding);
  setOutput("view_deg", f.view_deg);
  setOutput("sight_m", f.sight_m);
  setOutput("needed_m", f.needed_m);
  return NodeStatus::SUCCESS;
}

// --- Actions --------------------------------------------------------------------------------
LookBothWays::LookBothWays(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), link_(CrossingLink::get(config)) {}

NodeStatus LookBothWays::onRunning()
{
  link_->decide("wait", "watching_traffic");
  return link_->phase() == "inspect" ? NodeStatus::RUNNING : NodeStatus::SUCCESS;
}

StayAtKerb::StayAtKerb(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), link_(CrossingLink::get(config)) {}

NodeStatus StayAtKerb::onRunning()
{
  std::string reason;
  if (!getInput("reason", reason) || reason.empty()) {reason = "watching_traffic";}
  link_->decide("wait", reason);
  return NodeStatus::RUNNING;
}

OfferToCross::OfferToCross(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), link_(CrossingLink::get(config)) {}

NodeStatus OfferToCross::onStart()
{
  offered_ = false;
  return onRunning();
}

NodeStatus OfferToCross::onRunning()
{
  link_->decide("offer");
  const auto now = std::chrono::steady_clock::now();
  if (link_->phase() != "ready") {
    offered_ = false;
  } else if (!offered_) {
    offered_ = true;
    since_ = now;
    confirms_ = link_->confirms();
  } else if (now - since_ < std::chrono::milliseconds(500)) {
    confirms_ = link_->confirms();  // that press answered something earlier
  } else if (link_->confirms() != confirms_) {
    return NodeStatus::SUCCESS;
  }
  return NodeStatus::RUNNING;
}

CrossTheRoad::CrossTheRoad(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config), link_(CrossingLink::get(config)) {}

NodeStatus CrossTheRoad::onStart()
{
  crossing_ = false;
  since_ = std::chrono::steady_clock::now();
  return onRunning();
}

NodeStatus CrossTheRoad::onRunning()
{
  const auto phase = link_->phase();
  if (phase == "crossing") {
    crossing_ = true;
    return NodeStatus::RUNNING;
  }
  if (crossing_) {return phase == "clear" ? NodeStatus::SUCCESS : NodeStatus::FAILURE;}
  if (std::chrono::steady_clock::now() - since_ > std::chrono::milliseconds(1500)) {
    return NodeStatus::FAILURE;  // vetoed: something changed as the person was pressing
  }
  link_->decide("go");
  return NodeStatus::RUNNING;
}

}  // namespace social_bt_nodes
