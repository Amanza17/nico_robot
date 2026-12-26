#include "social_bt_nodes/bt_nodes/perception/get_object_approach.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <map>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace social_bt_nodes
{
namespace
{
std::string canonical(std::string name)
{
  std::transform(name.begin(), name.end(), name.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  const std::map<std::string, std::string> names {
    {"banco", "bench"}, {"puerta", "door"}, {"silla", "chair"},
    {"el banco", "bench"}, {"la puerta", "door"}, {"la silla", "chair"}};
  auto found = names.find(name);
  return found == names.end() ? name : found->second;
}

bool free_footprint(const nav_msgs::msg::OccupancyGrid & grid, double x, double y, double radius)
{
  if (!(grid.info.resolution > 0) || grid.data.size() !=
    static_cast<size_t>(grid.info.width) * grid.info.height) {return false;}
  const double yaw = tf2::getYaw(grid.info.origin.orientation);
  const double dx = x - grid.info.origin.position.x, dy = y - grid.info.origin.position.y;
  const double gx = (std::cos(yaw)*dx + std::sin(yaw)*dy) / grid.info.resolution;
  const double gy = (-std::sin(yaw)*dx + std::cos(yaw)*dy) / grid.info.resolution;
  // Include the full cell diagonal so coarse cells cannot hide a footprint collision.
  const double cells = radius / grid.info.resolution + std::sqrt(2.0);
  for (int j = static_cast<int>(std::floor(gy-cells)); j <= std::ceil(gy+cells); ++j) {
    for (int i = static_cast<int>(std::floor(gx-cells)); i <= std::ceil(gx+cells); ++i) {
      if (std::hypot(i+0.5-gx, j+0.5-gy) > cells) {continue;}
      if (i < 0 || j < 0 || i >= static_cast<int>(grid.info.width) ||
        j >= static_cast<int>(grid.info.height)) {return false;}
      const auto cost = grid.data[j*grid.info.width+i];
      // The map is already inflated (99 = inscribed): demanding low cost over the whole footprint
      // would discard every place next to a table or a wall. Only real obstacles count here...
      if (cost < 0 || cost == 100) {return false;}
      // ...and the centre must keep some margin.
      if (i == static_cast<int>(std::floor(gx)) && j == static_cast<int>(std::floor(gy)) && cost >= 80) {
        return false;
      }
    }
  }
  return true;
}
}

GetObjectApproach::GetObjectApproach(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {throw BT::RuntimeError("GetObjectApproach requires blackboard node");}
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
  broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);
}

BT::PortsList GetObjectApproach::providedPorts()
{
  return {
    BT::InputPort<std::string>("target", "Detector class, usually from ResolveObject"),
    BT::InputPort<std::string>("detections_topic", "/detections_3d", "Metric Detection3DArray topic"),
    BT::InputPort<std::string>("costmap_topic", "/global_costmap/costmap", "OccupancyGrid costmap"),
    BT::InputPort<std::string>("frame_id", "World", "Navigation frame"),
    BT::InputPort<std::string>("base_frame", "base", "Robot frame"),
    BT::InputPort<double>("standoff", 0.8, "Clearance from object bounding circle (metres)"),
    BT::InputPort<double>("robot_radius", 0.4, "Conservative robot footprint radius"),
    BT::InputPort<double>("max_age", 1.0, "Maximum detection/costmap age (seconds)"),
    BT::InputPort<double>("min_score", 0.35, "Minimum detector confidence"),
    BT::InputPort<int>("confirmations", 3, "Frames that must agree on the position"),
    BT::InputPort<double>("max_range", 12.0, "Maximum object distance (metres)"),
    BT::InputPort<double>("timeout", 10.0, "Wait timeout, node clock (seconds)"),
    BT::OutputPort<double>("x"), BT::OutputPort<double>("y"), BT::OutputPort<double>("yaw"),
    BT::OutputPort<std::string>("object_frame"), BT::OutputPort<std::string>("error_msg")};
}

BT::NodeStatus GetObjectApproach::onStart()
{
  getInput("timeout", timeout_);
  if (!std::isfinite(timeout_) || timeout_ <= 0) {return BT::NodeStatus::FAILURE;}
  std::string target, detection_topic, costmap_topic;
  if (!getInput("target", target) || target.empty()) {
    setOutput("error_msg", "Missing target object"); return BT::NodeStatus::FAILURE;
  }
  getInput("detections_topic", detection_topic);
  getInput("costmap_topic", costmap_topic);
  {
    std::lock_guard<std::mutex> lock(observations_->mutex);
    observations_->detections.clear(); observations_->map.reset();
  }
  detections_sub_ = node_->create_subscription<vision_msgs::msg::Detection3DArray>(
    detection_topic, rclcpp::SensorDataQoS(), [data=observations_](vision_msgs::msg::Detection3DArray::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data->mutex);
      data->detections.push_back(msg);
      if (data->detections.size() > 5) {data->detections.pop_front();}
    });
  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(costmap_topic,
    rclcpp::QoS(1).transient_local().reliable(), [data=observations_](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data->mutex); data->map = msg;
    });
  started_ = node_->now();
  sightings_ = 0;
  last_stamp_ = 0;
  error_ = "Waiting for metric object detection and costmap";
  setOutput("error_msg", "");
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus GetObjectApproach::onRunning()
{
  if ((node_->now()-started_).seconds() > timeout_) {
    RCLCPP_ERROR(node_->get_logger(), "GetObjectApproach: %s", error_.c_str());
    setOutput("error_msg", error_); onHalted(); return BT::NodeStatus::FAILURE;
  }
  std::deque<vision_msgs::msg::Detection3DArray::SharedPtr> recent;
  nav_msgs::msg::OccupancyGrid::SharedPtr grid;
  {std::lock_guard<std::mutex> lock(observations_->mutex); recent = observations_->detections; grid = observations_->map;}
  if (recent.empty() || !grid) {return BT::NodeStatus::RUNNING;}
  std::string frame, base, target;
  double age, score, range, clearance, radius;
  getInput("frame_id", frame); getInput("base_frame", base); getInput("target", target);
  getInput("max_age", age); getInput("min_score", score); getInput("max_range", range);
  getInput("standoff", clearance); getInput("robot_radius", radius);
  if (!std::isfinite(age) || age <= 0 || !std::isfinite(score) || score < 0 || score > 1 ||
    !std::isfinite(range) || range <= 0 || !std::isfinite(clearance) || clearance <= 0 ||
    !std::isfinite(radius) || radius <= 0) {
    setOutput("error_msg", "Invalid approach parameters"); return BT::NodeStatus::FAILURE;
  }
  auto fresh = [this, age](const builtin_interfaces::msg::Time & stamp) {
    const rclcpp::Time time(stamp, node_->get_clock()->get_clock_type());
    const double elapsed = (node_->now()-time).seconds();
    return time.nanoseconds() != 0 && elapsed >= 0 && elapsed <= age;
  };
  if (grid->header.frame_id != frame || !fresh(grid->header.stamp)) {
    error_ = "Costmap frame mismatch or stale costmap"; return BT::NodeStatus::RUNNING;
  }
  geometry_msgs::msg::TransformStamped robot;
  try {robot = tf_->lookupTransform(frame, base, tf2::TimePointZero);}
  catch (const tf2::TransformException & ex) {error_ = ex.what(); return BT::NodeStatus::RUNNING;}
  if (!fresh(robot.header.stamp)) {error_ = "Stale robot TF"; return BT::NodeStatus::RUNNING;}
  // The newest detection may arrive a few milliseconds before the transform of that instant. If
  // both run at the rate of this tree that can happen in every tick, so use the last usable one.
  auto detections = recent.back();
  for (auto item = recent.rbegin(); item != recent.rend(); ++item) {
    const auto & header = (*item)->header;
    if (tf_->canTransform(frame, header.frame_id, tf2_ros::fromMsg(header.stamp))) {
      detections = *item;
      break;
    }
  }
  double best = std::numeric_limits<double>::infinity(), goal_x = 0, goal_y = 0, goal_yaw = 0;
  geometry_msgs::msg::PoseStamped chosen;
  bool seen = false;
  error_ = "Object not seen";
  for (const auto & detection : detections->detections) {
    bool matches = false;
    for (const auto & result : detection.results) {
      matches |= canonical(result.hypothesis.class_id) == canonical(target) &&
        std::isfinite(result.hypothesis.score) && result.hypothesis.score >= score;
    }
    if (!matches) {continue;}
    seen = true;
    auto header = detection.header.frame_id.empty() ? detections->header : detection.header;
    if (!fresh(header.stamp)) {error_ = "Object detection stale"; continue;}
    const auto & size = detection.bbox.size;
    if (!std::isfinite(size.x) || !std::isfinite(size.y) || !std::isfinite(size.z) ||
      size.x <= 0 || size.y <= 0 || size.z <= 0) {error_ = "Invalid metric object dimensions"; continue;}
    geometry_msgs::msg::PoseStamped object, transformed;
    object.header = header; object.pose = detection.bbox.center;
    const auto & p = object.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    auto & q = object.pose.orientation;
    const double norm = std::sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w);
    if (!std::isfinite(norm) || norm < 1e-6) {q.x=q.y=q.z=0; q.w=1;}
    else {q.x/=norm; q.y/=norm; q.z/=norm; q.w/=norm;}
    try {transformed = tf_->transform(object, frame);}
    catch (const tf2::TransformException & ex) {error_ = ex.what(); continue;}
    const auto & center = transformed.pose.position;
    const double dx = robot.transform.translation.x-center.x;
    const double dy = robot.transform.translation.y-center.y;
    const double distance = std::hypot(dx, dy);
    if (distance > range || distance < 1e-3) {continue;}
    tf2::Quaternion rotation; tf2::fromMsg(transformed.pose.orientation, rotation);
    tf2::Matrix3x3 matrix(rotation);
    const double hx = (std::abs(matrix[0][0])*size.x + std::abs(matrix[0][1])*size.y + std::abs(matrix[0][2])*size.z)/2;
    const double hy = (std::abs(matrix[1][0])*size.x + std::abs(matrix[1][1])*size.y + std::abs(matrix[1][2])*size.z)/2;
    const double offset = std::hypot(hx, hy)+clearance;
    for (const double delta : {0., -0.35, 0.35, -0.7, 0.7, -1.05, 1.05, -1.4, 1.4}) {
      const double bearing = std::atan2(dy, dx)+delta;
      const double x = center.x+offset*std::cos(bearing), y = center.y+offset*std::sin(bearing);
      if (!free_footprint(*grid, x, y, radius)) {continue;}
      const double cost = std::hypot(x-robot.transform.translation.x, y-robot.transform.translation.y);
      if (cost < best) {best=cost; goal_x=x; goal_y=y; goal_yaw=std::atan2(center.y-y, center.x-x); chosen=transformed;}
    }
  }
  if (!std::isfinite(best)) {
    if (!seen) {error_ = "Object not seen";}
    else if (error_ == "Object not seen") {error_ = "Object seen, but no free place next to it";}
    return BT::NodeStatus::RUNNING;
  }
  // One detector frame is not enough evidence to start walking somewhere.
  const int64_t stamp = rclcpp::Time(detections->header.stamp).nanoseconds();
  if (stamp == last_stamp_) {return BT::NodeStatus::RUNNING;}
  last_stamp_ = stamp;
  const double moved = std::hypot(
    chosen.pose.position.x-last_x_, chosen.pose.position.y-last_y_);
  sightings_ = sightings_ > 0 && moved < 0.75 ? sightings_+1 : 1;
  last_x_ = chosen.pose.position.x; last_y_ = chosen.pose.position.y;
  int confirmations = 3;
  getInput("confirmations", confirmations);
  if (sightings_ < confirmations) {error_ = "Object position not confirmed"; return BT::NodeStatus::RUNNING;}
  // Latched, so other nodes and RViz can keep using the frame while the robot approaches.
  geometry_msgs::msg::TransformStamped object_tf;
  object_tf.header = chosen.header; object_tf.child_frame_id = "nico_target_object";
  object_tf.transform.translation.x=chosen.pose.position.x;
  object_tf.transform.translation.y=chosen.pose.position.y;
  object_tf.transform.translation.z=chosen.pose.position.z;
  object_tf.transform.rotation=chosen.pose.orientation;
  broadcaster_->sendTransform(object_tf);
  RCLCPP_INFO(node_->get_logger(), "GetObjectApproach: %s at (%.2f, %.2f); approach (%.2f, %.2f), yaw %.2f in %s",
    target.c_str(), chosen.pose.position.x, chosen.pose.position.y, goal_x, goal_y, goal_yaw, frame.c_str());
  setOutput("x", goal_x); setOutput("y", goal_y); setOutput("yaw", goal_yaw);
  setOutput("object_frame", object_tf.child_frame_id); setOutput("error_msg", "");
  onHalted(); return BT::NodeStatus::SUCCESS;
}

void GetObjectApproach::onHalted()
{
  detections_sub_.reset(); map_sub_.reset();
}
}
