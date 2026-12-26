#include "social_bt_nodes/bt_nodes/motion/next_search_point.hpp"

#include <cmath>
#include <queue>
#include <sstream>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace social_bt_nodes
{
bool next_viewpoint(
  const nav_msgs::msg::OccupancyGrid & grid, const Point2 & robot,
  const std::vector<Point2> & visited, double view_range, double max_distance, Point2 & result)
{
  const int width = grid.info.width, height = grid.info.height;
  const double cell = grid.info.resolution;
  if (!(cell > 0) || grid.data.size() != static_cast<size_t>(width)*height) {return false;}
  const double angle = tf2::getYaw(grid.info.origin.orientation);
  const double c = std::cos(angle), s = std::sin(angle);
  const double ox = grid.info.origin.position.x, oy = grid.info.origin.position.y;
  const auto to_cell = [&](const Point2 & point) {
      const double dx = point.first-ox, dy = point.second-oy;
      return std::pair<int, int>(
        std::floor((c*dx + s*dy)/cell), std::floor((-s*dx + c*dy)/cell));
    };
  const auto inside = [&](int i, int j) {return i >= 0 && j >= 0 && i < width && j < height;};
  const auto [start_x, start_y] = to_cell(robot);
  if (!inside(start_x, start_y)) {return false;}

  // Visits every cell visible from (i, j): 72 rays that end at walls or unknown space.
  const auto look = [&](int i, int j, auto && visit) {
      const int steps = view_range/cell;
      for (int ray = 0; ray < 72; ++ray) {
        const double dx = std::cos(ray*M_PI/36), dy = std::sin(ray*M_PI/36);
        for (int step = 0; step <= steps; ++step) {
          const int a = i+std::lround(dx*step), b = j+std::lround(dy*step);
          if (!inside(a, b) || grid.data[b*width+a] < 0 || grid.data[b*width+a] >= 99) {break;}
          visit(b*width+a);
        }
      }
    };
  std::vector<char> seen(grid.data.size(), 0);
  for (const auto & point : visited) {
    const auto [i, j] = to_cell(point);
    if (inside(i, j)) {look(i, j, [&](int index) {seen[index] = 1;});}
  }

  // Breadth-first search over known free cells: walking distance and connectivity in one pass.
  std::vector<float> distance(grid.data.size(), -1.0f);
  std::vector<int> counted(grid.data.size(), -1);
  std::queue<int> pending;
  pending.push(start_y*width+start_x);
  distance[start_y*width+start_x] = 0.0f;
  const int lattice = std::max(1, static_cast<int>(std::lround(0.75/cell)));
  double best = 0.0;
  while (!pending.empty()) {
    const int index = pending.front();
    pending.pop();
    const int i = index % width, j = index/width;
    // Candidates keep out of inflated areas, where turning around may be impossible.
    if (distance[index] >= 1.0 && grid.data[index] < 5 && i % lattice == 0 && j % lattice == 0) {
      int fresh = 0;
      look(i, j, [&](int k) {
          if (!seen[k] && counted[k] != index) {counted[k] = index; ++fresh;}
        });
      // Looking around takes as long as walking about 12 m, so prefer few, good stops.
      const double score = fresh*cell*cell/(distance[index]+12.0);
      if (fresh*cell*cell > 3.0 && score > best) {
        best = score;
        const double lx = (i+0.5)*cell, ly = (j+0.5)*cell;
        result = {ox + c*lx - s*ly, oy + s*lx + c*ly};
      }
    }
    if (distance[index] >= max_distance) {continue;}
    const int neighbours[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto & step : neighbours) {
      const int a = i+step[0], b = j+step[1];
      if (!inside(a, b)) {continue;}
      const int next = b*width+a;
      // The robot may stand in an inflated cell; allow leaving it within 0.6 m.
      const int limit = distance[index] < 0.6 ? 99 : 90;
      if (distance[next] >= 0 || grid.data[next] < 0 || grid.data[next] >= limit) {continue;}
      distance[next] = distance[index]+cell;
      pending.push(next);
    }
  }
  return best > 0.0;
}

NextSearchPoint::NextSearchPoint(const std::string & name, const BT::NodeConfig & config)
: BT::StatefulActionNode(name, config)
{
  node_ = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  if (!node_) {throw BT::RuntimeError("NextSearchPoint requires blackboard node");}
  tf_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
}

BT::NodeStatus NextSearchPoint::onStart()
{
  std::string topic;
  getInput("costmap_topic", topic);
  {
    std::lock_guard<std::mutex> lock(data_->mutex);
    data_->map.reset();
  }
  subscription_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    topic, rclcpp::QoS(1).transient_local().reliable(),
    [data = data_](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(data->mutex);
      data->map = msg;
    });
  started_ = node_->now();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NextSearchPoint::onRunning()
{
  const auto fail = [this](const std::string & error) {
      setOutput("error_msg", error);
      RCLCPP_WARN(node_->get_logger(), "NextSearchPoint: %s", error.c_str());
      subscription_.reset();
      return BT::NodeStatus::FAILURE;
    };
  nav_msgs::msg::OccupancyGrid::SharedPtr grid;
  {
    std::lock_guard<std::mutex> lock(data_->mutex);
    grid = data_->map;
  }
  std::string base, text;
  getInput("base_frame", base);
  const bool late = (node_->now()-started_).seconds() > 5.0;
  if (!grid) {return late ? fail("no costmap") : BT::NodeStatus::RUNNING;}
  geometry_msgs::msg::TransformStamped robot;
  try {
    robot = tf_->lookupTransform(grid->header.frame_id, base, tf2::TimePointZero);
  } catch (const tf2::TransformException & error) {
    return late ? fail(error.what()) : BT::NodeStatus::RUNNING;
  }
  const Point2 here {robot.transform.translation.x, robot.transform.translation.y};
  std::vector<Point2> visited;
  getInput("visited", text);
  std::istringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ';')) {
    const auto comma = item.find(',');
    if (comma == std::string::npos) {continue;}
    visited.emplace_back(std::stod(item.substr(0, comma)), std::stod(item.substr(comma+1)));
  }
  const auto remember = [&text](const Point2 & point) {
      text += (text.empty() ? "" : ";") + std::to_string(point.first) + "," +
        std::to_string(point.second);
    };
  if (visited.empty()) {visited.push_back(here); remember(here);}
  double view_range = 5.0, max_distance = 15.0;
  getInput("view_range", view_range);
  getInput("max_distance", max_distance);
  Point2 next;
  if (!next_viewpoint(*grid, here, visited, view_range, max_distance, next)) {
    return fail("no unexplored reachable place");
  }
  // Remember it even if navigation fails later, so it is not chosen forever.
  remember(next);
  setOutput("visited", text);
  setOutput("x", next.first);
  setOutput("y", next.second);
  setOutput("yaw", std::atan2(next.second-here.second, next.first-here.first));
  setOutput("frame_id", grid->header.frame_id);
  setOutput("error_msg", std::string());
  subscription_.reset();
  return BT::NodeStatus::SUCCESS;
}
}  // namespace social_bt_nodes
