#include <cmath>
#include <limits>
#include <string>

#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

namespace
{

constexpr double kEarthRadiusMeters = 6378137.0;

double deg2rad(const double degrees)
{
  return degrees * M_PI / 180.0;
}

double rad2deg(const double radians)
{
  return radians * 180.0 / M_PI;
}

}  // namespace

class GpsEmulatorNode : public rclcpp::Node
{
public:
  GpsEmulatorNode()
  : Node("gps_emulator_node")
  {
    origin_latitude_ = declare_parameter<double>("origin_latitude", 40.2896);
    origin_longitude_ = declare_parameter<double>("origin_longitude", -3.8037);
    origin_altitude_ = declare_parameter<double>("origin_altitude", 0.0);
    origin_odom_x_ = declare_parameter<double>("origin_odom_x", 0.0);
    origin_odom_y_ = declare_parameter<double>("origin_odom_y", 0.0);
    use_first_odom_as_origin_ = declare_parameter<bool>("use_first_odom_as_origin", true);
    gps_frame_ = declare_parameter<std::string>("gps_frame", "gps");

    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odom");
    const auto gps_point_topic = declare_parameter<std::string>("gps_point_topic", "/gps_location");
    const auto navsat_topic = declare_parameter<std::string>("navsat_topic", "/gps/fix");
    const auto origin_topic = declare_parameter<std::string>("origin_gps_topic", "");
    has_gps_origin_ = origin_topic.empty();
    if (!has_gps_origin_) {
      origin_sub_ = create_subscription<geometry_msgs::msg::Point>(
        origin_topic, 10, [this](geometry_msgs::msg::Point::ConstSharedPtr msg) {
          if (has_gps_origin_) {return;}
          if (!std::isfinite(msg->x) || !std::isfinite(msg->y) ||
            !std::isfinite(msg->z) || std::abs(msg->x) > 180.0 ||
            std::abs(msg->y) >= 90.0)
          {
            RCLCPP_WARN(get_logger(), "Invalid initial GPS: expected x=longitude, y=latitude");
            return;
          }
          origin_longitude_ = msg->x;
          origin_latitude_ = msg->y;
          origin_altitude_ = msg->z;
          use_first_odom_as_origin_ = true;
          has_gps_origin_ = true;
          RCLCPP_INFO(get_logger(), "Captured GPS origin: lat=%.7f lon=%.7f",
            origin_latitude_, origin_longitude_);
        });
      RCLCPP_INFO(get_logger(), "Waiting for initial GPS on %s (x=longitude, y=latitude)",
        origin_topic.c_str());
    }

    // Gazebo knows where on Earth its World frame starts. Unlike the point above, that is still right when Nico
    // is started again after the dog has walked.
    world_origin_sub_ = create_subscription<geometry_msgs::msg::Point>(
      "/nico/sim/world_gps", rclcpp::QoS(1).transient_local(),
      [this](geometry_msgs::msg::Point::ConstSharedPtr msg) {
        if (!use_first_odom_as_origin_ && has_gps_origin_ && origin_longitude_ == msg->x &&
          origin_latitude_ == msg->y)
        {
          return;
        }
        origin_longitude_ = msg->x;
        origin_latitude_ = msg->y;
        origin_altitude_ = msg->z;
        origin_odom_x_ = origin_odom_y_ = 0.0;
        use_first_odom_as_origin_ = false;
        has_gps_origin_ = true;
        RCLCPP_INFO(get_logger(), "The simulator says where it is: lat=%.7f lon=%.7f",
          origin_latitude_, origin_longitude_);
      });

    gps_point_pub_ = create_publisher<geometry_msgs::msg::Point>(gps_point_topic, 10);
    navsat_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(navsat_topic, 10);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic,
      10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        handleOdom(*msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "GPS emulator ready. origin=(lat %.7f, lon %.7f, alt %.2f), odom=%s, point=%s, fix=%s",
      origin_latitude_,
      origin_longitude_,
      origin_altitude_,
      odom_topic.c_str(),
      gps_point_topic.c_str(),
      navsat_topic.c_str());
  }

private:
  void handleOdom(const nav_msgs::msg::Odometry & odom)
  {
    if (!has_gps_origin_) {return;}
    const double odom_x = odom.pose.pose.position.x;
    const double odom_y = odom.pose.pose.position.y;

    if (use_first_odom_as_origin_ && !has_odom_origin_) {
      origin_odom_x_ = odom_x;
      origin_odom_y_ = odom_y;
      has_odom_origin_ = true;
      RCLCPP_INFO(
        get_logger(),
        "Using first odom as GPS origin offset: x=%.3f y=%.3f",
        origin_odom_x_,
        origin_odom_y_);
    }

    const double dx = odom_x - origin_odom_x_;
    const double dy = odom_y - origin_odom_y_;

    const double latitude = origin_latitude_ + rad2deg(dy / kEarthRadiusMeters);
    const double longitude =
      origin_longitude_ + rad2deg(dx / (kEarthRadiusMeters * std::cos(deg2rad(origin_latitude_))));

    geometry_msgs::msg::Point point;
    point.x = longitude;
    point.y = latitude;
    point.z = origin_altitude_ + odom.pose.pose.position.z;
    gps_point_pub_->publish(point);

    sensor_msgs::msg::NavSatFix fix;
    fix.header.stamp = odom.header.stamp;
    fix.header.frame_id = gps_frame_;
    fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
    fix.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    fix.latitude = latitude;
    fix.longitude = longitude;
    fix.altitude = point.z;
    fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    fix.position_covariance[0] = 1.0;
    fix.position_covariance[4] = 1.0;
    fix.position_covariance[8] = 4.0;
    navsat_pub_->publish(fix);
  }

  double origin_latitude_;
  double origin_longitude_;
  double origin_altitude_;
  double origin_odom_x_;
  std::string gps_frame_;
  double origin_odom_y_;
  bool use_first_odom_as_origin_;
  bool has_odom_origin_ = false;
  bool has_gps_origin_ = true;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr origin_sub_, world_origin_sub_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr gps_point_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr navsat_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsEmulatorNode>());
  rclcpp::shutdown();
  return 0;
}
