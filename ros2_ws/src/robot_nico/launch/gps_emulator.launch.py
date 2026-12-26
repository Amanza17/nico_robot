from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("origin_latitude", default_value="40.2896"),
        DeclareLaunchArgument("origin_longitude", default_value="-3.8037"),
        DeclareLaunchArgument("origin_altitude", default_value="0.0"),
        DeclareLaunchArgument("odom_topic", default_value="/odom"),
        DeclareLaunchArgument("gps_point_topic", default_value="/gps_location"),
        DeclareLaunchArgument("navsat_topic", default_value="/gps/fix"),
        DeclareLaunchArgument("use_first_odom_as_origin", default_value="true"),
        Node(
            package="robot_nico",
            executable="gps_emulator_node",
            name="gps_emulator_node",
            output="screen",
            parameters=[{
                "origin_latitude": LaunchConfiguration("origin_latitude"),
                "origin_longitude": LaunchConfiguration("origin_longitude"),
                "origin_altitude": LaunchConfiguration("origin_altitude"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "gps_point_topic": LaunchConfiguration("gps_point_topic"),
                "navsat_topic": LaunchConfiguration("navsat_topic"),
                "use_first_odom_as_origin": LaunchConfiguration("use_first_odom_as_origin"),
            }],
        ),
    ])
