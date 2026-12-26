from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory("go2_cmdvel_controller"), "config", "go2.yaml")
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Needs /clock, published by the Isaac scenes'),
        Node(
            package="go2_cmdvel_controller",
            executable="controller",
            name="go2_cmdvel_controller",
            output="screen",
            parameters=[config, {'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'), value_type=bool)}],
        )
    ])
