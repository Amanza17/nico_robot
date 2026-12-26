import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='banco'),
        DeclareLaunchArgument('navigation_frame', default_value='World'),
        DeclareLaunchArgument('base_frame', default_value='base'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='social_bt_nodes', executable='social_bt_nodes_main',
             name='debug_object_navigation', output='screen', parameters=[{
                 'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                 'target_object': LaunchConfiguration('target'),
                 'object_navigation_frame': LaunchConfiguration('navigation_frame'),
                 'object_base_frame': LaunchConfiguration('base_frame'),
                 'bt_xml': os.path.join(get_package_share_directory('robot_nico'),
                                        'behaviors', 'debug_object_navigation.xml'),
                 'plugin_list': [os.path.join(get_package_prefix('social_bt_nodes'),
                                              'lib', 'libsocial_bt_nodes_plugin.so')]}])
    ])
