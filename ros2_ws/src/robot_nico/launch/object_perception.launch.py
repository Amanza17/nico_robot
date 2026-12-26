from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition
from launch.substitutions import NotEqualsSubstitution, PythonExpression


def generate_launch_description():
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/go2/camera/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/go2/camera/depth/image_raw'),
        # auto: depth camera while it publishes, LiDAR otherwise.
        DeclareLaunchArgument('range_source', default_value='auto', choices=['auto', 'lidar', 'depth']),
        DeclareLaunchArgument('points_topic', default_value='/go2/lidar/points'),
        DeclareLaunchArgument('fixed_frame', default_value='World'),
        DeclareLaunchArgument('camera_info_topic', default_value='/go2/camera/camera_info'),
        Node(package='robot_nico', executable='object_detector.py', prefix='nice -n 10', output='screen',
             parameters=[clock, {'image_topic': LaunchConfiguration('image_topic')}]),
        Node(package='robot_nico', executable='object_depth_localizer.py', output='screen',
             condition=IfCondition(NotEqualsSubstitution(LaunchConfiguration('range_source'), 'lidar')),
             parameters=[clock, {'depth_topic': LaunchConfiguration('depth_topic'),
                                 'camera_info_topic': LaunchConfiguration('camera_info_topic')}]),
        Node(package='robot_nico', executable='object_lidar_localizer.py', output='screen',
             condition=IfCondition(NotEqualsSubstitution(LaunchConfiguration('range_source'), 'depth')),
             parameters=[clock, {'points_topic': LaunchConfiguration('points_topic'),
                                 'fixed_frame': LaunchConfiguration('fixed_frame'),
                                 'yield_to_depth_topic': ParameterValue(PythonExpression([
                                     "'", LaunchConfiguration('depth_topic'), "' if '",
                                     LaunchConfiguration('range_source'), "' == 'auto' else ''"]), value_type=str),
                                 'camera_info_topic': LaunchConfiguration('camera_info_topic')}]),
    ])
