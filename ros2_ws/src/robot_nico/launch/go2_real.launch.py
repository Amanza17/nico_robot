"""Real Unitree Go2: driver, localisation, Nav2 and motion_gate. Read docs/real_robot.md first.

Terminal needs ros2_ws sourced. Nothing here is Isaac specific: the simulated
/clock, World->base pose and gait controller are replaced by the robot's own ones.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robot_nico')
    lc = LaunchConfiguration
    parameters = os.path.join(share, 'config', 'go2_real_localization.yaml')
    amcl = IfCondition(EqualsSubstitution(lc('localization'), 'amcl'))
    slam = IfCondition(EqualsSubstitution(lc('localization'), 'slam'))
    defaults = dict(
        map=os.path.join(share, 'maps', 'aws_house_world.yaml'),
        camera_x='0.30', camera_z='0.10', camera_pitch='0.0',  # measure them on the robot
        localization='amcl', driver='true', crossings='false',
        pointcloud_topic='/pointcloud', image_topic='/camera/camera/color/image_raw',
        camera_info_topic='/camera/camera/color/camera_info')

    def include(package, name, condition=None, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory(package), 'launch', name)),
            condition=condition, launch_arguments=arguments.items())
    # Imported lazily so that `ros2 launch --show-args` works without go2_bringup.
    try:
        bringup = [include('go2_bringup', 'go2.launch.py', IfCondition(lc('driver')))]
    except Exception:  # pylint: disable=broad-except
        bringup = []
        print('[go2_real] go2_bringup is not installed: the robot driver will not start')
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        *bringup,
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_alias',
             arguments=['--frame-id', 'base_link', '--child-frame-id', 'base']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_mount',
             arguments=['--x', lc('camera_x'), '--z', lc('camera_z'), '--pitch', lc('camera_pitch'),
                        '--frame-id', 'base', '--child-frame-id', 'camera_link']),
        Node(package='robot_nico', executable='go2_real_posture.py', output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             condition=amcl, parameters=[parameters]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', condition=amcl,
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['amcl'], 'bond_timeout': 15.0}]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', condition=slam, parameters=[parameters]),
        # The ring is mandatory on the real robot: without it Nico does not move.
        include('robot_nico', 'go2_isaac_nav2.launch.py', use_sim_time='false', map=lc('map'),
                global_frame='World', local_frame='odom', require_ring='true', camera_tf='false',
                crossings=lc('crossings'), pointcloud_topic=lc('pointcloud_topic'),
                image_topic=lc('image_topic'), camera_info_topic=lc('camera_info_topic')),
    ])
