import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('robot_nico'), 'config', 'outdoor_localization.yaml')
    defaults = dict(use_sim_time='true', simulate_sensors='true',
                    source_frame='World', source_base='base',
                    base_frame='outdoor_base', odom_frame='outdoor_odom', map_frame='outdoor_map',
                    gps_frame='outdoor_gps', odom_topic='/outdoor/input/odom',
                    imu_topic='/outdoor/input/imu', gps_topic='/outdoor/gps/fix',
                    origin_gps_topic='/gps_location',
                    origin_latitude='40.298871', origin_longitude='-3.837774')
    args = [DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()]
    lc = LaunchConfiguration
    clock = {'use_sim_time': ParameterValue(lc('use_sim_time'), value_type=bool)}
    frames = {key: lc(value) for key, value in dict(
        map_frame='map_frame', odom_frame='odom_frame', base_link_frame='base_frame').items()}
    filters = []
    for name, world, output in [('outdoor_ekf_local', 'odom_frame', '/outdoor/odometry/local'),
                                 ('outdoor_ekf_global', 'map_frame', '/outdoor/odometry/global')]:
        filters.append(Node(package='robot_localization', executable='ekf_node', name=name,
            output='screen', parameters=[params, clock, frames, {'world_frame': lc(world)}],
            remappings=[('/outdoor/input/odom', lc('odom_topic')),
                        ('/outdoor/input/imu', lc('imu_topic')), ('odometry/filtered', output)]))
    return LaunchDescription(args + [
        Node(package='robot_nico', executable='outdoor_sim_sensors.py',
             condition=IfCondition(lc('simulate_sensors')), output='screen',
             parameters=[clock, {key: lc(key) for key in ('source_frame', 'source_base', 'odom_frame', 'base_frame')}],
             remappings=[('odom', lc('odom_topic')), ('imu', lc('imu_topic'))]),
        Node(package='robot_nico', executable='gps_emulator_node', name='outdoor_gps_emulator',
             condition=IfCondition(lc('simulate_sensors')), output='screen',
             parameters=[clock, {'odom_topic': lc('odom_topic'), 'navsat_topic': lc('gps_topic'),
                 'gps_point_topic': '/outdoor/gps/location', 'gps_frame': lc('gps_frame'),
                 'origin_gps_topic': ParameterValue(lc('origin_gps_topic'), value_type=str),
                 'origin_latitude': ParameterValue(lc('origin_latitude'), value_type=float),
                 'origin_longitude': ParameterValue(lc('origin_longitude'), value_type=float)}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='outdoor_gps_mount',
             condition=IfCondition(lc('simulate_sensors')), parameters=[clock],
             arguments=['--frame-id', lc('base_frame'), '--child-frame-id', lc('gps_frame'),
                        '--x', '0', '--y', '0', '--z', '0']),
    ] + filters + [
        Node(package='robot_localization', executable='navsat_transform_node', name='outdoor_navsat',
             output='screen', parameters=[params, clock],
             remappings=[('imu', lc('imu_topic')), ('gps/fix', lc('gps_topic')),
                         ('odometry/filtered', '/outdoor/odometry/global'),
                         ('odometry/gps', '/outdoor/odometry/gps'),
                         ('gps/filtered', '/outdoor/gps/filtered')]),
    ])
