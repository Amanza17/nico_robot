import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import AndSubstitution, EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    robot_nico_share = get_package_share_directory('robot_nico')
    social_bt_nodes_prefix = get_package_prefix('social_bt_nodes')

    bt_xml = os.path.join(robot_nico_share, 'behaviors', 'debug_outdoor_route.xml')
    social_plugin = os.path.join(
        social_bt_nodes_prefix,
        'lib',
        'libsocial_bt_nodes_plugin.so',
    )

    lc = LaunchConfiguration
    generate = IfCondition(EqualsSubstitution(lc('map'), ''))
    clock = {'use_sim_time': ParameterValue(lc('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='Existing UTM YAML; skips route generation'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('pointcloud_topic', default_value='/go2/lidar/points'),
        DeclareLaunchArgument('gps_point_topic', default_value='/outdoor/gps/location'),
        DeclareLaunchArgument('align_isaac_tf', default_value='true'),
        DeclareLaunchArgument('navigate', default_value='true'),
        DeclareLaunchArgument('debug_bt', default_value='true',
                              description='Lanza la ruta de prueba; false si la pide robot_nico_main'),
        DeclareLaunchArgument('crossings', default_value='true'),
        DeclareLaunchArgument('require_ring', default_value='false'),
        DeclareLaunchArgument('bootstrap_radius', default_value='0.0',
                              description='Metros de mapa inicial alrededor del robot; 0 lo desactiva'),
        DeclareLaunchArgument('trigger_radius', default_value='3.0'),
        DeclareLaunchArgument(
            'output_root', default_value=os.path.expanduser('~/.ros/outdoor_routes')),
        Node(
            package='robot_nico',
            executable='navigate_outdoor_route_server.py',
            condition=generate,
            name='navigate_outdoor_route_server',
            output='screen',
            emulate_tty=True,
            parameters=[clock, {'output_root': LaunchConfiguration('output_root'),
                'navigate': ParameterValue(lc('navigate'), value_type=bool),
                'trigger_radius': ParameterValue(lc('trigger_radius'), value_type=float)}],
        ),
        Node(
            package='social_bt_nodes',
            executable='social_bt_nodes_main',
            condition=IfCondition(AndSubstitution(
                EqualsSubstitution(lc('map'), ''), lc('debug_bt'))),
            name='debug_outdoor_route_bt',
            remappings=[('/gps_location', lc('gps_point_topic'))],
            output='screen',
            emulate_tty=True,
            parameters=[{
                'bt_xml': bt_xml,
                'bt_loop_duration': 100,
                'plugin_list': [social_plugin],
            }],
        ),
        GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(robot_nico_share, 'launch', 'go2_isaac_nav2.launch.py')),
            launch_arguments={'map': '', 'params_file': os.path.join(
                robot_nico_share, 'config', 'go2_isaac_outdoor_nav2_params.yaml'),
                'autostart': 'false', 'crossings': lc('crossings'), 'require_ring': lc('require_ring'),
                'use_sim_time': lc('use_sim_time'), 'global_frame': 'outdoor_grid',
                'local_frame': 'outdoor_odom', 'robot_base_frame': 'base',
                'odom_topic': '/outdoor/odometry/local', 'publish_odom_from_tf': 'false',
                'pointcloud_topic': lc('pointcloud_topic'), 'cmd_vel_topic': lc('cmd_vel_topic')}.items())]),
        Node(package='robot_nico', executable='outdoor_isaac_tf.py', output='screen',
             condition=IfCondition(lc('align_isaac_tf')), parameters=[clock]),
        Node(package='robot_nico', executable='outdoor_first_map.py', output='screen',
             parameters=[clock, {'map_yaml': ParameterValue(lc('map'), value_type=str),
                 'gps_topic': lc('gps_point_topic'),
                 'bootstrap_radius': ParameterValue(lc('bootstrap_radius'), value_type=float)}]),
    ])
