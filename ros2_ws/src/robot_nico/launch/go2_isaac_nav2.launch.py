import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch.conditions import IfCondition
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    robot_nico_dir = get_package_share_directory('robot_nico')

    params_file = LaunchConfiguration('params_file')
    map_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    pointcloud_topic = LaunchConfiguration('pointcloud_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    global_frame = LaunchConfiguration('global_frame')
    local_frame = LaunchConfiguration('local_frame')
    robot_base_frame = LaunchConfiguration('robot_base_frame')
    publish_odom_from_tf = LaunchConfiguration('publish_odom_from_tf')
    odom_from_tf_rate = LaunchConfiguration('odom_from_tf_rate')

    lifecycle_nodes = [
        'map_server',
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    param_rewrites = {
        'bt_navigator.ros__parameters.use_sim_time': use_sim_time,
        'bt_navigator.ros__parameters.global_frame': global_frame,
        'bt_navigator.ros__parameters.robot_base_frame': robot_base_frame,
        'bt_navigator.ros__parameters.odom_topic': odom_topic,
        'controller_server.ros__parameters.use_sim_time': use_sim_time,
        'controller_server.ros__parameters.odom_topic': odom_topic,
        'local_costmap.local_costmap.ros__parameters.use_sim_time': use_sim_time,
        'local_costmap.local_costmap.ros__parameters.global_frame': local_frame,
        'local_costmap.local_costmap.ros__parameters.robot_base_frame': robot_base_frame,
        'global_costmap.global_costmap.ros__parameters.use_sim_time': use_sim_time,
        'global_costmap.global_costmap.ros__parameters.global_frame': global_frame,
        'global_costmap.global_costmap.ros__parameters.robot_base_frame': robot_base_frame,
        'planner_server.ros__parameters.use_sim_time': use_sim_time,
        'smoother_server.ros__parameters.use_sim_time': use_sim_time,
        'behavior_server.ros__parameters.use_sim_time': use_sim_time,
        'behavior_server.ros__parameters.local_frame': local_frame,
        'behavior_server.ros__parameters.global_frame': global_frame,
        'behavior_server.ros__parameters.robot_base_frame': robot_base_frame,
        'velocity_smoother.ros__parameters.use_sim_time': use_sim_time,
        'velocity_smoother.ros__parameters.odom_topic': odom_topic,
        'waypoint_follower.ros__parameters.use_sim_time': use_sim_time,
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key='',
            param_rewrites=param_rewrites,
            convert_types=True,
        ),
        allow_substs=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(robot_nico_dir, 'config', 'go2_isaac_nav2_params.yaml'),
            description='Nav2 parameters for Go2 in Isaac Sim',
        ),
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(robot_nico_dir, 'maps', 'aws_house_world.yaml'),
            description='Occupancy grid map used by the global costmap',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('pointcloud_topic', default_value='/go2/lidar/points'),
        DeclareLaunchArgument('odom_topic', default_value='/go2/odom'),
        DeclareLaunchArgument('global_frame', default_value='World'),
        DeclareLaunchArgument('local_frame', default_value=global_frame),
        DeclareLaunchArgument('robot_base_frame', default_value='base'),
        DeclareLaunchArgument('publish_odom_from_tf', default_value='true'),
        DeclareLaunchArgument('odom_from_tf_rate', default_value='30.0'),

        # Sensores, anillo y cruces: ver motion_control.launch.py.
        DeclareLaunchArgument('ring', default_value='true'),
        DeclareLaunchArgument('require_ring', default_value='false'),
        DeclareLaunchArgument('camera_tf', default_value='true'),
        DeclareLaunchArgument('crossings', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/go2/camera/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/go2/camera/camera_info'),

        SetParameter('use_sim_time', use_sim_time),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(robot_nico_dir, 'launch', 'motion_control.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time, 'cmd_vel_topic': cmd_vel_topic,
                'pointcloud_topic': pointcloud_topic, 'robot_base_frame': robot_base_frame,
                'fixed_frame': local_frame,
                **{name: LaunchConfiguration(name) for name in (
                    'ring', 'require_ring', 'crossings', 'camera_tf', 'image_topic', 'camera_info_topic')},
            }.items(),
        ),

        # Obstacles for Nav2 (and AMCL on the robot): the cloud without ground nor the robot itself.
        Node(
            package='robot_nico',
            executable='cloud_to_scan.py',
            name='cloud_to_scan',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'points_topic': pointcloud_topic,
                         'fixed_frame': local_frame, 'base_frame': robot_base_frame}],
        ),
        Node(
            package='robot_nico',
            executable='tf_to_odom.py',
            name='tf_to_odom_node',
            output='screen',
            condition=IfCondition(publish_odom_from_tf),
            parameters=[
                {'use_sim_time': use_sim_time},
                {'global_frame': global_frame},
                {'robot_base_frame': robot_base_frame},
                {'odom_topic': odom_topic},
                {'rate': odom_from_tf_rate},
            ],
        ),


        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'yaml_filename': map_file},
                {'frame_id': global_frame},
            ],
        ),

        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_params],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_params],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_params],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_params],
            remappings=[('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_params],
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[configured_params],
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[configured_params],
            remappings=[
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', '/nico/cmd_vel_nav'),
            ],
        ),
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[
                        {'use_sim_time': use_sim_time},
                        {'autostart': autostart},
                        # Con Isaac cargando, los 4 s por defecto daban nodos por caidos.
                        {'bond_timeout': 15.0},
                        {'node_names': lifecycle_nodes},
                    ],
                ),
                Node(package='robot_nico', executable='nav2_starter.py', output='screen'),
            ],
        ),
    ])
