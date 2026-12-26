import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_nico')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    pointcloud_topic = LaunchConfiguration('pointcloud_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    map_frame = LaunchConfiguration('map_frame')
    odom_frame = LaunchConfiguration('odom_frame')
    global_frame = LaunchConfiguration('global_frame')
    robot_base_frame = LaunchConfiguration('robot_base_frame')
    publish_odom_from_tf = LaunchConfiguration('publish_odom_from_tf')
    odom_from_tf_rate = LaunchConfiguration('odom_from_tf_rate')
    gps_origin_latitude = LaunchConfiguration('gps_origin_latitude')
    gps_origin_longitude = LaunchConfiguration('gps_origin_longitude')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(pkg_dir, 'config', 'go2_isaac_easynav_params.yaml'),
            description='EasyNav parameters for Go2 in Isaac Sim',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('pointcloud_topic', default_value='/go2/lidar/points'),
        DeclareLaunchArgument('odom_topic', default_value='/go2/odom'),
        DeclareLaunchArgument('map_frame', default_value='World'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('global_frame', default_value='World'),
        DeclareLaunchArgument('robot_base_frame', default_value='base'),
        DeclareLaunchArgument('publish_odom_from_tf', default_value='true'),
        DeclareLaunchArgument('odom_from_tf_rate', default_value='30.0'),
        DeclareLaunchArgument('gps_origin_latitude', default_value='40.298871'),
        DeclareLaunchArgument('gps_origin_longitude', default_value='-3.837774'),

        SetParameter('use_sim_time', use_sim_time),

        # Parada de emergencia del anillo y filtro final de velocidad.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_dir, 'launch', 'motion_control.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time, 'cmd_vel_topic': cmd_vel_topic,
                'pointcloud_topic': pointcloud_topic, 'robot_base_frame': robot_base_frame,
            }.items(),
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
                {'odom_frame': odom_frame},
                {'rate': odom_from_tf_rate},
            ],
        ),

        Node(
            package='robot_nico',
            executable='gps_emulator_node',
            name='gps_emulator_node',
            output='screen',
            parameters=[{
                'origin_latitude': ParameterValue(gps_origin_latitude, value_type=float),
                'origin_longitude': ParameterValue(gps_origin_longitude, value_type=float),
                'odom_topic': odom_topic,
                'gps_point_topic': '/gps_location',
                'navsat_topic': '/gps/fix',
                'use_first_odom_as_origin': True,
                'use_sim_time': use_sim_time,
            }],
        ),

        Node(
            package='easynav_system',
            executable='system_main',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'use_cmd_vel_stamped': False,
                    'map_frame': map_frame,
                    'odom_frame': odom_frame,
                    'robot_frame': robot_base_frame,
                    'world_frame': global_frame,
                },
            ],
            remappings=[
                ('cmd_vel', '/nico/cmd_vel_nav'),
                ('/go2/lidar/points', pointcloud_topic),
                ('/go2/odom', odom_topic),
            ],
        ),
    ])
