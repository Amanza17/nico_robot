"""Nico completo en exterior: localizacion, rutas, cruces, objetos y mision por voz.

Antes: Isaac Sim, OSRM (puerto 5001), map_creator/action_server_map.py y los servicios HRI.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('robot_nico')
    launch = os.path.join(share, 'launch')
    lc = LaunchConfiguration

    def include(name, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch, name)),
            launch_arguments={'use_sim_time': lc('use_sim_time'), **arguments}.items())
    return LaunchDescription([
        # 40 processes: with the profile of the terminal, meant for the simulator, they reserve 2.5 GB.
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(share, 'config/fastdds_nodes.xml')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('city', default_value='Fuenlabrada'),
        DeclareLaunchArgument('require_ring', default_value='true'),
        include('outdoor_localization.launch.py'),
        # 40 m de mapa inicial: permite guiado y busqueda de objetos sin pedir una ruta.
        include('debug_outdoor_route.launch.py', debug_bt='false', crossings='true',
                require_ring=lc('require_ring'), bootstrap_radius='40.0'),
        include('object_perception.launch.py', fixed_frame='outdoor_odom'),
        Node(package='robot_nico', executable='robot_nico_main', output='screen',
             remappings=[('/gps_location', '/outdoor/gps/location')],
             parameters=[{
                 'use_sim_time': ParameterValue(lc('use_sim_time'), value_type=bool),
                 'outdoor_city': lc('city'),
                 'log_transitions': False,  # the crosswalk tree would fill the console
                 'object_navigation_frame': 'outdoor_grid', 'object_base_frame': 'base'}]),
    ])
