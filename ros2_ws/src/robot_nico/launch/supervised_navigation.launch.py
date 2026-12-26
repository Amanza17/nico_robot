"""Navegacion interior con anillo, modo pseudo-guiado y supervision de cruces."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    share = get_package_share_directory('robot_nico')
    # El resto de argumentos (map, image_topic, use_sim_time...) se heredan tal cual.
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'go2_isaac_nav2.launch.py')),
            launch_arguments={'crossings': 'true'}.items()),
    ])
