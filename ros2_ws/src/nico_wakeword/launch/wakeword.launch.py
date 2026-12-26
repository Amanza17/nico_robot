from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("nico_wakeword"),
        "config",
        "wakeword.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model_path",
                default_value="",
                description="Ruta al modelo ONNX de OpenWakeWord",
            ),
            Node(
                package="nico_wakeword",
                executable="wakeword_node",
                name="wakeword_node",
                output="screen",
                emulate_tty=True,
                parameters=[
                    config,
                    {"model_path": LaunchConfiguration("model_path")},
                ],
            )
        ]
    )
