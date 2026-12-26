#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """Launch local HRI services used by robot_nico BT nodes."""

    llm_manager_launch = os.path.join(
        get_package_share_directory('ros2_llm_manager'),
        'launch',
        'llm_manager.launch.py',
    )

    # Ollama is guarded so this launcher also works when the system service is
    # already running. DialoStack is started after Ollama has had time to bind.
    ollama_node = ExecuteProcess(
        cmd=['bash', '-lc',
             "if pgrep -x ollama >/dev/null; then "
             "echo '[robot_nico] Ollama ya esta en ejecucion'; "
             "else exec ollama serve; fi"],
        name='ollama_server',
        output='screen',
        emulate_tty=True,
    )

    llm_manager_node = TimerAction(
        period=3.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(llm_manager_launch)
        )],
    )

    tts_node = Node(
        package='simple_hri',
        executable='tts_service_piper',
        name='tts_service_piper',
        output='screen',
        emulate_tty=True,
        parameters=[
            {'model_path': os.path.expanduser(
                '~/.local/share/dialostack/models/es_ES-sharvard-medium.onnx')},
            {'play_sound': True},
            {'volume': 1.0},
            {'length_scale': 1.0},
        ],
    )

    soundplay_node = Node(
        package='sound_play',
        executable='soundplay_node.py',
        name='soundplay_node',
        output='screen',
        emulate_tty=True,
    )

    stt_node = Node(
        package='simple_hri',
        executable='stt_service_gemini',
        name='stt_service_gemini',
        output='screen',
        emulate_tty=True,
    )

    extract_dialostack_node = Node(
        package='simple_hri',
        executable='extract_service_dialostack',
        name='extract_service_dialostack',
        output='screen',
        emulate_tty=True,
        # Second opinion of intent_service, which is the one that serves /extract_service.
        remappings=[('extract_service', '/extract_service_llm')],
        parameters=[
            {'provider': 'ollama'},
            {'model': 'qwen2.5:3b'},
            {'max_tokens': 160},
            {'timeout_sec': 90.0},
        ],
    )
    intent_node = Node(
        package='robot_nico',
        executable='intent_service.py',
        parameters=[{'entorno': ParameterValue(LaunchConfiguration('entorno'), value_type=str)}],
        output='screen',
        emulate_tty=True,
    )
    # Object detection mode, and searches of things the detector does not know.
    describe_node = Node(package='robot_nico', executable='describe_scene.py', output='screen', emulate_tty=True)
    return LaunchDescription([
        DeclareLaunchArgument('entorno', default_value='', choices=['', 'in', 'out'],
                              description='Modo interior (in) o exterior (out); vacio: lo deduce de cada frase'),
        ollama_node,
        llm_manager_node,
        tts_node,
        soundplay_node,
        stt_node,
        extract_dialostack_node,
        intent_node,
        describe_node,
    ])
