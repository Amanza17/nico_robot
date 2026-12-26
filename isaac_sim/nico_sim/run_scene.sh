#!/bin/bash
# Isaac Sim with the ROS 2 Jazzy libraries of the system.
source /opt/ros/jazzy/setup.bash
export OMNI_KIT_ACCEPT_EULA=YES RMW_IMPLEMENTATION=rmw_fastrtps_cpp
: "${FASTRTPS_DEFAULT_PROFILES_FILE:=$(dirname "$(realpath "$0")")/../../ros2_ws/src/robot_nico/config/fastdds_big_clouds.xml}"
export FASTRTPS_DEFAULT_PROFILES_FILE
exec "$HOME/isaac-sim-standalone-6.0.1-linux-x86_64/python.sh" "$(dirname "$(realpath "$0")")/run_scene.py" "$@"
