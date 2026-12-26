#!/bin/bash
# Try Nico from a terminal: ./probar.sh voz|interior|cruce|mision|exterior|casa|semaforo|cede|calle [--anillo] [--voz] [--ventana]
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=69  # away from anything else you have open
cd "$(dirname "$(realpath "$0")")" || exit 1
source ../../ros2_ws/install/setup.bash
exec python3 -u probar.py "$@"
