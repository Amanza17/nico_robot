#!/bin/bash
# Abre el campus en Isaac Sim con el trafico en marcha.  ./lanzar.sh [--ros] [--poca-vram] [--headless ...]
source /opt/ros/jazzy/setup.bash 2>/dev/null
export OMNI_KIT_ACCEPT_EULA=YES RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec "${ISAAC_SIM:-$HOME/isaac-sim-standalone-6.0.1-linux-x86_64}/python.sh" "$(dirname "$(realpath "$0")")/lanzar.py" "$@"
