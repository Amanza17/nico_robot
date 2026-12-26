#!/bin/bash
# Pruebas sin simulador. Necesitan el workspace compilado.
#   scripts/pruebas.sh             unitarias
#   scripts/pruebas.sh --bancos    Nico y Nav2 de verdad, con un robot simulado sin físicas: un cruce y una misión exterior
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../ros2_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
if [ "$1" = --bancos ]; then
    export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
    cd src/robot_nico/tests
    timeout 400 /usr/bin/python3 check_closed_loop.py crosswalk
    timeout 400 /usr/bin/python3 check_outdoor_mission.py
    exit
fi
for package in robot_nico nico_gazebo; do
    echo "== $package"
    (cd "src/$package/tests" && /usr/bin/python3 -m pytest -q)
done
