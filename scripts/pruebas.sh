#!/bin/bash
# Pruebas unitarias, sin simulador. Necesitan el workspace compilado.
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../ros2_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
for package in robot_nico nico_gazebo; do
    echo "== $package"
    (cd "src/$package/tests" && /usr/bin/python3 -m pytest -q)
done
