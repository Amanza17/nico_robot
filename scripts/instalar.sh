#!/bin/bash
# Prepara y compila Nico en Ubuntu 24.04 con ROS 2 Jazzy: código de terceros, dependencias y colcon build.
#   scripts/instalar.sh              todo
#   scripts/instalar.sh --sin-pip    sin las dependencias de requirements.txt
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/.."
packages=(robot_nico nico_gazebo nico_wakeword simple_hri go2_bringup)
[ -f /opt/ros/jazzy/setup.bash ] || { echo "Falta ROS 2 Jazzy: https://docs.ros.org/en/jazzy/Installation.html"; exit 1; }
source /opt/ros/jazzy/setup.bash

scripts/terceros.sh

echo "== Dependencias del sistema"
cd ros2_ws
mapfile -t paths < <(colcon list --paths-only --packages-up-to "${packages[@]}")
rosdep update --rosdistro jazzy
rosdep install --rosdistro jazzy --from-paths "${paths[@]}" --ignore-src -r -y

if [ "$1" != --sin-pip ]; then
    echo "== Dependencias de Python"
    /usr/bin/python3 -m pip install --user --break-system-packages -r ../requirements.txt
fi

echo "== Compilación"
colcon build --symlink-install --packages-up-to "${packages[@]}" --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
echo "Listo. En cada terminal: source $(pwd)/install/setup.bash"
