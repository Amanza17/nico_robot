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
# Los paquetes de C++ piden unos 2 GB por proceso: con poca memoria libre, menos procesos y un paquete cada vez.
free_gb=$(awk '/MemAvailable/ {print int($2/1048576)}' /proc/meminfo)
jobs=${NICO_PROCESOS:-$(( free_gb/2 < 1 ? 1 : free_gb/2 ))}
limit=()
if [ "$jobs" -lt "$(nproc)" ]; then
    echo "Con $jobs procesos, por la memoria libre (se cambia con NICO_PROCESOS=N)"
    export MAKEFLAGS="-j$jobs"
    limit=(--executor sequential)
fi
colcon build --symlink-install "${limit[@]}" --packages-up-to "${packages[@]}" --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
echo "Listo. En cada terminal: source $(pwd)/install/setup.bash"
