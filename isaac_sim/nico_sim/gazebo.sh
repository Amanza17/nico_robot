#!/bin/bash
# The dog in Gazebo with its walking controller: gazebo.sh [loranca|semaforos|campus|llano] [launch arguments]
# loranca: where the dog was in Isaac. semaforos: also Loranca, by the traffic lights.
# It replaces Isaac Sim: same topics and frames, so everything else is launched as usual.
# If the computer gets hot: gazebo.sh loranca speed:=0.5
world=loranca
[[ "$1" && "$1" != *:=* ]] && { world=$1; shift; }
if pgrep -f "gz sim .*\.sdf" >/dev/null; then
    echo "Ya hay un Gazebo abierto: ciérralo antes, los dos publicarían el mismo reloj."; exit 1
fi
if pgrep -f "kit/kit .*isaacsim" >/dev/null; then
    echo "Isaac está abierto: ciérralo antes, los dos moverían al mismo perro."; exit 1
fi
# ROS programs that die at once leave 68 MB each in /dev/shm: 7.5 GB in one day. This only removes what nobody uses.
( . /opt/ros/jazzy/setup.bash; timeout 30 fastdds shm clean ) >/dev/null 2>&1
# Gazebo with its window and Nico need about 8 GB; without them the whole computer hangs.
free=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
if [ "$free" -lt 6000 ]; then
    echo "Solo quedan $free MB de memoria libre: cierra Chrome u otros programas y vuelve a probar."; exit 1
elif [ "$free" -lt 8500 ]; then
    echo "Aviso: quedan $free MB de memoria libre. Con Nico completo irá justo; mejor cierra Chrome."
fi
. /opt/ros/jazzy/setup.bash
. "$(dirname "$(realpath "$0")")/../../ros2_ws/install/setup.bash"
# With the limit, if something goes wrong Gazebo closes and not the computer.
exec systemd-run --user --scope --quiet -p MemoryMax=7G -p MemorySwapMax=1G \
    ros2 launch nico_gazebo perro.launch.py world:="$world" "$@"
