#!/bin/bash
# Lanza tu Kobuki (kobuki_sim_loranca.launch.py) en Loranca, en la acera del cruce con semaforos.  ./kobuki.sh [gui:=false ...]
AQUI="$(dirname "$(realpath "$0")")"
source /opt/ros/jazzy/setup.bash; source "${ROS2_WS:-$AQUI/../../../ros2_ws}/install/setup.bash"
# ros_gz_sim recorre todos los paquetes y se para si alguno tiene enlaces rotos: se dejan fuera
LIMPIO=""; IFS=: read -ra P <<< "$AMENT_PREFIX_PATH"
for d in "${P[@]}"; do m="$d/share/ament_index/resource_index/packages/$(basename "$d")"; if [ -L "$m" ] && [ ! -e "$m" ]; then echo "[loranca] paquete con enlaces rotos, lo salto: $(basename "$d")"; else LIMPIO+="${LIMPIO:+:}$d"; fi; done
export AMENT_PREFIX_PATH="$LIMPIO"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$AQUI/plugin/build:$GZ_SIM_SYSTEM_PLUGIN_PATH"
/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge '/campus/traffic_lights@std_msgs/msg/String[gz.msgs.StringMsg' '/campus/force_signal@std_msgs/msg/String]gz.msgs.StringMsg' &
trap "kill $!" EXIT
ros2 launch kobuki kobuki_sim_loranca.launch.py world:="$AQUI/loranca.sdf$EXTRA_GZ" x:=194.0 y:=-10.0 z:=4.52 gps_origin_latitude:=40.2988017 gps_origin_longitude:=-3.8354927 "$@"
