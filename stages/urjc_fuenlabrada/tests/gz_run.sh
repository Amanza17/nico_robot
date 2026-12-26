#!/bin/bash
# Prueba corta sin ventana: ./gz_run.sh MUNDO SEGUNDOS  (imprime semaforos, RTF, memoria y errores)
R="$(dirname "$(dirname "$(realpath "$0")")")"; source /opt/ros/jazzy/setup.bash
export GZ_PARTITION="prueba_$$" GZ_SIM_SYSTEM_PLUGIN_PATH="$R/gazebo/plugin/build" __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
timeout -k 3 "$2" gz sim -s -r --headless-rendering -v 3 "$1" > "$R/build/gz.log" 2>&1 &
G=$!; sleep $(($2-12))
timeout 3 gz topic -e -t /campus/traffic_lights -n 1 | cut -c1-330
timeout 3 gz topic -e -t /stats -n 1 | grep -E "real_time_factor"
timeout 4 gz topic -e -t "/world/urjc_fuenlabrada/pose/info" -n 1 > "$R/build/pose.txt"
nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader; ps -o rss=,pcpu= -p $(pgrep -P $G | head -1)
wait $G; grep -a -E "Err|campus\]" "$R/build/gz.log" | cut -c1-240 | sort | uniq -c | sort -rn | head
