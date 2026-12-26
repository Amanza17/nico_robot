#!/bin/bash
# Capturas sin ventana: ./gz_vistas.sh SEGUNDOS nombre:x,y,alto,tx,ty,talto ...   -> build/shots/cam_NOMBRE_3.png
R="$(dirname "$(dirname "$(realpath "$0")")")"; T=$1; shift; source /opt/ros/jazzy/setup.bash
python3 "$R/tests/make_cams.py" "$@" || exit 1
export GZ_PARTITION="vistas_$$" GZ_SIM_SYSTEM_PLUGIN_PATH="$R/gazebo/plugin/build" __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
timeout -k 3 "$T" gz sim -s -r --headless-rendering -v 3 "$R/gazebo/_prueba.sdf" > "$R/build/gz.log" 2>&1 & G=$!
C=(); for a in "$@"; do C+=("/cam/${a%%:*}"); done
python3 "$R/tests/gz_shot.py" $((T-8)) "${C[@]}" & S=$!
sleep $((T-6)); timeout 3 gz topic -e -t /stats -n 1 | grep real_time_factor; nvidia-smi --query-gpu=memory.used --format=csv,noheader; timeout 2 gz topic -e -t /campus/traffic_lights -n 1
wait $S $G; grep -a -E "Err|loranca\]" "$R/build/gz.log" | cut -c1-200 | sort | uniq -c | sort -rn | head -8; rm -f "$R/gazebo/_prueba.sdf"
