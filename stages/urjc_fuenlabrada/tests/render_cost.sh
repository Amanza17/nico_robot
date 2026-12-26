#!/bin/bash
# render_cost.sh MUNDO...: factor de tiempo real con una camara RGB-D 640x480 a 30 Hz como la del Kobuki
R="$(dirname "$(dirname "$(realpath "$0")")")"; source /opt/ros/jazzy/setup.bash
export GZ_SIM_SYSTEM_PLUGIN_PATH="$R/gazebo/plugin/build" __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
for w in "$@"; do export GZ_PARTITION="rc_$$_$RANDOM"
  timeout -k 2 21 gz sim -s -r --headless-rendering -v 1 "$w" > "$R/build/rc.log" 2>&1 &
  G=$!; timeout 20 python3 "$R/tests/gz_sub.py" 12 & sleep 12; A=(); for i in 1 2 3 4; do A+=("$(timeout 2 gz topic -e -t /stats -n 1 | grep real_time_factor | cut -c19-23)"); sleep 1; done
  echo "$(basename "$w"): ${A[*]}  $(nvidia-smi --query-gpu=utilization.gpu,clocks.gr,memory.used --format=csv,noheader)"; kill $G 2>/dev/null; wait 2>/dev/null
done
