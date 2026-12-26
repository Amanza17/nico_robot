#!/bin/bash
# kobuki_rtf.sh NOMBRE DOMINIO [args del launch]: factor de tiempo real con el Kobuki andando
R="$(dirname "$(dirname "$(realpath "$0")")")"; N=$1; export ROS_DOMAIN_ID=$2 GZ_PARTITION=rtf_$1 EXTRA_GZ=" --headless-rendering" __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json; shift 2
source /opt/ros/jazzy/setup.bash
setsid "$R/gazebo/kobuki.sh" gui:=false "$@" > "$R/build/kobuki_$N.log" 2>&1 & K=$!
for i in $(seq 15); do sleep 2; grep -q "Caught exception\|creation success" "$R/build/kobuki_$N.log" && break; done
timeout 32 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.3}}' >/dev/null 2>&1 & sleep 12
echo "$N: RTF $(for i in 1 2 3 4 5 6; do timeout 3 gz topic -e -t /stats -n 1 | grep real_time_factor | cut -c19-24; sleep 1.5; done | tr '\n' ' ') cpu gz: $(ps -eo pcpu,pid,args | grep "[g]z sim -r -s" | sort -rn | head -1 | cut -c1-6)"
for p in $(pgrep -s $K; pgrep -g $K); do kill -INT $p 2>/dev/null; done; sleep 3; for p in $(pgrep -s $K; pgrep -g $K); do kill -9 $p 2>/dev/null; done
