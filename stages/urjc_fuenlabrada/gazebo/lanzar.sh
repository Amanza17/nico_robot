#!/bin/bash
# Abre el campus en Gazebo Harmonic.  ./lanzar.sh [opciones de gz sim, p. ej. -s para ir sin ventana]
AQUI="$(dirname "$(realpath "$0")")"
source /opt/ros/jazzy/setup.bash
if [ ! -f "$AQUI/plugin/build/libCampusTraffic.so" ]; then
  cmake -S "$AQUI/plugin" -B "$AQUI/plugin/build" && cmake --build "$AQUI/plugin/build" -j4 || exit 1
fi
export GZ_SIM_SYSTEM_PLUGIN_PATH="$AQUI/plugin/build:$GZ_SIM_SYSTEM_PLUGIN_PATH"
export GZ_SIM_RESOURCE_PATH="$AQUI:$GZ_SIM_RESOURCE_PATH"
# En portatiles con dos graficas, usa la NVIDIA
if command -v nvidia-smi >/dev/null; then export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json; fi
exec gz sim -r "$AQUI/urjc_fuenlabrada.sdf" "$@"
