#!/bin/bash
# Reconstruye las mallas, la red de trafico y las escenas de los dos simuladores a partir de data/ y config/ (1-2 minutos).
# Python del sistema: numpy scipy shapely pillow pyproj.  Para USD, un entorno con usd-core:  python3 -m venv --system-site-packages .venv && .venv/bin/pip install usd-core
# Con --gazebo no hace las escenas de Isaac Sim, y entonces no hace falta usd-core.
# No rehace los coches, las personas ni las texturas de base: vienen del mapa del campus (../urjc_fuenlabrada/tools) y ya estan hechos.
set -e
cd "$(dirname "$(realpath "$0")")/tools"
USD="${USD_PYTHON:-../.venv/bin/python}"
[ "$1" = --gazebo ] || "$USD" -c 'import pxr' 2>/dev/null || { echo "Falta usd-core: mira la cabecera de este script"; exit 1; }
g++ -std=c++17 -O2 -fPIC -shared -o ../engine/libcampus_traffic.so ../engine/campus_traffic.cpp
python3 texturas.py & T=$!
python3 ground.py; wait $T
python3 buildings.py
python3 props.py & P=$!
python3 network.py; wait $P
python3 write_gazebo.py & A=$!
if [ "$1" != --gazebo ]; then
"$USD" write_usd.py static & B=$!
"$USD" write_usd.py protos instances people world & C=$!
wait $B; wait $C
fi
wait $A
echo 'Listo. Comprueba el trafico con: python3 tests/test_traffic.py && python3 tests/test_signals.py'
