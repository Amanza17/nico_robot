#!/bin/bash
# Descarga el mapa de Madrid de OpenStreetMap (Geofabrik) y lo prepara para calcular rutas a pie con OSRM. Necesita Docker.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
mkdir -p osm-foot
[ -f osm-foot/madrid-latest.osm.pbf ] ||
    curl -fL -o osm-foot/madrid-latest.osm.pbf https://download.geofabrik.de/europe/spain/madrid-latest.osm.pbf
osrm() { docker run --rm -v "$PWD/osm-foot:/data" osrm/osrm-backend "$@"; }
osrm osrm-extract -p /opt/foot.lua /data/madrid-latest.osm.pbf
osrm osrm-partition /data/madrid-latest.osrm
osrm osrm-customize /data/madrid-latest.osrm
echo "Listo. Para arrancarlo:"
echo "docker run --rm -i --name osrm_madrid -p 5001:5000 -v \"$PWD/osm-foot:/data:ro\" osrm/osrm-backend osrm-routed --algorithm mld /data/madrid-latest.osrm"
