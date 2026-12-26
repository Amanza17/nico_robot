#!/bin/bash
# Pruebas sin simulador. Necesitan el workspace compilado.
#   scripts/pruebas.sh             unitarias
#   scripts/pruebas.sh --bancos    Nico y Nav2 de verdad, con un robot simulado sin físicas: un cruce y una misión exterior
set -eo pipefail
cd "$(dirname "$(realpath "$0")")/../ros2_ws"
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# Arrancan más de 20 nodos y dependen del reloj, así que en un ordenador cargado alguno puede fallar una vez: se repite, avisando.
banco() {
    local logs try
    logs=$(mktemp -d)
    for try in 1 2; do
        if KEEP_LOGS="$logs/$try" timeout 300 /usr/bin/python3 "$@" 2>&1 | tee "$logs/salida.txt"; then return 0; fi
        local reason
        reason=$(tail -n 3 "$logs/salida.txt"; grep -rhE 'ERROR|FATAL|did not start' "$logs/$try" 2>/dev/null | tail -n 8) || true
        echo "${GITHUB_ACTIONS:+::warning::}Intento $try de $*: $(tr '\n' ' ' <<< "$reason" | cut -c1-3000)"
    done
    return 1
}
if [ "$1" = --bancos ]; then
    export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
    cd src/robot_nico/tests
    banco check_closed_loop.py crosswalk
    banco check_outdoor_mission.py
    exit
fi
for package in robot_nico nico_gazebo; do
    echo "== $package"
    (cd "src/$package/tests" && /usr/bin/python3 -m pytest -q)
done
