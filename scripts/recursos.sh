#!/bin/bash
# Trae los ficheros pesados, que están en la rama «recursos», y los deja en su sitio. Git los ignora en main.
#   scripts/recursos.sh              modelos y escenarios (unos 330 MB)
#   scripts/recursos.sh modelos      solo los detectores, en ros2_ws/models
#   scripts/recursos.sh escenarios   solo los datos de Loranca y del campus, en stages
#   scripts/recursos.sh videos       los vídeos
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
paths=()
for what in "${@:-modelos escenarios}"; do
    for one in $what; do
        case $one in
            modelos) paths+=(ros2_ws/models) ;;
            escenarios) paths+=(stages) ;;
            videos) paths+=(videos resultados/videos) ;;
            *) echo "No conozco «$one»: modelos, escenarios o videos"; exit 1 ;;
        esac
    done
done
git fetch --depth 1 origin recursos
git archive FETCH_HEAD "${paths[@]}" | tar -x
echo "Copiado: ${paths[*]}"
