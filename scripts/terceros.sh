#!/bin/bash
# Descarga el código de terceros en ros2_ws/src/thirdparty y le aplica los cambios de patches/.
# Se puede repetir: lo que ya está descargado y parcheado se queda igual.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
sources=ros2_ws/src/thirdparty
vcs import --skip-existing --input thirdparty.repos ros2_ws/src
for patch in patches/*.patch; do
    name=$(basename "$patch" .patch)
    folder=$(find "$sources" -maxdepth 2 -type d -name "$name" -print -quit)
    [ -n "$folder" ] || { echo "No encuentro $name en $sources"; exit 1; }
    file=$(realpath "$patch")
    if git -C "$folder" apply --check "$file" 2>/dev/null; then
        git -C "$folder" apply "$file" && echo "Parche aplicado: $name"
    elif git -C "$folder" apply --check --reverse "$file" 2>/dev/null; then
        echo "Ya tenía el parche: $name"
    else
        echo "El parche de $name no encaja: borra $folder y repite"; exit 1
    fi
done
