#!/bin/bash
# isaac_shot.sh SEGUNDOS LIMITE [opciones] -- nombre:x,y,alto,tx,ty,talto ...   (alturas sobre el terreno)
R="$(dirname "$(dirname "$(realpath "$0")")")"; T=$1; L=$2; shift 2; O=(); while [ "$1" != "--" ]; do O+=("$1"); shift; done; shift
C=$(cd "$R/tools" && python3 - "$@" <<'P'
import sys
from lib import terrain
for a in sys.argv[1:]:
    n, p = a.split(':'); x, y, h, tx, ty, th = map(float, p.split(',')); print(f'{n}:{x},{y},{float(terrain(x, y))+h:.2f},{tx},{ty},{float(terrain(tx, ty))+th:.2f}')
P
)
export OMNI_KIT_ACCEPT_EULA=YES
timeout -k 3 "$L" "$R/isaac/lanzar.sh" --headless --seconds "$T" --shots "$R/build/shots/isaac" "${O[@]}" --cam $C > "$R/build/isaac.log" 2>&1 &
G=$!; for i in $(seq $((L/3))); do sleep 3; kill -0 $G 2>/dev/null || break; [ "$(grep -a -c 'OUT_OF_DEVICE_MEMORY' "$R/build/isaac.log")" -gt 200 ] && { echo 'sin memoria de video'; pkill -P $G; break; }; done
nvidia-smi --query-gpu=memory.used --format=csv,noheader; wait $G 2>/dev/null
grep -a -E "^\[loranca\]|Traceback|Error:" "$R/build/isaac.log" | cut -c1-240 | tail -12
grep -a "\[Error\]" "$R/build/isaac.log" | sed -E 's/^[^ ]+ \[[0-9,]+ms\] //' | cut -c1-150 | sort | uniq -c | sort -rn | head -5
