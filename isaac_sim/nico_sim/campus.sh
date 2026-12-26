#!/bin/bash
# Isaac Sim with the dog on the URJC campus, with little graphics memory. Then press Play.
SCENE="$HOME/Documents/dog_urjc_tfg.usda"
ISAAC="$HOME/isaac-sim-standalone-6.0.1-linux-x86_64"
if pgrep -f "kit/kit .*isaacsim" >/dev/null; then
    echo "Ya hay un Isaac abierto: cierralo antes, dos no caben en la grafica."; exit 1
fi
[ -f "$SCENE" ] || python3 "$(dirname "$(realpath "$0")")/campus_scene.py" || exit 1
# The language model takes 2 of the 4 GB; Ollama loads it again when Nico needs it.
command -v ollama >/dev/null && ollama stop qwen2.5:3b 2>/dev/null
opener=$(ls "$ISAAC"/extscache/omni.usd-*/scripts/open_stage.py | head -1)
exec "$ISAAC/isaac-sim.sh" --exec "$opener $SCENE" \
    --/app/scripting/ignoreWarningDialog=true --/plugins/carb.tasking.plugin/threadCount=6 \
    --/rtx/post/aa/op=2 --/rtx/post/dlss/execMode=0 --/rtx/reflections/enabled=false \
    --/rtx/indirectDiffuse/enabled=false --/rtx/translucency/enabled=false --/rtx/ambientOcclusion/enabled=false \
    --/rtx-transient/resourcemanager/enableTextureStreaming=true \
    --/rtx-transient/resourcemanager/texturestreaming/memoryBudget=0.1 "$@"
