# Referencia de comandos

Todo lo que se puede lanzar por separado, con sus claves, y cómo diagnosticarlo. Para el arranque normal basta la
[guía corta](comandos.md).

## Preparar cada terminal

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Después de compilar, volver a ejecutar `source install/setup.bash`.

Evitar el entorno Conda `wakeWord` al ejecutar nodos ROS: los ejecutables
Python del workspace usan `/usr/bin/python3` (Python 3.12).

## Instalación

Está en el [README](../README.md#instalación): `scripts/instalar.sh` descarga el código de terceros, instala las dependencias y compila.

Después de cambiar código C++, interfaces o añadir ficheros, recompila solo ese paquete:

```bash
cd ~/nico_robot/ros2_ws
colcon build --symlink-install --packages-select robot_nico
source install/setup.bash
```

### Dependencias opcionales

Los servicios que no usa el arranque normal piden paquetes que `requirements.txt` no instala:

| Servicio | Paquete de Python |
|---|---|
| `tts_service_local`, `yesno_service_local`, `extract_service_local` | `torch`, `transformers`, `scipy` |
| `stt_service_local` | `openai-whisper` |
| `stt_service`, `extract_service`, `yesno_service` | `openai` |
| `extract_service_hugg`, `analyze_image_service` | `huggingface-hub`, `pillow` |
| `tts_service` | `google-cloud-texttospeech` |
| `tts_service_kokoro` | `kokoro` |

## Tokens y credenciales

No guardar tokens reales en este archivo, YAML, código ni commits. Hay que
exportarlos en la terminal que ejecutará el servicio.

### Hugging Face

Necesario para `extract_service_hugg` y `analyze_image_service`:

```bash
export HF_TOKEN='hf_TU_TOKEN'
test -n "$HF_TOKEN" && echo "HF_TOKEN configurado"
```

### OpenAI

Necesario para las variantes `stt_service`, `extract_service` y
`yesno_service`:

```bash
export OPENAI_API_KEY='sk-TU_TOKEN'
```

### Planificador LLM

Exportar solo la variable del proveedor configurado en el YAML:

```bash
export GEMINI_API_KEY='TU_TOKEN'
export OPENAI_API_KEY='sk-TU_TOKEN'
```

### Google Cloud TTS

Solo para `tts_service`:

```bash
export GOOGLE_APPLICATION_CREDENTIALS='/ruta/credenciales-google.json'
```

La alternativa recomendada sin Google Cloud es `tts_service_local`.

Para persistir una variable, añadir manualmente su `export` a `~/.bashrc` y
ejecutar:

```bash
source ~/.bashrc
```

## Arranque habitual completo

Usar una terminal distinta para cada bloque. Sirve para interior; en la calle, seguir la [guía corta](comandos.md).

### Terminal 1: servicios HRI

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export GEMINI_API_KEY='TU_TOKEN'
ros2 launch robot_nico robot_nico_services.launch.py
```

Inicia Ollama, el gestor de modelos de DialoStack, la voz de Piper, `sound_play`, la transcripción con Gemini (o local si no
responde), los dos clasificadores de peticiones y la descripción de escenas.

### Terminal 2: wakeword

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch nico_wakeword wakeword.launch.py \
  model_path:="$PWD/src/nico_wakeword/config/mi_modelo.onnx"
```

Con el modelo alternativo:

```bash
ros2 launch nico_wakeword wakeword.launch.py \
  model_path:="$PWD/src/nico_wakeword/config/oye_nico.onnx"
```

El `.onnx.data` debe estar junto al `.onnx`, pero no se pasa como argumento.

Para cambiar umbral o micrófono:

```bash
ros2 run nico_wakeword wakeword_node --ros-args \
  -p model_path:="$PWD/src/nico_wakeword/config/oye_nico.onnx" \
  -p threshold:=0.5 \
  -p device:=-1
```

### Terminal 3: cámara

El servicio visual escucha por defecto `/rgbd_camera/image`:

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
./scripts/pub_cam.py --camera 0 --topic /rgbd_camera/image --rate 10
```

### Terminal 4: main

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run robot_nico robot_nico_main
```

## Lanzamientos de Robot Nico

Ejecutable directo:

```bash
ros2 run robot_nico robot_nico_main
```

Launcher equivalente:

```bash
ros2 launch robot_nico robot_nico.launch.py
```

Misión normal (`dummy_mission.yaml`):

```bash
ros2 launch robot_nico robot_nico_mission_executor.launch.py
```

Misión con seguimiento:

```bash
ros2 launch robot_nico robot_nico_with_follow.launch.py
```

Los modos LLM siguientes vienen de la plantilla original y necesitan los paquetes `llm_planner` y `llm_bt_builder`, que este
repositorio no incluye. Con nodos ya arrancados:

```bash
ros2 launch robot_nico robot_nico_llm.launch.py
```

Modo LLM completo:

```bash
ros2 launch robot_nico robot_nico_llm.launch.py \
  launch_llm_nodes:=true
```

Con misión concreta y guardando los BT:

```bash
ros2 launch robot_nico robot_nico_llm.launch.py \
  mission_file:=waiter_mission.yaml \
  launch_llm_nodes:=true \
  save_exec:=true
```

### Navegación con anillo, cruces y objetos

El anillo se conecta por Bluetooth antes de lanzar. Botones: círculo/back paran, A confirma o
reanuda, B cambia al modo pseudo-guiado, C cancela, D describe el estado.
Detalles: `src/robot_nico/docs/supervised_navigation.md`.

Interior (Isaac Sim abierto):

```bash
ros2 launch robot_nico go2_isaac_nav2.launch.py          # sin cruces
ros2 launch robot_nico supervised_navigation.launch.py   # con cruces
ros2 launch robot_nico object_perception.launch.py       # búsqueda de objetos
ros2 launch robot_nico debug_object_navigation.launch.py target:=silla
```

Exterior completo (antes: Isaac Sim, OSRM, generador de mapas y servicios HRI). No lances además
`robot_nico_main`, ya va incluido:

```bash
ros2 launch robot_nico robot_nico_outdoor.launch.py city:=Fuenlabrada
```

Exige el anillo; para probar sin él, `require_ring:=false`.

O con botones, uno por pieza (Isaac, OSRM, mapas, voz, wakeword, GPS y Nico):

```bash
~/nico_robot/ros2_launcher_gui/exterior.sh
```

### Panel para lanzar y depurar

```bash
~/nico_robot/isaac_sim/nico_sim/panel.sh
```

Al abrirlo no arranca nada pesado. Las escenas «Ligero» no usan Isaac: robot sin física, y el semáforo, los coches y
los obstáculos los pones tú. Las de Isaac avisan antes de abrirse y se cierran solas si casi no queda memoria.
Lo mismo desde un terminal: `probar.sh voz|interior|cruce|mision|exterior|casa|semaforo|cede|calle [--anillo] [--voz] [--ventana]`.

- **voz**: sin robot. Hablas (o escribes) y ves la transcripcion, el JSON del clasificador, el de qwen y la decision
  final, y Nico contesta. Usa los mismos servicios que el robot. El audio se manda a Gemini (`GEMINI_API_KEY`).
- **exterior**: direccion (OpenStreetMap), ruta peatonal (OSRM en Docker, Comunidad de Madrid) y mapas reales; el robot
  y el LiDAR son simulados y no hay camara, asi que los pasos de cebra se ponen con un boton. Arranca y cierra OSRM solo.
  `probar.sh exterior --salida "lat, lon o direccion" --ciudad Fuenlabrada`
- **mision**: lo mismo con una ruta corta fija y sin internet.

En el robot, elige interior o exterior al arrancar la voz: `ros2 launch robot_nico robot_nico_services.launch.py entorno:=out`.

### Gazebo con el perro

Sustituye a Isaac Sim: mismos topics y marcos, con el controlador de marcha incluido.

```bash
~/nico_robot/isaac_sim/nico_sim/gazebo.sh            # Loranca, donde salía el perro en Isaac
~/nico_robot/isaac_sim/nico_sim/gazebo.sh semaforos  # Loranca, junto a los semáforos
~/nico_robot/isaac_sim/nico_sim/gazebo.sh campus     # campus de la URJC
~/nico_robot/isaac_sim/nico_sim/gazebo.sh llano      # suelo liso, para probar la marcha
```

Cierra antes Chrome y otros programas pesados. Si el equipo se calienta, añade `speed:=0.5`: todo va a cámara lenta, pero
se comporta igual. Se cargan 250 m de barrio alrededor del perro; para rutas más largas, `radius:=600` (0: entero).

Opciones: `gui:=false` (sin ventana), `camera:=no`, `lidar:=no`, `walk:=false` (sin controlador de marcha) y la salida
con `x:=`, `y:=`, `yaw:=`. Está listo cuando escribe `Perro listo: controladores activos`.
`extra:=$HOME/nico_robot/ros2_ws/src/nico_gazebo/config/acera_cortada.sdf` pone un contenedor que corta la acera de la
calle de salida: Nico para, mira y pide que pulses A para rodearlo por la calzada. C: «por aquí no».
Posición de salida para `/gps_location`: Loranca 40.3005840, -3.8391200; semáforos 40.2988017, -3.8354927; campus 40.2820057, -3.8195229.

```bash
ros2 control list_controllers     # los dos tienen que estar "active"
```

### Isaac Sim, repeticiones y robot real

Las nubes de puntos del LiDAR (4,5 MB) se pierden con la configuración de serie de DDS. Al cargar `install/setup.bash`
se elige solo el perfil correcto. **Abre Isaac Sim desde una terminal con el workspace cargado**, o exporta antes:

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=~/nico_robot/ros2_ws/src/robot_nico/config/fastdds_big_clouds.xml
```

Misiones completas en Isaac Sim, sin ventana y con vídeo (no guardan nada en tus escenas). Cierra antes otros
programas pesados: si la CPU se satura, Nav2 aborta.

```bash
cd ~/nico_robot/isaac_sim/nico_sim
python3 isaac_mission.py silla ~/nico_robot/resultados/isaac --object "una silla"
python3 city_walk.py calle ~/nico_robot/resultados/isaac 22     # calle real con Cesium, solo para ver
python3 isaac_mission.py cruce ~/nico_robot/resultados/isaac --street calle_ejemplo.json --limit 200 --wall 1100
./run_scene.sh --scene in --seconds 60 --gui      # solo la escena, con ventana
```

Repeticiones, fallos provocados, Monte Carlo y voz (desde `src/robot_nico/tests`, cada una con su dominio):

```bash
ROS_DOMAIN_ID=60 python3 repeat_closed_loop.py estop salida.json 10     # guided, crossing, search, faults
python3 montecarlo_crossing.py 400 > salida.json
python3 evaluate_voice.py salida.json ollama qwen2.5:3b voice_phrases_final.yaml   # los dos modelos; "solo" al final = solo qwen
python3 evaluate_intent.py            # solo el clasificador rapido, sin ROS
python3 check_voice_choice.py         # pregunta, "no", otra orden, "si"
python3 ../scripts/train_intent.py    # reentrenarlo (15 s) tras anadir frases en ese archivo
python3 evaluate_lights.py CARPETA_TEST salida.json
```

Robot real: leer primero `src/robot_nico/docs/real_robot.md`.

## Servicios independientes

### Sonido y TTS

```bash
ros2 run sound_play soundplay_node.py
ros2 run simple_hri tts_service_local
```

TTS con parámetros:

```bash
ros2 run simple_hri tts_service_local --ros-args \
  -p lang_code:=spa -p use_gpu:=false -p play_sound:=true
```

### STT

Whisper local:

```bash
ros2 run simple_hri stt_service_local
```

OpenAI:

```bash
export OPENAI_API_KEY='sk-TU_TOKEN'
ros2 run simple_hri stt_service
```

### Extracción

Hugging Face:

```bash
export HF_TOKEN='hf_TU_TOKEN'
ros2 run simple_hri extract_service_hugg
```

Hugging Face con modelo concreto:

```bash
ros2 run simple_hri extract_service_hugg --ros-args \
  -p model_id:='meta-llama/Meta-Llama-3-8B-Instruct'
```

Local:

```bash
ros2 run simple_hri extract_service_local
```

OpenAI:

```bash
export OPENAI_API_KEY='sk-TU_TOKEN'
ros2 run simple_hri extract_service
```

### Análisis de imagen

```bash
export HF_TOKEN='hf_TU_TOKEN'
ros2 run simple_hri analyze_image_service --ros-args \
  -p model_id:='Qwen/Qwen3-VL-30B-A3B-Instruct' \
  -p provider:=novita \
  -p image_topic:=/rgbd_camera/image
```

### Yes/No local

```bash
ros2 run simple_hri yesno_service_local
```

### Servicios que no deben usarse actualmente

`tts_service_hf` está registrado en `setup.py`, pero no existe
`simple_hri/tts_service_hf.py`; falla con `ModuleNotFoundError`.

`tts_service` requiere credenciales ADC de Google Cloud.

## Publicadores de prueba

Wakeword continua:

```bash
./scripts/pub_wakeword.py --word nico --rate 2
```

Posición GPS para `GetRoute` (`x` es longitud, `y` es latitud):

```bash
ros2 topic pub -r 1 /gps_location geometry_msgs/msg/Point \
  "{x: -3.7038, y: 40.4168, z: 0.0}"
```

## Diagnóstico

### Grafo ROS

```bash
ros2 node list
ros2 topic list
ros2 service list
ros2 service list | grep -E 'tts|stt|extract|analyze'
```

### Wakeword

```bash
ros2 topic info /speech_detect/wakeword --verbose
ros2 topic echo /speech_detect/wakeword
```

Debe aparecer `wakeword_node` como publicador y el nodo BT como suscriptor.

### Cámara

```bash
ros2 topic info /rgbd_camera/image --verbose
ros2 topic hz /rgbd_camera/image
```

### Interfaces

```bash
ros2 interface show speech_action_interfaces/msg/Wakeword
ros2 interface show simple_hri_interfaces/srv/AnalyzeImage
ros2 interface show simple_hri_interfaces/srv/Extract
```

### Micrófonos

```bash
arecord -l
/usr/bin/python3 -c "import sounddevice as sd; print(sd.query_devices())"
```

### Plugin BT

```bash
find install -name 'libsocial_bt_nodes_plugin.so'
ldd install/social_bt_nodes/lib/libsocial_bt_nodes_plugin.so
```

### Recompilar limpiamente un paquete

Sustituir `PAQUETE`:

```bash
rm -rf build/PAQUETE install/PAQUETE
colcon build --symlink-install --packages-up-to PAQUETE
source install/setup.bash
```

No borrar todo `build`, `install` y `log` salvo que sea necesario.
