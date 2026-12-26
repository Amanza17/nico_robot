# Comandos para lanzar a Nico

Guía corta para el día a día. La instalación está en el [README](../README.md) y los servicios sueltos, claves y diagnóstico en la
[referencia](referencia.md). Los comandos suponen que el repositorio está en `~/nico_robot`; si no, cambia la ruta.

## Lo más fácil: la página con botones

```bash
~/nico_robot/ros2_launcher_gui/exterior.sh
```

Abre `http://127.0.0.1:8765/exterior.html`. Pulsa los pasos en orden, esperando a que cada uno diga que está listo.
Al cerrar ese terminal se para todo lo lanzado.

## A mano: exterior completo en Gazebo

Un terminal por paso, en este orden. **Al abrir cada terminal**, pega primero esto:

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

| Paso | Qué es | Está listo cuando dice |
|---|---|---|
| 1 | Simulador con el perro | `Perro listo` |
| 2 | Rutas a pie | `waiting for requests` |
| 3 | Generador de mapas | `generate_costmap lista` |
| 4 | Voz | `LLM Manager ready` |
| 5 | «Oye, Nico» | `Escuchando` |
| 6 | Posición de salida | `publishing #` |
| 7 | Nico | `Outdoor route server ready` |

**1. Simulador** (elige uno)

```bash
# Loranca, saliendo desde la acera y con barrio suficiente para llegar a la farmacia
~/nico_robot/isaac_sim/nico_sim/gazebo.sh loranca x:=-112.4 y:=193.4 radius:=450 speed:=0.5

# Loranca, junto a los semáforos
~/nico_robot/isaac_sim/nico_sim/gazebo.sh semaforos speed:=0.5

# Campus de la URJC
~/nico_robot/isaac_sim/nico_sim/gazebo.sh campus speed:=0.5
```

Añade `gui:=false` para que vaya sin ventana y gaste menos.

**2. Rutas a pie**

```bash
docker run --rm -i --name osrm_madrid -p 5001:5000 -v "$HOME/nico_robot/osm-foot:/data:ro" \
  osrm/osrm-backend osrm-routed --algorithm mld /data/madrid-latest.osrm
```

**3. Generador de mapas**

```bash
python3 ~/nico_robot/map_creator/action_server_map.py
```

**4. Voz**

```bash
ros2 launch robot_nico robot_nico_services.launch.py entorno:=out
```

**5. «Oye, Nico»**

```bash
ros2 launch nico_wakeword wakeword.launch.py model_path:=$PWD/src/nico_wakeword/config/oye_nico.onnx
```

**6. Posición de salida** (la del sitio que elegiste en el paso 1)

```bash
# Loranca
ros2 topic pub --rate 2 /gps_location geometry_msgs/msg/Point "{x: -3.8391200, y: 40.3005840, z: 0.0}"
# Semáforos
ros2 topic pub --rate 2 /gps_location geometry_msgs/msg/Point "{x: -3.8354927, y: 40.2988017, z: 0.0}"
# Campus
ros2 topic pub --rate 2 /gps_location geometry_msgs/msg/Point "{x: -3.8195229, y: 40.2820057, z: 0.0}"
```

**7. Nico, siempre el último**

```bash
ros2 launch robot_nico robot_nico_outdoor.launch.py city:=Fuenlabrada require_ring:=false   # sin anillo
ros2 launch robot_nico robot_nico_outdoor.launch.py city:=Fuenlabrada require_ring:=true    # con anillo
```

Para parar: `Ctrl+C` en cada terminal, empezando por el 7.

## Qué decirle

Di «Oye, Nico», espera a que conteste y pide:

| Modo | Frase de ejemplo |
|---|---|
| Guiado | «Llévame a la farmacia» |
| Pseudo-guiado | «Pon el modo pseudo guiado» (o botón B) |
| Búsqueda + guiado | «Busca un banco» |
| Detección de objetos | «¿Qué objetos tienes delante?» |
| Reconocimiento | «Descríbeme lo que ves» |
| Reposo | «Quédate quieto» |

## Anillo, o los mismos botones desde un terminal

| Botón | Qué hace | Sin anillo |
|---|---|---|
| Círculo o back | **Parada de emergencia** | `stop` |
| A | Confirmar que se cruza, o seguir tras una parada | `confirm` |
| B | Entrar o salir del pseudo-guiado | `mode` |
| C | Cancelar el destino | `cancel` |
| D | Decir en qué estado está | `describe` |

```bash
ros2 topic pub --once /nico/control std_msgs/msg/String "{data: stop}"
```

## Semáforos: esperar siempre a un verde nuevo

En [`crossing.yaml`](../ros2_ws/src/robot_nico/config/crossing.yaml), cambia el valor y reinicia el paso 7.
**Aviso:** con `true`, en la prueba de Gazebo Nico se quedó esperando sin cruzar. Falta arreglarlo; de momento, déjalo en `false`.

```yaml
require_fresh_green: true    # solo cruza si ha visto empezar el verde
require_fresh_green: false   # también con un verde ya empezado (valor actual)
```

## Interior

Con Isaac Sim abierto y la escena en marcha:

```bash
ros2 launch robot_nico go2_isaac_nav2.launch.py                         # navegación
ros2 launch robot_nico object_perception.launch.py                      # detección de objetos
ros2 launch robot_nico debug_object_navigation.launch.py target:=silla  # buscar una silla e ir hasta ella
```

## Probar sin simulador pesado

```bash
~/nico_robot/isaac_sim/nico_sim/panel.sh           # panel de pruebas ligeras
~/nico_robot/isaac_sim/nico_sim/probar.sh voz      # solo voz y elección de modo
~/nico_robot/isaac_sim/nico_sim/probar.sh cruce    # solo un cruce
```

## Si algo va mal

```bash
free -h                                          # para el paso 1 hacen falta 6 GB libres; mejor 8,5
timeout 30 fastdds shm clean                     # libera restos de programas de ROS cerrados
ros2 control list_controllers                    # los dos tienen que estar "active"
ros2 topic echo --once --full-length /nico/motion/state      # quién mueve a Nico y qué lo frena
ros2 topic echo --once --full-length /nico/crossing/status   # por qué espera en un cruce
```

- **«Ya hay un Gazebo abierto»**: cierra el otro antes. Gazebo e Isaac tampoco pueden estar abiertos a la vez.
- **El portátil se calienta o va a tirones**: usa `speed:=0.35` y `gui:=false`, y cierra Chrome y VS Code.
- **Tras cambiar código C++ o añadir archivos**: `colcon build --symlink-install --packages-select robot_nico`.

## Pruebas

```bash
cd ~/nico_robot/ros2_ws/src/robot_nico/tests
python3 -m pytest -q                              # unitarias
python3 check_closed_loop.py crosswalk            # un cruce con semáforo, sin simulador
python3 check_blocked_pavement.py street_zebras   # acera cortada: cruza por las cebras
python3 check_outdoor_mission.py                  # misión exterior corta
```

## Robot real

**Todavía no se ha probado en el robot.** Lee antes [real_robot.md](../ros2_ws/src/robot_nico/docs/real_robot.md): lleva el orden de las pruebas y
lo que hay que medir.

```bash
source ~/nico_robot/ros2_ws/install/setup.bash
ros2 launch robot_nico go2_real.launch.py --show-args   # solo enseña las opciones
```
