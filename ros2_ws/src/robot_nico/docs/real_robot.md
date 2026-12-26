# Nico en el Go2 real

**Nada de esto se ha ejecutado todavía en el robot físico.** Está comprobado el arranque del
launch, los nodos con datos simulados y el driver con un robot ficticio. Haz las pruebas en orden, con
otra persona sujetando el mando de Unitree, y nunca con una persona ciega.

## Preparar

```bash
source /opt/ros/jazzy/setup.bash
source ~/nico_robot/ros2_ws/install/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=~/nico_robot/ros2_ws/src/robot_nico/config/fastdds_big_clouds.xml
ros2 launch robot_nico go2_real.launch.py --show-args   # lista de opciones
```

## Comprobar antes de moverlo

| Qué | Cómo | Debe salir |
|---|---|---|
| LiDAR | `ros2 topic hz /pointcloud` | Frecuencia estable; una pared a 1 m aparece a 1 m en RViz |
| Odometría | `ros2 topic hz /odom` | Publicación continua, no un solo mensaje |
| Transformadas | `ros2 run tf2_tools view_frames` | `World → odom → base → go2_camera` sin cortes |
| Cámara | `ros2 topic list` | Los temas RGB, profundidad y CameraInfo coinciden con los parámetros |
| Montaje de la cámara | Medir con cinta y pasar `camera_x`, `camera_z` y `camera_pitch` | Los valores de serie (0,30 m, 0,10 m, 0) son una suposición |
| Anillo | `ros2 topic echo /nico/ring/event` | Cada botón da su evento |
| Reloj | `use_sim_time` | `false` en todos los nodos |

## Orden de las pruebas

1. **Suspendido o tumbado:** envía 0,1 m/s y cierra de golpe `motion_gate`. El driver debe parar en unos 0,5 s.
   Repite cerrando Nav2, desconectando el LiDAR y apagando el anillo.
2. **Sala vacía a 0,2 m/s:** 20 paradas con círculo y con back. Mide tiempo y distancia con un vídeo.
3. **Calibrar:** pide 0,2, 0,4 y 0,6 m/s durante 3 m y compara con cinta. Compara también el giro.
4. **Mapa:** arranca con `localization:=slam` y guárdalo con `ros2 run nav2_map_server map_saver_cli -f mapa`; después usa
   `localization:=amcl map:=/ruta/mapa.yaml` y da la posición inicial en RViz.
5. **Trayectos cortos**, luego pseudo-guiado, luego búsqueda de objetos.
6. **Mirar a los lados en un cruce:** `/euler` puede exigir que el robot esté en modo `BalanceStand`. Pruébalo
   parado y con ángulos pequeños antes de usarlo en una misión.
7. **Calle:** solo percepción, sin cruzar. El sistema rechaza los cruces sin semáforo porque no ve
   lo bastante lejos. No subas `sensor_reach` para evitarlo si no has medido un alcance mayor.

## Lo que probablemente haya que ajustar

- `min_z` y `max_z` de `motion_gate` (franja del LiDAR que cuenta como obstáculo) y `max_speed`, según el montaje
  y la distancia de frenado medida. Las distancias de freno están en `scripts/motion_core.py`.
- Ruido de odometría en `config/go2_real_localization.yaml`.
- `sensor_reach` del supervisor, con la distancia real a la que se detecta un coche.

Graba cada sesión (`ros2 bag record -a -x '.*image_raw'` si falta disco): sirve para repetir la percepción sin el robot.

## Obstáculos, suelo y semáforos: parámetros que conviene revisar

- `/scan` lo publica `cloud_to_scan.py`, que estima el suelo en cada barrido. Parámetro `min_height` (0,12 m): lo que
  sobresale menos **no se ve**. Los huecos, bordillos descendentes y escaleras hacia abajo **no se detectan**: acompaña
  siempre al robot cerca de ellos.
- Antes de moverlo, abre RViz con `/scan` y el costmap local en un pasillo vacío. Si aparecen manchas en el suelo, sube
  `min_height`; si no aparece un objeto bajo, bájalo.
- `crossing_supervisor` ofrece cruzar con verde fijo (3 s observado, o recién cambiado desde el rojo) y nunca con verde
  intermitente. No sabe cuánto le queda: con 18 s fijos + 6 intermitentes y 11,6 s de cruce, el rojo llega a mitad de la calzada
  en un 31 % de los casos. Con `require_fresh_green: true` en
  `config/crossing.yaml` solo cruza si ha visto empezar el verde; `learn_green` mide además antes un verde completo.
- El parpadeo se mide en todas las imágenes; hacen falta al menos 8 por segundo. Probarlo antes con un semáforo real, sin cruzar.
- Sin semáforo solo ofrece cruzar si ha visto frenar y pararse un coche. No comprueba el otro carril.