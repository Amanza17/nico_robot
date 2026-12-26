# Controlador analítico Go2: `/cmd_vel` -> `/joint_command`

Este nodo genera un trote diagonal, calcula una trayectoria cartesiana para cada
pie y aplica cinemática inversa de 3 GDL para publicar las 12 posiciones en un
`sensor_msgs/msg/JointState`.

No reutiliza directamente el checkpoint PPO del repositorio: esa política necesita
como entrada velocidades de base, gravedad proyectada, posiciones/velocidades de
las articulaciones y la acción anterior, datos internos del entorno IsaacLab. Este
nodo es autónomo y sólo necesita `geometry_msgs/msg/Twist`.

## Compilar y ejecutar

Desde un workspace ROS 2 (puedes enlazar o copiar esta carpeta dentro de `src`):

```bash
colcon build --packages-select go2_cmdvel_controller --symlink-install
source install/setup.bash
ros2 launch go2_cmdvel_controller controller.launch.py
```

Prueba conservadora:

```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.20}, angular: {z: 0.0}}" -r 10
```

Antes de habilitar física, verifica:

```bash
ros2 topic type /joint_command
ros2 topic echo /joint_command --once
```

El receptor debe esperar `sensor_msgs/msg/JointState` y usar `name` para asociar
cada posición. Si los nombres, el orden o los ejes de tu USD difieren, modifica
`config/go2.yaml`, especialmente `joint_names`, `joint_signs` y `joint_offsets`.
Empieza con el robot suspendido o con gravedad desactivada y velocidades pequeñas.
