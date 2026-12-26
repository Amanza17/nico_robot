# ROS2 Launcher GUI

Panel web local para lanzar comandos ROS2, ver que procesos han arrancado, consultar nodos/topics/servicios y relanzar componentes definidos de forma individual.

## Arranque

```bash
/usr/bin/python3 ros2_launcher_gui/server.py
```

Abre `http://127.0.0.1:8765`.

El servidor ejecuta los comandos desde `ros2_ws` y carga estos entornos, en este orden:

```bash
. /opt/ros/jazzy/setup.bash
. install/setup.bash
```

antes de cada comando.

## Pagina de exterior

```bash
ros2_launcher_gui/exterior.sh
```

Abre `http://127.0.0.1:8765/exterior.html`: un boton por cada pieza del sistema exterior, en orden. Los comandos estan
en `exterior.json` (`ready` es el texto del registro que indica que la pieza ya ha arrancado). Al cerrar el terminal se para todo lo lanzado.

El paso 1 es el simulador: Gazebo en Loranca (recomendado), Isaac Sim o Isaac con el campus. Con `sets`, un boton rellena
la posicion GPS de su escena al lanzarlo; `check` evita abrir dos veces lo que ya esta abierto.

## Configurar launchers

Edita `ros2_launcher_gui/config.json` o usa el formulario "Nuevo comando" de la interfaz.

Un launcher puede tener componentes con comando propio:

```json
{
  "id": "robot_nico_services",
  "name": "Robot Nico - servicios HRI",
  "command": "ros2 launch robot_nico robot_nico_services.launch.py",
  "components": [
    {
      "name": "stt_service_local",
      "command": "ros2 run simple_hri stt_service_local"
    }
  ]
}
```

Si `ros2 launch` informa que un proceso concreto muere, la GUI lo marca como `failed`. Si ese componente tiene `command`, aparece el boton "Relanzar solo este".

## Limitacion importante

ROS2 `launch` no ofrece una forma universal de relanzar desde fuera un nodo hijo con todos sus parametros originales. Por eso la GUI relanza componentes usando el comando individual configurado en `components`. Para launchers complejos con parametros, anade ahi el `ros2 run ... --ros-args ...` exacto de cada nodo que quieras poder recuperar por separado.
