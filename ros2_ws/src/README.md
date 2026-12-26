# Paquetes de ROS 2

| Paquete | Qué hace | Origen |
|---|---|---|
| [`robot_nico`](robot_nico) | Misiones, control del movimiento, cruces, percepción y rutas | Propio, sobre la plantilla [`dummy_robot`](https://github.com/geriabot/dummy_robot) |
| [`nico_gazebo`](nico_gazebo) | El Go2 en Gazebo Harmonic, con los mismos temas y marcos que en Isaac Sim | Propio |
| [`nico_wakeword`](nico_wakeword) | Detector de «Oye, Nico» | Propio |
| [`go2_cmdvel_controller`](go2_cmdvel_controller) | Marcha del Go2 simulado: de `/cmd_vel` a las articulaciones | Propio |
| [`map_creator_interfaces`](map_creator_interfaces) | Acción `GenerateCostmap` | Propio |
| [`outdoor_navigation_interfaces`](outdoor_navigation_interfaces) | Acción `NavigateOutdoorRoute` | Propio |
| [`simple_hri`](simple_hri) | Servicios de voz | Adaptado de [rodperex/simple_hri](https://github.com/rodperex/simple_hri) (`2d4565c`) |
| [`social_bt_nodes`](social_bt_nodes) | Nodos de los árboles de comportamiento | Adaptado de [rodperex/social_bt_nodes](https://github.com/rodperex/social_bt_nodes) (`aa7dff5`) |
| `thirdparty/` | Código de terceros sin copiar aquí | Lo descarga `scripts/terceros.sh` |

## Cambios en los paquetes adaptados

**`simple_hri`**

- Servicios nuevos: transcripción, extracción, voz y análisis de imagen con Gemini; voz con Piper y Kokoro; extracción con DialoStack, y análisis de
  imagen con Hugging Face.
- Transcripción local con `faster-whisper` cuando Gemini no responde.
- El servicio de Whisper publica cuándo está escuchando, para que «Oye, Nico» no salte con la propia respuesta.

**`social_bt_nodes`**

- Nodos nuevos para rutas exteriores, búsqueda y aproximación a objetos, cruces, palabra clave y análisis de imagen.
- Objetivos que se pueden pausar y cancelar, para que la parada y el modo pseudo-guiado retengan una misión sin perderla.
- Los nodos de posturas y LED del robot NAO no se compilan.

## Cambios al resto del código de terceros

Son pequeños y están en [`patches`](../../patches):

| Parche | Qué cambia |
|---|---|
| `behavior_architecture` | Compila sin el planificador LLM, admite dos resultados iguales seguidos y permite callar el registro de los árboles |
| `DialoStack` | Usa `qwen2.5:3b` con temperatura 0 y arranca aunque falle el SDK de Gemini |
| `go2_driver` | Para el robot si deja de recibir `cmd_vel` y publica la odometría de forma continua |
