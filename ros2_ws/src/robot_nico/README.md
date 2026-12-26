# robot_nico

Paquete principal de Nico: decide qué misión toca, mueve al robot y ayuda en los cruces. La visión general está en el
[README del repositorio](../../../README.md).

## Estructura

| Carpeta | Contenido |
|---|---|
| `src/`, `include/` | Orquestador (máquina de estados), ejecutable principal y emulador de GPS, en C++ |
| `scripts/` | Nodos de Python. Los `*_core.py` son la lógica sin ROS, que es la que se prueba |
| `behaviors/` | Árboles de comportamiento |
| `config/` | Nav2, localización, cruces, anillo, objetos y lugares |
| `launch/` | Lanzadores |
| `tests/` | `test_*.py`: unitarias. `check_*.py`: bancos con ROS y un robot simulado sin físicas |
| `docs/` | Guías de cada parte |

## Nodos principales

| Nodo | Función |
|---|---|
| `robot_nico_main` | Orquestador: espera una petición y lanza el árbol que toca |
| `motion_gate.py` | Único que publica en `/cmd_vel`: arbitra, frena ante obstáculos y atiende la parada |
| `pseudo_guided.py` | Convierte el joystick del anillo en objetivos cortos |
| `navigate_outdoor_route_server.py` | Lleva a Nav2 por una ruta en la calle, mapa a mapa |
| `crossing_perception.py`, `vehicle_monitor.py`, `crossing_scan.py` | Pasos de cebra, semáforos, coches y barrido a los lados |
| `crossing_supervisor.py` | Decide cuándo se puede ofrecer cruzar y espera a la persona |
| `object_detector.py`, `object_*_localizer.py` | Detectan objetos y los sitúan en 3D |
| `intent_service.py` | Clasifica la petición de voz |
| `route_announcer.py`, `describe_scene.py` | Avisos de ruta y descripción de la escena |

## Lanzadores

| Lanzador | Para qué |
|---|---|
| `robot_nico_services` | Voz |
| `robot_nico_outdoor` | Nico completo en la calle |
| `go2_isaac_nav2`, `supervised_navigation` | Interior, sin cruces y con cruces |
| `object_perception` | Detección de objetos |
| `go2_real` | Robot real, **sin probar** |

## Guías

- [Anillo, parada y modo pseudo-guiado](docs/supervised_navigation.md)
- [Cruces](docs/crossing_perception.md)
- [Buscar un objeto](docs/object_navigation.md)
- [Localización exterior](docs/outdoor_localization.md) y [mapas de una ruta](docs/outdoor_route_maps.md)
- [Pausar una ruta](docs/navigation_pause.md)
- [Robot real](docs/real_robot.md)
- [Usar comportamientos de otros paquetes](docs/reusable_behaviors.md)

## Pruebas

```bash
cd tests
python3 -m pytest -q
```
