# Campus de Fuenlabrada (URJC) y alrededores

Mapa de 2 × 2 km para **Gazebo Harmonic** (ROS 2 Jazzy) e **Isaac Sim 6**, con 34 coches, 24 peatones y 6 cruces con semáforo. El detalle completo (bordillos, marcas viales, mobiliario) cubre el campus y las calles que lo rodean, 1,0 × 1,2 km; el resto son edificios y árboles sobre la ortofoto.

## Uso

```bash
gazebo/lanzar.sh                 # Gazebo; -s para ir sin ventana
gazebo/kobuki.sh                 # el Kobuki de ros2_ws delante de la biblioteca (gui:=false sin ventana)
isaac/lanzar.sh --ros            # Isaac Sim con temas ROS 2
isaac/lanzar.sh --poca-vram      # con menos de unos 3 GB de VRAM libres
```

También se puede abrir `isaac/urjc_fuenlabrada.usda` en Isaac y pulsar Play: el tráfico arranca solo (Isaac puede pedir permiso para ejecutar el script).

### Meter el campus en otra escena de Isaac

```python
stage.DefinePrim('/World/Campus').GetReferences().AddReference('.../isaac/urjc_fuenlabrada.usda')
```

Al pulsar Play se mueve solo y toma como obstáculos las articulaciones (robots) que haya en la escena. Para moverlo desde un script propio:

```python
stage.GetPrimAtPath('/World/Campus').GetAttribute('omni:scripting:scripts').Set([])   # quita el arranque automático
from campus_controller import CampusController        # carpeta isaac/ en sys.path
campus = CampusController(stage, '/World/Campus', robots=['/World/Go2/Geometry/base'])
campus.update(tiempo_simulado)                        # en cada fotograma
```

## Semáforos

En los dos simuladores, y con los mismos nombres:

| Tema | Tipo | Contenido |
|---|---|---|
| `/campus/traffic_lights` | `std_msgs/String` (JSON) | estado para vehículos y peatones de cada cruce |
| `/campus/force_signal` | `std_msgs/String` | `cruce peatones`, `cruce vehiculos` o `cruce auto`; `todos` vale como cruce |

```bash
ros2 topic pub -t 2 /campus/force_signal std_msgs/msg/String '{data: "molino_entrada_campus peatones"}'
```

Al forzar un estado se respetan el ámbar, el parpadeo y el despeje. En Gazebo son temas de Gazebo; `kobuki.sh` ya lanza el puente. Con otro robot:

```bash
ros2 run ros_gz_bridge parameter_bridge '/campus/traffic_lights@std_msgs/msg/String[gz.msgs.StringMsg' '/campus/force_signal@std_msgs/msg/String]gz.msgs.StringMsg'
```

Los coches ceden en los pasos sin semáforo, respetan las glorietas y frenan ante el robot (en Gazebo, ante cualquier modelo móvil).

## Configuración

- `config/traffic.json`: cruces, tiempos, número de coches y peatones, semilla. `signals_enabled: false` deja los semáforos en ámbar intermitente.
- Los tiempos y los cruces se copian a `config/network.txt`, así que después de cambiar el JSON hay que ejecutar `./regenerar.sh` (1-2 minutos).

## Coordenadas

Metros, x este, y norte. El origen es UTM 30N (EPSG:25830) **430300, 4459500**, es decir 40.2830839, -3.8199359. z = 0 es la cota del terreno en ese punto. El mundo de Gazebo lleva `spherical_coordinates` con ese origen y el giro de 0,53° entre el norte UTM y el geográfico.

## Qué es real y qué no

- **Reales**: relieve (MDT de 5 m), calles, caminos y pasos de peatones (OSM), plantas y alturas de los edificios (Catastro y LiDAR), posición de los árboles (LiDAR y ortofoto).
- **Los semáforos no existen**: OSM no tiene ninguno a menos de unos 900 m del campus. Los 6 cruces están sobre pasos de peatones que sí existen.
- **Aproximado**: las fachadas (imitan fotos del campus, pero no son una copia ventana a ventana), los coches aparcados, el mobiliario, las especies de los árboles y algunos pasos de cebra añadidos donde un camino cruza una calle.
- Los interiores no están modelados.

## Pruebas

```bash
python3 tests/test_traffic.py    # 100 minutos simulados: choques, atropellos, rojos, atascos
python3 tests/test_signals.py    # órdenes al azar a los semáforos
~/isaac-sim-standalone-6.0.1-linux-x86_64/python.sh tests/isaac_check.py fisica    # o play, o referencia
```

`tests/gz_signals.py` necesita el mundo de Gazebo en marcha.

## Carpetas

`gazebo/` e `isaac/` son las escenas y comparten `textures/`, `engine/` (motor de tráfico en C++) y `config/`: hay que mover la carpeta entera. `data/`, `tools/` y `build/` solo hacen falta para regenerar.

## Créditos y licencias

- © colaboradores de OpenStreetMap, ODbL.
- Ortofoto PNOA, MDT y LiDAR: © Instituto Geográfico Nacional, CC BY 4.0 (scne.es).
- Edificios: Dirección General del Catastro.
- Personas: Microsoft Rocketbox, MIT.
- Coches: OpenRobotics en Gazebo Fuel, CC0.
- Materiales: ambientCG, CC0. Cielo: Poly Haven, CC0.
