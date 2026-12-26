# Loranca (Fuenlabrada)

Mapa de 2 × 2 km para **Gazebo Harmonic** (ROS 2 Jazzy) e **Isaac Sim 6**, con 44 coches y 32 peatones en movimiento y el cruce con semáforos de Dolores Ibárruri con la avenida de la Fraternidad. El detalle completo (bordillos, marcas viales, tapias, mobiliario) cubre todo el barrio dentro del anillo de glorietas, el parque del Lago y Plaza Loranca 2; el resto son edificios y árboles sobre la ortofoto.

## Uso

```bash
gazebo/lanzar.sh                 # Gazebo; -s para ir sin ventana
gazebo/kobuki.sh                 # el Kobuki de ros2_ws en la acera del cruce (gui:=false sin ventana)
isaac/lanzar.sh --ros            # Isaac Sim con temas ROS 2
isaac/lanzar.sh --poca-vram      # con menos de unos 3 GB de VRAM libres
```

También se puede abrir `isaac/loranca.usda` en Isaac y pulsar Play: el tráfico arranca solo (Isaac puede pedir permiso para ejecutar el script).

### Meter el barrio en otra escena de Isaac

```python
stage.DefinePrim('/World/Loranca').GetReferences().AddReference('.../isaac/loranca.usda')
```

Al pulsar Play se mueve solo y toma como obstáculos las articulaciones (robots) que haya en la escena. Para moverlo desde un script propio:

```python
stage.GetPrimAtPath('/World/Loranca').GetAttribute('omni:scripting:scripts').Set([])   # quita el arranque automático
from loranca_controller import LorancaController       # carpeta isaac/ en sys.path
barrio = LorancaController(stage, '/World/Loranca', robots=['/World/Go2/Geometry/base'])
barrio.update(tiempo_simulado)                         # en cada fotograma
```

## Semáforos

Los temas se llaman igual que en el mapa del campus (`../urjc_fuenlabrada`), así que el mismo código del robot vale para los dos:

| Tema | Tipo | Contenido |
|---|---|---|
| `/campus/traffic_lights` | `std_msgs/String` (JSON) | estado para vehículos y peatones de cada calle |
| `/campus/force_signal` | `std_msgs/String` | `calle peatones`, `calle vehiculos` o `calle auto` |

Las calles son `dolores_ibarruri` y `avenida_fraternidad`: `peatones` abre el paso para **cruzar esa calle** a pie.

```bash
ros2 topic pub -t 2 /campus/force_signal std_msgs/msg/String '{data: "dolores_ibarruri peatones"}'
```

Las dos calles comparten reloj: dar verde a una cierra la otra, siempre con ámbar, parpadeo y despeje. `todos` equivale a dar la orden a `dolores_ibarruri`. El semáforo obliga a los coches que entran en el cruce; los que salen girando ceden a quien esté cruzando.

En Gazebo son temas de Gazebo; `kobuki.sh` ya lanza el puente. Con otro robot:

```bash
ros2 run ros_gz_bridge parameter_bridge '/campus/traffic_lights@std_msgs/msg/String[gz.msgs.StringMsg' '/campus/force_signal@std_msgs/msg/String]gz.msgs.StringMsg'
```

## Memoria

Gazebo con cámaras ocupa unos 1,6 GB de VRAM. Isaac necesita unos 6 GB de RAM: con 16 GB no conviene abrir los dos simuladores, ni dos Isaac, a la vez.

## Configuración

- `config/traffic.json`: tiempos, número de coches y peatones, semilla y `focus` (x, y, radio de la zona con más gente). `signals_enabled: false` deja los semáforos en ámbar intermitente.
- `config/carteles.json`: carteles de colegios y edificios públicos.
- Después de cambiar algo hay que ejecutar `./regenerar.sh`.

## Coordenadas

Metros, x este, y norte. El origen es **40.298871, -3.837774**, el mismo que usan los launch de `robot_nico` (UTM 30N 428800, 4461267). z = 0 es la cota del terreno en ese punto. El norte del mapa es el de la cuadrícula UTM, girado 0,54° respecto al geográfico; `spherical_coordinates` lo tiene en cuenta (`heading_deg`), y sin eso el GPS se iría unos 7 m a 700 m del origen.

## Qué es real y qué no

- **Reales**: relieve (MDT de 5 m), calles, pasos de peatones, tapias, lago y aparcamientos (OSM), plantas y alturas de los edificios (Catastro y LiDAR), posición de la mayoría de los árboles (LiDAR y ortofoto), y **el cruce con semáforos, el único que OSM recoge en el barrio**. Los tiempos de las fases son inventados.
- **Aproximado**: las fachadas (imitan los materiales del barrio, no son una copia ventana a ventana), qué ladrillo lleva cada edificio, las especies de los árboles, los coches aparcados, el mobiliario que OSM no recoge y el texto de los carteles.
- El agua del lago es una superficie: no hay fondo ni física de agua.
- El puente de la avenida de la Fraternidad sobre el lago está hecho como un dique: la calzada va a su cota, pero no se puede pasar por debajo.
- Los interiores no están modelados.

## Pruebas

```bash
python3 tests/test_traffic.py    # 100 minutos simulados: choques, atropellos, rojos, atascos
python3 tests/test_signals.py    # órdenes al azar a los semáforos; las dos calles nunca abiertas a la vez
~/isaac-sim-standalone-6.0.1-linux-x86_64/python.sh tests/isaac_check.py fisica    # o play, o referencia
tests/gz_vistas.sh 55 cruce:176,-12,3,215,2,2      # capturas de Gazebo sin ventana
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
