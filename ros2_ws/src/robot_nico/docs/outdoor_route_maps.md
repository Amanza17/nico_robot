# Mapas de una ruta exterior

`navigate_outdoor_route_server.py` recibe la ruta de `GetRoute` como JSON
`[[lon, lat], ...]`. Tambien admite `lon,lat;lon,lat` para pruebas CLI.
Calcula las distancias geograficas aproximadas (Haversine, metros) entre puntos
consecutivos y su media aritmetica, incluyendo los segmentos de distancia cero.
Rechaza rutas con menos de dos puntos o con todos los puntos iguales.

Solicita un mapa por CADA punto recibido, sin limite de tres mapas. El radio es
`1.15 * max(distancia(i, i+1), distancia(i, i+2))`: alcanza los dos puntos
siguientes con un 15% de margen, incluso si el intermedio queda mas lejos por
una curva. El penultimo usa solo el siguiente y el ultimo reutiliza el radio
anterior. Para puntos repetidos sin alcance positivo se reutiliza el radio
anterior (o 1 m si es el primero); el radio minimo es 1 m. La media se conserva
solo como estadistica y ya no determina el radio.
El generador recibe el rectangulo que encierra ese circulo. Primero se solicita
una cache comun de OSM y ortofoto para la envolvente de TODOS los mapas con margen.
Despues se generan secuencialmente con `/generate_costmap`, leyendo y recortando
esa cache local. No se hacen peticiones de red durante los recortes. Una cache
incompleta o que no cubre el mapa produce error, sin descargas implicitas.
La ortofoto se descarga en bloques de hasta 1024 x 1024 y se escribe por ventanas
en un GeoTIFF con bloques internos, sin reservar una imagen de toda la ruta.
La precarga puede superar 16 millones de celdas; el limite sigue aplicando a cada
mapa individual. Se muestra el bloque actual/total. El manifiesto se publica solo
al terminar todos los bloques y los recortes posteriores leen desde disco.

## Lanzamiento

Con el entorno ROS del workspace cargado, arrancar el generador en una terminal:

```bash
source ~/nico_robot/ros2_ws/install/setup.bash
/usr/bin/python3 ~/nico_robot/map_creator/action_server_map.py
```

Mantener OSRM e Isaac activos y arrancar la localizacion exterior:

```bash
ros2 launch robot_nico outdoor_localization.launch.py
```

El debug usa su GPS `/outdoor/gps/location` como origen de ruta. Puede cambiarse
con `gps_point_topic:=/gps_location` para un publicador externo, siempre que el
origen coincida con el GPS de localizacion. En otra terminal:

```bash
source ~/nico_robot/ros2_ws/install/setup.bash
ros2 launch robot_nico debug_outdoor_route.launch.py
```

Cambiar el destino de los mapas:

```bash
ros2 launch robot_nico debug_outdoor_route.launch.py output_root:=/tmp/mapas_rutas
```

## Archivos

Por defecto se guardan en `~/.ros/outdoor_routes/<uuid-de-ruta>/`:

```text
route.json
map_001/costmap_nav2.yaml
map_001/costmap_nav2.png
map_002/costmap_nav2.yaml
map_002/costmap_nav2.png
...
```

El manifiesto contiene distancias, radio, coordenadas, cobertura y estado de cada
mapa. Los YAML usan imagenes relativas a su propia carpeta. El generador conserva
sus originales y logs en `map_creator/output_actions/<uuid-de-mapa>/`.
La precarga guarda `route_cache/osm.geojson`, `pnoa.tif` (si se usa ortofoto) y
`cache.json` en la carpeta de su goal; `route.json` indica `cache_path`.
Los mapas conservan el origen UTM del generador. Al finalizar todos los mapas,
el servidor publica el YAML de map_001 en `/outdoor/first_map` (transient local).
El debug configura map_server y activa Nav2, sin mandar ningun objetivo.

## Primer mapa y RViz

Para cargar directamente un mapa ya generado, saltando el BT y la generacion:

```bash
ros2 launch robot_nico debug_outdoor_route.launch.py map:=/ruta/map_001/costmap_nav2.yaml
```

La localizacion exterior debe estar activa, con origen GPS y zona UTM coherentes
con ese mapa. Esperar `Nav2 ready`. En RViz usar Fixed Frame `outdoor_map`, anadir
Map con topic `/map` y durabilidad Transient Local, y usar `Nav2 Goal`.
El mapa se publica en `utm`; RViz lo transforma al frame local para visualizarlo.
Nav2 usa global_costmap en `utm`, local_costmap en `outdoor_odom`, lidar en
`/go2/lidar/points`, odometria `/outdoor/odometry/local` y salida `/cmd_vel`.
Se pueden cambiar `pointcloud_topic` y `cmd_vel_topic` en el launch.

El adaptador `outdoor_isaac_tf.py` publica outdoor_odom -> World a partir de las
poses simultaneas de la base fisica y la base de localizacion, conectando los
sensores de Isaac a la cadena UTM sin republicar World -> base. Solo usarlo con
la configuracion de prueba World/base/outdoor_odom/outdoor_base; si ya existe
esa transformacion, desactivarlo con `align_isaac_tf:=false`.
No lanzar otro Nav2 o map_server al mismo tiempo. No se cambian mapas
automaticamente y el BT no envia objetivos de movimiento.

Parametros del servidor: `output_root`, `map_action_name`, `resolution` (0.25 m),
`use_satellite` (true), `expansion_m` (3 m, expansion de candidatos transitables
del generador, no del radio), `map_timeout` (660 s por mapa), `cache_timeout`
(1860 s para la precarga) y `server_timeout`
(10 s). Solo acepta una ruta simultanea; propaga la cancelacion al generador.
El BT de prueba tiene un timeout total de 7200 s; rutas largas pueden necesitar
ampliarlo. Se conserva el mapa parcial y el manifiesto cuando una ruta falla.

## Pruebas

```bash
source install/setup.bash
ROS_DOMAIN_ID=174 PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 src/robot_nico/tests/test_outdoor_route_maps.py
```

La integracion usa un generador simulado para comprobar peticiones, archivos,
errores y cancelacion; no descarga imagenes ni datos OSM.
El test `map_creator/test_route_cache.py` verifica con el generador real y datos
sinteticos que dos mapas se crean desde la cache sin llamar a los descargadores.

Tras actualizar `GenerateCostmap.action`, recompilar `map_creator_interfaces`
y reiniciar ambos servidores con `source install/setup.bash` en sus terminales.
# Navegacion automatica por tramos (2026-09-30)

Con Isaac en Play, localizacion outdoor, GPS inicial, OSRM y el servidor
generate_costmap disponibles:

```bash
ros2 launch robot_nico debug_outdoor_route.launch.py trigger_radius:=3.0
```

Ahora `navigate:=true` es el valor por defecto del launch: genera todos los
mapas, espera Nav2 activo, convierte los puntos GPS con `/fromLL` del navsat
(frame outdoor_map) y envia objetivos a `/navigate_to_pose`. No lanzar otro
Nav2 ni enviar objetivos manuales durante esta ejecucion.

Al alcanzar el radio del siguiente punto, cancela el objetivo y espera la
finalizacion de Nav2 antes de cargar el mapa siguiente mediante load_map.
Limpia ambos costmaps y espera la geometria nueva en el costmap global.
No reinicia EKF ni el datum UTM. El radio se limita al 40% del tramo y a la
mitad del radio del mapa entrante para evitar saltos con puntos cercanos.
La posicion del trigger sale de TF localizado outdoor_map -> base (fusion GPS),
no de comparar directamente latitud/longitud con metros. Se rechazan TF antiguas.
En el ultimo mapa vuelve a enviar el destino y exige SUCCESS de Nav2.

`navigate:=false` conserva la prueba manual con RViz. `map:=/ruta/mapa.yaml`
sigue siendo modo manual y no ejecuta una ruta. El servidor independiente
mantiene navigate=false por compatibilidad. La accion permanece RUNNING durante
la navegacion y propaga cancelacion/fallos; timeout por objetivo 600 s. El BT
debug admite hasta cuatro horas incluyendo generacion. Mantener coordenadas
y mapas en la misma zona UTM y no cambiar el origen GPS durante la ruta.
