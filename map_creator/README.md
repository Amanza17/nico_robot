# Costmap OSM + ortofoto

Genera un mapa estatico graduado para Nav2 en la zona definida por POINT_A y
POINT_B en main.py. Usa OSM y ortofoto aerea PNOA del IGN/CNIG (no una imagen
satelital literal). Resolucion de salida: 0.25 m; no aumenta el detalle nativo
de la imagen. No configura lidar ni modifica Nav2.

## Ejecutar

```bash
cd ~/nico_robot/map_creator
python3 main.py
python3 main.py --expansion-m 1.5 --output-dir output_conservador
python3 main.py --osm-only --output-dir output_osm
```

Hace falta el entorno Conda `map_generator`. Se crea con `conda env create -f map_creator/environment.yml` y se activa con
`conda activate map_generator` antes de ejecutar `main.py`.
Dependencias: geopandas, numpy, osmnx, pandas, rasterio, Pillow, shapely,
requests, scipy. La primera ejecucion descarga OSM y PNOA; cache/ los conserva.
Si PNOA falla, el generador falla explicitamente en lugar de presentar OSM
como un resultado hibrido.

## Mezcla

- Conserva los obstaculos OSM y los caminos existentes.
- Aumenta a 120 el coste de caminos bajo sombra o vegetacion aparente.
- Anade con coste 160 pixeles de apariencia neutra conectados a caminos OSM,
  hasta 3 metros de distancia por defecto. Excluye calzadas y accesos privados.
- Mantiene desconocidas las zonas ambiguas, aisladas o alejadas.

La clasificacion es heuristica RGB, no un modelo entrenado de segmentacion:
gris no garantiza suelo transitable y no detecta bordillos ni alturas. La
ortofoto puede tener sombras, coches y cambios respecto al estado actual.
Los candidatos requieren revision; esta version no garantiza transitabilidad.

## Resultados en output_hybrid

- costmap_nav2.yaml y costmap_nav2.png: mapa para nav2_map_server (mode: scale).
- costmap_costes.tif: costes originales 0..254, desconocido 255, georreferenciado.
- satellite.png y satellite.tif: imagen PNOA usada. Ni estas ni hybrid_overlay y provenance se escriben con
  --cache-dir (los mapas de una ruta), porque ocupan 8 MB por mapa.
- walkable.npz: que es cada celda (acera, calzada, cruce...), los pasos de peatones, si OSM dice que no tienen
  semaforo y, en `calm`, la calzada de las calles de prioridad peatonal (living_street, hasta 20 km/h).
- osm_only.png: mapa OSM previo a la mezcla.
- hybrid_overlay.png: verde OSM, naranja candidatos, morado caminos dudosos,
  negro obstaculos, sobre la ortofoto.
- provenance.tif: 0 desconocido, 1 camino OSM, 2 candidato, 3 camino dudoso,
  4 obstaculo.

El YAML mantiene coordenadas UTM absolutas, igual que el generador original.
No debe suponerse que su origen coincide con World o con el arranque del robot.
Los costes graduados se convierten a ocupacion por map_server: no son una
copia exacta de los bytes de coste del GeoTIFF.

Para publicar el mapa sin otro map_server activo:

```bash
ros2 run nav2_map_server map_server --ros-args --params-file ~/nico_robot/map_creator/output_hybrid/map_server_params.yaml
# En otra terminal:
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

Pruebas: `~/miniconda3/envs/map_generator/bin/python -m unittest test_satellite`.

Fuentes: https://www.ign.es/wms-inspire/pnoa-ma y OpenStreetMap contributors.

## Accion ROS 2

Servidor: `action_server_map.py`. Accion: `/generate_costmap`, tipo
`map_creator_interfaces/action/GenerateCostmap`. ROS usa Python del sistema;
el generador se ejecuta como subproceso con Python de Conda. No activar Conda
para arrancar el servidor ROS.

Una vez, compilar la interfaz en el workspace:

```bash
cd ~/nico_robot/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select map_creator_interfaces --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Arrancar:

```bash
source /opt/ros/jazzy/setup.bash
source ~/nico_robot/ros2_ws/install/setup.bash
/usr/bin/python3 ~/nico_robot/map_creator/action_server_map.py
```

Desde otra terminal con el mismo entorno ROS:

```bash
ros2 action send_goal /generate_costmap map_creator_interfaces/action/GenerateCostmap "{latitude_a: 40.2984075, longitude_a: -3.8393466, latitude_b: 40.2950745, longitude_b: -3.8341876, resolution: 0.25, expansion_m: 3.0, use_satellite: true}" --feedback
```

Feedback: `progress` entre 0 y 1 (etapas, no porcentaje de descarga) y `stage`.
Resultado: `success`, `message`, `map_yaml_path` absoluto. `use_satellite: false`
genera solo OSM. Indicar siempre resolucion positiva; no hay defaults en el goal.

Cada goal guarda archivos en `output_actions/<uuid>/` y un `generation.log`.
La accion admite `prepare_cache: true` para descargar OSM y ortofoto de toda
la envolvente de una ruta sin rasterizar un mapa. Devuelve `cache_path`.
Los siguientes goals usan `prepare_cache: false` y ese `cache_path` para
recortar los datos locales sin nuevas peticiones de red. Si `cache_path` esta
vacio se conserva el comportamiento independiente anterior.
La cache contiene OSM GeoJSON, ortofoto GeoTIFF y un manifiesto de cobertura
escrito solo al terminar. Se valida cobertura; no se descarga automaticamente
si la cache no sirve. La ortofoto se descarga en bloques de hasta 1024 x 1024
y se guarda por ventanas en un GeoTIFF con bloques internos y soporte BigTIFF.
La precarga no tiene el limite de 16 millones de celdas de los mapas individuales:
no se reserva la imagen completa en memoria. Se muestra bloque actual/total;
un archivo parcial no se marca listo hasta completar la descarga.
El timeout de precarga se configura con
`cache_generation_timeout` (1800 s); cada mapa conserva `generation_timeout`.
Prueba offline: `~/miniconda3/envs/map_generator/bin/python -m unittest test_route_cache`.

Rechaza goals simultaneos y coordenadas/resolucion invalidas. El generador
limita la rejilla a 16 millones de celdas. La cancelacion mediante un ActionClient
detiene el proceso y devuelve CANCELED; pueden quedar archivos parciales en su
carpeta, pero nunca se devuelve un mapa como exitoso. Abortar el cliente CLI con
Ctrl-C no garantiza que se envie una peticion de cancelacion al servidor.

Parametros ROS del servidor: `generator_script`, `generator_python`,
`output_root`, `generation_timeout` (600.0 segundos por defecto). Se pueden
cambiar con `--ros-args -p nombre:=valor`. La accion no carga ni publica el mapa
en Nav2; devuelve el YAML para hacerlo despues.
