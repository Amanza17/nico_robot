# Buscar y guiar hasta un objeto

Flujo: detector → Detection2DArray → profundidad o LiDAR → Detection3DArray →
`GetObjectApproach` (TF `nico_target_object`) → `NavigateTo`.

- **Objetos**: los de `config/objects.yaml`, con sus sinónimos en español. Todos usan el modelo COCO
  salvo las puertas (YOLO-World), cuya precisión no está evaluada.
- **Búsqueda** (`behaviors/find_object.xml`): mira al frente, gira sobre sí mismo en 5 pasos y, si no
  lo ve, `NextSearchPoint` elige en el costmap el punto alcanzable que más zona no vista descubre.
  Hasta 6 puntos. Hacen falta 3 detecciones coherentes para aceptar un objeto.
- **Llegada**: repite la medida de cerca y corrige la posición.
- **Dónde**: interior y exterior; solo cambian los frames. `dummy_guide` ("llévame a una silla"),
  `dummy_search` ("busca una silla") y `debug_object_navigation` usan el mismo árbol.
- **Distancia**: `range_source:=auto` usa la cámara de profundidad mientras publica y el LiDAR si no.
- En exterior sin ruta previa, `robot_nico_outdoor.launch.py` pide un mapa inicial de 40 m.

La posicion se transforma al frame de navegacion en el instante de captura.
La TF nico_target_object representa la ultima observacion seleccionada, no un
mapa persistente ni un objeto que siga existiendo indefinidamente.
Los localizadores publican ademas TFs observed/bench_0, observed/door_0, etc.
con su timestamp de captura y frame optico padre. El indice es el de la
deteccion de ese fotograma, no una identidad seguida entre fotogramas.
Siempre comprobar antiguedad; una TF desaparecida no debe reutilizarse.
El objetivo se separa del objeto por su radio horizontal conservador mas
0.8 m de margen. Se prueban cinco aproximaciones del lado del robot; la huella
circular de 0.4 m debe quedar libre en el costmap. Desconocido, fuera del mapa
y celdas ocupadas se rechazan. Nav2 determina despues si existe una ruta;
estar libre no garantiza estar conectado por un camino transitable.

No se atraviesa una puerta: se aproxima a ella y se orienta hacia el objeto.
Banco significa asiento; no identifica una entidad bancaria.
No se usa profundidad monocular relativa como si fueran metros.

## Lanzamiento

Con Isaac Sim, TF World->base, Nav2 y mapa activos:

```bash
source /opt/ros/jazzy/setup.bash
source ~/nico_robot/ros2_ws/install/setup.bash
ros2 launch robot_nico object_perception.launch.py
ros2 launch robot_nico debug_object_navigation.launch.py target:=banco
# Alternativa: target:=puerta o target:=silla
```

En exterior, si tu Nav2 usa UTM:
```bash
ros2 launch robot_nico debug_object_navigation.launch.py target:=banco navigation_frame:=utm
```
navigation_frame debe coincidir con el frame del costmap y base_frame con el
robot. En el main se configura con los parametros object_navigation_frame
y object_base_frame, o esas claves del blackboard si las aporta el ejecutor.
El localizador LiDAR usa fixed_frame:=World por defecto para compensacion
temporal; se puede cambiar a un frame fijo disponible como odom/utm.

El launcher de percepcion admite image_topic,
points_topic, depth_topic, camera_info_topic, range_source y use_sim_time.
Proyecta /go2/lidar/points sobre la imagen rectificada, sincroniza a 80 ms y
compensa el movimiento entre ambos timestamps mediante lookup_transform_full
con World como frame fijo. Exige seis retornos coherentes dentro de la zona
central del objeto; sin retornos suficientes no publica una posicion.
No puede garantizar que un retorno dentro de una caja 2D pertenezca al objeto;
por eso se necesita validar en la escena y conservar el margen de aproximacion.

Para forzar solo profundidad:
```bash
ros2 launch robot_nico object_perception.launch.py range_source:=depth
```
Los valores por defecto de profundidad son provisionales:
/go2/camera/depth/image_raw debe contener profundidad METRICA registrada a
la imagen RGB. RGB, profundidad y CameraInfo deben compartir frame optico,
resolucion y calibracion rectificada. Si tu Isaac solo publica RGB y lidar,
puedes usar el modo LiDAR por defecto; estos nodos no inventan distancia.

Si ya tienes vision_msgs/Detection3DArray con distancia metrica, omite ambos
nodos de percepcion y publica directamente en /detections_3d. Labels admitidos
por el BT: bench/banco, door/puerta, chair/silla. Configurables desde el XML:
detections_topic, costmap_topic, frame_id, base_frame, standoff, robot_radius,
max_age, min_score, max_range y timeout.

Si falla la busqueda de un objeto, no se geocodifica como si fuera una calle.

## Inspeccion

```bash
ros2 topic echo /detections_3d
ros2 run tf2_ros tf2_echo World nico_target_object
ros2 run tf2_ros tf2_echo World observed/bench_0
```

RViz: Detection3DArray /detections_3d (plugin de vision_msgs si disponible),
TF nico_target_object e Image /nico/objects/debug_image.

## Pruebas

```bash
ROS_DOMAIN_ID=202 python3 src/robot_nico/tests/check_object_navigation.py
python3 src/robot_nico/tests/test_object_depth.py
```

El primer ensayo carga el plugin C++ real, publica TF optica y detecciones
conocidas, y captura el goal en un servidor Nav2 de prueba. Verifica banco,
puerta, aproximacion alternativa, costmap ocupado, deteccion caducada y la
rama de voz de dummy_guide con servicios HRI de prueba. Comprueba tambien
la TF nico_target_object y las coordenadas/orientacion del objetivo.
No sustituye la validacion del detector ni de la navegacion con el Go2.

## Modelo

Se exporta con Python de Conda (PyTorch fuera del Python de ROS):

```bash
~/miniconda3/bin/python scripts/export_object_detector.py
```

YOLO-World v2: https://docs.ultralytics.com/models/yolo-world/
Congela prompts bench, door y chair en models/object_navigation/objects.onnx;
la inferencia ROS usa ONNX Runtime CPU. El reconocimiento abierto no garantiza
detectar todas las puertas o bancos. Debe validarse con las vistas del Go2.
La prueba positiva COCO128 encontro tres bancos al umbral desplegado de 0.6;
informe tests/object_detector_result.json. No es una evaluacion de precision
general ni valida puertas. Los ensayos TF/Nav2 no usan un robot fisico.
