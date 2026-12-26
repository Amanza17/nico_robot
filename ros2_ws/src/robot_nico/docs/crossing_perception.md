# Cruces: percepción y decisión (solo simulación)

**No usar en una calle real con una persona ciega.** Con la cámara de ~164° los coches solo se
detectan hasta unos 10 m, y un coche a 50 km/h recorre 10 m en 0,7 s. Hacen falta otros sensores
(radar o cámara de largo alcance), datos españoles y una validación de seguridad.

## Nodos

| Nodo | Función | Salida |
|---|---|---|
| `crossing_perception.py` | Paso de cebra, distancia y color del semáforo | `/nico/crossing/observation` |
| `vehicle_monitor.py` | Seguimiento de vehículos (cámara y LiDAR) | `/nico/crossing/vehicles` |
| `crossing_scan.py` | Barrido del cuerpo mirando a los lados | `/nico/crossing/scan_state` |
| `crossing_supervisor.py` | Decide y habla | `/nico/crossing/phase`, `/nico/crossing/status` |

## Fases

`clear` → `inspect` → `waiting` ⇄ `ready` → (A) → `crossing` → `clear`. Con C pasa a `leaving`.
Sin percepción reciente la fase es `blind` y el robot no se mueve.

Solo se llega a `ready` si se cumple todo:
- Semáforo: verde que se ha visto cambiar desde rojo hace menos de 8 s. Si hay un semáforo cuyo
  color no se lee, se espera; no leerlo no es lo mismo que no haberlo.
- Tráfico: 3 s seguidos sin vehículos en el paso ni con trayectoria hacia él.
- Campo de visión lateral de al menos 55° por lado.

Y solo se cruza si la persona pulsa A después del aviso. Si aparece un peligro en el primer metro,
para. Más adelante no se detiene en mitad de la calzada, aunque el LiDAR sigue evitando choques.

## Modelos

- Paso de cebra: `models/crossing/crosswalk.onnx`, público (detalles más abajo).
- Color del semáforo: `models/crossing/pedestrian_lights.onnx`, exportado del modelo propio. En 187
  imágenes de prueba acertó 20/23 rojos y 150/164 verdes; leyó un rojo como verde y dos verdes como
  rojo. El modelo público acertó 0/23 y 5/164. La prueba es del mismo conjunto (Brasil) con el que
  se entrenó, así que no dice cómo funcionará en España.
- Vehículos: `models/common/coco.onnx` (YOLO11s, COCO).

## Pruebas

```bash
cd src/robot_nico/tests
python3 test_crossing_core.py
ROS_DOMAIN_ID=60 python3 check_closed_loop.py crossing
ROS_DOMAIN_ID=62 python3 check_vision_nodes.py COCHE.jpg cx,cy,w,h OBJETO.jpg bench
```

## Detalles de la percepción y la postura

Modelo: models/crossing/crosswalk.onnx en el workspace, exportado desde
https://github.com/mixxung/crosswalk-traffic-light-detection-yolov5
(YOLOv5, clases Zebra_Cross, R_Signal, G_Signal; licencia GPL-3.0 del repositorio).
No esta validado en Espana.

Entradas: /go2/camera/image_raw y /go2/camera/camera_info, sensor_msgs/Image
y CameraInfo. Parametros image_topic, camera_info_topic, observation_frame,
model_directory. CameraInfo debe corresponder a la misma resolucion y frame
optico de la imagen. Se necesita TF World->frame_optico al tiempo de captura.
FOV y posicion de la camara se obtienen de calibracion y TF, no de altura fija.

Salidas:
- /nico/crossing/observation: JSON con cajas, estado de luces, bearings 3D,
  posicion de camara, FOV y timestamp. Asociacion semaforo-paso desconocida.
- /nico/crossing/debug_image: imagen anotada para RViz.
- /nico/crossing/healthy: heartbeat; su ausencia detiene el modo supervisado.

```bash
ros2 topic echo /nico/crossing/observation
ros2 topic echo /nico/crossing/healthy
```

La distancia al paso se obtiene proyectando la caja sobre el suelo con la calibracion y la TF
(base_height); depende de que el suelo sea plano.
La inferencia va a CPU con ONNX Runtime; no necesita PyTorch en Python ROS.
Los errores de inferencia/calibracion/TF deshabilitan el movimiento.
Rojo y verde requieren tres fotogramas consecutivos concordantes. Rojo y verde
simultaneos producen conflict; ninguna deteccion produce unknown.
Un verde no desbloquea ni autoriza cruzar. No ver un semaforo no implica que
el paso no este semaforizado.

La camara simulada esta fija en base/front_cam. El driver incorpora
/nico/body_posture (Vector3: x=roll, y=pitch, radianes), con limites de
0.10/0.12 rad de consigna y watchdog de 0.5 s. z=1 habilita inspeccion;
z=0 vuelve a neutro. motion_gate filtra primero /nico/inspection/posture y
solo habilita con Nav2 cancelado y sensores validos. El driver requiere
actitud medida reciente en /nico/body_attitude, aplica PI acotado y limita
la velocidad de correccion a 0.12 rad/s. Sin realimentacion vuelve a neutro.
Solo aplica postura estando quieto y vuelve a neutro antes de caminar.
Es una extension de simulacion. La prueba aislada de Isaac Lab con el asset
Go2 verifico estabilidad, inclinacion y retorno. Los informes originales
inspection_physics_result.json e inspection_full_scan_result.json se marcaron
invalidos al detectar una lectura WXYZ de datos XYZW de Isaac Lab 6.
El informe corregido es tests/inspection_full_scan_xyzw_result.json.
No sustituye la prueba en tu escena.

crossing_scan.py, incluido en el launcher supervisado, intenta mirar arriba
(-0.03 rad de pitch), barrer yaw +/-0.10 rad mediante torsion estatica del
cuerpo y volver al frente. No usa marcha ni publica giro de locomocion.
/nico/body_yaw (Float64) lleva la consigna relativa de yaw filtrada por el
supervisor; el driver limita la correccion y requiere feedback de actitud.
El primer intento de barrido con marcha perdia estabilidad en la prueba
fisica y se sustituyo por cuatro apoyos. Espera TF
medida, se detiene con TF antigua y abandona tras 35 s sin completar.
La consigna corporal pasa por el filtro del supervisor y solo se permite con Nav2
cancelado, lidar/percepcion recientes y sin obstaculos en la envolvente.
La parada de emergencia impide el giro de inspeccion.

/nico/crossing/panorama es un mosaico esferico cuyo FOV se ajusta a CameraInfo
mas un margen de barrido (24 grados horizontal, 12 vertical), construido
con calibracion y TF por imagen. Cada pixel expira en 2 s y se reinicia si
la camara se traslada mas de 4 cm. Se analizan tres ventanas solapadas.
No se debe tratar su frame virtual como una camara pinhole.
/nico/crossing/multiview muestra hasta cuatro vistas independientes, con
antiguedad, adecuadas cuando el giro del cuerpo causa paralaje. Las detecciones
de esas vistas se publican separadas y NO se convierten en un verde actual.
Panorama y multiview solo se calculan si alguien esta suscrito: cuestan tres redes mas
por imagen y nadie decide con ellos.

El launcher admite image_topic y camera_info_topic para conectarse a otra
publicacion de camara. No inventar una CameraInfo: debe proceder del sensor.
La conversión de imágenes soporta bgr8/rgb8/bgra8/rgba8/mono8 y stride de filas;
evita la incompatibilidad encontrada entre cv_bridge Jazzy y OpenCV 5.

Pruebas realizadas (source ROS antes):
```bash
python3 src/robot_nico/tests/test_crossing_multiview.py
python3 src/robot_nico/tests/test_crossing_scan.py
python3 src/robot_nico/tests/check_crossing_perception.py /ruta/a/sample.mp4
```
El ultimo test usa el video de ejemplo del repositorio del modelo y geometria
sintetica: verifica inferencia ONNX, rojo, confirmacion temporal del paso,
salida de bloqueo, mosaico y fallo seguro sin calibracion. No prueba fisica.

Pendientes: asociacion de semaforo a cruce y validacion visual con imagenes tomadas a la altura/FOV reales de tu escena.
El barrido completo se verifico con los nodos de produccion y fisica del Go2:
tests/inspection_full_scan_xyzw_result.json registra los cuatro pasos completados,
sin fallo y retorno al frente, usando la convencion XYZW de Isaac Lab 6.
Este ensayo no incluye camara renderizada ni demuestra precision en Espana.
La comprobacion adicional inspection_rendered_perception_result.json procesa
12 capturas renderizadas desde el Go2, con pose sincronizada PhysX-USD,
altura de camara de 0.414-0.425 m y FOV horizontal aproximado de 164 grados.
Valida conversion, intrinsecos, pose, inferencia y mosaico. La escena usa
marcadores de colores, por lo que no valida precision de semaforos.
La prueba positiva de semaforo rojo/paso es la del video publico del modelo.

Para repetir el render, scripts/check_go2_inspection_physics.py acepta
--full-scan --capture-directory /tmp/nico_camera_scan y necesita
--enable_cameras en el runtime de Isaac. Se encontro que el montaje requiere
use_fabric=False en esta prueba aislada para sincronizar la pose de camara;
update_latest_camera_pose=True por si solo no fue suficiente.
El primer arranque RTX agoto RAM; limitar carb.tasking.plugin/threadCount
a dos permitio terminar la compilacion inicial. No ejecutar el ensayo de
render simultaneamente con otros procesos pesados.
No hay entrenamiento nuevo.

Reexportar (Conda con PyTorch y ONNX, repositorio descargado):
```bash
python scripts/export_crossing_models.py --repo /ruta/al/repositorio --output models/crossing
```
