# Recursos de Nico

Ficheros pesados de [Nico](https://github.com/Amanza17/nico_robot), separados de `main` para que clonar el código sea rápido. No hace falta
descargar esta rama a mano. Desde una copia de `main`:

```bash
scripts/recursos.sh             # modelos y escenarios
scripts/recursos.sh videos      # vídeos
```

## Modelos (`ros2_ws/models`)

| Fichero | Qué detecta | Origen | Licencia |
|---|---|---|---|
| `common/coco.onnx` | Objetos y vehículos | YOLO11s, [Ultralytics](https://github.com/ultralytics/ultralytics) | AGPL-3.0 |
| `object_navigation/objects.onnx` | Bancos, puertas y sillas | YOLOv8s-worldv2, Ultralytics | AGPL-3.0 |
| `crossing/pedestrian_lights.onnx` | Semáforos peatonales | YOLO11s, afinado para Nico con [Semaforo Pedestre v2](https://universe.roboflow.com/yris/semaforo-pedestre) (CC BY 4.0) | AGPL-3.0 |
| `crossing/crosswalk.onnx` | Pasos de cebra | [mixxung/crosswalk-traffic-light-detection-yolov5](https://github.com/mixxung/crosswalk-traffic-light-detection-yolov5), exportado a ONNX | GPL-3.0 |

Cómo se han entrenado o exportado: [`ia_modules`](https://github.com/Amanza17/nico_robot/tree/main/ia_modules) y
[`ros2_ws/scripts`](https://github.com/Amanza17/nico_robot/tree/main/ros2_ws/scripts).

## Escenarios (`stages`)

Datos de partida de Loranca y del campus de Fuenlabrada. Las mallas se generan con `stages/<escenario>/regenerar.sh`, en `main`.

- Calles, edificios y mobiliario: © colaboradores de OpenStreetMap, ODbL.
- Ortofoto PNOA, relieve y LiDAR: © Instituto Geográfico Nacional, CC BY 4.0 ([scne.es](https://www.scne.es)).
- Edificios: Dirección General del Catastro.
- Personas: Microsoft Rocketbox, MIT. Coches: OpenRobotics en Gazebo Fuel, CC0.
- Materiales: ambientCG, CC0. Cielo: Poly Haven, CC0.

## Vídeos

| Fichero | Qué se ve |
|---|---|
| `videos/nico_farmacia_x10.mp4` | Viaje completo a la farmacia, a velocidad ×10 (tres grabaciones unidas) |
| `videos/nico_paso_de_cebra_x2.mp4` | Acera, paso de cebra y otra vez acera |
| `videos/nico_rodea_contenedor_gazebo.mp4` | Rodea un contenedor que corta la acera |
| `videos/nico_acera_cortada_situaciones.mp4` | Varias situaciones con la acera cortada, sin simulador |
| `resultados/videos/isaac_*.mp4` | Misiones en Isaac Sim: búsqueda, pseudo-guiado y cruces |

`isaac_cesium_calle.mp4` muestra imágenes de Google Maps servidas por Cesium ion, con su atribución en pantalla.
