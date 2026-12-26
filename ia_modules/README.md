# Entrenamiento de modelos

## Semáforos peatonales (`semaforos/`)

YOLO11s afinado durante 10 épocas con 2.049 imágenes de [Semaforo Pedestre v2](https://universe.roboflow.com/yris/semaforo-pedestre)
(Roboflow, CC BY 4.0). Las imágenes son de Brasil, así que el resultado no dice cómo funcionará en España.

![Curvas del entrenamiento](semaforos/resultados/results.png)

Para repetirlo, descarga el conjunto en formato YOLOv11 y descomprímelo en `semaforos/`, junto a `data.yaml`. Con `ultralytics` instalado y una GPU
de 4 GB:

```bash
cd ia_modules/semaforos
python3 train_yolo.py       # deja los pesos en runs/semaforo_peatones/yolo11s_finetune/weights
python3 test_random.py      # enseña 10 imágenes de prueba
cd ../../ros2_ws
python3 scripts/export_yolo_onnx.py ../ia_modules/semaforos/runs/semaforo_peatones/yolo11s_finetune/weights/best.pt models/crossing/pedestrian_lights.onnx
```

## «Oye, Nico» (`palabra_clave/`)

Modelo de [openWakeWord](https://github.com/dscripka/openWakeWord) entrenado con
[openwakeword-trainer](https://github.com/lgpearson1771/openwakeword-trainer): frases sintéticas de Piper y grabaciones propias, que no se
publican por privacidad.

```bash
git clone https://github.com/lgpearson1771/openwakeword-trainer.git
cd openwakeword-trainer
git checkout 34e5690ae789d99800bc195e8e6adbe5a47c7376
git apply ../ia_modules/palabra_clave/openwakeword-trainer.patch      # elegir el modelo de Piper desde el YAML
cp ../ia_modules/palabra_clave/oye_nico.yaml configs/
python3 train_wakeword.py --config configs/oye_nico.yaml
```

El modelo entrenado está en [`nico_wakeword/config`](../ros2_ws/src/nico_wakeword/config).
