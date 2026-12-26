from ultralytics import YOLO
import torch

def main():
    print("CUDA disponible:", torch.cuda.is_available())
    if torch.cuda.is_available():
        print("GPU:", torch.cuda.get_device_name(0))

    # Modelo base preentrenado
    model = YOLO("yolo11s.pt")

    model.train(
        data="data.yaml",

        # Entrenamiento
        epochs=10,
        imgsz=640,
        batch=4,          # Seguro para una RTX 3050 de 4 GB
        device=0,
        workers=4,

        # Optimización
        optimizer="AdamW",
        lr0=0.001,
        lrf=0.01,
        weight_decay=0.0005,
        warmup_epochs=5,

        # Regularización / augmentations
        hsv_h=0.015,
        hsv_s=0.7,
        hsv_v=0.4,

        degrees=5.0,
        translate=0.10,
        scale=0.50,
        shear=2.0,
        perspective=0.0005,

        fliplr=0.5,
        flipud=0.0,

        mosaic=1.0,
        mixup=0.10,
        copy_paste=0.0,

        # Fine tuning
        pretrained=True,

        # Early stopping
        patience=50,

        # Guardado
        save=True,
        save_period=10,

        # Validación
        val=True,
        plots=True,

        # Proyecto
        project="runs/semaforo_peatones",
        name="yolo11s_finetune",

        # Sobrescribe ejecución anterior con mismo nombre
        exist_ok=True,

        verbose=True
    )

    # Validación final usando best.pt
    best_model = YOLO(
        "runs/semaforo_peatones/yolo11s_finetune/weights/best.pt"
    )

    metrics = best_model.val(
        data="data.yaml",
        imgsz=640,
        device=0
    )

    print(metrics)


if __name__ == "__main__":
    main()
