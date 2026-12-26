from ultralytics import YOLO
from pathlib import Path
import random
import cv2


MODEL_PATH = "runs/semaforo_peatones/yolo11s_finetune/weights/best.pt"
TEST_DIR = Path("test/images")

NUM_IMAGES = 10
CONF = 0.25


def main():
    model = YOLO(MODEL_PATH)

    image_extensions = {
        ".jpg", ".jpeg", ".png", ".bmp", ".webp"
    }

    images = [
        p for p in TEST_DIR.iterdir()
        if p.suffix.lower() in image_extensions
    ]

    if not images:
        print(f"No se encontraron imágenes en {TEST_DIR}")
        return

    selected = random.sample(
        images,
        min(NUM_IMAGES, len(images))
    )

    for image_path in selected:

        print("\n" + "=" * 60)
        print("Imagen:", image_path)
        print("=" * 60)

        results = model.predict(
            source=str(image_path),
            conf=CONF,
            imgsz=640,
            device=0,
            verbose=False
        )

        result = results[0]

        # Información de detecciones
        if result.boxes is not None:

            for box in result.boxes:

                cls_id = int(box.cls[0])
                confidence = float(box.conf[0])

                class_name = result.names[cls_id]

                xyxy = box.xyxy[0].cpu().numpy()

                print(
                    f"{class_name:20s} "
                    f"conf={confidence:.3f} "
                    f"bbox={xyxy}"
                )

        # Imagen dibujada por Ultralytics
        annotated = result.plot()

        cv2.imshow(
            f"YOLO - {image_path.name}",
            annotated
        )

        print("Pulsa:")
        print("  cualquier tecla -> siguiente imagen")
        print("  q -> salir")

        key = cv2.waitKey(0) & 0xFF

        cv2.destroyAllWindows()

        if key == ord("q"):
            break


if __name__ == "__main__":
    main()
