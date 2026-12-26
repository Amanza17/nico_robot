"""Freeze bench/door/chair text prompts into a YOLO-World v2 ONNX model."""
import argparse
import json
from pathlib import Path
import shutil


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='models/object_navigation')
    args = parser.parse_args()
    from ultralytics import YOLOWorld
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    model = YOLOWorld(str(output/'yolov8s-worldv2.pt'))
    names = ['bench', 'door', 'chair']
    model.set_classes(names)
    path = model.export(format='onnx', imgsz=640, opset=17, simplify=False,
                        device='cpu', dynamic=False)
    shutil.copy2(path, output/'objects.onnx')
    (output/'classes.json').write_text(json.dumps(names))


if __name__ == '__main__':
    main()
