"""Export the reviewed YOLOv5 repository and local pedestrian-light weights."""
import argparse
import json
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--repo', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    import torch
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    # Only load explicitly selected, trusted local checkpoints.
    sys.path.insert(0, args.repo)
    original_load = torch.load
    torch.load = lambda *a, **kw: original_load(*a, **dict(kw, weights_only=False))
    from models.experimental import attempt_load
    model = attempt_load(str(Path(args.repo) / 'runs/train/exp4/weights/best.pt'),
                         map_location='cpu').float().eval()
    for module in model.modules():
        if hasattr(module, 'inplace'):
            module.inplace = False
    dummy = torch.zeros(1, 3, 640, 640)
    torch.onnx.export(model, dummy, str(output / 'crosswalk.onnx'),
                      input_names=['images'], output_names=['output'],
                      opset_version=17, dynamo=False)
    (output / 'sources.json').write_text(json.dumps({
        'crosswalk': 'https://github.com/mixxung/crosswalk-traffic-light-detection-yolov5',
        'classes': ['Zebra_Cross', 'R_Signal', 'G_Signal'],
        'validated_spain': False}, indent=2))


if __name__ == '__main__':
    main()
