"""Export an Ultralytics detector to ONNX without needing the `onnx` package.

Run with the existing `ml` conda environment:
  ~/miniconda3/envs/ml/bin/python scripts/export_yolo_onnx.py WEIGHTS.pt OUTPUT.onnx
Writes OUTPUT.classes.json next to the model.
"""
import argparse
import json
from pathlib import Path

import torch
import torch.onnx._internal.torchscript_exporter.onnx_proto_utils as proto
from ultralytics import YOLO

parser = argparse.ArgumentParser()
parser.add_argument('weights')
parser.add_argument('output')
args = parser.parse_args()

# This hook only embeds onnxscript functions, which YOLO does not use.
proto._add_onnxscript_fn = lambda model_bytes, custom_opsets: model_bytes
yolo = YOLO(args.weights)
model = yolo.model.eval().float().fuse()
head = model.model[-1]
head.export, head.format = True, 'onnx'
output = Path(args.output)
output.parent.mkdir(parents=True, exist_ok=True)
torch.onnx.export(model, torch.zeros(1, 3, 640, 640), str(output), opset_version=17,
                  dynamo=False, input_names=['images'], output_names=['output'])
names = [yolo.names[i] for i in range(len(yolo.names))]
output.with_suffix('.classes.json').write_text(json.dumps(names))
print(output, len(names), 'classes')
