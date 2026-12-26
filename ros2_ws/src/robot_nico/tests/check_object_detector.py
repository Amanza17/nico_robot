"""Positive bench smoke test using official COCO128 labelled images.

Usage: python3 check_object_detector.py /tmp/nico_object_fixtures/coco128
Not a benchmark of generalization or door recognition.
"""
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import onnxruntime as ort

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from crossing_perception import detect


def iou(a, b):
    x, y = max(a[0], b[0]), max(a[1], b[1])
    width = max(0., min(a[0]+a[2], b[0]+b[2])-x)
    height = max(0., min(a[1]+a[3], b[1]+b[3])-y)
    intersection = width*height
    return intersection/(a[2]*a[3]+b[2]*b[3]-intersection+1e-9)


def main():
    data = Path(sys.argv[1])
    root = Path(__file__).parents[3]
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    session = ort.InferenceSession(str(root/'models/object_navigation/objects.onnx'), options,
                                   providers=['CPUExecutionProvider'])
    positives = []
    for label in sorted((data/'labels/train2017').glob('*.txt')):
        if not label.stat().st_size:
            continue
        values = np.loadtxt(label, ndmin=2)
        benches = values[values[:, 0] == 13]
        if not len(benches):
            continue
        image = cv2.imread(str(data/'images/train2017'/label.with_suffix('.jpg').name))
        height, width = image.shape[:2]
        detections = detect(session, image)
        for item in detections:
            if item['class_id'] != 0:
                continue
            for _, x, y, w, h in benches:
                expected = [(x-w/2)*width, (y-h/2)*height, w*width, h*height]
                overlap = iou(item['bbox'], expected)
                if overlap > .3:
                    positives.append(dict(image=label.stem, confidence=item['confidence'], iou=overlap))
    assert positives, 'No labelled bench detected at the deployed confidence threshold'
    report = dict(passed=True, model='YOLO-World v2, frozen bench/door/chair prompts',
                  matched_benches=positives, door_accuracy_validated=False)
    (root/'src/robot_nico/tests/object_detector_result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report))


if __name__ == '__main__':
    main()
