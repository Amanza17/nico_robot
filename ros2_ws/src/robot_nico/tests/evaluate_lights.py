"""Colour of the pedestrian light against its size in the image, with and without the zoom stage.

  python3 evaluate_lights.py DATASET/test OUTPUT.json [sizes]
Every test image with one colour is shrunk and pasted on a 1280x720 frame, as if seen farther away.
"""
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import onnxruntime as ort

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from crossing_perception import detect, find_lights, read_again, scan_lights, scan_tiles, zoomed_lights

SIZES = (12, 18, 26, 38, 55, 80, 120)


def main():
    folder, output = Path(sys.argv[1]), sys.argv[2]
    models = Path(__file__).resolve().parents[3]/'models/crossing'
    options = ort.SessionOptions()
    options.intra_op_num_threads = 3
    cross, lights = (ort.InferenceSession(str(models/f'{n}.onnx'), options, providers=['CPUExecutionProvider'])
                     for n in ('crosswalk', 'pedestrian_lights'))
    samples = []
    for path in sorted((folder/'images').iterdir()):
        rows = np.loadtxt(folder/'labels'/(path.stem+'.txt'), ndmin=2)
        colours = rows[(rows[:, 0] > 0)] if rows.size else rows
        if rows.size and len(set(colours[:, 0])) == 1:
            biggest = colours[np.argmax(colours[:, 4])]
            samples.append((path, {1: 2, 2: 1}[int(biggest[0])], biggest[4]))  # 1 red, 2 green
    # All the reds (few) and as many greens, always the same ones.
    red = [s for s in samples if s[1] == 1]
    green = [s for s in samples if s[1] == 2]
    chosen = red+green[::max(1, len(green)//30)][:30]
    results = []
    for size in (map(int, sys.argv[3].split(',')) if len(sys.argv) > 3 else SIZES):
        count = {k: dict(right=0, wrong=0, none=0, red_as_green=0) for k in ('directo', 'dos_etapas', 'barrido', 'releido')}
        lamps_seen = 0
        for path, truth, height in chosen:
            image = cv2.imread(str(path))
            scale = size/(height*image.shape[0])
            small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)[:720, :1280]
            frame = np.full((720, 1280, 3), 128, np.uint8)
            top, left = (720-small.shape[0])//2, (1280-small.shape[1])//2
            frame[top:top+small.shape[0], left:left+small.shape[1]] = small
            direct = [d for d in find_lights(lights, frame, 0.4) if d['class_id']]
            lamps = [d for d in detect(cross, frame, True, 0.4) if d['class_id'] == 1]
            lamps_seen += bool(lamps)
            both = direct or [d for d in zoomed_lights(lights, frame, lamps, 0.4) if d['class_id']]
            swept = both or scan_lights(lights, frame, scan_tiles(1280, 720), 0.5)
            again = both or read_again(lights, frame, scan_lights(lights, frame, scan_tiles(1280, 720), 0.3))
            for name, found in (('directo', direct), ('dos_etapas', both), ('barrido', swept), ('releido', again)):
                kinds = {d['class_id'] for d in found}
                count[name]['red_as_green'] += truth == 1 and 2 in kinds
                count[name]['none' if len(kinds) != 1 else 'right' if kinds == {truth} else 'wrong'] += 1
        results.append(dict(pixels=size, images=len(chosen), lamps=lamps_seen, **count))
        print(results[-1], flush=True)
    json.dump(results, open(output, 'w'), indent=1)


if __name__ == '__main__':
    main()
