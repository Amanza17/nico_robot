"""Height of the ground of a Gazebo world, read from its collision meshes (GLB)."""
import json
from pathlib import Path

import numpy as np

TYPES = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}


def triangles(path, x, y):
    """Triangles (N, 3, 3) of a GLB whose box contains (x, y). These worlds store them with Z up."""
    data = path.read_bytes()
    size = int.from_bytes(data[12:16], 'little')
    info, binary = json.loads(data[20:20+size]), data[28+size:]

    def read(index):
        a = info['accessors'][index]
        v = info['bufferViews'][a['bufferView']]
        width = {'SCALAR': 1, 'VEC3': 3}[a['type']]
        kind = np.dtype(TYPES[a['componentType']])
        start = v.get('byteOffset', 0)+a.get('byteOffset', 0)
        step = v.get('byteStride', kind.itemsize*width)
        rows = np.lib.stride_tricks.as_strided(
            np.frombuffer(binary, np.uint8, offset=start), (a['count'], kind.itemsize*width), (step, 1))
        return np.ascontiguousarray(rows).view(kind).reshape(a['count'], width)
    if any('matrix' in n or 'rotation' in n or 'translation' in n or 'scale' in n for n in info.get('nodes', [])):
        raise ValueError(f'{path.name}: moved nodes are not supported')
    for mesh in info['meshes']:
        for part in mesh['primitives']:
            points = read(part['attributes']['POSITION']).astype(float)
            low, high = points.min(0), points.max(0)
            if low[0] <= x <= high[0] and low[1] <= y <= high[1]:
                yield points[read(part['indices']).reshape(-1, 3).astype(int)]


def ground_height(meshes, x, y):
    best = None
    for path in sorted(Path(meshes).glob('col_ground_*.glb')):
        for t in triangles(path, x, y):
            a, b, c = t[:, 0], t[:, 1], t[:, 2]
            det = (b[:, 0]-a[:, 0])*(c[:, 1]-a[:, 1])-(c[:, 0]-a[:, 0])*(b[:, 1]-a[:, 1])
            t, a, b, c, det = (v[np.abs(det) > 1e-9] for v in (t, a, b, c, det))
            v = ((x-a[:, 0])*(c[:, 1]-a[:, 1])-(c[:, 0]-a[:, 0])*(y-a[:, 1]))/det
            w = ((b[:, 0]-a[:, 0])*(y-a[:, 1])-(x-a[:, 0])*(b[:, 1]-a[:, 1]))/det
            inside = (v > -1e-6) & (w > -1e-6) & (v+w < 1+1e-6)
            heights = (a[:, 2]+v*(b[:, 2]-a[:, 2])+w*(c[:, 2]-a[:, 2]))[inside]
            if len(heights):
                best = max(heights.max(), -np.inf if best is None else best)
    if best is None:
        raise ValueError(f'No hay suelo en ({x}, {y})')
    return float(best)
