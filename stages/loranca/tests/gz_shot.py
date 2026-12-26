"""Guarda en build/shots la primera imagen de cada camara tras ESPERA segundos. python3 gz_shot.py ESPERA topic..."""
import sys, time, threading
from pathlib import Path
import glob
for p in glob.glob('/opt/ros/jazzy/opt/gz_*_vendor/lib/python*') + glob.glob('/opt/ros/jazzy/opt/gz_*_vendor/lib/python*/site-packages'):
    sys.path.insert(0, p)
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image as Msg
import numpy as np
from PIL import Image
out = Path(__file__).resolve().parent.parent/'build/shots'; out.mkdir(exist_ok=True)
n, got, t0, wait = Node(), {}, time.time(), float(sys.argv[1])
def cb(t):
    def f(m):
        got.setdefault(t, []).append(time.time()-t0)
        if len(got[t]) in (3, 11, 12, 13):
            Image.frombytes('RGB', (m.width, m.height), m.data).save(out/f'{t.strip("/").replace("/", "_")}_{len(got[t])}.png')
    return f
F = [cb(t) for t in sys.argv[2:]]
for t, f in zip(sys.argv[2:], F):
    n.subscribe(Msg, t, f)
while time.time()-t0 < wait:
    time.sleep(.2)
print({t: (len(v), round(v[0], 1), round(v[-1], 1)) for t, v in got.items()} or 'sin imagenes')
sys.stdout.flush(); __import__("os")._exit(0)   # el cierre de gz.transport a veces falla
