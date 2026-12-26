"""Escritor minimo de GLB: mallas estaticas y personajes con esqueleto y animacion."""
import json, struct
import numpy as np


class Glb:
    def __init__(self):
        self.j = dict(asset=dict(version='2.0'), scene=0, scenes=[dict(nodes=[])], nodes=[], meshes=[], accessors=[], bufferViews=[], buffers=[], materials=[])
        self.b = bytearray()

    def view(self, raw, target=None):
        while len(self.b) % 4:
            self.b.append(0)
        v = dict(buffer=0, byteOffset=len(self.b), byteLength=len(raw)); self.b += raw
        if target:
            v['target'] = target
        self.j['bufferViews'].append(v)
        return len(self.j['bufferViews'])-1

    def acc(self, a, kind, target=None, lim=False):
        a = np.ascontiguousarray(a)
        ct = {np.dtype('f4'): 5126, np.dtype('u4'): 5125, np.dtype('u2'): 5123, np.dtype('u1'): 5121}[a.dtype]
        d = dict(bufferView=self.view(a.tobytes(), target), componentType=ct, count=len(a), type=kind)
        if lim:
            d['min'], d['max'] = np.atleast_1d(a.min(0)).astype(float).tolist(), np.atleast_1d(a.max(0)).astype(float).tolist()
        self.j['accessors'].append(d)
        return len(self.j['accessors'])-1

    def prim(self, v, f, mat=None, **extra):
        uv = v[:, 6:8].astype('f4').copy(); uv[:, 1] = 1-uv[:, 1]   # glTF mide v hacia abajo
        p = dict(attributes=dict(POSITION=self.acc(v[:, :3].astype('f4'), 'VEC3', 34962, True), NORMAL=self.acc(v[:, 3:6].astype('f4'), 'VEC3', 34962), TEXCOORD_0=self.acc(uv, 'VEC2', 34962), **extra), indices=self.acc(f.astype('u4').ravel(), 'SCALAR', 34963))
        if mat is not None:
            p['material'] = mat
        return p

    def save(self, path):
        self.j['buffers'] = [dict(byteLength=len(self.b))]
        j = {k: v for k, v in self.j.items() if v != []}
        t = json.dumps(j, separators=(',', ':')).encode(); t += b' '*(-len(t) % 4)
        b = bytes(self.b)+b'\0'*(-len(self.b) % 4)
        with open(path, 'wb') as f:
            f.write(struct.pack('<4sII', b'glTF', 2, 28+len(t)+len(b))+struct.pack('<I4s', len(t), b'JSON')+t+struct.pack('<I4s', len(b), b'BIN\0')+b)


def static(path, v, f):
    g = Glb(); g.j['materials'] = [dict(name='m', doubleSided=True)]
    g.j['meshes'] = [dict(name='m', primitives=[g.prim(v, f, 0)])]; g.j['nodes'] = [dict(mesh=0, name='m')]; g.j['scenes'][0]['nodes'] = [0]
    g.save(path)
