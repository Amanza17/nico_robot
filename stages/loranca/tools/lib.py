"""Piezas comunes del generador del mapa. Coordenadas locales: ENU en metros, origen UTM 30N (428800, 4461267) = 40.298871, -3.837774."""
import json
from pathlib import Path
import numpy as np
import shapely
from scipy.ndimage import gaussian_filter, map_coordinates
from shapely.geometry import LineString, Polygon, box

ROOT = Path(__file__).resolve().parent.parent
DATA, BUILD = ROOT/'data', ROOT/'build'
BUILD.mkdir(exist_ok=True)
ORIGIN = (428800.0, 4461267.0)
CORE = Polygon([(-220, 785), (215, 785), (218, 600), (270, 572), (318, 566), (285, 640), (330, 725), (430, 772), (490, 735), (750, 420), (770, 250), (775, 130), (720, -100), (650, -420),
                (600, -760), (540, -800), (-250, -800), (-420, -720), (-505, -500), (-515, 0), (-515, 480), (-470, 640), (-380, 735)])   # zona con geometria detallada
shapely.prepare(CORE)
DECK = box(255, -10.4, 352, 3.5)      # la avenida de la Fraternidad sobre el lago
RING = box(-1000, -1000, 1000, 1000)  # entorno lejano con ortofoto
TILE = 170.0
KERB = 0.14

_e = np.load(DATA/'elevation.npz')
_gx, _gy, CELL = _e['mdt5_geo']
_gx, _gy = _gx+CELL/2, _gy+CELL/2     # centro de celda
_z = gaussian_filter(_e['mdt5'], 1.3)
AREAS = [(i, Polygon(o, h), t) for i, o, h, t in json.loads((DATA/'areas.json').read_text())]
LAKE = next(g for _, g, t in AREAS if t.get('natural') == 'water')


def _shape_terrain():
    """Lago a nivel y avenida a su cota sobre el agua: la malla de 5 m por si sola la hundiria."""
    j, i = np.nonzero(np.ones_like(_z)); x, y = _gx+i*CELL, _gy+j*CELL
    near = shapely.contains(LAKE.buffer(7.1), shapely.points(x, y)); _z[j[near], i[near]] = np.percentile(_e['mdt5'][j[near], i[near]], 20)
    d = (x > 250) & (x < 357) & (y > -13) & (y < 3)
    w = (x-250)/107; _z[j[d], i[d]] = (671.0*(1-w)+671.6*w)[d]


_shape_terrain()
Z0 = float(map_coordinates(_z, [[(0-_gy)/CELL], [(0-_gx)/CELL]], order=1)[0])


def terrain(x, y):
    """Altura del terreno: lineal por triangulos, identica a la malla, asi nada flota ni se hunde."""
    u, v = (np.asarray(x, float)-_gx)/CELL, (np.asarray(y, float)-_gy)/CELL
    i = np.clip(np.floor(u).astype(int), 0, _z.shape[1]-2)
    j = np.clip(np.floor(v).astype(int), 0, _z.shape[0]-2)
    a, b = u-i, v-j
    z00, z10, z01, z11 = _z[j, i], _z[j, i+1], _z[j+1, i], _z[j+1, i+1]
    low = z00+a*(z10-z00)+b*(z11-z10)
    high = z00+b*(z01-z00)+a*(z11-z01)
    return np.where(a >= b, low, high)-Z0


def sample(name, x, y):
    """Vecino mas proximo en un raster LiDAR (altura sobre el suelo)."""
    gx, gy, c = _e[name+'_geo']
    a = _e[name]
    return a[np.clip(((np.asarray(y)-gy)/c).astype(int), 0, a.shape[0]-1),
             np.clip(((np.asarray(x)-gx)/c).astype(int), 0, a.shape[1]-1)]


def raster(name):
    return _e[name], _e[name+'_geo']


def grid_triangles(bounds, cell=CELL):
    """Triangulos de la rejilla del terreno (o subdivisiones exactas de ella)."""
    x0, y0, x1, y1 = bounds
    i0, i1 = int(np.floor((x0-_gx)/cell)), int(np.ceil((x1-_gx)/cell))
    j0, j1 = int(np.floor((y0-_gy)/cell)), int(np.ceil((y1-_gy)/cell))
    i, j = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1))
    X, Y = _gx+i.ravel()*cell, _gy+j.ravel()*cell
    p = np.stack([X, Y], 1)
    e, n = np.array([cell, 0]), np.array([0, cell])
    return np.concatenate([np.stack([p, p+e, p+e+n], 1), np.stack([p, p+e+n, p+n], 1)])


def clip_to_triangles(geom, cell=CELL):
    """Trocea un poligono con la rejilla. Devuelve (n,3,2), antihorario."""
    out = []
    if geom.is_empty:
        return np.zeros((0, 3, 2))
    x0, y0, x1, y1 = geom.bounds
    for x in np.arange(np.floor(x0/60)*60, x1, 60):
        for y in np.arange(np.floor(y0/60)*60, y1, 60):
            part = geom.intersection(box(x, y, x+60, y+60))
            if part.is_empty or part.area < 1e-4:
                continue
            tri = grid_triangles(part.bounds, cell)
            ring = shapely.polygons(tri)
            shapely.prepare(part)
            inside = shapely.contains_properly(part, ring)
            out.append(tri[inside])
            cut = shapely.intersection(ring[~inside & shapely.intersects(part, ring)], part)
            cut = shapely.get_parts(cut)
            cut = shapely.get_parts(cut[shapely.area(cut) > 1e-5])
            cut = cut[shapely.get_type_id(cut) == 3]
            if len(cut):
                t = shapely.get_parts(shapely.constrained_delaunay_triangles(cut))
                c = shapely.get_coordinates(t).reshape(-1, 4, 2)[:, :3]
                out.append(c)
    t = np.concatenate(out) if out else np.zeros((0, 3, 2))
    a, b = t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]
    s = a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]
    t[s < 0] = t[s < 0][:, ::-1]
    return t[np.abs(s) > 1e-6]


class Meshes:
    """Acumula triangulos por (grupo, material, tesela)."""

    def __init__(self):
        self.d = {}

    def add(self, material, p, uv, group='s', n=None):
        """p (n,3,3), uv (n,3,2)."""
        p, uv = np.asarray(p, np.float32).reshape(-1, 3, 3), np.asarray(uv, np.float32).reshape(-1, 3, 2)
        if not len(p):
            return
        if n is None:
            n = np.cross(p[:, 1]-p[:, 0], p[:, 2]-p[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True)+1e-12
            n = np.repeat(n[:, None], 3, 1)
        c = np.floor(p.mean(1)[:, :2]/TILE).astype(int)
        for t in np.unique(c, axis=0):
            m = (c == t).all(1)
            self.d.setdefault((group, material, int(t[0]), int(t[1])), []).append((p[m], uv[m], n[m]))

    def quads(self, material, q, uv, group='s'):
        """q (n,4,3) antihorario."""
        q, uv = np.asarray(q, np.float32).reshape(-1, 4, 3), np.asarray(uv, np.float32).reshape(-1, 4, 2)
        self.add(material, np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]]),
                 np.concatenate([uv[:, [0, 1, 2]], uv[:, [0, 2, 3]]]), group)

    def save(self, name):
        out, total = {}, 0
        for (g, m, i, j), parts in self.d.items():
            v = np.concatenate([np.concatenate([p, n, uv], 2).reshape(-1, 8) for p, uv, n in parts])
            u, f = np.unique(np.round(v, 4), axis=0, return_inverse=True)
            f = f.reshape(-1, 3)
            f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
            key = f'{g}|{m}|{i}_{j}'
            out[key+'|v'], out[key+'|f'] = u.astype(np.float32), f.astype(np.uint32)
            total += len(f)
        np.savez(BUILD/f'{name}.npz', **out)
        print(f'{name}: {len(self.d)} mallas, {total} triangulos')


def osm():
    d = json.loads((DATA/'osm.json').read_text())
    return ([(i, r, np.array(c), t) for i, r, c, t in d['ways']], [(i, np.array(p), t) for i, p, t in d['nodes']])


STREET = {'primary', 'secondary', 'tertiary', 'tertiary_link', 'residential', 'unclassified', 'living_street'}


def lanes(t):
    one = t.get('oneway') == 'yes' or t.get('junction') == 'roundabout'
    wide = one and t.get('highway') == 'secondary'   # anillo y glorietas: dos carriles aunque OSM no lo diga
    return int(t.get('lanes', 2 if wide or not one else 1)), one


def street_width(t):
    n, one = lanes(t)
    if t.get('junction') == 'roundabout':
        return n*4.0
    if t['highway'] == 'residential' and one and n == 1:
        return 5.6
    return max(n, 1 if one else 2)*3.4+(0.6 if one or n > 1 else -.6)


def lines(ways, test):
    return [(w, LineString(w[2])) for w in ways if len(w[2]) > 1 and test(w[3])]


def poly(c):
    p = Polygon(c)
    return p if p.is_valid else p.buffer(0)
