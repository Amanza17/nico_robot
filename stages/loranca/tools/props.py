"""Arboles (posicion y altura del LiDAR), farolas, bancos, papeleras, carteles, marquesinas, setos, semaforos y coches aparcados.

Salida: prototipos (mallas) en props.npz y lista de instancias en instances.json.
"""
import json, pickle
import numpy as np, shapely
from scipy.ndimage import maximum_filter, gaussian_filter
from shapely.geometry import LineString, Point, box
from shapely.strtree import STRtree
from shapely.ops import unary_union
from lib import *

rng = np.random.default_rng(11)


class Proto(Meshes):
    """Mallas sin teselar: una sola clave por material."""

    def add(self, material, p, uv, group='s', n=None):
        p, uv = np.asarray(p, np.float32).reshape(-1, 3, 3), np.asarray(uv, np.float32).reshape(-1, 3, 2)
        if n is None:
            n = np.cross(p[:, 1]-p[:, 0], p[:, 2]-p[:, 0])
            n /= np.linalg.norm(n, axis=1, keepdims=True)+1e-12
            n = np.repeat(n[:, None], 3, 1)
        self.d.setdefault((self.name, material, 0, 0), []).append((p, uv, np.asarray(n, np.float32)))

    def tube(self, m, a, b, r0, r1, k=8, cap=True, s=1.):
        a, b = np.array(a, float), np.array(b, float)
        L = np.linalg.norm(b-a)
        w = (b-a)/L
        u = np.cross(w, [1, 0, 0] if abs(w[0]) < .8 else [0, 1, 0]); u /= np.linalg.norm(u)
        v = np.cross(w, u)
        t = np.linspace(0, 2*np.pi, k+1)
        c = np.outer(np.cos(t), u)+np.outer(np.sin(t), v)
        A, B = a+c*r0, b+c*r1
        uv = lambda i, h: np.stack([t[i]*max(r0, .05)*s, np.full(len(i), h*s)], 1)
        i, j = np.arange(k), np.arange(1, k+1)
        q = np.stack([A[i], A[j], B[j], B[i]], 1)
        n = np.stack([c[i], c[j], c[j], c[i]], 1)
        Q = np.stack([uv(i, 0), uv(j, 0), uv(j, L), uv(i, L)], 1)
        self.add(m, np.concatenate([q[:, [0, 1, 2]], q[:, [0, 2, 3]]]), np.concatenate([Q[:, [0, 1, 2]], Q[:, [0, 2, 3]]]), n=np.concatenate([n[:, [0, 1, 2]], n[:, [0, 2, 3]]]))
        if cap:
            self.add(m, np.stack([np.repeat(b[None], k, 0), B[i], B[j]], 1), np.zeros((k, 3, 2)))
            self.add(m, np.stack([np.repeat(a[None], k, 0), A[j], A[i]], 1), np.zeros((k, 3, 2)))

    def box(self, m, c, s, uv=1.):
        c, s = np.array(c, float), np.array(s, float)/2
        for ax in range(3):
            for sg in (1, -1):
                u, v = np.zeros(3), np.zeros(3)
                u[(ax+1) % 3], v[(ax+2) % 3] = s[(ax+1) % 3], s[(ax+2) % 3]
                o = np.zeros(3); o[ax] = sg*s[ax]
                q = [c+o-u-v, c+o+u-v, c+o+u+v, c+o-u+v]
                if sg < 0:
                    q = q[::-1]
                a, b = np.linalg.norm(u)*2*uv, np.linalg.norm(v)*2*uv
                self.quads(m, [q], [[[0, 0], [a, 0], [a, b], [0, b]]])

    def card(self, m, c, size, normal, up=(0, 0, 1)):
        """Cartel cuadrado o rectangular que mira hacia normal."""
        c, n = np.array(c, float), np.array(normal, float)
        r = np.cross(up, n); r /= np.linalg.norm(r)
        u = np.cross(n, r); u /= np.linalg.norm(u)
        w, h = r*size[0]/2, u*size[1]/2
        self.quads(m, [[c-w-h, c+w-h, c+w+h, c-w+h]], [[[0, 0], [1, 0], [1, 1], [0, 1]]])


def tree(P, name, leaf, seed, crown, n, size, trunk, low):
    """Arbol de altura 1 m x escala: tronco, ramas y ramilletes con la normal orientada hacia fuera (copa redonda y mullida)."""
    P.name = name
    r = np.random.default_rng(seed)
    cx, cz, rx, rz = crown
    H = 8.
    P.tube('bark', [0, 0, -.3], [.05, .02, H*cz*.55], trunk, trunk*.75, 9, False, .5)
    P.tube('bark', [.05, .02, H*cz*.55], [0, .05, H*(cz+rz*.5)], trunk*.75, trunk*.25, 7, False, .5)
    pts = []
    while len(pts) < n:
        v = r.normal(size=3); v /= np.linalg.norm(v)
        q = v*r.uniform(.55, 1)**.6
        if low == 'cone':
            h = r.random()
            t = r.uniform(0, 2*np.pi)
            R = rx*(1-h)**.8*r.uniform(.6, 1)
            pts.append((np.array([R*np.cos(t), R*np.sin(t), cz-rz+2*rz*h])*H, np.array([np.cos(t), np.sin(t), .35])))
        else:
            if low == 'flat' and q[2] < -.25:
                continue
            pts.append((np.array([q[0]*rx, q[1]*rx, cz+q[2]*rz])*H, v))
    for k in range(0 if low == 'cone' else 11):
        q = pts[k*3][0]
        P.tube('bark', [0, 0, H*(cz-rz*.75)+k*.12], q*.85+np.array([0, 0, .1]), trunk*.35, .02, 5, False, .5)
    for q, v in pts:
        s = size*r.uniform(.75, 1.25)
        d = v+r.normal(size=3)*.55; d /= np.linalg.norm(d)
        a = np.cross(d, r.normal(size=3)); a /= np.linalg.norm(a)
        b = np.cross(d, a)
        c = np.array([q-a*s-b*s, q+a*s-b*s, q+a*s+b*s, q-a*s+b*s])
        uv = np.array([[0, 0], [1, 0], [1, 1], [0, 1]])*(1 if low == 'cone' else 2)   # hojas a tamano real: la textura se repite 2x2 en cada ramillete
        nn = v/np.linalg.norm(v)*.8+np.array([0, 0, .35]); nn /= np.linalg.norm(nn)
        P.add(leaf, [c[[0, 1, 2]], c[[0, 2, 3]]], [uv[[0, 1, 2]], uv[[0, 2, 3]]], n=np.broadcast_to(nn, (2, 3, 3)))


def prototypes():
    P = Proto()
    tree(P, 'plane_a', 'leaf_plane', 1, (0, .64, .30, .34), 230, .62, .17, '')
    tree(P, 'plane_b', 'leaf_plane', 2, (0, .60, .36, .36), 250, .64, .20, '')
    tree(P, 'olive', 'leaf_olive', 3, (0, .60, .46, .36), 150, .95, .28, '')
    tree(P, 'pine', 'leaf_pine', 4, (0, .76, .40, .22), 190, .72, .17, 'flat')
    tree(P, 'cypress', 'leaf_cypress', 5, (0, .52, .13, .47), 170, .55, .10, 'cone')
    P.name = 'shrub'
    for q in rng.normal(size=(34, 3)):
        v = q/np.linalg.norm(q); v[2] = abs(v[2])
        a = np.cross(v, rng.normal(size=3)); a /= np.linalg.norm(a); b = np.cross(v, a)
        c = v*[.5, .5, .55]+[0, 0, .15]; s = .36
        u = np.array([[0, 0], [1, 0], [1, 1], [0, 1]]); k = np.array([c-a*s-b*s, c+a*s-b*s, c+a*s+b*s, c-a*s+b*s])
        P.add('leaf_hedge', [k[[0, 1, 2]], k[[0, 2, 3]]], [u[[0, 1, 2]], u[[0, 2, 3]]], n=np.broadcast_to(v, (2, 3, 3)))
    P.name = 'lamp'      # farola del campus: fuste oscuro y tulipa de cono invertido
    P.tube('dark_metal', [0, 0, 0], [0, 0, .9], .085, .075, 10); P.tube('dark_metal', [0, 0, .9], [0, 0, 4.3], .05, .04, 8)
    P.tube('lamp_glass', [0, 0, 4.3], [0, 0, 4.75], .07, .24, 10); P.tube('dark_metal', [0, 0, 4.75], [0, 0, 4.82], .29, .27, 12)
    P.name = 'street_lamp'
    P.tube('galva', [0, 0, 0], [0, 0, 8], .09, .055, 10); P.tube('galva', [0, 0, 7.95], [1.7, 0, 8.35], .04, .035, 8); P.box('dark_metal', [2.0, 0, 8.38], [.75, .28, .11])
    P.box('lamp_glass', [2.0, 0, 8.315], [.6, .22, .03])
    P.name = 'bench'
    for y in (-.75, .75):
        P.box('dark_metal', [0, y, .21], [.42, .06, .42]); P.box('dark_metal', [-.24, y, .6], [.05, .06, .5])
    for k in range(4):
        P.box('wood', [-.16+k*.115, 0, .44], [.095, 1.9, .035])
    for k in range(3):
        P.box('wood', [-.215, 0, .58+k*.125], [.03, 1.9, .095])
    P.name = 'bin'
    P.tube('dark_metal', [0, 0, 0], [0, 0, .95], .035, .035, 6); P.tube('dark_metal', [.19, 0, .45], [.19, 0, .95], .16, .2, 12)
    P.name = 'shelter'
    for x in (-1.9, 1.9):
        P.box('galva', [x, -.6, 1.2], [.07, .07, 2.4]); P.box('galva', [x, .5, 1.2], [.07, .07, 2.4])
    P.box('dark_metal', [0, 0, 2.45], [4.2, 1.6, .1]); P.box('glass_clear', [0, -.6, 1.25], [3.7, .02, 1.9]); P.box('wood', [0, -.3, .47], [2.6, .35, .05]); P.box('galva', [0, -.3, .23], [.1, .1, .45])
    for k in range(13):
        P.name = f'sign_{k}'
        for x in (-.72, .72):
            P.box('red_paint', [0, x, .7], [.06, .06, 1.4])
        P.box('white_paint', [0, 0, 1.05], [.03, 1.38, .69]); P.card(f'sign_{k}', [.018, 0, 1.05], (1.38, .69), (1, 0, 0)); P.card(f'sign_{k}', [-.018, 0, 1.05], (1.38, .69), (-1, 0, 0))
    # Semaforo de vehiculos: baculo + caja 3 x 200 mm. Las lentes van aparte porque cambian de estado. +x mira al conductor
    def visor(x, y, z, r):
        for t in np.linspace(-.15, np.pi+.15, 9):
            a, b = np.array([np.cos(t), np.sin(t)]), np.array([np.cos(t+.43), np.sin(t+.43)])
            q = [[x, y+a[0]*r, z+a[1]*r], [x, y+b[0]*r, z+b[1]*r], [x+.17, y+b[0]*r, z+b[1]*r], [x+.17, y+a[0]*r, z+a[1]*r]]
            P.quads('black_plastic', [q, q[::-1]], np.zeros((2, 4, 2)))
    P.name = 'fountain'     # vaso bajo, setos y surtidor, como en las glorietas del barrio
    P.tube('panel_granite', [0, 0, -.2], [0, 0, .45], 3.2, 3.2, 28, False); P.tube('panel_granite', [0, 0, .45], [0, 0, .46], 3.2, 2.8, 28, False); P.tube('water', [0, 0, .28], [0, 0, .33], 2.85, 2.85, 28)
    P.tube('jet', [0, 0, .3], [0, 0, 5.2], .14, .32, 10); P.tube('jet', [0, 0, 5.2], [0, 0, 5.9], .32, .05, 10)
    for k in range(8):
        a = k*np.pi/4; q = np.array([np.cos(a), np.sin(a), 0]); P.tube('jet', q*1.9+[0, 0, .3], q*1.2+[0, 0, 1.2], .04, .06, 6); P.tube('jet', q*1.2+[0, 0, 1.2], q*.5+[0, 0, .35], .06, .1, 6)
    for k, m in enumerate(('green_bin', 'signal_yellow', 'blue_paint')):   # contenedores de reciclaje
        P.name = f'container_{k}'; P.box(m, [0, 0, .85], [1.1, 1.5, 1.4]); P.box('dark_metal', [0, 0, 1.6], [1.16, 1.56, .1]); P.box('dark_metal', [0, 0, .08], [.9, 1.3, .16])
    P.name = 'signal_vehicle'
    P.tube('signal_post', [-.16, 0, 0], [-.16, 0, 3.3], .06, .05, 10); P.box('signal_box', [-.02, 0, 2.75], [.16, .30, .94]); P.box('galva', [-.13, 0, 2.95], [.1, .06, .06])
    for z in (3.04, 2.75, 2.46):
        visor(.06, 0, z, .115)
    P.name = 'signal_ped'
    P.tube('signal_post', [-.16, 0, 0], [-.16, 0, 2.75], .055, .05, 10); P.box('signal_box', [-.02, 0, 2.36], [.16, .30, .62]); P.box('galva', [-.13, 0, 2.4], [.1, .06, .06])
    P.box('signal_yellow', [-.08, 0, 1.05], [.09, .11, .22])
    for z in (2.51, 2.21):
        P.box('black_plastic', [.11, 0, z+.135], [.12, .27, .012])
    for k, (n, size) in enumerate((('lens_red', .2), ('lens_amber', .2), ('lens_green', .2), ('ped_red', .25), ('ped_green', .25))):
        for s in ('', '_off'):
            P.name = n+s
            P.card(n+s, [0, 0, 0], (size, size), (1, 0, 0))
    P.save('props')


def heights(xy, off):
    xy = np.asarray(xy, float).reshape(-1, 2)
    return terrain(xy[:, 0], xy[:, 1])+off


def main():
    prototypes()
    L = pickle.load(open(BUILD/'layers.pkl', 'rb'))
    foot = pickle.load(open(BUILD/'footprints.pkl', 'rb'))
    cross = {c['id']: c for c in json.loads((BUILD/'crossings.json').read_text())}
    conf = json.loads((ROOT/'config/traffic.json').read_text())
    ways, nodes = osm()
    hard = L['road'].buffer(.5).union(L['drive'].buffer(-.6)).union(L['paving'].buffer(.1)).union(L['cycle'].buffer(.2)).union(unary_union([oriented_box(c) for c in cross.values()]))
    shapely.prepare(hard)
    btree = STRtree(foot)
    nob = lambda p, d: len(btree.query(p.buffer(d), 'intersects')) == 0
    I = {}

    def put(proto, x, y, yaw=0., s=1., off=KERB-.03):
        I.setdefault(proto, []).append([round(float(x), 3), round(float(y), 3), round(float(terrain(x, y))+off, 3), round(float(yaw), 4), round(float(s), 3)])
    # --- arboles: maximos locales del modelo de vegetacion LiDAR
    v, (gx, gy, c) = raster('mdsn_v025')
    s = gaussian_filter(np.where(v > 25, 0, v), .6)
    pk = (s == maximum_filter(s, 3)) & (s > 1.6)
    J, K = np.nonzero(pk)
    pts = np.stack([gx+(K+.5)*c, gy+(J+.5)*c], 1)+rng.uniform(-.7, .7, (len(J), 2))
    h = np.minimum(np.maximum(v[J, K], s[J, K]), 17)
    # el LiDAR es anterior a parte del arbolado: la ortofoto aporta las copas que faltan (manchas verde oscuro)
    from PIL import Image; Image.MAX_IMAGE_PIXELS = None
    from scipy.ndimage import distance_transform_edt, binary_opening
    im = np.asarray(Image.open(DATA/'ortho.jpg').resize((4000, 4000), Image.BOX), np.float32)
    q = im.sum(-1)+1; ex = (2*im[..., 1]-im[..., 0]-im[..., 2])/q
    dt = gaussian_filter(distance_transform_edt(binary_opening((ex > .035) & (q/3 < 88), iterations=2))*.5, 1.2)
    J2, K2 = np.nonzero((dt == maximum_filter(dt, 9)) & (dt > .95))
    p2 = np.stack([-1000+(K2+.5)*.5, 1000-(J2+.5)*.5], 1); r2 = dt[J2, K2]
    ok = np.array([CORE.contains(Point(a)) for a in p2]); p2, r2 = p2[ok], r2[ok]
    print('copas LiDAR', len(pts), 'ortofoto', len(p2))
    pts, h = np.concatenate([pts, p2]), np.concatenate([h, np.clip(r2*2.6+2.2, 3.2, 10)])
    sport = unary_union([poly(w[2]).buffer(1.5) for w in ways if w[3].get('leisure') in ('pitch', 'swimming_pool') and len(w[2]) > 3]+[LAKE, DECK]); shapely.prepare(sport)
    isle = L['light']; shapely.prepare(isle)
    aisle = unary_union([l.buffer(2.6) for w, l in lines(ways, lambda t: t.get('highway') == 'service')]); shapely.prepare(aisle)
    order = np.argsort(-h)
    kept, n = [], 0
    grid = {}
    for k in order:
        x, y = pts[k]
        p = Point(x, y)
        inside = CORE.contains(p)
        if inside and sport.intersects(p):
            continue
        if not inside and (not RING.contains(p) or rng.random() > .30):
            continue
        cell = (int(x//5), int(y//5))
        dmin = 4.2 if inside else 7
        if any(np.hypot(x-a, y-b) < dmin for i in (-2, -1, 0, 1, 2) for j in (-2, -1, 0, 1, 2) for a, b in grid.get((cell[0]+i, cell[1]+j), ())):
            continue
        lot = inside and isle.contains(p) and not aisle.contains(p)   # alcorques entre plazas de aparcamiento
        if inside and not lot and hard.intersects(p):   # en calzada o paseo: se aparta al borde si cabe
            q = np.array(shapely.ops.nearest_points(hard.boundary, p)[0].coords[0]); d = q-[x, y]; m = np.linalg.norm(d)
            if m > 3.2 or m == 0:
                continue
            x, y = q+d/m*.5; p = Point(x, y)
            if hard.intersects(p):
                continue
        if not nob(p, 1.6 if inside else .5):
            continue
        grid.setdefault(cell, []).append((x, y))
        green = L['park'].contains(p)
        r = rng.random()
        if h[k] < 2.6:
            kind = 'shrub'
        elif h[k] < 4.2:
            kind = 'olive' if r < .7 else 'plane_a'
        else:
            kind = ('plane_a' if r < .30 else 'plane_b' if r < .52 else 'pine' if r < .92 else 'cypress') if green else ('plane_a' if r < .5 else 'plane_b' if r < .93 else 'cypress')
        put(kind, x, y, rng.uniform(0, 6.28), h[k]/(1.6 if kind == 'shrub' else 8.), 0. if lot else KERB-.03)
        n += 1
    # --- farolas
    placed = []
    drive4 = L['drive'].buffer(.4)
    for g in (drive4, L['drive'], L['paving'], L['park'], L['road']):
        shapely.prepare(g)

    def free(x, y, d):
        if any(np.hypot(x-a, y-b) < d for a, b in placed):
            return False
        placed.append((x, y)); return True
    for w, l in lines(ways, lambda t: t.get('highway') in ('footway', 'pedestrian')):
        if L['park'].contains(l.centroid) and l.length > 20:
            for k, q in enumerate(np.arange(8, l.length-4, 21)):
                a, b = np.array(l.interpolate(q).coords[0]), np.array(l.interpolate(q+.5).coords[0])
                d = (b-a)/np.linalg.norm(b-a); m = a+np.array([-d[1], d[0]])*(2.75 if k % 2 else -2.75)
                if not drive4.contains(Point(m)) and not L['paving'].contains(Point(m)) and nob(Point(m), .6) and free(*m, 13):
                    put('lamp', *m)
                    if k % 3 == 1:
                        e = m+d*3
                        if nob(Point(e), 1) and not L['drive'].intersects(Point(e).buffer(1)):
                            put('bench', *e, np.arctan2(*(a-m)[::-1]))
                            put('bin', *(m+d*4.6), np.arctan2(*(a-m)[::-1]))
    zebra = unary_union([oriented_box(c) for c in cross.values()])
    for w, l in lines(ways, lambda t: t.get('highway') in STREET):
        for k, q in enumerate(np.arange(10, l.length-5, 30)):
            a, b = np.array(l.interpolate(q).coords[0]), np.array(l.interpolate(q+.5).coords[0])
            d = (b-a)/np.linalg.norm(b-a); s_ = 1 if k % 2 and not lanes(w[3])[1] else -1
            m = a+np.array([-d[1], d[0]])*s_*(street_width(w[3])/2+.6)
            p = Point(m)
            if CORE.contains(p) and not L['drive'].contains(p) and not zebra.intersects(p.buffer(.5)) and nob(p, .5) and free(*m, 16):
                put('street_lamp', *m, np.arctan2(*(a-m)[::-1]))
    # --- mobiliario de OSM
    for i, p, t in nodes:
        q = Point(p)
        if not CORE.contains(q) or L['drive'].contains(q) or not nob(q, .3):
            continue
        if t.get('amenity') == 'bench':
            put('bench', *p, rng.choice([0, np.pi/2]))
        elif t.get('amenity') == 'waste_basket':
            put('bin', *p)
    for i, p, t in nodes:
        if t.get('highway') == 'bus_stop' and CORE.contains(Point(p)):
            q, a = [np.array(g.coords[0]) for g in shapely.ops.nearest_points(L['road'].boundary, Point(p))]
            o = a-q if not L['road'].contains(Point(p)) else q-a
            if np.linalg.norm(o) > .05:
                o /= np.linalg.norm(o); m = q+o*1.9
                if not L['drive'].intersects(Point(m).buffer(.9)) and nob(Point(m), 1):
                    put('shelter', *m, np.arctan2(-o[1], -o[0])-np.pi/2)
    k = 0
    for i, p, t in nodes:
        q = Point(p)
        if not CORE.contains(q): continue
        if t.get('amenity') == 'recycling' and nob(q, .5):
            if L['drive'].contains(q): q = Point(np.array(shapely.ops.nearest_points(L['drive'].boundary, q)[0].coords[0])); 
            put(f'container_{k % 3}', q.x, q.y, 0); k += 1
        elif t.get('amenity') == 'fountain' and not L['road'].contains(q) and nob(q, 3.3) and not LAKE.contains(q):
            put('fountain', *p)
    # --- carteles de los edificios
    way = {w[0]: poly(w[2]) for w in ways if len(w[2]) > 3}; walk = L['side']
    for k, (_, _, wid) in enumerate(json.loads((ROOT/'config/carteles.json').read_text())):
        g = way[wid]; c = g.centroid; e = g.boundary   # en el borde de la parcela mas cercano a una acera, mirando a ella
        q = min((e.interpolate(s_) for s_ in np.arange(0, e.length, 4)), key=lambda q: walk.distance(q)+.004*q.distance(c)+(9 if not nob(q, 1.2) or L['drive'].buffer(1.2).contains(q) else 0))
        a = np.array(shapely.ops.nearest_points(walk, q)[0].coords[0])-[q.x, q.y]; a = a if np.hypot(*a) > .1 else np.array([q.x-c.x, q.y-c.y])
        if CORE.contains(q): put(f'sign_{k}', q.x, q.y, np.arctan2(a[1], a[0]))
    # --- semaforos
    sig = []
    for gi, g in enumerate(conf['signal_groups']):
        cs = [cross[i] for i in g['crossings'] if i in cross]
        if 'center' in g:   # cruce de dos calles: cada brazo con su semaforo de entrada y uno de peatones en cada acera
            for c in cs:
                p, d = np.array(c['p']), np.array(c['dir']); toward = d if d@(np.array(g['center'])-p) > 0 else -d; n_ = np.array([-toward[1], toward[0]])
                if not c['oneway'] or toward@d > 0:
                    put('signal_vehicle', *(p-toward*3.4-n_*(c['width']/2+.75)), np.arctan2(-toward[1], -toward[0])); sig.append(dict(group=gi, kind='vehicle', pose=I['signal_vehicle'][-1]))
                for s_ in (1, -1):
                    put('signal_ped', *(p+n_*s_*(c['width']/2+.65)+toward*2.5), np.arctan2(-n_[1]*s_, -n_[0]*s_)); sig.append(dict(group=gi, kind='ped', pose=I['signal_ped'][-1]))
            continue
        mid = np.mean([c['p'] for c in cs], 0)
        for c in cs:   # conductor: poste a la derecha de la linea de detencion
            p, d = np.array(c['p']), np.array(c['dir'])
            right = np.array([d[1], -d[0]])
            q = p-d*3.4+right*(c['width']/2+.75)
            put('signal_vehicle', *q, np.arctan2(-d[1], -d[0]))
            sig.append(dict(group=gi, kind='vehicle', pose=I['signal_vehicle'][-1]))
        far = max(cs, key=lambda c: np.linalg.norm(np.array(c['p'])-mid)) if len(cs) > 1 else cs[0]
        d = np.array(cs[0]['dir']); n_ = np.array([-d[1], d[0]])
        ext = max(abs(float((np.array(c['p'])-mid)@n_))+c['width']/2 for c in cs)
        for s_ in (1, -1):   # peaton: uno a cada lado, mirando al otro
            q = mid+n_*s_*(ext+.65)+d*s_*2.5
            put('signal_ped', *q, np.arctan2(-n_[1]*s_, -n_[0]*s_))
            sig.append(dict(group=gi, kind='ped', pose=I['signal_ped'][-1]))
    (BUILD/'signals.json').write_text(json.dumps(sig))
    # --- coches aparcados
    spots = json.loads((BUILD/'parking.json').read_text())
    taken = STRtree([Point(p[:2]) for k in ('plane_a', 'plane_b', 'olive', 'pine', 'cypress', 'lamp', 'street_lamp') for p in I.get(k, [])])
    for x, y, a in spots:
        if rng.random() < .62 and len(taken.query(Point(x, y).buffer(2.0), 'intersects')) == 0:
            car = rng.choice(['hatch_white', 'hatch_grey', 'hatch_blue', 'hatch_red', 'hatch_black', 'prius', 'pickup'], p=[.24, .22, .13, .1, .18, .1, .03])
            put(car, x, y, a+(np.pi if rng.random() < .3 else 0)+rng.normal(0, .02), 1, 0.)
    (BUILD/'instances.json').write_text(json.dumps(I))
    print({k: len(x) for k, x in I.items()})


def oriented_box(c):
    from ground import oriented
    return oriented(c['p'], c['dir'], 5, c['width']+3)


if __name__ == '__main__':
    main()
