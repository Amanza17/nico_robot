"""Edificios: planta y numero de alturas del Catastro, altura real del LiDAR, fachadas segun fotos del barrio."""
import json
import numpy as np, shapely
from shapely.geometry import Point, Polygon, box
from shapely.strtree import STRtree
from shapely.ops import unary_union
from multiprocessing import Pool
from lib import *

PARTS = 8

rng = np.random.default_rng(4)
# muro, metros por textura, (ancho, alto, separacion, antepecho) de ventana, persianas, cinta
STYLE = {
    'grey_panel': ('panel_grey', 3.6, (2.6, 1.3, 3.6, 1.0), 0, 0),
    'pink_panel': ('panel_pink', 3.6, (2.1, 1.35, 3.4, 1.0), .35, 0),
    'ribbon': ('panel_grey', 3.6, (3.0, 1.5, 3.25, .95), 0, 1),
    'granite': ('panel_granite', 2.4, (3.0, 1.5, 3.3, 1.0), 0, 1),
    'ochre': ('panel_ochre', 3.2, (1.6, 1.8, 2.7, .9), 0, 0),
    'white': ('panel_white', 3.0, (2.4, 1.3, 5.0, 1.1), 0, 0),
    'hospital': ('panel_white', 3.0, (2.6, 1.5, 3.1, 1.0), .2, 1),
    'brick_red': ('brick_red', 2.0, (1.5, 1.35, 3.3, .95), .8, 0),
    'brick_ochre': ('brick_ochre', 2.0, (1.6, 1.35, 3.5, .95), .8, 0),
    'brick_brown': ('brick_brown', 2.0, (1.4, 1.35, 3.1, .95), .8, 0),
    'plaster': ('plaster', 3.0, (1.3, 1.25, 3.4, .95), .8, 0),
    'corten': ('corten', 2.0, (3.4, 3.0, 3.6, .25), 0, 1),
    'brick_orange': ('brick_orange', 2.0, (1.5, 1.35, 3.2, .95), .8, 0),
    'junta': ('brick_orange', 2.0, (3.0, 1.9, 3.3, .7), 0, 1),
    'school': ('brick_orange', 2.0, (2.6, 1.5, 3.2, .95), .5, 1),
    'mall': ('brick_brown', 2.0, (4.0, 1.6, 9.0, 2.6), 0, 0),
    'shed': ('metal_wall', 2.0, (3.0, .9, 8.0, 3.2), 0, 0),
}
PLACES = []   # (poligono, estilo): centro comercial, colegios y edificios publicos, por OSM
for w in osm()[0]:
    t = w[3]
    if len(w[2]) > 3 and ('Plaza Loranca' in t.get('name', '') or t.get('amenity') in ('school', 'kindergarten', 'college', 'hospital', 'clinic', 'community_centre') or t.get('leisure') in ('sports_centre', 'sports_hall')):
        PLACES.append((poly(w[2]), 'mall' if 'Plaza Loranca' in t.get('name', '') else 'school'))
PLACES.append((box(20, -175, 90, -80), 'junta'))


def footprints():
    raw = json.loads((DATA/'parts.json').read_text())
    P = []
    for f, R in raw.values():
        g = Polygon(R[0], [r for r in R[1:] if len(r) > 3]).buffer(0)
        if g.is_empty or g.area < 6 or not RING.intersects(g):
            continue
        P += [(p, f) for p in shapely.get_parts(shapely.get_parts(g)) if p.geom_type == 'Polygon' and p.area > 6]
    have = STRtree([p for p, _ in P])
    for w in osm()[0]:  # OSM completa lo que el Catastro aun no tiene
        t = w[3]
        if 'building' in t and len(w[2]) > 3 and t['building'] not in ('roof', 'carport'):
            g = poly(w[2])
            if g.area > 20 and RING.contains(g) and g.geom_type == 'Polygon':
                near = have.query(g, 'intersects')
                if sum(P[i][0].intersection(g).area for i in near) < .25*g.area:
                    P.append((g, int(float(t.get('building:levels', 2)))))
    out = []
    lid, (gx, gy, c) = raster('mdsn_e025')
    for g, f in P:
        x0, y0, x1, y1 = g.bounds
        X, Y = np.meshgrid(np.arange(x0+.6, x1, 1.6), np.arange(y0+.6, y1, 1.6))
        pt = shapely.points(X.ravel(), Y.ravel())
        m = shapely.contains(g, pt)
        s = sample('mdsn_e025', X.ravel()[m], Y.ravel()[m]) if m.any() else np.zeros(1)
        tall = float(np.percentile(s, 70)) if (s > 2).mean() > .5 else 0.
        if f == 0 and tall < 2.5:
            continue           # patio, piscina o sotano
        h = max(f, 1)*3.15+.5
        if tall and .6*h < tall < 1.9*h+3:
            h = tall           # el LiDAR manda cuando es coherente con las plantas
        elif f == 0:
            h = tall
        out.append([g, max(1, f or round(h/3.3)), float(min(h, 45))])
    return out


def style_of(g, floors, h, row):
    """row: numero de la hilera de edificios adosados, para que toda ella sea igual."""
    q = g.representative_point()
    for b, s in PLACES:
        if b.contains(q):
            return 'shed' if s == 'mall' and g.area > 9000 else s
    if g.area > 700 and floors <= 1:
        return 'shed'
    k = (row*7919) % 100
    if floors >= 4:
        return 'brick_orange' if k < 45 else 'brick_red' if k < 70 else 'brick_brown' if k < 85 else 'brick_ochre'
    return 'brick_orange' if k < 38 else 'plaster' if k < 62 else 'brick_red' if k < 82 else 'brick_ochre'


def wall(M, a, b, z0, z1, base, st, floors, height, detail, street=True):
    """Pano de fachada entre a y b (exterior a la derecha). z0: arranque visible, base: cota del suelo del edificio."""
    mat, sc, (ww, wh, gap, sill), shutter, ribbon = STYLE[st]
    d = b-a
    L = float(np.hypot(*d))
    d = d/L
    o = np.array([d[1], -d[0]])

    def P(u, z, dep=0.):
        return np.stack([a[0]+d[0]*u-o[0]*dep, a[1]+d[1]*u-o[1]*dep, np.broadcast_to(z, np.shape(u))], -1)

    def quad(m, u0, u1, v0, v1, dep=0., s=None):
        q = np.stack([P(u0, v0, dep), P(u1, v0, dep), P(u1, v1, dep), P(u0, v1, dep)], -2)
        uv = np.stack([np.stack([u0, v0], -1), np.stack([u1, v0], -1), np.stack([u1, v1], -1), np.stack([u0, v1], -1)], -2)/(s or sc)
        M.quads(m, q, uv)
    fh = max(2.7, (height-.5)/floors)
    n = int((L-1.0)//gap)
    A = lambda x: np.atleast_1d(np.asarray(x, float))
    if n < 1 or z1-z0 < 2.2:
        quad(mat, A(0), A(L), A(z0-(.8 if z0 <= base+.1 else 0)), A(z1))
        return
    if not detail:  # lejos: una textura con ventanas basta
        far = 'far_'+('shed' if st == 'shed' else 'white' if mat in ('panel_white', 'plaster') else 'brick')
        q = np.stack([P(A(0), z0-1.), P(A(L), z0-1.), P(A(L), z1), P(A(0), z1)], -2)
        v0, v1, u1 = (z0-1-base)/fh/4, (z1-base)/fh/4, max(1, round(L/3.2))/4
        M.quads(far, q, np.array([[[0, v0], [u1, v0], [u1, v1], [0, v1]]]))
        return
    m0 = (L-n*gap)/2
    u = m0+(np.arange(n)+.5)*gap
    w = np.full(n, min(ww, gap-.25))
    zs = z0-.8 if z0 <= base+.1 else z0
    prev = zs
    for k in range(floors):
        f = base+k*fh
        s, t = f+sill, f+sill+wh
        if st == 'shed':
            s, t = base+max(2.4, height*.62), base+max(2.4, height*.62)+wh
        if s < z0+.25 or t > z1-.35:
            continue
        ground = k == 0 and st not in ('shed',) and floors > 1
        l, r = u-w/2, u+w/2
        var = np.where(rng.random(n) < shutter, rng.choice([1, 2, 3], n, p=[.5, .3, .2]), 0)
        uvw = np.stack([np.stack([(var+i)/4, np.full(n, float(j))], -1) for i, j in ((.01, 0), (.99, 0), (.99, 1), (.01, 1))], -2)
        if k >= 2 or not street:   # de la segunda planta para arriba y en patios: ventana plana, sin hueco en el muro
            M.quads('window', np.stack([P(l, np.full(n, s), -.02), P(r, np.full(n, s), -.02), P(r, np.full(n, t), -.02), P(l, np.full(n, t), -.02)], -2), uvw)
            continue
        quad(mat, A(0), A(L), A(prev), A(s))
        prev = t
        gl, gr = np.concatenate([[0], r]), np.concatenate([l, [L]])
        quad('mullion' if ribbon and False else mat, gl, gr, np.full(n+1, s), np.full(n+1, t))
        dep = .16
        S, T_ = np.full(n, s), np.full(n, t)
        # jambas, dintel y alfeizar
        rev = [np.stack([P(l, S), P(l, S, dep), P(l, T_, dep), P(l, T_)], -2), np.stack([P(r, S, dep), P(r, S), P(r, T_), P(r, T_, dep)], -2),
               np.stack([P(l, S, -.04), P(r, S, -.04), P(r, S, dep), P(l, S, dep)], -2), np.stack([P(l, T_, dep), P(r, T_, dep), P(r, T_), P(l, T_)], -2)]
        uv = np.broadcast_to(np.array([[0, 0], [.1, 0], [.1, .4], [0, .4]]), (n, 4, 2))
        for q in rev:
            M.quads('frame', q, uv)
        M.quads('window', np.stack([P(l, S, dep), P(r, S, dep), P(r, T_, dep), P(l, T_, dep)], -2), uvw)
    if street and n >= 2 and st.startswith(('brick', 'plaster')) and z0 <= base+.1:   # puerta de la casa o portal, entre dos ventanas
        c, hw, h_ = m0+gap*(1 if floors < 4 else n//2), .5 if floors < 4 else .8, 2.1 if floors < 4 else 2.4
        quad('door' if floors < 4 else 'car_glass', A(c-hw), A(c+hw), A(base+.02), A(base+h_), -.03)
    if street and floors >= 4 and L > 9 and st.startswith('brick'):   # terrazas voladas con peto de ladrillo
        c = u[1::3]; l, r, D = c-1.45, c+1.45, 1.1
        for k in range(1, floors):
            f = base+k*fh
            if f-.2 < z0 or f+1.1 > z1: continue
            lo, hi, fl = (np.full(len(c), x) for x in (f-.18, f+1.0, f+.02))
            for m_, q, wd, ht in ((mat, [P(l, lo, -D), P(r, lo, -D), P(r, hi, -D), P(l, hi, -D)], 2.9, 1.18), (mat, [P(l, lo), P(l, lo, -D), P(l, hi, -D), P(l, hi)], D, 1.18), (mat, [P(r, lo, -D), P(r, lo), P(r, hi), P(r, hi, -D)], D, 1.18),
                                  ('trim', [P(l, lo), P(r, lo), P(r, lo, -D), P(l, lo, -D)], 2.9, D), ('trim', [P(l, fl, -D), P(r, fl, -D), P(r, fl), P(l, fl)], 2.9, D), ('trim', [P(l, hi, -D-.05), P(r, hi, -D-.05), P(r, hi, -D+.12), P(l, hi, -D+.12)], 2.9, .2)):
                M.quads(m_, np.stack(q, -2), np.broadcast_to(np.array([[0, 0], [wd, 0], [wd, ht], [0, ht]])/sc, (len(c), 4, 2)))
    if prev < z1:
        quad(mat, A(0), A(L), A(prev), A(z1))


def flat_roof(M, g, z, tile='roof_gravel', par=.0):
    t = shapely.get_coordinates(shapely.get_parts(shapely.constrained_delaunay_triangles(g))).reshape(-1, 4, 2)[:, :3]
    a, b = t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]
    s = a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]
    t[s < 0] = t[s < 0][:, ::-1]
    M.add(tile, np.concatenate([t, np.full(t.shape[:2]+(1,), z)], 2), t/4)


def long_roofs(B, row, tone):
    """Tejados corridos: el Catastro trocea cada adosado en varios cuerpos, pero la hilera entera comparte alero y cumbrera.
    Iguala la altura de los cuerpos de 2 a 4 plantas de cada hilera (modifica B) y devuelve [(planta, cota del alero, teja)] y los cuerpos cubiertos."""
    from collections import defaultdict
    H = defaultdict(list); out, done = [], set()
    for i, (g, f, h) in enumerate(B): H[row[i]].append(i)
    for r, I in H.items():
        if max(B[i][1] for i in I) > 4 or not CORE.contains(B[I[0]][0].representative_point()) or any(b.contains(B[I[0]][0].representative_point()) for b, _ in PLACES):
            continue
        I = [i for i in I if B[i][1] >= 2]; todo = [(p, 0) for p in shapely.get_parts(unary_union([B[i][0].buffer(.08, join_style='mitre', mitre_limit=1.5) for i in I]))] if I else []
        while todo:
            p, n = todo.pop(); p = shapely.make_valid(p)
            if p.geom_type != 'Polygon':
                todo += [(q, n) for q in shapely.get_parts(p) if q.geom_type == 'Polygon']; continue
            if p.area < 45: continue
            q = np.array(p.minimum_rotated_rectangle.exterior.coords)[:4]
            if np.hypot(*(q[1]-q[0])) < np.hypot(*(q[2]-q[1])): q = np.roll(q, -1, 0)
            L, W = np.hypot(*(q[1]-q[0])), np.hypot(*(q[2]-q[1])); u = (q[1]-q[0])/L
            mine = [i for i in I if i not in done and p.contains(B[i][0].representative_point())]
            if not mine: continue
            z = [float(np.median(terrain(*np.array(B[i][0].exterior.coords).T)))+.05 for i in mine]
            if (p.area/(L*W) < .72 or W > 17 or max(z)-min(z) > 1.6) and n < 5 and L > 14:   # en L, en U o en cuesta: se parte por la mitad
                m = q.mean(0); w = np.array([-u[1], u[0]]); far = lambda s: Polygon([m+w*200, m-w*200, m-w*200+u*s*200, m+w*200+u*s*200])
                todo += [(p.intersection(far(1)), n+1), (p.intersection(far(-1)), n+1)]; continue
            if W > 17 or p.area/(L*W) < .5: continue
            A = np.array([B[i][0].area for i in mine]); T = np.array([a+B[i][2] for a, i in zip(z, mine)]); o = np.argsort(T); eave = float(T[o][np.searchsorted(np.cumsum(A[o]), A.sum()*.5)]); eave = max(eave, max(z)+5.2)
            for a, i in zip(z, mine):
                B[i][2] = eave-a; B[i][1] = max(2, round((eave-a)/3.1)); done.add(i)
            out.append((p, u, q.mean(0), W, eave, tone[mine[0]], row[mine[0]]))
    return out, done


def ridge_roof(M, p, u, c, W, z, tile, side):
    """Dos aguas sobre una planta cualquiera: la altura solo depende de la distancia a la cumbrera."""
    w = np.array([-u[1], u[0]]); half = W/2+.35; top = min(3.3, W*.22)
    up = lambda q: z+top*np.clip(1-abs((q-c)@w)/half, 0, 1)
    for s_ in (1, -1):
        side_ = Polygon([c-u*300, c+u*300, c+u*300+w*s_*60, c-u*300+w*s_*60])
        for g in shapely.get_parts(p.buffer(.35, join_style='mitre', mitre_limit=1.5).intersection(side_)):
            if g.geom_type != 'Polygon' or g.area < .05: continue
            t = shapely.get_coordinates(shapely.get_parts(shapely.constrained_delaunay_triangles(g))).reshape(-1, 4, 2)[:, :3]
            a, b = t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]; neg = a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0] < 0; t[neg] = t[neg][:, ::-1]
            v = np.concatenate([t, up(t)[..., None]], 2); uv = np.stack([(t-c)@u/2, abs((t-c)@w)/2*np.hypot(1, top/half)], -1)
            M.add(tile, v, uv); M.add(tile, v[:, ::-1]-[0, 0, .06], uv[:, ::-1])
        for g in shapely.get_parts(p.intersection(side_)):   # hastiales
            if g.geom_type != 'Polygon' or g.area < .05: continue
            e = np.array(shapely.geometry.polygon.orient(g).exterior.coords); a, b = e[:-1], e[1:]; keep = (np.hypot(*(b-a).T) > .05) & ~((abs((a-c)@w) < .02) & (abs((b-c)@w) < .02)); a, b = a[keep], b[keep]
            if not len(a): continue
            za, zb, L = up(a)-.03, up(b)-.03, np.hypot(*(b-a).T); k = lambda x, y: np.column_stack([x, y])
            M.quads(side, np.stack([k(a, np.full(len(a), z)), k(b, np.full(len(a), z)), k(b, zb), k(a, za)], 1), np.stack([k(0*L, 0*L), k(L, 0*L), k(L, zb-z), k(0*L, za-z)], 1)/2)


def gable(M, g, z, tile='roof_tile'):
    """Tejado a dos aguas de teja sobre plantas casi rectangulares."""
    r = np.array(g.minimum_rotated_rectangle.exterior.coords)[:4]
    if shapely.Polygon(r).exterior.is_ccw is False:
        r = r[::-1]
    if np.hypot(*(r[1]-r[0])) < np.hypot(*(r[2]-r[1])):
        r = np.roll(r, -1, 0)
    c = r.mean(0)
    r = c+(r-c)*(1+.5/np.maximum(4, np.linalg.norm(r-c, axis=1, keepdims=True)))
    return slopes(M, r, np.hypot(*(r[1]-r[0])), np.hypot(*(r[2]-r[1])), z, tile, 'plaster')


def slopes(M, r, W, H, z, tile, side):
    top = min(3.2, H*.24)
    m0, m1 = (r[0]+r[3])/2, (r[1]+r[2])/2
    v = lambda p, h: [p[0], p[1], z+h]
    s = np.hypot(H/2, top)
    for q, u in (([v(r[0], 0), v(r[1], 0), v(m1, top), v(m0, top)], W), ([v(r[2], 0), v(r[3], 0), v(m0, top), v(m1, top)], W)):
        M.quads(tile, [q], [[[0, 0], [u/2, 0], [u/2, s/2], [0, s/2]]])
        M.quads(tile, [q[::-1]], [[[0, 0], [u/2, 0], [u/2, s/2], [0, s/2]]])
    for x, y, m in ((r[1], r[2], m1), (r[3], r[0], m0)):
        M.add(side, [[v(x, 0), v(y, 0), v(m, top)]], [[[0, 0], [H/3, 0], [H/6, top/3]]])
    return top


def build(job):
    B, part, row, tone, street_, ridge = job
    global rng
    rng = np.random.default_rng(100+part)
    M = Meshes()
    tree = STRtree([b[0] for b in B])
    zb = []
    for g, f, h in B:
        c = np.array(g.exterior.coords)
        zb.append(float(np.median(terrain(c[:, 0], c[:, 1])))+.05)
    zmin = [float(terrain(*np.array(g.exterior.coords).T).min()) for g, _, _ in B]
    foot = []
    for i, (g, f, h) in enumerate(B):
        if i % PARTS != part:
            continue
        detail = CORE.buffer(-5).intersects(g)
        st = style_of(g, f, h, row[i])
        base, top = zb[i], zb[i]+h
        g = shapely.set_precision(g.simplify(.12), .01)
        if g.geom_type != 'Polygon' or g.is_empty:
            continue
        g = shapely.geometry.polygon.orient(g)
        rect = g.area/max(1, g.minimum_rotated_rectangle.area)
        tiled = f <= 3 and rect > .88 and 35 < g.area < 420 and st in ('plaster', 'brick_red', 'brick_ochre', 'brick_orange')
        tiled = tiled and i not in ridge
        parapet = 0 if tiled or i in ridge or st == 'shed' else .7
        if i not in ridge:
            flat_roof(M, g, top)
        if tiled:
            gable(M, g, top, tone[i])
        for ring in [g.exterior, *g.interiors]:
            c = np.array(ring.coords)
            for a, b in zip(c[:-1], c[1:]):
                L = np.hypot(*(b-a))
                if L < .15:
                    continue
                d = (b-a)/L
                m = (a+b)/2+np.array([d[1], -d[0]])*.35
                z0 = base
                for j in tree.query(Point(m), 'intersects'):  # medianera: solo se ve lo que sobresale
                    if j != i and B[j][0].contains(Point(m)):
                        z0 = max(z0, zb[j]+B[j][2])
                if z0 >= top+parapet-.05:
                    continue
                wall(M, a, b, z0 if z0 > base else min(base, zmin[i]), top+parapet, base, st, f, h, detail, street_.contains(Point(m)) if detail else False)
                if parapet and detail:  # cara interior y albardilla
                    n = np.array([-d[1], d[0]])*.25
                    v = lambda p, z: [p[0], p[1], z]
                    M.quads('trim', [[v(a, top+parapet), v(b, top+parapet), v(b+n, top+parapet), v(a+n, top+parapet)], [v(b+n, top), v(a+n, top), v(a+n, top+parapet), v(b+n, top+parapet)]],
                            np.array([[[0, 0], [L, 0], [L, .2], [0, .2]]]*2)/2)
        if detail and g.area > 250 and st != 'shed':  # climatizacion y casetones
            q = g.buffer(-3)
            x0, y0, x1, y1 = g.bounds
            for _ in range(int(min(10, g.area/160))):
                p = rng.uniform((x0, y0), (x1, y1))
                s = rng.uniform((1.2, 1.2, .9), (3.5, 2.5, 2.2))
                r = box(p[0]-s[0]/2, p[1]-s[1]/2, p[0]+s[0]/2, p[1]+s[1]/2)
                if q.contains(r):
                    c = np.array(shapely.geometry.polygon.orient(r).exterior.coords)
                    for a, b in zip(c[:-1], c[1:]):
                        M.quads('metal_box', [[[*a, top], [*b, top], [*b, top+s[2]], [*a, top+s[2]]]], [[[0, 0], [1, 0], [1, 1], [0, 1]]])
                    M.quads('metal_box', [[[*p_, top+s[2]] for p_ in c[:4]]], [[[0, 0], [1, 0], [1, 1], [0, 1]]])
        foot.append(g)
    return M.d, foot


def rows(B):
    """Hileras: edificios que se tocan. Y color del tejado de cada hilera segun la ortofoto."""
    from PIL import Image; Image.MAX_IMAGE_PIXELS = None
    G = [b[0] for b in B]; a, b = STRtree(G).query([g.buffer(.3) for g in G], 'intersects')
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    row = connected_components(coo_matrix((np.ones(len(a)), (a, b)), (len(G), len(G))), False)[1]
    im = np.asarray(Image.open(DATA/'ortho.jpg').resize((4000, 4000), Image.BOX), float); v = np.zeros((row.max()+1, 3)); n = np.zeros(row.max()+1)
    for g, r in zip(G, row):
        x0, y0, x1, y1 = g.bounds; X, Y = np.meshgrid(np.arange(x0+.5, x1, 1.), np.arange(y0+.5, y1, 1.)); m = shapely.contains_xy(g, X.ravel(), Y.ravel()) & (abs(X.ravel()) < 999) & (abs(Y.ravel()) < 999)
        c = im[((1000-Y.ravel()[m])*2).astype(int), ((X.ravel()[m]+1000)*2).astype(int)]; c = c[c.sum(1) > 170]; v[r] += c.sum(0); n[r] += len(c)
    warm = (v[:, 0]-v[:, 2])/np.maximum(1, v.sum(1))
    print('hileras', len(n), 'de teja naranja', int((warm > .11).sum()))
    return row, ['roof_tile' if warm[r] > .11 else 'roof_brown' for r in row]


def barriers(M):
    """Tapias y vallas de OSM, pretiles del puente y borde del lago."""
    import pickle
    L = pickle.load(open(BUILD/'layers.pkl', 'rb')); ways, _ = osm()
    gaps = unary_union([L['drive'].buffer(.15)]+[l.buffer(1.3) for w, l in lines(ways, lambda t: t.get('highway') in ('footway', 'path', 'pedestrian'))]); shapely.prepare(gaps)
    n = 0

    def strip(c, h, w, mat, top, down=.4, z=None):
        c = np.asarray(c, float); d = np.diff(c, axis=0); q = np.linalg.norm(d, axis=1); keep = q > .02; a, b, d, q = c[:-1][keep], c[1:][keep], d[keep], q[keep]
        if not len(a): return
        d = d/q[:, None]; o = np.stack([d[:, 1], -d[:, 0]], 1)*w/2; za, zb = (terrain(a[:, 0], a[:, 1]), terrain(b[:, 0], b[:, 1])) if z is None else (np.full(len(a), z),)*2; s = np.concatenate([[0], np.cumsum(q)]); k = STYLE.get(mat, (0, 2.))[1] if mat != 'fence' else 2.
        V = lambda p, z_: np.column_stack([p, z_])
        for sg in (1, -1):
            A, B, zA, zB, sA, sB = (a+o, b+o, za, zb, s[:-1], s[1:]) if sg == 1 else (b-o, a-o, zb, za, s[1:], s[:-1])
            lo, hi = (0 if mat == 'fence' else -down), h
            M.quads(mat, np.stack([V(A, zA+lo), V(B, zB+lo), V(B, zB+hi), V(A, zA+hi)], 1), np.stack([np.column_stack([u, np.full(len(u), v)]) for u, v in ((sA/k, 0 if mat == 'fence' else lo/k), (sB/k, 0 if mat == 'fence' else lo/k), (sB/k, 1 if mat == 'fence' else hi/k), (sA/k, 1 if mat == 'fence' else hi/k))], 1))
        if top:
            M.quads(top, np.stack([V(a+o*1.3, za+h), V(b+o*1.3, zb+h), V(b-o*1.3, zb+h), V(a-o*1.3, za+h)], 1), np.zeros((len(a), 4, 2)))
    for w, l in lines(ways, lambda t: t.get('barrier') in ('wall', 'fence', 'hedge')):
        if not l.intersects(CORE): continue
        t = w[3]; g = l.intersection(CORE).difference(gaps); r = w[0] % 100; h = float(t['height']) if t.get('height', '').replace('.', '').isdigit() else 1.9 if t['barrier'] == 'wall' else 1.7
        for p in shapely.get_parts(shapely.line_merge(g) if g.geom_type.startswith('Multi') else g):
            if p.geom_type == 'LineString' and p.length > .6:
                strip(p.segmentize(4).coords, h, .06 if t['barrier'] == 'fence' else .2 if t['barrier'] == 'wall' else .7, 'fence' if t['barrier'] == 'fence' else 'leaf_hedge' if t['barrier'] == 'hedge' else 'brick_orange' if r < 45 else 'plaster' if r < 80 else 'brick_red', 'trim' if t['barrier'] == 'wall' else None); n += 1
    for y in (DECK.bounds[1], DECK.bounds[3]):
        strip([(x, y) for x in range(258, 351, 4)], 1.0, .3, 'panel_granite', 'trim', 4.5)
    for ring in [LAKE.exterior, *LAKE.interiors]:
        for p in shapely.get_parts(shapely.line_merge(ring.difference(box(240, -11, 365, 4.2)))):
            strip(p.segmentize(4).coords, .32, .45, 'panel_granite', 'trim', .6)
    print('tapias y vallas', n)


def main():
    import pickle
    B = footprints(); row, tone = rows(B); L = pickle.load(open(BUILD/'layers.pkl', 'rb'))
    near = unary_union([L['road'], L['paving'], L['side']]).buffer(9).simplify(.5); shapely.prepare(near)   # fachadas a la vista desde la calle
    roofs, ridge = long_roofs(B, row, tone); print('tejados corridos', len(roofs), 'sobre', len(ridge), 'cuerpos')
    M, foot = Meshes(), []
    with Pool(PARTS) as P:
        for d, f in P.imap(build, [(B, k, row, tone, near, ridge) for k in range(PARTS)]):
            foot += f
            for k, v in d.items():
                M.d.setdefault(k, []).extend(v)
    for p, u, c, W, z, tile, r in roofs:
        ridge_roof(M, p, u, c, W, z, tile, STYLE[style_of(p, 3, 9, r)][0])
    barriers(M)
    M.save('buildings')
    pickle.dump(foot, open(BUILD/'footprints.pkl', 'wb'))
    print(len(B), 'cuerpos de edificio')


if __name__ == '__main__':
    main()
