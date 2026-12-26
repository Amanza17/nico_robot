"""Edificios: planta y numero de alturas del Catastro, altura real del LiDAR, fachadas segun fotos del campus."""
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
    'shed': ('metal_wall', 2.0, (3.0, .9, 8.0, 3.2), 0, 0),
}
CAMPUS = [((-10, -180, 30, -169), 'corten'), ((44, 140, 60, 202), 'corten'),  # caja (x0,y0,x1,y1) y estilo tomado de las fotos
    ((30, 135, 140, 215), 'ribbon'), ((-165, 112, -95, 142), 'pink_panel'), ((-165, 45, -95, 114), 'pink_panel'), ((-165, -8, -95, 45), 'pink_panel'),
    ((30, -50, 115, 40), 'grey_panel'), ((135, 30, 215, 130), 'grey_panel'), ((130, -30, 215, 20), 'white'),
    ((110, -120, 215, -40), 'granite'), ((-165, -170, -75, -90), 'granite'), ((-30, -245, 12, -165), 'ochre'), ((12, -245, 48, -165), 'white'),
    ((-240, -235, -140, -180), 'shed'), ((95, -410, 150, -260), 'shed'), ((250, 270, 560, 600), 'hospital')]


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


def style_of(g, floors, h):
    q = g.representative_point()
    for b, s in CAMPUS:
        if box(*b).contains(q):
            return s
    if q.y < -640 or (g.area > 700 and floors <= 1):
        return 'shed'
    k = (round(q.x/90)*7+round(q.y/90)*13) % 1000
    if floors >= 4:
        return ('brick_red', 'brick_ochre', 'brick_brown', 'brick_red')[k % 4]
    return ('brick_red', 'plaster', 'brick_ochre', 'plaster')[k % 4]


def wall(M, a, b, z0, z1, base, st, floors, height, detail):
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
        quad(mat, A(0), A(L), A(prev), A(s))
        prev = t
        l, r = u-w/2, u+w/2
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
        drawn = rng.random(n) < shutter
        low = np.where(drawn, t-(t-s)*rng.choice([.25, .5, .75, 1.], n, p=[.45, .3, .15, .1]), t)
        x = rng.random((n, 1, 1))*.7
        fr = .06
        quad('frame', l, r, S, S+fr, dep-.02); quad('frame', l, l+fr, S, T_, dep-.02); quad('frame', r-fr, r, S, T_, dep-.02)
        quad('frame', (l+r)/2-.035, (l+r)/2+.035, S, T_, dep-.02); quad('frame', l, r, T_-fr, T_, dep-.02)
        q = np.stack([P(l, S, dep), P(r, S, dep), P(r, low, dep), P(l, low, dep)], -2)
        uvg = np.array([[0, 0], [.3, 0], [.3, .3], [0, .3]])[None]+x
        lit = rng.random(n) < .0
        M.quads('glass', q[~lit], uvg[~lit])
        if drawn.any():
            i = drawn
            quad('shutter', l[i], r[i], low[i], T_[i], dep-.05, .6)
    if prev < z1:
        quad(mat, A(0), A(L), A(prev), A(z1))


def flat_roof(M, g, z, tile='roof_gravel', par=.0):
    t = shapely.get_coordinates(shapely.get_parts(shapely.constrained_delaunay_triangles(g))).reshape(-1, 4, 2)[:, :3]
    a, b = t[:, 1]-t[:, 0], t[:, 2]-t[:, 0]
    s = a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]
    t[s < 0] = t[s < 0][:, ::-1]
    M.add(tile, np.concatenate([t, np.full(t.shape[:2]+(1,), z)], 2), t/4)


def gable(M, g, z):
    """Tejado a dos aguas de teja sobre plantas casi rectangulares."""
    r = np.array(g.minimum_rotated_rectangle.exterior.coords)[:4]
    if shapely.Polygon(r).exterior.is_ccw is False:
        r = r[::-1]
    if np.hypot(*(r[1]-r[0])) < np.hypot(*(r[2]-r[1])):
        r = np.roll(r, -1, 0)
    c = r.mean(0)
    r = c+(r-c)*(1+.5/np.maximum(4, np.linalg.norm(r-c, axis=1, keepdims=True)))
    W, H = np.hypot(*(r[1]-r[0])), np.hypot(*(r[2]-r[1]))
    top = min(2.6, H*.22)
    m0, m1 = (r[0]+r[3])/2, (r[1]+r[2])/2
    v = lambda p, h: [p[0], p[1], z+h]
    s = np.hypot(H/2, top)
    for q, u in (([v(r[0], 0), v(r[1], 0), v(m1, top), v(m0, top)], W), ([v(r[2], 0), v(r[3], 0), v(m0, top), v(m1, top)], W)):
        M.quads('roof_tile', [q], [[[0, 0], [u/2, 0], [u/2, s/2], [0, s/2]]])
        M.quads('roof_tile', [q[::-1]], [[[0, 0], [u/2, 0], [u/2, s/2], [0, s/2]]])
    for x, y, m in ((r[1], r[2], m1), (r[3], r[0], m0)):
        M.add('plaster', [[v(x, 0), v(y, 0), v(m, top)]], [[[0, 0], [H/3, 0], [H/6, top/3]]])
    return top


def build(job):
    B, part = job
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
        st = style_of(g, f, h)
        base, top = zb[i], zb[i]+h
        g = shapely.set_precision(g.simplify(.12), .01)
        if g.geom_type != 'Polygon' or g.is_empty:
            continue
        g = shapely.geometry.polygon.orient(g)
        rect = g.area/max(1, g.minimum_rotated_rectangle.area)
        tiled = f <= 3 and rect > .88 and 35 < g.area < 420 and st in ('plaster', 'brick_red', 'brick_ochre')
        parapet = 0 if tiled or st == 'shed' else .7
        flat_roof(M, g, top)
        if tiled:
            gable(M, g, top)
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
                wall(M, a, b, z0 if z0 > base else min(base, zmin[i]), top+parapet, base, st, f, h, detail)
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


def main():
    B = footprints()
    M, foot = Meshes(), []
    with Pool(PARTS) as P:
        for d, f in P.imap(build, [(B, k) for k in range(PARTS)]):
            foot += f
            for k, v in d.items():
                M.d.setdefault(k, []).extend(v)
    M.save('buildings')
    import pickle
    pickle.dump(foot, open(BUILD/'footprints.pkl', 'wb'))
    print(len(B), 'cuerpos de edificio')


if __name__ == '__main__':
    main()
