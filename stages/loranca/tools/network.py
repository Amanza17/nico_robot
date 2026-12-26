"""Red de trafico para el motor: carriles con sus enlaces suaves, pasos de peatones, semaforos y grafo peatonal."""
import json, pickle
import numpy as np, shapely
from shapely.geometry import LineString, Point
from shapely.ops import substring
from lib import *
from ground import oriented

RANK = dict(primary=4, secondary=3, tertiary=2, tertiary_link=2, residential=1, unclassified=1, living_street=0)
SPEED = dict(primary=11.5, secondary=10, tertiary=9, tertiary_link=8, residential=7.5, unclassified=8, living_street=5)


def resample(c, step=1.0):
    l = LineString(c)
    n = max(2, int(np.ceil(l.length/step))+1)
    return np.array([l.interpolate(t, normalized=True).coords[0] for t in np.linspace(0, 1, n)])


def main():
    L = pickle.load(open(BUILD/'layers.pkl', 'rb'))
    conf = json.loads((ROOT/'config/traffic.json').read_text())
    cross = json.loads((BUILD/'crossings.json').read_text())
    for g in conf['signal_groups']:   # la calle que se cruza hereda los tiempos: su verde cabe justo en el rojo de la otra
        if 'pair_of' in g:
            m = next(q for q in conf['signal_groups'] if q['name'] == g['pair_of'])
            assert m['ped_green']+m['ped_blink'] == m['vehicle_green']+m['amber'], 'ped_green + ped_blink debe ser vehicle_green + amber'
            g.update({k: m[k] for k in ('vehicle_green', 'amber', 'all_red', 'ped_green', 'ped_blink')}, offset=0)
    names = [g['name'] for g in conf['signal_groups']]
    group = {i: k for k, g in enumerate(conf['signal_groups']) for i in g['crossings']}
    ways, _ = osm()
    st = [w for w in ways if w[3].get('highway') in STREET and w[3].get('tunnel') != 'yes' and any(CORE.contains(Point(p)) for p in w[2])]
    use = {}
    for w in st:
        for k, r in enumerate(w[1]):
            use[r] = use.get(r, 0)+(1 if 0 < k < len(w[1])-1 else .5)
    raw, border = [], set()
    core = CORE.buffer(-3)
    for w in st:
        t = w[3]; n, one = lanes(t); wd = street_width(t); rb = t.get('junction') == 'roundabout'
        cuts = [0]+[k for k in range(1, len(w[1])-1) if use[w[1][k]] > 1]+[len(w[1])-1]
        for a, b in zip(cuts[:-1], cuts[1:]):
            c, r = w[2][a:b+1], w[1][a:b+1]
            ins = [core.contains(Point(p)) for p in c]
            if not any(ins):
                continue
            if not all(ins):   # se corta en el borde del mapa
                l = shapely.get_parts(LineString(c).intersection(core))
                l = max(l, key=lambda g: g.length)
                r0, r1 = (r[0] if ins[0] else f'b{w[0]}_{a}s'), (r[-1] if ins[-1] else f'b{w[0]}_{a}e')
                border |= {x for x in (r0, r1) if isinstance(x, str)}
                c, r = np.array(l.coords), [r0, r1]
            if LineString(c).length < .5:
                continue
            base = dict(rank=5 if rb else RANK[t['highway']], v=6.5 if rb else SPEED[t['highway']], rb=rb)
            off = (wd/2-1.9) if n >= 2 and one else 0 if one else wd/4
            raw.append(dict(base, a=r[0], b=r[-1], c=np.array(c), off=off, w=w[0]))
            if not one:
                raw.append(dict(base, a=r[-1], b=r[0], c=np.array(c)[::-1], off=off, w=w[0]))
    alive = True
    while alive:   # quita fondos de saco
        starts = {}
        for e in raw:
            starts.setdefault(e['a'], []).append(e)
        ends = {}
        for e in raw:
            ends.setdefault(e['b'], []).append(e)
        ok = lambda e: (e['b'] in border or any(x['b'] != e['a'] for x in starts.get(e['b'], []))) and (e['a'] in border or any(x['a'] != e['b'] for x in ends.get(e['a'], [])))
        k = [e for e in raw if ok(e)]
        alive, raw = len(k) != len(raw), k
    lanes_ = []
    for e in raw:
        l = LineString(e['c'])
        o = l.offset_curve(-e['off']) if e['off'] else l
        if o.is_empty or o.geom_type != 'LineString':
            o = l
        t = min(6.5, o.length*.3)
        t0, t1 = 0 if e['a'] in border else t, 0 if e['b'] in border else t
        o = substring(o, t0, o.length-t1)
        lanes_.append(dict(e, p=resample(o.coords), link=0))
    nodes = {}
    for i, e in enumerate(lanes_):
        nodes.setdefault(e['a'], []).append(i)
    n0 = len(lanes_)
    succ = {i: [] for i in range(n0)}
    for i in range(n0):
        e = lanes_[i]
        outs = [j for j in nodes.get(e['b'], []) if lanes_[j]['b'] != e['a'] or lanes_[j]['w'] != e['w']]
        for j in outs:
            f = lanes_[j]
            p, q = e['p'][-1], f['p'][0]
            d0, d1 = e['p'][-1]-e['p'][-2], f['p'][1]-f['p'][0]
            d0, d1 = d0/np.linalg.norm(d0), d1/np.linalg.norm(d1)
            if d0@d1 < -.75:
                continue
            g = np.linalg.norm(q-p)
            s = np.linspace(0, 1, max(4, int(g/.8)+2))[:, None]
            b1, b2 = p+d0*g*.38, q-d1*g*.38
            c = (1-s)**3*p+3*s*(1-s)**2*b1+3*s*s*(1-s)*b2+s**3*q
            lanes_.append(dict(p=c, rank=e['rank'], v=min(e['v'], f['v']), link=1, a=None, b=None, rb=e['rb'] and f['rb'], node=e['b'], src=i, dst=j))
            succ[i].append(len(lanes_)-1)
            succ[len(lanes_)-1] = [j]
    road = L['road'].intersection(CORE)
    zs = [oriented(c['p'], c['dir'], 4.0, c['width']) for c in cross]
    out = ['CAMPUS_TRAFFIC 2']
    G = conf['signal_groups']
    out.append(f'SIGNALS {len(G)} {int(conf["signals_enabled"])}')
    for g in G:
        out.append(f"{g['name']} {g['vehicle_green']} {g['amber']} {g['all_red']} {g['ped_green']} {g['ped_blink']} {g['offset']} {names.index(g['pair_of']) if 'pair_of' in g else -1}")
    out.append('FOCO {} {} {}'.format(*conf['focus']))   # donde se concentran peatones y coches
    out.append(f'ZEBRAS {len(cross)}')
    for c in cross:
        out.append(f"{c['p'][0]:.3f} {c['p'][1]:.3f} {c['dir'][0]:.5f} {c['dir'][1]:.5f} {c['width']:.3f} {group.get(c['id'], -1)}")
    tree = shapely.STRtree(zs)
    out.append(f'LANES {len(lanes_)}')
    ns = 0
    for i, e in enumerate(lanes_):
        p = e['p']; l = LineString(p)
        z = terrain(p[:, 0], p[:, 1])
        stops = []
        for k in tree.query(l, 'intersects'):
            x = l.intersection(zs[k])
            if x.length > 1.5:
                s0 = l.project(Point(x.coords[0] if x.geom_type == 'LineString' else x.geoms[0].coords[0]))
                c = cross[k]; mid = G[group[c['id']]].get('center') if c['id'] in group else None; q = p[min(len(p)-1, int(s0/max(l.length, .1)*(len(p)-1))+1)]-p[max(0, int(s0/max(l.length, .1)*(len(p)-1))-1)]
                stops.append((s0, k, int(mid is None or q@(np.array(mid)-c['p']) > 0)))
        ns += len(stops)
        out.append(f"{len(p)} {e['v']:.2f} {e['rank']} {e['link']} {int(e.get('rb', False))} {e.get('src', -1)} {e.get('dst', -1)} {int(e['a'] in border)} {int(e['b'] in border)} {len(succ[i])} {' '.join(map(str, succ[i]))} {len(stops)} {' '.join(f'{s:.2f} {k} {o}' for s, k, o in sorted(stops))}")
        out.append(' '.join(f'{a:.3f} {b:.3f} {c:.3f}' for (a, b), c in zip(p, z)))
    # --- peatones
    fw = [w for w in ways if w[3].get('highway') in ('footway', 'pedestrian') and len(w[2]) > 1 and w[3].get('area') != 'yes' and any(CORE.contains(Point(p)) for p in w[2])]
    use = {}
    for w in fw:
        for k, r in enumerate(w[1]):
            use[r] = use.get(r, 0)+1
    foot = shapely.unary_union([g.buffer(.45) for g in pickle.load(open(BUILD/'footprints.pkl', 'rb'))]); shapely.prepare(foot)
    zall = shapely.unary_union([z.buffer(1.0, join_style='mitre') for z in zs])
    bad = road.difference(zall)
    E, ids, lost = [], {}, []
    drive = L['drive']; shapely.prepare(drive)
    for w in fw:
        cuts = [0]+[k for k in range(1, len(w[1])-1) if use[w[1][k]] > 1]+[len(w[1])-1]
        for a, b in zip(cuts[:-1], cuts[1:]):
            l = LineString(w[2][a:b+1])
            if l.length < .3 or not core.contains(l):
                continue
            q = resample(l.coords, .7); pt = shapely.points(q)   # acera dibujada sobre la calzada: se aparta al bordillo
            m = shapely.contains(bad, pt) & (shapely.distance(pt, bad.boundary) < 1.8)
            if m.any():
                e = np.array([shapely.ops.nearest_points(bad.boundary, x)[0].coords[0] for x in pt[m]]); d = e-q[m]
                q[m] = e+d/np.maximum(.05, np.linalg.norm(d, axis=1, keepdims=True))*.6
                l = LineString(q)
            if l.intersection(bad).length > 1.2 or l.intersection(foot).length > .5:
                lost.append((w[0], round(l.length), round(l.intersection(bad).length, 1), round(l.intersection(foot).length, 1), np.round(l.centroid.coords[0]).tolist()))
                continue
            p = resample(l.coords, .7)
            zz = [(l.project(Point(q.coords[0])), l.project(Point(q.coords[-1])), k) for k in tree.query(l, 'intersects') for q in [l.intersection(zs[k])] if q.geom_type == 'LineString' and q.length > .8]
            zz = [(min(a_, b_), max(a_, b_), k) for a_, b_, k in zz]
            d = shapely.distance(shapely.points(p), drive)
            on = drive.contains(shapely.points(p)) if False else shapely.contains(drive, shapely.points(p))
            h = np.where(on, .012, np.clip(.012+(KERB-.012)*(d-.2)/2.2, .012, KERB) if zz else KERB)
            E.append((ids.setdefault(w[1][a], len(ids)), ids.setdefault(w[1][b], len(ids)), p, terrain(p[:, 0], p[:, 1])+h, sorted(zz)))
    # sendas que acaban en mitad de la calzada: se prolongan hasta la acera de enfrente y se enganchan al nudo mas cercano
    deg = {}
    for a, b, *_ in E:
        deg[a] = deg.get(a, 0)+1; deg[b] = deg.get(b, 0)+1
    pos = {}
    for a, b, p, *_ in E:
        pos[a], pos[b] = p[0], p[-1]
    grow, dr = road.buffer(.9), []
    for i, (a, b, p, z, zz) in enumerate(E):
        for end in (0, 1):
            n_ = (a, b)[end]; q = p[::-1] if end == 0 else p
            if deg[n_] == 1 and road.contains(Point(q[-1])):
                d = q[-1]-q[-3 if len(q) > 2 else 0]; d = d/np.linalg.norm(d)
                k = next((k for k in np.arange(.5, 25, .5) if not grow.contains(Point(q[-1]+d*k))), None)
                if k is None: continue
                tip = q[-1]+d*k; m = min((m for m in pos if m != n_), key=lambda m: np.hypot(*(pos[m]-tip)))
                ext = resample([q[-1], tip]+([pos[m]] if np.hypot(*(pos[m]-tip)) < 7 else []), .7)
                m = m if np.hypot(*(pos[m]-tip)) < 7 else len(ids)+len(dr)+5000
                dr.append((n_, ids.setdefault(m, len(ids)) if m >= 5000 else m, ext, terrain(ext[:, 0], ext[:, 1])+np.where(shapely.contains(drive, shapely.points(ext)), .012, KERB*.6), []))
    print('prolongadas', len(dr)); E += dr
    # une tramos en nodos de paso, para que un cruce no quede partido en dos
    raw_e = [[a, b, p, h, d_] for (a, b, p, h, _), d_ in zip(E, [0]*len(E))]
    deg = {}
    for i, e in enumerate(raw_e):
        deg.setdefault(e[0], []).append(i); deg.setdefault(e[1], []).append(i)
    for n_, (i, j) in [(k, v) for k, v in deg.items() if len(v) == 2]:
        while raw_e[i] is not None and isinstance(raw_e[i], int): i = raw_e[i]
        while raw_e[j] is not None and isinstance(raw_e[j], int): j = raw_e[j]
        if i == j:
            continue
        a, b = raw_e[i], raw_e[j]
        if a[1] != n_: a = [a[1], a[0], a[2][::-1], a[3][::-1], 0]
        if b[0] != n_: b = [b[1], b[0], b[2][::-1], b[3][::-1], 0]
        raw_e[i] = [a[0], b[1], np.concatenate([a[2], b[2][1:]]), np.concatenate([a[3], b[3][1:]]), 0]; raw_e[j] = i
    E = []
    for e in raw_e:
        if isinstance(e, int): continue
        l = LineString(e[2])
        zz = [(l.project(Point(q.coords[0])), l.project(Point(q.coords[-1])), k) for k in tree.query(l, 'intersects') for q in [shapely.line_merge(l.intersection(zs[k]))] if q.geom_type == 'LineString' and q.length > .8]
        E.append((e[0], e[1], e[2], e[3], sorted((min(a, b), max(a, b), k) for a, b, k in zz)))
    # solo la componente conexa mayor
    par = list(range(len(ids)))
    def find(x):
        while par[x] != x:
            par[x] = par[par[x]]; x = par[x]
        return x
    for a, b, *_ in E:
        par[find(a)] = find(b)
    size = {}
    for a, b, p, *_ in E:
        size[find(a)] = size.get(find(a), 0)+len(p)
    big = max(size, key=size.get)
    E = [e for e in E if find(e[0]) == big]
    out.append(f'WALKS {len(ids)} {len(E)}')
    for a, b, p, z, zz in E:
        out.append(f"{a} {b} {len(p)} {len(zz)} {' '.join(f'{s:.2f} {t:.2f} {k}' for s, t, k in zz)}")
        out.append(' '.join(f'{x:.3f} {y:.3f} {h:.3f}' for (x, y), h in zip(p, z)))
    (ROOT/'config/network.txt').write_text('\n'.join(out)+'\n')
    print('descartados', len(lost), sorted(lost, key=lambda q: -q[1])[:25])
    g = {group.get(cross[k]['id'], -1) for e in E for _, _, k in e[4]}
    print(f'{n0} carriles + {len(lanes_)-n0} enlaces, {ns} lineas de paso, bordes {len(border)}; {len(E)} tramos peatonales ({sum(len(e[2]) for e in E)*.7:.0f} m), semaforos alcanzables a pie {sorted(g)}')


if __name__ == '__main__':
    main()
