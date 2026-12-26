"""Suelo: calzadas, aceras con bordillo y vados, pavimentos, cesped, marcas viales, pistas y ortofoto lejana."""
import json, sys
from multiprocessing import Pool
import numpy as np, shapely
from PIL import Image
from rasterio import features
from rasterio.transform import from_origin
from scipy.ndimage import gaussian_filter, uniform_filter
from shapely.geometry import LineString, Point, Polygon, box, shape
from shapely.ops import unary_union
from lib import *
Image.MAX_IMAGE_PIXELS = None

SCALE = dict(asphalt=4, asphalt_light=4, sidewalk=2.4, paving=3.2, paving_red=3.2, kerb=2, lawn=3, dry=4, soil=4, concrete=4,
             cycle=4, water=6, lake=6, street_paving=2.4, turf=5, blue=6, track=6, court_green=6, mark=2, sand=4)


FIRST = {i for g in json.loads((ROOT/'config/traffic.json').read_text())['signal_groups'] for i in g['crossings']}


def layers():
    ways, nodes = osm()
    near = CORE.buffer(30)
    st = [(w, l) for w, l in lines(ways, lambda t: t.get('highway') in STREET and t.get('tunnel') != 'yes') if l.intersects(near)]
    road = unary_union([l.buffer(street_width(w[3])/2, cap_style='round', quad_segs=6) for w, l in st])
    service = unary_union([l.buffer(2.7, quad_segs=3) for w, l in lines(ways, lambda t: t.get('highway') == 'service') if l.intersects(near)])
    lots = [w for w in ways if w[3].get('amenity') == 'parking' and len(w[2]) > 3 and w[3].get('parking') not in ('underground', 'multi-storey') and poly(w[2]).intersects(near)]
    street_side = unary_union([poly(w[2]).buffer(.35, join_style='mitre') for w in lots if w[3].get('parking') == 'street_side'])
    parking = unary_union([poly(w[2]).buffer(1.5, join_style='mitre') for w in lots if w[3].get('parking') != 'street_side']+[l.buffer(3.4) for w, l in lines(ways, lambda t: t.get('highway') == 'motorway_link') if l.intersects(near)])
    living = unary_union([l.buffer(street_width(w[3])/2, quad_segs=6) for w, l in st if w[3]['highway'] == 'living_street'])
    living = living.difference(unary_union([l.buffer(street_width(w[3])/2, quad_segs=6) for w, l in st if w[3]['highway'] != 'living_street']))
    islands = unary_union([poly(w[2]) for w, l in st if w[3].get('junction') == 'roundabout' and w[1][0] == w[1][-1]])
    light = service.union(parking).union(street_side).difference(road)
    # calles partidas en varios tramos de rotonda: el hueco interior queda solo como isleta
    drive = road.union(light)
    park = unary_union([poly(w[2]) for w in ways if w[3].get('leisure') == 'park' and len(w[2]) > 3]+[g for _, g, t in AREAS if t.get('leisure') == 'park'])
    foot = lines(ways, lambda t: t.get('highway') in ('footway', 'path', 'pedestrian', 'steps') and t.get('area') != 'yes')
    paving, plain, dirt = [], [], []
    for w, l in foot:
        if not l.intersects(near):
            continue
        loose = w[3].get('surface') in ('dirt', 'compacted', 'gravel', 'fine_gravel', 'unpaved', 'ground') or w[3]['highway'] == 'path'
        inner = w[3]['highway'] == 'pedestrian'
        (dirt if loose else paving if inner else plain).append(l.buffer(2.6 if inner else 1.4, cap_style='square', join_style='mitre'))
    plaza = [poly(w[2]) for w in ways if w[3].get('highway') == 'pedestrian' and w[1][0] == w[1][-1] and len(w[2]) > 3]
    paving = unary_union(paving+plaza)
    cycle = unary_union([l.buffer(1.1) for w, l in lines(ways, lambda t: t.get('highway') == 'cycleway') if l.intersects(near)])
    side = unary_union([l.buffer(street_width(w[3])/2+(1.8 if w[3]['highway'] == 'living_street' else 2.6), quad_segs=6)
                        for w, l in st if w[3].get('junction') != 'roundabout'] +
                       [l.buffer(street_width(w[3])/2+3, quad_segs=6).difference(islands) for w, l in st if w[3].get('junction') == 'roundabout'])
    side = side.union(unary_union(plain)).union(street_side.buffer(2.2, join_style='mitre')).union(DECK)
    return dict(ways=ways, nodes=nodes, st=st, road=road, light=light, drive=drive, paving=paving, cycle=cycle, side=side, park=park, living=living, dirt=unary_union(dirt))


def crossings(L):
    """Pasos de cebra: (centro, direccion de la calle, ancho de calzada, id)."""
    by = {}
    for w, l in L['st']:
        for k, r in enumerate(w[1]):
            by.setdefault(r, []).append((w, l, k))
    out = []
    for i, p, t in L['nodes']:
        if (t.get('highway') != 'crossing' and 'crossing' not in t) or i not in by or not CORE.contains(Point(p)):
            continue
        w, l, k = by[i][0]
        c = w[2]
        d = c[min(k+1, len(c)-1)]-c[max(k-1, 0)]
        if np.linalg.norm(d) < .1:
            continue
        d = d/np.linalg.norm(d)
        n = np.array([-d[1], d[0]])
        h = street_width(w[3])/2
        cut = LineString([p-n*h, p+n*h])
        if cut is None or not 3 < cut.length < 16:
            print('descartado', i, p, cut and cut.length) if i in FIRST else None
            continue
        a, b = np.array(cut.coords[0]), np.array(cut.coords[-1])
        out.append(dict(id=int(i), p=((a+b)/2).tolist(), dir=d.tolist(), width=float(cut.length), way=int(w[0]),
                        lanes=lanes(w[3])[0], oneway=lanes(w[3])[1], paint=True))
    # sendas que cruzan una calle donde OSM no marca paso: cebra sin semaforo, para que la red a pie sea continua
    tree = shapely.STRtree([l for _, l in L['st']])
    for w, l in lines(L['ways'], lambda t: t.get('highway') in ('footway', 'pedestrian') and t.get('area') != 'yes'):
        for k in tree.query(l, 'intersects'):
            sw, sl = L['st'][k]
            for g in shapely.get_parts(l.intersection(sl)):
                if g.geom_type != 'Point' or not CORE.buffer(-8).contains(g):
                    continue
                s0 = sl.project(g); a, b = [np.array(sl.interpolate(max(0, s0+e)).coords[0]) for e in (-1, 1)]
                f0 = l.project(g); u, v = [np.array(l.interpolate(max(0, f0+e)).coords[0]) for e in (-1, 1)]
                d, f = (b-a)/max(.1, np.linalg.norm(b-a)), (v-u)/max(.1, np.linalg.norm(v-u))
                if abs(d@f) > .75 or sw[3].get('junction') == 'roundabout':
                    continue
                out.append(dict(id=-int(sw[0]*1000+round(s0)), p=[g.x, g.y], dir=d.tolist(), width=float(street_width(sw[3])), way=int(sw[0]), lanes=lanes(sw[3])[0], oneway=lanes(sw[3])[1], paint=sw[3]['highway'] != 'living_street'))
    keep = []
    for c in sorted(out, key=lambda c: (c['id'] not in FIRST, c['id'] < 0)):  # evita duplicados pegados
        if all(np.hypot(*(np.array(c['p'])-k['p'])) > (4 if c['id'] > 0 else 5.5) for k in keep):
            keep.append(c)
    return keep


def oriented(p, d, along, across):
    p, d = np.array(p), np.array(d)
    n = np.array([-d[1], d[0]])
    return Polygon([p-d*along/2-n*across/2, p+d*along/2-n*across/2, p+d*along/2+n*across/2, p-d*along/2+n*across/2])


def work(a):
    name, geom, off, drop, group = a
    if drop is not None and not drop.is_empty:
        fine = geom.intersection(drop.buffer(2.6))
        t = np.concatenate([clip_to_triangles(geom.difference(drop.buffer(2.6))), clip_to_triangles(fine, 0.625)])
        d = shapely.distance(shapely.points(t.reshape(-1, 2)), drop)
        o = .012+(off-.012)*np.clip((d-.2)/2.2, 0, 1)
    else:
        t = clip_to_triangles(geom)
        o = np.full(t.shape[0]*3, off)
    q = t.reshape(-1, 2)
    z = terrain_exact(t)+o
    e = .5
    n = np.stack([(terrain(q[:, 0]-e, q[:, 1])-terrain(q[:, 0]+e, q[:, 1]))/(2*e),
                  (terrain(q[:, 0], q[:, 1]-e)-terrain(q[:, 0], q[:, 1]+e))/(2*e), np.ones(len(q))], 1)
    n /= np.linalg.norm(n, axis=1, keepdims=True)
    return name, group, np.column_stack([q, z]).reshape(-1, 3, 3), (q/SCALE[name.split('.')[0]]).reshape(-1, 3, 2), n.reshape(-1, 3, 3)


def terrain_exact(t):
    return terrain(t.reshape(-1, 2)[:, 0], t.reshape(-1, 2)[:, 1])


def skirts(M, drive, drop):
    """Cara vertical del bordillo."""
    for ring in shapely.get_parts(shapely.get_parts(drive.boundary)):
        c = shapely.get_coordinates(ring.segmentize(1.0))
        a, b = c[:-1], c[1:]
        ha = .012+(KERB-.012)*np.clip((shapely.distance(shapely.points(c), drop)-.2)/2.2, 0, 1)
        za = terrain(c[:, 0], c[:, 1])
        s = np.concatenate([[0], np.cumsum(np.linalg.norm(b-a, axis=1))])
        q = np.stack([np.column_stack([a, za[:-1]-.02]), np.column_stack([b, za[1:]-.02]),
                      np.column_stack([b, za[1:]+ha[1:]]), np.column_stack([a, za[:-1]+ha[:-1]])], 1)
        uv = np.stack([np.stack([s[:-1], 0*s[:-1]], 1), np.stack([s[1:], 0*s[1:]], 1), np.stack([s[1:], 0*s[1:]+.15], 1), np.stack([s[:-1], 0*s[:-1]+.15], 1)], 1)/2
        M.quads('kerb', q[:, ::-1], uv[:, ::-1])  # mira hacia la calzada (drive a la izquierda del anillo exterior)


def markings(L, cross, signals):
    """Cebras, lineas de detencion, ejes y plazas de aparcamiento."""
    g = []
    zebra = []
    for c in cross:
        n = int(c['width']-.3)
        d, p = np.array(c['dir']), np.array(c['p'])
        s = np.array([-d[1], d[0]])
        for k in range(n if c['paint'] else 0):
            g.append(oriented(p+s*((k+.5)*c['width']/n-c['width']/2), d, 4.0, .5))
        zebra.append(oriented(p, d, 7.5, c['width']+3))
        lane = c['width'] if c['oneway'] else c['width']/2
        for way in ([1] if c['oneway'] else [1, -1]):
            if 'center' in signals.get(c['id'], {}) and (np.array(signals[c['id']]['center'])-p)@d*way < 0:
                continue   # sentido de salida del cruce: sin linea de detencion
            q = p-d*way*(2+1.2)+(0 if c['oneway'] else -s*way*c['width']/4)
            if c['id'] in signals:
                g.append(oriented(q, d, .4, lane-.4))
    zebra = unary_union(zebra)
    junction = unary_union([l.buffer(street_width(w[3])/2+1) for w, l in L['st'] if w[3].get('junction') == 'roundabout'])
    ends = {}
    for w, l in L['st']:
        for r in (w[1][0], w[1][-1]):
            ends[r] = ends.get(r, 0)+1
    for w, l in L['st']:
        t = w[3]
        n, one = lanes(t)
        if t.get('junction') == 'roundabout' or t['highway'] == 'living_street' or l.length < 12:
            continue
        clear = zebra.union(junction)
        wd = street_width(t)
        if n >= 2:
            for s in np.arange(4, l.length-4, 5.5 if one else 7.5):
                seg = shapely.ops.substring(l, s, min(s+2, l.length-3)) if one else shapely.ops.substring(l, s, min(s+3.5, l.length-3))
                if seg.length > .5 and not seg.intersects(clear):
                    g.append(seg.buffer(.06, cap_style='flat'))
        if t['highway'] in ('primary', 'secondary'):
            for side in (1, -1):
                e = l.offset_curve(side*(wd/2-.25)).difference(clear)
                g += [x.buffer(.06, cap_style='flat') for x in shapely.get_parts(e) if x.length > 3]
    return g


def parking_bays(L):
    """Plazas en bateria a ambos lados de los pasillos de aparcamiento: lineas y sitios para coches."""
    lines_, spots = [], []
    aisles = [l for w, l in lines(L['ways'], lambda t: t.get('highway') == 'service') if l.intersects(CORE)]
    lots = shapely.unary_union([poly(w[2]).buffer(1) for w in L['ways'] if w[3].get('amenity') == 'parking' and w[3].get('parking') != 'street_side' and len(w[2]) > 3])
    allserv = unary_union([l.buffer(2.6, cap_style='flat') for l in aisles])
    for l in aisles:
        c = np.array(l.coords)
        for a, b in zip(c[:-1], c[1:]):
            n = np.linalg.norm(b-a)
            if n < 14:
                continue
            d = (b-a)/n
            s = np.array([-d[1], d[0]])
            for side in (1, -1):
                for k in np.arange(4.5, n-6.5, 2.5):
                    q = a+d*(k+1.25)+s*side*(2.75+2.4)
                    bay = oriented(q, s, 4.6, 2.3)
                    if not lots.contains(bay) or bay.intersects(allserv) or bay.intersects(L['road']):
                        continue
                    if any(abs(q[0]-o[0]) < 4.4 and abs(q[1]-o[1]) < 4.4 and np.hypot(q[0]-o[0], q[1]-o[1]) < 2.35 for o in spots[-400:]):
                        continue
                    spots.append((float(q[0]), float(q[1]), float(np.arctan2(-s[1]*side, -s[0]*side))))
                    lines_ += [oriented(a+d*k+s*side*(2.75+2.35), s, 4.7, .1), oriented(a+d*(k+2.5)+s*side*(2.75+2.35), s, 4.7, .1)]
    # aparcamiento en la calle: plazas en linea o en bateria a lo largo de los lados del poligono
    tree = []
    for w in L['ways']:
        t = w[3]
        if t.get('amenity') != 'parking' or t.get('parking') != 'street_side' or len(w[2]) < 4 or not poly(w[2]).intersects(CORE):
            continue
        g = poly(w[2]); r = np.array(g.minimum_rotated_rectangle.exterior.coords); short = min(np.hypot(*(r[1]-r[0])), np.hypot(*(r[2]-r[1])))
        flat = t.get('orientation') == 'parallel' or (t.get('orientation') is None and short < 3.6)
        along, deep = (5.3, 2.0) if flat else (2.45, 4.5)
        c = np.array(shapely.geometry.polygon.orient(g).exterior.coords); fit = g.buffer(.5)
        for a, b in sorted(zip(c[:-1], c[1:]), key=lambda e: -np.hypot(*(e[1]-e[0]))):
            n = np.hypot(*(b-a))
            if n < along: continue
            d = (b-a)/n; s = np.array([-d[1], d[0]]); m = int(n//along); o = (n-m*along)/2
            for k in range(m):
                q = a+d*(o+(k+.5)*along)+s*(deep/2+.1); bay = oriented(q, d, along-.15, deep)
                if fit.contains(bay) and not any(bay.intersects(x) for x in tree[-150:]):
                    tree.append(bay); h = d if flat else s
                    spots.append((float(q[0]), float(q[1]), float(np.arctan2(h[1], h[0]))))
                    lines_ += [oriented(a+d*(o+(k+e)*along)+s*(deep/2+.1), s, deep, .1) for e in (0, 1)]
    return lines_, spots


def classify(free):
    """Cesped, hierba seca, tierra u hormigon segun el color de la ortofoto, en celdas de 2 m."""
    im = np.asarray(Image.open(DATA/'ortho.jpg').resize((2000, 2000), Image.BOX), np.float32)
    im = np.stack([gaussian_filter(im[..., k], 1.2) for k in range(3)], -1)
    r, g, b = im[..., 0], im[..., 1], im[..., 2]
    s = r+g+b+1
    exg, warm, bright = (2*g-r-b)/s, (r-b)/s, s/3
    cls = np.where(exg > .055, 0, np.where((warm < .055) & (bright > 120), 3, np.where(bright > 158, 2, 1)))
    votes = np.stack([uniform_filter((cls == k).astype(np.float32), 9) for k in range(4)], -1)
    votes[..., 3] *= .9
    cls = votes.argmax(-1).astype(np.uint8)[::2, ::2]
    T = from_origin(-1000, 1000, 2, 2)
    out = {}
    for k, n in enumerate(('lawn', 'dry', 'soil', 'concrete')):
        p = [shape(g).simplify(1.5) for g, v in features.shapes(cls, cls == k, transform=T) if v == k]
        # bordes redondeados: nada de escalones de pixel
        out[n] = unary_union([x.buffer(0) for x in p if x.area > (60 if k < 3 else 160)]).buffer(2.4).buffer(-4.8).buffer(2.4, quad_segs=4).simplify(.15)
    done = shapely.Point().buffer(0)
    for n in ('lawn', 'soil', 'concrete'):
        out[n] = out[n].intersection(free).difference(done)
        done = done.union(out[n])
    out['dry'] = free.difference(done)
    return out


def main():
    L = layers()
    cross = crossings(L)
    conf = json.loads((ROOT/'config/traffic.json').read_text())
    groups = conf['signal_groups']
    sig = {i: g for g in groups for i in g['crossings']}
    drive = L['drive'].intersection(CORE)
    edge = drive.boundary.buffer(.4)
    drop = unary_union([oriented(c['p'], c['dir'], 4.4, c['width']+1.2) for c in cross] +
                       [l.buffer(1.6).intersection(edge) for w, l in lines(L['ways'], lambda t: t.get('highway') in ('footway', 'cycleway', 'path')) if l.intersects(CORE)])
    lake = LAKE.difference(box(240, -17.6, 365, 7.6)).intersection(CORE)
    drop = shapely.set_precision(drop, .01)
    rest = CORE.difference(drive)
    kerb = drive.buffer(.15, join_style='mitre').difference(drive).intersection(rest)
    rest = rest.difference(kerb).difference(lake)
    jobs = [('asphalt', L['road'].difference(L['living']).intersection(CORE), 0., None, 'd'), ('street_paving', L['living'].intersection(CORE), 0., None, 'd'), ('lake', lake, .04, None, 's'), ('asphalt_light', L['light'].intersection(CORE), 0., None, 'd'), ('kerb', kerb, KERB, drop, 's')]
    sport = {'soccer': 'turf', 'football': 'turf', 'tennis': 'blue', 'paddle': 'blue', 'padel': 'blue', 'basketball': 'court_green', 'athletics': 'track'}
    special = []
    for w in L['ways']:
        t = w[3]
        if len(w[2]) < 4 or not poly(w[2]).intersects(CORE):
            continue
        if t.get('leisure') == 'swimming_pool':
            special.append(('water', poly(w[2])))
        elif t.get('leisure') == 'track':
            special.append(('track', poly(w[2]) if w[1][0] == w[1][-1] else LineString(w[2]).buffer(4)))
        elif t.get('leisure') == 'pitch':
            special.append((sport.get(t.get('sport', '').split(';')[0], 'court_green'), poly(w[2])))
        elif t.get('leisure') == 'playground':
            special.append(('sand', poly(w[2])))
    special.sort(key=lambda s: dict(track=2).get(s[0], 0))
    acc = {}
    for n, g in special:
        g = g.intersection(rest)
        rest = rest.difference(g)
        acc.setdefault(n, []).append(g)
    for n, g in acc.items():
        jobs.append((n, unary_union(g), KERB, drop, 's'))
    cyc = L['cycle'].intersection(rest); rest = rest.difference(cyc); jobs.append(('cycle', cyc, KERB, drop, 's'))
    dirt = L['dirt'].intersection(rest); rest = rest.difference(dirt); jobs.append(('sand', dirt, KERB-.01, drop, 's'))
    pav = L['paving'].intersection(rest); rest = rest.difference(pav)
    red = pav.buffer(-.9).buffer(0)      # damero granate en las plazas, con cenefa crema
    bx0, by0, bx1, by1 = [int(v) for v in CORE.bounds]
    seg = unary_union([box(x+o, y+o, x+o+9, y+o+9) for o in (0, 9) for x in range(bx0, bx1, 18) for y in range(by0, by1, 18)])
    red = red.intersection(seg)
    jobs += [('paving', pav.difference(red), KERB, drop, 's'), ('paving_red', red, KERB, drop, 's')]
    sw = L['side'].intersection(rest); rest = rest.difference(sw); jobs.append(('sidewalk', sw, KERB, drop, 's'))
    cl = classify(rest)
    town = unary_union([poly(w[2]) for w in L['ways'] if w[3].get('landuse') in ('residential', 'industrial') or w[3].get('amenity') in ('hospital', 'school')]).buffer(1)
    grey = cl['concrete']; cl['concrete'] = grey.intersection(town); cl['soil'] = cl['soil'].union(grey.difference(town))
    for n, g in cl.items():
        jobs.append((n, g, KERB-.02, drop, 's'))
    marks = markings(L, cross, sig)
    bays, spots = parking_bays(L)
    onroad = shapely.make_valid(unary_union(marks)).intersection(L['road'].intersection(CORE))
    jobs += [('mark', onroad, .012, None, 'm'), ('mark', unary_union(bays).intersection(L['light']).intersection(CORE), .012, None, 'm')]
    M = Meshes()
    # trozos de 120 m (dos celdas de clip_to_triangles) para repartir bien la carga
    chunks = []
    for name, g, off, dr, grp in jobs:
        for x in range(-600, 840, 120):
            strip = g.intersection(box(x, -840, x+120, 840))
            for y in range(-840, 840, 120):
                c = shapely.make_valid(strip.intersection(box(x, y, x+120, y+120)))
                if not c.is_empty:
                    chunks.append((name, c, off, None if dr is None else shapely.clip_by_rect(dr, x-4, y-4, x+124, y+124), grp))
    with Pool(14) as P:
        for name, group, p, uv, n in P.imap_unordered(work, chunks, 2):
            M.add(name, p, uv, group, n)
    skirts(M, drive, drop)
    skirts(M, lake, shapely.Point(9e5, 9e5))
    # entorno lejano: ortofoto en 4 cuadrantes
    far = RING.difference(CORE)
    for i in range(2):
        for j in range(2):
            t = clip_to_triangles(far.intersection(box(i*1000-1000, j*1000-1000, i*1000, j*1000)), CELL*4)
            q = t.reshape(-1, 2)
            M.add(f'ortho_{i}{j}', np.column_stack([q, terrain(q[:, 0], q[:, 1])+.1]).reshape(-1, 3, 3), ((q-[i*1000-1000, j*1000-1000])/1000).reshape(-1, 3, 2), 'o')
    # horizonte: el terreno sigue 5 km mas para que no se vea el borde
    t = np.linspace(-1000, 1000, 101); o = np.full(101, 1000.)
    ring = np.concatenate([np.stack([t, -o], 1), np.stack([o, t], 1)[1:], np.stack([-t, o], 1)[1:], np.stack([-o, -t], 1)[1:]])
    z = terrain(ring[:, 0], ring[:, 1])+.1
    for k0, k1, h0, h1 in ((1, 1.5, 0, 1.), (1.5, 6, 1., 1.)):
        lo, hi = np.column_stack([ring*k0, z*(1-h0)+h0*-3]), np.column_stack([ring*k1, z*(1-h1)+h1*-3])
        M.quads('horizon', np.stack([lo[:-1], hi[:-1], hi[1:], lo[1:]], 1), np.zeros((len(ring)-1, 4, 2)), 'o')
    M.save('ground')
    (BUILD/'crossings.json').write_text(json.dumps(cross))
    (BUILD/'parking.json').write_text(json.dumps(spots))
    import pickle
    pickle.dump({k: L[k] for k in ('road', 'light', 'drive', 'paving', 'cycle', 'side', 'park', 'living')} | dict(lawn=rest), open(BUILD/'layers.pkl', 'wb'))
    print('cebras', len(cross), 'plazas', len(spots), 'con semaforo', len(set(sig) & {c['id'] for c in cross}), 'de', len(sig))


if __name__ == '__main__':
    main()
