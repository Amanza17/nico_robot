"""Mundo de Gazebo Harmonic: mallas GLB por teselas, materiales PBR en el SDF, colisiones, semaforos, coches y actores."""
import json, shutil, sys
from multiprocessing import Pool
from xml.sax.saxutils import escape
import numpy as np
from PIL import Image
from glb import Glb, static
from lib import BUILD, CORE, ROOT, terrain
from materials import material_for
from shapely.geometry import Point

OUT = ROOT/'gazebo'
for folder in ('meshes', 'people'): (OUT/folder).mkdir(parents=True, exist_ok=True)
BIG = 2   # teselas de 340 m para tener pocas mallas


def merge(parts):
    n, V, F = 0, [], []
    for v, f in parts:
        V.append(v); F.append(f+n); n += len(v)
    return np.concatenate(V), np.concatenate(F)


def xform(v, x, y, z, a, k):
    c, s = np.cos(a), np.sin(a); R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]], np.float32)
    o = v.copy(); o[:, :3] = v[:, :3]@R*k+np.array([x, y, z], np.float32); o[:, 3:6] = v[:, 3:6]@R
    return o


_thin = {}


def thin(n, v, f, keep):
    if (n, keep) not in _thin:
        edges, cards, used = {}, [], set()
        for i, t in enumerate(f):
            for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
                j = edges.get((min(a, b), max(a, b)))
                if j is not None and j not in used and i not in used:
                    cards.append(sorted({*map(int, f[j]), *map(int, t)})+[j, i]); used |= {i, j}
                edges[(min(a, b), max(a, b))] = i
        rng = np.random.default_rng(3); pick = rng.permutation(len(cards))[:int(len(cards)*keep)]; grow = (1/keep)**.42
        V, F = [], []
        for c_ in pick:
            *vs, a, b = cards[c_]; p = v[vs].copy(); mid = p[:, :3].mean(0); p[:, :3] = mid+(p[:, :3]-mid)*grow; m = {x: len(V)*4+i for i, x in enumerate(vs)}
            if len(vs) != 4:
                continue
            V.append(p); F += [[m[int(x)] for x in f[a]], [m[int(x)] for x in f[b]]]
        _thin[n, keep] = np.concatenate(V), np.array(F, np.uint32)
    return _thin[n, keep]


def collect():
    """{(grupo, material, i, j): [(v, f)]}"""
    D, C = {}, {}
    tile = lambda i, j: (i//BIG, j//BIG)
    for name in ('ground', 'buildings'):
        z = np.load(BUILD/f'{name}.npz')
        for k in {q[:-2] for q in z.files}:
            g, m, t = k.split('|'); i, j = map(int, t.split('_')); v, f = z[k+'|v'], z[k+'|f']
            D.setdefault((name, m, *tile(i, j)), []).append((v, f))
            if name == 'ground' and g != 'm' or name == 'buildings' and not material_for(m).get('nocollide'):
                C.setdefault((name, *tile(i, j)), []).append((v, f))
    P = {}
    for src in ('props', 'vehicles'):
        z = np.load(BUILD/f'{src}.npz')
        for k in {q[:-2] for q in z.files}:
            n, m, _ = k.split('|'); P.setdefault(n, []).append((m, z[k+'|v'], z[k+'|f']))
    I = json.loads((BUILD/'instances.json').read_text())
    solid = dict(plane_a=(.2, 2.4), plane_b=(.22, 2.4), olive=(.28, 1.6), pine=(.2, 3), cypress=(.35, 4), lamp=(.09, 4.4), street_lamp=(.1, 8), bin=(.2, .95), signal_vehicle=(.09, 3.2), signal_ped=(.09, 2.7))
    boxes = dict(hatch=(4.0, 1.75, 1.45), prius=(4.4, 1.75, 1.42), pickup=(5.1, 1.95, 1.65), bench=(.5, 1.9, .85))

    def prism(r, h, n=6, rect=None):
        t = np.arange(n)*2*np.pi/n; p = np.stack([np.cos(t)*r, np.sin(t)*r], 1) if rect is None else np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])*np.array(rect)/2
        n = len(p); v = np.zeros((2*n, 8), np.float32); v[:n, :2] = v[n:, :2] = p; v[n:, 2] = h
        i, j = np.arange(n), (np.arange(n)+1) % n
        f = np.concatenate([np.stack([i, j, j+n], 1), np.stack([i, j+n, i+n], 1), [[n, n+a, n+a+1] for a in range(1, n-1)]])
        return v, f.astype(np.uint32)
    for n, L in I.items():
        tree = n in ('plane_a', 'plane_b', 'olive', 'pine', 'cypress')
        col = prism(*solid[n]) if n in solid else next((prism(0, b[2], rect=b[:2]) for q, b in boxes.items() if n.startswith(q)), None)
        for x, y, z, a, k in L:
            t = (int(np.floor(x/170))//BIG, int(np.floor(y/170))//BIG); inside = CORE.contains(Point(x, y))
            for m, v, f in P[n]:
                if tree and m.startswith('leaf'):   # copas mas ligeras: menos ramilletes y algo mayores
                    v, f = thin(n, v, f, .55 if inside else .2)
                g = 'trees' if tree or n == 'shrub' else 'props'
                D.setdefault((g, m, *t), []).append((xform(v, x, y, z, a, k), f))
            if col is not None and inside:
                C.setdefault(('objects', *t), []).append((xform(col[0], x, y, z, a, 1), col[1]))
    return D, C, P


def material(m, rel='../textures/'):
    d = material_for(m); c = d.get('color', (1, 1, 1)); g = d.get('glow', 0)
    s = f"<diffuse>{c[0]} {c[1]} {c[2]} {d.get('opacity', 1)}</diffuse><ambient>{c[0]} {c[1]} {c[2]} 1</ambient><specular>.3 .3 .3 1</specular>"
    if d.get('cut') or m == 'shutter':
        s += '<double_sided>true</double_sided>'
    if g:
        s += '<emissive>1 1 1 1</emissive>'
    b = ''
    if 'map' in d:
        b += f"<albedo_map>{rel}{d['map']}</albedo_map>"
    if 'normal' in d:
        b += f"<normal_map>{rel}{d['normal']}</normal_map>"
    if 'rmap' in d:
        b += f"<roughness_map>{rel}{d['rmap']}</roughness_map>"
    else:
        b += f"<roughness>{d.get('rough', .8)}</roughness>"
    if g:
        b += f"<emissive_map>{rel}{d['map']}</emissive_map>"
    return f"<material>{s}<pbr><metal>{b}<metalness>{min(.35, d.get('metal', 0))}</metalness></metal></pbr></material>"


def save(a):
    static(*a)


def person(k):
    d = np.load(BUILD/f'people/p{k}.npz'); g = Glb(); J = len(d['joints']); par = d['parent']
    g.j['images'], g.j['textures'] = [], []; prims = []
    for i, m in enumerate(d['mats']):
        q = material_for(str(m)); raw = (ROOT/'textures'/q['map']).read_bytes()
        g.j['images'].append(dict(name=str(m), mimeType='image/png' if q['map'].endswith('png') else 'image/jpeg', bufferView=g.view(raw))); g.j['textures'].append(dict(source=i))
        g.j['materials'].append(dict(name=str(m), doubleSided=True, pbrMetallicRoughness=dict(baseColorTexture=dict(index=i), metallicFactor=0, roughnessFactor=.8), **(dict(alphaMode='MASK', alphaCutoff=.5) if q.get('cut') else {})))
        t = d['tri'][d['mat'] == i]; u, inv = np.unique(t, return_inverse=True); v = np.column_stack([d['v'][u], d['n'][u], d['uv'][u]])
        prims.append(g.prim(v, inv.reshape(-1, 3), i, JOINTS_0=g.acc(d['j'][u].astype('u2'), 'VEC4', 34962), WEIGHTS_0=g.acc(d['w'][u].astype('f4'), 'VEC4', 34962)))
    g.j['meshes'] = [dict(name='cuerpo', primitives=prims)]

    def quat(R):
        from scipy.spatial.transform import Rotation
        return Rotation.from_matrix(R).as_quat()
    names = [str(x).replace(' ', '_') for x in d['joints']]
    for i in range(J):
        n = dict(name=names[i], translation=d['idle'][i, :3, 3].tolist(), rotation=quat(d['idle'][i, :3, :3]).tolist()); ch = [c for c in range(J) if par[c] == i]
        if ch:
            n['children'] = ch
        g.j['nodes'].append(n)
    # Gazebo sustituye la transformacion de la raiz al seguir una trayectoria: la raiz es un nodo neutro (no un hueso) sobre la pelvis
    ibm = np.linalg.inv(d['bind']).transpose(0, 2, 1).reshape(J, 16).astype('f4')
    root = [i for i in range(J) if par[i] < 0]
    g.j['skins'] = [dict(joints=list(range(J)), inverseBindMatrices=g.acc(ibm, 'MAT4'), skeleton=root[0])]
    g.j['nodes'] += [dict(name='cuerpo', mesh=0, skin=0), dict(name='raiz', translation=[0, 0, 0], rotation=[0, 0, 0, 1], children=root+[J])]; g.j['scenes'][0]['nodes'] = [J+1]
    F = len(d['walk']); T = np.concatenate([np.arange(F)/30, [F/30+1, F/30+2]]).astype('f4')   # marcha y despues postura parada
    pose = np.concatenate([d['walk'], d['idle'][None], d['idle'][None]]); ti = g.acc(T, 'SCALAR', None, True); an = dict(name='walk', channels=[], samplers=[])
    for i in range(J):
        q = quat(pose[:, i, :3, :3])
        for s in range(1, len(q)):
            if q[s]@q[s-1] < 0:
                q[s] = -q[s]
        for p, a, kind in (('rotation', q, 'VEC4'), ('translation', pose[:, i, :3, 3], 'VEC3')):
            an['channels'].append(dict(sampler=len(an['samplers']), target=dict(node=i, path=p))); an['samplers'].append(dict(input=ti, output=g.acc(a.astype('f4'), kind), interpolation='LINEAR'))
    for p, a, kind in (('rotation', np.tile([0, 0, 0, 1], (len(T), 1)), 'VEC4'), ('translation', np.zeros((len(T), 3)), 'VEC3')):
        an['channels'].append(dict(sampler=len(an['samplers']), target=dict(node=J+1, path=p))); an['samplers'].append(dict(input=ti, output=g.acc(a.astype('f4'), kind), interpolation='LINEAR'))
    g.j['animations'] = [an]
    g.save(OUT/f'people/p{k}.glb')
    return dict(stride=float(d['stride']), walk=(F-1)/30, idle=F/30+1.5)


def main():
    for f in list((OUT/'meshes').glob('*.glb')):
        f.unlink()
    D, C, P = collect(); jobs, vis, col = [], [], []
    for (g, m, i, j), parts in sorted(D.items()):
        n = f'{g}_{m}_{i}_{j}'.replace('-', 'n'); v, f = merge(parts); jobs.append((OUT/f'meshes/{n}.glb', v, f))
        sh = '' if g in ('ground',) else ''
        vis.append(f'<visual name="{n}"><cast_shadows>{int(g != "ground")}</cast_shadows><geometry><mesh><uri>meshes/{n}.glb</uri></mesh></geometry>{material(m)}</visual>')
    for (g, i, j), parts in sorted(C.items()):
        n = f'col_{g}_{i}_{j}'.replace('-', 'n'); v, f = merge(parts); jobs.append((OUT/f'meshes/{n}.glb', v, f))
        col.append(f'<collision name="{n}"><geometry><mesh><uri>meshes/{n}.glb</uri></mesh></geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>')
    kinds = ['hatch_white', 'hatch_grey', 'prius', 'hatch_blue', 'hatch_black', 'hatch_red', 'hatch_grey', 'hatch_white', 'pickup', 'prius', 'hatch_black']
    for n in sorted(set(kinds)):
        for m, v, f in P[n]:
            jobs.append((OUT/f'meshes/{n}__{m}.glb', v, f))
    lens = ['lens_red', 'lens_amber', 'lens_green', 'ped_red', 'ped_green']
    for n in lens:
        for s in ('', '_off'):
            jobs.append((OUT/f'meshes/{n+s}.glb', P[n+s][0][1], P[n+s][0][2]))
    with Pool(6) as pool:
        pool.map(save, jobs, 8); info = pool.map(person, range(8))
    conf = json.loads((ROOT/'config/traffic.json').read_text()); sig = json.loads((BUILD/'signals.json').read_text())
    lamp = {'vehicle': (('red', 3.04), ('amber', 2.75), ('green', 2.46)), 'ped': (('red', 2.51), ('green', 2.21))}
    L = []
    for i, q in enumerate(sig):
        x, y, z, a, _ = q['pose']; b = ''
        for n, h in lamp[q['kind']]:
            pr = ('lens_' if q['kind'] == 'vehicle' else 'ped_')+n
            for s, dep in (('_off', .064), ('', -.02)):
                b += f'<visual name="{"off" if s else "on"}_{q["kind"]}_{n}"><pose>{dep} 0 {h} 0 0 0</pose><cast_shadows>0</cast_shadows><geometry><mesh><uri>meshes/{pr+s}.glb</uri></mesh></geometry>{material(pr+s)}</visual>'
        L.append(f'<model name="semaforo_g{q["group"]}_{i}"><static>true</static><pose>{x} {y} {z} 0 0 {a}</pose><link name="l">{b}</link></model>')
    cars = []
    for i in range(conf['cars']):
        n = kinds[i % len(kinds)]; b = ''.join(f'<visual name="{m}"><geometry><mesh><uri>meshes/{n}__{m}.glb</uri></mesh></geometry>{material(m)}</visual>' for m, _, _ in P[n])
        cars.append(f'<model name="coche_{i:02d}"><pose>{-900-6*i} -950 -30 0 0 0</pose><link name="l"><gravity>false</gravity><inertial><mass>1200</mass><inertia><ixx>500</ixx><iyy>1800</iyy><izz>2000</izz></inertia></inertial>{b}<collision name="c"><pose>0 0 .9 0 0 0</pose><geometry><box><size>4.1 1.7 1.1</size></box></geometry></collision></link></model>')
    act = [f'<actor name="persona_{i:02d}"><pose>0 0 0 0 0 0</pose><skin><filename>people/p{i % 8}.glb</filename></skin><animation name="walk"><filename>people/p{i % 8}.glb</filename></animation></actor>' for i in range(conf['pedestrians'])]
    per = ''.join(f'<persona zancada="{q["stride"]:.4f}" ciclo="{q["walk"]:.4f}" parado="{q["idle"]:.4f}"/>' for q in info)
    z = float(terrain(20, -100))
    sdf = f'''<?xml version="1.0"?>
<!-- Generado por tools/write_gazebo.py. Origen local = UTM 30N (430300, 4459500), x este, y norte -->
<sdf version="1.10"><world name="urjc_fuenlabrada">
<physics name="4ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
<plugin filename="CampusTraffic" name="campus::Traffic"><red>../config/network.txt</red><coches>{conf['cars']}</coches><peatones>{conf['pedestrians']}</peatones><semilla>{conf['seed']}</semilla><hz>50</hz>{per}</plugin>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>LAT</latitude_deg><longitude_deg>LON</longitude_deg><elevation>ELEV</elevation><heading_deg>GIRO</heading_deg></spherical_coordinates>
<scene><ambient>.45 .47 .5 1</ambient><background>.62 .74 .88 1</background><shadows>true</shadows><grid>false</grid><sky/></scene>
<light name="sol" type="directional"><cast_shadows>true</cast_shadows><pose>0 0 200 0 0 0</pose><diffuse>1 .96 .88 1</diffuse><specular>.4 .4 .4 1</specular><intensity>1.6</intensity><direction>.35 .57 -.74</direction></light>
<gui fullscreen="0"><camera name="user_camera"><pose>62 262 {float(terrain(62, 262))+5:.2f} 0 0.12 0.45</pose></camera></gui>
<model name="campus"><static>true</static><link name="l">
{chr(10).join(vis)}
{chr(10).join(col)}
</link></model>
{chr(10).join(L)}
{chr(10).join(cars)}
{chr(10).join(act)}
</world></sdf>
'''
    from pyproj import Transformer
    from lib import ORIGIN, Z0
    lon, lat = Transformer.from_crs(25830, 4326, always_xy=True).transform(*ORIGIN)
    from pyproj import Proj
    giro = -Proj(25830).get_factors(lon, lat).meridian_convergence   # Gazebo mide desde el norte geografico y el mapa usa el norte UTM
    (OUT/'urjc_fuenlabrada.sdf').write_text(sdf.replace('GIRO', f'{giro:.5f}').replace('LAT<', f'{lat:.8f}<').replace('LON<', f'{lon:.8f}<').replace('ELEV', f'{Z0:.2f}'))
    print(len(vis), 'visuales', len(col), 'colisiones', sum(len(j[2]) for j in jobs), 'triangulos', lat, lon, info[:2])


if __name__ == '__main__':
    main()
