"""Coches (Fuel, CC0) y personas (Rocketbox, MIT) convertidos a un formato comun: +x adelante, z=0 en el suelo.

vehicles.npz: mallas por material. people/<n>.npz: malla, pesos, esqueleto reducido y un ciclo de caminar + postura parada.
"""
import sys
from pathlib import Path
import numpy as np, trimesh
from PIL import Image
from lib import *
from props import Proto

FUEL = Path(sys.argv[1])
TEX = ROOT/'textures'


def car(P, name, folder, mesh, rot, length, parts, recolour=None):
    s = trimesh.load(FUEL/folder/mesh, process=False)
    G = s.geometry if hasattr(s, 'geometry') else {'x': s}
    tf = {}
    if hasattr(s, 'graph'):
        for n in s.graph.nodes_geometry:
            M, g = s.graph[n]; tf.setdefault(g, []).append(M)
    V = []
    for g, m in G.items():
        for M in tf.get(g, [np.eye(4)]):
            v = trimesh.transform_points(m.vertices, M)
            V.append((g, m, v))
    a = np.concatenate([v for *_, v in V])
    up = 1 if mesh.endswith('.obj') and np.ptp(a[:, 1]) < np.ptp(a[:, 2])*.8 and folder == 'none' else 2
    c, S = np.cos(rot), np.sin(rot)
    R = np.array([[c, -S, 0], [S, c, 0], [0, 0, 1]])
    a = a@R.T
    k = length/np.ptp(a[:, 0]); mid = (a.min(0)+a.max(0))/2; mid[2] = a[:, 2].min()
    P.name = name
    for g, m, v in V:
        v = ((v@R.T)-mid)*k
        tag = (g+' '+str(getattr(getattr(m.visual, 'material', None), 'name', ''))).lower()
        mat = next((t for key, t in parts if key in tag), parts[-1][1])
        uv = m.visual.uv if getattr(m.visual, 'uv', None) is not None else np.zeros((len(v), 2))
        n = m.vertex_normals@R.T
        P.add(mat, v[m.faces], uv[m.faces], n=n[m.faces])
    print(name, 'dim', np.round(np.ptp(a, axis=0)*k, 2), [(g, len(m.faces)) for g, m, _ in V][:6])


def recolour(src, dst, col, k=1.):
    im = np.asarray(Image.open(src).convert('RGB'), float)
    g = im.mean(-1, keepdims=True); sat = np.ptp(im, axis=-1, keepdims=True)
    body = (sat < 26) & (g > 95)
    out = np.where(body, np.clip(g/200*np.array(col)*k, 0, 255), im)
    Image.fromarray(np.uint8(out)).resize((1024, 1024), Image.LANCZOS).save(dst, quality=92)


def vehicles():
    P = Proto()
    H = FUEL/'Hatchback/materials/textures/hatchback.png'
    Image.open(FUEL/'Hatchback/materials/textures/wheels3.png').convert('RGB').resize((512, 512)).save(TEX/'car_wheels_color.jpg', quality=92)
    for n, c in dict(white=(238, 238, 235), grey=(120, 124, 130), black=(34, 35, 38), red=(150, 22, 24), blue=(30, 62, 130)).items():
        recolour(H, TEX/f'car_hatch_{n}_color.jpg', c)
        car(P, f'hatch_{n}', 'Hatchback', 'meshes/hatchback.obj', np.pi/2, 4.05, [('wheel', 'car_wheels'), ('', f'car_hatch_{n}')])
    for a, b in (('Hybrid', 'prius'), ('Hybrid_Interior', 'prius_in')):
        Image.open(FUEL/f'Prius_Hybrid/materials/textures/{a}.png').convert('RGB').resize((1024, 1024)).save(TEX/f'car_{b}_color.jpg', quality=92)
    car(P, 'prius', 'Prius_Hybrid', 'meshes/Hybrid.obj', np.pi/2, 4.48, [('window', 'car_glass'), ('interior', 'car_prius_in'), ('wheel', 'car_wheels'), ('', 'car_prius')])
    Image.open(FUEL/'Pickup/materials/textures/pickup_diffuse.jpg').convert('RGB').resize((1024, 1024)).save(TEX/'car_pickup_color.jpg', quality=92)
    car(P, 'pickup', 'Pickup', 'meshes/pickup.dae', np.pi/2, 5.2, [('wheel', 'car_wheels'), ('', 'car_pickup')])
    P.save('vehicles')


FOLD = ('Finger', 'Toe0Nub')


def person(k, name, walk):
    d = np.load(BUILD/f'people/{name}.npz'); an = np.load(BUILD/f'people/anim_{walk}.npz')
    bones, parent, bind = list(d['bones']), list(d['parent']), d['bind'].copy()
    for M in bind:   # sin escala
        M[:3, :3] /= np.cbrt(abs(np.linalg.det(M[:3, :3])))
    def keep(b):
        i = bones.index(b)
        while True:
            n = bones[i]
            chain, j = [], i
            while parent[j]:
                chain.append(parent[j]); j = bones.index(parent[j])
            bad = any(x in n for x in ('Finger', 'Nub')) or any('Head' in c for c in chain) or n not in list(an['bones'])
            if not bad or not parent[i]:
                return bones[i]
            i = bones.index(parent[i])
    groups = [str(g) for g in d['groups']]
    to = {g: keep(g) if g in bones else None for g in groups}
    used = set()
    for b in set(to.values())-{None}:
        while b:
            used.add(b); b = parent[bones.index(b)]
    J = [b for b in bones if b in used]
    par = [J.index(parent[bones.index(b)]) if parent[bones.index(b)] in J else -1 for b in J]
    B = np.array([bind[bones.index(b)] for b in J])
    W = np.zeros((len(d['co']), len(J)))
    for v, g, w in zip(d['vi'], d['gi'], d['w']):
        if to[groups[g]]:
            W[v, J.index(to[groups[g]])] += w
    top = np.argsort(-W, 1)[:, :4]; w4 = np.take_along_axis(W, top, 1); w4 /= w4.sum(1, keepdims=True)+1e-9
    # retarget: giros locales de la animacion, longitudes de hueso del avatar
    ab = [str(b) for b in an['bones']]; Q = an['pose'].copy()
    Q[..., :3, :3] /= np.cbrt(np.abs(np.linalg.det(Q[..., :3, :3])))[..., None, None]
    hip = J.index('Bip01 Pelvis') if 'Bip01 Pelvis' in J else 0
    F = len(Q); loc = np.zeros((F, len(J), 4, 4))
    legs = np.linalg.norm(B[J.index('Bip01 L Foot'), :3, 3]-B[J.index('Bip01 L Thigh'), :3, 3])
    alegs = np.linalg.norm(Q[0, ab.index('Bip01 L Foot'), :3, 3]-Q[0, ab.index('Bip01 L Thigh'), :3, 3])
    for i, b in enumerate(J):
        A = Q[:, ab.index(b)]
        if par[i] < 0:
            loc[:, i] = A; loc[:, i, :3, 3] *= legs/max(alegs, 1e-6)
            loc[:, i, :2, 3] -= loc[:, i, :2, 3].mean(0)
        else:
            loc[:, i] = np.linalg.inv(Q[:, ab.index(J[par[i]])])@A
            loc[:, i, :3, 3] = (np.linalg.inv(B[par[i]])@B[i])[:3, 3]
    idle = np.array([np.linalg.inv(B[par[i]])@B[i] if par[i] >= 0 else B[i] for i in range(len(J))])
    for i, b in enumerate(J):   # parado: piernas del reposo, brazos caidos (media de la marcha)
        if any(x in b for x in ('Clavicle', 'UpperArm', 'Forearm', 'Hand')):
            m = loc[:, i, :3, :3].mean(0); u, _, vt = np.linalg.svd(m); idle[i, :3, :3] = u@vt
    def world(l):
        o = np.zeros_like(l)
        for i in range(len(J)):
            o[..., i, :, :] = l[..., i, :, :] if par[i] < 0 else o[..., par[i], :, :]@l[..., i, :, :]
        return o
    face = np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.]])   # Rocketbox mira a -y; el mapa usa +x
    B = face@B
    for l in (loc, idle[None]):
        for i in range(len(J)):
            if par[i] < 0:
                l[:, i] = face@l[:, i]
    co = d['co']@face[:3, :3].T; nr = d['nrm']@face[:3, :3].T
    inv = np.linalg.inv(B)
    def skin(l):
        S = world(l)@inv
        return np.einsum('vk,vkij,vj->vi', w4, S[top], np.column_stack([co, np.ones(len(co))]))[:, :3]
    low = [skin(loc[f])[:, 2].min() for f in range(F)]
    loc[:, [i for i in range(len(J)) if par[i] < 0], 2, 3] -= np.mean(low)-.0
    z0 = skin(idle)[:, 2].min(); idle[[i for i in range(len(J)) if par[i] < 0], 2, 3] -= z0
    # la raiz avanza en cada ciclo: eso es la zancada; se resta para andar en el sitio
    root = [i for i in range(len(J)) if par[i] < 0]
    x = world(loc)[:, J.index('Bip01 Pelvis'), 0, 3]
    stride = float(x[-1]-x[0]); speed = stride*float(an['fps'])/(F-1)
    loc[:, root, 0, 3] -= (np.linspace(0, stride, F)+x[0])[:, None]
    # vertices partidos por esquina
    key = np.column_stack([d['li'], np.round(d['uv'], 5), np.round(nr, 2)])
    _, first, invx = np.unique(key, axis=0, return_index=True, return_inverse=True)
    vi = d['li'][first]
    out = dict(v=co[vi], n=nr[first], uv=d['uv'][first], tri=invx.reshape(-1)[d['tri']], mat=d['mat'], mats=d['mats'], j=top[vi], w=w4[vi], joints=J, parent=par, bind=B, walk=loc, idle=idle, stride=stride, fps=an['fps'])
    np.savez(BUILD/f'people/p{k}.npz', **out)
    src = BUILD/'src/people'/name
    for m in d['mats']:
        im = Image.open(src/f'{m}_color.tga')
        if 'opacity' in str(m):
            im = im.convert('RGBA').resize((512, 512), Image.LANCZOS); a = np.array(im); a[..., 3] = np.where(a[..., 3] > 90, 255, 0); Image.fromarray(a).save(TEX/f'{m}.png')
        else:
            im.convert('RGB').resize((1024, 1024) if 'body' in str(m) else (512, 512), Image.LANCZOS).save(TEX/f'{m}_color.jpg', quality=93)
    print(f'p{k} {name}: {len(vi)} vertices, {len(d["tri"])} triangulos, {len(J)} huesos, zancada {stride:.2f} m ({speed:.2f} m/s), suelo {np.ptp(low):.3f}, alto {skin(idle)[:, 2].max():.2f}')


if __name__ == '__main__':
    vehicles()
    for k, (n, w) in enumerate([('Male_Adult_04', 'm_walk_neutral_01'), ('Female_Adult_01', 'f_walk_neutral_01'), ('Male_Adult_08', 'm_walk_neutral_02'), ('Female_Adult_12', 'f_walk_neutral_02'),
                                ('Male_Adult_01', 'm_walk_neutral_01'), ('Female_Adult_05', 'f_walk_neutral_01'), ('Male_Adult_13', 'm_walk_neutral_02'), ('Female_Adult_09', 'f_walk_neutral_02')]):
        person(k, n, w)
