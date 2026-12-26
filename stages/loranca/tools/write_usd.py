"""Escribe la escena de Isaac Sim (USD) con instancias, materiales PBR y colisiones."""
import json, sys
from pathlib import Path
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, UsdSkel, Vt
from materials import MATERIALS, material_for
from lib import BUILD, ROOT, terrain

OUT = ROOT/'isaac'
OUT.mkdir(exist_ok=True)
T = '../textures/'


def looks(stage, root, used):
    """UsdPreviewSurface: lo entienden RTX, Hydra Storm y Blender."""
    out = {}
    for m in sorted(used):
        d = material_for(m)
        p = f'{root}/{m}'
        mat = UsdShade.Material.Define(stage, p)
        s = UsdShade.Shader.Define(stage, p+'/surface'); s.CreateIdAttr('UsdPreviewSurface')
        s.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(d.get('metal', 0.)); s.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(d.get('rough', .8))
        rd = None

        def tex(name, file, space, scale=None):
            nonlocal rd
            if rd is None:
                r = UsdShade.Shader.Define(stage, p+'/uv'); r.CreateIdAttr('UsdPrimvarReader_float2'); r.CreateInput('varname', Sdf.ValueTypeNames.String).Set('st')
                rd = r.CreateOutput('result', Sdf.ValueTypeNames.Float2)
            t = UsdShade.Shader.Define(stage, f'{p}/{name}'); t.CreateIdAttr('UsdUVTexture')
            t.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(T+file); t.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(rd)
            for w in ('wrapS', 'wrapT'):
                t.CreateInput(w, Sdf.ValueTypeNames.Token).Set('repeat')
            t.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set(space)
            if scale:
                t.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale[0])); t.CreateInput('bias', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale[1]))
            return t
        c = s.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f)
        if 'color' in d:
            c.Set(Gf.Vec3f(*d['color']))
        if 'map' in d:
            t = tex('albedo', d['map'], 'sRGB'); c.ConnectToSource(t.CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
            if d.get('cut'):
                s.CreateInput('opacity', Sdf.ValueTypeNames.Float).ConnectToSource(t.CreateOutput('a', Sdf.ValueTypeNames.Float)); s.CreateInput('opacityThreshold', Sdf.ValueTypeNames.Float).Set(.5)
        if 'normal' in d:
            s.CreateInput('normal', Sdf.ValueTypeNames.Normal3f).ConnectToSource(tex('normal', d['normal'], 'raw', ((2, 2, 2, 1), (-1, -1, -1, 0))).CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
        if 'rmap' in d:
            s.GetInput('roughness').ConnectToSource(tex('rough', d['rmap'], 'raw').CreateOutput('r', Sdf.ValueTypeNames.Float))
        if 'opacity' in d:
            s.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(d['opacity'])
        if 'glow' in d:
            g = d['glow']
            if 'map' in d:
                e = tex('emission', d['map'], 'sRGB', ((g, g, g, 1), (0, 0, 0, 0))); s.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(e.CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
            else:
                s.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[g*x for x in d['color']]))
        mat.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), 'surface')
        out[m] = mat
    return out


def mesh(stage, path, v, f, mat, double=False):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v[:, :3].astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.astype(np.int32).ravel()))
    m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(v[:, 3:6].astype(np.float32))); m.SetNormalsInterpolation('vertex')
    UsdGeom.PrimvarsAPI(m).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, 'vertex').Set(Vt.Vec2fArray.FromNumpy(v[:, 6:8].astype(np.float32)))
    m.CreateSubdivisionSchemeAttr('none'); m.CreateDoubleSidedAttr(double)
    m.CreateExtentAttr([Gf.Vec3f(*map(float, v[:, :3].min(0))), Gf.Vec3f(*map(float, v[:, :3].max(0)))])
    if mat:
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    return m


def new(name, root):
    s = Usd.Stage.CreateNew(str(OUT/name)) if not (OUT/name).exists() else Usd.Stage.Open(str(OUT/name))
    s.GetRootLayer().Clear()
    UsdGeom.SetStageUpAxis(s, 'Z'); UsdGeom.SetStageMetersPerUnit(s, 1.0)
    s.SetDefaultPrim(UsdGeom.Xform.Define(s, '/'+root).GetPrim())
    return s


def collide(prim):
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('none')


def static():
    s = new('estatico.usdc', 'Estatico')
    for name in ('ground', 'buildings'):
        z = np.load(BUILD/f'{name}.npz')
        keys = sorted({k[:-2] for k in z.files})
        L = looks(s, f'/Estatico/Looks_{name}', {k.split('|')[1] for k in keys})
        for k in keys:
            g, m, t = k.split('|')
            o = mesh(s, f"/Estatico/{name}/{m}/{g}_{t.replace('-', 'n')}", z[k+'|v'], z[k+'|f'], L[m], m in ('shutter',))
            if name == 'ground' and g != 'm' or name == 'buildings' and not material_for(m).get('nocollide'):
                collide(o.GetPrim())
    s.GetRootLayer().Save()


def protos():
    """Un USD por prototipo, instanciable. Troncos, postes y coches llevan una colision sencilla."""
    solid = dict(plane_a=(.2, 2.4), plane_b=(.22, 2.4), olive=(.28, 1.6), pine=(.2, 3), cypress=(.35, 4), lamp=(.09, 4.4), street_lamp=(.1, 8), bin=(.2, .95), signal_vehicle=(.07, 3.2, -.16), signal_ped=(.07, 2.7, -.16))
    boxes = dict(hatch=(4.0, 1.75, 1.45), prius=(4.4, 1.75, 1.42), pickup=(5.1, 1.95, 1.65), bench=(.5, 1.9, .85), shelter=(.1, 3.8, 2.4))
    (OUT/'props').mkdir(exist_ok=True)
    for src in ('props', 'vehicles'):
        z = np.load(BUILD/f'{src}.npz'); by = {}
        for k in z.files:
            by.setdefault(k.split('|')[0], set()).add(k[:-2])
        for n, keys in by.items():
            s = new(f'props/{n}.usdc', 'Prop')
            global T
            T = '../../textures/'
            L = looks(s, '/Prop/Looks', {k.split('|')[1] for k in keys})
            for k in sorted(keys):
                m = k.split('|')[1]
                mesh(s, f'/Prop/{m}', z[k+'|v'], z[k+'|f'], L[m], bool(material_for(m).get('cut')) or src == 'vehicles')
            c = next((v for q, v in boxes.items() if n.startswith(q)), None)
            if n in solid:
                r, h, *x = solid[n]
                o = UsdGeom.Cylinder.Define(s, '/Prop/colision'); o.CreateRadiusAttr(r); o.CreateHeightAttr(h); o.CreateAxisAttr('Z'); UsdGeom.XformCommonAPI(o).SetTranslate((x[0] if x else 0, 0, h/2))
            elif c or n.startswith('sign_'):
                c = c or (.08, 1.5, 1.4)
                o = UsdGeom.Cube.Define(s, '/Prop/colision'); o.CreateSizeAttr(1.); q = UsdGeom.XformCommonAPI(o); q.SetTranslate((-.6 if n == 'shelter' and False else 0, 0, c[2]/2+.1)); q.SetScale(Gf.Vec3f(*c))
            if n in solid or c:
                o.CreatePurposeAttr('guide'); UsdPhysics.CollisionAPI.Apply(o.GetPrim())
            s.GetRootLayer().Save()
            T = '../textures/'


def instances():
    s = new('objetos.usdc', 'Objetos')
    I = json.loads((BUILD/'instances.json').read_text())
    for n, L in I.items():
        UsdGeom.Scope.Define(s, f'/Objetos/{n}')
        for i, (x, y, z, a, k) in enumerate(L):
            p = UsdGeom.Xform.Define(s, f'/Objetos/{n}/i{i}')
            p.GetPrim().GetReferences().AddReference(f'./props/{n}.usdc'); p.GetPrim().SetInstanceable(True)
            q = UsdGeom.XformCommonAPI(p); q.SetTranslate((x, y, z)); q.SetRotate((0, 0, float(np.degrees(a)))); q.SetScale(Gf.Vec3f(k))
    s.GetRootLayer().Save()


def people():
    (OUT/'people').mkdir(exist_ok=True)
    global T
    T = '../../textures/'
    for f in sorted((BUILD/'people').glob('p[0-9].npz')):
        d = np.load(f); s = new(f'people/{f.stem}.usdc', 'Persona')
        root = UsdSkel.Root.Define(s, '/Persona/Cuerpo'); sk = UsdSkel.Skeleton.Define(s, '/Persona/Cuerpo/Esqueleto')
        par = d['parent']; names = [str(j).replace(' ', '_') for j in d['joints']]; path = []
        for i, n in enumerate(names):
            path.append(n if par[i] < 0 else path[par[i]]+'/'+n)
        G = lambda A: Vt.Matrix4dArray([Gf.Matrix4d(*m.T.ravel().tolist()) for m in A])
        sk.CreateJointsAttr(path); sk.CreateBindTransformsAttr(G(d['bind'])); sk.CreateRestTransformsAttr(G(d['idle']))
        an = UsdSkel.Animation.Define(s, '/Persona/Cuerpo/Esqueleto/Anim'); an.CreateJointsAttr(path)
        q0 = [Gf.Quatf(Gf.Matrix4d(*m.T.ravel().tolist()).ExtractRotationQuat()) for m in d['idle']]
        an.CreateTranslationsAttr(Vt.Vec3fArray.FromNumpy(d['idle'][:, :3, 3].astype(np.float32))); an.CreateRotationsAttr(Vt.QuatfArray(q0)); an.CreateScalesAttr(Vt.Vec3hArray([Gf.Vec3h(1)]*len(q0)))
        b = UsdSkel.BindingAPI.Apply(sk.GetPrim()); b.CreateAnimationSourceRel().SetTargets([an.GetPath()])
        L = looks(s, '/Persona/Looks', {str(m) for m in d['mats']})
        for i, m in enumerate(d['mats']):
            t = d['tri'][d['mat'] == i]; u, inv = np.unique(t, return_inverse=True)
            v = np.column_stack([d['v'][u], d['n'][u], d['uv'][u]])
            o = mesh(s, f'/Persona/Cuerpo/{m}', v, inv.reshape(-1, 3), L[str(m)], True)
            b = UsdSkel.BindingAPI.Apply(o.GetPrim()); b.CreateSkeletonRel().SetTargets([sk.GetPath()])
            b.CreateJointIndicesPrimvar(False, 4).Set(Vt.IntArray.FromNumpy(d['j'][u].astype(np.int32).ravel())); b.CreateJointWeightsPrimvar(False, 4).Set(Vt.FloatArray.FromNumpy(d['w'][u].astype(np.float32).ravel()))
            b.CreateGeomBindTransformAttr(Gf.Matrix4d(1))
        c = UsdGeom.Capsule.Define(s, '/Persona/colision'); c.CreateRadiusAttr(.25); c.CreateHeightAttr(1.2); c.CreateAxisAttr('Z'); UsdGeom.XformCommonAPI(c).SetTranslate((0, 0, .87)); c.CreatePurposeAttr('guide'); UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        s.GetRootLayer().Save()
        # fotogramas de la marcha para el controlador: traslaciones, cuaterniones wxyz
        tr, ro = [], []
        for fr in list(d['walk'])+[d['idle']]:
            q = [Gf.Matrix4d(*m.T.ravel().tolist()).ExtractRotationQuat() for m in fr]
            tr.append(fr[:, :3, 3]); ro.append([[a.GetReal(), *a.GetImaginary()] for a in q])
        np.savez_compressed(OUT/f'people/{f.stem}_anim.npz', t=np.array(tr, np.float32), r=np.array(ro, np.float32), stride=d['stride'])
    T = '../textures/'


def world():
    conf = json.loads((ROOT/'config/traffic.json').read_text()); sig = json.loads((BUILD/'signals.json').read_text())
    s = new('loranca.usda', 'Loranca')
    s.GetRootLayer().comment = 'Loranca (Fuenlabrada). Origen local = UTM 30N (428800, 4461267) = 40.298871, -3.837774, x este, y norte. Ver README.md'
    for n, f in (('Estatico', 'estatico.usdc'), ('Objetos', 'objetos.usdc')):
        UsdGeom.Xform.Define(s, '/Loranca/'+n).GetPrim().GetReferences().AddReference('./'+f)
    sun = UsdLux.DistantLight.Define(s, '/Loranca/Luz/Sol'); sun.CreateIntensityAttr(2200); sun.CreateAngleAttr(.53); sun.CreateColorAttr(Gf.Vec3f(1, .95, .87)); UsdGeom.XformCommonAPI(sun).SetRotate((42, 0, 28))
    sky = UsdLux.DomeLight.Define(s, '/Loranca/Luz/Cielo'); sky.CreateIntensityAttr(380); sky.CreateTextureFileAttr('../textures/sky.hdr'); sky.CreateTextureFormatAttr('latlong')
    lamp = {'vehicle': (('red', 3.04), ('amber', 2.75), ('green', 2.46)), 'ped': (('red', 2.51), ('green', 2.21))}
    for i, q in enumerate(sig):
        x, y, z, a, _ = q['pose']; r = f"/Loranca/Semaforos/g{q['group']}_{q['kind']}_{i}"
        o = UsdGeom.Xform.Define(s, r); c = UsdGeom.XformCommonAPI(o); c.SetTranslate((x, y, z)); c.SetRotate((0, 0, float(np.degrees(a))))
        o.GetPrim().CreateAttribute('loranca:grupo', Sdf.ValueTypeNames.Int, True).Set(q['group'])
        for n, h in lamp[q['kind']]:
            pr = ('lens_' if q['kind'] == 'vehicle' else 'ped_')+n
            for suf, dep in (('_off', .064), ('', .068)):   # la encendida se adelanta 4 mm y se esconde dentro de la caja al apagarse
                e = UsdGeom.Xform.Define(s, f'{r}/{n}{suf}'); e.GetPrim().GetReferences().AddReference(f'./props/{pr}{suf}.usdc'); UsdGeom.XformCommonAPI(e).SetTranslate((dep if suf else -.02, 0, h))
    kinds = ['hatch_white', 'hatch_grey', 'prius', 'hatch_blue', 'hatch_black', 'hatch_red', 'hatch_grey', 'hatch_white', 'pickup', 'prius', 'hatch_black']
    for i in range(conf['cars']):
        o = UsdGeom.Xform.Define(s, f'/Loranca/Trafico/Coches/c{i:02d}'); o.GetPrim().GetReferences().AddReference(f'./props/{kinds[i % len(kinds)]}.usdc'); UsdGeom.XformCommonAPI(o).SetTranslate((0, 0, -60))
        UsdPhysics.RigidBodyAPI.Apply(o.GetPrim()).CreateKinematicEnabledAttr(True)
    for i in range(conf['pedestrians']):
        o = UsdGeom.Xform.Define(s, f'/Loranca/Trafico/Personas/p{i:02d}'); o.GetPrim().GetReferences().AddReference(f'./people/p{i % 8}.usdc'); UsdGeom.XformCommonAPI(o).SetTranslate((0, 0, -60))
        UsdPhysics.RigidBodyAPI.Apply(o.GetPrim()).CreateKinematicEnabledAttr(True)
    c = s.GetPrimAtPath('/Loranca')   # Python Scripting de Isaac: el trafico arranca al pulsar Play
    c.SetMetadata('apiSchemas', Sdf.TokenListOp.Create(prependedItems=['OmniScriptingAPI']))
    c.CreateAttribute('omni:scripting:scripts', Sdf.ValueTypeNames.AssetArray, False).Set(Sdf.AssetPathArray([Sdf.AssetPath('./loranca_behavior.py')]))
    s.SetStartTimeCode(0); s.SetEndTimeCode(1000000); s.SetTimeCodesPerSecond(60)   # como las escenas nuevas de Isaac; si no, el tiempo da la vuelta a los pocos segundos
    # Fuera de /Loranca: al referenciar el campus desde otra escena manda la fisica de esa escena. En CPU, para dejar la VRAM al render
    q = UsdPhysics.Scene.Define(s, '/Fisica').GetPrim(); q.SetMetadata('apiSchemas', Sdf.TokenListOp.Create(prependedItems=['PhysxSceneAPI']))
    for n, t, v in (('enableGPUDynamics', Sdf.ValueTypeNames.Bool, False), ('broadphaseType', Sdf.ValueTypeNames.Token, 'MBP'), ('timeStepsPerSecond', Sdf.ValueTypeNames.UInt, 100)):
        q.CreateAttribute('physxScene:'+n, t, False).Set(v)
    s.GetRootLayer().Save()


if __name__ == '__main__':
    for f in sys.argv[1:] or ('static', 'protos', 'instances', 'people', 'world'):
        globals()[f]()
        print('usd', f)
