"""Se ejecuta dentro de Blender: vuelca a npz los avatares Rocketbox (malla, pesos, huesos) y las poses de las animaciones."""
import sys
from pathlib import Path
import bpy
import numpy as np

src, out = Path(sys.argv[-2]), Path(sys.argv[-1])


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)


def M(m):
    return np.array(m, dtype=np.float64)


for f in sorted((src/'people').glob('*/*.fbx')):
    clear()
    bpy.ops.wm.fbx_import(filepath=str(f))
    arm = next(o for o in bpy.data.objects if o.type == 'ARMATURE')
    ob = max((o for o in bpy.data.objects if o.type == 'MESH'), key=lambda o: len(o.data.vertices))
    me = ob.data
    me.calc_loop_triangles()
    tri = np.array([t.loops[:] for t in me.loop_triangles])
    mat = np.array([t.material_index for t in me.loop_triangles])
    li = np.array([l.vertex_index for l in me.loops])
    uv = np.zeros(len(me.loops)*2); me.uv_layers[0].data.foreach_get('uv', uv)
    nrm = np.array([c.vector[:] for c in me.corner_normals])
    co = np.array([v.co[:] for v in me.vertices])
    W = M(ob.matrix_world)
    co = co@W[:3, :3].T+W[:3, 3]
    R = W[:3, :3]/np.cbrt(np.linalg.det(W[:3, :3])); nrm = nrm@R.T
    names = [g.name for g in ob.vertex_groups]
    vi, gi, w = [], [], []
    for v in me.vertices:
        for g in v.groups:
            vi.append(v.index); gi.append(g.group); w.append(g.weight)
    bones = list(arm.data.bones)
    np.savez(out/f'{f.stem}.npz', co=co, tri=tri, mat=mat, li=li, uv=uv.reshape(-1, 2), nrm=nrm, groups=names, vi=vi, gi=gi, w=w,
             mats=[m.name for m in me.materials], bones=[b.name for b in bones], parent=[b.parent.name if b.parent else '' for b in bones],
             bind=np.array([M(arm.matrix_world@b.matrix_local) for b in bones]))
    print('AVATAR', f.stem, len(co), len(tri), [m.name for m in me.materials], co.min(0).round(2), co.max(0).round(2))
for f in sorted((src/'anim').glob('*.fbx')):
    clear()
    bpy.ops.wm.fbx_import(filepath=str(f))
    arm = next(o for o in bpy.data.objects if o.type == 'ARMATURE')
    act = arm.animation_data.action if arm.animation_data else bpy.data.actions[0]
    a, b = map(int, act.frame_range)
    P = []
    for fr in range(a, b+1):
        bpy.context.scene.frame_set(fr)
        P.append([M(arm.matrix_world@p.matrix) for p in arm.pose.bones])
    np.savez(out/f'anim_{f.stem}.npz', pose=np.array(P), bones=[p.name for p in arm.pose.bones], fps=bpy.context.scene.render.fps)
    print('ANIM', f.stem, a, b, bpy.context.scene.render.fps)
