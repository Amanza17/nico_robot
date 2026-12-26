"""Vistas rapidas del USD con EEVEE. blender -b --python preview_blender.py -- SALIDA nombre:x,y,z,tx,ty,tz ..."""
import sys, time
from pathlib import Path
import bpy
from mathutils import Vector
a = sys.argv[sys.argv.index('--')+1:]
R = Path(__file__).resolve().parent.parent
t = time.time()
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.usd_import(filepath=str(R/'isaac/urjc_fuenlabrada.usda'), import_guide=False, import_lights=False, import_textures_mode='IMPORT_NONE', support_scene_instancing=True)
print('IMPORT', round(time.time()-t), len(bpy.data.objects))
s = bpy.context.scene
w = bpy.data.worlds.new('w'); s.world = w; w.use_nodes = True
e = w.node_tree.nodes.new('ShaderNodeTexEnvironment'); e.image = bpy.data.images.load(str(R/'textures/sky.hdr')); w.node_tree.links.new(e.outputs[0], w.node_tree.nodes['Background'].inputs[0])
w.node_tree.nodes['Background'].inputs[1].default_value = .8
l = bpy.data.lights.new('sol', 'SUN'); l.energy = 3.5; l.angle = .01; o = bpy.data.objects.new('sol', l); o.rotation_euler = (.73, 0, .49); s.collection.objects.link(o)
c = bpy.data.objects.new('c', bpy.data.cameras.new('c')); s.collection.objects.link(c); s.camera = c; c.data.lens = 24; c.data.clip_end = 3000; c.data.clip_start = .1
s.render.engine = 'BLENDER_EEVEE' if 'BLENDER_EEVEE' in [i.identifier for i in s.render.bl_rna.properties['engine'].enum_items] else 'BLENDER_EEVEE_NEXT'
s.eevee.taa_render_samples = 24
s.render.resolution_x, s.render.resolution_y = 1280, 720
s.view_settings.view_transform = 'AgX'; s.render.image_settings.file_format = 'JPEG'
for v in a[1:]:
    n, p = v.split(':'); p = list(map(float, p.split(',')))
    c.location = p[:3]; c.rotation_euler = (Vector(p[3:])-Vector(p[:3])).to_track_quat('-Z', 'Y').to_euler()
    s.render.filepath = f'{a[0]}/{n}.jpg'; t = time.time(); bpy.ops.render.render(write_still=True); print('RENDER', n, round(time.time()-t, 1))
