"""Comprobaciones en Isaac sin render (cabe aunque la GPU este ocupada): isaac_check.py {fisica|play|referencia}
fisica: suelta cajas en calzada, acera y campus y mira donde reposan. play: solo pulsa Play y mira si el script de la escena mueve el trafico.
referencia: lo mismo con el campus metido en otra escena, en /World/Campus."""
import math, os, sys, time
from pathlib import Path
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'disable_viewport_updates': True, 'hide_ui': True, 'width': 64, 'height': 64, 'extra_args': ['--/plugins/carb.tasking.plugin/threadCount=5', '--/app/scripting/ignoreWarningDialog=true']})
R = Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R/'tools'), str(R/'isaac')]


def main(mode):
    import carb, omni.timeline, omni.usd
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    t = time.time(); ctx = omni.usd.get_context(); root = '/World/Campus' if mode == 'referencia' else '/Campus'
    if mode == 'referencia':
        ctx.new_stage(); app.update(); stage = ctx.get_stage(); stage.DefinePrim('/World', 'Xform'); stage.DefinePrim(root).GetReferences().AddReference(str(R/'isaac/urjc_fuenlabrada.usda'))
        for _ in range(20): app.update()
    else:
        print('[t] abre', ctx.open_stage(str(R/'isaac/urjc_fuenlabrada.usda'))); stage = ctx.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    carb.settings.get_settings().set('/app/player/useFixedTimeStepping', True)
    boxes, campus = [], None
    if mode == 'fisica':
        from lib import terrain
        from campus_controller import CampusController
        stage.GetPrimAtPath('/Campus').GetAttribute('omni:scripting:scripts').Set([]); campus = CampusController(stage, robots=['/Caja_calzada'])
        import numpy as np; z = np.load(R/'build/ground.npz'); K = [k[:-2] for k in z.files if k.startswith('d|asphalt') and k.endswith('|f')]
        c0 = np.concatenate([z[k+'|v'][z[k+'|f']][:, :, :2].mean(1) for k in K]); lane = c0[np.argmin(np.hypot(c0[:, 0]-74, c0[:, 1]-282))].tolist()
        for n, x, y in (('calzada', *lane), ('acera0', 78, 272), ('acera', 90, 272), ('plaza', 34, -128), ('cesped', 40, 20), ('aparcamiento', -130, 60), ('pista', 195, -340)):
            c = UsdGeom.Cube.Define(stage, f'/Caja_{n}'); c.CreateSizeAttr(.4); z = float(terrain(x, y)); c.AddTranslateOp().Set(Gf.Vec3d(x, y, z+1.2))
            UsdPhysics.RigidBodyAPI.Apply(c.GetPrim()); UsdPhysics.CollisionAPI.Apply(c.GetPrim()); boxes.append((n, c, z))
    tl = omni.timeline.get_timeline_interface(); tl.set_time_codes_per_second(25); tl.set_target_framerate(25); tl.commit(); tl.play()
    pos = lambda p: UsdGeom.XformCache().GetLocalToWorldTransform(p).ExtractTranslation()
    cars = stage.GetPrimAtPath(root+'/Trafico/Coches').GetChildren(); peds = stage.GetPrimAtPath(root+'/Trafico/Personas').GetChildren()
    for _ in range(5): app.update(); campus and campus.update(tl.get_current_time())
    a = [pos(p) for p in cars+peds]; t0, k = time.time(), 0
    while tl.get_current_time() < 6 and time.time()-t0 < 60:
        app.update(); k += 1
        if campus: campus.update(tl.get_current_time())
    b = [pos(p) for p in cars+peds]; d = [(q-p).GetLength() for p, q in zip(a, b)]
    print(f'[t] {mode}: sim {tl.get_current_time():.1f} s en {time.time()-t0:.1f} s, {k} pasos; coches movidos {sum(x > 1 for x in d[:len(cars)])}/{len(cars)}, personas movidas {sum(x > 1 for x in d[len(cars):])}/{len(peds)}')
    for n, c, z in boxes: print(f'[t] caja {n}: base a {pos(c.GetPrim())[2]-.2-z:+.3f} m del terreno')
    print('[t] total', round(time.time()-t), 's')


try: main(sys.argv[1])
except Exception:
    import traceback; traceback.print_exc()
sys.stdout.flush(); os._exit(0)
