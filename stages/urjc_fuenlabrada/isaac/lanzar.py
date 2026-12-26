"""Abre el campus en Isaac Sim con el trafico en marcha.

  ~/isaac-sim-standalone-6.0.1-linux-x86_64/python.sh lanzar.py                 # ventana
  ... lanzar.py --headless --seconds 15 --shots /tmp/x --cam n:x,y,z,tx,ty,tz   # capturas
"""
import argparse, json, os, sys, time
from pathlib import Path
a = argparse.ArgumentParser()
a.add_argument('--headless', action='store_true'); a.add_argument('--seconds', type=float, default=0); a.add_argument('--fps', type=int, default=25)
a.add_argument('--shots', default=''); a.add_argument('--cam', nargs='*', default=[]); a.add_argument('--size', default='960,540')
a.add_argument('--signals-log', default=''); a.add_argument('--ros', action='store_true', help='publica /campus/traffic_lights y /clock, y escucha /campus/force_signal'); a.add_argument('--poca-vram', action='store_true', help='menos calidad para graficas con 2-3 GB libres')
args = a.parse_args()
from isaacsim import SimulationApp
W, H = map(int, args.size.split(','))
LOW = ['--/rtx/post/aa/op=2', '--/rtx/post/dlss/execMode=0', '--/rtx/reflections/enabled=false', '--/rtx/indirectDiffuse/enabled=false', '--/rtx/translucency/enabled=false', '--/rtx/ambientOcclusion/enabled=false', '--/rtx-transient/resourcemanager/enableTextureStreaming=true'] if args.poca_vram else []
app = SimulationApp({'disable_viewport_updates': args.headless, 'headless': args.headless, 'width': 1280 if not args.headless else 640, 'height': 720 if not args.headless else 360,
                     'extra_args': ['--/plugins/carb.tasking.plugin/threadCount=6', '--/rtx-transient/resourcemanager/texturestreaming/memoryBudget='+('0.1' if args.poca_vram else '0.4'), '--/app/scripting/ignoreWarningDialog=true']+LOW})
import carb, omni.timeline, omni.usd
from pxr import Gf, Usd, UsdGeom
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


class Ros:
    """Mismos temas que en Gazebo: estado en JSON y ordenes 'cruce peatones|vehiculos|auto'."""

    def __init__(self, campus):
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension('isaacsim.ros2.bridge'); app.update()
        import rclpy
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import String
        rclpy.init(args=[]); self.rclpy, self.Clock, self.String, self.campus, self.last, self.t = rclpy, Clock, String, campus, None, -1
        self.node = rclpy.create_node('campus'); self.clock = self.node.create_publisher(Clock, '/clock', 10); self.pub = self.node.create_publisher(String, '/campus/traffic_lights', 10)
        self.node.create_subscription(String, '/campus/force_signal', self.order, 10)

    def order(self, m):
        try:
            self.campus.force(*m.data.split())
        except (KeyError, TypeError):
            print("[campus] orden no valida; usa 'cruce peatones|vehiculos|auto':", m.data, flush=True)

    def spin(self, now):
        self.rclpy.spin_once(self.node, timeout_sec=0)
        c = self.Clock(); c.clock.sec, c.clock.nanosec = int(now), int(now % 1*1e9); self.clock.publish(c)
        if self.campus.signals != self.last or now-self.t > .5:
            self.last, self.t = dict(self.campus.signals), now
            self.pub.publish(self.String(data=json.dumps({k: dict(vehiculos=v, peatones=p) for k, (v, p) in self.last.items()})))


def main():
    t0 = time.time()
    ctx = omni.usd.get_context(); ctx.open_stage(str(HERE/'urjc_fuenlabrada.usda'))
    while ctx.get_stage_loading_status()[2] > 0:
        app.update()
    stage = ctx.get_stage(); stage.SetEditTarget(stage.GetSessionLayer())
    stage.GetPrimAtPath('/Campus').GetAttribute('omni:scripting:scripts').Set([])   # aqui lo mueve este script
    print('[campus] escena abierta', round(time.time()-t0, 1), flush=True)
    from campus_controller import CampusController
    campus = CampusController(stage, '/Campus')
    s = carb.settings.get_settings(); s.set('/app/player/useFixedTimeStepping', True); s.set('/persistent/simulation/minFrameRate', 10); s.set('/rtx/post/aa/op', 2)
    tl = omni.timeline.get_timeline_interface(); tl.set_time_codes_per_second(args.fps); tl.set_target_framerate(args.fps); tl.commit()
    ros = Ros(campus) if args.ros else None
    grabs = {}
    if args.cam:
        import omni.replicator.core as rep
        for v in args.cam:
            n, p = v.split(':'); x = list(map(float, p.split(',')))
            c = UsdGeom.Camera.Define(stage, f'/Cam_{n}'); c.CreateFocalLengthAttr(16); c.CreateClippingRangeAttr(Gf.Vec2f(.05, 5000))
            c.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*x[:3]), Gf.Vec3d(*x[3:]), Gf.Vec3d(0, 0, 1)).GetInverse())
            an = rep.AnnotatorRegistry.get_annotator('rgb'); an.attach([rep.create.render_product(f'/Cam_{n}', (W, H))]); grabs[n] = an
    tl.play(); start, n, seen = time.time(), 0, None
    while app.is_running():
        app.update(); now = tl.get_current_time(); campus.update(now); n += 1
        if ros:
            ros.spin(now)
        if campus.signals != seen and args.signals_log:
            seen = dict(campus.signals); print(f'[campus] t={now:.1f}', seen, flush=True)
        if args.seconds and now >= args.seconds:
            break
    print(f'[campus] {n} fotogramas, {n/(time.time()-start):.1f} fps, factor de tiempo real {now/(time.time()-start):.2f}', flush=True)
    if args.shots:
        from PIL import Image
        Path(args.shots).mkdir(parents=True, exist_ok=True); tl.pause()
        for _ in range(12):
            app.update()
        for k, an in grabs.items():
            f = an.get_data()
            print('[campus] captura', k, getattr(f, 'shape', None), flush=True)
            if f is not None and f.size == W*H*4:
                Image.fromarray(f.reshape(H, W, 4)[:, :, :3]).save(f'{args.shots}/{k}.png')


try:
    main()
except Exception:
    import traceback; traceback.print_exc()
finally:
    sys.stdout.flush()
    os._exit(0)
