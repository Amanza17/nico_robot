"""Open one of the TFG scenes without a window, add the sensors Nico needs and run it.

  source nothing from ROS; run with isaac-sim-standalone/python.sh (see run_scene.sh).
The original USD files are never saved.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

parser = argparse.ArgumentParser()
parser.add_argument('--scene', default='in', choices=['in', 'out'])
parser.add_argument('--seconds', type=float, default=60, help='simulated seconds')
parser.add_argument('--pose', default='0,0,0', help='x,y,yaw of the robot')
parser.add_argument('--world', default='', help='JSON with the street or objects to add')
parser.add_argument('--tiles', action='store_true', help='show Google 3D tiles (visualisation only)')
parser.add_argument('--video', default='', help='MP4 of an outside camera')
parser.add_argument('--preview', default='', help='JPG refreshed with the outside camera, for the panel')
parser.add_argument('--chase', default='-2.6,-1.6,1.5', help='outside camera offset from the robot')
parser.add_argument('--no-camera', action='store_true')
parser.add_argument('--trajectory', default='', help='save robot pose and joints (npz)')
parser.add_argument('--stop-file', default='', help='finish when this file appears')
parser.add_argument('--fps', type=int, default=25, choices=[20, 25, 40, 50],
                    help='frames per simulated second; must divide the 200 Hz of physics or /clock runs slow')
parser.add_argument('--snapshots', default='', help='folder: save robot camera frames, no ROS needed')
parser.add_argument('--gui', action='store_true')
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({'headless': not args.gui, 'width': 1280 if args.gui else 640, 'height': 720 if args.gui else 360,
                     'extra_args': ['--/plugins/carb.tasking.plugin/threadCount=6']
                     + (['--/app/useFabricSceneDelegate=true',  # Cesium draws only through Fabric
                         # Its USD types must exist before Isaac reads the registry, so enable it at launch.
                         '--ext-folder', str(Path.home()/'isaac_extensions/cesium'),
                         '--enable', 'cesium.usd.plugins', '--enable', 'cesium.omniverse'] if args.tiles else [])})

import carb
import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from isaacsim.core.utils.extensions import enable_extension
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

HOME = Path.home()
SCENES = {'in': HOME/'Documents/dog_bueno_tfg.usd', 'out': HOME/'Documents/dog_bueno_out_tfg.usd'}
CAMERA = '/World/Go2/Geometry/base/Camera'
GRAPH = '/World/Go2/ROS_sensors'


def log(*text):
    print('[nico_sim]', *text, flush=True)


def material(stage, name, colour, glow=0.0):
    path = f'/NicoLooks/{name}'
    if not stage.GetPrimAtPath(path):
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path+'/s')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*colour))
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.8)
        if glow:
            shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(
                Gf.Vec3f(*[c*glow for c in colour]))
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return UsdShade.Material(stage.GetPrimAtPath(path))


def box(stage, path, centre, size, colour, collide=True, glow=0.0):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    api = UsdGeom.XformCommonAPI(cube)
    api.SetTranslate(Gf.Vec3d(*centre))
    api.SetScale(Gf.Vec3f(*size))
    name = 'c' + '_'.join(str(int(c*255)) for c in colour) + ('g' if glow else '')
    UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material(stage, name, colour, glow))
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def add_sensors(stage):
    """120 deg camera like the real Go2 front one, plus depth and CameraInfo."""
    camera = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA))
    aperture = 20.955
    camera.CreateHorizontalApertureAttr().Set(aperture)
    camera.CreateVerticalApertureAttr().Set(aperture*9/16)
    camera.CreateFocalLengthAttr().Set(aperture/2/math.tan(math.radians(60)))
    node = stage.GetPrimAtPath(GRAPH+'/isaac_create_render_product')
    node.GetAttribute('inputs:width').Set(1280)
    node.GetAttribute('inputs:height').Set(720)
    keys = og.Controller.Keys
    source = GRAPH+'/isaac_create_render_product'
    og.Controller.edit(GRAPH, {
        keys.CREATE_NODES: [('nico_depth', 'isaacsim.ros2.bridge.ROS2CameraHelper'),
                            ('nico_info', 'isaacsim.ros2.bridge.ROS2CameraInfoHelper')],
        keys.SET_VALUES: [('nico_depth.inputs:type', 'depth'),
                          ('nico_depth.inputs:topicName', '/go2/camera/depth/image_raw'),
                          ('nico_depth.inputs:frameId', 'go2_camera'),
                          ('nico_info.inputs:topicName', '/go2/camera/camera_info'),
                          ('nico_info.inputs:frameId', 'go2_camera')],
        keys.CONNECT: [(source+'.outputs:execOut', GRAPH+'/nico_depth.inputs:execIn'),
                       (source+'.outputs:execOut', GRAPH+'/nico_info.inputs:execIn'),
                       (source+'.outputs:renderProductPath', GRAPH+'/nico_depth.inputs:renderProductPath'),
                       (source+'.outputs:renderProductPath', GRAPH+'/nico_info.inputs:renderProductPath')]})


def chase_pose(offset, robot, yaw):
    """Outside camera that looks one metre ahead of the robot."""
    c, s = math.cos(yaw), math.sin(yaw)
    eye = Gf.Vec3d(robot[0]+c*offset[0]-s*offset[1], robot[1]+s*offset[0]+c*offset[1], offset[2])
    target = Gf.Vec3d(robot[0]+c, robot[1]+s, 0.4)
    return Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse(), eye


def save_preview(frame, cesium_view):
    """Picture for the panel. The attribution of the tiles must always go with them."""
    if frame is None or frame.size != 960*540*4:
        return
    from PIL import Image, ImageDraw
    image = Image.fromarray(np.ascontiguousarray(frame[:, :, :3]))
    if cesium_view:
        text = ' · '.join(dict.fromkeys(['Google', *cesium_view.credits()]))
        draw = ImageDraw.Draw(image)
        lines = [text[i:i+150] for i in range(0, len(text), 150)]
        draw.rectangle((0, 540-14*len(lines)-4, 960, 540), fill=(0, 0, 0))
        for i, line in enumerate(lines):
            draw.text((6, 540-14*(len(lines)-i)-2), line.encode('latin-1', 'replace').decode('latin-1'), fill='white')
    image.save(args.preview+'.tmp', 'JPEG', quality=85)
    os.replace(args.preview+'.tmp', args.preview)


class ChaseViewport:
    """Cesium loads what the application windows show, and here there are none: give it the video camera."""

    def __init__(self, camera, size=(960, 540), window=False):
        import cesium.omniverse.extension as cesium
        self.interface = cesium._cesium_omniverse_interface
        if window:  # the real window already loads the tiles and shows the attribution
            return
        self.camera, self.resolution, self.viewport_api = camera, size, self
        cesium.get_viewport_window_instances = lambda *_: [self]
        cesium.CesiumOmniverseExtension._setup_credits_viewport_frames = lambda *_: None

    view = property(lambda self: self.camera.GetCamera().frustum.ComputeViewMatrix())

    @property
    def projection(self):
        frustum = self.camera.GetCamera().frustum
        window = frustum.GetWindow()
        half = (window.GetMax()[0]-window.GetMin()[0])/2*self.resolution[1]/self.resolution[0]
        frustum.SetWindow(Gf.Range2d(Gf.Vec2d(window.GetMin()[0], -half), Gf.Vec2d(window.GetMax()[0], half)))
        return frustum.ComputeProjectionMatrix()

    def credits(self):
        import re
        texts = [re.sub('<[^>]+>', '', text).strip() for text, _ in self.interface.get_credits()]
        return sorted({t for t in texts if t})

    def loaded(self):
        return self.interface.get_render_statistics().tiles_loaded


def main():
    for name in ('isaacsim.ros2.bridge', 'isaacsim.core.nodes', 'isaacsim.sensors.rtx'):
        enable_extension(name)
    app.update()
    context = omni.usd.get_context()
    log('open', SCENES[args.scene])
    context.open_stage(str(SCENES[args.scene]))
    while context.get_stage_loading_status()[2] > 0:
        app.update()
    stage = context.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())  # nothing reaches the user's file
    tiles = stage.GetPrimAtPath('/Google_Photorealistic_3D_Tiles')
    if tiles and not args.tiles:
        tiles.SetActive(False)
    x, y, yaw = map(float, args.pose.split(','))
    robot = stage.GetPrimAtPath('/World/Go2')
    log('robot', [op.GetOpName() for op in UsdGeom.Xformable(robot).GetOrderedXformOps()])
    height = 0.42
    UsdGeom.Xformable(robot).ClearXformOpOrder()
    UsdGeom.Xformable(robot).MakeMatrixXform().Set(
        Gf.Matrix4d(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)), Gf.Vec3d(x, y, height)))
    if args.no_camera:
        stage.GetPrimAtPath(GRAPH+'/isaac_create_render_product').GetAttribute('inputs:enabled').Set(False)
    else:
        add_sensors(stage)
    movers = []
    if args.world:
        sys.path.insert(0, str(Path(__file__).parent))
        import street
        movers = street.build(stage, json.loads(Path(args.world).read_text()), box)
    base = stage.GetPrimAtPath('/World/Go2/Geometry/base')
    writer = annotator = chase = cesium_view = None
    if args.video or args.gui or args.preview:
        chase = UsdGeom.Camera.Define(stage, '/NicoChase')
        chase.CreateFocalLengthAttr().Set(16)
        chase.CreateClippingRangeAttr().Set(Gf.Vec2f(0.05, 1e6))
        chase_op = chase.MakeMatrixXform()
        if args.tiles:
            cesium_view = ChaseViewport(chase, window=args.gui)
        if args.gui:  # the window follows the robot; choose "Perspective" in it to look around freely
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = '/NicoChase'
    if args.video or args.preview:
        product = rep.create.render_product('/NicoChase', (960, 540))
        annotator = rep.AnnotatorRegistry.get_annotator('rgb')
        annotator.attach([product])
    if args.video:
        import subprocess
        writer = subprocess.Popen(
            ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', '960x540',
             '-r', str(args.fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', args.video],
            stdin=subprocess.PIPE)
    snapshot, last_snapshot = None, -1.0
    if args.snapshots:
        Path(args.snapshots).mkdir(parents=True, exist_ok=True)
        snapshot = rep.AnnotatorRegistry.get_annotator('rgb')
        snapshot.attach([rep.create.render_product(CAMERA, (1280, 720))])
    if cesium_view:
        # The plane of the scene stays as the floor of the physics, but it would hide the city.
        UsdGeom.Imageable(stage.GetPrimAtPath('/World/ground')).MakeInvisible()
        UsdLux.DomeLight(stage.GetPrimAtPath('/World/EnvironmentLight')).CreateIntensityAttr().Set(1700)
        eye, _ = chase_pose(np.array(list(map(float, args.chase.split(',')))), (x, y), yaw)
        chase_op.Set(eye)
        limit, settled, before = time.time()+90, 0, -1
        while time.time() < limit and settled < 5 and not (args.stop_file and os.path.exists(args.stop_file)):
            for _ in range(20):
                app.update()
                time.sleep(0.02)
            count = cesium_view.loaded()
            settled = settled+1 if count == before and count > 0 else 0
            before = count
        log('tiles ready', before, 'credits', cesium_view.credits())
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_time_codes_per_second(args.fps)
    timeline.set_target_framerate(args.fps)
    carb.settings.get_settings().set('/app/player/useFixedTimeStepping', True)
    # By default physics never advances more than 1/30 s per frame, so at 25 fps /clock ran at 0.75.
    carb.settings.get_settings().set('/persistent/simulation/minFrameRate', 10)
    # Temporal antialiasing leaves a lamp visible for a second or more after it goes out.
    carb.settings.get_settings().set('/rtx/post/aa/op', 2)  # FXAA
    timeline.commit()
    timeline.play()
    app.update()
    offset = np.array(list(map(float, args.chase.split(','))))
    begin, last_video, last_log, last_preview = time.time(), -1.0, 0.0, 0.0
    camera_yaw = yaw
    rows = []
    while app.is_running():
        app.update()
        now = timeline.get_current_time()
        for mover in movers:
            mover(now)
        cache = UsdGeom.XformCache()
        matrix = cache.GetLocalToWorldTransform(base)
        p = matrix.ExtractTranslation()
        forward = matrix.TransformDir(Gf.Vec3d(1, 0, 0))
        heading = math.atan2(forward[1], forward[0])
        rows.append((now, p[0], p[1], p[2], heading))
        if chase is not None:
            delta = math.atan2(math.sin(heading-camera_yaw), math.cos(heading-camera_yaw))
            camera_yaw += 0.03*delta
            chase_op.Set(chase_pose(offset, p, camera_yaw)[0])
            if args.preview and time.time()-last_preview > 0.4:
                last_preview = time.time()
                save_preview(annotator.get_data(), cesium_view)
            if writer is not None and now > last_video:
                frame = annotator.get_data()
                if frame is not None and frame.size == 960*540*4:
                    writer.stdin.write(frame.tobytes())
                    last_video = now
        if snapshot is not None and now-last_snapshot >= 0.5:
            frame = snapshot.get_data()
            if frame is not None and frame.size == 1280*720*4:
                from PIL import Image
                Image.fromarray(frame[:, :, :3]).save(f'{args.snapshots}/{now:06.2f}.png')
                last_snapshot = now
        if time.time()-last_log > 5:
            last_log = time.time()
            if cesium_view:
                log('tiles', cesium_view.loaded(), 'credits', cesium_view.credits())
            log(f't={now:.1f}s wall={last_log-begin:.0f}s pose=({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) yaw={heading:.2f}')
        if now >= args.seconds or (args.stop_file and os.path.exists(args.stop_file)):
            break
    if writer:
        writer.stdin.close()
        writer.wait()
    if args.trajectory:
        np.savez_compressed(args.trajectory, rows=np.array(rows))
    log('done', f'rtf={now/(time.time()-begin):.2f}')


try:
    main()
except Exception:
    import traceback
    traceback.print_exc()
finally:
    # Closing Isaac sometimes hangs for minutes, and everything is saved by now.
    sys.stdout.flush()
    os._exit(0)
