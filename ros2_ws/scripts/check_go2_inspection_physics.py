"""Isolated Isaac Lab check of the inspection stance on a physical Go2 asset.

Run with the Isaac Sim Python environment, --headless --device cpu.
No ROS or user scene is started. Reports measured body height/pitch and fails
if it falls or the commanded upward camera tilt is not achieved.
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser()
parser.add_argument('--kinematics', required=True)
parser.add_argument('--report', default='/tmp/nico_inspection_physics.json')
parser.add_argument('--full-scan', action='store_true')
parser.add_argument('--capture-directory', default='')
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
Path(args.report).write_text(json.dumps(dict(passed=False, status='starting',
                                            quaternion_order='xyzw')))
app = AppLauncher(args)

import torch
import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab_assets import UNITREE_GO2_CFG


def main():
    spec = importlib.util.spec_from_file_location('nico_kinematics', args.kinematics)
    ik = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = ik
    spec.loader.exec_module(ik)
    geometry = ik.GaitGeometry()
    sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(
        dt=0.005, device=args.device, use_fabric=not bool(args.capture_directory)))
    ground = sim_utils.GroundPlaneCfg()
    ground.func('/World/Ground', ground)
    config = UNITREE_GO2_CFG.copy()
    config.prim_path = '/World/Go2'
    robot = Articulation(config)
    camera = None
    if args.capture_directory:
        from isaaclab.sensors import Camera, CameraCfg
        from isaaclab_physx.renderers import IsaacRtxRendererCfg
        camera = Camera(CameraCfg(
            prim_path='/World/Go2/base/InspectionCamera',
            width=640, height=480, data_types=['rgb'], update_period=0.,
            update_latest_camera_pose=True,
            offset=CameraCfg.OffsetCfg(pos=(0.4, 0., 0.2), convention='world'),
            renderer_cfg=IsaacRtxRendererCfg(),
            spawn=sim_utils.PinholeCameraCfg(focal_length=1.5,
                horizontal_aperture=20.955, clipping_range=(0.05, 100.))))
        light = sim_utils.DomeLightCfg(intensity=2000.)
        light.func('/World/Light', light)
        # Coloured landmarks exercise rendered camera coverage, not detector accuracy.
        for i, colour in enumerate(((1., 0., 0.), (0., 1., 0.))):
            marker = sim_utils.CuboidCfg(size=(0.3, 0.3, 0.7),
                visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=colour))
            marker.func(f'/World/Landmark{i}', marker, translation=(3., (i*2-1)*1.0, 1.5))
        Path(args.capture_directory).mkdir(parents=True, exist_ok=True)
    sim.reset()
    names = [f'{leg}_{joint}_joint' for leg in ik.LEG_ORDER for joint in ('hip', 'thigh', 'calf')]
    ids, _ = robot.find_joints(names, preserve_order=True)
    ids = torch.tensor(ids, device=sim.device)
    report = []
    pitch_command = 0.0
    controller = ik.InspectionAttitude()
    scan_node = driver = None
    simulated_time = [100.]
    if args.full_scan:
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from types import SimpleNamespace
        rclpy.init(args=[])
        sys.path.insert(0, str(Path(__file__).parents[1] / 'src/robot_nico/scripts'))
        sys.path.insert(0, str(Path(args.kinematics).parents[1]))
        import crossing_scan
        import go2_cmdvel_controller.controller as driver_module
        driver_module.time = SimpleNamespace(monotonic=lambda: simulated_time[0])
        scan_node = crossing_scan.CrossingScan()
        scan_node.seconds = lambda: simulated_time[0]
        driver = driver_module.Go2CmdVelController()
        # Direct message delivery keeps this test isolated from any robot ROS graph.
        scan_node.velocity = SimpleNamespace(publish=driver.on_cmd_vel)
        scan_node.posture = SimpleNamespace(publish=driver.on_posture)
        scan_node.attitude = SimpleNamespace(publish=driver.on_attitude)
        scan_node.body_yaw = SimpleNamespace(publish=driver.on_body_yaw)
        commands = []
        driver.publisher = SimpleNamespace(publish=lambda msg: commands.append(msg.position))

        def measured_transform(*unused):
            msg = TransformStamped()
            msg.header.stamp = scan_node.get_clock().now().to_msg()
            x, y, z, w = robot.data.root_quat_w.torch[0].tolist()
            msg.transform.rotation.w, msg.transform.rotation.x = w, x
            msg.transform.rotation.y, msg.transform.rotation.z = y, z
            return msg

        scan_node.tf = SimpleNamespace(lookup_transform=measured_transform)
        scan_node.state(String(data='inspect'))
    for step in range(8000 if args.full_scan else 2400):
        # Settle, raise the camera, then return to neutral.
        desired = -0.03 if 800 <= step < 1600 else 0.0
        pitch_command += ik.clamp(desired-pitch_command, -0.0005, 0.0005)
        q = robot.data.root_quat_w.torch[0].tolist()
        x, y, z, w = q
        measured_pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
        measured_roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        correction = controller.update([0., pitch_command], [measured_roll, measured_pitch], True, 0.005)
        joints = ik.stance_joint_positions(*correction, geometry)
        if args.full_scan:
            simulated_time[0] = 100+step*0.005
            if step % 10 == 0:
                scan_node.tick()
            driver.update()
            joints = commands[-1]
        target = robot.data.default_joint_pos.torch.clone()
        target[:, ids] = torch.tensor(joints, device=sim.device)
        robot.set_joint_position_target_index(target=target)
        robot.write_data_to_sim()
        sim.step(render=False)
        robot.update(0.005)
        if camera is not None and step % 100 == 0:
            import cv2
            for _ in range(3):
                sim.render()
            camera.update(0.005, force_recompute=True)
            rgb = camera.data.output['rgb'].torch[0, :, :, :3].cpu().numpy()
            cv2.imwrite(str(Path(args.capture_directory)/f'frame_{step:05}.png'), rgb[:, :, ::-1])
            metadata = dict(k=camera.data.intrinsic_matrices.torch[0].tolist(),
                            position=camera.data.pos_w.torch[0].tolist(),
                            quaternion_xyzw=camera.data.quat_w_ros.torch[0].tolist())
            (Path(args.capture_directory)/f'frame_{step:05}.json').write_text(json.dumps(metadata))
        if step % 100 == 0:
            position = robot.data.root_pos_w.torch[0].tolist()
            q = robot.data.root_quat_w.torch[0].tolist()
            x, y, z, w = q
            pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
            roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
            report.append(dict(step=step, position=position, pitch=pitch, roll=roll,
                               command=pitch_command,
                               yaw=math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)),
                               yaw_correction=driver.yaw_correction if driver else None,
                               scan_step=scan_node.step if scan_node else None))
            if position[2] < 0.18 or abs(roll) > 0.35 or abs(pitch) > 0.35:
                Path(args.report).write_text(json.dumps(dict(passed=False, samples=report,
                    failure='lost_stability'), indent=2))
                raise RuntimeError(f'Inspection stance lost stability: {report[-1]}')
        if args.full_scan and (scan_node.failed or scan_node.step == 4):
            break
    raised = [r['pitch'] for r in report if 1200 <= r['step'] < 1600]
    observed = sum(raised)/len(raised) if raised else None
    final_pitch = report[-1]['pitch']
    result = dict(samples=report, measured_upward_pitch=observed,
                  final_pitch=final_pitch,
                  quaternion_order='xyzw', status='finished',
                  passed=observed is not None and abs(observed+0.03) < 0.015 and abs(final_pitch) < 0.015)
    if args.full_scan:
        result['passed'] = scan_node.step == 4 and not scan_node.failed
        result['scan_step'] = scan_node.step
        result['scan_failed'] = scan_node.failed
        scan_node.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()
    Path(args.report).write_text(json.dumps(result, indent=2))
    assert result['passed'], f'Camera did not tilt upwards: measured pitch {observed}'
    print(json.dumps(dict(physics_check='passed', measured_pitch=observed)))


try:
    main()
finally:
    app.app.close()
