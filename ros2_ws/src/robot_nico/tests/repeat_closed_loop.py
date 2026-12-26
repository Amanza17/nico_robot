"""Repeats the closed-loop scenarios with random positions, obstacles and faults.

  ROS_DOMAIN_ID=60 python3 repeat_closed_loop.py estop|guided|crossing|search|faults OUTPUT.json [trials] [seed]
One Nav2 serves all the trials of a run. A failed trial is recorded, never repeated.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import String

from check_closed_loop import BUTTONS, Bench, World, navigate_tree, still


def place(bench, x, y, yaw=0.0):
    """Move the robot to a new start with clean costmaps."""
    world = bench.world
    world.x, world.y, world.yaw, world.v, world.w = x, y, yaw, 0.0, 0.0
    world.axes, world.pressed, world.trace = (0.0, 0.0), (), world.trace[-5:]
    bench.spin(1.0)
    for name in ('global', 'local'):
        client = world.__dict__.setdefault(f'clear_{name}', world.create_client(
            ClearEntireCostmap, f'/{name}_costmap/clear_entirely_{name}_costmap'))
        future = client.call_async(ClearEntireCostmap.Request())
        rclpy.spin_until_future_complete(world, future, timeout_sec=3.0)
    bench.spin(1.0)


def end_mission(bench, tree):
    if tree.poll() is None:
        bench.press('c')
        try:
            bench.until(lambda: tree.poll() is not None, 6, 'mission cancelled')
        except AssertionError:
            os.killpg(tree.pid, signal.SIGKILL)
    bench.until(lambda: still(bench.world), 5, 'standing')


def braking(bench, action, limit=4.0):
    """Do something while walking and measure seconds and metres until standing still."""
    world = bench.world
    speed, start, begin = world.v, (world.x, world.y), time.monotonic()
    action()
    bench.until(lambda: still(world), limit, 'stop')
    return dict(speed=speed, seconds=time.monotonic()-begin,
                metres=math.dist(start, (world.x, world.y)))


def estop(bench, rng, directory):
    world = bench.world
    side = rng.choice([-1, 1])
    y = rng.uniform(-4, 4)
    place(bench, 5.0-5.0*side, y, 0.0 if side > 0 else math.pi)
    tree = bench.tree(navigate_tree(directory, 5.0+4.5*side, rng.uniform(-4, 4)))
    try:
        bench.until(lambda: world.v > 0.3, 20, 'walking')
        bench.spin(rng.uniform(0.0, 3.0))
        bench.until(lambda: world.v > 0.3, 10, 'walking')
        button = str(rng.choice(['circle', 'back']))
        result = braking(bench, lambda: setattr(world, 'pressed', BUTTONS[button]))
        world.pressed = ()
        x = world.x
        bench.spin(1.5)
        result.update(button=button, held=bool(abs(world.x-x) < 0.02))
        begin = time.monotonic()
        bench.press('a')
        bench.until(lambda: world.v > 0.2 or abs(world.w) > 0.3, 8, 'resume')
        return result | dict(resume=time.monotonic()-begin)
    finally:
        world.pressed = ()
        end_mission(bench, tree)


def guided(bench, rng, directory):
    world = bench.world
    world.extra = np.empty((0, 2))
    place(bench, 0.0, rng.uniform(-3, 3))
    # One to three unknown obstacles across the way, each 0.3-0.7 m wide.
    boxes = []
    for _ in range(rng.integers(1, 4)):
        cx, cy, half = rng.uniform(1.6, 5.0), world.y+rng.uniform(-0.6, 0.6), rng.uniform(0.0, 0.2)
        boxes += [(cx, cy+d) for d in np.linspace(-half, half, 3)]
    world.extra = np.array(boxes)
    if world.owner != 'guided':
        bench.press('b')
    start = time.monotonic()
    first = len(world.trace)
    world.axes = (0.0, 1.0)
    try:
        bench.until(lambda: world.x > 6.0, 45, 'past the obstacles')
        passed = True
    except AssertionError:
        passed = False
    seconds = time.monotonic()-start
    path = np.array(world.trace[first:])[:, 1:3]
    clearance = min(np.hypot(*(path-box).T).min() for box in world.extra)-0.15
    release = braking(bench, lambda: setattr(world, 'axes', (0.0, 0.0)))
    return dict(passed=passed, time=seconds, obstacles=len(boxes)//3, clearance=float(clearance), **release)


def crossing(bench, rng, directory):
    world = bench.world
    road, width, y = rng.uniform(2.5, 4.0), rng.uniform(4.0, 6.0), rng.uniform(-3, 3)
    light = bool(rng.random() < 0.5)
    # The robot arrives at any moment of a cycle: 20 s red, 18 s green and 6 s blinking.
    phase, cars = rng.uniform(0, 44), rng.uniform(2, 10)
    scene = dict(signal='red' if light else 'unknown', raw='unknown')
    place(bench, 0.0, y)
    supervisor = bench.run('supervisor', 'ros2', 'run', 'robot_nico', 'crossing_supervisor.py',
                           '--ros-args', '-p', 'sensor_reach:=400.0')
    pubs = [world.create_publisher(String, f'/nico/crossing/{t}', 10)
            for t in ('observation', 'vehicles', 'scan_state')]
    arrived = [None]

    def publish():
        now = time.monotonic()
        distance = road-world.x-0.4
        ahead = 0 < distance < 5 and abs(world.yaw) < 1.0
        if world.phase == 'waiting' and arrived[0] is None:
            arrived[0] = now
        waited = now-arrived[0] if arrived[0] else 0.0
        if light:
            t = (now+phase) % 44
            scene['blinking'] = t >= 38
            scene['signal'] = 'red' if t < 20 else 'green'
            scene['raw'] = 'unknown' if t >= 38 and now % 1.0 < 0.5 else scene['signal']
        car = scene['car'] = waited < cars
        pubs[0].publish(String(data=json.dumps(dict(
            crosswalk_confirmed=ahead, crosswalk_distance=distance if ahead else None,
            crossing_length=width+max(0, distance), signal=scene['signal'], raw_signal=scene['raw'], light_evidence=light,
            signal_distance=None, half_fov=1.4))))
        samples = [[now-(7-i)*0.15, 5.0, 25-7*(now % 3-(7-i)*0.15)] for i in range(8)]
        pubs[1].publish(String(data=json.dumps(dict(traffic_light=light, tracks=[
            dict(id=1, kind='car', samples=samples, heights=[])] if car else []))))
        pubs[2].publish(String(data='complete' if world.phase == 'inspect' else ''))
    timer = world.create_timer(0.1, publish)
    tree = None
    try:
        bench.until(lambda: world.phase == 'clear', 10, 'supervisor ready')
        tree = bench.tree(navigate_tree(directory, 11.0, y, crosswalk=True))
        bench.until(lambda: world.phase == 'waiting', 30, 'stop at the kerb')
        bench.until(lambda: still(world), 3, 'standing')
        margin = road-world.x-0.4
        kerb = world.x
        while world.phase != 'ready':  # an impatient person keeps pressing A
            bench.press('a')
            bench.until(lambda: True, 1, '')
            if scene.get('car') is False and scene['signal'] != 'red' and not scene.get('blinking'):
                scene.setdefault('possible', time.monotonic()-arrived[0])
            if time.monotonic()-arrived[0] > 75:
                raise AssertionError(f'never ready: {world.said[-3:]}')
        waited = time.monotonic()-arrived[0]
        early = abs(world.x-kerb) > 0.05 or scene['car'] or scene['signal'] == 'red' or bool(scene.get('blinking'))
        needed = scene.get('possible', waited)
        bench.spin(1.0)
        begin = time.monotonic()
        bench.press('a')
        slowest = []
        def insist():  # if the light blinks before the first metre it goes back to waiting
            if world.phase == 'ready' and time.monotonic()-pressed[0] > 1.5:
                pressed[0] = time.monotonic()
                retries.append(world.x)
                bench.world.pressed = BUTTONS['a']
            elif time.monotonic()-pressed[0] > 0.3:
                bench.world.pressed = ()
        pressed, retries = [time.monotonic()], []
        bench.until(lambda: insist() or (world.x > road and slowest.append(world.v)) or world.x > road+width,
                    80, 'other side')
        crossed = time.monotonic()-begin
        return dict(light=light, retries=len(retries), road=road, width=width, margin=margin, waited=waited, needed=needed,
                    early=bool(early), crossing_time=crossed, slowest=min(slowest))
    finally:
        if tree is not None:
            end_mission(bench, tree)
        world.destroy_timer(timer)
        os.killpg(supervisor.pid, signal.SIGINT)
        supervisor.wait(timeout=8)
        world.phase = ''
        for p in pubs:
            world.destroy_publisher(p)


def search(bench, rng, directory):
    world = bench.world
    world.object = None
    place(bench, rng.uniform(-0.5, 2.5), rng.uniform(-5, 5), rng.uniform(-math.pi, math.pi))
    target = (rng.uniform(5.5, 10.5), rng.uniform(-5.5, 5.5))
    world.object, world.said = target, []
    xml = Path(get_package_share_directory('robot_nico'))/'behaviors/debug_object_navigation.xml'
    begin, first = time.monotonic(), len(world.trace)
    tree = bench.tree(xml, target_object='una silla')
    try:
        bench.until(lambda: tree.poll() is not None, 240, 'object reached')
    finally:
        end_mission(bench, tree)  # a mission left running would compete with the next one
    path = np.array(world.trace[first:])[:, 1:3]
    dx, dy = target[0]-world.x, target[1]-world.y
    return dict(found='Hemos llegado. Lo tienes delante.' in world.said, time=time.monotonic()-begin,
                walked=float(np.hypot(*np.diff(path, axis=0).T).sum()), distance=math.hypot(dx, dy),
                facing=math.degrees(abs(math.atan2(math.sin(math.atan2(dy, dx)-world.yaw),
                                                   math.cos(math.atan2(dy, dx)-world.yaw)))),
                viewpoints=sum('otro sitio' in t for t in world.said), target=target)


FAULTS = tuple(os.environ['NICO_FAULTS'].split(',')) if 'NICO_FAULTS' in os.environ else (
    'anillo', 'lidar', 'camara', 'nav2', 'motion_gate')


def pids(text):
    found = subprocess.run(['pgrep', '-f', text], capture_output=True, text=True).stdout.split()
    domain = f'ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}'.encode()
    mine = []
    for pid in map(int, found):
        try:  # other runs may be going on in other domains
            if domain in Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):
                mine.append(pid)
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            pass
    return mine


def faults(bench, rng, directory):
    """Break one part while walking. SIGSTOP freezes a node, which is worse than a clean exit."""
    world = bench.world
    if 'gate' not in bench.__dict__:
        for pid in pids('lib/robot_nico/motion_gate.py'):
            os.kill(pid, signal.SIGINT)
        bench.spin(1.0)
        ring = Path(get_package_share_directory('robot_nico'))/'config/ring_joystick.yaml'
        bench.gate = bench.run('gate', 'ros2', 'run', 'robot_nico', 'motion_gate.py', '--ros-args',
                               '-p', f'ring_config:={ring}', '-p', 'require_crossing:=true',
                               '-p', 'require_ring:=true')
        bench.run('supervisor', 'ros2', 'run', 'robot_nico', 'crossing_supervisor.py')
        observation = world.create_publisher(String, '/nico/crossing/observation', 10)
        vehicles = world.create_publisher(String, '/nico/crossing/vehicles', 10)
        world.camera_on, world.lidar_on, sense = True, True, world.cloud.publish
        world.cloud.publish = lambda m: sense(m) if world.lidar_on else None

        def publish():
            if world.camera_on:
                observation.publish(String(data=json.dumps(dict(
                    crosswalk_confirmed=False, crosswalk_distance=None, crossing_length=0.0,
                    signal='unknown', light_evidence=False, signal_distance=None, half_fov=1.4))))
                vehicles.publish(String(data=json.dumps(dict(traffic_light=False, tracks=[]))))
        world.create_timer(0.1, publish)
        bench.until(lambda: world.phase == 'clear', 10, 'supervisor ready')
        bench.trial = 0
    fault = FAULTS[bench.trial % len(FAULTS)]
    bench.trial += 1
    y = rng.uniform(-4, 4)
    place(bench, 0.0, y)
    if world.owner == 'none':
        bench.press('a')
    tree = bench.tree(navigate_tree(directory, 10.5, y))
    frozen = []

    def freeze(text):
        frozen.extend(pids(text))
        assert frozen, f'{text} not running'
        for pid in frozen:
            os.kill(pid, signal.SIGSTOP)
    action = dict(anillo=lambda: setattr(world, 'ring_on', False),
                  lidar=lambda: setattr(world, 'lidar_on', False),
                  camara=lambda: setattr(world, 'camera_on', False),
                  nav2=lambda: freeze('nav2_controller/controller_server'),
                  motion_gate=lambda: freeze('lib/robot_nico/motion_gate.py'))[fault]
    try:
        bench.until(lambda: world.v > 0.35, 20, 'walking')
        bench.spin(rng.uniform(0.3, 2.5))
        return dict(fault=fault, **braking(bench, action, 6.0))
    finally:
        for pid in frozen:
            os.kill(pid, signal.SIGCONT)
        world.ring_on = world.lidar_on = world.camera_on = True
        bench.spin(1.0)
        end_mission(bench, tree)


def main():
    name, output = sys.argv[1:3]
    trials = int(sys.argv[3]) if len(sys.argv) > 3 else 10
    seed = int(sys.argv[4]) if len(sys.argv) > 4 else 0
    rng = np.random.default_rng(seed)
    rclpy.init()
    rows = []
    with tempfile.TemporaryDirectory() as directory:
        bench = Bench(directory, rooms=name == 'search')
        try:
            for k in range(trials):
                try:
                    row = globals()[name](bench, rng, directory)
                    row['ok'] = True
                except (AssertionError, subprocess.TimeoutExpired) as error:
                    row = dict(ok=False, error=str(error)[:300])
                rows.append(row)
                print(k, {a: round(b, 2) if isinstance(b, float) else b for a, b in row.items()}, flush=True)
                json.dump(rows, open(output, 'w'), indent=1, default=float)
        finally:
            bench.close()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
