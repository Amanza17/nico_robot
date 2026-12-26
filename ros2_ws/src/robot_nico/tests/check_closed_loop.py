"""Closed-loop checks with the real Nav2, launch files, BTs and motion nodes.

The robot is a kinematic Go2 with a ray-cast LiDAR in a two-room map; the ring sends the
samples recorded from the real one. Camera observations are synthetic. No physics engine.

  ROS_DOMAIN_ID=60 python3 check_closed_loop.py estop|guided|crossing|crosswalk|search
Each scenario takes about a minute; run them in different domains to go in parallel.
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
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy, PointCloud2
from sensor_msgs_py import point_cloud2
from simple_hri_interfaces.srv import Speech
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

# So many nodes overflow the default UDP buffers (net.core.rmem_max) and lose discovery.
os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'SHM'

RES, SIZE = 0.05, 280  # 14 x 14 m, origin at (-2, -7)
ORIGIN = (-2.0, -7.0)
BUTTONS = {'a': (4, 9), 'b': (0,), 'c': (3, 8), 'd': (1,), 'circle': (6,), 'back': (7,)}


def build_map(rooms):
    grid = np.zeros((SIZE, SIZE), bool)  # [row y, column x]
    grid[:3] = grid[-3:] = True
    grid[:, :3] = grid[:, -3:] = True
    if rooms:  # wall at x = 4 with a 1.6 m doorway around y = -2
        column = int((4.0-ORIGIN[0])/RES)
        grid[:, column:column+3] = True
        low, high = (int((y-ORIGIN[1])/RES) for y in (-2.8, -1.2))
        grid[low:high, column:column+3] = False
    return grid


class World(Node):
    def __init__(self, rooms):
        super().__init__('closed_loop_world')
        self.grid = build_map(rooms)
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.turn_deadband = 0.0  # rad/s below which the legs do not turn the body
        self.command, self.command_time = Twist(), 0.0
        self.trace, self.said = [], []
        self.axes, self.pressed, self.ring_on = (0.0, 0.0), (), True
        self.samples = 0
        self.tf_delay = 0.0  # seconds that TF lags behind the sensors
        self.extra = np.empty((0, 2))  # obstacles missing from the map
        self.object = None
        self.owner = self.phase = ''
        self.last, self.stamp = time.monotonic(), self.get_clock().now()
        self.tf = TransformBroadcaster(self)
        self.joy = self.create_publisher(Joy, '/nico/ring/joy', 10)
        self.cloud = self.create_publisher(PointCloud2, '/go2/lidar/points', 10)
        self.detections = self.create_publisher(Detection3DArray, '/detections_3d', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Twist, '/cmd_vel', self.drive, 10)
        self.create_subscription(String, '/nico/motion/owner',
                                 lambda m: setattr(self, 'owner', m.data), latched)
        self.create_subscription(String, '/nico/crossing/phase',
                                 lambda m: setattr(self, 'phase', m.data), 10)
        self.create_service(Speech, '/tts_service', self.speak)
        self.nav_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.create_timer(0.02, self.step)
        self.create_timer(0.05, self.send_ring)
        self.create_timer(0.1, lambda: self.sense())  # another bench may replace it

    def drive(self, msg):
        self.command, self.command_time = msg, time.monotonic()

    def speak(self, request, response):
        self.said.append(request.text)
        response.success = True
        return response

    def occupied(self, x, y):
        col = ((x-ORIGIN[0])/RES).astype(int).clip(0, SIZE-1)
        row = ((y-ORIGIN[1])/RES).astype(int).clip(0, SIZE-1)
        hit = self.grid[row, col]
        for ox, oy in self.extra:
            hit |= np.hypot(x-ox, y-oy) < 0.15
        return hit

    def step(self):
        now = time.monotonic()
        dt, self.last = min(0.1, now-self.last), now
        fresh = now-self.command_time < 0.5  # watchdog of the Go2 driver
        v, w = (self.command.linear.x, self.command.angular.z) if fresh else (0.0, 0.0)
        if abs(w) < self.turn_deadband:
            w = 0.0
        self.v += max(-3.5*dt, min(2.5*dt, v-self.v))  # its acceleration limits
        self.w += max(-5.0*dt, min(5.0*dt, w-self.w))
        self.yaw += self.w*dt
        self.x += self.v*math.cos(self.yaw)*dt
        self.y += self.v*math.sin(self.yaw)*dt
        self.trace.append((now, self.x, self.y, self.yaw, self.v, self.w))
        self.stamp = self.get_clock().now()  # of this pose, for the LiDAR
        tf = TransformStamped()
        tf.header.stamp = (self.stamp-Duration(seconds=self.tf_delay)).to_msg()
        tf.header.frame_id, tf.child_frame_id = 'World', 'base'
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.translation.z = 0.32
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
        self.tf.sendTransform(tf)

    def send_ring(self):
        self.samples += 1
        if self.ring_on:
            self.joy.publish(Joy(axes=list(self.axes),
                                 buttons=[int(i in self.pressed) for i in range(12)]))

    def sense(self):
        angles = np.arange(0, 2*math.pi, math.radians(0.5))  # one per beam of cloud_to_scan
        distances = np.arange(0.1, 9.0, 0.04)
        hits = self.occupied(self.x + np.outer(np.cos(angles+self.yaw), distances),
                             self.y + np.outer(np.sin(angles+self.yaw), distances))
        found = hits.any(axis=1)
        reach = distances[hits.argmax(axis=1)][found]
        x, y = reach*np.cos(angles[found]), reach*np.sin(angles[found])
        header = Header(stamp=self.stamp.to_msg(), frame_id='base')
        # A real LiDAR always sees the floor; an empty cloud means a broken sensor.
        # It reaches as far as the first obstacle, as the ground filter of cloud_to_scan expects.
        limit = np.where(found, distances[hits.argmax(axis=1)], 9.0)
        rings = [(r, angles[limit > r]) for r in np.arange(1.0, 9.0, 0.5)]
        floor = np.vstack([np.stack((r*np.cos(a), r*np.sin(a), np.full_like(a, -0.32)), 1) for r, a in rings])
        self.cloud.publish(point_cloud2.create_cloud_xyz32(header, np.vstack(
            [floor]+[np.stack((x, y, np.full_like(x, z)), 1) for z in (0.0, 0.2, 0.4)])))
        if self.object is None:
            return
        array = Detection3DArray(header=header)
        dx, dy = self.object[0]-self.x, self.object[1]-self.y
        distance = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)-self.yaw
        ray = np.arange(0.0, distance-0.4, 0.05)
        clear = not self.occupied(self.x+ray*dx/distance, self.y+ray*dy/distance).any()
        # A chair seen only in front, within 6 m and without a wall in between.
        if clear and distance < 6 and math.cos(bearing) > math.cos(math.radians(45)):
            item = Detection3D(header=header)
            item.bbox.center.position.x = distance*math.cos(bearing)
            item.bbox.center.position.y = distance*math.sin(bearing)
            item.bbox.center.orientation.w = 1.0
            item.bbox.size.x = item.bbox.size.y = item.bbox.size.z = 0.5
            guess = ObjectHypothesisWithPose()
            guess.hypothesis.class_id, guess.hypothesis.score = 'chair', 0.5
            item.results.append(guess)
            array.detections.append(item)
        self.detections.publish(array)


class Bench:
    def __init__(self, directory, rooms=False, launch_arguments=()):
        self.directory = Path(directory)
        self.world = World(rooms)
        self.processes, self.logs = [], []
        image = np.where(self.world.grid[::-1], 0, 254).astype(np.uint8)
        (self.directory/'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % image.shape + image.tobytes())
        (self.directory/'map.yaml').write_text(
            f'image: map.pgm\nresolution: {RES}\norigin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        self.launch = self.run('nav2', 'ros2', 'launch', 'robot_nico', 'go2_isaac_nav2.launch.py',
                               'use_sim_time:=false', 'ring:=false',
                               f'map:={self.directory}/map.yaml', *launch_arguments)
        try:
            self.until(self.nav_ready, 50, 'Nav2 active')
        except BaseException:
            self.close()  # the caller has no object to close yet
            raise

    def run(self, name, *command):
        log = open(self.directory/f'{name}.log', 'w')
        self.logs.append(log)
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        self.processes.append(process)
        return process

    def tree(self, xml, **parameters):
        prefix = get_package_prefix('social_bt_nodes')
        arguments = [f'bt_xml:={xml}',
                     f'plugin_list:=["{prefix}/lib/libsocial_bt_nodes_plugin.so"]',
                     *(f'{k}:={v}' for k, v in parameters.items())]
        return self.run('bt', f'{prefix}/lib/social_bt_nodes/social_bt_nodes_main', '--ros-args',
                        *(x for a in arguments for x in ('-p', a)))

    def nav_ready(self):
        if not self.world.nav_state.service_is_ready():
            return False
        future = self.world.nav_state.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self.world, future, timeout_sec=1.0)
        return future.done() and future.result().current_state.id == 3

    def spin(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.world, timeout_sec=0.005)

    def until(self, condition, timeout, what):
        start = time.monotonic()
        while time.monotonic()-start < timeout:
            rclpy.spin_once(self.world, timeout_sec=0.005)
            if condition():
                return time.monotonic()-start
        world = self.world
        raise AssertionError(f'Timeout: {what}. Pose ({world.x:.2f}, {world.y:.2f}, {world.yaw:.2f}) '
                             f'owner={world.owner} phase={world.phase} said={world.said[-6:]}')

    def press(self, button):
        """A real press lasts a few samples, however busy this computer is."""
        for pressed in (BUTTONS[button], ()):
            self.world.pressed, sent = pressed, self.world.samples
            self.until(lambda: self.world.samples >= sent+3, 5, 'ring samples')

    def close(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in self.processes:
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
        for log in self.logs:
            log.close()


def navigate_tree(directory, x, y, yaw=0.0, crosswalk=False, timeout=60.0):
    path = Path(directory)/'go.xml'
    go, include = f'<NavigateTo x="{x}" y="{y}" yaw="{yaw}" frame_id="World" timeout="{timeout}"/>', ''
    if crosswalk:
        behaviors = Path(get_package_share_directory('robot_nico'))/'behaviors'
        include = f'<include path="{behaviors}/crosswalk_mode.xml"/>'
        go = f'<CrosswalkInterrupt>{go}<SubTree ID="CrosswalkMode" _autoremap="true"/></CrosswalkInterrupt>'
    path.write_text(f'<root BTCPP_format="4" main_tree_to_execute="Go">{include}'
                    f'<BehaviorTree ID="Go">{go}</BehaviorTree></root>')
    return path


def street(world, scene, start=3.0, length=6.0):
    """Publish what the perception would say of a road at x = start. scene: dict(signal, car)."""
    observation, vehicles, scan = (world.create_publisher(String, f'/nico/crossing/{name}', 10)
                                   for name in ('observation', 'vehicles', 'scan_state'))
    began = time.monotonic()

    def publish():
        now = time.monotonic()
        distance = start-world.x-0.4
        ahead = 0 < distance < 5 and abs(world.yaw) < 1.0
        observation.publish(String(data=json.dumps(dict(
            crosswalk_confirmed=ahead, crosswalk_distance=distance if ahead else None,
            crossing_length=length+max(0, distance), signal=scene['signal'], light_evidence=False,
            signal_distance=None, half_fov=1.4))))
        samples = [[now-(7-i)*0.15, start+2, 25-7*((now-began) % 3-(7-i)*0.15)] for i in range(8)]
        vehicles.publish(String(data=json.dumps(dict(traffic_light=False, tracks=[
            dict(id=1, kind='car', samples=samples, heights=[])] if scene['car'] else []))))
        scan.publish(String(data='complete' if world.phase == 'inspect' else ''))
    world.create_timer(0.1, publish)


def moving(world):
    return world.v > 0.15 or abs(world.w) > 0.3


def still(world):
    return abs(world.v) < 0.02 and abs(world.w) < 0.02


def check_estop(directory):
    bench = Bench(directory)
    try:
        world = bench.world
        tree = bench.tree(navigate_tree(directory, 5.0, 0.0))
        bench.until(lambda: world.v > 0.4, 15, 'walking')
        delays, distances = [], []
        for button in ('circle', 'back'):
            start_x = world.x
            begin = time.monotonic()
            world.pressed = BUTTONS[button]
            bench.until(lambda: still(world), 2, 'stop')
            delays.append(time.monotonic()-begin)
            distances.append(world.x-start_x)
            world.pressed = ()
            place = world.x
            bench.press(button)  # nervous second press
            bench.spin(1.5)
            assert abs(world.x-place) < 0.02 and world.owner == 'none', 'moved while stopped'
            bench.press('a')
            bench.until(lambda: world.v > 0.3, 8, 'resume after A')
        # Losing the ring must stop it, and reconnecting alone must not resume.
        world.ring_on = False
        bench.until(lambda: still(world), 3, 'stop without ring')
        world.ring_on = True
        bench.spin(1.5)
        assert still(world), 'resumed by itself'
        bench.press('a')
        bench.until(lambda: tree.poll() is not None, 40, 'arrival')
        assert math.hypot(world.x-5.0, world.y) < 0.6, (world.x, world.y)
        # C cancels a mission for good.
        tree = bench.tree(navigate_tree(directory, 0.0, 0.0))
        bench.until(lambda: moving(world), 15, 'second trip')
        bench.press('c')
        bench.until(lambda: tree.poll() is not None, 5, 'mission cancelled')
        bench.until(lambda: still(world), 5, 'stop after cancel')
        return dict(stop_seconds=[round(d, 2) for d in delays],
                    stop_metres=[round(d, 2) for d in distances])
    finally:
        bench.close()


def check_turn(directory):
    """A goal exactly behind: DWB alone hesitated between both sides and never turned."""
    bench = Bench(directory)
    try:
        world, times = bench.world, []
        world.turn_deadband = 0.15  # a controller that starts from the measured speed never gets past it
        for _ in range(5):
            world.x, world.y, world.yaw = 5.0, 0.0, 0.0
            bench.spin(1.5)
            tree = bench.tree(navigate_tree(directory, 0.0, 0.0))
            times.append(round(bench.until(lambda: math.cos(world.yaw) < -0.7, 8, 'half turn'), 1))
            bench.press('c')
            bench.until(lambda: tree.poll() is not None, 8, 'mission cancelled')
        # The final heading is the opposite one: the shim and DWB must not fight over it.
        world.x, world.y, world.yaw = 0.0, 0.0, 0.0
        bench.spin(1.5)
        tree, begin = bench.tree(navigate_tree(directory, 3.0, 0.0, math.pi)), time.monotonic()
        bench.until(lambda: tree.poll() is not None, 25, 'arrival facing back')
        assert math.cos(world.yaw) < -0.9, world.yaw
        return dict(seconds=times, facing_back_seconds=round(time.monotonic()-begin, 1))
    finally:
        bench.close()


def check_guided(directory):
    bench = Bench(directory)
    try:
        world = bench.world
        bench.spin(2.0)
        bench.press('b')
        assert world.owner == 'guided'
        bench.spin(1.0)
        assert still(world), 'moved without a direction'
        world.extra = np.array([[2.0, y] for y in (-0.2, 0.0, 0.2)])  # unknown box ahead
        world.axes = (0.0, 1.0)  # up
        start = world.x, world.y
        bench.until(lambda: world.x > 3.2, 25, 'forward around the box')
        path = [(x, y) for _, x, y, *_ in world.trace]
        clearance = min(math.hypot(x-ox, y-oy) for x, y in path for ox, oy in world.extra)
        world.axes = (0.0, 0.0)
        begin, place = time.monotonic(), (world.x, world.y)
        bench.until(lambda: still(world), 2, 'release stops')
        release = time.monotonic()-begin
        drift = math.dist(place, (world.x, world.y))
        bench.spin(1.0)
        yaw, place = world.yaw, (world.x, world.y)
        world.axes = (1.0, 0.0)  # left, held
        bench.until(lambda: math.dist(place, (world.x, world.y)) > 1.2, 20, 'walk left')
        turned = math.atan2(math.sin(world.yaw-yaw), math.cos(world.yaw-yaw))
        course = math.atan2(world.y-place[1], world.x-place[0])
        off = abs(math.atan2(math.sin(course-yaw-math.pi/2), math.cos(course-yaw-math.pi/2)))
        assert off < 0.8, f'left was not left: {math.degrees(off):.0f} deg off'
        world.axes = (0.0, 0.0)
        bench.spin(1.0)
        yaw, place = world.yaw, (world.x, world.y)
        world.axes = (0.0, -1.0)  # down: turn around
        bench.until(lambda: math.dist(place, (world.x, world.y)) > 1.0, 25, 'turn around')
        course = math.atan2(world.y-place[1], world.x-place[0])
        assert math.cos(course-yaw) < -0.6, 'down did not go back'
        world.axes = (0.0, 0.0)
        bench.spin(0.6)
        assert not world.occupied(*(np.array([p[i] for p in path]) for i in (0, 1))).any()
        return dict(start=start, clearance=round(clearance, 2), release_seconds=round(release, 2),
                    release_metres=round(drift, 2), left_turn_deg=round(math.degrees(turned)))
    finally:
        bench.close()


def check_sudden(directory):
    """Guided, somebody steps in 1.6 m ahead while walking: it must slow down and go round."""
    bench = Bench(directory)
    try:
        world = bench.world
        bench.spin(2.0)
        bench.press('b')
        world.axes = (0.0, 1.0)
        bench.until(lambda: world.v > 0.37, 15, 'walking')
        bench.spin(0.7)
        ahead = world.x+1.6
        world.extra = np.array([[ahead, world.y+d] for d in (-0.2, 0.0, 0.2)])
        begin, count = time.monotonic(), len(world.trace)
        bench.until(lambda: world.x > ahead+0.8, 25, 'past the obstacle')
        path = [s for s in world.trace if s[0] >= begin]
        turned = next(t for t, x, y, yaw, *_ in path if abs(math.sin(yaw)) > 0.15)
        clearance = min(math.hypot(x-ox, y-oy) for _, x, y, *_ in path for ox, oy in world.extra)
        near = [s[4] for s in path if s[1] < ahead]
        world.axes = (0.0, 0.0)
        assert min(near) < 0.25, 'did not slow down'
        assert not world.occupied(*(np.array([p[i] for p in path]) for i in (1, 2))).any()
        assert clearance > 0.3, clearance
        return dict(redirect_seconds=round(turned-begin, 2), slowest=round(min(near), 2), clearance=round(clearance, 2),
                    total=round(time.monotonic()-begin, 1), said=world.said[1:])
    finally:
        bench.close()


def check_crosswalk(directory):
    """The same, with the decisions taken by the crosswalk tree instead of the supervisor."""
    return check_crossing(directory, with_tree=True)


def check_crossing(directory, with_tree=False):
    """Mission across a road at x = 3..9: red + cars first, then green and confirmation."""
    # Observations are injected, so only the supervisor is started besides the gate.
    bench = Bench(directory)
    try:
        world = bench.world
        bench.run('supervisor', 'ros2', 'run', 'robot_nico', 'crossing_supervisor.py',
                  '--ros-args', '-p', 'crossing_speed:=0.6', '-p', 'learn_green:=false')
        scene = dict(signal='red', car=True)
        street(world, scene)
        bench.until(lambda: world.phase == 'clear', 10, 'supervisor ready')
        deciders = []
        world.create_subscription(String, '/nico/crossing/status',
                                  lambda m: deciders.append(json.loads(m.data)['decider']), 10)
        tree = bench.tree(navigate_tree(directory, 10.5, 0.0, crosswalk=with_tree))
        bench.until(lambda: world.phase == 'waiting', 25, 'stop at the kerb')
        bench.until(lambda: still(world), 3, 'standing')
        kerb = world.x
        assert kerb < 2.7, f'stopped on the road: {kerb}'
        for _ in range(3):  # insisting must not start it
            bench.press('a')
            bench.spin(0.6)
        assert abs(world.x-kerb) < 0.05 and world.phase == 'waiting', world.phase
        scene['signal'] = 'green'
        bench.spin(1.5)
        assert world.phase == 'waiting', 'green alone must not be enough with a car coming'
        scene['signal'] = 'red'
        scene['car'] = False
        bench.spin(4.0)
        assert world.phase == 'waiting'
        scene['signal'] = 'green'
        bench.until(lambda: world.phase == 'ready', 5, 'ready on fresh green')
        bench.spin(2.0)
        assert abs(world.x-kerb) < 0.05, 'crossed without confirmation'
        assert deciders[-1] == ('tree' if with_tree else 'supervisor'), deciders[-1]
        scene['signal'] = 'red'  # the offer must be withdrawn, and made again later
        bench.until(lambda: world.phase == 'waiting', 1, 'offer withdrawn')
        bench.press('a')
        bench.spin(1.0)
        scene['signal'] = 'green'
        bench.until(lambda: world.phase == 'ready', 5, 'second offer')
        bench.spin(1.0)
        assert abs(world.x-kerb) < 0.05 and world.phase == 'ready', 'an old press must not count'
        bench.press('a')
        bench.until(lambda: world.x > 5.0, 20, 'crossing')
        scene['signal'], scene['car'] = 'red', True
        lowest = []
        middle = time.monotonic()
        bench.until(lambda: lowest.append(world.v) or world.x > 9.3, 25, 'reach the other side')
        assert min(lowest) > 0.05, 'stopped in the middle of the road'
        bench.until(lambda: world.phase == 'clear', 5, 'crossing finished')
        bench.until(lambda: tree.poll() is not None, 25, 'original destination')
        return dict(kerb_x=round(kerb, 2), road_starts_x=3.0,
                    second_half_seconds=round(time.monotonic()-middle, 1),
                    final=(round(world.x, 2), round(world.y, 2)), said=world.said)
    finally:
        bench.close()


def check_search(directory):
    """The chair is in the other room, out of sight from the start."""
    bench = Bench(directory, rooms=True)
    try:
        world = bench.world
        world.object = (8.0, 2.0)
        world.tf_delay = 0.12  # over a detection period: the newest one never has its transform
        xml = Path(get_package_share_directory('robot_nico'))/'behaviors/debug_object_navigation.xml'
        begin = time.monotonic()
        tree = bench.tree(xml, target_object='una silla')
        bench.until(lambda: tree.poll() is not None, 200, 'object reached')
        distance = math.hypot(world.x-8.0, world.y-2.0)
        facing = math.cos(math.atan2(2.0-world.y, 8.0-world.x)-world.yaw)
        assert 'Hemos llegado. Lo tienes delante.' in world.said, world.said
        assert 0.6 < distance < 1.9 and facing > 0.7, (distance, facing)
        return dict(seconds=round(time.monotonic()-begin), distance=round(distance, 2),
                    facing_error_deg=round(math.degrees(math.acos(min(1, facing)))), said=world.said)
    finally:
        bench.close()


def main():
    scenario = sys.argv[1]
    rclpy.init()
    keep = os.environ.get('KEEP_LOGS')
    with tempfile.TemporaryDirectory(prefix=f'nico_{scenario}_') as directory:
        try:
            result = globals()[f'check_{scenario}'](directory)
            print(f'{scenario}: PASS {json.dumps(result, ensure_ascii=False)}')
        finally:
            if keep:
                subprocess.run(['cp', '-r', directory, keep])
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
