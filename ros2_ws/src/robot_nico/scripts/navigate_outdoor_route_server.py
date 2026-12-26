#!/usr/bin/env python3
"""Generate one numbered costmap per route point through /generate_costmap."""
import ctypes
import json
import math
from pathlib import Path
import shutil
import threading
import time
import re
import wave

import rclpy
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float32, Empty, String
from geometry_msgs.msg import Point, Twist
from nav2_msgs.action import DriveOnHeading, NavigateToPose, Spin
from simple_hri_interfaces.srv import Speech
from std_srvs.srv import SetBool
from nav2_msgs.srv import LoadMap, ClearEntireCostmap
from lifecycle_msgs.srv import GetState
from robot_localization.srv import FromLL
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformException, TransformListener
import numpy as np
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
import yaml

from blocked_pavement import (BEYOND, HIGHEST_KERB, back_to_axis, blockage, close_off, course_at, gap_axis,
                              gap_sides, heading_at, in_a_gap, kerb_height, line_up, moved, place, roomiest, straight_through, strip, way_round, way_up)
from crossing_multiview import rotation_matrix
from map_creator_interfaces.action import GenerateCostmap
from motion_core import stopwatch
from outdoor_grid import FRAME, both_ways, grid_map, open_road
from walk_route import CROSSING, ROADWAY, Ground, NoWalkway, far_from_traffic, plan as plan_on_foot
from outdoor_navigation_interfaces.action import NavigateOutdoorRoute
from pyproj import Transformer

EARTH_RADIUS_M = 6371008.8
CUT_PATIENCE = 8.0  # seconds: people standing on the pavement normally move
APPROACH_LIMIT = 12.0  # seconds without advancing: this is as near as it can get, or it does not manage to pass
FACING = math.radians(20)  # a crossing is begun looking at the other side, not further from it than this
BEHIND = math.radians(110)  # with the way further than this from where it looks at, it turns first
SHORT = 40.0  # metres from the nearest pavement to where a trip may end, if nothing leads to that pavement
TIGHT = 0.15  # metres more at each side, where it did not manage to pass: gaps under 70 cm do not count there
JAM_LIMIT = 6.0  # seconds without advancing nor room to turn: it is jammed
BACK_UP = 1.2  # metres that it goes back then
ANSWER_LIMIT = 25.0  # seconds that it waits for the permission to do it
STILL_LIMIT = 10.0  # seconds without advancing there: nobody waits on the road
ROAD_LIMIT = 45.0  # seconds on the road going round something, before going back
ROAD_PATIENCE = 3.0  # the same standing on the road, going round something
CROSSING_PATIENCE = 45.0  # the same on a crossing, where a queue of cars may stop
CUT_NEAR = 2.5  # metres: what is there, and the kerb, are only judged from near
MOST_CUTS = 8  # in one trip
WHOLE_BODY = -0.35  # metres into the road: from here on all of Nico is on the pavement


def door_of(route):
    """GetRoute also sends where the address is, to finish on its side of the street."""
    text = route.strip()
    door = json.loads(text).get('door') if text.startswith('{') else None
    return tuple(map(float, door)) if door else None


def parse_route_points(route):
    text = route.strip()
    if text.startswith('{'):
        text = json.dumps(json.loads(text)['points'])
    if text.startswith('['):
        values = json.loads(text)
    else:
        values = [part.strip().split(',') for part in text.split(';')]
    if not isinstance(values, list) or len(values) < 2:
        raise ValueError('Route needs at least two [longitude, latitude] points')
    points = []
    for value in values:
        if not isinstance(value, (list, tuple)) or len(value) != 2:
            raise ValueError('Each point must contain longitude and latitude')
        lon, lat = map(float, value)
        if not math.isfinite(lon) or not math.isfinite(lat):
            raise ValueError('Coordinates must be finite')
        if not -180 <= lon <= 180 or not -80 < lat < 84:
            raise ValueError('Coordinates outside the map generator coverage')
        points.append((lon, lat))
    return points


def distance_m(a, b):
    lon1, lat1 = map(math.radians, a)
    lon2, lat2 = map(math.radians, b)
    h = (math.sin((lat2 - lat1) / 2) ** 2 +
         math.cos(lat1) * math.cos(lat2) * math.sin((lon2 - lon1) / 2) ** 2)
    return 2 * EARTH_RADIUS_M * math.asin(math.sqrt(min(1.0, max(0.0, h))))


# Around the points that a map covers, besides the 20 m of the generator. Less ground lets the cells be small.
MAP_MARGIN_M = 1.0


def plan_maps(points, least=1.0):
    distances = [distance_m(a, b) for a, b in zip(points, points[1:])]
    mean = sum(distances) / len(distances)
    if mean <= 0:
        raise ValueError('Route points must not all be identical')
    plans = []
    for index, (lon, lat) in enumerate(points):
        next_distances = [distance_m(points[index], p) for p in points[index + 1:index + 3]]
        # Cover both future vertices, including bends where i+1 is farther than i+2.
        reach = max(next_distances, default=0.0)
        radius = max(least, 1.15 * reach) if reach > 0 else (
            plans[-1]['radius_m'] if plans else least)
        # Box around this point and the next two, with a margin in metres on a spherical Earth.
        angle = MAP_MARGIN_M / EARTH_RADIUS_M
        lons, lats = zip(*points[index:index + 3])
        ratio = math.sin(angle) / math.cos(math.radians(max(lats, key=abs)))
        if angle >= math.pi / 2 or abs(ratio) >= 1:
            raise ValueError('Latitude too close to a pole')
        dy = math.degrees(angle)
        dx = math.degrees(math.asin(ratio))
        if not (-80 < min(lats) - dy and max(lats) + dy < 84 and
                -180 <= min(lons) - dx and max(lons) + dx <= 180):
            raise ValueError('Map bounds outside the generator coverage')
        plans.append(dict(number=index + 1, longitude=lon, latitude=lat,
                          radius_m=radius, latitude_a=min(lats) - dy, longitude_a=min(lons) - dx,
                          latitude_b=max(lats) + dy, longitude_b=max(lons) + dx,
                          covers_next_two=all(d <= radius for d in next_distances),
                          next_distances_m=next_distances, status='pending'))
    return mean, distances, plans


def store_map(source_yaml, directory):
    source = Path(source_yaml)
    with source.open() as stream:
        metadata = yaml.safe_load(stream)
    image = Path(metadata['image'])
    if not image.is_absolute():
        image = source.parent / image
    destination_image = directory / ('costmap_nav2' + image.suffix)
    shutil.copy2(image, destination_image)
    if (source.parent / 'walkable.npz').is_file():
        shutil.copy2(source.parent / 'walkable.npz', directory)
    metadata['image'] = destination_image.name
    destination_yaml = directory / 'costmap_nav2.yaml'
    with destination_yaml.open('w') as stream:
        yaml.safe_dump(metadata, stream, sort_keys=False)
    return str(destination_yaml)


class RouteCanceled(Exception):
    pass


class PavementCut(Exception):
    """There is no way past something that is not in the map. spot: see blocked_pavement.py, in UTM."""

    def __init__(self, spot):
        super().__init__(f"Pavement cut at {spot['at']}")
        self.spot = spot


class CrossingRefused(Exception):
    """The person pressed C at a kerb: not this way."""


class PavementFree(Exception):
    """What cut the pavement has gone while the person was deciding whether to go round it."""


def give_memory_back():
    """The search of a long trip needs 600 MB for two seconds, and glibc keeps them for each thread that did one."""
    try:
        ctypes.CDLL('libc.so.6').malloc_trim(0)
    except (OSError, AttributeError):
        pass  # another libc


class NavigateOutdoorRouteServer(Node):
    def __init__(self):
        super().__init__('navigate_outdoor_route_server')
        defaults = dict(output_root=str(Path.home() / '.ros/outdoor_routes'),
                        map_action_name='/generate_costmap', resolution=0.05, region_resolution=0.25,
                        use_satellite=True, expansion_m=3.0,
                        map_timeout=660.0, cache_timeout=1860.0, server_timeout=10.0,
                        navigate=False, trigger_radius=3.0, navigation_timeout=600.0,
                        navigation_frame='outdoor_map', base_frame='base',
                        from_ll_service='/fromLL', points_topic='/go2/lidar/points')
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.output_root = Path(self.get_parameter('output_root').value).expanduser().resolve()
        self.resolution = float(self.get_parameter('resolution').value)
        self.region_resolution = float(self.get_parameter('region_resolution').value)
        self.map_timeout = float(self.get_parameter('map_timeout').value)
        self.cache_timeout = float(self.get_parameter('cache_timeout').value)
        self.server_timeout = float(self.get_parameter('server_timeout').value)
        for value in (self.resolution, self.region_resolution, self.map_timeout, self.cache_timeout, self.server_timeout):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('Resolution and timeouts must be positive and finite')
        self.use_satellite = self.get_parameter('use_satellite').value
        self.expansion_m = float(self.get_parameter('expansion_m').value)
        if not math.isfinite(self.expansion_m) or self.expansion_m < 0:
            raise ValueError('expansion_m must be finite and nonnegative')
        self._lock = threading.Lock()
        self._busy = False
        self._first_map = self.create_publisher(
            String, '/outdoor/first_map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._crossings = self.create_publisher(
            String, '/nico/route/crossings', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        group = self._group = ReentrantCallbackGroup()
        self._paused = False
        self._held = False  # motion_gate: emergency stop, crossing or pseudo-guided mode
        self._interrupt_pending = False
        self._stop_requested = self._refused = False
        self._last_click = 0.0
        self._navigation_active = False
        self.left, self.ahead = 0.0, []  # of the route: metres and points in UTM
        self._exact = self.create_publisher(  # which goal checker Nav2 uses: see nav_keep_side_outdoor.xml
            String, '/goal_checker_selector', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._remaining = self.create_publisher(Float32, '/nico/route/remaining', 10)
        self._control_state = self.create_publisher(
            String, '/nico/navigation/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._speech = self.create_client(Speech, '/tts_service', callback_group=group)
        self._stt = self.create_client(SetBool, '/stt_service', callback_group=group)
        self._pause_stt_pending = None
        self._control_sub = self.create_subscription(
            String, '/nico/navigation/control', self.navigation_control, 10,
            callback_group=group)
        self._owner_sub = self.create_subscription(
            String, '/nico/motion/owner', self.motion_owner,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)
        self._cancel_sub = self.create_subscription(
            Empty, '/nico/motion/cancel',
            lambda _: self.navigation_control(String(data='parar')), 10, callback_group=group)
        self.navigate = self.get_parameter('navigate').value
        self.trigger_radius = float(self.get_parameter('trigger_radius').value)
        self.navigation_timeout = float(self.get_parameter('navigation_timeout').value)
        if any(not math.isfinite(v) or v <= 0 for v in
               (self.trigger_radius, self.navigation_timeout)):
            raise ValueError('Trigger radius and navigation timeout must be positive')
        self.nav_frame = self.get_parameter('navigation_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose', callback_group=group)
        self.straight = ActionClient(self, DriveOnHeading, '/drive_on_heading', callback_group=group)
        self.spin = ActionClient(self, Spin, '/spin', callback_group=group)
        self.boxed = self.braked = -math.inf  # when motion_gate last said that it cannot turn, and that it does not let it go on
        self.confirmed, self.backed = False, []  # backed: where it was jammed, in UTM
        self.narrow = None  # the last narrow gap that was announced, in FRAME
        self._motion_sub = self.create_subscription(String, '/nico/motion/state', self.motion_state, 10, callback_group=group)
        self._ring_sub = self.create_subscription(String, '/nico/ring/event', self.ring_event, 10, callback_group=group)
        self._walk = self.create_publisher(Twist, '/nico/cmd_vel_nav', 10)  # of motion_gate, which has the last word
        self.limit, self.scan = '', None  # what motion_gate says, and the last scan of the obstacles
        self._scan_sub = self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data, callback_group=group)
        self._avoid = self.create_publisher(String, '/nico/crossing/avoid', 10)  # to the crossing supervisor
        self.from_ll = self.create_client(FromLL, self.get_parameter('from_ll_service').value,
                                          callback_group=group)
        self.load_map = self.create_client(LoadMap, '/map_server/load_map', callback_group=group)
        self.nav_state = self.create_client(GetState, '/bt_navigator/get_state', callback_group=group)
        self.clear_clients = [self.create_client(ClearEntireCostmap, name, callback_group=group)
            for name in ('/global_costmap/clear_entirely_global_costmap',
                         '/local_costmap/clear_entirely_local_costmap')]
        self.costmap = self.known = self.strip = None
        self.map_since = 0
        self.seconds = stopwatch(self)  # the patience of a trip, in the time of the simulator
        self.trip = None
        self.stuck_at = None  # where it did not manage to pass, in UTM
        self.costmap_sub = self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
            self.receive_costmap, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=group)
        self._maps = ActionClient(self, GenerateCostmap,
                                  self.get_parameter('map_action_name').value,
                                  callback_group=group)
        self._server = ActionServer(
            self, NavigateOutdoorRoute, '/navigate_outdoor_route',
            execute_callback=self.execute_callback, goal_callback=self.goal_callback,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.get_logger().info(f'Outdoor route server ready. Maps: {self.output_root}')

    def motion_owner(self, message):
        self._held = message.data != 'auto'
        if self._held and self._navigation_active:
            self._interrupt_pending = True
            self._control_state.publish(String(data='held'))

    def motion_state(self, message):
        state = json.loads(message.data)
        if state.get('boxed'):
            self.boxed = self.seconds()
        self.limit = state.get('limit')
        if self.limit in ('obstacle', 'turn_only'):
            self.braked = self.seconds()

    def receive_scan(self, message):
        self.scan = message

    def ring_event(self, message):
        self.confirmed |= message.data == 'confirm'

    def navigation_control(self, message):
        command = message.data.strip().lower()
        with self._lock:
            if not self._navigation_active:
                return
            if command == 'click':
                now = time.monotonic()
                if now - self._last_click < 0.5:
                    return
                self._last_click = now
                self._paused = not self._paused
                if self._paused:
                    self._interrupt_pending = True
            elif command == 'otro_camino':
                self._refused = True
                return
            elif command in ('parar', 'stop'):
                self._stop_requested = True
                self._paused = False
            else:
                return
            state = 'stopping' if self._stop_requested else (
                'pausing' if self._paused else 'resuming')
        self._control_state.publish(String(data=state))

    def wait_resume(self, handle, watch=lambda: None):
        """watch: called while it is held at a kerb."""
        announced = False
        speech = None
        listen_at = None
        listening = False
        stt = None
        while self._paused or self._held:
            self.check_cancel(handle)
            if self._stop_requested:
                raise RuntimeError('Navigation stopped by user')
            if self._refused:
                break
            if not self._paused:  # motion_gate already told the person why
                watch()
                time.sleep(0.05)
                continue
            if not announced:
                self._control_state.publish(String(data='paused'))
                if self._speech.service_is_ready():
                    speech = self._speech.call_async(Speech.Request(text=(
                        'Navegacion pausada. Si quieres cancelar la ruta, di parar. '
                        'Si quieres tomar un descanso, no digas nada; '
                        'solamente pulsa de nuevo el boton cuando estes listo.')))
                else:
                    self.get_logger().warning('TTS unavailable; robot remains paused')
                    listen_at = time.monotonic()
                announced = True
            if speech is not None and speech.done():
                try:
                    response = speech.result()
                    delay = 0.0
                    if response.success:
                        # Piper starts sound_play asynchronously and returns the WAV path.
                        prefix = 'Audio Piper generado: '
                        if response.debug.startswith(prefix):
                            with wave.open(response.debug[len(prefix):], 'rb') as audio:
                                delay = audio.getnframes() / audio.getframerate() + 0.5
                        else:
                            delay = 16.0
                    listen_at = time.monotonic() + delay
                except Exception as exc:
                    self.get_logger().warning(f'Pause announcement failed: {exc}')
                    listen_at = time.monotonic()
                speech = None
            if not listening and listen_at is not None and time.monotonic() >= listen_at:
                listening = True
                if self._pause_stt_pending is not None and not self._pause_stt_pending.done():
                    self.get_logger().warning('Previous STT still busy; use button to resume')
                elif self._stt.service_is_ready():
                    self._pause_stt_pending = self._stt.call_async(SetBool.Request(data=True))
                    stt = self._pause_stt_pending
                    self._control_state.publish(String(data='paused_listening'))
                else:
                    self.get_logger().warning('STT unavailable; robot remains paused')
            if stt is not None and stt.done():
                try:
                    response = stt.result()
                    # Require an explicit command, rather than a word inside another sentence.
                    words = re.findall(r'\w+', response.message.lower())
                    if response.success and words in (['parar'], ['para'], ['cancelar'], ['parar', 'ruta']):
                        self.navigation_control(String(data='parar'))
                    else:
                        self._control_state.publish(String(data='paused'))
                except Exception as exc:
                    self.get_logger().warning(f'Pause STT failed: {exc}')
                self._pause_stt_pending = None
                stt = None
            time.sleep(0.05)
        if self._stop_requested:
            raise RuntimeError('Navigation stopped by user')

    def goal_callback(self, request):
        try:
            plan_maps(parse_route_points(request.route))
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().error(f'Invalid route: {exc}')
            return GoalResponse.REJECT
        with self._lock:
            if self._busy:
                self.get_logger().warning('Route rejected: map generation already in progress')
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    @staticmethod
    def check_cancel(handle):
        if handle.is_cancel_requested or not rclpy.ok():
            raise RouteCanceled()

    def wait_future(self, future, handle, timeout):
        deadline = time.monotonic() + timeout
        while not future.done():
            self.check_cancel(handle)
            if time.monotonic() >= deadline:
                raise TimeoutError('Timed out waiting for ROS action/service response')
            time.sleep(0.05)
        self.check_cancel(handle)
        return future.result()

    def receive_costmap(self, msg):
        self.costmap = msg

    def call(self, client, request, handle, timeout=20.0):
        deadline = time.monotonic() + timeout
        while not client.wait_for_service(timeout_sec=0.1):
            self.check_cancel(handle)
            if time.monotonic() > deadline:
                raise TimeoutError(f'Service unavailable: {client.srv_name}')
        return self.wait_future(client.call_async(request), handle, timeout)

    def stop_navigation(self, child, result_future):
        # Even on parent cancellation, wait for Nav2 to stop before loading another map.
        if result_future.done():
            return
        cancel = child.cancel_goal_async()
        deadline = time.monotonic() + 15.0
        while rclpy.ok() and not (cancel.done() and result_future.done()):
            if time.monotonic() > deadline:
                raise TimeoutError('Nav2 did not confirm cancellation; map switch blocked')
            time.sleep(0.05)
        if not result_future.done():
            raise RuntimeError('Shutdown before Nav2 confirmed its stop')

    def switch_map(self, plan, handle):
        request = LoadMap.Request()
        offset = self.tf.lookup_transform('utm', FRAME, rclpy.time.Time()).transform.translation
        robot = self.tf.lookup_transform('utm', self.base_frame, rclpy.time.Time()).transform.translation
        request.map_url = grid_map(plan['map_yaml_path'], (offset.x, offset.y), (robot.x, robot.y))
        response = self.call(self.load_map, request, handle)
        if response.result != LoadMap.Response.RESULT_SUCCESS:
            raise RuntimeError(f"Cannot load map {plan['number']}: code {response.result}")
        self.costmap = None
        for client in self.clear_clients:
            self.call(client, ClearEntireCostmap.Request(), handle)
        deadline = time.monotonic() + 20.0
        while True:
            self.check_cancel(handle)
            current = self.costmap
            expected = response.map
            if (current is not None and current.header.frame_id == expected.header.frame_id
                    and current.info.width == expected.info.width
                    and current.info.height == expected.info.height
                    and current.info.resolution == expected.info.resolution
                    and current.info.origin == expected.info.origin):
                break
            if time.monotonic() > deadline:
                raise TimeoutError('Global costmap did not adopt the new map geometry')
            time.sleep(0.05)
        self.known = response.map  # without what the LiDAR sees
        self.map_since = self.get_clock().now().nanoseconds
        ways = [c for c in self.trip['crossings'] if c.get('kind') == 'bypass']
        self.strip = None  # the cells of road opened to go round something, like the costmap
        if ways:
            ground = Ground.load(Path(plan['map_yaml_path']).with_name('walkable.npz'))
            self.strip = np.flipud(np.any([strip(ground, way) for way in ways], axis=0))
        self.get_logger().info(f"Loaded map {plan['number']}: {request.map_url}")

    def where(self, target, source):
        return self.tf.lookup_transform(target, source, rclpy.time.Time()).transform.translation

    def free_again(self, track, seen):
        """Whether the pavement is not cut any more. seen: [how many costmaps in a row say so, stamp of the last].

        It takes three different costmaps. One from just after changing the map does not count: Nav2 starts it without
        what the LiDAR had seen, and Nico said that there was room with the container still there (seen in Gazebo)."""
        if self.costmap is None:
            return False
        stamp = rclpy.time.Time.from_msg(self.costmap.header.stamp).nanoseconds
        if stamp == seen[1]:
            return False
        seen[1] = stamp
        fresh = stamp < self.map_since+2e9
        seen[0] = seen[0]+1 if not fresh and self.look_ahead(track, by_the_road=False) is None else 0
        return seen[0] >= 3

    def look_ahead(self, track, by_the_road=True):
        """Something that cuts the pavement and is not in the map, None, or False if it cannot tell.

        track: what is left of the route, in UTM. by_the_road: whether going round it by the road opened for it counts."""
        costmap, known = self.costmap, self.known
        if costmap is None or known is None or len(track) < 2:
            return False
        try:
            offset, robot = self.where('utm', FRAME), self.where(FRAME, self.base_frame)
        except TransformException:
            return False
        info, half = costmap.info, 15.0
        column, row = ((robot.x-info.origin.position.x)/info.resolution, (robot.y-info.origin.position.y)/info.resolution)
        rows, columns = (slice(max(0, int(k-half/info.resolution)), max(0, int(k+half/info.resolution)))
                         for k in (row, column))

        def cost(grid):
            return np.asarray(grid.data, np.int8).reshape(info.height, info.width)[rows, columns]
        origin = (info.origin.position.x+columns.start*info.resolution, info.origin.position.y+rows.start*info.resolution)
        local = [(x-offset.x, y-offset.y) for x, y in track]
        now = cost(costmap)
        if not by_the_road and self.strip is not None and self.strip.shape == (info.height, info.width):
            road = self.strip[rows, columns]
            if road.any():
                now = np.where(distance_transform_edt(~road, sampling=info.resolution) <= 0.2, 100, now)
        # The gap may be enough for the planner and Nico not manage to pass: it pushed against a lamp post for ever.
        stuck = self.stuck_at is not None and math.dist(self.stuck_at, (robot.x+offset.x, robot.y+offset.y)) < 8.0
        # To believe that it is free again it takes 5 cm more: with 65 cm it was cut in one map and free in the next, for ever.
        tight = 0.0 if not stuck else TIGHT if by_the_road else TIGHT+0.05
        if stuck:
            now = np.where(distance_transform_edt(now < 99, sampling=info.resolution) <= tight, 100, now)
        spot = blockage(now, info.resolution, origin, local, (robot.x, robot.y))
        if spot is None:
            return None
        # A route that grazes a wall of the map is not a cut: this must be free without what the LiDAR sees.
        walls = np.where(distance_transform_edt(cost(known) < 99, sampling=info.resolution) <= 0.2+tight, 100, 0)
        already = blockage(walls, info.resolution, origin, local, (robot.x, robot.y))
        if already is not None and math.dist(already['before'], spot['before']) < 1.5:
            return None
        return moved(spot, offset.x, offset.y)

    def way_by_the_road(self):
        return next((c for c in self.trip['crossings'] if c.get('kind') == 'bypass'), None)

    def depth_into_the_road(self):
        way = self.way_by_the_road()
        try:
            here = self.where('utm', self.base_frame)
        except TransformException:
            return 0.0
        return place(way, here.x, here.y)[1] if way else 0.0

    def way_back_up(self):
        """(x, y, yaw) in FRAME, or None: see way_up."""
        way = self.way_by_the_road()
        if way is None or self.costmap is None or 'cut' not in way:
            return None
        try:
            offset, here = self.where('utm', FRAME), self.where('utm', self.base_frame)
        except TransformException:
            return None
        up = way_up(way, here.x, here.y, lambda x, y: self.cost(x-offset.x, y-offset.y))
        return up and (up[0]-offset.x, up[1]-offset.y, up[2])

    def cost(self, x, y):
        """From 0 to 100, at a place of FRAME."""
        info = self.costmap.info
        row = int((y-info.origin.position.y)//info.resolution)
        column = int((x-info.origin.position.x)//info.resolution)
        known = 0 <= row < info.height and 0 <= column < info.width
        value = self.costmap.data[row*info.width+column] if known else -1
        return value if value >= 0 else 100

    def with_room(self, target, yaw):
        """A point of the route too near a wall or the road for Nico: the roomiest place beside it (x, y, yaw in FRAME), or None.

        To such a point the planner that knows the body finds no way at all, however free the street is, and the other
        one took Nico straight against a lamp post in the middle of the pavement."""
        try:
            grid = self.tf.lookup_transform(FRAME, self.nav_frame, rclpy.time.Time()).transform
        except TransformException:
            return None
        turn = 2*math.atan2(grid.rotation.z, grid.rotation.w)
        x = grid.translation.x+math.cos(turn)*target.x-math.sin(turn)*target.y
        y = grid.translation.y+math.sin(turn)*target.x+math.cos(turn)*target.y
        if self.cost(x, y) < 99:
            return None
        place = roomiest(x, y, yaw+turn, self.cost)
        return (*place, yaw+turn) if self.cost(*place) < 99 else None

    def navigate_route(self, points, plans, handle, making):
        self._navigation_active = True
        self.get_logger().info('Waiting for first-map Nav2 activation')
        deadline = self.seconds() + 120.0
        while True:
            state = self.call(self.nav_state, GetState.Request(), handle)
            if state.current_state.id == 3 and self.nav.server_is_ready():
                break
            self.check_cancel(handle)
            if self.seconds() > deadline:
                raise TimeoutError('Nav2 did not activate')
            time.sleep(0.2)
        targets = []
        for lon, lat in points:
            request = FromLL.Request()
            request.ll_point.longitude = lon
            request.ll_point.latitude = lat
            point = self.call(self.from_ll, request, handle).map_point
            if not all(math.isfinite(v) for v in (point.x, point.y)):
                raise ValueError('Invalid projected GPS goal')
            targets.append(point)
        # Map i covers points i+1 and i+2. Final map is used for the final approach.
        self.switch_map(plans[0], handle)
        steps = list(range(1, len(targets))) + [len(targets) - 1]
        step, failures, skipped = 0, 0, False
        cut, cut_since, approach, looked = None, 0.0, None, -math.inf
        free, asked = [0, None], [-math.inf]

        def still_cut():
            """Standing where Nico would go down to the road: maybe it is not needed any more."""
            ways = [c for c in self.trip['crossings'] if c.get('kind') == 'bypass']
            if not ways or self.seconds()-asked[0] < 0.3:
                return
            asked[0] = self.seconds()
            here = self.where('utm', self.base_frame)
            if any(math.dist(place, (here.x, here.y)) < 3.0 for place in self.trip.get('freed', [])):
                return  # it said so once and it was not true
            if all(math.dist((c['x'], c['y']), (here.x, here.y)) > 3.0 for c in ways) or self.trip['ground'].at(here.x, here.y) == ROADWAY:
                return
            if self.free_again([(here.x, here.y), *self.ahead], free):
                raise PavementFree()

        def at_the_kerb():
            still_cut()
            self.check_kerb(handle)

        moved = [-math.inf, None]  # when it was last seen advancing, and where
        lineup, lined = None, []  # the narrow gap that comes: see line_up; and those already done (x, y, yaw in UTM)
        climb, climbs = None, 0  # where it goes back up to the pavement, and how many times it has tried
        # On the road, going round something: since when, how far it got, and since when and where it does not advance.
        gone = dict(down=None, far=0.0, still=None)

        def turned_back():
            """It was longer than the road that may be used: Nav2 forgets what it does not see and goes to and fro."""
            way = self.way_by_the_road()
            if way is None or not self.trip['cuts']:
                return False
            try:
                here = self.where('utm', self.base_frame)
            except TransformException:
                return False
            along = place(way, here.x, here.y)[0]
            on_road = self.trip['ground'].at(here.x, here.y) == ROADWAY
            if not -2.0 < along < way['length'] or gone['down'] is None and not on_road:
                return False
            if gone['down'] is None:
                gone.update(down=self.seconds(), far=along)
            gone['far'], now = max(gone['far'], along), self.seconds()
            if not on_road or gone['still'] is None or abs(along-gone['still'][1]) > 0.5:
                gone['still'] = now, along
            return gone['far']-along > 1.5 or on_road and (
                now-gone['down'] > ROAD_LIMIT or now-gone['still'][0] > STILL_LIMIT)

        while step < len(steps):
            self.wait_resume(handle, at_the_kerb)
            if self._refused:
                raise CrossingRefused()
            self._interrupt_pending = False
            if lineup is not None and lineup['ready']:
                self.pass_gap(handle, lineup['gap'])
                lineup = moved[1] = None
                continue
            index = steps[step]
            final_approach = step == len(steps) - 1
            target = targets[index]
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = self.nav_frame
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position = Point(x=target.x, y=target.y)
            previous = targets[index - 1]
            yaw = math.atan2(target.y - previous.y, target.x - previous.x)
            here, there = self.trip['walk'][index-1:index+1]
            step_down = next((c for c in self.trip['crossings'] if c.get('down') and math.dist(c['down'], there) < 0.3), None)
            if step_down:  # straight down the kerb, and no turning until the whole body is on the road
                yaw += (step_down['yaw']+step_down['side']*math.pi/2)-math.atan2(there[1]-here[1], there[0]-here[0])
            if approach is not None:  # the last free place before what cuts the pavement
                goal.pose.header.frame_id, yaw = FRAME, approach[2]
                goal.pose.pose.position = Point(x=approach[0], y=approach[1])
                lineup = None
            elif lineup is not None:
                goal.pose.header.frame_id, yaw = FRAME, lineup['gap'][2]
                goal.pose.pose.position = Point(x=lineup['place'][0], y=lineup['place'][1])
            self._exact.publish(String(
                data='general_goal_checker' if climb is None and approach is None and lineup is None else 'exact_goal_checker'))
            beside = next((c for c in self.trip['crossings'] if c.get('beside') and math.dist(c['beside'], there) < 0.3), None)
            edge = any(c.get(k) and math.dist(c[k], there) < 0.3 for c in self.trip['crossings'] for k in ('foot', 'landing'))
            if climb is not None:
                goal.pose.header.frame_id, yaw = FRAME, climb[2]
                goal.pose.pose.position = Point(x=climb[0], y=climb[1])
            elif approach is None and lineup is None and not step_down and not beside:
                free_place = self.with_room(target, yaw)
                if free_place is not None:
                    goal.pose.header.frame_id, yaw = FRAME, free_place[2]
                    goal.pose.pose.position = Point(x=free_place[0], y=free_place[1])
            if (climb is None and approach is None and lineup is None and not (step_down or beside or edge or final_approach)
                    and self.left_behind(target)):
                failures, skipped = 0, False
                self.wait_map(plans[index], handle, making)
                self.switch_map(plans[index], handle)
                step += 1
                continue
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            self._control_state.publish(String(data='navigating'))
            if climb is None and lineup is None and not step_down and not beside:
                if not self.face_crossing(handle, there):
                    self.turn_round(handle, goal.pose)
                if self._held or self._paused or self._stop_requested or self._refused:
                    continue
            pending = self.nav.send_goal_async(goal)
            try:
                child = self.wait_future(pending, handle, self.server_timeout)
            except Exception:
                def cancel_late(future):
                    accepted = future.result()
                    if accepted and accepted.accepted:
                        accepted.cancel_goal_async()
                pending.add_done_callback(cancel_late)
                raise
            if not child.accepted:
                raise RuntimeError(f'Nav2 rejected route point {index + 1}')
            finished = child.get_result_async()
            deadline = self.seconds() + self.navigation_timeout
            # Cap triggers for closely spaced points, preventing cascading switches.
            radius = min(self.trigger_radius, plans[index]['radius_m'] * 0.5,
                         distance_m(points[index - 1], points[index]) * 0.4, 0.25 if step_down or beside else 0.3 if edge else math.inf)
            feedback = NavigateOutdoorRoute.Feedback()
            feedback.current_index = index + 1
            feedback.total_points = len(points)
            feedback.current_coordinate = f'Navigating point {index + 1}; trigger {radius:.2f} m'
            handle.publish_feedback(feedback)
            self.get_logger().info(feedback.current_coordinate)
            retry = skip = again = climbed = jam = False
            last = index+2+2*bool(step_down)+bool(beside)  # up to the next point of the pavement
            track = [self.trip['walk'][k] for k in range(index-1, min(last, len(targets)))]
            self.ahead = track[1:]
            try:
                while True:
                    self.check_cancel(handle)
                    if self._interrupt_pending or self._stop_requested or self._held or self._refused:
                        cut = gone['still'] = moved[1] = None  # waiting at a kerb or paused by the person: start counting again
                        break
                    if climb is not None and (finished.done() or self.depth_into_the_road() < WHOLE_BODY):
                        climb, again, climbed = None, True, True
                        break
                    if self.seconds()-looked >= (0.3 if finished.done() else 1.0):
                        if turned_back():
                            raise PavementCut(self.trip['cuts'][-1])
                        if climb is None and climbs < 3 and gone['down'] is not None:
                            climb = self.way_back_up()
                            if climb is not None:
                                climbs, again = climbs+1, True
                                break
                        now = looked = self.seconds()
                        try:
                            here = self.where('utm', self.base_frame)
                            if moved[1] is None or math.dist(moved[1], (here.x, here.y)) > 0.3:
                                moved[:] = now, (here.x, here.y)
                        except TransformException:
                            here = moved[1] = None
                        if climb is None and approach is None and moved[1] and now-moved[0] > APPROACH_LIMIT:
                            self.stuck_at = moved[1]
                        if climb is None and gone['down'] is None and here and moved[1] and self.jammed(here, now-moved[0]):
                            jam = True
                            break
                        if lineup is not None and (finished.done() or moved[1] and now-moved[0] > 5.0):
                            lineup['ready'] = again = True
                            break
                        if (here and climb is None and approach is None and lineup is None and cut is None and
                                gone['down'] is None and not step_down and not beside):
                            lineup = self.line_up(here, lined)
                            if lineup is not None:
                                again = True
                                break
                        spot = None if climb is not None else self.look_ahead(track) if here else False
                        if spot is None or (spot and cut and math.dist(spot['at'], cut['at']) > 1.5):
                            cut = None
                            if approach is not None and spot is None and climb is None:
                                approach, again = None, True
                                break
                        if spot:
                            if cut is None:
                                cut_since = now
                                self.get_logger().info(f"The pavement looks cut at {spot['at']}")
                            cut = spot
                            ground = self.trip['ground']
                            on_road = ground.at(*spot['at']) in (CROSSING, ROADWAY)
                            offset = self.where('utm', FRAME)
                            near = math.dist((here.x, here.y), spot['before']) <= CUT_NEAR
                            in_road = ground.at(here.x, here.y) == ROADWAY
                            arrived = approach is not None and (finished.done() or now-moved[0] > APPROACH_LIMIT)
                            if not (near or on_road or in_road or arrived):
                                cut_since = now-min(now-cut_since, 1.0)  # still walking up to it: the wait starts there
                            patience = ROAD_PATIENCE if in_road else CROSSING_PATIENCE if on_road else CUT_PATIENCE
                            if now-cut_since >= patience and (
                                    in_road or near or on_road or arrived):
                                raise PavementCut(spot)
                            if approach is None and not (near or on_road or in_road) and now-cut_since >= 1.0:
                                # Nav2 finds no path to the point: walk up to it meanwhile, instead of standing here.
                                back = 1.2  # metres
                                approach = (*roomiest(spot['before'][0]-offset.x-back*math.cos(spot['heading']),
                                                      spot['before'][1]-offset.y-back*math.sin(spot['heading']),
                                                      spot['heading'], self.cost), spot['heading'])
                                moved[1] = None
                                again = True
                                break
                    if finished.done() and lineup is not None:
                        time.sleep(0.05)
                        continue
                    if finished.done() and (approach is not None or cut is not None):
                        if finished.result().status == GoalStatus.STATUS_SUCCEEDED and approach is None:
                            break
                        time.sleep(0.1)  # as near as it can get: wait until it is clear whether the way is cut
                        continue
                    if finished.done():
                        status = finished.result().status
                        if status == GoalStatus.STATUS_ABORTED and failures < 3:
                            # Somebody in the way or a busy computer: not worth losing the whole trip.
                            failures, retry = failures + 1, True
                            if not final_approach and failures >= 2 and not skipped:
                                # Something stands on this point. The map also covers the next one, and roads
                                # are still forbidden, so nothing is lost by heading for that one.
                                skip = True
                                self.get_logger().warning(f'Point {index + 1} is not reachable; going for the next')
                                break
                            self.get_logger().warning(f'Nav2 aborted at point {index + 1}; retry {failures} of 3')
                            break
                        if status != GoalStatus.STATUS_SUCCEEDED:
                            raise RuntimeError(f'Nav2 failed at point {index + 1}')
                        break
                    if self.seconds() > deadline:
                        raise TimeoutError(f'Navigation timeout at point {index + 1}')
                    self.publish_remaining(target, [targets[k] for k in steps[step+1:]])
                    if not final_approach and approach is None and lineup is None and self.tf.can_transform(
                            self.nav_frame, self.base_frame, rclpy.time.Time()):
                        pose = self.tf.lookup_transform(self.nav_frame, self.base_frame, rclpy.time.Time())
                        age = (self.get_clock().now().nanoseconds -
                               rclpy.time.Time.from_msg(pose.header.stamp).nanoseconds) / 1e9
                        p = pose.transform.translation
                        if 0 <= age < 2.0 and math.hypot(target.x - p.x, target.y - p.y) <= radius:
                            break
                    time.sleep(0.1)
            finally:
                self.stop_navigation(child, finished)
            if self._interrupt_pending or self._stop_requested or self._held or self._refused:
                self.wait_resume(handle, at_the_kerb)
                continue
            if jam:
                if self.step_back(handle):  # it may try to go through again
                    here = self.where('utm', self.base_frame)
                    lined[:] = [g for g in lined if math.dist(g[:2], (here.x, here.y)) > 3.0]
                cut = approach = lineup = moved[1] = None
                continue
            if climbed:
                skip = self.last_steps_up(handle) and beside is not None  # it is up: the road is over
            if again and not skip:
                continue
            if skip:
                failures, skipped = 0, True  # only one in a row: the map does not reach further
                step += 1
                continue
            if retry:
                self.wait_retry(handle, 1.0)
                continue
            failures, skipped = 0, False
            if not final_approach:
                self.wait_map(plans[index], handle, making)  # normally made long ago
                self.switch_map(plans[index], handle)
            step += 1

    def wait_retry(self, handle, seconds):
        end = self.seconds() + seconds
        while self.seconds() < end:
            self.check_cancel(handle)
            time.sleep(0.1)

    def publish_remaining(self, target, later):
        """Metres left on the whole route; Nav2's plan only reaches the current point."""
        try:
            p = self.tf.lookup_transform(self.nav_frame, self.base_frame,
                                         rclpy.time.Time()).transform.translation
        except TransformException:
            return
        corners = [p, target, *later]
        self.left = float(sum(math.hypot(b.x-a.x, b.y-a.y) for a, b in zip(corners, corners[1:])))
        self._remaining.publish(Float32(data=self.left))

    def generate_map(self, plan, handle, cache_path='', prepare_cache=False, use_satellite=None):
        goal = GenerateCostmap.Goal()
        for key in ('latitude_a', 'longitude_a', 'latitude_b', 'longitude_b'):
            setattr(goal, key, plan[key])
        # The 65 cm between a lamp post and a wall need small cells: with 10 cm the planner hardly found where to
        # put the body. The map of the whole route does not need them.
        whole = prepare_cache or use_satellite is False
        goal.resolution = self.region_resolution if whole else self.resolution
        goal.expansion_m = self.expansion_m
        goal.use_satellite = self.use_satellite if use_satellite is None else use_satellite
        goal.cache_path = cache_path
        goal.prepare_cache = prepare_cache
        def report(message):
            feedback = NavigateOutdoorRoute.Feedback()
            feedback.current_index = plan.get('number', 0)
            feedback.total_points = plan.get('total_points', 0)
            feedback.current_coordinate = message.feedback.stage
            handle.publish_feedback(feedback)
            self.get_logger().info(message.feedback.stage)
        # The generator takes one request at a time, and at the beginning it is busy with the map around the robot.
        deadline = time.monotonic() + self.map_timeout
        while True:
            child = self.request_map(goal, handle, report)
            if child.accepted:
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Map generator rejected the request (busy or invalid bounds)')
            self.get_logger().info('Map generator busy; trying again')
            self.wait_retry(handle, 2.0)
        try:
            wrapped = self.wait_future(child.get_result_async(), handle,
                                       self.cache_timeout if prepare_cache else self.map_timeout)
        except Exception:
            child.cancel_goal_async()
            raise
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or not wrapped.result.success:
            raise RuntimeError(f'Map generation failed: {wrapped.result.message}')
        return wrapped.result.cache_path if prepare_cache else wrapped.result.map_yaml_path

    def request_map(self, goal, handle, report):
        pending = self._maps.send_goal_async(goal, feedback_callback=report)
        try:
            return self.wait_future(pending, handle, self.server_timeout)
        except Exception:
            # A late acceptance must not leave an orphan generation running.
            def cancel_late(future):
                try:
                    accepted = future.result()
                    if accepted and accepted.accepted:
                        accepted.cancel_goal_async()
                except Exception:
                    pass
            pending.add_done_callback(cancel_late)
            raise

    def on_foot(self, points, door, bounds, cache_path, handle):
        """The street route, along the pavements. Never falls back to the street: its axis is the road."""
        # A road that starts at the edge of the map has no pavement there: look a little further than the route.
        region = dict(bounds, latitude_a=bounds['latitude_a'] + 0.0007, longitude_a=bounds['longitude_a'] + 0.0009,
                      latitude_b=bounds['latitude_b'] - 0.0007, longitude_b=bounds['longitude_b'] - 0.0009)
        source = self.generate_map(region, handle, cache_path=cache_path, use_satellite=False)
        ground = Ground.load(Path(source).with_name('walkable.npz'))
        project = Transformer.from_crs(4326, ground.crs, always_xy=True)
        start = project.transform(*points[0])
        if self.navigate:
            p = self.tf.lookup_transform('utm', self.base_frame, rclpy.time.Time(),
                                         Duration(seconds=5.0)).transform.translation
            start = (p.x, p.y)
        self.stuck_at, self.backed = None, []
        self.trip = dict(ground=ground, project=project, goal=project.transform(*points[-1]),
                         door=project.transform(*door) if door else None, cuts=[], tried=[], kerbs=[], measured=[])
        return self.walk_from(start, ground)

    def walk_from(self, start, ground, ways_round=()):
        trip, self._refused = self.trip, False
        first = 'walk' not in trip
        try:
            walk = plan_on_foot(ground, start, trip['goal'], trip['door'], ways_round=ways_round, short=SHORT if first else 0.0)
        finally:
            give_memory_back()
        if first and walk['short']:
            # Inside a closed fence, for example. From now on this is the destination: a cut in the pavement is another thing.
            trip['short'] = trip['door'] or trip['goal']
            trip['goal'], trip['door'] = walk['points'][-1], None
            self.get_logger().warning(f"No way on foot to the destination itself: {walk['short']:.0f} m short")
            self.announce('No encuentro un camino por la acera hasta el mismo sitio. '
                          f"Te dejo lo más cerca que puedo, a unos {max(5, 5*round(walk['short']/5))} metros.")
        trip['walk'], trip['length'], trip['crossings'] = walk['points'], sum(walk['metres'].values()), walk['crossings']
        self.get_logger().info(f"On foot: {trip['length']:.0f} m, {len(walk['crossings'])} crossings")
        return [trip['project'].transform(*p, direction='INVERSE') for p in walk['points']], walk['crossings']

    def say_where_it_is(self):
        """At the end of a trip that could not reach the destination itself: how far it is, and to which side."""
        if not self.trip.get('short'):
            return
        try:
            t = self.tf.lookup_transform('utm', self.base_frame, rclpy.time.Time()).transform
        except TransformException:
            return
        dx, dy = self.trip['short'][0]-t.translation.x, self.trip['short'][1]-t.translation.y
        angle = math.degrees(math.atan2(dy, dx)-2*math.atan2(t.rotation.z, t.rotation.w)) % 360
        side = ('delante', 'a tu izquierda', 'detrás', 'a tu derecha')[round(angle/90) % 4]
        self.announce(f'Más cerca no puedo dejarte. El destino queda a unos {max(5, 5*round(math.hypot(dx, dy)/5))} metros, {side}.')

    def measure_kerb(self, spot, side, handle, seconds=2.5, window=(-1.5, 2.5)):
        """Metres that the road beside Nico is below the pavement, or None."""
        seen = []
        listener = self.create_subscription(PointCloud2, self.get_parameter('points_topic').value, seen.append,
                                            qos_profile_sensor_data, callback_group=self._group)
        try:
            end = self.seconds()+seconds
            while self.seconds() < end:
                self.check_cancel(handle)
                time.sleep(0.05)
        finally:
            self.destroy_subscription(listener)
        heights = []
        for msg in seen[-8:]:
            try:
                sensor = self.tf.lookup_transform(FRAME, msg.header.frame_id, rclpy.time.Time()).transform
                body = self.where(FRAME, self.base_frame)
            except TransformException:
                continue
            points = read_points_numpy(msg, ('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
            q, t = sensor.rotation, sensor.translation
            points = points @ rotation_matrix(q.x, q.y, q.z, q.w).T + [t.x-body.x, t.y-body.y, t.z-body.z]
            c, s = math.cos(spot['heading']), math.sin(spot['heading'])
            heights.append(kerb_height(np.column_stack((c*points[:, 0]+s*points[:, 1],
                                                        side*(-s*points[:, 0]+c*points[:, 1]), points[:, 2])),
                                       window=window))
        heights = [h for h in heights if h is not None]
        if len(heights) < 2 or np.ptp(heights) > 0.05:  # seen badly: as if it were not seen
            self.get_logger().warning(f'Kerb not clear: {[round(h, 2) for h in heights]}')
            return None
        return float(np.median(heights))

    def without_this_crossing(self, handle):
        trip, here = self.trip, self.where('utm', self.base_frame)
        self._refused = False
        this = min(trip['crossings'], key=lambda c: math.dist((c['x'], c['y']), (here.x, here.y)), default=None)
        if this is None:
            return self.walk_from((here.x, here.y), close_off(trip['ground'], trip['cuts']))
        if this.get('kind') == 'bypass':
            return self.another_way(trip['cuts'].pop(), handle, by_the_road=False)
        c, s = math.cos(this['yaw']), math.sin(this['yaw'])
        spot = dict(at=(this['x']+c, this['y']+s), before=(this['x'], this['y']), after=None, heading=this['yaw'])
        left = trip['length']
        try:
            found = self.walk_from((here.x, here.y), close_off(trip['ground'], [*trip['cuts'], spot]))
        except NoWalkway:
            if trip.pop('too_high', False):
                self.announce('No hay otro camino sin ese bordillo. Lo dejamos aquí.')
                raise RuntimeError('The kerb of the only crossing is too high')
            trip['no_other_way'] = True  # from now on C ends the trip
            self.announce('No encuentro otro camino sin cruzar por aquí. Volvemos a mirar. '
                          'Si prefieres dejarlo, pulsa C otra vez.')
            return self.walk_from((here.x, here.y), close_off(trip['ground'], trip['cuts']))
        trip['cuts'].append(spot)
        trip.pop('too_high', None)
        more = trip['length']-min(left, self.left or left)
        self.announce('Busco otro camino.' if more <= 15.0 else
                      f'Vamos por otro sitio. Son unos {round(more/10.0)*10} metros más.')
        return found

    def another_way(self, spot, handle, by_the_road=True):
        """Points and crossings from here without the piece that is cut. Waits if there is no other way."""
        trip, left = self.trip, self.left
        went = self.back_to_the_pavement(handle)
        here = self.where('utm', self.base_frame)
        here = here.x, here.y
        if trip['cuts'] and (went or trip['cuts'][-1] is spot):
            spot = trip['cuts'].pop()  # what was seen from the road is the same thing: only the pavement counts
        if went == 'beyond':
            trip['cuts'].append(spot)
            return self.walk_from(here, close_off(trip['ground'], trip['cuts']))
        if len(trip['cuts']) >= MOST_CUTS:
            raise RuntimeError('The pavement is cut in too many places')
        trip['cuts'].append(spot)
        if by_the_road:
            self.announce('La acera está cortada. Busco otro camino.')
        way = way_round(trip['ground'], spot, here) if by_the_road else None
        if way and any(math.dist(way['start'], other) < 4.0 for other in trip['tried']):
            way = None  # that did not work either
        if way:
            # From up close what cuts the pavement hides the road: remember what was seen from here before.
            kerb = next((h for place, h in reversed(trip['kerbs']) if math.dist(place, here) < 3.0), None)
            if kerb is None:
                kerb = self.measure_kerb(spot, way['side'], handle)
                if kerb is not None:
                    trip['kerbs'].append((here, kerb))
            self.get_logger().info(f'Kerb: {kerb if kerb is None else round(kerb, 3)} m')
            if kerb is None or kerb > HIGHEST_KERB:
                way = None
        try:
            points, crossings = self.walk_from(here, close_off(trip['ground'], trip['cuts']), [way] if way else [])
        except NoWalkway:
            self.get_logger().warning('No other way: waiting here')
            self.announce('No encuentro otro camino seguro. Espero aquí por si se despeja. '
                          'Si prefieres dejarlo, pulsa C.')
            self.wait_until_free([here, spot['before'], spot['at'], *self.ahead], handle)
            trip['cuts'].pop()
            self.announce('Ya hay sitio. Seguimos.')
            return self.walk_from(here, close_off(trip['ground'], trip['cuts']))
        used = any(c.get('kind') == 'bypass' for c in crossings)
        if used:
            trip['tried'].append(way['start'])
        elif trip['length']-left > 15.0:
            self.announce(f"Vamos por otro sitio. Son unos {round((trip['length']-left)/10.0)*10} metros más.")
        return points, crossings

    def back_to_the_pavement(self, handle):
        """What had to be gone round is longer than it looked: nobody waits on the road.

        Returns 'beyond' it, 'back' to where it went down, or None if Nico was not on the road."""
        trip, way, here = self.trip, self.way_by_the_road(), self.where('utm', self.base_frame)
        if way is None or not trip['tried']:
            return None
        along, depth = place(way, here.x, here.y)
        if not (-2.0 < along < way['length']+2.0 and WHOLE_BODY < depth < 3.0):
            return None
        self.announce('Por aquí no se puede. Volvemos a la acera.')
        up = self.way_back_up()
        if up is not None:  # the pavement beside is free, beyond what cuts it
            goals = [up]
        else:  # where it went down
            offset = self.where('utm', FRAME)
            goals = [(way['down'][0]-offset.x, way['down'][1]-offset.y, way['yaw']+math.pi)] if along > 0.6 and way.get('down') else []
            goals.append((way['x']-offset.x, way['y']-offset.y, way['yaw']-way['side']*math.pi/2))
        self._exact.publish(String(data='exact_goal_checker'))
        tries, asked = 0, self.seconds()
        while goals and tries < 3:
            (x, y, yaw), last = goals[0], len(goals) == 1
            self.wait_resume(handle)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id, goal.pose.header.stamp = FRAME, self.get_clock().now().to_msg()
            goal.pose.pose.position = Point(x=x, y=y)
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            child = self.wait_future(self.nav.send_goal_async(goal), handle, self.server_timeout)
            finished = child.get_result_async()
            try:
                while not finished.done() and not self._held and not self._paused and not self._stop_requested:
                    self.check_cancel(handle)
                    if last and self.depth_into_the_road() < WHOLE_BODY:
                        break
                    if up is None and self.seconds()-asked >= 1.0:  # the pavement may turn out to be free on the way
                        asked, up = self.seconds(), self.way_back_up()
                        if up is not None:
                            break
                    time.sleep(0.1)
            finally:
                self.stop_navigation(child, finished)
            here = self.where(FRAME, self.base_frame)
            if up is not None and goals[-1] is not up:
                goals, tries = [up], 0
            elif self.depth_into_the_road() < WHOLE_BODY if last else math.dist((here.x, here.y), (x, y)) < (
                    1.2 if finished.done() and finished.result().status == GoalStatus.STATUS_SUCCEEDED else 0.5):
                goals.pop(0)  # Nav2 may end up to a metre before a place that it cannot reach
                tries = 0
            else:
                tries += 1
        if not self.last_steps_up(handle):
            self.get_logger().error('Still on the road')
            self.announce('No consigo volver a la acera. Necesito ayuda.')
        return 'back' if up is None else 'beyond'

    def short_move(self, client, goal, handle, enough=lambda: False):
        """One of the simple movements of Nav2. Returns whether it was accepted."""
        child = self.wait_future(client.send_goal_async(goal), handle, self.server_timeout)
        if not child.accepted:
            return False
        finished = child.get_result_async()
        try:
            while not (finished.done() or self._held or self._paused or self._stop_requested):
                self.check_cancel(handle)
                if enough():
                    break
                time.sleep(0.05)
        finally:
            self.stop_navigation(child, finished)
        return True

    def line_up(self, here, lined):
        """A narrow gap that comes, or None. lined: the ones already done. here: in UTM.

        Returns dict(gap, place, ready): x, y and direction of the gap, and x, y to go straight to it from there, all in
        FRAME; ready if Nico is already there."""
        try:
            t = self.tf.lookup_transform(FRAME, self.base_frame, rclpy.time.Time()).transform
        except TransformException:
            return None
        if self.costmap is None:
            return None
        pose = t.translation.x, t.translation.y, 2*math.atan2(t.rotation.z, t.rotation.w)
        heading = course_at(self.trip['walk'], here.x, here.y)
        if math.cos(pose[2]-heading) < 0.7:  # turning or coming back
            return None
        dx, dy = here.x-pose[0], here.y-pose[1]
        found = line_up(pose, heading, self.cost,
                        road=lambda x, y: self.trip['ground'].at(x+dx, y+dy) in (ROADWAY, CROSSING))
        if found is None:
            return None
        gap = found[2]+dx, found[3]+dy
        if (any(math.dist(gap, g[:2]) < 1.5 and math.cos(g[2]-heading) > 0 for g in lined) or
                math.cos(course_at(self.trip['walk'], *gap)-heading) < 0.98 or  # the route turns before
                self.ahead and math.dist(self.ahead[0], (here.x, here.y)) < math.dist(gap, (here.x, here.y))+1.0 or
                any(math.dist(gap, (c['x']+d*math.cos(c['yaw']), c['y']+d*math.sin(c['yaw']))) < 2.5
                    for c in self.trip['crossings'] for d in (0.0, c['length']))):
            return None
        lined.append((*gap, heading))
        ready = found[:2] == pose[:2]
        self.get_logger().info(f"Narrow place at {gap}: {'going through' if ready else 'getting in line'}")
        return dict(gap=(*found[2:], heading), place=found[:2], ready=ready)

    def pass_gap(self, handle, gap):
        """Straight through a narrow gap, by the middle of what the LiDAR sees. gap: x, y in FRAME, and its direction.

        In 65 cm there are 5 cm at each side: the map has cells of that size, and Nav2 plans again at every moment.
        Returns whether it got to the other side. If not, Nav2 goes on from there."""
        x, y, heading = gap
        c, s = math.cos(heading), math.sin(heading)

        def seen_from(stamp):
            """Metres to the gap, along it and to its left, yaw from its direction, and the place of Nico."""
            t = self.tf.lookup_transform(FRAME, self.base_frame, stamp).transform
            dx, dy = x-t.translation.x, y-t.translation.y
            lean = 2*math.atan2(t.rotation.z, t.rotation.w)-heading
            return (c*dx+s*dy, -s*dx+c*dy, math.atan2(math.sin(lean), math.cos(lean))), (t.translation.x, t.translation.y)
        if self.narrow is None or math.dist(self.narrow, (x, y)) > 6.0:  # two posts in a row are one place for the person
            self.announce('Paso estrecho. Ven detrás de mí.')
        self.narrow = x, y
        start = self.seconds()
        while self.seconds()-start < 0.5:  # motion_gate throws away what is left of the last goal of Nav2
            self.check_cancel(handle)
            time.sleep(0.05)
        width, last, scan, aside = None, None, None, None

        def off_the_pavement(pose):
            """Whether the front of the body would be on the road 25 cm further on. pose: x, y, yaw in FRAME."""
            u, v = math.cos(pose[2]), math.sin(pose[2])
            return any(self.trip['ground'].at(offset.x+pose[0]+0.65*u-e*v, offset.y+pose[1]+0.65*v+e*u) in
                       (ROADWAY, CROSSING) for e in (-0.16, 0.0, 0.16))
        try:
            offset = self.where('utm', FRAME)
            while not (self._held or self._paused or self._stop_requested or self._refused):
                self.check_cancel(handle)
                if self.scan is not None and self.scan is not scan:
                    scan = self.scan
                    if self.tf.can_transform(FRAME, self.base_frame, rclpy.time.Time.from_msg(scan.header.stamp)):
                        ahead, side, lean = seen_from(rclpy.time.Time.from_msg(scan.header.stamp))[0]
                        r = np.asarray(scan.ranges)
                        a = scan.angle_min+scan.angle_increment*np.arange(len(r))
                        near = np.isfinite(r) & (r < 3.0)
                        sides = gap_sides(np.c_[r*np.cos(a), r*np.sin(a)][near], lean, ahead, side)
                        if sides and 0.45 < sides[1] < 0.9 and (width is None or abs(sides[1]-width) < 0.08):
                            width = sides[1] if width is None else width+0.2*(sides[1]-width)
                            step = 0.35*(sides[0]-side)
                            x, y = x-s*step, y+c*step
                (ahead, side, lean), place = seen_from(rclpy.time.Time())
                if ahead < -BEYOND and aside is None:
                    self.get_logger().info(f'Through a gap of {width if width is None else round(width, 2)} m')
                    # 30 cm from a wall Nav2 turned at once towards the middle of the pavement, and the tail had no room.
                    end = roomiest(x+c*(BEYOND+1.3), y+s*(BEYOND+1.3), heading, self.cost, reach=0.5)
                    aside = -s*(end[0]-x)+c*(end[1]-y)
                if aside is not None and (abs(side+aside) < 0.1 or ahead < -BEYOND-1.5):
                    return True
                if off_the_pavement((*place, heading+lean)):  # whatever the gap was, it is not worth stepping on the road
                    self.get_logger().warning('That way it would leave the pavement: Nav2 goes on from here')
                    break
                if last is None or math.dist(last[1], place) > 0.05 or abs(last[2]-lean) > 0.05:
                    last = self.seconds(), place, lean
                if abs(side) > 0.6 or self.seconds()-last[0] > 5.0:
                    break
                if self.limit != 'cancelled':
                    command = Twist()
                    command.linear.x, command.angular.z = straight_through(ahead, side+(aside or 0.0), lean)
                    self._walk.publish(command)
                time.sleep(0.05)
        except TransformException as exc:
            self.get_logger().warning(f'Cannot go through: {exc}')
        finally:
            self._walk.publish(Twist())
        return aside is not None

    def jammed(self, here, still):
        """Whether it has been for a while without advancing where it cannot turn, or braked in a narrow gap. here: in UTM."""
        near = sum(math.dist(place, (here.x, here.y)) < 2.0 for place in self.backed)
        if still < JAM_LIMIT or near >= 2 or self.trip['ground'].at(here.x, here.y) in (ROADWAY, CROSSING):
            return False
        if self.seconds()-self.boxed < 1.5:
            return True
        if self.seconds()-self.braked > 1.5 or self.costmap is None:
            return False
        local = self.where(FRAME, self.base_frame)
        return in_a_gap(local.x, local.y, heading_at(self.trip['walk'], here.x, here.y), self.cost)

    def step_back(self, handle):
        """Goes back a metre onto the middle of the gap, to try again looking straight along it. Returns whether it moved.

        Between a lamp post and a wall, 65 cm, it got in 20 degrees askew and stayed there (seen in Gazebo). The LiDAR
        may not see what is near behind, so it only moves when the person says that there is room."""
        interrupted = lambda: self._held or self._paused or self._stop_requested or self._refused  # noqa: E731
        spot, here = self.where('utm', self.base_frame), self.where(FRAME, self.base_frame)
        heading = heading_at(self.trip['walk'], spot.x, spot.y)
        axis = (*(gap_axis(here.x, here.y, heading, self.cost) or (here.x, here.y)), heading)
        self.backed.append((spot.x, spot.y))
        self.get_logger().warning(f'Jammed at {self.backed[-1]}')
        self.confirmed = False
        self.announce('Estoy encajado en un sitio estrecho. Tengo que retroceder un metro. '
                      'Cuando no quede nadie detrás de mí, pulsa A.')
        asked = self.seconds()
        while not self.confirmed:
            self.check_cancel(handle)
            if interrupted():
                return False
            if self.seconds()-asked > ANSWER_LIMIT:
                self.backed.append(self.backed[-1])  # not again here
                return False
            time.sleep(0.05)
        gone, last = 0.0, (self.seconds(), 0.0)  # metres, and when and where it was last seen moving
        try:
            while gone < BACK_UP and not interrupted():
                self.check_cancel(handle)
                t = self.tf.lookup_transform(FRAME, self.base_frame, rclpy.time.Time()).transform
                pose = t.translation.x, t.translation.y, 2*math.atan2(t.rotation.z, t.rotation.w)
                gone, now = math.dist(pose[:2], (here.x, here.y)), self.seconds()
                tail = spot.x+pose[0]-here.x-0.7*math.cos(pose[2]), spot.y+pose[1]-here.y-0.7*math.sin(pose[2])
                if self.trip['ground'].at(*tail) in (ROADWAY, CROSSING):
                    break
                if gone-last[1] > 0.05:
                    last = now, gone
                if now-last[0] > 4.0:
                    self.announce('Hay algo detrás de mí y no puedo retroceder más.')
                    break
                command = Twist()
                command.linear.x, command.angular.z = back_to_axis(pose, axis)
                self._walk.publish(command)
                time.sleep(0.05)
        except TransformException as exc:
            self.get_logger().warning(f'Cannot step back: {exc}')
        finally:
            self._walk.publish(Twist())
        self.get_logger().info(f'Went back {gone:.2f} m')
        return gone > 0.3

    def turn_round(self, handle, pose):
        """If the way to pose is behind, turns where it stands. Nav2 only plans forwards: it went on for two metres and
        turned in an arc, against the wall of a pavement of 1.5 m, and sometimes it got stuck there."""
        if not self.spin.server_is_ready():
            return
        try:
            here = self.tf.lookup_transform(pose.header.frame_id, self.base_frame, rclpy.time.Time()).transform
        except TransformException:
            return
        dx, dy = pose.pose.position.x-here.translation.x, pose.pose.position.y-here.translation.y
        turn = math.atan2(dy, dx)-2*math.atan2(here.rotation.z, here.rotation.w)
        turn = math.atan2(math.sin(turn), math.cos(turn))
        if math.hypot(dx, dy) < 1.0 or abs(turn) < BEHIND:
            return
        goal = Spin.Goal(target_yaw=turn)
        goal.time_allowance.sec = 15
        self.short_move(self.spin, goal, handle)  # if there is no room Nav2 gives up, and the route goes on as before

    def left_behind(self, target):
        """Whether a point of the way is beside Nico or behind it, so near that going to it would be a turn for nothing.

        After a crossing the next one was half a metre behind: it made a loop and ended looking at the road (Gazebo)."""
        try:
            here = self.tf.lookup_transform(self.nav_frame, self.base_frame, rclpy.time.Time()).transform
        except TransformException:
            return False
        dx, dy = target.x-here.translation.x, target.y-here.translation.y
        turn = math.atan2(dy, dx)-2*math.atan2(here.rotation.z, here.rotation.w)
        return math.hypot(dx, dy) < 1.0 and math.cos(turn) < 0.5

    def crossing_here(self, there=None, aside=1.2):
        """The crossing of the route at whose kerb Nico is, or None. there: only if this place, in UTM, is across it.
        aside: metres that Nico may be from its axis."""
        try:
            here = self.where('utm', self.base_frame)
        except TransformException:
            return None
        for c in self.trip['crossings']:
            if c.get('kind') == 'bypass':  # it is along the pavement and has its own way down
                continue
            across, along = np.array([math.cos(c['yaw']), math.sin(c['yaw'])]), np.array([-math.sin(c['yaw']), math.cos(c['yaw'])])
            step = np.array([here.x-c['x'], here.y-c['y']])
            if not -1.6 < step @ across < 0.1 or abs(step @ along) > aside:
                continue
            if there is None or np.subtract(there, (c['x'], c['y'])) @ across > c['length']/2:
                return c
        return None

    def face_crossing(self, handle, there):
        """Looks straight across the road before going down the kerb. Returns whether Nico is at a crossing.

        It began to cross looking along the pavement: it went down askew, leaned 35 degrees and ended looking back
        (seen in Gazebo). And a blind person takes the direction of the crossing from the dog."""
        crossing = self.crossing_here(there)
        if crossing is None:
            return False
        q = self.tf.lookup_transform('utm', self.base_frame, rclpy.time.Time()).transform.rotation
        turn = crossing['yaw']-2*math.atan2(q.z, q.w)
        turn = math.atan2(math.sin(turn), math.cos(turn))
        if abs(turn) > FACING and self.spin.server_is_ready():
            goal = Spin.Goal(target_yaw=turn)
            goal.time_allowance.sec = 15
            self.short_move(self.spin, goal, handle)
        return True

    def check_kerb(self, handle):
        """While it is held at a kerb, before anybody is offered to cross: the other side may be as high, and Nico could not
        go up there. Nobody must be left on the road. Without a clear measure everything goes on as always."""
        crossing = self.crossing_here(aside=2.0)
        if crossing is None or not self._held or (crossing['x'], crossing['y']) in self.trip['measured']:
            return
        self.trip['measured'].append((crossing['x'], crossing['y']))
        heading, here = crossing['yaw']-math.pi/2, self.where('utm', self.base_frame)
        beside = (crossing['x']-here.x)*math.cos(heading)+(crossing['y']-here.y)*math.sin(heading)
        kerb = self.measure_kerb(dict(heading=heading), 1, handle, window=(beside-0.7, beside+0.7))
        self.get_logger().info(f'Kerb of the crossing: {kerb if kerb is None else round(kerb, 3)} m')
        if kerb is None or kerb <= HIGHEST_KERB+0.02 or not self._held:
            return
        self.announce(f'Este bordillo es muy alto, de unos {round(kerb*100)} centímetros. '
                      'Si el de enfrente es igual, no podría subirlo.')
        self.trip['too_high'] = self._refused = True
        self._avoid.publish(String(data='high_kerb'))

    def last_steps_up(self, handle):
        """Nav2 takes a goal for reached up to half a metre before it, with two legs still on the road, and the next one
        made Nico turn there. Goes straight on until its whole body is up. Returns whether it is."""
        way = self.way_by_the_road()
        for _ in range(3):
            depth = self.depth_into_the_road()
            q = self.tf.lookup_transform('utm', self.base_frame, rclpy.time.Time()).transform.rotation
            towards = -way['side']*math.sin(2*math.atan2(q.z, q.w)-way['yaw'])  # 1: straight to the pavement
            if depth < WHOLE_BODY or towards < 0.35 or not self.straight.server_is_ready():
                break
            goal = DriveOnHeading.Goal(target=Point(x=min(0.9, (depth-WHOLE_BODY+0.05)/towards)), speed=0.3)
            goal.time_allowance.sec = 8
            if not self.short_move(self.straight, goal, handle, lambda: self.depth_into_the_road() < WHOLE_BODY):
                break
            self.wait_resume(handle)
        return self.depth_into_the_road() < -0.1

    def wait_until_free(self, track, handle):
        seen = [0, None]
        while not self.free_again(track, seen):
            self.wait_resume(handle)
            self.wait_retry(handle, 0.3)

    def announce(self, text):
        if self._speech.service_is_ready():
            self._speech.call_async(Speech.Request(text=text))

    def make_maps(self, plans, crossings, cache_path, directory, save, handle, making):
        """Runs in its own thread: Nico starts walking with the first map while the others are made."""
        try:
            for plan in plans:
                if making['stop']:
                    return
                self.check_cancel(handle)
                number = plan['number']
                folder = directory / f'map_{number:03d}'
                folder.mkdir()
                save(plan, status='generating')
                feedback = NavigateOutdoorRoute.Feedback()
                feedback.current_index = number
                feedback.total_points = len(plans)
                feedback.current_coordinate = (
                    f"lon={plan['longitude']:.8f} lat={plan['latitude']:.8f}, "
                    f"radius={plan['radius_m']:.2f} m -> {folder}")
                handle.publish_feedback(feedback)
                self.get_logger().info(f'Generating map {number}/{len(plans)}: {folder}')
                source = self.generate_map(plan, handle, cache_path=cache_path)
                stored = store_map(source, folder)
                open_road(stored, crossings)
                save(plan, source_yaml_path=source, map_yaml_path=stored, status='ready')
        except Exception as exc:
            making['error'] = exc

    def wait_map(self, plan, handle, making):
        """The generator limits the time of each map, so this always ends."""
        while plan['status'] != 'ready':
            self.check_cancel(handle)
            if making['error'] is not None:
                raise making['error']
            time.sleep(0.05)

    def execute_callback(self, handle):
        result = NavigateOutdoorRoute.Result()
        manifest = None
        manifest_path = None
        maps, making, crossings = None, dict(stop=False, error=None), []
        saving = threading.Lock()

        def save(plan=None, **values):
            with saving:  # two threads write here
                if plan is not None:
                    plan.update(values)
                manifest_path.write_text(json.dumps(manifest, indent=2))
        try:
            points = parse_route_points(handle.request.route)
            mean, distances, plans = plan_maps(points)
            directory = self.output_root / bytes(handle.goal_id.uuid).hex()
            directory.mkdir(parents=True, exist_ok=False)
            manifest_path = directory / 'route.json'
            manifest = dict(mean_distance_m=mean, radius_policy='next_two_points',
                            radius_margin_factor=1.15,
                            segment_distances_m=distances, maps=plans, status='generating')
            save()
            self.get_logger().info(
                f'{len(points)} maps: next two points + 15% margin. {directory}')
            deadline = time.monotonic() + self.server_timeout
            while not self._maps.wait_for_server(timeout_sec=0.1):
                self.check_cancel(handle)
                if time.monotonic() >= deadline:
                    raise TimeoutError('Start the /generate_costmap action server first')
            # Extra geographic margin covers the generator's per-map metric padding.
            bounds = dict(latitude_a=min(p[1] for p in points) - 0.0014,
                          longitude_a=min(p[0] for p in points) - 0.0018,
                          latitude_b=max(p[1] for p in points) + 0.0014,
                          longitude_b=max(p[0] for p in points) + 0.0018,
                          total_points=len(plans))
            manifest['status'] = 'downloading_cache'
            save()
            self.get_logger().info('Downloading shared OSM/imagery for the entire route')
            cache_path = self.generate_map(bounds, handle, prepare_cache=True)
            if not cache_path:
                raise RuntimeError('Generator returned an empty route cache path')
            manifest['cache_path'] = cache_path
            manifest['status'] = 'generating'
            points, crossings = self.on_foot(points, door_of(handle.request.route), bounds, cache_path, handle)
            self._paused = self._stop_requested = self._refused = False
            folder = directory
            while True:
                mean, distances, plans = plan_maps(points, least=25.0)
                manifest.update(mean_distance_m=mean, segment_distances_m=distances, maps=plans, crossings=crossings)
                save()
                self._crossings.publish(String(data=json.dumps(dict(
                    frame='utm', crossings=crossings, active=True, no_other_way=self.trip.get('no_other_way', False),
                    quiet=far_from_traffic(self.trip['ground'], self.trip['walk'])))))
                for number in plans:
                    number['total_points'] = len(plans)
                making = dict(stop=False, error=None)
                maps = threading.Thread(target=self.make_maps, daemon=True,
                                        args=(plans, crossings, cache_path, folder, save, handle, making))
                maps.start()
                for plan in plans[:1] if self.navigate else plans:
                    self.wait_map(plan, handle, making)
                manifest['status'] = 'ready'
                save()
                if folder is directory:
                    self._first_map.publish(String(data=plans[0]['map_yaml_path']))
                if not self.navigate:
                    break
                manifest['status'] = 'navigating'
                save()
                try:
                    self.navigate_route(points, plans, handle, making)
                    self.say_where_it_is()
                    manifest['status'] = 'completed'
                    save()
                    break
                except (PavementCut, PavementFree, CrossingRefused) as cut:
                    self.get_logger().warning(repr(cut))
                    making['stop'] = True
                    while maps.is_alive():  # the generator takes one request at a time
                        self.check_cancel(handle)
                        maps.join(timeout=0.1)
                    if isinstance(cut, CrossingRefused):
                        points, crossings = self.without_this_crossing(handle)
                    elif isinstance(cut, PavementFree):
                        self.trip['cuts'].pop()
                        self.trip['tried'].pop()
                        self.announce('Ya hay sitio en la acera. Seguimos.')
                        here = self.where('utm', self.base_frame)
                        self.trip.setdefault('freed', []).append((here.x, here.y))
                        points, crossings = self.walk_from((here.x, here.y), close_off(self.trip['ground'], self.trip['cuts']))
                    else:
                        points, crossings = self.another_way(cut.spot, handle)
                    folder = directory / f"detour_{sum(1 for _ in directory.glob('detour_*')) + 1}"
                    folder.mkdir()
            handle.succeed()
            result.success = True
            result.message = f'{"Navigated route; generated" if self.navigate else "Generated"} {len(plans)} maps in {directory}'
        except RouteCanceled:
            result.message = 'Route map generation canceled'
            if rclpy.ok():
                handle.canceled()
        except Exception as exc:
            result.message = str(exc)
            self.get_logger().error(result.message)
            if isinstance(exc, NoWalkway):
                self.announce('No encuentro un camino por la acera hasta allí, y por la calzada no te llevo.')
            if rclpy.ok():
                handle.abort()
        finally:
            making['stop'] = True
            if maps is not None:
                maps.join(timeout=self.map_timeout)  # the generator takes one request at a time
            self._navigation_active = False
            # The last map stays loaded, with these crossings open: the pseudo-guided mode may walk over them.
            self._crossings.publish(String(data=json.dumps(dict(frame='utm', crossings=both_ways(crossings), active=False))))
            self._control_state.publish(String(data='idle'))
            if manifest is not None and not result.success:
                manifest['status'] = 'canceled' if handle.is_cancel_requested else 'failed'
                manifest['message'] = result.message
                try:
                    save()
                except OSError as exc:
                    self.get_logger().error(f'Cannot save manifest: {exc}')
            with self._lock:
                self._busy = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = NavigateOutdoorRouteServer()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        executor.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
