"""Voice request -> robot_nico_main -> route -> maps -> Nav2, with a stop half way.

Real: main program and trees, localization, route server, Nav2, motion_gate.
Simulated: robot, LiDAR, ring, speech services, OSRM (port 5001) and the map generator.
GetWorldCoordinates is replaced by fixed coordinates so that nothing reaches the Internet.

  ROS_DOMAIN_ID=61 python3 check_outdoor_mission.py [crossing]
With "crossing", the route goes over a zebra crossing with a light: the tree must leave the navigation, decide,
cross when the person confirms and go on with the same route.
"""
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
from PIL import Image
import pyproj
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from map_creator_interfaces.action import GenerateCostmap
from rclpy.action import ActionServer
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from simple_hri_interfaces.srv import Extract
from speech_action_interfaces.msg import Wakeword
from std_msgs.msg import String
from std_srvs.srv import SetBool

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from walk_route import CROSSING as CROSSING_CELLS, FOOT  # noqa: E402
from check_closed_loop import BUTTONS, Bench, World, still, street  # noqa: E402

CROSSING = 'crossing' in sys.argv[1:]
CORNERS = ((0, 0), (12, 0), (12, 4)) if CROSSING else ((0, 0), (6, 0), (6, 6))
LON, LAT = -3.837774, 40.298871
TO_UTM = pyproj.Transformer.from_crs(4326, 32630, always_xy=True)
TO_GPS = pyproj.Transformer.from_crs(32630, 4326, always_xy=True)


class OutdoorBench(Bench):
    def __init__(self, directory):  # pylint: disable=super-init-not-called
        self.directory = Path(directory)
        self.world = World(False)
        self.world.grid[:] = False  # open space
        self.processes, self.logs, self.maps = [], [], 0
        node = self.world
        self.origin = node.create_publisher(Point, '/gps_location', 10)
        self.wake = node.create_publisher(Wakeword, '/speech_detect/wakeword', 10)
        node.create_timer(0.2, lambda: self.origin.publish(Point(x=LON, y=LAT)))
        self.asked = False
        node.create_service(SetBool, '/stt_service', self.listen)
        self.extractor = node.create_service(Extract, '/extract_service', self.extract)
        # Its own executor: action goals need one that keeps spinning.
        self.generator_node = rclpy.create_node('fake_map_generator')
        self.generator = ActionServer(self.generator_node, GenerateCostmap, '/generate_costmap',
                                      self.generate)
        self.generator_executor = SingleThreadedExecutor()
        self.generator_executor.add_node(self.generator_node)
        threading.Thread(target=self.generate_maps, daemon=True).start()

    def generate_maps(self):
        try:
            self.generator_executor.spin()
        except ExternalShutdownException:
            pass

    def needed(self):
        """Around Nico, the whole region to find the pavements, and one for each point of the route."""
        route, = self.directory.glob('routes/*/route.json')
        return 2+len(json.loads(route.read_text())['maps'])

    def listen(self, _, response):
        response.success, response.message = True, 'llevame al ayuntamiento'
        self.asked = True
        return response

    def extract(self, _, response):
        response.result = json.dumps(dict(action='guiado', place='ayuntamiento', environment='out'))
        return response

    def generate(self, handle):
        goal, result = handle.request, GenerateCostmap.Result()
        result.success = True
        if goal.prepare_cache:
            result.cache_path = str(self.directory)
        else:
            west, south = TO_UTM.transform(goal.longitude_a, goal.latitude_a)
            east, north = TO_UTM.transform(goal.longitude_b, goal.latitude_b)
            west, south = west-4, south-4
            width, height = (int((b-a+4)/goal.resolution) for a, b in ((west, east), (south, north)))
            self.maps += 1
            (self.directory/f'gen{self.maps}').mkdir()
            image = self.directory/f'gen{self.maps}'/'map.png'
            Image.fromarray(np.full((height, width, 4), 255, np.uint8)).save(image)
            path = image.with_suffix('.yaml')
            path.write_text(f'image: {image}\nresolution: {goal.resolution}\n'
                            f'origin: [{west}, {south}, 0.0]\nnegate: 0\n'
                            'occupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n')
            # As the real generator: what every cell is. In the scene with a crossing there is a road for x in (4, 9).
            u = west+(np.arange(width)+0.5)*goal.resolution-TO_UTM.transform(LON, LAT)[0]
            classes = np.full((height, width), FOOT, np.uint8)
            x, y = TO_UTM.transform(LON, LAT)
            if CROSSING:
                classes[:, (u > 4.0) & (u < 9.0)] = CROSSING_CELLS
            np.savez(path.with_name('walkable.npz'), classes=classes, resolution=goal.resolution, origin=(west, north),
                     crs='EPSG:32630', crossings=np.array([(x+3.6, y, x+9.4, y, 105)] if CROSSING else []).reshape(-1, 5))
            result.map_yaml_path = str(path)
        handle.succeed()
        return result


def route_points():
    x, y = TO_UTM.transform(LON, LAT)
    return [list(TO_GPS.transform(x+dx, y+dy)) for dx, dy in CORNERS]


class Router(BaseHTTPRequestHandler):
    def do_GET(self):  # pylint: disable=invalid-name
        body = json.dumps(dict(code='Ok', routes=[dict(
            distance=12.0, duration=12.0, geometry=dict(coordinates=route_points()))])).encode()
        self.send_response(200)
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_):
        pass


def serve_routes():
    global ROUTER
    try:
        ROUTER = HTTPServer(('127.0.0.1', 5001), Router)
    except OSError:
        return None
    threading.Thread(target=ROUTER.serve_forever, daemon=True).start()
    return ROUTER


ROUTER = None


def mission_files(directory):
    behaviors = Path(get_package_share_directory('robot_nico'))/'behaviors'
    folder = Path(directory)
    guide = (behaviors/'dummy_guide.xml').read_text()
    longitude, latitude = route_points()[-1]
    guide, count = re.subn(r'<GetWorldCoordinates place=.*?/>',
                           f'<Script code="goal_x := \'{latitude}\'; goal_y := \'{longitude}\'; '
                           'full_name := \'Ayuntamiento\'"/>', guide, flags=re.S)
    assert count == 1
    if ROUTER is None:  # the real OSRM of this computer has the port: give the route directly
        points = ';'.join(f'{lon},{lat}' for lon, lat in route_points())
        guide, count = re.subn(r'<GetRoute lat=.*?/>', f'<Script code="coords := \'{points}\'"/>', guide, count=1, flags=re.S)
        assert count == 1
    (folder/'guide.xml').write_text(guide)
    for name in ('find_object.xml', 'crosswalk_mode.xml'):
        (folder/name).write_text((behaviors/name).read_text())
    config = (behaviors.parent/'config/dummy_mission.yaml').read_text()
    path = folder/'mission.yaml'
    path.write_text(config.replace('behaviors/dummy_guide.xml', str(folder/'guide.xml')))
    return path


def cross(bench, scene):
    world, deciders = bench.world, []
    world.create_subscription(String, '/nico/crossing/status',
                              lambda m: deciders.append(json.loads(m.data)['decider']), 10)
    bench.until(lambda: world.phase == 'waiting', 60, 'stop at the kerb')
    bench.spin(2.0)
    kerb = world.x
    assert kerb < 3.7 and still(world), f'on the road: {kerb}'
    assert deciders[-1] == 'tree', 'the crosswalk tree is not deciding'
    scene['signal'] = 'green'
    bench.until(lambda: world.phase == 'ready', 5, 'offer')
    bench.spin(1.0)
    assert abs(world.x-kerb) < 0.05, 'crossed without confirmation'
    bench.press('a')
    bench.until(lambda: world.x > 9.5, 30, 'the other side')
    bench.until(lambda: world.phase == 'clear', 5, 'end of the crosswalk mode')
    return kerb


def main():
    rclpy.init()
    server = serve_routes()
    with tempfile.TemporaryDirectory(prefix='nico_outdoor_') as directory:
        bench = OutdoorBench(directory)
        world = bench.world
        try:
            begin = time.monotonic()
            bench.run('localization', 'ros2', 'launch', 'robot_nico', 'outdoor_localization.launch.py',
                      'use_sim_time:=false')
            bench.run('nav2', 'ros2', 'launch', 'robot_nico', 'debug_outdoor_route.launch.py',
                      'use_sim_time:=false', 'debug_bt:=false', 'ring:=false', 'crossings:=false',
                      'bootstrap_radius:=15.0', f'output_root:={directory}/routes')
            bench.until(bench.nav_ready, 60, 'Nav2 active on the initial map, before any route')
            ready = time.monotonic()-begin
            if CROSSING:
                scene = dict(signal='red', car=False)
                street(world, scene, 4.0, 5.0)
                bench.run('supervisor', 'ros2', 'run', 'robot_nico', 'crossing_supervisor.py', '--ros-args',
                          '-p', 'global_frame:=outdoor_odom')
            assert bench.maps == 1
            main_process = bench.run('main', 'ros2', 'run', 'robot_nico', 'robot_nico_main',
                                     str(mission_files(directory)), '--ros-args',
                                     '-r', '/gps_location:=/outdoor/gps/location', '-p', 'log_transitions:=false')

            def wake():
                bench.wake.publish(Wakeword(word='nico', stamp=world.get_clock().now().to_msg()))
                bench.spin(0.2)
                return bench.asked
            bench.until(wake, 20, 'the main program listens')
            if CROSSING:
                kerb = cross(bench, scene)
                bench.until(lambda: 'Hemos llegado.' in world.said, 60, 'arrival')
                error = math.dist((world.x, world.y), CORNERS[-1])
                assert error < 1.2, f'{error:.2f} m from the destination'
                assert bench.maps == bench.needed(), 'the maps were generated again'
                print('outdoor crossing: PASS', json.dumps(dict(
                    kerb_x=round(kerb, 2), road_starts_x=4.0, final_error_m=round(error, 2), maps=bench.maps,
                    total_seconds=round(time.monotonic()-begin), said=world.said), ensure_ascii=False))
                return
            bench.until(lambda: world.x > 2.0, 60, 'walking along the route')
            world.pressed = BUTTONS['circle']
            bench.until(lambda: still(world), 2, 'stop')
            world.pressed = ()
            place = world.x, world.y
            bench.spin(3.0)
            assert math.dist(place, (world.x, world.y)) < 0.05, 'moved while stopped'
            bench.press('a')
            bench.until(lambda: 'Hemos llegado.' in world.said, 90, 'arrival')
            error = math.dist((world.x, world.y), (6.0, 6.0))
            assert error < 1.2, f'{error:.2f} m from the destination'
            bench.spin(1.0)
            assert main_process.poll() is None, 'the main program died'
            assert bench.maps == bench.needed(), bench.maps
            print('outdoor mission: PASS', json.dumps(dict(
                nav_ready_seconds=round(ready), total_seconds=round(time.monotonic()-begin),
                final_error_m=round(error, 2), maps=bench.maps, said=world.said), ensure_ascii=False))
        finally:
            bench.close()
            bench.generator_executor.shutdown()
            if server:
                server.shutdown()
            if os.environ.get('KEEP_LOGS'):
                subprocess.run(['cp', '-r', directory, os.environ['KEEP_LOGS']], check=False)
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
