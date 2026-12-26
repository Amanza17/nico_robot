import importlib.util
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest

import numpy as np
from pyproj import Transformer
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
import yaml
from map_creator_interfaces.action import GenerateCostmap
from outdoor_navigation_interfaces.action import NavigateOutdoorRoute

spec = importlib.util.spec_from_file_location(
    'route_server', Path(__file__).resolve().parents[1] / 'scripts/navigate_outdoor_route_server.py')
route = importlib.util.module_from_spec(spec)
spec.loader.exec_module(route)


class RouteMathTests(unittest.TestCase):
    def test_formats_and_invalid_routes(self):
        self.assertEqual(route.parse_route_points('[[-2,41],[-2.1,41.1]]'),
                         route.parse_route_points('-2,41;-2.1,41.1'))
        route_with_door = '{"points": [[-2,41],[-2.1,41.1]], "door": [-2.1,41.2]}'
        self.assertEqual(route.parse_route_points(route_with_door), route.parse_route_points('-2,41;-2.1,41.1'))
        self.assertEqual(route.door_of(route_with_door), (-2.1, 41.2))
        self.assertIsNone(route.door_of('-2,41;-2.1,41.1'))
        for text in ('garbage', '[[0,0]]', '[[200,0],[0,0]]', '[[0,NaN],[0,0]]'):
            with self.assertRaises(ValueError):
                route.parse_route_points(text)
        with self.assertRaises(ValueError):
            route.plan_maps([(0, 0), (0, 0)])

    def test_metres_mean_and_coverage(self):
        mean, distances, maps = route.plan_maps([(0, 0), (0, 0.001), (0, 0.002)])
        self.assertAlmostEqual(mean, 111.195, places=2)
        self.assertAlmostEqual(maps[0]['radius_m'], 1.15 * 2 * mean)
        self.assertAlmostEqual(maps[1]['radius_m'], 1.15 * mean)
        self.assertEqual(maps[2]['radius_m'], maps[1]['radius_m'])
        self.assertTrue(all(m['covers_next_two'] for m in maps))
        margin = math.degrees(route.MAP_MARGIN_M / route.EARTH_RADIUS_M)
        self.assertAlmostEqual(maps[0]['latitude_a'], -margin)
        self.assertAlmostEqual(maps[0]['latitude_b'], 0.002 + margin, msg='it reaches both next points')
        self.assertAlmostEqual(maps[2]['latitude_a'], 0.002 - margin)
        bend = route.plan_maps([(0, 0), (0.001, 0), (0.001, -0.001)])[2][0]
        self.assertTrue(bend['longitude_a'] < 0 < 0.001 < bend['longitude_b'])
        self.assertTrue(bend['latitude_a'] < -0.001 < 0 < bend['latitude_b'])
        irregular = [(0, 0), (0, 0.01)] + [(0, 0.01 + i * 0.00001) for i in range(1, 10)]
        self.assertTrue(all(m['covers_next_two'] for m in route.plan_maps(irregular)[2]))

    def test_bend_and_repeated_points(self):
        maps = route.plan_maps([(0, 0), (0, 0.01), (0, 0.001), (0, 0.001)])[2]
        self.assertAlmostEqual(maps[0]['radius_m'], 1.15 * route.distance_m((0, 0), (0, 0.01)))
        self.assertTrue(all(m['radius_m'] > 0 and m['covers_next_two'] for m in maps))


class ActionIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        rclpy.init(args=['--ros-args', '-p', f'output_root:={cls.temp.name}/routes'])
        cls.server = route.NavigateOutdoorRouteServer()
        cls.fake = Node('fake_map_generator')
        cls.requests = []
        cls.mode = 'success'
        cls.child_canceled = threading.Event()

        def generate(handle):
            cls.requests.append(handle.request)
            result = GenerateCostmap.Result()
            if cls.mode == 'cancel':
                deadline = time.monotonic() + 8
                while not handle.is_cancel_requested and time.monotonic() < deadline:
                    time.sleep(0.02)
                if handle.is_cancel_requested:
                    cls.child_canceled.set()
                    handle.canceled()
                    return result
            if cls.mode != 'success':
                handle.abort()
                result.message = 'test generation error'
                return result
            if handle.request.prepare_cache:
                result.success = True
                result.cache_path = str(Path(cls.temp.name) / 'shared_cache')
                handle.succeed()
                return result
            assert handle.request.cache_path == str(Path(cls.temp.name) / 'shared_cache')
            source = Path(cls.temp.name) / f'source_{len(cls.requests)}'
            source.mkdir()
            (source / 'map.pgm').write_bytes(b'P5\n1 1\n255\n\xff')
            (source / 'map.yaml').write_text(yaml.safe_dump(dict(
                image=str(source / 'map.pgm'), resolution=0.25, origin=[0, 0, 0])))
            if not handle.request.use_satellite:  # the map of the whole route, where everything is a square
                project = Transformer.from_crs(4326, 32630, always_xy=True).transform
                x, _ = project(handle.request.longitude_a, handle.request.latitude_a)
                _, y = project(handle.request.longitude_b, handle.request.latitude_b)
                np.savez(source / 'walkable.npz', classes=np.ones((1000, 1000), np.uint8), resolution=0.5,
                         origin=(x-50, y+50), crs='EPSG:32630', crossings=np.zeros((0, 5)))
            result.success = True
            result.map_yaml_path = str(source / 'map.yaml')
            handle.succeed()
            return result

        cls.action = ActionServer(cls.fake, GenerateCostmap, '/generate_costmap',
                                  execute_callback=generate,
                                  cancel_callback=lambda _: CancelResponse.ACCEPT,
                                  callback_group=ReentrantCallbackGroup())
        cls.client_node = Node('test_route_client')
        cls.first_maps = []
        cls.first_map_sub = cls.client_node.create_subscription(String, '/outdoor/first_map',
            lambda msg: cls.first_maps.append(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.client = ActionClient(cls.client_node, NavigateOutdoorRoute, '/navigate_outdoor_route')
        cls.executor = MultiThreadedExecutor(num_threads=6)
        for node in (cls.server, cls.fake, cls.client_node):
            cls.executor.add_node(node)
        cls.thread = threading.Thread(target=cls.executor.spin)
        cls.thread.start()
        assert cls.client.wait_for_server(timeout_sec=5)

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        cls.thread.join()
        for node in (cls.server, cls.fake, cls.client_node):
            node.destroy_node()
        rclpy.shutdown()
        cls.temp.cleanup()

    def wait(self, future):
        end = time.monotonic() + 12
        while not future.done() and time.monotonic() < end:
            time.sleep(0.02)
        self.assertTrue(future.done(), 'Action timed out')
        return future.result()

    def start(self):
        goal = NavigateOutdoorRoute.Goal()
        goal.route = json.dumps([[-2.4649 - i * 0.0001, 41.7632 + i * 0.0001]
                                 for i in range(6)])
        handle = self.wait(self.client.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        return handle

    def test_numbered_maps_and_yaml(self):
        type(self).mode = 'success'
        before = len(self.requests)
        result = self.wait(self.start().get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertTrue(result.result.success)
        self.assertTrue(self.requests[before].prepare_cache)
        for request in self.requests[before + 1:]:
            self.assertFalse(request.prepare_cache)
            self.assertTrue(request.cache_path)
        manifests = list((Path(self.temp.name) / 'routes').glob('*/route.json'))
        ready = [json.loads(p.read_text()) for p in manifests if json.loads(p.read_text())['status'] == 'ready']
        self.assertEqual(len(ready), 1)
        maps = ready[0]['maps']
        self.assertGreaterEqual(len(maps), 3)
        # The streets, the pavements of the whole route and one map for each point.
        self.assertEqual(len(self.requests) - before, 2 + len(maps))
        self.assertLess(route.distance_m((maps[-1]['longitude'], maps[-1]['latitude']), (-2.4654, 41.7637)), 1.0)
        deadline = time.monotonic() + 2
        while not self.first_maps and time.monotonic() < deadline:
            time.sleep(0.02)
        self.assertEqual(self.first_maps, [ready[0]['maps'][0]['map_yaml_path']])
        for number, item in enumerate(ready[0]['maps'], 1):
            path = Path(item['map_yaml_path'])
            self.assertEqual(path.parent.name, f'map_{number:03d}')
            data = yaml.safe_load(path.read_text())
            self.assertFalse(Path(data['image']).is_absolute())
            self.assertTrue((path.parent / data['image']).is_file())
            self.assertEqual(item['status'], 'ready')

    def test_generator_failure_propagates(self):
        type(self).mode = 'failure'
        result = self.wait(self.start().get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assertIn('test generation error', result.result.message)

    def test_cancel_propagates(self):
        type(self).mode = 'cancel'
        before = len(self.requests)
        handle = self.start()
        end = time.monotonic() + 5
        while len(self.requests) == before and time.monotonic() < end:
            time.sleep(0.02)
        self.assertGreater(len(self.requests), before)
        self.wait(handle.cancel_goal_async())
        result = self.wait(handle.get_result_async())
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.assertTrue(self.child_canceled.wait(3))


if __name__ == '__main__':
    unittest.main()
