"""Something that is not in the map cuts the pavement: voice request -> route -> maps -> Nav2 -> what Nico does.

Real: main program and trees, localization, route server, crossing supervisor, Nav2, motion_gate.
Simulated: robot, LiDAR (with the kerb), what the cameras would say of the traffic, ring, speech, OSRM, map generator.

  ROS_DOMAIN_ID=61 python3 check_blocked_pavement.py [trace=FILE.json] [scene ...]
"""
import json
import math
from pathlib import Path
import sys
import tempfile
import time

from map_creator_interfaces.action import GenerateCostmap
import numpy as np
from PIL import Image
import rclpy
from sensor_msgs_py import point_cloud2
from speech_action_interfaces.msg import Wakeword
from std_msgs.msg import Header, String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import check_outdoor_mission as mission  # noqa: E402
from check_closed_loop import still  # noqa: E402
from walk_route import BLOCKED, CROSSING, FOOT, ROADWAY  # noqa: E402

EARTH = 6378137.0  # of gps_emulator_node.cpp
END = 26.0
# Pavement y in (-0.75, 0.75) with Nico in its middle, road up to 5.75 and the other pavement up to 7.25.
ROAD, FAR, WALL = 0.75, 5.75, 7.25
SKIP = (8.0, -0.75, 10.0, 0.75)  # it takes the whole pavement
SCENES = dict(
    living=dict(calm=True, block=SKIP, kerb=0.08, ends='bypass'),
    living_car=dict(calm=True, block=SKIP, kerb=0.08, ends='bypass', car='passes'),
    living_high_kerb=dict(calm=True, block=SKIP, kerb=0.16, ends='waits'),
    street=dict(calm=False, block=SKIP, kerb=0.08, ends='waits'),
    street_zebras=dict(calm=False, block=SKIP, kerb=0.08, ends='zebras', zebras=(3.0, 18.0), car='yields'),
    living_zebras=dict(calm=True, block=SKIP, kerb=0.08, ends='zebras', zebras=(3.0, 18.0), car='yields'),
    people=dict(calm=True, block=SKIP, kerb=0.08, ends='nothing', leaves=4.0),
    refuse=dict(calm=False, block=None, kerb=0.08, ends='refuses', zebras=(6.0, 18.0), car='yields', other_side=True),
    refuse_only=dict(calm=False, block=None, kerb=0.08, ends='gives up', zebras=(6.0,), other_side=True),
    high_zebra=dict(calm=False, block=None, kerb=0.16, ends='too high', zebras=(6.0,), other_side=True),
    stopped=dict(calm=False, block=None, kerb=0.08, ends='stopped'),
    leaves_late=dict(calm=True, block=SKIP, kerb=0.08, ends='nothing', leaves='offered'),
    long=dict(calm=True, block=(8.0, -0.75, 20.0, 0.75), kerb=0.08, ends='comes back'),
    half=dict(calm=True, block=(8.0, -0.75, 10.0, 0.0), kerb=0.08, ends='nothing'),
    lamp=dict(calm=True, block=(8.0, -0.1, 8.2, 0.1), kerb=0.08, ends='nothing', soon=55.0),  # 65 cm at each side: 14 s to go through
    shifted=dict(calm=False, block=None, kerb=0.14, ends='nothing', shift=0.45, soon=60.0),  # the map is 45 cm wrong
    jam=dict(calm=True, block=(8.0, -0.1, 8.2, 0.1), kerb=0.08, ends='jammed'),  # it is put there askew, as it got in Gazebo, and it closes
)
BLIND = 'A blind person must never be taken to the road without pressing A'


class StreetBench(mission.OutdoorBench):
    def __init__(self, directory, scene):
        super().__init__(directory)
        world, self.scene = self.world, scene
        world.blocks = [scene['block']] if scene['block'] else []
        world.kerb = scene['kerb']
        world.occupied = self.occupied
        world.sense = self.sense
        self.zebras = scene.get('zebras', ())
        self.route = dict(crossings=[])
        self.status = {}
        world.create_subscription(String, '/nico/crossing/status', lambda m: setattr(self, 'status', json.loads(m.data)), 10)
        self.perception = [world.create_publisher(String, f'/nico/crossing/{name}', 10)
                           for name in ('observation', 'vehicles', 'scan_state')]
        self.car = None  # x, y, vx, vy
        self.car_track, self.film = [], []  # film: for the videos
        world.create_timer(0.1, self.perceive)

    # World ----------------------------------------------------------------
    def occupied(self, x, y):
        hit = (y < -0.75) | (y > WALL)
        for x0, y0, x1, y1 in self.world.blocks:
            hit = hit | ((x > x0) & (x < x1) & (y > y0) & (y < y1))
        return hit

    def on_road(self, x, y):
        """As the map says. For what there is, see lower()."""
        return (y > ROAD) & (y < FAR)

    def lower(self, x, y):
        """Where the ground is a kerb lower: the map may have the edge of the pavement further out than it is."""
        return (y > ROAD-self.scene.get('shift', 0.0)*((x > 8.0) & (x < 20.0))) & (y < FAR)

    def sense(self):
        world = self.world
        angles = np.arange(0, 2*math.pi, math.radians(0.5))
        distances = np.arange(0.1, 9.0, 0.04)
        hits = self.occupied(world.x+np.outer(np.cos(angles+world.yaw), distances),
                             world.y+np.outer(np.sin(angles+world.yaw), distances))
        found = hits.any(axis=1)
        limit = np.where(found, distances[hits.argmax(axis=1)], 9.0)
        reach = limit[found]
        x, y = reach*np.cos(angles[found]), reach*np.sin(angles[found])
        floor = []
        under = world.kerb if self.lower(np.array(world.x), np.array(world.y)) else 0.0
        for r in np.concatenate((np.arange(0.5, 4.0, 0.12), np.arange(4.0, 9.0, 0.5))):
            a = angles[limit > r]
            fx, fy = r*np.cos(a), r*np.sin(a)
            down = self.lower(world.x+r*np.cos(a+world.yaw), world.y+r*np.sin(a+world.yaw))
            floor.append(np.stack((fx, fy, -0.32+under-world.kerb*down), 1))
        walls = [np.stack((x, y, np.full_like(x, z)), 1) for z in (0.0, 0.2, 0.4)]
        points = np.vstack(floor+walls)
        points[:, 2] += np.random.normal(0, 0.008, len(points))
        world.cloud.publish(point_cloud2.create_cloud_xyz32(Header(stamp=world.stamp.to_msg(), frame_id='base'), points))

    def perceive(self):
        now, world = time.monotonic(), self.world
        if self.car is not None:
            x, y, vx, vy = self.car
            stop = getattr(self, 'car_stops', None)
            if stop is not None and (stop-x)*math.copysign(1, vx) < 0:
                vx = 0.0
            self.car = (x+vx*0.1, y+vy*0.1, vx, vy)
            self.car_track = (self.car_track+[[now, *self.car[:2]]])[-12:]
            if abs(self.car[0]) > 60:
                self.car = None
        self.film.append(dict(t=round(now, 2), pose=[round(v, 3) for v in (world.x, world.y, world.yaw)], phase=world.phase,
                              car=self.car and [round(v, 2) for v in self.car], said=len(world.said), blocks=list(world.blocks),
                              pressed=list(world.pressed)))
        observation, vehicles, scan = self.perception
        observation.publish(String(data=json.dumps(dict(
            crosswalk_confirmed=False, crosswalk_distance=None, crossing_length=None, signal='unknown',
            light_evidence=False, signal_distance=None, half_fov=1.4))))
        tracks = [dict(id=1, kind='car', samples=self.car_track, heights=[])] if self.car and self.car_track else []
        vehicles.publish(String(data=json.dumps(dict(traffic_light=False, tracks=tracks))))
        scan.publish(String(data='complete' if world.phase == 'inspect' else ''))

    # Map generator --------------------------------------------------------
    def generate(self, handle):
        goal, result = handle.request, GenerateCostmap.Result()
        result.success = True
        if goal.prepare_cache:
            result.cache_path = str(self.directory)
            handle.succeed()
            return result
        west, south = mission.TO_UTM.transform(goal.longitude_a, goal.latitude_a)
        east, north = mission.TO_UTM.transform(goal.longitude_b, goal.latitude_b)
        pad = 8.0 if goal.resolution < 0.2 else 0.0
        west, south, east, north = west-pad, south-pad, east+pad, north+pad
        width, height = int((east-west)/goal.resolution), int((north-south)/goal.resolution)
        u, v = np.meshgrid(west+(np.arange(width)+0.5)*goal.resolution, north-(np.arange(height)+0.5)*goal.resolution)
        lon, lat = mission.TO_GPS.transform(u, v)
        x = np.radians(lon-mission.LON)*EARTH*math.cos(math.radians(mission.LAT))
        y = np.radians(lat-mission.LAT)*EARTH
        classes = np.full(u.shape, BLOCKED, np.uint8)
        classes[(y > -0.75) & (y < WALL)] = FOOT
        road = self.on_road(x, y)
        classes[road] = ROADWAY
        for z in self.zebras:
            classes[road & (abs(x-z) < 1.5)] = CROSSING
        classes[(x < -8) | (x > END+8)] = BLOCKED
        gray = np.select([np.isin(classes, (ROADWAY, BLOCKED)), classes == CROSSING], [0, 194], 254).astype(np.uint8)
        self.maps += 1
        folder = self.directory/f'gen{self.maps}'
        folder.mkdir()
        rgba = np.stack((gray, gray, gray, np.full_like(gray, 255)), -1)
        Image.fromarray(rgba).save(folder/'costmap_nav2.png')
        lines = [(*self.utm(z, ROAD-0.4), *self.utm(z, FAR+0.4), 105) for z in self.zebras]
        np.savez(folder/'walkable.npz', classes=classes, resolution=goal.resolution, origin=(west, north),
                 crs='EPSG:32630', crossings=np.array(lines).reshape(-1, 5), unlit=np.ones(len(lines), bool),
                 calm=(classes == ROADWAY) & self.scene['calm'])
        path = folder/'costmap_nav2.yaml'
        path.write_text(f'image: costmap_nav2.png\nmode: scale\nresolution: {goal.resolution}\n'
                        f'origin: [{west}, {north-height*goal.resolution}, 0.0]\nnegate: 0\n'
                        'occupied_thresh: 0.99\nfree_thresh: 0.01\n')
        result.map_yaml_path = str(path)
        handle.succeed()
        return result

    @staticmethod
    def utm(x, y):
        return mission.TO_UTM.transform(
            mission.LON+math.degrees(x/(EARTH*math.cos(math.radians(mission.LAT)))), mission.LAT+math.degrees(y/EARTH))


def steps_on_the_road(world):
    return [(t, x, y) for t, x, y, *_ in world.trace if ROAD+0.1 < y < FAR-0.1]


def run(name, trace=None):
    scene = SCENES[name]
    # OSRM gives a line on the road; the south pavement is the nearest.
    x, y = StreetBench.utm(END, 4.5 if scene.get('other_side') else 2.0)
    here = mission.TO_UTM.transform(mission.LON, mission.LAT)
    mission.CORNERS = ((0, 2.0), (x-here[0], y-here[1]))
    with tempfile.TemporaryDirectory(prefix='nico_cut_') as directory:
        bench = StreetBench(directory, scene)
        world, said = bench.world, bench.world.said
        try:
            bench.run('localization', 'ros2', 'launch', 'robot_nico', 'outdoor_localization.launch.py', 'use_sim_time:=false')
            bench.run('nav2', 'ros2', 'launch', 'robot_nico', 'debug_outdoor_route.launch.py', 'use_sim_time:=false',
                      'debug_bt:=false', 'ring:=false', 'crossings:=false', 'bootstrap_radius:=15.0', f'output_root:={directory}/routes')
            bench.until(bench.nav_ready, 90, 'Nav2 active')
            bench.run('supervisor', 'ros2', 'run', 'robot_nico', 'crossing_supervisor.py', '--ros-args',
                      '-p', 'global_frame:=outdoor_odom')
            bench.run('main', 'ros2', 'run', 'robot_nico', 'robot_nico_main', str(mission.mission_files(directory)),
                      '--ros-args', '-r', '/gps_location:=/outdoor/gps/location', '-p', 'log_transitions:=false')

            def wake():
                bench.wake.publish(Wakeword(word='nico', stamp=world.get_clock().now().to_msg()))
                bench.spin(0.2)
                return bench.asked
            bench.until(wake, 40, 'the main program listens')
            bench.until(lambda: world.x > 1.0, 60, 'walking')
            began, permission = time.monotonic(), []
            arrived = lambda: 'Hemos llegado.' in said  # noqa: E731

            def allow():
                """The person hears the offer, waits a second and presses A."""
                bench.until(lambda: world.phase == 'ready', 90, 'offer')
                bench.spin(1.0)
                if world.phase == 'ready':
                    permission.append(time.monotonic())
                    bench.press('a')

            if scene['ends'] == 'nothing':
                if scene.get('leaves') == 'offered':
                    bench.until(lambda: world.phase == 'ready', 90, 'offer')
                    bench.spin(2.0)
                    world.blocks = []
                    bench.until(lambda: any('Ya hay sitio en la acera' in s for s in said), 20, 'sees that it has gone')
                elif 'leaves' in scene:
                    bench.until(lambda: still(world) and world.x > 4.0 or world.x > 6.5, 60, 'near the people')
                    bench.spin(scene['leaves'])
                    world.blocks = []
            elif scene['ends'] == 'jammed':
                bench.until(lambda: world.x > 7.5, 60, 'the narrow place')
                # Askew in the gap, and it closes in front: neither on nor round. The other side of the post is free.
                world.x, world.y, world.yaw, world.v, world.w = 7.85, -0.32, -0.55, 0.0, 0.0
                world.blocks = [*world.blocks, (8.5, -0.75, 8.7, -0.1)]
                bench.until(lambda: any('Estoy encajado' in s for s in said), 40, 'knows that it is jammed')
                place = world.x, world.y
                bench.spin(4.0)
                assert math.dist(place, (world.x, world.y)) < 0.05, 'goes back without permission'
                bench.press('a')
                bench.until(lambda: world.x < 7.0, 20, 'goes back')
                asked = [0]

                def helped():  # from here on the person answers whatever it asks, also to go round it by the road
                    questions = sum('pulsa A' in s for s in said)
                    if questions > asked[0]:
                        asked[0] = questions
                        bench.spin(1.0)
                        permission.append(time.monotonic())
                        bench.press('a')
                    return arrived()
                asked[0] = sum('pulsa A' in s for s in said)
                bench.until(helped, 150, 'arrival')
                assert len(permission) <= 4, f'the same again and again: {said}'
            elif scene['ends'] == 'waits':
                bench.until(lambda: any('No encuentro otro camino seguro' in s for s in said), 90, 'says that there is no way')
                place = world.x, world.y
                bench.spin(12.0)
                assert math.dist(place, (world.x, world.y)) < 0.1 and not steps_on_the_road(world), 'did not wait'
                world.blocks = []
            elif scene['ends'] == 'bypass':
                bench.until(lambda: world.phase == 'waiting' or world.phase == 'ready', 90, 'stops to look')
                assert not steps_on_the_road(world), BLIND
                if scene.get('car'):
                    bench.car = (world.x-22.0, 2.5, 4.0, 0.0)  # from behind, at 14 km/h
                    bench.until(lambda: any('Se acerca un vehículo' in s for s in said), 10, 'sees the car')
                    assert world.phase != 'ready'
                    bench.press('a')
                    bench.spin(1.0)
                    assert world.phase == 'waiting' and not steps_on_the_road(world), 'went in front of a car'
                bench.until(lambda: world.phase == 'ready', 60, 'offer')
                place = world.x, world.y
                bench.spin(3.0)
                assert math.dist(place, (world.x, world.y)) < 0.05, BLIND
                allow()
            elif scene['ends'] == 'zebras':
                for k, z in enumerate(scene['zebras']):
                    bench.until(lambda: world.phase == 'waiting', 120, f'kerb of crossing {k+1}')
                    bench.spin(4.0)
                    assert world.phase == 'waiting', 'crosses without seeing far'
                    bench.car, bench.car_track, bench.car_stops = (z+24.0, 3.2, -7.0, 0.0), [], z+4.5
                    allow()
                    bench.until(lambda: world.phase == 'clear', 60, 'other side')
                    bench.car = None
            elif scene['ends'] == 'too high':  # it could not go up at the other side: nobody presses anything
                bench.until(lambda: any('bordillo es muy alto' in s for s in said), 90, 'measures the kerb')
                bench.until(lambda: any('no he podido' in s for s in said), 40, 'the end of the trip')
                bench.spin(3.0)
                assert still(world) and not steps_on_the_road(world) and world.phase != 'ready'
                print(f'{name}: PASS', json.dumps(dict(said=said), ensure_ascii=False), flush=True)
                return True
            elif scene['ends'] in ('refuses', 'gives up'):
                bench.until(lambda: world.phase == 'waiting', 90, 'first kerb')
                first = world.x
                bench.spin(3.0)
                bench.press('c')
                if scene['ends'] == 'gives up':
                    bench.until(lambda: any('No encuentro otro camino sin cruzar' in s for s in said), 30, 'no other way')
                    bench.until(lambda: world.phase == 'waiting', 90, 'the same kerb')
                    bench.press('c')
                    bench.until(lambda: 'Cancelado.' in said, 10, 'the end of the trip')
                    bench.spin(4.0)
                    assert still(world) and not steps_on_the_road(world)
                    print(f'{name}: PASS', json.dumps(dict(said=said), ensure_ascii=False), flush=True)
                    return True
                bench.until(lambda: world.phase == 'waiting' and abs(world.x-first) > 8.0, 120, 'the other crossing')
                assert not steps_on_the_road(world) and 'Cancelado.' not in said
                bench.spin(4.0)
                z = min(scene['zebras'], key=lambda z: abs(z-world.x))
                bench.car, bench.car_track, bench.car_stops = (z+24.0, 3.2, -7.0, 0.0), [], z+4.5
                allow()
            elif scene['ends'] == 'comes back':
                allow()
                bench.until(lambda: any('Volvemos a la acera' in s for s in said), 60, 'sees that it is too long')
                bench.until(lambda: any('No encuentro otro camino seguro' in s for s in said), 60, 'waits on the pavement')
                bench.spin(2.0)
                assert world.y < ROAD-0.2 and still(world), f'stays on the road: {world.y:.2f}'
                world.blocks = []
            elif scene['ends'] == 'stopped':  # emergency stop: nothing moves it but A
                bench.press('circle')
                bench.until(lambda: still(world), 2, 'stop')
                place = world.x, world.y
                bench.press('b')
                bench.spin(6.0)
                assert math.dist(place, (world.x, world.y)) < 0.05, 'moved with the emergency stop on'
                bench.press('b')
                bench.press('a')
            bench.until(arrived, 150, 'arrival')
            goal = (END, 6.0 if scene.get('other_side') else 0.0)
            error = math.dist((world.x, world.y), goal)
            road = steps_on_the_road(world)
            if scene['ends'] in ('nothing', 'waits', 'stopped') or scene['ends'] == 'jammed' and not permission:
                assert not road, f'on the road: {road[0]}'
            elif scene['ends'] == 'jammed':
                assert not road or road[0][0] > permission[0], BLIND
            else:
                assert road and permission and road[0][0] > permission[0], BLIND
            if scene.get('shift'):
                over = max(y for _, x, y, *_ in world.trace if 8.0 < x < 20.0)+0.165-(ROAD-scene['shift'])
                assert over < 0.02, f'{over:.2f} m of the body over the kerb'
            if scene.get('soon'):  # from the first step: it must not stand in front of it
                first = next(t for t, x, *_ in world.trace if x > 0.3)
                took = next(t for t, x, *_ in world.trace if x > END-1.5)-first
                assert took < scene['soon'], f'{took:.0f} s'
            if scene['ends'] == 'bypass':
                assert min(x for _, x, _ in road) > 5.5 and max(x for _, x, _ in road) < 13.0, 'a long way on the road'
                assert max(y for _, _, y in road) < ROAD+1.5, 'far from the kerb'
                assert any('Subimos a la acera' in s for s in said) and any('Bajamos a la calzada' in s for s in said)
                # Across the kerb at a clear angle, straight when going down: askew, the dog of Gazebo fell.
                over = [math.degrees(a[3]) % 360 for a, b in zip(world.trace, world.trace[1:]) if (a[2] < ROAD) != (b[2] < ROAD)]
                angles = [round(min(v % 180, 180-v % 180)) for v in over]
                assert len(angles) == 2 and angles[0] > 65 and angles[1] > 35, f'angles with the kerb: {angles}'
                back = [abs(y) for _, x, y, *_ in world.trace if 13.0 < x < 20.0]
                assert np.mean(back) < 0.3, f'{np.mean(back):.2f} m from the middle of the pavement after going back'
            if scene.get('zebras'):
                angles = [round(math.degrees(math.asin(abs(math.sin(b[3]))))) for a, b in zip(world.trace, world.trace[1:])
                          if (a[2] < ROAD) != (b[2] < ROAD) or (a[2] < FAR) != (b[2] < FAR)]
                assert min(angles) > 60, f'a blind person takes the direction from the dog, and it crosses askew: {angles}'
                assert all(min(abs(x-z) for z in scene['zebras']) < 1.7 for _, x, _ in road), 'out of the crossing'
            hits = min((np.hypot(max(x0-x, 0, x-x1), max(y0-y, 0, y-y1)) for _, x, y, *_ in world.trace
                        for x0, y0, x1, y1 in ([scene['block']] if scene['ends'] in ('bypass', 'zebras') else [])), default=9)
            assert error < 1.3, f'{error:.2f} m from the destination'
            print(f'{name}: PASS', json.dumps(dict(
                seconds=round(time.monotonic()-began), seconds_on_road=round(len(road)*0.02, 1), kerb_angles=angles if scene['ends'] == 'bypass' or scene.get('zebras') else [], final_error=round(error, 2),
                nearest=round(float(hits), 2), maps=bench.maps, said=said), ensure_ascii=False), flush=True)
            return True
        except (AssertionError, KeyboardInterrupt) as failure:
            print(f'{name}: FAIL {failure!r}', json.dumps(dict(said=said, x=world.x, y=world.y), ensure_ascii=False), flush=True)
            Path(f'/tmp/nico_cut_{name}.log').write_text(''.join(
                f'== {p.name}\n{p.read_text()[-9000:]}\n' for p in Path(directory).glob('*.log')))
            return False
        finally:
            if trace:
                Path(trace).write_text(json.dumps(dict(
                    scene=dict(scene, name=name), film=bench.film, said=said, end=END)))
            bench.close()
            bench.generator_executor.shutdown()


def main():
    chosen = [a for a in sys.argv[1:] if '=' not in a] or list(SCENES)
    trace = next((a.split('=')[1] for a in sys.argv[1:] if a.startswith('trace=')), None)
    server, good = mission.serve_routes(), []
    for name in chosen:
        rclpy.init()
        good.append(run(name, trace))
        rclpy.try_shutdown()
    if server:
        server.shutdown()
    print(f'{sum(good)}/{len(good)}')
    sys.exit(0 if all(good) else 1)


if __name__ == '__main__':
    main()
