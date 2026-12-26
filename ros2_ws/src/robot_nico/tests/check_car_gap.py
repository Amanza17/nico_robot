"""Passing cars that are not in the map, with the real Nav2 and the outdoor parameters.

  ROS_DOMAIN_ID=61 python3 check_car_gap.py [parameters.yaml] [guided] [scene ...]
With 'guided' there is no destination: the person holds the joystick forward.
A 7 m wide street with the cost of the outdoor maps; no physics engine. Scenes in SCENES.
'lamp' goes alone: a pavement of 1.25 m between a wall and the road, with a lamp post, as in Loranca.
"""
import json
import math
from pathlib import Path
import sys
import tempfile

import numpy as np
from ament_index_python.packages import get_package_share_directory
import rclpy
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Path as Plan
from std_msgs.msg import String

import check_closed_loop as loop

GOAL = 10.6
# Boxes x0, y0, x1, y1. The street goes from y = -3.5 to 3.5 and the dog walks along y = 0.
SCENES = dict(
    empty=[],
    centre=[(3.0, -0.9, 7.3, 0.9)],          # stopped right in front
    narrow=[(3.0, -3.5, 7.3, 2.2)],          # 1.3 m left on one side
    two=[(2.5, -3.0, 4.3, 0.6), (6.3, -0.6, 8.1, 3.0)],  # one after the other: a zigzag
    oncoming=None,                           # comes towards the dog and stops 2.5 m away
    trap=None,                               # the same, with 1 m left beside a kerb and 2.9 m on the other side
    tie=[(3.0, -0.9, 7.3, 0.9), (0.0, 2.5, 12.0, 3.5), (0.0, -3.5, 12.0, -2.5)],  # both sides cost the same
    inside=[(0.0, 2.25, 12.0, 3.5), (3.0, -0.6, 7.3, 1.2)])  # already between that car and the kerb, askew
POST = (3.9, -0.12, 4.14, 0.12)
LAMP = [POST, (-3.0, 0.76, 14.0, 0.9)]  # the road starts at y = -0.6 and only the map knows it
ROAD = -0.6
KERB = (0.0, 2.25, 12.0, 3.5)
START = dict(inside=(4.0, 1.72, 0.52))
CAR = (4.3, 1.8)


class Street(loop.World):
    def __init__(self, rooms):
        super().__init__(rooms)
        self.boxes, self.kerb, self.car, self.speed = [], [], None, 0.0
        self.limits, self.sides = [], []
        self.create_subscription(String, '/nico/motion/state', lambda m: self.limits.append(
            json.loads(m.data)['limit']), 10)
        self.create_subscription(Plan, '/plan', self.plan, 10)

    def plan(self, msg):
        if self.boxes and msg.poses:
            y = [p.pose.position.y for p in msg.poses if self.boxes[0][0] < p.pose.position.x < self.boxes[0][2]]
            if y and (not self.sides or self.sides[-1] != (np.mean(y) > np.mean(self.boxes[0][1::2]))):
                self.sides.append(bool(np.mean(y) > np.mean(self.boxes[0][1::2])))

    def step(self):
        super().step()
        if self.car is not None:
            if self.car-self.x > 2.5+0.42:
                self.car -= 1.5*0.02
            self.boxes = [(self.car, 0.3-CAR[1]/2, self.car+CAR[0], 0.3+CAR[1]/2), *self.kerb]

    def occupied(self, x, y):
        hit = super().occupied(x, y)
        # The edge of a car is not the same in every turn of a LiDAR.
        noise = 0.01 if self.boxes == LAMP else 0.05
        x, y = x+np.random.normal(0.0, noise), y+np.random.normal(0.0, noise)
        for x0, y0, x1, y1 in self.boxes:
            hit |= (x > x0) & (x < x1) & (y > y0) & (y < y1)
        return hit

    def clearance(self):
        """Metres from the body of the dog to the nearest car."""
        edge = np.array([(a, b) for a in np.linspace(-.42, .42, 9) for b in (-.22, .22)])
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = self.x+c*edge[:, 0]-s*edge[:, 1], self.y+s*edge[:, 0]+c*edge[:, 1]
        return min((float(np.hypot(np.maximum(np.maximum(x0-x, x-x1), 0), np.maximum(np.maximum(y0-y, y-y1), 0)).min())
                    for x0, y0, x1, y1 in self.boxes), default=math.inf)


def street_map(_):
    grid = np.zeros((loop.SIZE, loop.SIZE), bool)
    grid[:70] = grid[210:] = True  # y beyond 3.5 m
    grid[:, :3] = grid[:, -3:] = True
    return grid


def pavement_map(_):
    grid = np.zeros((loop.SIZE, loop.SIZE), bool)
    y = loop.ORIGIN[1]+(np.arange(loop.SIZE)+0.5)*loop.RES
    grid[(y > 0.76) | (y < ROAD)] = True
    return grid


def run(bench, scene, guided=False, limit=45):
    world = bench.world
    world.x, world.y, world.yaw = START.get(scene, (0.0, 0.0, 0.0))
    world.v = world.w = 0.0
    world.car = 11.0 if SCENES.get(scene, ()) is None else None
    world.kerb = [KERB] if scene == 'trap' else []
    world.boxes = LAMP if scene == 'lamp' else SCENES[scene] or []
    for name in ('global', 'local'):
        client = world.create_client(ClearEntireCostmap, f'/{name}_costmap/clear_entirely_{name}_costmap')
        client.wait_for_service(5)
        rclpy.spin_until_future_complete(world, client.call_async(ClearEntireCostmap.Request()), timeout_sec=3)
    bench.spin(1.0)
    world.trace.clear(), world.limits.clear(), world.sides.clear()
    if guided:
        world.said.clear()
        if world.owner != 'guided':  # b changes from one mode to the other
            bench.press('b')
        world.axes = (0.0, 1.0)
    else:
        tree = bench.tree(loop.navigate_tree(bench.directory, GOAL, 0.0, timeout=float(limit)))
    closest, road = math.inf, 0.0

    def finished():
        nonlocal closest, road
        closest = min(closest, world.clearance())
        road = min(road, world.y-0.22*abs(math.cos(world.yaw))-0.42*abs(math.sin(world.yaw)))
        return world.x > GOAL-1.5 if guided else tree.poll() is not None
    try:
        seconds, done = bench.until(finished, limit+3, scene), guided or math.hypot(world.x-GOAL, world.y) < 0.6
    except AssertionError:
        seconds, done = limit, False
        if not guided:
            loop.os.killpg(tree.pid, loop.signal.SIGINT)
    if guided:
        world.axes = (0.0, 0.0)
        bench.spin(0.5)
        bench.press('c')
    begin = next((k for k, s in enumerate(world.trace) if s[4] > 0.1), 0)
    moving = world.trace[begin:]
    still = sum(b[0]-a[0] for a, b in zip(moving, moving[1:]) if abs(b[4]) < 0.05 and b[1] < GOAL-0.5)
    count = {k or 'free': round(world.limits.count(k)/max(1, len(world.limits)), 2) for k in sorted(set(world.limits))}
    turns = sum(abs(b[3]-a[3]) for a, b in zip(moving, moving[1:]))
    print(f'{scene:9} {"arrived" if done else "NOT ARRIVED"} {seconds:5.1f} s, standing {still:4.1f} s, '
          f'closest {closest:.2f} m, turned {math.degrees(turns):.0f} deg, changes of side {max(0, len(world.sides)-1)}, brake {count}'
          + (f', {max(0.0, ROAD-road):.2f} m over the road' if scene == 'lamp' else '')
          + (f' said {world.said}' if guided else ''), flush=True)
    return done and closest > 0.0


def main():
    default = Path(get_package_share_directory('robot_nico'))/'config/go2_isaac_outdoor_nav2_params.yaml'
    files = [a for a in sys.argv[1:] if a.endswith('.yaml')]
    scenes = ['lamp'] if 'lamp' in sys.argv else [a for a in sys.argv[1:] if a in SCENES] or list(SCENES)
    walk = scenes == ['lamp']
    floor = pavement_map if walk else street_map
    loop.World, loop.build_map = Street, (lambda _: np.zeros((loop.SIZE, loop.SIZE), bool)) if walk else street_map
    rclpy.init()
    with tempfile.TemporaryDirectory() as directory:
        folder = Path(directory)
        # Outdoor maps give the road a cost of 118 of 254, which hides the soft edge of the obstacles.
        coarse = 1  # 5 cm per cell, as outdoor maps have
        image = np.where(floor(None)[::coarse, ::coarse][::-1], 0, 243 if walk else 136).astype(np.uint8)
        (folder/'road.pgm').write_bytes(b'P5\n%d %d\n255\n' % image.shape + image.tobytes())
        (folder/'road.yaml').write_text(
            f'image: road.pgm\nresolution: {loop.RES*coarse}\norigin: [{loop.ORIGIN[0]}, {loop.ORIGIN[1]}, 0.0]\n'
            'mode: scale\nnegate: 0\noccupied_thresh: 0.99\nfree_thresh: 0.01\n')
        bench = loop.Bench(directory, launch_arguments=(
            f'map:={folder}/road.yaml', f'params_file:={files[0] if files else default}'))
        try:
            good = [run(bench, scene, 'guided' in sys.argv) for scene in scenes]
        finally:
            bench.close()
    sys.exit(0 if all(good) else 1)


if __name__ == '__main__':
    main()
