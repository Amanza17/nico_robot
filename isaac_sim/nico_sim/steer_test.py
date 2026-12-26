"""Walk 10 m straight in Isaac (no camera) with one Nav2 parameter file: smoothness and false obstacles.

  python3 steer_test.py NAME OUTPUT_DIR PARAMS.yaml [camera] [crossings] [street]
"""
import json
import math
from pathlib import Path
import sys

from isaac_mission import Mission  # sets the DDS profile first
import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile

name, output, params = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3]).resolve()
mission = Mission(name, output, 90)
false_cells, places = [], []


def costmap(msg):
    """Nothing stands within 2 m of the straight line, so any lethal cell there is false."""
    grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
    y, x = np.nonzero(grid == 100)
    x = msg.info.origin.position.x+(x+.5)*msg.info.resolution
    y = msg.info.origin.position.y+(y+.5)*msg.info.resolution
    near = (np.abs(y) < 2) & (x > -2) & (x < 12)
    if mission.pose:
        places.append(np.column_stack((x[near]-mission.pose[0], y[near]-mission.pose[1])))
    if len(false_cells) % 4 == 0:
        np.save(output/f'{name}_map_{mission.now():05.1f}.npy', grid[::-1])
    false_cells.append((mission.now(), int(near.sum())))


result = {}
try:
    mission.isaac('--scene', 'out', *(() if 'camera' in sys.argv else ('--no-camera',)),
                  *(('--world', Path(__file__).with_name('calle_vacia.json')) if 'street' in sys.argv else ()), '--pose=0,0,0')
    mission.until(lambda: mission.pose, 90, 'pose')
    side = 600
    (output/'empty.pgm').write_bytes(b'P5\n%d %d\n255\n' % (side, side)+b'\xfe'*side*side)
    (output/'empty.yaml').write_text('image: empty.pgm\nresolution: 0.05\norigin: [-8.0, -15.0, 0.0]\n'
                                     'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    mission.run('nav2', 'ros2', 'launch', 'robot_nico', 'go2_isaac_nav2.launch.py', 'ring:=false', f"crossings:={'true' if 'crossings' in sys.argv else 'false'}",
                f'map:={output}/empty.yaml', f'params_file:={params}')
    mission.node.create_subscription(
        OccupancyGrid, '/global_costmap/costmap', costmap,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mission.until(mission.nav_ready, 100, 'Nav2')
    path = output/f'{name}.xml'
    path.write_text('<root BTCPP_format="4"><BehaviorTree ID="Go"><NavigateTo x="10" y="0" yaw="0.0" '
                    'frame_id="World" timeout="60.0"/></BehaviorTree></root>')
    start = mission.now()
    tree = mission.tree(path)
    mission.until(lambda: tree.poll() is not None or mission.pose[3] < .18, 200, 'goal')
    track = np.array([p for p in mission.path if p[0] >= start])
    turn = np.array([c for c in mission.commands if c[0] >= start and (c[1] or c[2])])
    moving = track[(track[:, 1] > 1) & (track[:, 1] < 9)]
    result = dict(success=math.dist(mission.pose[:2], (10, 0)) < .7, seconds=mission.now()-start,
                  lateral_rms=float(np.sqrt((moving[:, 2]**2).mean())), yaw_rms=float(np.sqrt((moving[:, 3]**2).mean())),
                  turn_rms=float(np.sqrt((turn[:, 2]**2).mean())), saturated=float((np.abs(turn[:, 2]) > 1.2).mean()),
                  sign_changes_per_s=float((np.diff(np.sign(turn[:, 2])) != 0).sum()/(mission.now()-start)),
                  false_cells_max=max(n for t, n in false_cells if t >= start),
                  false_cells_mean=float(np.mean([n for t, n in false_cells if t >= start])))
finally:
    mission.close(**result)
np.save(output/f'{name}_cells.npy', np.concatenate(places))
print(name, json.dumps(result))
