"""Run a complete mission in Isaac with the real perception, Nav2 and trees, and record it.

  python3 isaac_mission.py NAME OUTPUT_DIR --object "una silla" [--pose x,y,yaw]
  python3 isaac_mission.py NAME OUTPUT_DIR --guided '[["up", 8], ["left", 5], ["", 2]]'
  python3 isaac_mission.py NAME OUTPUT_DIR --street street.json   crossing with cars and light
Source ROS and ros2_ws first. Speech services are replaced by a recorder.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

os.environ.pop('FASTDDS_BUILTIN_TRANSPORTS', None)
os.environ.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', str(  # clouds of 4.5 MB
    Path(__file__).resolve().parents[2]/'ros2_ws/src/robot_nico/config/fastdds_big_clouds.xml'))
import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Joy
from simple_hri_interfaces.srv import Speech
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

GAIT_SETUP = Path(__file__).resolve().parents[2]/'ros2_ws/install/local_setup.bash'
HERE = Path(__file__).parent


class Mission:
    def __init__(self, name, output, limit):
        self.name, self.output, self.limit = name, Path(output), limit
        self.output.mkdir(parents=True, exist_ok=True)
        rclpy.init()
        self.node = rclpy.create_node('mission_recorder',
                                      parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.pose, self.path, self.said, self.commands, self.states = None, [], [], [], []
        self.processes, self.debug = [], {}
        n = self.node
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, n)
        n.create_subscription(TFMessage, '/tf', self.tf, 50)
        n.create_subscription(Twist, '/cmd_vel', lambda m: self.commands.append(
            (self.now(), m.linear.x, m.angular.z)), 10)
        n.create_subscription(String, '/nico/motion/state', self.state, 10)
        n.create_service(Speech, '/tts_service', self.speak)
        self.stop_file = self.output/f'{name}.stop'
        self.stop_file.unlink(missing_ok=True)

    def now(self):
        return self.node.get_clock().now().nanoseconds/1e9

    def tf(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == 'base' and t.header.frame_id == 'World':
                q, p = t.transform.rotation, t.transform.translation
                self.pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)), p.z)
                self.path.append((t.header.stamp.sec+t.header.stamp.nanosec/1e9, *self.pose))

    def state(self, msg):
        data = json.loads(msg.data)
        if not self.states or self.states[-1][1:] != (data['owner'], data['limit']):
            self.states.append((self.now(), data['owner'], data['limit']))

    def speak(self, request, response):
        self.said.append((round(self.now(), 1), request.text))
        print(f'[{self.now():.1f}] Nico: {request.text}', flush=True)
        response.success = True
        return response

    def watch(self, topic, every=1.0):
        """Keep periodic pictures of an image topic."""
        folder = self.output/self.name
        folder.mkdir(exist_ok=True)
        last = [-1e9]

        def save(msg):
            if self.now()-last[0] < every:
                return
            last[0] = self.now()
            channels = len(msg.data)//(msg.height*msg.width)
            array = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, channels)
            if msg.encoding.startswith('rgb'):
                array = array[:, :, 2::-1]
            cv2.imwrite(str(folder/f'{topic.strip("/").replace("/", "_")}_{self.now():07.1f}.jpg'), array)
        self.node.create_subscription(Image, topic, save, qos_profile_sensor_data)

    def run(self, name, *command):
        log = open(self.output/f'{self.name}_{name}.log', 'w')
        process = subprocess.Popen([str(c) for c in command], stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        self.processes.append(process)
        return process

    def isaac(self, *arguments):
        self.run('isaac', HERE/'run_scene.sh', '--video', self.output/f'{self.name}.mp4',
                 '--trajectory', self.output/f'{self.name}.npz', '--stop-file', self.stop_file,
                 '--seconds', self.limit, *arguments)
        # The walking controller lives in another workspace; load it here so no terminal can forget it.
        gait = self.run('gait', 'bash', '-c', f'source "{GAIT_SETUP}" && '
                        'exec ros2 launch go2_cmdvel_controller controller.launch.py')
        self.spin(3.0)
        if gait.poll() is not None:
            raise RuntimeError(f'The walking controller did not start: see {self.name}_gait.log')

    def spin(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def until(self, condition, wall, what):
        begin = time.monotonic()
        while time.monotonic()-begin < wall:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if condition():
                return
            if self.processes[0].poll() is not None:
                raise RuntimeError(f'Isaac finished before: {what}')
        raise TimeoutError(f'{what}; pose={self.pose} said={self.said[-3:]}')

    def nav_ready(self):
        client = self.__dict__.setdefault('_nav', self.node.create_client(GetState, '/bt_navigator/get_state'))
        if not client.service_is_ready():
            return False
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
        return future.done() and future.result().current_state.id == 3

    def tree(self, xml, **parameters):
        prefix = get_package_prefix('social_bt_nodes')
        arguments = [f'bt_xml:={xml}', f'plugin_list:=["{prefix}/lib/libsocial_bt_nodes_plugin.so"]',
                     'use_sim_time:=true', *(f'{k}:={v}' for k, v in parameters.items())]
        return self.run('bt', f'{prefix}/lib/social_bt_nodes/social_bt_nodes_main', '--ros-args',
                        *(x for a in arguments for x in ('-p', a)))

    def close(self, **extra):
        self.stop_file.touch()
        try:
            self.processes[0].wait(timeout=30)
        except subprocess.TimeoutExpired:
            pass
        for p in reversed(self.processes):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
        for p in self.processes:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        self.stop_file.unlink(missing_ok=True)
        json.dump(dict(name=self.name, path=self.path[::3], said=self.said, commands=self.commands[::3],
                       states=self.states, **extra), open(self.output/f'{self.name}.json', 'w'))
        rclpy.try_shutdown()


def search(mission, a, result, begin):
    mission.isaac('--scene', 'in', f'--pose={a.pose}', *([f'--chase={a.chase}'] if a.chase else []))
    mission.until(lambda: mission.pose, 90, 'Isaac publishes the robot pose')
    mission.run('nav2', 'ros2', 'launch', 'robot_nico', 'go2_isaac_nav2.launch.py', 'ring:=false')
    mission.run('objects', 'ros2', 'launch', 'robot_nico', 'object_perception.launch.py')
    mission.watch('/nico/objects/debug_image')
    mission.until(mission.nav_ready, 150, 'Nav2 active')
    start = mission.now()
    print('mission starts at', round(start, 1), 'wall', round(time.monotonic()-begin), flush=True)
    xml = Path(get_package_share_directory('robot_nico'))/'behaviors/debug_object_navigation.xml'
    tree = mission.tree(xml, target_object=a.object)
    mission.until(lambda: tree.poll() is not None or mission.pose[3] < 0.18,
                  a.wall-(time.monotonic()-begin)-45, 'mission finished')
    result.update(start=start, end=mission.now(), fell=mission.pose[3] < 0.18,
                  success=any('Hemos llegado' in t for _, t in mission.said))
    try:
        t = mission.buffer.lookup_transform('World', 'nico_target_object',
                                            rclpy.time.Time()).transform.translation
        result.update(object=(t.x, t.y, t.z), final=mission.pose[:3])
    except Exception as error:  # pylint: disable=broad-except
        print('no object frame:', error)


def crossing(mission, a, result, begin):
    """Walk to a goal across the road; the person confirms 1.5 s after each "ready"."""
    street = json.loads(Path(a.street).read_text())
    side = 600  # empty 30 x 30 m map: the street is not in it, as in a new place
    (mission.output/'empty.pgm').write_bytes(b'P5\n%d %d\n255\n' % (side, side)+b'\xfe'*side*side)
    (mission.output/'empty.yaml').write_text(
        'image: empty.pgm\nresolution: 0.05\norigin: [-8.0, -15.0, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    phases, ready, observations = [], [None], []

    def phase(msg):
        if not phases or phases[-1][1] != msg.data:
            phases.append((mission.now(), msg.data))
            print(f'[{mission.now():.1f}] phase {msg.data} x={mission.pose[0]:.2f}', flush=True)
        ready[0] = (ready[0] or mission.now()) if msg.data == 'ready' else None

    def observe(msg):
        data = json.loads(msg.data)
        observations.append((mission.now(), data.get('signal'), data.get('crosswalk_confirmed'),
                             data.get('crosswalk_distance'), mission.pose[0], data.get('crossing_length'),
                             data.get('signal_distance'), data.get('raw_signal'), data.get('blinking'),
                             data.get('blink_samples')))
    mission.node.create_subscription(String, '/nico/crossing/phase', phase, 10)
    mission.node.create_subscription(String, '/nico/crossing/observation', observe, 10)
    traffic = open(mission.output/f'{mission.name}_vehicles.jsonl', 'w')
    mission.node.create_subscription(String, '/nico/crossing/vehicles',
                                     lambda m: traffic.write(m.data+'\n'), 10)
    control = mission.node.create_publisher(String, '/nico/control', 10)
    mission.isaac('--scene', 'out', f'--pose={a.pose}', '--world', Path(a.street).resolve(),
                  f"--chase={a.chase or '-3.4,-2.0,2.0'}")
    mission.until(lambda: mission.pose, 90, 'Isaac publishes the robot pose')
    mission.run('nav2', 'ros2', 'launch', 'robot_nico', 'go2_isaac_nav2.launch.py', 'ring:=false',
                'crossings:=true', f'map:={mission.output}/empty.yaml')
    mission.watch('/nico/crossing/debug_image', 0.5)
    mission.until(mission.nav_ready, 150, 'Nav2 active')
    mission.until(lambda: phases, 60, 'crossing supervisor')
    start = mission.now()
    print('mission starts at', round(start, 1), 'wall', round(time.monotonic()-begin), flush=True)
    x, y = map(float, a.goal.split(','))
    path = mission.output/'go.xml'
    path.write_text(f'<root BTCPP_format="4"><BehaviorTree ID="Go"><NavigateTo x="{x}" y="{y}" '
                    'yaw="0.0" frame_id="World" timeout="200.0"/></BehaviorTree></root>')
    tree = mission.tree(path)
    presses = []

    def step():
        if ready[0] is not None and mission.now()-ready[0] > 1.5 and \
                (not presses or mission.now()-presses[-1] > 2.0):
            presses.append(mission.now())
            print(f'[{mission.now():.1f}] person presses A', flush=True)
            control.publish(String(data='confirm'))
        return tree.poll() is not None or mission.pose[3] < 0.18
    try:
        mission.until(step, a.wall-(time.monotonic()-begin)-45, 'mission finished')
    finally:
        result.update(start=start, end=mission.now(), fell=mission.pose[3] < 0.18, phases=phases,
                      presses=presses, observations=observations, street=street,
                      final=mission.pose[:3], target='cruce')
    result['success'] = math.dist(mission.pose[:2], (x, y)) < 0.7


def guided(mission, a, result, begin):
    """The person steers with the ring: mode button, then each direction held for some seconds."""
    ring = dict(axes=(0.0, 0.0), pressed=())
    joy = mission.node.create_publisher(Joy, '/nico/ring/joy', 10)
    script = json.loads(a.guided)  # [["up", 8], ["left", 6], ["", 2], ["stop", 2]]
    axes = {'up': (0.0, 1.0), 'down': (0.0, -1.0), 'left': (1.0, 0.0), 'right': (-1.0, 0.0)}
    buttons = {'mode': (0,), 'stop': (6,), 'confirm': (4, 9)}
    mission.isaac('--scene', 'in', f'--pose={a.pose}', '--no-camera', f'--chase={a.chase or "-2.4,-1.2,2.2"}')
    mission.until(lambda: mission.pose, 90, 'Isaac publishes the robot pose')
    mission.run('nav2', 'ros2', 'launch', 'robot_nico', 'go2_isaac_nav2.launch.py', 'ring:=false')
    mission.node.create_timer(0.02, lambda: joy.publish(Joy(
        axes=list(ring['axes']), buttons=[int(i in ring['pressed']) for i in range(12)])))
    mission.until(mission.nav_ready, 150, 'Nav2 active')
    mission.spin(2)
    start, marks = mission.now(), []
    for name, seconds in [['mode', 1.0], *script]:
        ring['axes'], ring['pressed'] = axes.get(name, (0.0, 0.0)), buttons.get(name, ())
        begin_step, before = mission.now(), mission.pose
        print(f'[{begin_step:.1f}] {name or "release"} at ({before[0]:.2f}, {before[1]:.2f})', flush=True)
        if name in buttons:
            mission.until(lambda: mission.now()-begin_step > 0.3, 30, name)
            ring['pressed'] = ()
        mission.until(lambda: mission.now()-begin_step > seconds or mission.pose[3] < 0.18, 120, name)
        marks.append((begin_step, name, before[:3], mission.pose[:3]))
        if mission.pose[3] < 0.18:
            break
    result.update(start=start, end=mission.now(), fell=mission.pose[3] < 0.18, marks=marks,
                  success=mission.pose[3] > 0.18, target='pseudo-guiado')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('name')
    parser.add_argument('output')
    parser.add_argument('--street', default='')
    parser.add_argument('--goal', default='13,0')
    parser.add_argument('--object', default='una silla')
    parser.add_argument('--pose', default='0,0,0')
    parser.add_argument('--limit', type=float, default=150)
    parser.add_argument('--wall', type=float, default=560)
    parser.add_argument('--guided', default='', help='JSON list of [direction or button, seconds]')
    parser.add_argument('--chase', default='')
    a = parser.parse_args()
    mission = Mission(a.name, a.output, a.limit)
    result = dict(success=False, target=a.object)
    begin = time.monotonic()
    try:
        if a.street:
            crossing(mission, a, result, begin)
        elif a.guided:
            guided(mission, a, result, begin)
        else:
            search(mission, a, result, begin)
    except Exception as error:  # pylint: disable=broad-except
        result['error'] = str(error)
    finally:
        mission.close(**result)
    print(json.dumps(result), flush=True)
    os._exit(0)  # DDS sometimes hangs while the interpreter closes


if __name__ == '__main__':
    main()
