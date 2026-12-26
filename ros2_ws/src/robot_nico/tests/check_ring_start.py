"""The ring may arrive before the simulator's first /clock; that must not look like a lost ring.

  ROS_DOMAIN_ID=60 python3 check_ring_start.py
"""
import json
import os
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Joy
from std_msgs.msg import String

rclpy.init()
node, states = rclpy.create_node('ring_start'), []
joy = node.create_publisher(Joy, '/nico/ring/joy', 10)
clock = node.create_publisher(Clock, '/clock', 10)
node.create_subscription(String, '/nico/motion/state', lambda m: states.append(json.loads(m.data)), 10)
gate = subprocess.Popen(['ros2', 'run', 'robot_nico', 'motion_gate.py', '--ros-args', '-p', 'use_sim_time:=true',
                         '-p', f'ring_config:={get_package_share_directory("robot_nico")}/config/ring_joystick.yaml'],
                        start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def play(seconds, sim=None, ring=True):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        if ring:
            joy.publish(Joy(axes=[0.0, 0.0], buttons=[0]*12))
        if sim is not None:
            now = sim+seconds-(end-time.monotonic())
            clock.publish(Clock(clock=rclpy.time.Time(seconds=now).to_msg()))
        rclpy.spin_once(node, timeout_sec=0.02)


try:
    limit = time.monotonic()+15
    while joy.get_subscription_count() == 0 and time.monotonic() < limit:
        play(0.1)
    play(1.5)               # ring without clock
    play(0.3, sim=20.0, ring=False)  # the simulator was already at 20 s; 0.3 s is a normal gap
    play(2.0, sim=20.3)
    assert states and not states[-1]['estop'], f'stopped at the start: {states[-1:]}'
    play(1.5, sim=22.3, ring=False)
    assert states[-1]['stop_reason'] == 'ring_lost', 'a ring that is really lost must still stop the robot'
    print('ring_start: PASS')
finally:
    os.killpg(gate.pid, signal.SIGINT)
    gate.wait(10)
    rclpy.shutdown()
