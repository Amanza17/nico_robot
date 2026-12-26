"""Send velocity steps on simulated time and compare them with the measured motion.

Usage: python3 calibrate_gait.py OUTPUT.json   (scene and gait controller already running)
"""
import json
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage

STEPS = [(0, 0)] + [(v, 0) for v in (.2, .4, .6, .8)] + [(0, 0)] + [(0, w) for w in (.4, .8, 1.2, -.8)] + [(.4, .5), (0, 0)]
LENGTH = 4.0

rclpy.init()
node = rclpy.create_node('gait_calibration', parameter_overrides=[Parameter('use_sim_time', value=True)])
publisher = node.create_publisher(Twist, '/cmd_vel', 10)
poses = []


def tf(msg):
    for t in msg.transforms:
        if t.child_frame_id == 'base' and t.header.frame_id == 'World':
            q = t.transform.rotation
            poses.append((t.header.stamp.sec+t.header.stamp.nanosec/1e9, t.transform.translation.x,
                          t.transform.translation.y, t.transform.translation.z,
                          math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))))


node.create_subscription(TFMessage, '/tf', tf, 50)
start = None
result = []
while True:
    rclpy.spin_once(node, timeout_sec=0.02)
    if not poses:
        continue
    start = start or poses[-1][0]
    k = int((poses[-1][0]-start)/LENGTH)
    if k >= len(STEPS):
        break
    message = Twist()
    message.linear.x, message.angular.z = map(float, STEPS[k])
    publisher.publish(message)
data = np.array(poses)
yaw = np.unwrap(data[:, 4])
for k, (v, w) in enumerate(STEPS):
    part = (data[:, 0] > start+k*LENGTH+1.0) & (data[:, 0] < start+(k+1)*LENGTH)
    t, x, y, h = data[part, 0], data[part, 1], data[part, 2], yaw[part]
    dt = np.diff(t)
    keep = dt > 0
    forward = (np.diff(x)*np.cos(h[:-1])+np.diff(y)*np.sin(h[:-1]))[keep].sum()/dt[keep].sum()
    result.append(dict(v=v, w=w, measured_v=float(forward), measured_w=float((h[-1]-h[0])/(t[-1]-t[0])),
                       height=float(data[part, 3].mean())))
    print(f'v={v:.1f} w={w:.1f} -> v={forward:.2f} w={result[-1]["measured_w"]:.2f} z={result[-1]["height"]:.2f}')
json.dump(result, open(sys.argv[1], 'w'), indent=1)
