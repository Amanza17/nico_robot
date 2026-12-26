"""The map must not turn with the heading that Nico has when it starts.

  python3 check_start_heading.py

Starts only the localization, with Nico standing still at several headings and 6 m away from where the
simulator was opened, and compares its pose in UTM with the true one."""
import math
import os
import signal
import subprocess
import sys
import time

from geometry_msgs.msg import Point, TransformStamped
from pyproj import Transformer
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

LAT, LON = 40.3005840, -3.8391200
X, Y = -6.0, 1.0


def start(node, yaw, seconds=11.0):
    process = subprocess.Popen(['ros2', 'launch', 'robot_nico', 'outdoor_localization.launch.py',
                                'use_sim_time:=false'], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, start_new_session=True)
    broadcaster, buffer = TransformBroadcaster(node), Buffer()
    TransformListener(buffer, node)
    gps = node.create_publisher(Point, '/gps_location', 10)
    # The simulator says where its origin is, not where Nico is.
    world = node.create_publisher(Point, '/nico/sim/world_gps', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    world.publish(Point(x=LON, y=LAT))
    begin = time.monotonic()
    try:
        while time.monotonic()-begin < seconds:
            gps.publish(Point(x=LON, y=LAT))
            tf = TransformStamped()
            tf.header.stamp = node.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = 'World', 'base'
            tf.transform.translation.x, tf.transform.translation.y = X, Y
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
            broadcaster.sendTransform(tf)
            rclpy.spin_once(node, timeout_sec=0.03)
        try:
            pose = buffer.lookup_transform('utm', 'outdoor_base', rclpy.time.Time()).transform
        except TransformException:
            return None
    finally:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
    turn = 2*math.atan2(pose.rotation.z, pose.rotation.w)-yaw
    turn = math.degrees(math.atan2(math.sin(turn), math.cos(turn)))
    east, north = Transformer.from_crs(4326, 25830, always_xy=True).transform(LON, LAT)
    return turn, math.hypot(pose.translation.x-east-X, pose.translation.y-north-Y)


def main():
    rclpy.init()
    good = True
    for degrees in (-177, -87, 100, 45):
        node = rclpy.create_node('check_start_heading')
        result = start(node, math.radians(degrees))
        node.destroy_node()
        fine = result is not None and abs(result[0]) < 2.0 and result[1] < 1.0
        good &= fine
        print('PASS' if fine else 'FAIL', f'heading {degrees}:',
              'no pose' if result is None else f'turned {result[0]:.1f} degrees, {result[1]:.1f} m away', flush=True)
    sys.exit(not good)


if __name__ == '__main__':
    main()
