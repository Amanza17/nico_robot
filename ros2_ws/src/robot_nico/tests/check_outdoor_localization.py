"""Smoke test with synthetic Isaac TF and the installed ROS localization nodes."""
import math
import os
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('localization_smoke_test')
    broadcaster = TransformBroadcaster(node)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    received = {}
    fixes = []
    gps_pub = node.create_publisher(Point, '/gps_location', 10)
    gps_sub = node.create_subscription(NavSatFix, '/outdoor/gps/fix', fixes.append, 10)
    subscriptions = [node.create_subscription(Odometry, topic,
        lambda msg, key=topic: received.__setitem__(key, msg), 10) for topic in (
            '/outdoor/input/odom', '/outdoor/odometry/local',
            '/outdoor/odometry/global', '/outdoor/odometry/gps')]
    with tempfile.TemporaryFile(mode='w+') as output:
        process = subprocess.Popen(['ros2', 'launch', 'robot_nico', 'outdoor_localization.launch.py',
                                    'use_sim_time:=false'], stdout=output, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        start = time.monotonic()
        try:
            while time.monotonic() - start < 18:
                elapsed = time.monotonic() - start
                # Change the external GPS after capture: it must not reset the datum.
                gps_pub.publish(Point(x=-2.464, y=41.763 if not fixes else 42.0))
                tf = TransformStamped()
                tf.header.stamp = node.get_clock().now().to_msg()
                tf.header.frame_id = 'World'
                tf.child_frame_id = 'base'
                tf.transform.translation.x = elapsed * 0.05
                tf.transform.translation.y = elapsed * 0.05
                tf.transform.rotation.z = math.sin(math.pi / 8)
                tf.transform.rotation.w = math.cos(math.pi / 8)
                broadcaster.sendTransform(tf)
                rclpy.spin_once(node, timeout_sec=0.03)
                if elapsed > 8 and len(received) == 4 and buffer.can_transform(
                        'utm', 'outdoor_base', rclpy.time.Time()):
                    break
            assert len(received) == 4, f'Missing odometry outputs: {list(received)}'
            assert fixes and abs(fixes[0].latitude - 41.763) < 1e-6
            assert abs(fixes[-1].latitude - 41.763) < 0.001
            assert abs(fixes[0].longitude + 2.464) < 1e-6
            raw = received['/outdoor/input/odom'].twist.twist.linear
            assert abs(raw.y) < 0.001 and raw.x > 0.05, raw
            tf = buffer.lookup_transform('utm', 'outdoor_base', rclpy.time.Time())
            assert abs(tf.transform.translation.x) > 10000
            assert abs(tf.transform.translation.y) > 10000
            for msg in received.values():
                assert all(math.isfinite(x) for x in msg.pose.covariance)
            print('PASS: odom + GPS fusion, body-frame velocities, and utm -> outdoor_base TF')
        except Exception:
            output.seek(0)
            print(output.read()[-12000:])
            raise
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
