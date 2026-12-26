"""Verify map loading and Nav2 activation without sending a movement goal."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('outdoor_nav2_smoke_test')
    broadcaster = TransformBroadcaster(node)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    maps = []
    sub = node.create_subscription(OccupancyGrid, '/map', maps.append,
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    # Isaac publishes the world origin here (x = longitude, y = latitude).
    origin = node.create_publisher(Point, '/gps_location', 10)
    processes = []
    with tempfile.TemporaryDirectory() as tmp, tempfile.TemporaryFile(mode='w+') as output:
        def launch(name, *args):
            p = subprocess.Popen(['ros2', 'launch', 'robot_nico', name,
                                  'use_sim_time:=false', *args], stdout=output,
                                  stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(p)
        launch('outdoor_localization.launch.py')
        start = time.monotonic()
        started_nav = False
        futures = None
        next_poll = 0.0
        try:
            while time.monotonic() - start < 45:
                msg = TransformStamped()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = 'World'
                msg.child_frame_id = 'base'
                msg.transform.rotation.w = 1.0
                broadcaster.sendTransform(msg)
                origin.publish(Point(x=-3.837774, y=40.298871))
                rclpy.spin_once(node, timeout_sec=0.03)
                if not started_nav and buffer.can_transform('utm', 'outdoor_base', rclpy.time.Time()):
                    tf = buffer.lookup_transform('utm', 'outdoor_base', rclpy.time.Time())
                    x, y = tf.transform.translation.x, tf.transform.translation.y
                    (Path(tmp) / 'map.pgm').write_bytes(b'P5\n80 80\n255\n' + bytes([254]) * 6400)
                    path = Path(tmp) / 'map.yaml'
                    path.write_text(f'image: map.pgm\nresolution: 0.25\norigin: [{x-10}, {y-10}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n')
                    launch('debug_outdoor_route.launch.py', f'map:={path}')
                    started_nav = True
                if started_nav and time.monotonic() >= next_poll:
                    next_poll = time.monotonic() + 1.0
                    logs = os.pread(output.fileno(), 200000, 0)
                    if b'Nav2 ready.' in logs and maps and buffer.can_transform('utm', 'base', rclpy.time.Time()):
                        assert maps[-1].header.frame_id == 'outdoor_grid'
                        assert maps[-1].info.width == 80
                        print('PASS: first map in UTM, Isaac TF linked, Nav2 lifecycle startup succeeded')
                        return
            raise AssertionError('Nav2 did not activate with the first map')
        except Exception:
            output.seek(0)
            print(output.read()[-15000:])
            raise
        finally:
            for p in reversed(processes):
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGINT)
                    try:
                        p.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid, signal.SIGKILL)
                        p.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
