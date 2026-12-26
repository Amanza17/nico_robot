#!/usr/bin/env python3
"""Run ros_gz_bridge and start it again if /clock does not get through.

About 1 start in 15 leaves /clock connected on both sides but without messages (measured 2026-12-24), and without a
clock the walking controller never moves. The arguments are the ones of parameter_bridge.
"""
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

PATIENCE = 5.0


def stop(process):
    process.send_signal(signal.SIGINT)
    try:
        process.wait(3)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def main():
    # Not through "ros2 run", which does not pass the signal to stop.
    command = [get_package_prefix('ros_gz_bridge')+'/lib/ros_gz_bridge/parameter_bridge', *sys.argv[1:]]
    # The arguments (names, remappings) are for the bridge, not for this node.
    rclpy.init(args=[])
    node = rclpy.create_node('bridge_watch')
    ticks = []
    subscription = node.create_subscription(Clock, '/clock', ticks.append, qos_profile_sensor_data)
    process = subprocess.Popen(command)
    started = time.monotonic()
    try:
        while not ticks and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            if not ticks and time.monotonic()-started > PATIENCE:
                node.get_logger().warning('No llega /clock: reinicio el puente')
                stop(process)
                process = subprocess.Popen(command)
                started = time.monotonic()
        node.destroy_subscription(subscription)
        return process.wait()
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        if process.poll() is None:
            stop(process)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
