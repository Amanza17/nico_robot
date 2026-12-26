"""TF for nodes with slow callbacks (inference): keep listening while they work. And the tilt of the body."""
from collections import deque
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener


def level(q):
    """Rotation from the axes of the body to level ones with the same heading. q: orientation of the body."""
    roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2*(q.w*q.y-q.z*q.x))))
    (a, b), (c, d) = (math.cos(roll), math.sin(roll)), (math.cos(pitch), math.sin(pitch))
    return np.array([[c, d*b, d*a], [0.0, a, -b], [-d, c*b, c*a]])


class Tilt:
    """The tilt of the body, from the IMU. Outdoors the localization is flat and TF says that it is always level:
    with the front legs on a kerb the ground itself looked like an obstacle and Nico stopped there."""

    def __init__(self, node, topic='/outdoor/input/imu', keep=0.2):
        self.last, self.keep = deque(maxlen=30), keep
        node.create_subscription(Imu, topic, self.imu, qos_profile_sensor_data)

    def imu(self, msg):
        q = msg.orientation
        if msg.orientation_covariance[0] >= 0.0 and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.0) < 0.01:
            self.last.append((msg.header.stamp.sec+1e-9*msg.header.stamp.nanosec, q))

    def at(self, stamp):
        """See level(). None if the IMU said nothing around that time (indoors nobody publishes it)."""
        if not self.last:
            return None
        seconds = stamp.sec+1e-9*stamp.nanosec
        when, q = min(tuple(self.last), key=lambda one: abs(one[0]-seconds))
        return level(q) if abs(when-seconds) < self.keep else None


def threaded_buffer(node):
    """Buffer filled from its own thread.

    With the usual listener the transforms queue up behind an inference, so the next image is
    handled before its own pose arrives and gets discarded.
    """
    helper = rclpy.create_node(node.get_name()+'_tf', use_global_arguments=False)
    buffer = Buffer()
    node.tf_helper = helper, TransformListener(buffer, helper)  # kept alive by the node

    def listen():
        executor = SingleThreadedExecutor()
        executor.add_node(helper)
        try:
            while rclpy.ok():
                executor.spin_once(timeout_sec=0.2)
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        except Exception:  # pylint: disable=broad-except
            if rclpy.ok():  # destroying things while shutting down is not a fault
                raise
    threading.Thread(target=listen, daemon=True).start()
    return buffer


def wait_transform(buffer, target, source, stamp, seconds=0.3):
    """lookup_transform that gives a late transform a moment, in wall time.

    The timeout of tf2 uses the node clock, which stands still inside a callback in simulation.
    """
    end = time.monotonic()+seconds
    while not buffer.can_transform(target, source, stamp) and time.monotonic() < end:
        time.sleep(0.01)
    return buffer.lookup_transform(target, source, stamp)
