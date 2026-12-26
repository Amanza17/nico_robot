#!/usr/bin/env python3
"""Body lean at crossings on the real Go2, through the driver's /euler service.

In simulation the gait controller reads /nico/body_posture and /nico/body_yaw directly.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from std_msgs.msg import Float64

LIMIT = 0.12  # rad, same bound motion_gate applies


def euler_target(posture, yaw):
    """(roll, pitch, yaw) to request; level when the inspection is not active."""
    values = (posture[0], posture[1], yaw)
    if posture[2] <= 0.5 or not all(map(math.isfinite, values)):
        return 0.0, 0.0, 0.0
    return tuple(max(-LIMIT, min(LIMIT, v)) for v in values)


class RealPosture(Node):
    def __init__(self):
        super().__init__('go2_real_posture')
        from go2_interfaces.srv import Euler
        self.request = Euler.Request
        self.client = self.create_client(Euler, '/euler')
        self.posture, self.yaw, self.sent = (0.0, 0.0, 0.0), 0.0, (0.0, 0.0, 0.0)
        self.create_subscription(Vector3, '/nico/body_posture', self.on_posture, 10)
        self.create_subscription(Float64, '/nico/body_yaw', self.on_yaw, 10)
        self.create_timer(0.1, self.tick)

    def on_posture(self, msg):
        self.posture = (msg.x, msg.y, msg.z)

    def on_yaw(self, msg):
        self.yaw = msg.data

    def tick(self):
        target = euler_target(self.posture, self.yaw)
        level = target == (0.0, 0.0, 0.0)
        changed = max(abs(a-b) for a, b in zip(target, self.sent))
        # While walking the target stays level, so nothing is sent to the robot.
        if self.client.service_is_ready() and (changed > 0.01 or level and self.sent != target):
            self.client.call_async(self.request(roll=target[0], pitch=target[1], yaw=target[2]))
            self.sent = target


def main():
    rclpy.init()
    node = RealPosture()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
