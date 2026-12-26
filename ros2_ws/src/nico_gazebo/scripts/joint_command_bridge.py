#!/usr/bin/env python3
"""/joint_command (JointState, what the walking controller also sends to Isaac) -> commands of legs_controller.

Joints are matched by name and kept inside their limits. An incomplete or invalid message is dropped.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = [f'{leg}_{part}_joint' for leg in ('FL', 'FR', 'RL', 'RR') for part in ('hip', 'thigh', 'calf')]


def limits(joint):
    if 'hip' in joint:
        return -1.0472, 1.0472
    if 'calf' in joint:
        return -2.7227, -0.83776
    return (-1.5708, 3.4907) if joint[0] == 'F' else (-0.5236, 4.5379)


def ordered(names, positions):
    """Positions in the order of JOINTS, or None if any is missing or not a number."""
    if len(names) != len(positions):
        return None
    given = dict(zip(names, positions))
    if not all(math.isfinite(given.get(j, math.nan)) for j in JOINTS):
        return None
    return [min(max(given[j], limits(j)[0]), limits(j)[1]) for j in JOINTS]


class JointCommandBridge(Node):
    def __init__(self):
        super().__init__('joint_command_bridge')
        self.publisher = self.create_publisher(Float64MultiArray, '/legs_controller/commands', 10)
        self.create_subscription(JointState, '/joint_command', self.forward, 10)
        self.ready = False
        self.waiting = 0
        # Wall time on purpose: without /clock the walking controller sends nothing, and that has to be noticed.
        if self.declare_parameter('expect_commands', False).value:
            self.watch = self.create_timer(1.0, self.check)

    def check(self):
        """An active controller is not enough: the legs must be receiving commands."""
        self.waiting = self.waiting+1 if self.publisher.get_subscription_count() and not self.ready else 0
        if self.waiting >= 15:
            self.get_logger().error('Las patas no reciben ordenes: no llega /clock o ha caido el controlador de marcha',
                                    throttle_duration_sec=10.0)

    def forward(self, msg):
        values = ordered(msg.name, msg.position)
        if values is None:
            self.get_logger().error('Invalid /joint_command, ignored', throttle_duration_sec=2.0)
        else:
            self.publisher.publish(Float64MultiArray(data=values))
            if not self.ready and self.publisher.get_subscription_count():
                self.ready = True
                self.get_logger().info('Perro listo: controladores activos y patas recibiendo ordenes')


def main():
    rclpy.init()
    node = JointCommandBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
