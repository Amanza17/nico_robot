#!/usr/bin/env python3
"""Attach Isaac's World subtree to the independent outdoor localization tree."""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException
from tf_transformations import quaternion_matrix, quaternion_from_matrix


def matrix(tf):
    q, p = tf.transform.rotation, tf.transform.translation
    result = quaternion_matrix([q.x, q.y, q.z, q.w])
    result[:3, 3] = [p.x, p.y, p.z]
    return result


class IsaacAlignment(Node):
    def __init__(self):
        super().__init__('outdoor_isaac_alignment')
        self.declare_parameter('source_frame', 'World')
        self.declare_parameter('source_base', 'base')
        self.source = self.get_parameter('source_frame').value
        self.base = self.get_parameter('source_base').value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.create_timer(1.0 / 30.0, self.tick)

    def tick(self):
        try:
            raw = self.buffer.lookup_transform(self.source, self.base, rclpy.time.Time())
            local = self.buffer.lookup_transform('outdoor_odom', 'outdoor_base', rclpy.time.Time())
            stamp = min(rclpy.time.Time.from_msg(raw.header.stamp),
                        rclpy.time.Time.from_msg(local.header.stamp))
            raw = self.buffer.lookup_transform(self.source, self.base, stamp)
            local = self.buffer.lookup_transform('outdoor_odom', 'outdoor_base', stamp)
        except TransformException:
            return
        # Both base frames describe the same physical body, at the same instant.
        pose = matrix(local) @ np.linalg.inv(matrix(raw))
        msg = TransformStamped()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = 'outdoor_odom'
        msg.child_frame_id = self.source
        p = msg.transform.translation
        p.x, p.y, p.z = map(float, pose[:3, 3])
        q = msg.transform.rotation
        q.x, q.y, q.z, q.w = map(float, quaternion_from_matrix(pose))
        self.broadcaster.sendTransform(msg)


def main():
    rclpy.init()
    node = IsaacAlignment()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
