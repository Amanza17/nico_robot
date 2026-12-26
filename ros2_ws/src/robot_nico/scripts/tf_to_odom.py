#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quaternion(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(value: float) -> float:
    while value > math.pi:
        value -= 2.0 * math.pi
    while value < -math.pi:
        value += 2.0 * math.pi
    return value


class TfToOdom(Node):
    def __init__(self):
        super().__init__('tf_to_odom_node')
        self.declare_parameter('global_frame', 'World')
        self.declare_parameter('robot_base_frame', 'base')
        self.declare_parameter('odom_topic', '/go2/odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('rate', 30.0)

        self.global_frame = self.get_parameter('global_frame').value
        self.robot_base_frame = self.get_parameter('robot_base_frame').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        rate = float(self.get_parameter('rate').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.last_stamp = None
        self.last_x = None
        self.last_y = None
        self.last_yaw = None

        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'Publishing odom {self.odom_frame}->{self.robot_base_frame} from TF {self.global_frame}->{self.robot_base_frame} on {self.odom_topic}'
        )

    def tick(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.robot_base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as exc:
            self.get_logger().warn(f'TF not available: {exc}', throttle_duration_sec=2.0)
            return

        stamp = tf.header.stamp
        x = tf.transform.translation.x
        y = tf.transform.translation.y
        z = tf.transform.translation.z
        q = tf.transform.rotation
        yaw = yaw_from_quaternion(q)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.robot_base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = z
        odom.pose.pose.orientation = q

        if self.last_stamp is not None:
            now = stamp.sec + stamp.nanosec * 1e-9
            last = self.last_stamp.sec + self.last_stamp.nanosec * 1e-9
            dt = now - last
            if dt > 1e-4:
                odom.twist.twist.linear.x = (x - self.last_x) / dt
                odom.twist.twist.linear.y = (y - self.last_y) / dt
                odom.twist.twist.angular.z = normalize_angle(yaw - self.last_yaw) / dt

        self.last_stamp = stamp
        self.last_x = x
        self.last_y = y
        self.last_yaw = yaw
        self.pub.publish(odom)


def main():
    rclpy.init()
    node = TfToOdom()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
