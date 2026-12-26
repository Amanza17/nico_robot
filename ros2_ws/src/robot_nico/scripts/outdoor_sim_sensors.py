#!/usr/bin/env python3
"""Synthetic odometry and earth-referenced IMU for an isolated Isaac test."""
import math

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformException, TransformListener


class SimulationSensors(Node):
    def __init__(self):
        super().__init__('outdoor_sim_sensors')
        for key, value in dict(source_frame='World', source_base='base',
                               odom_frame='outdoor_odom', base_frame='outdoor_base').items():
            self.declare_parameter(key, value)
        self.source = self.get_parameter('source_frame').value
        self.source_base = self.get_parameter('source_base').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu', 10)
        self.previous = None
        self.create_timer(1.0 / 30.0, self.tick)
        self.get_logger().info('Synthetic sensors: assumes World X=east, Y=north')

    def tick(self):
        try:
            tf = self.buffer.lookup_transform(self.source, self.source_base, rclpy.time.Time(),
                                               timeout=Duration(seconds=0.0))
        except TransformException as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)
            return
        stamp = tf.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        p, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = p.x, p.y
        odom.pose.pose.orientation = q
        if self.previous is not None:
            old_t, old_x, old_y, old_yaw = self.previous
            dt = t - old_t
            if dt <= 0:
                if dt < 0:
                    self.previous = None
                return
            vx, vy = (p.x - old_x) / dt, (p.y - old_y) / dt
            # Odometry twist belongs to the child (body) frame, not World.
            odom.twist.twist.linear.x = math.cos(yaw)*vx + math.sin(yaw)*vy
            odom.twist.twist.linear.y = -math.sin(yaw)*vx + math.cos(yaw)*vy
            odom.twist.twist.angular.z = math.atan2(math.sin(yaw-old_yaw), math.cos(yaw-old_yaw)) / dt
        self.previous = (t, p.x, p.y, yaw)
        for i in (0, 7, 14, 21, 28, 35):
            odom.pose.covariance[i] = 0.01
            odom.twist.covariance[i] = 0.01
        imu = Imu()
        imu.header = odom.header
        imu.header.frame_id = self.base_frame
        imu.orientation = q
        for i in (0, 4, 8):
            imu.orientation_covariance[i] = 0.0025
        imu.angular_velocity_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        self.odom_pub.publish(odom)
        self.imu_pub.publish(imu)


def main():
    rclpy.init()
    node = SimulationSensors()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
