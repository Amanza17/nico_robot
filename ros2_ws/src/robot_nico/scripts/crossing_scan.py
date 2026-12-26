#!/usr/bin/env python3
"""Stopped inspection: modest body pitch, then yaw scan with measured TF feedback."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from std_msgs.msg import String, Float64
from tf2_ros import Buffer, TransformListener

from motion_core import stopwatch


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class CrossingScan(Node):
    def __init__(self):
        super().__init__('crossing_scan')
        self.seconds = stopwatch(self)
        self.declare_parameter('global_frame', 'World')
        self.declare_parameter('base_frame', 'base')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.velocity = self.create_publisher(Twist, '/nico/inspection/cmd_vel', 10)
        self.posture = self.create_publisher(Vector3, '/nico/inspection/posture', 10)
        self.status = self.create_publisher(String, '/nico/crossing/scan_state', 10)
        self.attitude = self.create_publisher(Vector3, '/nico/body_attitude', 10)
        self.body_yaw = self.create_publisher(Float64, '/nico/inspection/yaw', 10)
        self.create_subscription(String, '/nico/crossing/phase', self.state, 10)
        self.mode = ''
        self.start_yaw = None
        self.slope = 0., 0.  # roll and pitch of the ground, taken standing still
        self.settling = None  # yaw, since when it is steady
        self.step = 0
        self.dwell = None
        self.started = 0.0
        self.failed = False
        self.create_timer(0.05, self.tick)

    def state(self, msg):
        if msg.data != 'inspect':
            self.start_yaw = self.settling = None
            self.failed = False
            self.step = 0
        self.mode = msg.data

    def tick(self):
        cmd = Twist()
        posture = Vector3()
        if self.mode != 'inspect' or self.failed:
            self.body_yaw.publish(Float64(data=0.0))
            self.velocity.publish(cmd)
            self.posture.publish(posture)
            return
        try:
            tf = self.tf.lookup_transform(self.get_parameter('global_frame').value,
                                          self.get_parameter('base_frame').value, rclpy.time.Time())
            age = (self.get_clock().now().nanoseconds-
                   rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds)/1e9
            if not -0.1 <= age < 0.5:
                raise ValueError('Stale body TF')
            q = tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            pitch = math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x))))
            roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
            self.attitude.publish(Vector3(x=roll, y=pitch, z=yaw))
            now = self.seconds()
            if self.start_yaw is None:
                # The body still sways after the last step: take the reference once it is steady.
                if self.settling is None or abs(angle(yaw-self.settling[0])) > 0.01:
                    self.settling = yaw, now
                if now-self.settling[1] < 0.5:
                    self.status.publish(String(data='settling'))
                    self.body_yaw.publish(Float64(data=0.0))
                    self.velocity.publish(cmd)
                    self.posture.publish(posture)
                    return
                self.start_yaw = yaw
                self.slope = roll, pitch
                self.started = now
                self.dwell = None
            if now-self.started > 35 and self.step < 4:
                raise TimeoutError('Inspection motion did not reach its measured target')
            # Views are relative to the ground: streets slope more than the tilt of a view.
            posture.x, posture.y, posture.z = *self.slope, 1.0
            # ROS positive body pitch tilts the forward camera down.
            targets = [(0., -0.03), (-0.10, 0.), (0.10, 0.), (0., 0.)]
            if self.step >= len(targets):
                self.body_yaw.publish(Float64(data=0.0))
                self.status.publish(String(data='complete_waiting_for_operator'))
            else:
                offset, target_pitch = targets[self.step]
                target_pitch += self.slope[1]
                error = angle(self.start_yaw+offset-yaw)
                posture.y = target_pitch
                self.body_yaw.publish(Float64(data=offset))
                if abs(error) < 0.05 and abs(pitch-target_pitch) < 0.015:
                    if self.dwell is None:
                        self.dwell = now
                    if now-self.dwell > 1.0:
                        self.step += 1
                        self.dwell = None
                else:
                    self.dwell = None
                self.status.publish(String(data=f'inspecting_view_{self.step}'))
        except Exception as exc:
            self.failed = True
            cmd = Twist()
            posture = Vector3()
            self.status.publish(String(data=f'failed: {exc}'))
        self.velocity.publish(cmd)
        self.posture.publish(posture)


def main():
    rclpy.init()
    node = CrossingScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.velocity.publish(Twist())
        node.posture.publish(Vector3())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
