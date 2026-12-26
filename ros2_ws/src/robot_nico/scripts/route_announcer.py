#!/usr/bin/env python3
"""Tells the person about turns, distance left and obstacles while Nico walks."""
import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Path
from simple_hri_interfaces.srv import Speech
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from motion_core import stopwatch
from route_core import Announcer


class RouteAnnouncer(Node):
    def __init__(self):
        super().__init__('route_announcer')
        self.seconds = stopwatch(self)
        for name, value in dict(plan_topic='/plan', base_frame='base', plan_timeout=4.0,
                                gap=2.5).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.announcer = Announcer(self.p('gap'))
        self.path, self.frame, self.path_time = None, '', -math.inf
        self.left, self.left_time = None, -math.inf
        self.state, self.state_time = {}, -math.inf
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.speech = self.create_client(Speech, '/tts_service')
        self.said = self.create_publisher(String, '/nico/announcement', 10)
        self.create_subscription(Path, self.p('plan_topic'), self.plan, 10)
        # Published by the outdoor route server: the plan only covers the current map there.
        self.create_subscription(Float32, '/nico/route/remaining', self.remaining, 10)
        # A new route or a cancelled trip: what the last plan said is not true any more.
        self.on_route = False
        self.create_subscription(String, '/nico/route/crossings', self.route,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # While it crosses Nav2 does not move Nico: its last plan went back to a point already behind.
        self.crossing = -math.inf
        self.create_subscription(String, '/nico/crossing/phase', self.phase, 10)
        self.create_subscription(Empty, '/nico/motion/cancel', lambda _: self.forget(), 10)
        self.create_subscription(String, '/nico/motion/state', self.motion, 10)
        self.create_timer(0.2, self.tick)

    def route(self, msg):
        self.on_route = bool(json.loads(msg.data).get('active'))
        self.forget()

    def phase(self, msg):
        if msg.data in ('inspect', 'waiting', 'ready', 'crossing'):
            self.crossing, self.path, self.announcer.turn = self.seconds(), None, None

    def forget(self):
        self.path, self.left_time = None, -math.inf
        self.announcer.restart()

    def plan(self, msg):
        self.path = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        self.frame, self.path_time = msg.header.frame_id, self.seconds()

    def remaining(self, msg):
        self.left, self.left_time = msg.data, self.seconds()

    def motion(self, msg):
        self.state, self.state_time = json.loads(msg.data), self.seconds()

    def tick(self):
        now = self.seconds()
        fresh = now-self.state_time < 1.0
        limit = self.state.get('limit') if fresh else ''
        pose, path = (0.0, 0.0, 0.0), None
        walking = fresh and self.state.get('owner') == 'auto' and not self.state.get('estop')
        if walking and self.path is not None and now-self.path_time < self.p('plan_timeout'):
            try:
                t = self.tf.lookup_transform(self.frame, self.p('base_frame'), rclpy.time.Time()).transform
                q = t.rotation
                pose = (t.translation.x, t.translation.y,
                        math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)))
                path = self.path
            except TransformException:
                pass
        left = self.left if now-self.left_time < 2.0 else None
        if now-self.crossing < 1.0 or left is None and self.on_route:
            path = None  # the plan only reaches the next point: it said "5 metres left" at the start of a trip
        text = self.announcer.update(now, pose, path, left, limit == 'obstacle', walking,
                                     self.state.get('kerb', False))
        if text:
            self.get_logger().info(f'Say: {text}')
            self.said.publish(String(data=text))
            if self.speech.service_is_ready():
                self.speech.call_async(Speech.Request(text=text))


def main():
    rclpy.init()
    node = RouteAnnouncer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
