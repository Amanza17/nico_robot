#!/usr/bin/env python3
"""Configure Nav2 with the first map; never send a navigation goal.

With bootstrap_radius > 0 it asks for a map around the robot, so Nav2 (and with it the
pseudo-guided mode and the object search) works before any route is requested.
"""
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Point
from map_creator_interfaces.action import GenerateCostmap
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from nav2_msgs.srv import ManageLifecycleNodes
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from outdoor_grid import FRAME, grid_map, mapped_crossings, near_origin


class FirstMap(Node):
    def __init__(self):
        super().__init__('outdoor_first_map')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('bootstrap_radius', 0.0)
        self.declare_parameter('gps_topic', '/outdoor/gps/location')
        self.path = self.get_parameter('map_yaml').value
        self.requested = False
        if not self.path and self.get_parameter('bootstrap_radius').value > 0:
            self.generator = ActionClient(self, GenerateCostmap, '/generate_costmap')
            self.create_subscription(Point, self.get_parameter('gps_topic').value,
                                     self.bootstrap, 1)
        self.base_frame = self.get_parameter('base_frame').value
        self.state = 'waiting'
        self.future = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.offset = None
        self.broadcaster = StaticTransformBroadcaster(self)
        self.parameters_client = self.create_client(SetParameters, '/map_server/set_parameters')
        self.lifecycle_client = self.create_client(ManageLifecycleNodes,
                                                   '/lifecycle_manager_navigation/manage_nodes')
        self.subscription = self.create_subscription(String, '/outdoor/first_map', self.receive,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Without a route the map has every crossing open: the supervisor must know them.
        self.crossings = self.create_publisher(String, '/nico/map/crossings',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(0.25, self.tick)
        self.get_logger().info('Waiting for first map and localization TF utm -> base')

    def receive(self, message):
        if self.state == 'waiting' and not self.path:
            self.path = message.data

    def bootstrap(self, position):
        if self.requested or self.path or not self.generator.server_is_ready():
            return
        self.requested = True
        radius = self.get_parameter('bootstrap_radius').value
        dy = math.degrees(radius/6371008.8)
        dx = dy/math.cos(math.radians(position.y))
        goal = GenerateCostmap.Goal()
        goal.latitude_a, goal.latitude_b = position.y-dy, position.y+dy
        goal.longitude_a, goal.longitude_b = position.x-dx, position.x+dx
        goal.resolution, goal.expansion_m, goal.use_satellite = 0.1, 3.0, True
        self.get_logger().info(f'Requesting a {radius:.0f} m map around the robot')
        self.generator.send_goal_async(goal).add_done_callback(self.bootstrap_accepted)

    def bootstrap_accepted(self, future):
        handle = future.result()
        if not handle.accepted:  # busy with a route, whose first map will be used instead
            self.get_logger().warning('Initial map rejected; waiting for a route')
            return
        handle.get_result_async().add_done_callback(self.bootstrap_done)

    def bootstrap_done(self, future):
        result = future.result().result
        if result.success:
            self.receive(String(data=result.map_yaml_path))
        else:
            self.get_logger().warning(f'No initial map: {result.message}; waiting for a route')

    def fail(self, message):
        self.state = 'failed'
        self.get_logger().error(message)

    def place_grid(self):
        """Fix the frame of the costmaps as soon as the GPS says where Nico is."""
        if not self.buffer.can_transform('utm', self.base_frame, rclpy.time.Time()):
            return False
        p = self.buffer.lookup_transform('utm', self.base_frame, rclpy.time.Time()).transform.translation
        self.offset = near_origin(p.x, p.y)
        self.robot = (p.x, p.y)
        frame = TransformStamped()
        frame.header.stamp = self.get_clock().now().to_msg()
        frame.header.frame_id, frame.child_frame_id = 'utm', FRAME
        frame.transform.translation.x, frame.transform.translation.y = self.offset
        frame.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(frame)
        return True

    def tick(self):
        try:
            if self.offset is None and not self.place_grid():
                self.get_logger().warning('Waiting for TF utm -> ' + self.base_frame, throttle_duration_sec=5.0)
                return
            if self.state in ('setting_map', 'starting') and time.monotonic() > self.deadline:
                self.fail('Timeout while ' + self.state + '; check map_server/lifecycle logs')
                return
            if self.state == 'waiting' and self.path:
                if not Path(self.path).is_file():
                    self.fail(f'Map YAML does not exist: {self.path}')
                    return
                if not (self.parameters_client.service_is_ready() and
                        self.lifecycle_client.service_is_ready()):
                    return
                if self.requested:  # not the map of a route, whose server says which ones it uses
                    self.crossings.publish(String(data=json.dumps(dict(frame='utm', crossings=mapped_crossings(self.path)))))
                request = SetParameters.Request()
                request.parameters = [Parameter(name='yaml_filename', value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING, string_value=grid_map(self.path, self.offset, self.robot)))]
                self.future = self.parameters_client.call_async(request)
                self.state = 'setting_map'
                self.deadline = time.monotonic() + 10.0
            elif self.state == 'setting_map' and self.future.done():
                response = self.future.result()
                if not response.results or not all(r.successful for r in response.results):
                    self.fail(f'Unable to set map YAML: {response.results}')
                    return
                request = ManageLifecycleNodes.Request()
                request.command = ManageLifecycleNodes.Request.STARTUP
                self.future = self.lifecycle_client.call_async(request)
                self.state = 'starting'
                self.deadline = time.monotonic() + 90.0
                self.get_logger().info(f'Starting Nav2 with {self.path} in frame {FRAME}')
            elif self.state == 'starting' and self.future.done():
                if not self.future.result().success:
                    self.fail('Nav2 activation failed; check lifecycle logs')
                    return
                self.state = 'ready'
                self.get_logger().info('Nav2 ready. RViz Fixed Frame: outdoor_map; Map topic: /map; use Nav2 Goal.')
        except Exception as exc:
            self.fail(str(exc))


def main():
    rclpy.init()
    node = FirstMap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
