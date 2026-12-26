#!/usr/bin/env python3
"""Only publisher of /cmd_vel. Reads the ring, latches stops and filters Nav2 velocity."""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Joy, PointCloud2
from sensor_msgs_py import point_cloud2
from simple_hri_interfaces.srv import Speech
from std_msgs.msg import Empty, Float64, String
from tf2_ros import Buffer, TransformListener

from crossing_multiview import rotation_matrix
from motion_core import BACK_SPEED, stopwatch, MissionWatch, MotionState, RingDecoder, boxed_in, limit_velocity
from tf_tools import Tilt

SPEECH = {
    'stop': 'Parado. Pulsa A para seguir, o C para cancelar el destino.',
    'ring_lost': 'He perdido la conexión con el anillo y me he parado.',
    'resume': 'Seguimos.',
    'mode_guided': 'Modo guiado. Indícame la dirección con el joystick.',
    'mode_auto': 'Modo automático.',
    'cancel': 'Cancelado.',
}
STATUS = {
    '': {'auto': 'Estoy en modo automático y puedo moverme.',
         'guided': 'Estoy en modo guiado. Tú marcas la dirección.'},
    'estop': 'Estoy parado. Pulsa A para seguir.',
    'ring_missing': 'No me muevo porque no detecto el anillo.',
    'crossing_lost': 'No me muevo porque ha fallado la detección de cruces.',
    'crossing_blind': 'No me muevo porque no recibo bien la cámara.',
    'crossing_inspect': 'Estoy en un cruce, mirando.',
    'crossing_waiting': 'Estoy en un cruce. Todavía no es seguro.',
    'crossing_ready': 'Estoy en un cruce. Parece despejado. Pulsa A si quieres cruzar.',
}


class MotionGate(Node):
    def __init__(self):
        super().__init__('motion_gate')
        self.seconds = stopwatch(self)
        for name, value in dict(
                ring_config='', ring_topic='/nico/ring/joy', input_topic='/nico/cmd_vel_nav',
                output_topic='/cmd_vel', points_topic='/go2/lidar/points', base_frame='base',
                imu_topic='/outdoor/input/imu',
                require_ring=False, require_crossing=False, require_lidar=True,
                lidar_timeout=0.6, velocity_timeout=0.3, max_speed=1.0, guided_max_speed=0.4,
                max_turn=1.8, min_z=-0.18, max_z=0.9).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        with open(self.p('ring_config')) as stream:
            config = yaml.safe_load(stream)
        self.decoder = RingDecoder(config, config['functions'])
        self.state = MotionState(self.p('require_ring'), self.p('require_crossing'))
        self.velocity, self.velocity_time = Twist(), -math.inf
        self.points, self.points_time = np.empty((0, 2)), -math.inf
        self.posture, self.posture_time = Vector3(), -math.inf
        self.yaw, self.yaw_time = 0.0, -math.inf
        self.last_owner = None
        self.last_said = '', -math.inf
        self.draining, self.pushed_time = False, -math.inf  # leftovers of a cancelled mission
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.tilt = Tilt(self, self.p('imu_topic'))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.output = self.create_publisher(Twist, self.p('output_topic'), 10)
        self.owner_pub = self.create_publisher(String, '/nico/motion/owner', latched)
        self.state_pub = self.create_publisher(String, '/nico/motion/state', 10)
        self.event_pub = self.create_publisher(String, '/nico/ring/event', 10)
        self.direction_pub = self.create_publisher(Vector3, '/nico/ring/direction', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nico/motion/cancel', 10)
        self.posture_pub = self.create_publisher(Vector3, '/nico/body_posture', 10)
        self.yaw_pub = self.create_publisher(Float64, '/nico/body_yaw', 10)
        self.speech = self.create_client(Speech, '/tts_service')
        # Cancelling here too means a mission that crashed or exited cannot keep walking.
        def cancellers(*actions):
            return [self.create_client(CancelGoal, f'/{a}/_action/cancel_goal') for a in actions]
        # The route server asks for drive_on_heading by itself, to finish going up a kerb.
        missions = ('navigate_to_pose', 'navigate_through_poses', 'spin', 'drive_on_heading')
        self.mission_clients = cancellers(*missions)
        # Children may outlive their mission if Nav2 stalls: the robot would walk on its own.
        self.child_clients = cancellers('follow_path', 'backup')
        self.missions = MissionWatch()
        for action in missions:
            self.create_subscription(GoalStatusArray, f'/{action}/_action/status',
                                     lambda m, a=action: self.goals(a, m), latched)
        self.create_subscription(Joy, self.p('ring_topic'), self.ring, 10)
        self.create_subscription(String, '/nico/control', self.control, 10)
        self.create_subscription(Twist, self.p('input_topic'), self.receive_velocity, 10)
        self.create_subscription(PointCloud2, self.p('points_topic'), self.cloud,
                                 qos_profile_sensor_data)
        self.drops, self.drops_time = np.empty((0, 2)), -math.inf  # kerbs seen from above: see drops.py
        self.create_subscription(PointCloud2, '/nico/drops', self.steps_down, qos_profile_sensor_data)
        self.create_subscription(String, '/nico/crossing/phase', self.crossing, 10)
        self.refused_time = -math.inf
        self.other_way = False  # there is a trip and its server can avoid the crossing in front
        self.create_subscription(String, '/nico/route/crossings', self.route, latched)
        self.navigation_pub = self.create_publisher(String, '/nico/navigation/control', 10)
        self.create_subscription(Vector3, '/nico/inspection/posture', self.inspect_posture, 10)
        self.create_subscription(Float64, '/nico/inspection/yaw', self.inspect_yaw, 10)
        self.create_timer(0.05, self.tick)

    # Inputs ---------------------------------------------------------------
    def ring(self, msg):
        now = self.seconds()
        try:
            events, direction = self.decoder.decode(msg.axes, msg.buttons)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        if now > 0:  # 0 = no /clock yet; its first jump would look like a lost ring
            self.state.ring_sample(direction, now)
        for event in events:
            self.apply_event(event)

    def control(self, msg):
        """Same events without the ring, for tests or voice."""
        self.apply_event(msg.data.strip().lower())

    def apply_event(self, event):
        now = self.seconds()
        if event == 'describe' or (event == 'guided' and self.state.mode == 'guided'):  # already in it: say so
            self.say(self.describe(now))
            return
        if event == 'mission':  # a trip was asked by voice: it says so itself
            if self.state.event('auto', now):
                self.publish_owner(now)
            if self.state.estop:  # everything would look ready and Nico would not move
                self.say('Sigo parado. Pulsa A para salir.')
            return
        if event == 'cancel' and now-self.refused_time < 1.0:
            return  # the same press, or a nervous one, must not end the trip too
        outward = self.state.event(event, now)
        if event == 'stop':
            self.output.publish(Twist())  # do not wait for the next tick
        if outward is None:
            return
        self.event_pub.publish(String(data=outward))
        if (outward == 'cancel' and self.other_way and self.state.mode == 'auto' and not self.state.estop
                and self.state.phase in ('inspect', 'waiting', 'ready')):
            # At a kerb it means "not this way", as crossing_supervisor says. Anywhere else, the end of the trip.
            self.get_logger().info('Event: another way')
            self.refused_time = now
            self.navigation_pub.publish(String(data='otro_camino'))
            return
        if outward == 'cancel':
            self.draining = True
            self.cancel_pub.publish(Empty())
            self.cancel_goals(self.mission_clients+self.child_clients)
        if outward in SPEECH:
            self.say(SPEECH[outward])
        self.get_logger().info(f'Event: {outward}')
        self.publish_owner(now)

    @staticmethod
    def cancel_goals(clients):
        for client in clients:
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())  # empty request: every goal

    def goals(self, action, msg):
        change = self.missions.update(
            action, [bytes(s.goal_info.goal_id.uuid) for s in msg.status_list if s.status in (1, 2, 3)])
        if change == 'over':
            self.draining = True
            self.cancel_goals(self.child_clients)
        elif change == 'new':
            self.draining = False

    def route(self, msg):
        data = json.loads(msg.data)
        self.other_way = bool(data.get('active')) and not data.get('no_other_way')

    def crossing(self, msg):
        self.state.set_phase(msg.data, self.seconds())

    def receive_velocity(self, msg):
        if all(math.isfinite(v) for v in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.velocity, self.velocity_time = msg, self.seconds()
            if abs(msg.linear.x) > 0.01 or abs(msg.angular.z) > 0.01:
                self.pushed_time = self.velocity_time

    def cloud(self, msg):
        try:
            tf = self.tf.lookup_transform(self.p('base_frame'), msg.header.frame_id,
                                          rclpy.time.Time()).transform
            points = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
            if len(points) == 0:
                return
            q, t = tf.rotation, tf.translation
            points = points @ rotation_matrix(q.x, q.y, q.z, q.w).T + [t.x, t.y, t.z]
            tilt = self.tilt.at(msg.header.stamp)
            if tilt is not None:  # heights are measured over the ground, not over a body with two legs on a kerb
                points = points @ tilt.T
            keep = ((points[:, 2] > self.p('min_z')) & (points[:, 2] < self.p('max_z')) &
                    (np.hypot(points[:, 0], points[:, 1]) < 3.0))
            cells = np.unique(np.round(points[keep, :2]/0.04).astype(int), axis=0)
            self.points, self.points_time = cells*0.04, self.seconds()
        except Exception as exc:
            self.get_logger().warning(f'Lidar unavailable: {exc}', throttle_duration_sec=3.0)

    def steps_down(self, msg):
        """It is a wall, except when crossing. What is already under the body does not count: it could not move away."""
        points = point_cloud2.read_points_numpy(msg, field_names=('x', 'y')).reshape(-1, 2)
        under = (np.abs(points[:, 0]) < 0.38) & (np.abs(points[:, 1]) < 0.14)
        self.drops, self.drops_time = points[~under], self.seconds()

    def inspect_posture(self, msg):
        if all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)):
            self.posture, self.posture_time = msg, self.seconds()

    def inspect_yaw(self, msg):
        if math.isfinite(msg.data):
            self.yaw, self.yaw_time = msg.data, self.seconds()

    # Outputs --------------------------------------------------------------
    def say(self, text):
        now = time.monotonic()
        if text == self.last_said[0] and now-self.last_said[1] < 4.0:
            return  # a nervous thumb must not queue the same sentence eight times
        self.last_said = text, now
        self.get_logger().info(f'Say: {text}')
        if self.speech.service_is_ready():
            self.speech.call_async(Speech.Request(text=text))

    def describe(self, now):
        reason = self.state.blocked_by(now)
        return STATUS[''][self.state.mode] if not reason else STATUS.get(reason, 'Estoy parado.')

    def publish_owner(self, now):
        owner = self.state.owner(now)
        if owner != self.last_owner:
            self.last_owner = owner
            self.owner_pub.publish(String(data=owner))

    def tick(self):
        now = self.seconds()
        if self.state.watchdog(now):
            self.event_pub.publish(String(data='stop'))
            self.say(SPEECH['ring_lost'])
        self.publish_owner(now)
        owner, limit, boxed, kerb = self.last_owner, '', False, False
        direction = self.state.direction_held(now)
        self.direction_pub.publish(Vector3(x=float(direction[1]), y=float(direction[0])))
        command = Twist()
        if owner == 'none':
            limit = self.state.blocked_by(now)
        elif owner == 'guided' and direction == (0, 0):
            limit = 'joystick_released'
        elif self.draining and now - self.pushed_time < 0.3:
            limit = 'cancelled'  # whoever is still pushing belongs to a finished mission
        elif now - self.velocity_time > self.p('velocity_timeout'):
            limit = 'no_command'
        elif self.p('require_lidar') and now - self.points_time > self.p('lidar_timeout'):
            limit = 'lidar_lost'
        else:
            top = self.p('guided_max_speed' if owner == 'guided' else 'max_speed')
            # Backwards only in a trip: navigate_outdoor_route_server does it, with permission, to get out of a jam.
            v = max(-BACK_SPEED if owner == 'auto' else 0.0, min(top, self.velocity.linear.x))
            w = max(-self.p('max_turn'), min(self.p('max_turn'), self.velocity.angular.z))
            # In guided mode the person chooses the direction, maybe towards an obstacle: brake earlier.
            horizon, points, asked = 2.2 if owner == 'guided' else 1.5, self.points, (v, w)
            edge = len(self.drops) > 0 and now-self.drops_time < self.p('lidar_timeout') and self.state.phase != 'crossing'
            if edge:
                points = np.vstack((points, self.drops))
            v, w, limit = limit_velocity(points, v, w, horizon=horizon)
            command.linear.x, command.angular.z = float(v), float(w)
            boxed = limit not in ('', 'slow', 'back') and boxed_in(points)
            kerb = edge and limit == 'obstacle' and limit_velocity(self.points, *asked, horizon=horizon)[2] != 'obstacle'
        if self.draining and now - self.pushed_time >= 0.3:
            self.draining = False
        self.output.publish(command)
        # The body may only lean or twist while standing still at a crossing.
        posture, yaw = Vector3(), 0.0
        if limit == 'crossing_inspect' and now - self.posture_time < 0.2:
            posture = Vector3(x=max(-0.10, min(0.10, self.posture.x)),
                              y=max(-0.12, min(0.12, self.posture.y)),
                              z=1.0 if self.posture.z > 0.5 else 0.0)
            if now - self.yaw_time < 0.2:
                yaw = max(-0.12, min(0.12, self.yaw))
        self.posture_pub.publish(posture)
        self.yaw_pub.publish(Float64(data=yaw))
        self.state_pub.publish(String(data=json.dumps(dict(
            owner=owner, mode=self.state.mode, limit=limit, kerb=kerb, boxed=boxed, estop=self.state.estop,
            stop_reason=self.state.stop_reason, ring=self.state.ring_alive(now),
            crossing=self.state.phase))))


def main():
    rclpy.init()
    node = MotionGate()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.output.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
