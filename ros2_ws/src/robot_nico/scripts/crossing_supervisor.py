#!/usr/bin/env python3
"""Stop Nico at a crossing, measure it and watch over it. Simulation only.

The crosswalk tree (behaviors/crosswalk_mode.xml) compares the "facts" of /nico/crossing/status and answers in
/nico/crossing/decision. This node may veto it (red, blinking, vehicle) but never allows more than the tree. If
no tree answers, for instance in pseudo-guided mode, the same comparisons are made here."""
import json
import math

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from simple_hri_interfaces.srv import Speech
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from motion_core import stopwatch
from crossing_core import (Cadence, CrossingFSM, OnTheSpot, Track, TurnAway, crossing_ahead, crossing_near, on_its_way,
                           quiet_place, road_ahead, something_in_front)

SPEECH = {
    'found_crosswalk': 'Hay un paso de peatones. Me paro a mirar.',
    'found_corner': 'Hay que cruzar una calle. Me paro a mirar.',
    'found_light': 'Hay un semáforo de peatones. Me paro a mirar.',
    'still_looking': 'Espera, todavía estoy mirando.',
    'red_light': 'El semáforo está en rojo. Esperamos.',
    'green_too_old': 'Está en verde, pero no sé cuánto le queda. Espero al próximo verde.',
    'green_blinking': 'El verde parpadea y se va a acabar. Espero al próximo.',
    'checking_green': 'Está en verde. Compruebo que no parpadea.',
    'measuring_green': 'Está en verde. Mido cuánto dura para saber si nos da tiempo en el próximo.',
    'green_ending': 'Queda poco verde. Espero al próximo.',
    'green_too_short': 'El verde dura demasiado poco para nuestro paso. Pide ayuda para cruzar.',
    'signal_conflict': 'Veo luces contradictorias. Esperamos.',
    'signal_unreadable': 'Hay un semáforo, pero no distingo el color. Esperamos.',
    'signal_covered': 'Hay alguien o algo justo delante y no veo el semáforo. Esperamos.',
    'vehicle_approaching': 'Se acerca un vehículo. Esperamos.',
    'vehicle_in_crossing': 'Hay un vehículo en el paso. Esperamos.',
    'evaluating_vehicle': 'Veo un vehículo. Estoy comprobando si se mueve.',
    'watching_traffic': 'Espera, estoy comprobando el tráfico.',
    'narrow_view': 'No veo bien los laterales. No puedo decirte si es seguro.',
    'short_sight': 'No hay semáforo y no veo lo bastante lejos para saber si vienen coches. '
                   'Si uno para, te aviso. Si no, pulsa C y vamos por otro sitio.',
    'perception_lost': 'No recibo bien los sensores. No cruzamos.',
    'not_ready_anymore': 'Espera, ha cambiado la situación.',
    'ready_green': 'Verde para peatones y no detecto coches acercándose. Pulsa A para cruzar.',
    'ready_no_light': 'No veo semáforo ni detecto coches acercándose. Pulsa A para cruzar.',
    'ready_listen': 'No hay semáforo. No detecto coches cerca, pero no veo lejos. Escucha bien y, si no viene '
                    'nadie, pulsa A para cruzar.',
    'ready_yield': 'Un coche se ha parado y no detecto otros acercándose, aunque no veo muy lejos. '
                   'Pulsa A para cruzar.',
    'go': 'Cruzamos.',
    # Something cuts the pavement of a street where people on foot have priority.
    'found_bypass': 'Hay que bajar un momento a la calzada para rodearlo. En esta calle el peatón tiene prioridad. '
                    'Me paro a mirar.',
    'ready_bypass': 'No detecto vehículos cerca, pero no veo lejos. Escucha bien. Hay un bordillo para bajar y otro '
                    'para subir. Si no viene nadie, pulsa A.',
    'go_down': 'Bajamos a la calzada. Cuidado con el bordillo.',
    'step_up': 'Subimos a la acera. Cuidado con el bordillo.',
    'back_up': 'Ya estamos otra vez en la acera.',
    'false_light': 'Me había parecido un semáforo, pero aquí no hay ningún cruce. Seguimos.',
    'danger_at_start': 'Se acerca un vehículo. Me paro.',
    'crossed': 'Hemos terminado de cruzar.',
    'leaving': 'De acuerdo, no cruzamos.',
}


class CrossingSupervisor(Node):
    def __init__(self):
        super().__init__('crossing_supervisor')
        self.seconds = stopwatch(self)
        for name, value in dict(global_frame='World', base_frame='base', stop_distance=1.5,
                                clear_time=3.0, inspect_timeout=40.0, crossing_speed=0.6,
                                require_fresh_green=False, learn_green=False, min_half_fov_deg=55.0,
                                sensor_reach=10.0, road_speed_kmh=50.0,
                                perception_timeout=1.5, person_decides=False).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.fsm = CrossingFSM(
            stop_distance=self.p('stop_distance'), clear_time=self.p('clear_time'),
            inspect_timeout=self.p('inspect_timeout'), speed=self.p('crossing_speed'),
            require_fresh_green=self.p('require_fresh_green'), learn_green=self.p('learn_green'),
            sensor_reach=self.p('sensor_reach'), road_speed=self.p('road_speed_kmh')/3.6,
            person_decides=self.p('person_decides'),
            min_half_fov=math.radians(self.p('min_half_fov_deg')))
        self.observation = self.traffic = None
        self.observation_time = self.traffic_time = -math.inf
        self.cadence, self.on_the_spot, self.turning = Cadence(), OnTheSpot(), False
        self.scan = ''
        self.front, self.front_time = False, -math.inf  # something stands right in front
        self.create_subscription(LaserScan, '/scan', self.look_in_front, qos_profile_sensor_data)
        self.pending = set()
        self.turn_away, self.direction, self.guided = TurnAway(), (0, 0), False
        self.decision, self.decision_time = None, -math.inf
        # active: there is a trip, and only its crossings are open in the map of Nav2. See outdoor_grid.open_road.
        self.route = self.map = dict(frame='utm', crossings=[], active=False)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/nico/route/crossings', self.receive_route, latched)
        self.create_subscription(String, '/nico/map/crossings', lambda m: setattr(self, 'map', json.loads(m.data)), latched)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.phase = self.create_publisher(String, '/nico/crossing/phase', 10)
        self.status = self.create_publisher(String, '/nico/crossing/status', 10)
        # [x, y, yaw, length] of the crossing where it is standing, in global_frame: only its light counts.
        self.axis = self.create_publisher(String, '/nico/crossing/axis', 10)
        self.speech = self.create_client(Speech, '/tts_service')
        self.create_subscription(String, '/nico/crossing/observation', self.observe, 10)
        self.create_subscription(String, '/nico/crossing/vehicles', self.vehicles, 10)
        self.create_subscription(String, '/nico/crossing/scan_state', self.scan_state, 10)
        self.create_subscription(String, '/nico/ring/event', self.event, 10)
        self.create_subscription(String, '/nico/crossing/decision', self.decide, 10)
        # The route server has measured the kerb and Nico could not go up one like it: as if the person pressed C.
        self.create_subscription(String, '/nico/crossing/avoid', lambda _: self.pending.add('cancel'), 10)
        self.create_subscription(Vector3, '/nico/ring/direction', self.steer, 10)
        self.create_subscription(String, '/nico/motion/state', self.motion, 10)
        self.create_timer(0.1, self.tick)

    def observe(self, msg):
        self.observation, self.observation_time = json.loads(msg.data), self.seconds()
        self.cadence.add(self.observation_time)

    def vehicles(self, msg):
        data = json.loads(msg.data)
        tracks = []
        for item in data['tracks']:
            track = Track(item['id'], item['kind'], item['samples'][0][1:], item['samples'][0][0])
            track.samples = [tuple(s) for s in item['samples']]
            track.heights = [tuple(s) for s in item['heights']]
            track.seen = track.samples[-1][0]
            tracks.append(track)
        self.traffic = dict(tracks=tracks, traffic_light=data['traffic_light'])
        self.traffic_time = self.seconds()

    def scan_state(self, msg):
        self.scan = msg.data

    def look_in_front(self, msg):
        self.front = something_in_front(msg.ranges, msg.angle_min, msg.angle_increment)
        self.front_time = self.seconds()

    def words(self, announcement):
        """Only the words change: the person can ask whoever is in front to move."""
        covered = announcement == 'signal_unreadable' and self.front and self.seconds()-self.front_time < 1.0
        return SPEECH['signal_covered' if covered else announcement]

    def event(self, msg):
        if msg.data in ('confirm', 'cancel'):
            self.pending.add(msg.data)

    def steer(self, msg):
        self.direction = (msg.x, msg.y)

    def motion(self, msg):
        self.guided = json.loads(msg.data).get('mode') == 'guided'

    def decide(self, msg):
        data = json.loads(msg.data)
        order, reason = data.get('order'), data.get('reason', '')
        if order not in ('wait', 'offer', 'go'):
            self.get_logger().error(f'Unknown order: {order}', throttle_duration_sec=5.0)
            return
        if order == 'wait' and reason not in SPEECH:
            self.get_logger().error(f'Unknown reason to wait: {reason}', throttle_duration_sec=5.0)
            reason = 'watching_traffic'
        self.decision, self.decision_time = (order, reason), self.seconds()

    def receive_route(self, msg):
        self.route = json.loads(msg.data)

    def pose_in(self, frame):
        tf = self.tf.lookup_transform(frame, self.p('base_frame'), rclpy.time.Time())
        age = (self.get_clock().now().nanoseconds - rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds)/1e9
        if age >= 1.0:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def with_route(self, observation, here):
        """Add the crossings that the route knows to what the camera sees."""
        known = self.route if self.route.get('active') or self.route['crossings'] else self.map
        if observation is None or not (known['crossings'] or known.get('active')):
            return observation
        pose = self.pose_in(known['frame'])
        # Walking on a trip, the light of a crossing is not a reason to stop until Nico is there.
        reach = 3.0 if known.get('active') and self.fsm.phase == 'clear' else 15.0
        observation = dict(observation, trip=bool(known.get('active')),
                           crossing_near=crossing_near(known['crossings'], pose, reach) if pose else None)
        if pose and known.get('active') and self.fsm.phase == 'clear' and on_its_way(
                known['crossings'], pose, self.turning,
                observation.get('crosswalk_distance') if observation.get('crosswalk_confirmed') else None):
            return dict(observation, crosswalk_confirmed=False, crossing_near=False)
        ahead = crossing_ahead(known['crossings'], pose) if pose else None
        if ahead is None:
            # A zebra crossing is beside a road. Three times in 200 m Nico stopped in front of slabs with sun and shadow,
            # 8 to 31 m away from the nearest one. Without a trip, or near a road, whatever looks like one still counts.
            if (pose and known.get('active') and self.fsm.phase == 'clear' and observation['crossing_near'] is False
                    and quiet_place(known.get('quiet', ()), pose)):
                return dict(observation, crosswalk_confirmed=False)
            return observation
        this, road = road_ahead(known['crossings'], pose, here) if here else (None, None)
        seen = dict(observation, road=road, unlit=bool(this and this.get('unlit')), lit=bool(this and this.get('lit')))
        if this and this.get('kind') == 'bypass':
            seen['bypass'] = dict(side=this['side'], kerb=this['kerb'])
        if seen.get('bypass') or not observation.get('crosswalk_confirmed'):
            seen.update(crosswalk_confirmed=True, crosswalk_distance=ahead[0], from_route=True)
        if not observation.get('crossing_length'):
            seen['crossing_length'] = ahead[1]
        return seen

    def tick(self):
        now = self.seconds()
        decision = self.decision if now - self.decision_time < 1.0 else None
        if self.decision is not None and decision is None:
            self.decision = None
            if self.fsm.phase in ('inspect', 'waiting', 'ready'):
                self.get_logger().warning('The crosswalk tree does not answer: deciding here')
        limit = self.p('perception_timeout')
        observation = self.observation if now - self.observation_time < limit else None
        traffic = self.traffic if now - self.traffic_time < limit else None
        pose = None
        try:
            pose = self.pose_in(self.p('global_frame'))
            self.turning = pose is not None and self.on_the_spot.update(now, pose)
            observation = self.with_route(observation, pose)
        except Exception as exc:
            self.get_logger().warning(f'No robot pose: {exc}', throttle_duration_sec=3.0)
        before = self.fsm.phase
        if self.turn_away.update(now, self.guided and before in ('waiting', 'ready'), self.direction):
            self.pending.add('cancel')
        announcements = self.fsm.update(now, pose, observation, traffic, self.scan,
                                        'confirm' in self.pending, 'cancel' in self.pending, decision)
        self.pending.clear()
        if self.fsm.phase == 'inspect' and before != 'inspect':
            self.scan = ''  # discard the previous crossing's scan
        blind = self.fsm.phase in ('clear', 'leaving') and (
            observation is None or traffic is None or pose is None or not self.cadence.steady(now))
        if observation is not None and not self.cadence.steady(now) and blind:
            self.get_logger().warning('Camera readings too far apart to find a crosswalk: not moving',
                                      throttle_duration_sec=5.0)
        phase = 'blind' if blind else self.fsm.phase
        self.axis.publish(String(data=json.dumps(self.fsm.road if self.fsm.phase not in ('clear', 'leaving') else None)))
        self.phase.publish(String(data=phase))
        self.status.publish(String(data=json.dumps(dict(
            phase=phase, reasons=self.fsm.reasons if phase not in ('clear', 'crossing') else [],
            length=self.fsm.length, decider='tree' if decision else 'supervisor',
            facts=self.fsm.facts))))
        if announcements:
            text = ' '.join(self.words(a) for a in announcements)
            self.get_logger().info(f'{before} -> {self.fsm.phase}: {text}')
            if self.speech.service_is_ready():
                self.speech.call_async(Speech.Request(text=text))


def main():
    rclpy.init()
    node = CrossingSupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
