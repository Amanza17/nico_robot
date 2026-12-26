"""Crossing decisions: every unsafe or unknown condition must prevent 'crossing'."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from crossing_core import (Cadence, CrossingFSM, OnTheSpot, Tracker, TurnAway, assess_traffic, at_its_kerb,  # noqa: E402
                           crossing_near, light_of, on_its_way, road_ahead, something_in_front)


def seen(**changes):
    return dict(dict(crosswalk_confirmed=True, crosswalk_distance=1.2, crossing_length=8.0,
                     signal='unknown', light_evidence=False, signal_distance=None,
                     half_fov=math.radians(80)), **changes)


def moving(kind='car', start=(4.0, 30.0), velocity=(0.0, -8.0), duration=1.0, now=0.0):
    tracker = Tracker()
    steps = int(duration/0.2)
    for i in range(steps + 1):
        t = now - duration + i*0.2
        tracker.update([(kind, (start[0]+velocity[0]*i*0.2, start[1]+velocity[1]*i*0.2), None)], t)
    return tracker.tracks


class Traffic(unittest.TestCase):
    corridor = (0.0, 0.0, 0.0, 8.0)

    def test_velocity_and_single_identity(self):
        tracks = moving()
        self.assertEqual(len(tracks), 1)
        self.assertAlmostEqual(tracks[0].velocity()[1], -8.0, places=3)

    def test_approaching_leaving_parked(self):
        check = lambda **k: assess_traffic(moving(**k), self.corridor, 13.0)
        self.assertEqual(check(), ['vehicle_approaching'])
        self.assertEqual(check(start=(4, 6), velocity=(0, 8)), [], 'driving away')
        self.assertEqual(check(start=(4, 8), velocity=(0, 0)), [], 'parked outside')
        self.assertEqual(check(start=(4, 0), velocity=(0, 0)), ['vehicle_in_crossing'])
        self.assertEqual(check(start=(30, 20), velocity=(-8, 0)), [], 'parallel street')
        self.assertEqual(check(duration=0.2), ['evaluating_vehicle'])

    def test_lidar_only_counts_fast_objects(self):
        walker = moving('moving_object', (4, 6), (0, -1.4))
        car = moving('moving_object', (4, 30), (0, -8))
        self.assertEqual(assess_traffic(walker, self.corridor, 13.0), [])
        self.assertEqual(assess_traffic(car, self.corridor, 13.0), ['vehicle_approaching'])

    def test_jumping_blob_is_not_a_vehicle(self):
        # Recorded in Isaac Sim: a far wall seen by the LiDAR as a blob that changes shape.
        tracker = Tracker(gate=1.5, forget=0.6)
        for i, spot in enumerate([(7.5, -27.2), (8.6, -26.5), (8.3, -24.4), (7.9, -23.7), (8.1, -23.0)]):
            tracker.update([('moving_object', spot, None)], i*0.2)
        self.assertEqual(assess_traffic(tracker.tracks, self.corridor, 13.0), [])

    def test_noisy_real_car_still_counts(self):
        rng = np.random.default_rng(1)
        for speed in (5, 8, 14):
            tracker = Tracker(gate=1.5, forget=0.6)
            for i in range(6):
                x, y = 4+rng.normal(0, 0.12), 32-speed*0.2*i+rng.normal(0, 0.12)
                tracker.update([('moving_object', (x, y), None)], i*0.2)
            self.assertEqual(assess_traffic(tracker.tracks, self.corridor, 13.0), ['vehicle_approaching'])

    def test_looming_without_displacement(self):
        tracker = Tracker()
        for i in range(8):
            tracker.update([('car', (12.0, 9.0), 20*1.12**i)], i*0.15)
        self.assertEqual(assess_traffic(tracker.tracks, self.corridor, 13.0),
                         ['vehicle_approaching'])


class Machine(unittest.TestCase):
    def setUp(self):
        self.fsm, self.now, self.pose = CrossingFSM(sensor_reach=400.0, learn_green=False), 0.0, (0.0, 0.0, 0.0)
        self.said = []

    def run_for(self, seconds, observation=None, tracks=(), light=False, **kw):
        observation = observation or seen()
        for i in range(max(1, round(seconds/0.1))):
            self.now += 0.1
            self.said += self.fsm.update(self.now, self.pose, observation,
                                         dict(tracks=list(tracks), traffic_light=light),
                                         kw.get('scan', 'complete'), kw.get('confirm', False) and i == 0,
                                         kw.get('cancel', False) and i == 0)
        return self.fsm.phase

    def test_a_light_where_the_map_has_no_crossing(self):
        # A red and yellow skip was read as a red light in a street without crossings, and Nico waited for ever.
        red = dict(crosswalk_confirmed=False, crosswalk_distance=None, signal='red', signal_distance=12.0)
        nothing = dict(crosswalk_confirmed=False, crosswalk_distance=None, signal='unknown')
        self.assertEqual(self.run_for(3, seen(**red, trip=True, crossing_near=False)), 'clear')
        self.assertEqual(self.said, [], 'on a trip the road is closed there: not even a stop')
        self.assertEqual(self.run_for(3, seen(**red, trip=False, crossing_near=False)), 'waiting')
        self.assertEqual(self.run_for(6, seen(**nothing, trip=False, crossing_near=False)), 'waiting')
        self.assertEqual(self.run_for(4, seen(**nothing, trip=False, crossing_near=False)), 'clear')
        self.assertEqual(self.said[-1], 'false_light')
        self.assertEqual(self.run_for(5, seen(**red, trip=False, crossing_near=False)), 'clear', 'not again right away')

    def test_a_light_near_a_crossing_or_without_a_map_still_counts(self):
        red = dict(crosswalk_confirmed=False, crosswalk_distance=None, signal='red', signal_distance=12.0)
        nothing = dict(crosswalk_confirmed=False, crosswalk_distance=None, signal='unknown')
        for known in (dict(trip=True, crossing_near=True), dict(trip=False, crossing_near=True), dict(trip=True, crossing_near=None), {}):
            self.setUp()
            self.assertEqual(self.run_for(2, seen(**red, **known)), 'waiting', known)
            self.assertEqual(self.run_for(30, seen(**nothing, **known)), 'waiting', known)
        self.setUp()  # a zebra crossing that the map does not have stops Nico all the same
        self.assertEqual(self.run_for(2, seen(signal='red', signal_distance=5.0, trip=True, crossing_near=False)), 'waiting')
        self.assertEqual(self.run_for(20, seen(signal='unknown', trip=True, crossing_near=False)), 'waiting')

    def test_near_means_either_end(self):
        crossing = dict(x=0.0, y=0.0, yaw=0.0, length=10.0)
        self.assertTrue(crossing_near([crossing], (24.0, 0.0, 0.0)) and crossing_near([crossing], (0.0, -14.0, 0.0)))
        self.assertFalse(crossing_near([crossing], (26.0, 0.0, 0.0)) or crossing_near([], (0.0, 0.0, 0.0)))

    def test_needs_person_confirmation(self):
        self.assertEqual(self.run_for(60), 'ready')
        self.assertIn('ready_no_light', self.said)
        self.assertEqual(self.run_for(0.1, confirm=True), 'crossing')

    def test_far_crosswalk_does_not_stop(self):
        self.assertEqual(self.run_for(2, seen(crosswalk_distance=6.0)), 'clear')

    def test_red_never_ready_even_if_confirmed(self):
        for _ in range(30):
            self.assertNotIn(self.run_for(1, seen(signal='red'), confirm=True),
                             ('ready', 'crossing'))
        self.assertIn('red_light', self.said)

    def test_only_a_fresh_green(self):
        self.fsm.require_fresh_green = True
        self.assertEqual(self.run_for(10, seen(signal='green')), 'waiting')
        self.assertIn('green_too_old', self.said)
        self.run_for(5, seen(signal='red'))
        self.assertEqual(self.run_for(1, seen(signal='green')), 'ready')
        self.assertEqual(self.run_for(9, seen(signal='green')), 'waiting', 'expired')
        self.assertEqual(self.run_for(0.1, seen(signal='green'), confirm=True), 'waiting')

    def test_a_green_whose_start_was_covered_is_not_fresh(self):
        self.fsm.require_fresh_green = True
        self.run_for(5, seen(signal='red'))
        self.run_for(12, seen(light_evidence=True))  # somebody stands in front of the light
        self.assertEqual(self.run_for(6, seen(signal='green')), 'waiting')
        self.assertIn('green_too_old', self.fsm.reasons)
        self.run_for(5, seen(signal='red'))
        self.run_for(1.5, seen(light_evidence=True))  # while the colour of the images is confirmed
        self.assertEqual(self.run_for(4, seen(signal='green')), 'ready')

    def test_steady_green_already_on_is_enough(self):
        self.assertEqual(self.run_for(2.5, seen(signal='green')), 'waiting')
        self.assertEqual(self.run_for(1.5, seen(signal='green')), 'ready')
        self.assertNotIn('green_too_old', self.said)
        self.assertEqual(self.run_for(0.1, seen(signal='green'), confirm=True), 'crossing')

    def test_a_green_lost_from_sight_starts_again(self):
        self.run_for(2, seen(signal='green'))
        self.run_for(4, seen(light_evidence=True))
        self.assertEqual(self.run_for(2.5, seen(signal='green')), 'waiting')
        self.assertEqual(self.run_for(1, seen(signal='green')), 'ready')

    def blink(self, seconds, period=1.0, **kw):
        for i in range(round(seconds/period*2)):
            raw = 'unknown' if i % 2 else 'green'
            self.run_for(period/2, seen(signal='green', raw_signal=raw, light_evidence=True), **kw)
        return self.fsm.phase

    def test_blinking_green_is_refused(self):
        self.assertEqual(self.blink(12, confirm=True), 'waiting')
        self.assertIn('green_blinking', self.said)
        self.assertNotIn('go', self.said)

    def test_ready_is_withdrawn_when_it_starts_to_blink(self):
        self.assertEqual(self.run_for(5, seen(signal='green', raw_signal='green')), 'ready')
        self.assertEqual(self.blink(3), 'waiting')
        self.run_for(4, seen(signal='red', raw_signal='red'))
        self.assertEqual(self.run_for(3.5, seen(signal='green', raw_signal='green')), 'ready', 'next green')

    def test_light_changes_just_after_the_press(self):
        for change in ('red', 'blink'):
            for x, phase in ((0.3, 'waiting'), (3.0, 'crossing')):
                self.setUp()
                self.run_for(5, seen(signal='green', raw_signal='green'))
                self.assertEqual(self.run_for(0.1, seen(signal='green', raw_signal='green'), confirm=True), 'crossing')
                self.pose = (x, 0.0, 0.0)
                if change == 'red':
                    self.run_for(1, seen(signal='red', raw_signal='red'))
                else:
                    self.blink(3)
                self.assertEqual(self.fsm.phase, phase, (change, x))

    def test_a_wide_pavement_leaves_more_room_to_stop(self):
        for edge, x, phase in ((2.76, 1.8, 'waiting'), (2.76, 2.2, 'crossing'), (1.2, 0.6, 'crossing')):
            self.setUp()
            look = dict(crosswalk_distance=edge) if edge < 1.5 else dict(
                crosswalk_confirmed=False, crosswalk_distance=edge, signal_distance=12.0)
            green = seen(signal='green', raw_signal='green', **look)
            self.run_for(5, green)
            self.assertEqual(self.run_for(0.1, green, confirm=True), 'crossing')
            self.pose = (x, 0.0, 0.0)
            self.assertEqual(self.run_for(0.5, seen(signal='red', raw_signal='red')), phase, (edge, x))

    def test_after_blinking_waits_for_the_red(self):
        self.run_for(1, seen(signal='green', blinking=True))
        self.assertEqual(self.run_for(6, seen(signal='green')), 'waiting')
        self.run_for(3, seen(signal='red'))
        self.assertEqual(self.run_for(3.5, seen(signal='green')), 'ready')

    def test_one_unreadable_frame_is_not_a_blink(self):
        for _ in range(4):
            self.run_for(3.2, seen(signal='green', raw_signal='green'))
            self.run_for(0.3, seen(signal='green', raw_signal='unknown', light_evidence=True))
        self.assertNotIn('green_blinking', self.said)

    def arriving_car(self, brakes=True, kind='car', speed=7.0):
        """A car at 7 m/s that stops 4 m before the crossing, or one that was always there."""
        tracker, y, v = Tracker(), 30.0 if brakes else 4.0, speed if brakes else 0.0
        for _ in range(120):
            if y-4.0 <= v*v/6.0:
                v = max(0.0, v-0.3)
            y -= v*0.1
            tracker.update([(kind, (4.0, y), None)], self.now+0.1)
            self.run_for(0.1, tracks=tracker.tracks)
        return self.fsm.phase

    def test_a_car_that_stops_lets_us_pass_without_a_light(self):
        self.fsm = CrossingFSM(sensor_reach=10.0)
        self.assertEqual(self.arriving_car(), 'ready')
        self.assertIn('ready_yield', self.said)
        self.assertEqual(self.run_for(0.1, tracks=moving(), confirm=True), 'waiting', 'another one comes')

    def test_a_car_that_stops_out_of_the_picture(self):
        self.fsm = CrossingFSM(sensor_reach=10.0)
        self.assertEqual(self.arriving_car(kind='moving_object'), 'ready')

    def test_a_person_who_stops_is_not_a_car(self):
        self.fsm = CrossingFSM(sensor_reach=10.0)
        self.assertEqual(self.arriving_car(kind='moving_object', speed=2.5), 'waiting')

    def test_says_why_it_waits(self):
        self.fsm = CrossingFSM(sensor_reach=10.0)
        self.run_for(10)
        self.assertEqual(self.said.count('short_sight'), 1)

    def test_a_parked_car_says_nothing(self):
        self.fsm = CrossingFSM(sensor_reach=10.0)
        self.assertEqual(self.arriving_car(brakes=False), 'waiting')
        self.assertIn('short_sight', self.fsm.reasons)

    def test_a_stopped_car_does_not_block_a_green(self):
        parked = Tracker()
        for i in range(60):
            parked.update([('car', (4.0, 4.0), None)], self.now+0.1)
            self.run_for(0.1, seen(signal='green'), tracks=parked.tracks)
        self.assertEqual(self.fsm.phase, 'ready')

    def cycle(self, red, green, press=True):
        self.run_for(red, seen(signal='red'))
        for _ in range(round(green*2)):
            if self.run_for(0.5, seen(signal='green')) == 'ready' and press:
                self.run_for(0.7, seen(signal='green'))
                return self.run_for(0.1, seen(signal='green'), confirm=True)
        return self.fsm.phase

    def test_first_green_is_only_measured(self):
        self.fsm.learn_green = True  # 8 m at 0.6 m/s: 13.3 s and one more to spare
        self.assertEqual(self.cycle(20, 20), 'waiting')
        self.assertIn('measuring_green', self.said)
        self.assertEqual(self.cycle(20, 20), 'crossing')
        self.assertAlmostEqual(self.fsm.green_length, 20, delta=0.3)

    def test_short_green_is_refused(self):
        self.fsm.learn_green = True
        self.cycle(20, 12)
        self.assertEqual(self.cycle(20, 12), 'waiting')
        self.assertIn('green_too_short', self.said)

    def test_too_late_in_the_green(self):
        self.fsm.require_fresh_green = True
        self.fsm.learn_green = True
        self.cycle(20, 17)
        self.run_for(20, seen(signal='red'))
        self.run_for(4, seen(signal='green'), tracks=moving())
        self.said = []
        self.run_for(4, seen(signal='green'))
        self.assertEqual(self.fsm.phase, 'waiting')
        self.assertTrue({'green_ending', 'green_too_old'} & set(self.fsm.reasons), self.fsm.reasons)

    def test_a_blink_does_not_renew_an_old_green(self):
        self.fsm.require_fresh_green = True
        self.run_for(5, seen(signal='red'))
        self.run_for(12, seen(signal='green'), tracks=moving())
        self.run_for(0.5, seen(light_evidence=True))
        self.run_for(4, seen(signal='green'))
        self.assertIn('green_too_old', self.fsm.reasons)

    def test_lost_light_is_not_no_light(self):
        self.run_for(1, seen(signal='red'))
        self.assertEqual(self.run_for(20), 'waiting')
        self.assertIn('signal_unreadable', self.said)

    def test_unread_light_blocks_but_one_frame_does_not_latch(self):
        self.assertEqual(self.run_for(20, light=True), 'waiting')
        self.setUp()
        self.run_for(1)
        self.run_for(0.1, seen(light_evidence=True))
        self.assertEqual(self.run_for(5), 'ready')

    def test_a_light_that_was_never_there_is_forgotten(self):
        # Gazebo at 0.3: one image lasts 1.4 s, and a single one with a doubt blocked a street without lights for ever.
        def look(k, doubt):
            return self.run_for(1.4, seen(light_evidence=doubt, stamp=dict(sec=k, nanosec=0)))
        look(0, True)
        self.assertEqual([look(k, False) for k in range(1, 5)][-1], 'ready', 'one image is not a light')
        self.setUp()
        for k in range(6):
            self.assertEqual(look(k, True), 'waiting')
        for k in range(6, 12):
            self.assertEqual(look(k, False), 'waiting', 'it was seen for long: do not forget it at once')
        self.assertEqual([look(k, False) for k in range(12, 20)][-1], 'ready')
        self.setUp()
        self.run_for(1, seen(signal='red'))
        self.assertEqual([look(k, False) for k in range(30)][-1], 'waiting', 'one that was read is there')

    def test_a_light_read_before_knowing_the_crossing_does_not_count(self):
        # Gazebo, last crossing to the pharmacy: a tree top read as green on the way, ten minutes waiting for a light.
        road = (0.0, 0.0, 0.0, 8.0)
        tree = dict(signal='green', raw_signal='green', light_evidence=True)

        def arrive(first, later):
            self.setUp()
            for k in range(3):
                self.run_for(0.4, seen(road=road, stamp=dict(sec=k, nanosec=0), **first), scan='')
            for k in range(3, 23):
                self.run_for(0.5, seen(road=road, axis=list(road), stamp=dict(sec=k, nanosec=0), **later))
            return self.fsm
        self.assertFalse(arrive(dict(tree, axis=None), {}).light_seen, 'nobody knew yet which crossing it was')
        self.assertNotIn('signal_unreadable', self.fsm.reasons)
        self.assertTrue(arrive(dict(tree, axis=list(road)), {}).light_seen, 'a light of this crossing is remembered')
        self.assertTrue(arrive(tree, {}).light_seen, 'a camera that does not say it keeps its word')
        red = dict(signal='red', raw_signal='red', light_evidence=True)
        self.assertIn('red_light', arrive(dict(tree, axis=None), red).reasons)
        # Only while looking around at the kerb: later, not knowing the crossing is no reason to forget a light.
        self.setUp()
        self.run_for(6, seen(road=road, axis=list(road)))
        self.assertNotEqual(self.fsm.phase, 'inspect')
        self.run_for(1, seen(road=road, axis=None, **red))
        self.assertIn('red_light', self.fsm.reasons)

    def test_vehicle_blocks_ready_and_start(self):
        self.assertEqual(self.run_for(10, tracks=moving()), 'waiting')
        self.assertEqual(self.run_for(5), 'ready')
        self.assertEqual(self.run_for(0.1, tracks=moving(), confirm=True), 'waiting')
        self.run_for(5)
        self.run_for(0.1, confirm=True)
        self.pose = (0.3, 0.0, 0.0)
        self.assertEqual(self.run_for(0.1, tracks=moving()), 'waiting', 'still at the kerb')

    def test_a_lamp_post_is_not_a_traffic_light_if_the_map_says_so(self):
        doubt = dict(seen(), light_evidence=True)
        self.assertEqual(self.run_for(12, doubt), 'waiting', 'without a map, a light that is not read stops')
        self.setUp()
        self.assertEqual(self.run_for(12, dict(doubt, unlit=True)), 'ready')
        self.setUp()
        self.assertEqual(self.run_for(12, dict(seen(signal='red'), unlit=True)), 'waiting', 'a red is a red')

    def test_a_light_of_the_map_is_there_even_if_it_is_not_seen(self):
        """Seen in Gazebo: 'No hay semáforo' at a crossing that has one, out of the picture."""
        self.assertEqual(self.run_for(60, dict(seen(), lit=True)), 'waiting')
        self.assertEqual(self.fsm.reasons, ['signal_unreadable'])
        self.setUp()
        self.run_for(1, dict(seen(signal='red'), lit=True))
        self.assertEqual(self.run_for(6, dict(seen(signal='green'), lit=True)), 'ready')

    def test_first_goes_to_its_place_in_front_of_the_crossing(self):
        """The road begins at x = 0.7 and goes east; Nico comes along the pavement from the north."""
        crossing = dict(x=0.7, y=0.0, yaw=0.0, length=7.5, foot=(0.0, 0.0))
        at = lambda x, y, degrees: (x, y, math.radians(degrees))
        self.assertFalse(at_its_kerb(crossing, at(0.0, 1.7, -68)), 'its camera does not see the light from there')
        self.assertFalse(at_its_kerb(crossing, at(0.0, 0.0, -30), turning=True))
        self.assertTrue(at_its_kerb(crossing, at(0.0, 0.0, -30)), 'it could not turn any more')
        self.assertTrue(at_its_kerb(crossing, at(-0.7, 0.3, 10)), 'from the front, as soon as it is near')
        for degrees in range(-75, 76, 5):  # and never with the nose over the road
            nose = 0.42*math.cos(math.radians(degrees))
            self.assertTrue(at_its_kerb(crossing, at(0.7-nose-0.15, 0.0, degrees), turning=True), degrees)

    def test_the_camera_does_not_stop_it_beside_the_lines(self):
        """Gazebo, second try: at 0.4 m from the road and looking 76 degrees away, the camera saw the zebra beside it."""
        crossings = [dict(x=0.7, y=0.0, yaw=0.0, length=7.5, foot=(0.0, 0.0))]
        at = lambda x, y, degrees: (x, y, math.radians(degrees))
        self.assertTrue(on_its_way(crossings, at(0.3, 0.8, -76), seen=0.5))
        self.assertTrue(on_its_way(crossings, at(0.0, 0.1, -90), turning=True, seen=0.5))
        self.assertFalse(on_its_way(crossings, at(0.0, 0.0, 0)), 'in its place and turned')
        self.assertFalse(on_its_way(crossings, at(-0.6, 0.0, -50), seen=0.7), 'the map may be wrong: it walks to the lines')
        crossings[0]['landing'] = (9.0, 0.0)  # the road ends at x = 8.2
        self.assertTrue(on_its_way(crossings, at(9.5, 0.9, 162), seen=1.2), 'it has just crossed: looking back is nothing')
        self.assertFalse(on_its_way(crossings, at(8.75, 0.0, 180), seen=1.2), 'but not to walk back into the road')
        self.assertFalse(on_its_way(crossings, at(9.2, 0.0, 170), seen=0.7))
        self.assertFalse(on_its_way(crossings, at(4.0, 0.0, 0)), 'on the road')
        self.assertFalse(on_its_way(crossings, at(0.0, 9.0, -90)), 'far: another crossing')
        self.assertFalse(on_its_way([dict(crossings[0], foot=None)], at(0.0, 1.7, -68)), 'nobody takes it to a place')

    def test_only_the_light_of_this_crossing(self):
        """Dolores Ibarruri: the lights of the other street are in the picture too, and green when this one is red."""
        road, camera = (195.1, -20.3, 0.0, 7.5), (195.0, -19.5)
        see = lambda x, y, camera=camera: light_of(road, camera, (x-camera[0], y-camera[1], 1.9))
        self.assertTrue(see(203.6, -17.2))
        self.assertFalse(see(209.4, 0.8), 'the other street')
        self.assertFalse(see(203.6, 7.8), 'the other corner of the same street')
        self.assertFalse(see(194.9, -17.3), 'the one of this pavement looks at the other side')
        self.assertTrue(see(203.6, -17.2, (201.0, -20.0)), 'and it is still its own in the middle of the road')
        self.assertTrue(light_of(road, camera, (8.6, 2.3, 1.9), 24/369.5), 'its true size in the picture')
        self.assertFalse(light_of(road, camera, (8.6, 2.3, 1.9), 116/369.5), 'green trousers')
        street = (0.0, 0.0, 0.0, 4.25)
        self.assertFalse(light_of(street, (-1.0, 0.0), (1.0, -0.3, 0.9), 150/369.5), 'a tree top')
        self.assertTrue(light_of(street, (-1.0, 0.0), (1.0, -0.3, 0.5), 60/369.5))
        self.assertTrue(light_of(street, (3.5, 0.0), (1.0, -0.3, 0.9), 200/369.5), 'near the end it is big')
        turned = (0.0, 0.0, math.pi/2, 8.0)
        self.assertTrue(light_of(turned, (0.0, -0.5), (3.0, 9.5, 2.0)))
        self.assertFalse(light_of(turned, (0.0, -0.5), (9.5, 3.0, 2.0)))

    def test_somebody_in_front_covers_the_light(self):
        step = math.radians(1)

        def scan(blocks, far=9.0):  # (from, to, metres) in degrees, 0 = ahead
            return [next((r for a, b, r in blocks if a <= k-180 <= b), far) for k in range(360)]
        self.assertTrue(something_in_front(scan([(-12, -5, 1.0), (3, 10, 1.1)]), -math.pi, step), 'two legs')
        self.assertFalse(something_in_front(scan([(-2, 2, 1.0)]), -math.pi, step), 'a lamp post')
        self.assertFalse(something_in_front(scan([(-20, 20, 4.0)]), -math.pi, step), 'a car on the road')
        self.assertFalse(something_in_front(scan([(30, 150, 0.8)]), -math.pi, step), 'the person beside')
        self.assertFalse(something_in_front(scan([(170, 180, 0.6), (-180, -170, 0.6)]), -math.pi, step), 'behind')
        self.assertFalse(something_in_front(scan([], math.inf), -math.pi, step))
        self.assertFalse(something_in_front([math.nan]*360, -math.pi, step))
        self.assertFalse(something_in_front([], -math.pi, step))

    def test_turning_on_the_spot(self):
        def last(speed, rate):
            spot = OnTheSpot()
            return [spot.update(k*0.1, (speed*k*0.1, 0.0, rate*k*0.1)) for k in range(12)][-1]
        self.assertTrue(last(0.0, 0.5))
        self.assertTrue(last(0.0, -0.5))
        self.assertFalse(last(0.0, 0.0))
        self.assertFalse(last(0.6, 0.5), 'in an arc')

    def test_mapped_road_ends_on_the_other_pavement(self):
        # Seen in Gazebo: it stopped at the kerb 48 degrees askew, measured the road that way and, 1 m before the
        # other pavement, believed it had finished and stopped to look at "another" crossing.
        turned = math.radians(-48)
        _, road = road_ahead([dict(x=1.1, y=0.0, yaw=0.0, length=7.5)], (0.0, 0.0, turned), (10.0, 5.0, turned+0.3))
        self.assertAlmostEqual(road[2], 0.3)
        self.assertAlmostEqual(math.hypot(road[0]-10, road[1]-5), 1.1)
        c, s = math.cos(0.3), math.sin(0.3)
        at = lambda along: (road[0]+c*along, road[1]+s*along, 0.3)
        look = dict(seen(), road=road, crosswalk_confirmed=True, crosswalk_distance=1.1, crossing_length=4.0)
        self.pose = (10.0, 5.0, turned+0.3)
        self.run_for(10, look)
        self.assertEqual(self.run_for(0.1, look, confirm=True), 'crossing')
        for along in np.arange(-0.5, 8.0, 0.25):
            self.pose = at(along)
            self.assertEqual(self.run_for(0.1, look, tracks=moving()), 'crossing', f'{along} m')
        self.pose = at(8.2)
        self.assertEqual(self.run_for(0.1), 'clear')
        self.assertIn('crossed', self.said)

    def test_does_not_stop_in_the_road(self):
        self.run_for(10)
        self.run_for(0.1, confirm=True)
        self.pose = (4.0, 0.0, 0.0)
        self.assertEqual(self.run_for(1, seen(signal='red'), tracks=moving()), 'crossing')
        self.fsm.update(self.now, self.pose, None, None)
        self.assertEqual(self.fsm.phase, 'crossing')
        self.pose = (8.6, 0.0, 0.0)
        self.assertEqual(self.run_for(0.1), 'clear')
        self.assertIn('crossed', self.said)
        self.assertEqual(self.run_for(1), 'clear', 'same crossing must not trigger again')
        self.pose = (12.0, 0.0, 0.0)
        self.assertEqual(self.run_for(0.2, scan=''), 'inspect', 'next crossing must')

    def test_lost_sensors(self):
        self.run_for(10)
        self.fsm.update(self.now, self.pose, None, dict(tracks=[], traffic_light=False), confirm=True)
        self.assertEqual(self.fsm.phase, 'waiting')
        self.assertEqual(self.fsm.reasons, ['perception_lost'])
        self.assertEqual(self.run_for(1), 'waiting', 'must watch traffic again')

    def test_leaves_although_the_sensors_are_lost(self):
        self.run_for(10)
        self.assertEqual(self.fsm.update(self.now, self.pose, None, None, cancel=True), ['leaving'])
        self.assertEqual(self.fsm.phase, 'leaving')

    def test_narrow_camera_refuses(self):
        self.assertEqual(self.run_for(20, seen(half_fov=math.radians(35))), 'waiting')

    def test_cancel_lets_leave_but_not_enter(self):
        self.run_for(10)
        self.assertEqual(self.run_for(0.1, cancel=True), 'leaving')
        self.pose = (0.6, 0.0, 0.0)
        self.assertEqual(self.run_for(0.2, scan=''), 'inspect', 'walked into the road')
        self.run_for(0.1, cancel=True)
        self.pose = (0.6, 0.0, math.pi)
        self.assertEqual(self.run_for(0.2, seen(crosswalk_confirmed=False)), 'clear')

    def test_confirm_during_inspection_does_nothing(self):
        self.assertEqual(self.run_for(3, scan='inspecting_view_1', confirm=True), 'inspect')


class Tree(unittest.TestCase):
    """The crosswalk tree decides, the supervisor can only veto."""

    def setUp(self):
        self.fsm, self.now, self.said = CrossingFSM(), 0.0, []

    def run_for(self, seconds, decision, observation=None, tracks=(), confirm=False):
        for _ in range(max(1, round(seconds/0.1))):
            self.now += 0.1
            self.said += self.fsm.update(self.now, (0.0, 0.0, 0.0), observation or seen(signal='green'),
                                         dict(tracks=list(tracks), traffic_light=False), 'complete', confirm,
                                         False, decision)
        return self.fsm.phase

    def test_waits_offers_and_goes(self):
        self.assertEqual(self.run_for(8, ('wait', 'narrow_view')), 'waiting')
        self.assertEqual(self.said.count('narrow_view'), 1)
        self.assertEqual(self.run_for(1, ('offer', '')), 'ready')
        self.assertEqual(self.run_for(1, ('offer', ''), confirm=True), 'ready', 'the tree receives the button')
        self.assertEqual(self.run_for(0.1, ('go', '')), 'crossing')

    def test_go_without_an_offer_does_not_start(self):
        self.assertNotEqual(self.run_for(5, ('go', '')), 'crossing')
        self.run_for(1, ('offer', ''))
        self.assertEqual(self.run_for(0.1, ('go', '')), 'crossing')

    def test_the_tree_cannot_overrule_a_danger(self):
        blink = seen(signal='green', blinking=True)
        for view, tracks in ((seen(signal='red'), ()), (blink, ()), (seen(signal='conflict'), ()),
                             (None, moving(start=(4.0, 12.0), velocity=(0.0, -5.0)))):
            self.setUp()
            self.now = 0.0 if not tracks else -0.2
            for order in ('offer', 'go', 'offer', 'go'):
                self.assertEqual(self.run_for(0.2, (order, ''), view, tracks), 'waiting')

    def test_a_danger_after_the_offer_needs_a_new_offer(self):
        self.run_for(5, ('offer', ''))
        self.assertEqual(self.run_for(0.1, ('go', ''), seen(signal='red')), 'waiting')
        self.assertEqual(self.run_for(3, ('go', '')), 'ready')

    def test_without_the_tree_it_decides_alone(self):
        self.run_for(5, ('offer', ''))
        self.assertEqual(self.run_for(0.1, None, seen(signal='red')), 'waiting')
        self.assertEqual(self.run_for(5, None), 'ready')

    def test_measurements(self):
        self.run_for(4, ('wait', 'watching_traffic'))
        facts = self.fsm.facts
        self.assertEqual((facts['light'], facts['traffic'], facts['blinking']), ('green', '', 0.0))
        self.assertGreater(facts['green_for'], 3.0)
        self.assertAlmostEqual(facts['view_deg'], 80)
        self.fsm.update(self.now+0.1, None, None, None)
        self.assertEqual(self.fsm.facts['sensors'], 0.0)


class Reach(unittest.TestCase):
    def test_short_sight_never_offers_an_unsignalled_crossing(self):
        fsm = CrossingFSM()
        view = dict(crosswalk_confirmed=True, crosswalk_distance=1.0, crossing_length=6.0,
                    signal='unknown', light_evidence=False, half_fov=1.2)
        for k in range(300):
            fsm.update(100+k*0.1, (0., 0., 0.), view, dict(tracks=[], traffic_light=False),
                       'complete', k % 10 == 0)
            self.assertNotIn(fsm.phase, ('ready', 'crossing'))
        self.assertEqual(fsm.reasons, ['short_sight'])
        self.assertGreater(fsm.needed_reach(), 150)


class CadenceTests(unittest.TestCase):
    """Seen in Gazebo: one image every 1-1.5 s neither confirmed the crosswalk nor stopped the robot."""

    def steady(self, period, readings=20):
        cadence = Cadence()
        result = []
        for i in range(readings):
            cadence.add(i*period)
            result += [cadence.steady((i+part)*period) for part in (0.0, 0.5, 0.99)]
        return result

    def test_slow_images_never_allow_moving(self):
        for period in (0.75, 0.9, 1.2, 1.45, 3.0):
            self.assertFalse(any(self.steady(period)), period)

    def test_normal_images_allow_moving_after_three(self):
        result = self.steady(0.2)
        self.assertEqual(result[:6], [False]*6)
        self.assertTrue(all(result[6:]))

    def test_one_long_gap_needs_three_new_images(self):
        cadence = Cadence()
        for t in (0.0, 0.2, 0.4, 1.3, 1.5):
            cadence.add(t)
        self.assertFalse(cadence.steady(1.5))
        cadence.add(1.7)
        self.assertTrue(cadence.steady(1.7))
        self.assertFalse(cadence.steady(2.5))


class TurnAwayTest(unittest.TestCase):
    def held(self, direction, at_kerb=True, seconds=1.5):
        turn = TurnAway()
        return sum(turn.update(0.1*i, at_kerb, direction) for i in range(int(seconds*10)))

    def test_sideways_or_backwards_leaves_once(self):
        for direction in ((0, 1), (0, -1), (-1, 0), (1, 1)):
            self.assertEqual(self.held(direction), 1, direction)

    def test_forwards_a_touch_or_no_crossing_do_nothing(self):
        self.assertEqual(self.held((1, 0)), 0)
        self.assertEqual(self.held((0, 0)), 0)
        self.assertEqual(self.held((0, 1), seconds=0.6), 0)
        self.assertEqual(self.held((0, 1), at_kerb=False), 0)


if __name__ == '__main__':
    unittest.main()
