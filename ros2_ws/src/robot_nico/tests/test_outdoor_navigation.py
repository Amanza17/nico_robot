"""Exercise sequencing without moving a robot or requiring live Nav2."""
import importlib.util
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS, MethodType
import unittest
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, TransformStamped
from robot_localization.srv import FromLL
from rclpy.time import Time
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from outdoor_grid import near_origin  # noqa: E402

spec = importlib.util.spec_from_file_location('route', Path(__file__).resolve().parents[1] /
                                             'scripts/navigate_outdoor_route_server.py')
route = importlib.util.module_from_spec(spec)
spec.loader.exec_module(route)


class Future:
    def __init__(self, value=None, done=True):
        self.value, self.ready = value, done

    def done(self):
        return self.ready

    def result(self):
        return self.value


class NavigationTests(unittest.TestCase):
    def make_server(self, fail=False, cancel=False, look=lambda: None):
        events = []
        server = NS(nav_frame='outdoor_map', base_frame='base', trigger_radius=3.0,
                    navigation_timeout=10.0, server_timeout=1.0,
                    from_ll=object(), nav_state=object())
        # State used by pause/hold; no pause is requested unless a test sets it.
        server._paused = server._held = server._interrupt_pending = server._stop_requested = server._refused = False
        server._control_state, server._exact, server.stuck_at = Mock(), Mock(), None
        server.wait_resume = MethodType(route.NavigateOutdoorRouteServer.wait_resume, server)
        server.get_logger = lambda: Mock()
        server.get_clock = lambda: NS(now=lambda: Time(seconds=10))
        server.check_cancel = Mock()
        if cancel:
            # Initialization succeeds; cancellation occurs during navigation.
            server.check_cancel.side_effect = route.RouteCanceled
        server.wait_future = lambda future, *_: future.result()
        server.call = lambda client, request, *_: (
            NS(map_point=Point(x=request.ll_point.longitude, y=request.ll_point.latitude))
            if isinstance(request, FromLL.Request) else NS(current_state=NS(id=3)))
        server.switch_map = lambda plan, _: events.append(('map', plan['number']))
        server.stop_navigation = MethodType(route.NavigateOutdoorRouteServer.stop_navigation, server)
        def fails():  # always, or only the first N goals
            return fail if isinstance(fail, bool) else sum(e[0] == 'goal' for e in events) <= fail
        def send(goal):
            events.append(('goal', goal.pose.pose.position.x))
            final = [e for e in events if e[0] == 'map'][-1][1] == 3
            result = Future(NS(status=(GoalStatus.STATUS_ABORTED if fails() else
                                      GoalStatus.STATUS_SUCCEEDED)), done=fail is not False or final)
            def stop():
                events.append(('cancel', goal.pose.pose.position.x))
                result.ready = True
                result.value.status = GoalStatus.STATUS_CANCELED
                return Future()
            server.child_result = result
            return Future(NS(accepted=True, get_result_async=lambda: result, cancel_goal_async=stop))
        server.nav = NS(server_is_ready=lambda: True, send_goal_async=send)
        def transform(*_):
            tf = TransformStamped()
            tf.header.stamp = Time(seconds=10).to_msg()
            tf.transform.translation.x = ([0.0]+[e[1] for e in events if e[0] == 'goal'])[-1]
            return tf
        server.tf = NS(can_transform=lambda *_: True, lookup_transform=transform)
        server.publish_remaining = lambda *_: None
        server.trip, server.look_ahead = dict(walk=[(0.0, 0.0), (0.001, 0.0), (0.002, 0.0)], crossings=[], cuts=[]), lambda *_, **__: look()
        server.seconds = lambda: route.time.monotonic()
        server.with_room = server.line_up = lambda *_: None
        server.jammed = lambda *_: False
        server.turn_round = lambda *_: None
        server.face_crossing, server.check_kerb = lambda *_: False, lambda *_: None
        for name in ('way_by_the_road', 'depth_into_the_road', 'way_back_up', 'left_behind'):
            setattr(server, name, MethodType(getattr(route.NavigateOutdoorRouteServer, name), server))
        server.where = lambda *_: NS(x=0.0, y=0.0)
        server.free_again = MethodType(route.NavigateOutdoorRouteServer.free_again, server)
        server.map_since, server.costmap, server.cost = 0, None, lambda *_: 0
        server.wait_map = MethodType(route.NavigateOutdoorRouteServer.wait_map, server)
        server.wait_retry = lambda *_: events.append(('retry',))
        return server, events

    def run_route(self, server, status=('ready', 'ready', 'ready'), making=None):
        points = [(0.0, 0.0), (0.001, 0.0), (0.002, 0.0)]
        plans = [dict(number=i + 1, radius_m=10.0, status=status[i]) for i in range(3)]
        self.plans = plans
        with patch.object(route.rclpy, 'ok', return_value=True):
            route.NavigateOutdoorRouteServer.navigate_route(server, points, plans, Mock(),
                                                             making or dict(stop=False, error=None))

    def test_triggers_cancel_before_switch_and_final_success(self):
        server, events = self.make_server()
        self.run_route(server)
        self.assertEqual(events, [('map', 1), ('goal', .001), ('cancel', .001),
                                  ('map', 2), ('goal', .002), ('cancel', .002),
                                  ('map', 3), ('goal', .002)])

    def test_does_not_turn_back_for_a_point_left_behind(self):
        """After crossing at Dolores Ibarruri the next point was half a metre behind: it looped and faced the road again."""
        def standing(x, degrees=0.0):
            tf = TransformStamped()
            tf.header.stamp = Time(seconds=10).to_msg()
            tf.transform.translation.x = x
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(math.radians(degrees)/2), math.cos(math.radians(degrees)/2)
            return lambda *_: tf
        server, events = self.make_server()
        for x, degrees, behind in ((0.5, 0, True), (0.5, 90, True), (0.5, 180, False), (0.5, 140, False),
                                   (-0.5, 0, False), (1.5, 0, False)):
            server.tf.lookup_transform = standing(x, degrees)
            self.assertEqual(server.left_behind(Point()), behind, (x, degrees))
        server.tf.lookup_transform = standing(0.0015)
        self.run_route(server)
        self.assertEqual(events[:3], [('map', 1), ('map', 2), ('goal', .002)], 'the map of that point is loaded all the same')
        # The places where a crossing begins and ends are never skipped.
        for edge in ('foot', 'landing'):
            server, events = self.make_server()
            server.tf.lookup_transform = standing(0.0015)
            server.trip['crossings'] = [{edge: (0.001, 0.0)}]
            self.run_route(server)
            self.assertEqual(events[:2], [('map', 1), ('goal', .001)], edge)

    def test_nav_failure_does_not_switch(self):
        server, events = self.make_server(fail=True)
        with self.assertRaisesRegex(RuntimeError, 'Nav2 failed'):
            self.run_route(server)
        # Second failure: something may stand on the point, so it tries the next one, only once.
        self.assertEqual(events, [('map', 1), ('goal', .001), ('retry',), ('goal', .001),
                                  *[('goal', .002), ('retry',)]*3, ('goal', .002)])

    def test_one_abort_does_not_lose_the_trip(self):
        server, events = self.make_server(fail=1)
        self.run_route(server)
        self.assertEqual(events, [('map', 1), ('goal', .001), ('retry',), ('goal', .001),
                                  ('map', 2), ('goal', .002), ('map', 3), ('goal', .002)])

    def test_goes_on_to_the_next_point_if_one_is_occupied(self):
        server, events = self.make_server(fail=2)
        self.run_route(server)
        self.assertEqual(events, [('map', 1), ('goal', .001), ('retry',), ('goal', .001), ('goal', .002),
                                  ('map', 3), ('goal', .002)])

    def test_parent_cancellation_stops_child(self):
        server, events = self.make_server(cancel=True)
        with self.assertRaises(route.RouteCanceled):
            self.run_route(server)
        self.assertEqual(events[-1], ('cancel', .001))
        self.assertEqual(sum(e[0] == 'map' for e in events), 1)

    def test_hold_cancels_and_resumes_same_point(self):
        server, events = self.make_server()
        transform = server.tf.lookup_transform
        server._held = False
        calls = []

        def hold_once(*args):
            if not calls and events[-1][0] == 'goal':  # a crossing appears during the first segment
                calls.append(1)
                server._held = True
                tf = transform()
                tf.transform.translation.x = -100.0
                return tf
            return transform()
        server.tf.lookup_transform = hold_once

        def release(_):
            events.append(('sleep', server._held))
            if len(events) > 4:
                server._held = False
        with patch.object(route.time, 'sleep', release):
            self.run_route(server)
        goals = [e[1] for e in events if e[0] == 'goal']
        self.assertEqual(goals[:2], [.001, .001], 'the interrupted point is retried')
        self.assertEqual([e[1] for e in events if e[0] == 'map'], [1, 2, 3])

    def cut_at(self, ahead, kind, seconds=1e9, fail=False, stuck=False):
        """Something cuts the pavement `ahead` metres in front of a robot that is always at x = 0."""
        clock, found = [0.0], []
        spot = dict(at=(ahead+0.1, 0.0), before=(ahead, 0.0), after=None, heading=0.0)
        server, events = self.make_server(fail=fail, look=lambda: spot if clock[0] < seconds else None)
        server.navigation_timeout = 300.0
        server.trip['ground'] = NS(at=lambda *_: kind)
        near = NS(x=0.0, y=0.0)
        server.where = lambda *_: near
        still = TransformStamped()
        still.header.stamp, still.transform.translation.x = Time(seconds=10).to_msg(), -50.0
        moving = server.tf.lookup_transform
        server.tf.lookup_transform = lambda *_: still if clock[0] < min(seconds, 100.0) else moving()

        def sleep(t):
            clock[0] += t
            if not stuck and clock[0] > 5 and ahead > 3 and [e for e in events if e[0] == 'goal'][-1][1] == ahead-1.2:
                server.child_result.ready = True  # it reaches the place before the cut
        with patch.object(route, 'time', NS(monotonic=lambda: clock[0], sleep=sleep)):
            try:
                self.run_route(server)
            except route.PavementCut as cut:
                found = cut.spot
        return clock[0], events, found

    def test_a_cut_beside_nico_is_reported_after_some_patience(self):
        seconds, events, found = self.cut_at(1.0, 1)
        self.assertEqual(found['before'], (1.0, 0.0))
        self.assertTrue(route.CUT_PATIENCE <= seconds < route.CUT_PATIENCE+2)
        self.assertEqual(events, [('map', 1), ('goal', .001), ('cancel', .001)])

    def test_a_cut_far_away_is_looked_at_from_near(self):
        _, events, found = self.cut_at(6.0, 1)
        self.assertTrue(found)
        self.assertEqual([e for e in events if e[0] == 'goal'], [('goal', .001), ('goal', 4.8)])

    def test_a_place_it_cannot_reach_does_not_keep_it_pushing(self):
        # Seen in Gazebo: against a lamp post, pushing for minutes towards the place where it wanted to wait.
        seconds, events, found = self.cut_at(6.0, 1, stuck=True)
        self.assertTrue(found)
        self.assertEqual([e for e in events if e[0] == 'goal'], [('goal', .001), ('goal', 4.8)])
        least = route.APPROACH_LIMIT+route.CUT_PATIENCE-1.0
        self.assertTrue(least <= seconds < least+5, seconds)

    def test_a_point_against_a_wall_is_moved_to_the_middle(self):
        # The pavement goes along y in the grid, which is turned 90 degrees, and is free for x in (-1, 0.3).
        server, _ = self.make_server()
        tf = TransformStamped()
        tf.transform.rotation.z = tf.transform.rotation.w = math.sqrt(0.5)
        tf.transform.translation.x = 10.0
        server.tf.lookup_transform = lambda *_: tf
        server.cost = lambda x, y: 100 if not 8.8 < x < 10.5 else 99 if not 9.0 < x < 10.3 else int(abs(x-9.65)*100)
        place = MethodType(route.NavigateOutdoorRouteServer.with_room, server)
        self.assertIsNone(place(Point(x=5.0, y=0.0), 0.0), 'there is room: it stays')
        x, y, yaw = place(Point(x=5.0, y=-0.4), 0.0)
        self.assertAlmostEqual(x, 9.65, delta=0.06)
        self.assertAlmostEqual(y, 5.0)
        self.assertAlmostEqual(yaw, math.pi/2)
        server.cost = lambda *_: 100
        self.assertIsNone(place(Point(x=5.0, y=-0.4), 0.0), 'no room anywhere: leave it as it is')

    def test_turns_where_it_stands_if_the_way_is_behind(self):
        server, _ = self.make_server()
        tf = TransformStamped()
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(math.pi/4), math.cos(math.pi/4)  # it looks along y
        server.tf.lookup_transform = lambda *_: tf
        turns = []
        server.spin = NS(server_is_ready=lambda: True)
        server.short_move = lambda client, goal, handle: turns.append(math.degrees(goal.target_yaw))
        turn = MethodType(route.NavigateOutdoorRouteServer.turn_round, server)
        for x, y in ((0, 9), (9, 0), (3, -9), (-3, -9), (0.1, -0.5)):
            pose = NS(header=NS(frame_id='outdoor_map'), pose=NS(position=Point(x=float(x), y=float(y))))
            turn(Mock(), pose)
        self.assertEqual([round(t) for t in turns], [-162, 162], 'the shortest way, and not when it is beside or very near')

    def at_a_crossing(self, x, y, yaw):
        """A road along x, between y = 0 and 6, crossed at x = 10 towards the north."""
        server, _ = self.make_server()
        tf = TransformStamped()
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(math.radians(yaw)/2), math.cos(math.radians(yaw)/2)
        server.tf.lookup_transform = lambda *_: tf
        server.where = lambda *_: tf.transform.translation
        server.trip.update(crossings=[dict(kind='bypass', x=10.0, y=0.0, yaw=0.0, length=9.0),
                                      dict(x=10.0, y=0.0, yaw=math.pi/2, length=6.0)], measured=[])
        server.spin, server.turns = NS(server_is_ready=lambda: True), []
        server.short_move = lambda client, goal, handle: server.turns.append(round(math.degrees(goal.target_yaw)))
        for name in ('crossing_here', 'face_crossing', 'check_kerb'):
            setattr(server, name, MethodType(getattr(route.NavigateOutdoorRouteServer, name), server))
        return server

    def test_looks_across_before_going_down_the_kerb(self):
        for x, y, yaw, there, at_it, turns in ((10.3, -0.4, 10, (10, 6.5), True, [80]), (10.3, -0.4, 100, (10, 6.5), True, []),
                                               (10.3, -0.4, 10, (14, -0.7), False, []),  # it goes on along the pavement
                                               (12.0, -0.4, 10, (10, 6.5), False, []), (10.3, 2.0, 10, (10, 6.5), False, [])):
            server = self.at_a_crossing(x, y, yaw)
            self.assertEqual((server.face_crossing(Mock(), there), server.turns), (at_it, turns), (x, y, yaw, there))

    def test_does_not_cross_where_it_could_not_go_up_again(self):
        for kerb, avoided in ((0.16, True), (0.10, False), (None, False)):
            server = self.at_a_crossing(10.3, -0.4, 10)
            server._held, server._avoid, server.announce, asked = True, Mock(), Mock(), []
            server.measure_kerb = lambda *a, kerb=kerb, window: (asked.append(window), kerb)[1]
            server.check_kerb(Mock())
            server.check_kerb(Mock())
            self.assertEqual(len(asked), 1, 'once is enough')
            np.testing.assert_allclose(asked[0], (-1.0, 0.4), atol=1e-6, err_msg='only in front of the crossing')
            self.assertEqual((server._refused, server._avoid.publish.called), (avoided, avoided))

    def jam(self, answer, behind=lambda t: False, tail=1):
        """Nico askew between a lamp post and a wall. answer: seconds until A. behind: whether something stops it at t."""
        server, _ = self.make_server()
        clock, pose, said, sent = [0.0], [-0.35, 0.33, 0.35], [], []
        server.boxed, server.confirmed, server.backed, server._refused = 0.0, False, [], False
        server.braked, server.costmap = -math.inf, object()
        server.trip.update(walk=[(100.0, 0.0), (120.0, 0.0)], ground=NS(at=lambda x, y: tail if x < 109.0 else 1))
        server.cost = lambda x, y: 100 if math.hypot(x, y) < 0.27 or y > 0.55 or y < -0.42 else 20
        server.announce, server.get_logger = said.append, lambda: Mock()
        server.where = lambda frame, _: NS(x=pose[0]+(110.0 if frame == 'utm' else 0.0), y=pose[1])
        for name in ('jammed', 'step_back'):
            setattr(server, name, MethodType(getattr(route.NavigateOutdoorRouteServer, name), server))
        command = [route.Twist()]
        server._walk = NS(publish=lambda m: (command.__setitem__(0, m), sent.append(m.linear.x)))

        def look(*_):
            tf = TransformStamped()
            tf.transform.translation.x, tf.transform.translation.y = pose[:2]
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin(pose[2]/2), math.cos(pose[2]/2)
            return tf
        server.tf.lookup_transform = look

        def sleep(t):
            clock[0] += t
            server.confirmed |= answer is not None and abs(clock[0]-answer) < t
            if not behind(clock[0]):
                v, w = command[0].linear.x, command[0].angular.z
                pose[:] = pose[0]+v*math.cos(pose[2])*t, pose[1]+v*math.sin(pose[2])*t, pose[2]+w*t
        return server, clock, pose, said, sent, patch.object(route, 'time', NS(monotonic=lambda: clock[0], sleep=sleep))

    def test_gets_out_of_a_jam_backwards_with_permission(self):
        server, clock, pose, said, sent, time = self.jam(answer=5.0)
        with time:
            self.assertTrue(server.jammed(NS(x=109.65, y=0.33), route.JAM_LIMIT+1))
            self.assertFalse(server.jammed(NS(x=109.65, y=0.33), 1.0), 'it has just stopped')
            server.boxed = -math.inf
            self.assertFalse(server.jammed(NS(x=109.65, y=0.33), 60.0), 'nothing stops it')
            server.braked = 0.0
            self.assertTrue(server.jammed(NS(x=109.65, y=0.33), route.JAM_LIMIT+1), 'it could turn, but not pass')
            server.cost = lambda x, y, cost=server.cost: cost(x-20.0, y)
            self.assertFalse(server.jammed(NS(x=109.65, y=0.33), 60.0), 'somebody in front in a wide place')
            server.cost = lambda x, y, cost=server.cost: cost(x+20.0, y)
            self.assertTrue(server.step_back(Mock()))
        self.assertGreaterEqual(clock[0], 5.0, 'not before A')
        self.assertTrue(-1.7 < pose[0] < -1.4 and abs(pose[1]-0.41) < 0.08 and abs(pose[2]) < 0.12, pose)
        self.assertEqual(sent[-1], 0.0)
        self.assertIn('pulsa A', said[0])

    def test_nobody_answers_the_jam_and_it_does_not_move(self):
        server, clock, pose, _, sent, time = self.jam(answer=None)
        with time:
            self.assertFalse(server.step_back(Mock()))
            server.boxed = clock[0]
            self.assertFalse(server.jammed(NS(x=109.65, y=0.33), 60.0), 'it does not ask for ever')
        self.assertEqual((pose, sent), ([-0.35, 0.33, 0.35], []))

    def test_stops_going_back_with_something_behind_or_the_road(self):
        server, _, pose, said, sent, time = self.jam(answer=1.0, behind=lambda t: True)
        with time:
            self.assertFalse(server.step_back(Mock()))
        self.assertIn('Hay algo detrás', said[-1])
        server, _, pose, _, sent, time = self.jam(answer=1.0, tail=route.ROADWAY)
        with time:
            server.step_back(Mock())
        self.assertTrue(pose[0]-0.7 > -1.1 and sent[-1] == 0.0, pose)

    def test_only_gets_in_line_with_a_gap_once_and_never_at_a_crossing(self):
        server, *_ = self.jam(answer=None)
        server.line_up = MethodType(route.NavigateOutdoorRouteServer.line_up, server)
        server.costmap, server.ahead, lined = object(), [], []
        there = TransformStamped()
        there.transform.translation.x, there.transform.rotation.w = -3.0, 1.0
        server.tf.lookup_transform = lambda *_: there
        found = server.line_up(NS(x=107.0, y=0.0), lined)
        (x, y), gap = found['place'], found['gap']
        self.assertTrue(-1.9 < x < -1.4 and abs(y-0.41) < 0.16 and abs(gap[0]) < 0.3 and gap[2] == 0.0 and not found['ready'])
        self.assertIsNone(server.line_up(NS(x=107.0, y=0.0), lined), 'once')
        server.ahead = [(110.5, 0.0)]
        self.assertIsNone(server.line_up(NS(x=107.0, y=0.0), []), 'the point where it goes is before it is through')
        server.ahead = [(120.0, 0.0)]
        there.transform.translation.x, there.transform.translation.y = -1.7, 0.4
        self.assertTrue(server.line_up(NS(x=108.3, y=0.4), [])['ready'])
        server.trip['crossings'] = [dict(x=111.0, y=0.5, yaw=math.pi/2, length=5.0)]
        self.assertIsNone(server.line_up(NS(x=107.0, y=0.0), []), 'the crossing has its own points')

    def through(self, pose, blocked=lambda t: False, ground=lambda x, y: 1):
        """Passes the gap of jam() from pose. blocked: whether motion_gate stops it at t."""
        server, clock, _, said, sent, time = self.jam(answer=None, behind=blocked)
        body, server.limit, server.scan, server.narrow = server.tf.lookup_transform, '', None, None
        server.trip['ground'], server.where = NS(at=ground), lambda *_: NS(x=110.0, y=0.0)
        server.pass_gap = MethodType(route.NavigateOutdoorRouteServer.pass_gap, server)
        server.cost = lambda x, y, cost=server.cost: cost(x, y)+(20 if y > 0.1 else 0)  # dearer near the wall
        start = body().transform.translation  # jam() starts from its own place
        moved = [pose[0]-start.x, pose[1]-start.y, pose[2]-0.35]
        angles = np.arange(720)*math.pi/360-math.pi

        def look(*_):
            tf = body()
            t, yaw = tf.transform.translation, 2*math.atan2(tf.transform.rotation.z, tf.transform.rotation.w)
            c, s = math.cos(moved[2]), math.sin(moved[2])  # the same movement, begun from another place
            dx, dy = t.x-start.x, t.y-start.y
            t.x, t.y = start.x+moved[0]+c*dx-s*dy, start.y+moved[1]+s*dx+c*dy
            tf.transform.rotation.z, tf.transform.rotation.w = math.sin((yaw+moved[2])/2), math.cos((yaw+moved[2])/2)
            here[:] = t.x, t.y, yaw+moved[2]
            # Beams against a post of 10 cm at the origin and a wall at y = 0.7.
            a, ranges = angles+here[2], np.full(720, np.inf)
            up = np.sin(a) > 1e-3
            ranges[up] = (0.7-t.y)/np.sin(a[up])
            along, off = -(t.x*np.cos(a)+t.y*np.sin(a)), np.abs(t.x*np.sin(a)-t.y*np.cos(a))
            post = (off < 0.1) & (along > 0)
            ranges[post] = np.minimum(ranges[post], along[post]-np.sqrt(0.01-off[post]**2))
            server.scan = NS(header=tf.header, ranges=ranges, angle_min=-math.pi, angle_increment=math.pi/360)
            return tf
        here = [0.0, 0.0, 0.0]
        server.tf = NS(lookup_transform=look, can_transform=lambda *_: True)
        with time:
            look()
            done = server.pass_gap(Mock(), (0.0, 0.34, 0.0))  # the map says 6 cm less than what there is
        return done, here, said, sent, clock[0]

    def test_goes_through_a_gap_by_the_middle_that_the_lidar_sees(self):
        for pose in ((-1.7, 0.4, 0.0), (-1.7, 0.3, 0.2), (-1.4, 0.5, -0.2)):
            done, here, said, sent, _ = self.through(pose)
            self.assertTrue(done and 0.6 < here[0] < 2.2 and 0.0 < here[1] < 0.25 and abs(here[2]) < 0.36, here)  # away from it
            self.assertEqual((sent[-1], len(said)), (0.0, 1))

    def test_somebody_in_the_gap_and_nav2_goes_on(self):
        done, here, _, sent, seconds = self.through((-1.7, 0.4, 0.0), blocked=lambda t: t > 2.0)
        self.assertTrue(not done and here[0] < -1.2 and sent[-1] == 0.0 and 6.0 < seconds < 9.0, (here, seconds))

    def test_never_leaves_the_pavement_in_a_gap(self):
        # The kerb cuts across the way a little before the gap: it was read from a stretch of the route that is askew.
        kerb = lambda x, y: route.ROADWAY if x > 109.0 else 1  # noqa: E731
        done, here, _, sent, _ = self.through((-1.7, 0.4, 0.0), ground=kerb)
        self.assertTrue(not done and sent[-1] == 0.0 and here[0]+0.4 < -1.0+0.05, here)

    def test_a_gap_it_does_not_manage_to_pass_is_a_cut(self):
        # The gap is enough for the planner, so nothing is cut, but Nico stands in front of it for ever.
        clock, spot = [0.0], dict(at=(4.6, 0.0), before=(4.5, 0.0), after=None, heading=0.0)
        server, _ = self.make_server()
        server.look_ahead = lambda *_, **__: spot if server.stuck_at else None
        server.navigation_timeout, server.trip['ground'] = 300.0, NS(at=lambda *_: 1)
        server.where = lambda *_: NS(x=min(clock[0], 20.0)*0.2, y=0.0)  # it advances until t = 20
        far = TransformStamped()
        far.header.stamp, far.transform.translation.x = Time(seconds=10).to_msg(), -50.0
        server.tf.lookup_transform = lambda *_: far

        def sleep(t):
            clock[0] += t
        with patch.object(route, 'time', NS(monotonic=lambda: clock[0], sleep=sleep)):
            with self.assertRaises(route.PavementCut):
                self.run_route(server)
        least = 20+route.APPROACH_LIMIT+route.CUT_PATIENCE-3
        self.assertTrue(least <= clock[0] < least+8, clock[0])

    def test_people_who_move_away_are_not_a_cut(self):
        _, events, found = self.cut_at(1.0, 1, seconds=5.0)
        self.assertFalse(found)
        self.assertEqual([e[1] for e in events if e[0] == 'map'], [1, 2, 3])

    def test_cars_on_a_crossing_get_more_time(self):
        seconds, _, found = self.cut_at(1.0, route.CROSSING)
        self.assertTrue(found and route.CROSSING_PATIENCE <= seconds < route.CROSSING_PATIENCE+2)

    def test_nav2_giving_up_at_a_cut_is_not_a_failure(self):
        seconds, events, found = self.cut_at(1.0, 1, fail=True)
        self.assertTrue(found and seconds >= route.CUT_PATIENCE)
        self.assertNotIn(('retry',), events)

    def test_the_pavement_gets_free_while_the_person_decides(self):
        # every: seconds between costmaps. since: when the map was changed (Nav2 starts it without what the LiDAR saw).
        # freed: where it already said so once and it was cut again.
        for kind, by_road, every, since, expected, freed in (
                ('bypass', None, 1.0, 0.0, True, ()), ('bypass', None, 1.0, 0.0, True, [(9.0, 0.0)]),
                ('bypass', None, 1.0, 0.0, False, [(1.0, 0.0)]), ('bypass', dict(at=(1, 0)), 1.0, 0.0, False, ()), (None, None, 1.0, 0.0, False, ()),
                ('bypass', None, 50.0, 0.0, False, ()), ('bypass', None, 1.0, 118.5, False, ())):
            server, _ = self.make_server()
            clock = [0.0]
            server.trip.update(crossings=[dict(kind=kind, x=1.0, y=0.0)], ground=NS(at=lambda *_: 1), freed=freed)
            server.ahead, server.where = [(5.0, 0.0)], lambda *_: NS(x=0.0, y=0.0)
            server.look_ahead = lambda *_, by_the_road=True, found=by_road: None if by_the_road else found
            server._held, server.map_since = True, since*1e9

            def sleep(t):
                clock[0] += t
                server._held = clock[0] < 20
                stamp = Time(seconds=100+clock[0]//every*every).to_msg()
                server.costmap = NS(header=NS(stamp=stamp))
            with patch.object(route, 'time', NS(monotonic=lambda: clock[0], sleep=sleep)):
                if expected:
                    with self.assertRaises(route.PavementFree):
                        self.run_route(server)
                    self.assertLess(clock[0], 5.0)
                else:
                    self.run_route(server)

    def test_goes_back_if_what_it_goes_round_is_too_long(self):
        for places, expected in (([(1, 0), (2, 1.5), (5, 1.5), (4, 1.5), (3, 1.5)], True),
                                 ([(1, 0), (2, 1.5), (5, 1.5)], True),  # stands there
                                 ([(1, 0), (2, 1.5), (5, 1.5), (7, 0), (9, 0), (11, 0), (13, 0)], False),
                                 ([(1, 0), (0, 0), (-1, 0), (1, 0), (13, 0)], False)):  # never went down
            server, _ = self.make_server()
            clock, cut = [0.0], dict(at=(2.0, 0.0))
            server.navigation_timeout = 100.0
            server.trip.update(crossings=[dict(kind='bypass', x=1.0, y=0.0, yaw=0.0, length=12.0, side=1, kerb=0.75)], cuts=[cut],
                               ground=NS(at=lambda x, y: route.ROADWAY if y > 0.75 else 1))
            server.where = lambda *_, places=places: NS(**dict(zip('xy', places[min(int(clock[0]/2), len(places)-1)])))
            moving, far = server.tf.lookup_transform, TransformStamped()
            far.header.stamp, far.transform.translation.x = Time(seconds=10).to_msg(), -50.0
            server.tf.lookup_transform = lambda *_, moving=moving, until=40.0 if expected else 14.0: far if clock[0] < until else moving()

            def sleep(t):
                clock[0] += t
            with patch.object(route, 'time', NS(monotonic=lambda: clock[0], sleep=sleep)):
                if expected:
                    with self.assertRaises(route.PavementCut) as raised:
                        self.run_route(server)
                    self.assertIs(raised.exception.spot, cut)
                    self.assertEqual(server.trip['cuts'], [cut], 'another_way() takes it away')
                else:
                    self.run_route(server)

    def test_the_same_thing_seen_from_the_road_is_not_another_cut(self):
        first, seen = dict(at=(2.0, 0.0), before=(1.0, 0.0)), dict(at=(6.0, 1.5), before=(5.0, 1.5))
        for went, spot, cuts, waits in (('back', seen, [], True), ('back', first, [], True),
                                        ('beyond', seen, [first], False), (None, seen, [first], True)):
            server = NS(trip=dict(cuts=[first], tried=[(1.0, 0.0)], kerbs=[], ground=None, length=20.0), left=10.0, ahead=[],
                        base_frame='base', where=lambda *_: NS(x=1.0, y=0.0), announce=Mock(), get_logger=lambda: Mock(),
                        back_to_the_pavement=lambda _, went=went: went, wait_until_free=Mock(), measure_kerb=lambda *_: None)

            def walk_from(here, ground, ways=None, server=server):
                if ground and ways is not None:  # no way while something is cut
                    raise route.NoWalkway
                return ['points'], []
            server.walk_from = walk_from
            with patch.object(route, 'close_off', lambda _, cuts: list(cuts)), patch.object(route, 'way_round', lambda *_: None):
                self.assertEqual(route.NavigateOutdoorRouteServer.another_way(server, spot, None), (['points'], []))
            self.assertEqual(server.trip['cuts'], cuts, went)
            self.assertEqual(server.wait_until_free.called, waits, went)

    def test_turning_back_goes_up_wherever_the_pavement_is_free(self):
        for free_at, expected, places in ((None, 'back', [4.0, 0.0]), (0.0, 'beyond', [9.0]), (3.0, 'beyond', [4.0, 9.0])):
            clock, sent, at = [0.0], [], [(8.0, 1.5)]
            server = NS(trip=dict(tried=[1], crossings=[]), base_frame='base', announce=Mock(), _exact=Mock(), nav=Mock(), wait_resume=Mock(),
                        _held=False, _paused=False, _stop_requested=False, check_cancel=Mock(), server_timeout=1.0, seconds=lambda: clock[0],
                        get_clock=lambda: NS(now=lambda: Time(seconds=1)), stop_navigation=Mock(), last_steps_up=lambda _: True)
            server.way_by_the_road = lambda: dict(x=0.0, y=0.0, yaw=0.0, side=1, kerb=0.75, length=12.0, down=(4.0, 1.65), cut=2.0)
            server.where = lambda target, _=None, at=at: NS(x=0.0, y=0.0) if _ == route.FRAME else NS(x=at[0][0], y=at[0][1])
            server.depth_into_the_road = lambda at=at: at[0][1]-0.75
            server.way_back_up = lambda free_at=free_at, clock=clock: (
                (9.0, 0.0, -1.0) if free_at is not None and clock[0] >= free_at else None)

            def send(goal, sent=sent, clock=clock, at=at):
                place, since = goal.pose.pose.position, clock[0]
                sent.append(place.x)

                def done():
                    if clock[0] > since+6.0:
                        at[0] = place.x, place.y
                    return clock[0] > since+6.0
                return NS(get_result_async=lambda: NS(done=done, result=lambda: NS(status=GoalStatus.STATUS_SUCCEEDED)))
            server.nav.send_goal_async, server.wait_future = send, lambda child, *_: child

            def sleep(t, clock=clock):
                clock[0] += t
            with patch.object(route, 'time', NS(monotonic=lambda: 0.0, sleep=sleep)):
                self.assertEqual(route.NavigateOutdoorRouteServer.back_to_the_pavement(server, None), expected)
            self.assertEqual(sent, places)

    def test_goes_back_up_beyond_what_it_goes_round(self):
        server, _ = self.make_server()
        clock, sent, send = [0.0], [], server.nav.send_goal_async
        places = [(1, 0), (2, 1.5), (4, 1.5), (6, 1.5), (7, 0.5), (8, 0), (9, 0), (11, 0), (13, 0)]
        server.navigation_timeout = 100.0
        server.trip.update(crossings=[dict(kind='bypass', x=1.0, y=0.0, yaw=0.0, length=12.0, side=1, kerb=0.75)],
                           cuts=[dict(at=(2.0, 0.0))], ground=NS(at=lambda x, y: route.ROADWAY if y > 0.75 else 1))
        server.where = lambda *_: NS(**dict(zip('xy', places[min(int(clock[0]/2), len(places)-1)])))
        server.way_back_up = lambda: (7.0, 0.0, -1.0) if server.where().x > 5 and server.where().y > 1 else None
        moving, far = server.tf.lookup_transform, TransformStamped()
        far.header.stamp, far.transform.translation.x = Time(seconds=10).to_msg(), -50.0
        server.tf.lookup_transform = lambda *_: far if clock[0] < 16.0 else moving()

        def record(goal):
            sent.append((goal.pose.header.frame_id, goal.pose.pose.position.x, server._exact.publish.call_args[0][0].data))
            return send(goal)
        server.nav.send_goal_async = record
        server.last_steps_up = lambda _: True

        def sleep(t):
            clock[0] += t
        with patch.object(route, 'time', NS(monotonic=lambda: clock[0], sleep=sleep)):
            self.run_route(server)
        up = [k for k, (frame, *_) in enumerate(sent) if frame == route.FRAME]
        self.assertEqual([sent[k] for k in up], [(route.FRAME, 7.0, 'exact_goal_checker')])
        self.assertEqual(sent[up[0]+1], ('outdoor_map', sent[0][1], 'general_goal_checker'), 'and then goes on as before')

    def test_waits_for_a_map_that_is_still_being_made(self):
        server, events = self.make_server()

        def sleep(_):
            if self.plans[1]['status'] != 'ready':
                events.append(('wait',))
                self.plans[1]['status'] = 'ready'
        with patch.object(route.time, 'sleep', sleep):
            self.run_route(server, status=('ready', 'generating', 'ready'))
        self.assertEqual(events[:5], [('map', 1), ('goal', .001), ('cancel', .001), ('wait',), ('map', 2)])

    def test_generator_failure_on_the_way_stops_the_trip(self):
        server, events = self.make_server()
        with self.assertRaisesRegex(RuntimeError, 'no space'):
            self.run_route(server, status=('ready', 'generating', 'pending'),
                           making=dict(stop=False, error=RuntimeError('no space')))
        self.assertEqual(events, [('map', 1), ('goal', .001), ('cancel', .001)])

    def test_map_load_failure_stops_sequence(self):
        frame = TransformStamped()
        frame.transform.translation.x, frame.transform.translation.y = 428700.0, 4461500.0
        asked = []
        server = NS(load_map=object(), call=lambda _, request, *__: asked.append(request.map_url) or NS(result=1),
                    tf=NS(lookup_transform=lambda *_: frame), base_frame='base', trip=dict(crossings=[]))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'costmap_nav2.yaml'
            path.write_text('image: costmap_nav2.pgm\nresolution: 0.25\norigin: [428651.25, 4461420.5, 0.0]\n')
            with self.assertRaisesRegex(RuntimeError, 'Cannot load map'):
                route.NavigateOutdoorRouteServer.switch_map(server, dict(number=2, map_yaml_path=str(path)), Mock())
            shifted = yaml.safe_load(Path(asked[0]).read_text())
        self.assertEqual(shifted['origin'], [-48.75, -79.5, 0.0])
        self.assertEqual(shifted['image'], 'costmap_nav2.pgm')

    def test_utm_does_not_fit_in_the_floats_of_a_costmap(self):
        self.assertGreaterEqual(np.spacing(np.float32(4461457.0)), 0.5)
        x, y = near_origin(428676.4, 4461457.8)
        self.assertLess(np.spacing(np.float32(max(abs(428676.4-x), abs(4461457.8-y))+2000)), 0.001)


class ZebraOnATrip(unittest.TestCase):
    """What the supervisor does with a zebra crossing that the camera sees and the route does not have."""
    AT = (100.0, 50.0, 0.0)

    def judge(self, phase='clear', seen=True, **trip):
        import crossing_supervisor
        node = NS(route=dict(dict(frame='utm', crossings=[], active=True), **trip), map=dict(frame='utm', crossings=[]),
                  fsm=NS(phase=phase), turning=False, pose_in=lambda frame: self.AT)
        observation = dict(crosswalk_confirmed=seen, crosswalk_distance=1.2, crossing_length=None)
        return crossing_supervisor.CrossingSupervisor.with_route(node, observation, self.AT)['crosswalk_confirmed']

    def test_sunny_slabs_far_from_any_road(self):
        self.assertFalse(self.judge(quiet=[(99.0, 50.0)]))
        self.assertTrue(self.judge(quiet=[(90.0, 50.0)]), 'that place is not this one: there may be a road here')

    def test_when_in_doubt_it_stops(self):
        self.assertTrue(self.judge(), 'a route that does not say it')
        self.assertTrue(self.judge(active=False, quiet=[(100.0, 50.0)]), 'without a trip')
        self.assertTrue(self.judge(phase='waiting', quiet=[(100.0, 50.0)]), 'it is already in front of it')

    def test_a_crossing_of_the_route_always_counts(self):
        one = dict(x=101.0, y=50.0, yaw=0.0, length=6.0)
        self.assertTrue(self.judge(crossings=[one], quiet=[(100.0, 50.0)]))
        self.assertTrue(self.judge(seen=False, crossings=[one], quiet=[(100.0, 50.0)]), 'even if the camera does not see it')


if __name__ == '__main__':
    unittest.main()
