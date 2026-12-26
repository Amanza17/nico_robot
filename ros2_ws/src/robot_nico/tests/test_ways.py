"""Whole detours of the pseudo-guided mode, and what a LiDAR beam proves free."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

from action_msgs.msg import GoalStatus
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from cloud_to_scan import clearing_ranges  # noqa: E402
from pseudo_guided import PseudoGuided, Standing, judge_detour  # noqa: E402


class DetourTest(unittest.TestCase):
    def test_round_a_car(self):
        left = [(0, 0), (2, 1.5), (6, 1.5), (8, 0)]
        self.assertEqual(judge_detour(left, 0, 0, 0.0), 1)
        self.assertEqual(judge_detour([(x, -y) for x, y in left], 0, 0, 0.0), -1)

    def test_any_heading(self):
        north = [(5, 5), (3.5, 7), (3.5, 11), (5, 13)]
        self.assertEqual(judge_detour(north, 5, 5, math.pi/2), 1)

    def test_not_what_was_asked(self):
        self.assertIsNone(judge_detour([(0, 0), (0, 5), (8, 5), (8, 0)], 0, 0, 0.0), 'round the block')
        self.assertIsNone(judge_detour([(0, 0), (-3, 1), (5, 1)], 0, 0, 0.0), 'turning back')
        self.assertIsNone(judge_detour([], 0, 0, 0.0))


class ClearingTest(unittest.TestCase):
    def test_grazing_beam_does_not_clear_beyond_its_neighbours(self):
        ranges = np.full(720, np.inf)
        ranges[100:110] = 2.0
        clear = clearing_ranges(ranges)
        self.assertAlmostEqual(clear[111], 1.9)
        self.assertTrue(np.isinf(clear[120]))

    def test_never_erases_what_it_sees(self):
        ranges = np.random.default_rng(0).uniform(0.5, 10, 720)
        self.assertTrue((clearing_ranges(ranges) < ranges).all())



class Done:
    """A future that already has its result."""

    def __init__(self, value):
        self.result = lambda: value

    def add_done_callback(self, callback):
        callback(self)


class PavementTest(unittest.TestCase):
    """A pavement along x, 1.3 m wide, between a wall and a kerb. Measured in Gazebo."""

    def push(self, left, forward, ready=True, seconds=2.0, walks=False, spin=None):
        cells = np.zeros((120, 120), np.int8)
        rows = np.arange(120)*0.05-3.0
        cells[(rows > 0.1) & (rows < 0.9)] = 100
        cells[(rows < -0.45) & (rows > -1.3)] = 100
        clock, said, goals = [0.0], [], []
        node = PseudoGuided.__new__(PseudoGuided)
        tf = NS(transform=NS(translation=NS(x=0.0, y=-0.15), rotation=NS(x=0.0, y=0.0, z=0.0, w=1.0)))
        node.__dict__.update(
            seconds=lambda: clock[0], owner='guided', direction=(left, forward), active_direction=(0, 0), heading=None,
            aside=None, grid=(cells, 0.05, -3.0, -3.0), grid_frame='odom', goal=None, sent_time=-9.0, generation=0,
            goal_handle=None, no_way_since=None, told=False, warned=-9.0, standing=Standing(), told_standing=False, waiting=None, detour=False, asking=False, asked_time=-9.0,
            tf=NS(lookup_transform=lambda *_: tf), nav=NS(server_is_ready=lambda: ready),
            planner=NS(server_is_ready=lambda: False), status=NS(publish=lambda _: None),
            speech=NS(service_is_ready=lambda: True, call_async=lambda request: said.append(request.text)))
        self.asked = []  # turns on the spot

        def turn(goal):
            self.asked.append(goal.target_yaw)
            if spin == 'done':
                tf.transform.rotation.z, tf.transform.rotation.w = 1.0, 0.0
            result = GoalStatus.STATUS_SUCCEEDED if spin == 'done' else GoalStatus.STATUS_ABORTED
            return Done(NS(accepted=spin != 'rejected', cancel_goal_async=lambda: None,
                           get_result_async=lambda: Done(NS(status=result))))
        node.spin = NS(server_is_ready=lambda: spin is not None, send_goal_async=turn)
        node.turning, node.refused, node.start = False, False, None
        node.p = lambda name: dict(goal_distance=2.5, renew_distance=1.4, base_frame='base')[name]
        node.send_goal = lambda goal, now: goals.append(goal)
        while clock[0] < seconds:
            node.direction_time = node.grid_time = clock[0]
            tf.transform.translation.x += 0.03*walks*(not node.refused)
            node.tick()
            clock[0] += 0.1
        return goals, said

    def test_no_way_to_the_side_is_said_without_walking(self):
        for left in (1, -1):
            self.assertEqual(self.push(left, 0), ([], ['Por ahí no hay paso.']))

    def test_says_that_it_is_not_ready_yet(self):
        self.assertEqual(self.push(0, 1, ready=False), ([], ['Todavía me estoy preparando. Espera un momento.']))

    def test_nav2_finds_no_way_and_it_is_said_once(self):
        """In the middle of the road the LiDAR sees it all free, but the map does not let it walk along the road."""
        self.assertEqual(self.push(0, 1, seconds=3.5)[1], [])
        self.assertEqual(self.push(0, 1, seconds=15.0)[1], ['Por ahí no hay paso.'])
        self.assertEqual(self.push(0, 1, seconds=5.0, walks=True)[1], [])
        self.assertEqual(self.push(1, 0, seconds=15.0)[1], ['Por ahí no hay paso.'], 'not twice in other words')

    def test_back_turns_on_the_spot(self):
        """Nav2 went on for 4 m to find room to turn, the opposite of what the person asked for."""
        goals, said = self.push(0, -1, spin='done')
        self.assertEqual([round(abs(a), 2) for a in self.asked], [3.14])
        self.assertEqual(said, [])
        self.assertLess(goals[0][0], -2.0)
        for spin in ('no room', 'rejected'):
            self.assertEqual(self.push(0, -1, seconds=15.0, spin=spin), ([], ['Aquí no puedo dar la vuelta.']), spin)
            self.assertEqual(len(self.asked), 1, 'it does not insist')
        self.push(0, 1, spin='done')
        self.assertEqual(self.asked, [])

    def test_never_goes_far_the_other_way(self):
        goals, said = self.push(0, -1, seconds=5.0, walks=True)  # without a turn on the spot, and Nav2 goes on
        self.assertEqual(said, ['Por ahí no hay paso.'])
        self.assertEqual(self.push(0, 1, seconds=5.0, walks=True)[1], [])

    def test_standing(self):
        still = Standing()
        self.assertFalse(still.update(0.0, (0.0, 0.0, 0.0)))
        self.assertFalse(still.update(3.9, (0.05, 0.0, 0.05)))
        self.assertTrue(still.update(4.1, (0.05, 0.0, 0.05)))
        self.assertFalse(still.update(4.2, (0.05, 0.0, 0.3)), 'turning is moving')
        self.assertFalse(still.update(9.0, None))
        self.assertFalse(still.update(9.1, (0.0, 0.0, 0.0)), 'a new push starts to count again')
        still.update(9.2, (0.0, 0.0, 3.1))
        self.assertTrue(still.update(14.0, (0.0, 0.0, -3.13)), 'around 180 degrees')

    def test_forward_still_walks(self):
        goals, said = self.push(0, 1)
        self.assertTrue(goals and not said)
        self.assertGreater(goals[0][0], 2.0)


if __name__ == '__main__':
    unittest.main()
