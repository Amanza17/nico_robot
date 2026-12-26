"""Ring decoding, stop latch and collision envelope."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root/'scripts'))
from motion_core import MissionWatch, MotionState, RingDecoder, boxed_in, limit_velocity, time_to_collision  # noqa: E402
from pseudo_guided import choose_goal  # noqa: E402

CONFIG = yaml.safe_load((root/'config/ring_joystick.yaml').read_text())


def buttons(*indices):
    return [int(i in indices) for i in range(12)]


class Ring(unittest.TestCase):
    """Uses the exact samples recorded from the real ring on 2026-12-23."""

    def setUp(self):
        self.ring = RingDecoder(CONFIG, CONFIG['functions'])

    def test_recorded_gestures(self):
        for axes, expected in (((0, 1), (0, 1)), ((0, -1), (0, -1)),
                               ((1, 0), (1, 0)), ((-1, 0), (-1, 0))):
            self.assertEqual(self.ring.decode(axes, buttons()), ([], expected))
        for pressed, event in (((4, 9), 'confirm'), ((0,), 'mode'), ((3, 8), 'cancel'),
                               ((1,), 'describe'), ((6,), 'stop'), ((7,), 'stop')):
            self.assertEqual(self.ring.decode((0, 0), buttons(*pressed))[0], [event])
            self.assertEqual(self.ring.decode((0, 0), buttons(*pressed))[0], [], 'held')
            self.ring.decode((0, 0), buttons())

    def test_stop_wins_and_foreign_device_rejected(self):
        self.assertEqual(self.ring.decode((0, 0), buttons(4, 9, 6))[0], ['stop'])
        with self.assertRaises(ValueError):
            self.ring.decode((0, 0), [0, 0])


class Latch(unittest.TestCase):
    def test_double_press_never_resumes(self):
        state = MotionState()
        for t in (1.0, 1.1, 1.3, 5.0):
            state.event('stop', t)
            self.assertEqual(state.owner(t), 'none')
        self.assertIsNone(state.event('confirm', 5.2), 'too close to the stop')
        self.assertEqual(state.event('confirm', 6.0), 'resume')
        self.assertEqual(state.owner(6.0), 'auto')
        self.assertEqual(state.event('confirm', 7.0), 'confirm')

    def test_mode_and_cancel_do_not_release(self):
        state = MotionState()
        state.event('stop', 1.0)
        state.event('mode', 2.0)
        state.event('cancel', 3.0)
        self.assertEqual(state.owner(3.0), 'none')
        state.event('confirm', 4.0)
        self.assertEqual(state.owner(4.0), 'guided')

    def test_ring_loss_latches_until_confirmed(self):
        state = MotionState()
        self.assertFalse(state.watchdog(1.0), 'ring never used')
        state.ring_sample((0, 1), 1.0)
        self.assertFalse(state.watchdog(1.5))
        self.assertTrue(state.watchdog(2.0))
        self.assertEqual(state.direction_held(2.0), (0, 0))
        self.assertIsNone(state.event('confirm', 9.0), 'ring still missing')
        state.ring_sample((0, 0), 9.0)
        self.assertEqual(state.owner(9.1), 'none', 'reconnecting must not resume')
        self.assertEqual(state.event('confirm', 9.2), 'resume')

    def test_crossing_holds_and_loss(self):
        state = MotionState(require_crossing=True)
        self.assertEqual(state.blocked_by(0.0), 'crossing_lost')
        for phase, owner in (('clear', 'auto'), ('inspect', 'none'), ('waiting', 'none'),
                             ('ready', 'none'), ('crossing', 'auto'), ('blind', 'none')):
            state.set_phase(phase, 1.0)
            self.assertEqual(state.owner(1.1), owner, phase)
        state.set_phase('clear', 1.0)
        self.assertEqual(state.owner(5.0), 'none')


class Envelope(unittest.TestCase):
    wall = np.array([[0.75, y] for y in np.arange(-1, 1, 0.05)])

    def test_stops_and_slows_forward(self):
        self.assertEqual(limit_velocity(self.wall, 0.6, 0.0)[2], 'obstacle')
        far = self.wall + [0.35, 0]
        v, _, why = limit_velocity(far, 0.6, 0.0)
        self.assertEqual(why, 'slow')
        self.assertLess(v, 0.6)
        self.assertEqual(limit_velocity(self.wall + [3, 0], 0.6, 0.0), (0.6, 0.0, ''))

    def test_can_turn_away_from_wall(self):
        # The previous version froze completely in this situation.
        v, w, why = limit_velocity(self.wall, 0.5, 0.8)
        self.assertEqual((v, w, why), (0.0, 0.8, 'turn_only'))

    def test_turn_blocked_by_side_obstacle(self):
        beside = np.array([[0.36, 0.25], [0.38, 0.25]])
        self.assertEqual(limit_velocity(beside, 0.0, 1.2)[2], 'obstacle')

    def test_slow_turn_where_fast_does_not_fit(self):
        beside = np.array([[0.36, 0.40]])
        _, w, why = limit_velocity(beside, 0.0, 1.2)
        self.assertEqual(why, 'turn_only')
        self.assertAlmostEqual(w, 0.36)

    def test_leaves_a_door_frame_straight(self):
        # Recorded in Isaac Sim: the rear corner 4 cm from a door froze the robot for good.
        frame = np.array([[-0.38, -0.26], [-0.36, -0.31], [-0.42, -0.28], [-0.4, -0.33]])
        v, w, _ = limit_velocity(frame, 0.3, 0.5)
        self.assertEqual(round(v, 3), 0.2)
        self.assertLess(abs(w), 0.05)
        ahead = np.vstack((frame, [[0.6, 0.0]]))
        self.assertEqual(limit_velocity(ahead, 0.3, 0.5)[2], 'obstacle')
        self.assertEqual(limit_velocity(frame, 0.0, 0.5)[2], 'obstacle', 'no walking that was not asked')

    def test_jammed_between_a_post_and_a_wall_it_can_only_go_back(self):
        c, s = math.cos(0.35), math.sin(0.35)  # 20 degrees askew: distances measured where it stayed in Gazebo
        street = np.vstack(([[0.35+0.07*math.cos(a), -0.295+0.07*math.sin(a)] for a in np.arange(0, 6.28, 0.3)],
                            [[x, 0.395] for x in np.arange(-3, 3, 0.04)]))
        points = street @ np.array([[c, -s], [s, c]])
        self.assertTrue(boxed_in(points))
        self.assertEqual(limit_velocity(points, 0.6, 0.0)[0], 0.0)
        v, _, why = limit_velocity(points, -0.6, 0.0)
        self.assertEqual((v, why), (-0.15, 'back'), 'and slowly')
        person = np.vstack((points, [[-0.8, 0.0]]))
        self.assertEqual(limit_velocity(person, -0.15, 0.0), (0.0, 0.0, 'obstacle'), 'somebody behind')

    def test_in_front_of_somebody_in_the_open_it_is_not_jammed(self):
        self.assertFalse(boxed_in(np.array([[0.6, 0.0], [0.6, 0.1]])))
        self.assertFalse(boxed_in(np.empty((0, 2))))

    def test_squeezes_slowly_through_a_narrow_place(self):
        def gap(width, x=np.arange(0.5, 1.5, 0.03)):
            return np.r_[np.c_[x, np.full(len(x), width/2)], np.c_[x, np.full(len(x), -width/2)]]
        v, w, why = limit_velocity(gap(0.55), 0.6, 0.0)
        self.assertEqual((round(v, 3), w, why), (0.2, 0.0, 'squeeze'))
        self.assertEqual(limit_velocity(gap(0.46), 0.6, 0.0)[2], 'obstacle', 'it does not fit')
        self.assertEqual(limit_velocity(gap(0.9), 0.6, 0.0), (0.6, 0.0, ''), 'a wide one needs nothing')
        # One centimetre too close to one side: it steers away from it instead of stopping.
        v, w, why = limit_velocity(gap(0.6) + [0, 0.06], 0.6, 0.0)
        self.assertEqual(why, 'squeeze')
        self.assertGreater(w, 0.0)
        # Somebody in front is still an obstacle, however slowly it goes.
        self.assertEqual(limit_velocity(np.array([[0.6, 0.0]]), 0.6, 0.0)[:2], (0.0, 0.0))

    def test_in_a_gap_it_gets_straight_without_hitting_with_the_tail(self):
        # 5 degrees askew in 60 cm: turning for the whole horizon would take the tail to the wall, and it stayed there.
        c, s = math.cos(0.09), math.sin(0.09)
        x = np.arange(-3, 3, 0.03)
        walls = (np.r_[np.c_[x, np.full(len(x), 0.325)], np.c_[x, np.full(len(x), -0.275)]]) @ np.array([[c, s], [-s, c]])
        v, w, why = limit_velocity(walls, 0.2, 0.34)
        self.assertEqual(why, 'squeeze')
        self.assertTrue(v > 0.15 and w > 0.1, (v, w))

    def test_moves_away_from_a_wall_that_is_already_too_near(self):
        x = np.arange(-3, 3, 0.03)
        wall = np.c_[x, np.full(len(x), -0.205)]
        self.assertEqual(limit_velocity(wall, -0.15, 0.0)[2], 'back')
        self.assertEqual(limit_velocity(wall, 0.2, 0.0)[::2], (0.2, 'squeeze'))
        self.assertLessEqual(limit_velocity(wall, 0.2, -0.3)[1:], (0.0, 'squeeze'), 'not towards it')

    def test_own_body_ignored(self):
        self.assertEqual(time_to_collision(np.array([[0.2, 0.1]]), 0.6, 0.0), math.inf)


class Guided(unittest.TestCase):
    def grid(self):
        return np.zeros((160, 160), np.int8), 0.05, -4.0, -4.0

    def test_free_space_goes_straight(self):
        x, y, yaw = choose_goal(self.grid(), 0, 0, math.pi/2)
        self.assertAlmostEqual(x, 0, places=6)
        self.assertGreater(y, 2.0)
        self.assertAlmostEqual(yaw, math.pi/2)

    def test_goes_around_and_reports_no_way(self):
        grid = self.grid()
        grid[0][72:88, 100:104] = 100  # box 1 m ahead
        x, y, _ = choose_goal(grid, 0, 0, 0.0)
        self.assertGreater(abs(y), 0.3)
        self.assertGreater(x, 0.7)
        grid[0][:, 90:94] = 100  # wall 0.5 m ahead, full width
        self.assertIsNone(choose_goal(grid, 0, 0, 0.0))


class Missions(unittest.TestCase):
    def test_mission_watch(self):
        watch = MissionWatch()
        self.assertIsNone(watch.update('nav', []))
        self.assertEqual(watch.update('nav', ['a']), 'new')
        self.assertIsNone(watch.update('nav', ['a']))
        self.assertEqual(watch.update('spin', ['s']), 'new')
        self.assertIsNone(watch.update('spin', []), 'the main mission is still alive')
        self.assertEqual(watch.update('nav', ['b']), 'new', 'preempted by another goal')
        self.assertEqual(watch.update('nav', []), 'over')


if __name__ == '__main__':
    unittest.main()
