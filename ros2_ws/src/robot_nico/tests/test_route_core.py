import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from route_core import Announcer, next_turn


def walk(corners, step=0.05, **options):
    """Follow the corners at 0.5 m/s and collect (metres walked, sentence)."""
    points = [np.array(corners[0], float)]
    for a, b in zip(corners, corners[1:]):
        a, b = np.array(a, float), np.array(b, float)
        n = int(np.linalg.norm(b-a)/step)
        points += [a+(b-a)*(k+1)/n for k in range(n)]
    path, announcer, said = np.array(points), Announcer(), []
    for k in range(len(path)-1):
        d = path[k+1]-path[k]
        text = announcer.update(k*step/0.5, (*path[k], math.atan2(d[1], d[0])), path, **options)
        if text:
            said.append((round(k*step, 2), text))
    return said


class Route(unittest.TestCase):
    def test_straight_line_only_counts_distance(self):
        said = walk([(0, 0), (30, 0)])
        self.assertEqual([t for _, t in said], ['Quedan 30 metros.', 'Quedan 20 metros.',
                                                'Quedan 10 metros.', 'Quedan 5 metros.'])
        self.assertAlmostEqual(said[1][0], 10, delta=0.3)

    def test_each_turn_is_said_before_and_at_the_turn(self):
        said = [(d, t) for d, t in walk([(0, 0), (8, 0), (8, 8), (16, 8)]) if 'giramos' in t.lower()]
        self.assertEqual([t for _, t in said], [
            'En 2 metros giramos a la izquierda.', 'Giramos a la izquierda.',
            'En 2 metros giramos a la derecha.', 'Giramos a la derecha.'])
        self.assertTrue(5 <= said[0][0] <= 7 and 7 <= said[1][0] <= 8.2, said)

    def test_goal_behind(self):
        distance, angle = next_turn(np.array([(0, 0), (-5, 0.1)]), 0.0)
        self.assertLess(distance, 1.1)
        self.assertGreater(abs(angle), math.radians(140))

    def test_small_bends_are_ignored(self):
        x = np.linspace(0, 20, 200)
        self.assertIsNone(next_turn(np.column_stack((x, 0.3*np.sin(x/2))), 0.1))

    def test_walking_round_something_is_not_a_turn(self):
        self.assertIsNone(next_turn(np.array([(0, 0), (1, 0), (2, 1.2), (3, 0), (12, 0)]), 0.0))

    def test_body_sway_and_wavy_plans_say_no_turns(self):
        # Seen in Isaac Sim on a straight crossing.
        announcer, said, rng = Announcer(), [], np.random.default_rng(3)
        for k in range(240):
            x, yaw = k*0.05, 0.35*math.sin(k/6)
            wave = 0.35*math.sin(2.1*(k//10))
            path = np.array([(x, 0), (x+0.8, wave), (x+2, wave/2), (14, 0)])+rng.normal(0, .02, (4, 2))
            said.append(announcer.update(k*0.1, (x, 0, yaw), path))
        self.assertFalse([t for t in said if t and 'gir' in t.lower()])

    def test_replanning_does_not_repeat(self):
        announcer, said = Announcer(), []
        rng = np.random.default_rng(1)
        for k in range(300):  # same goal, slightly different plan every time
            x = k*0.05
            path = np.column_stack((np.linspace(x, 30, 100), rng.normal(0, 0.02, 100)))
            said.append(announcer.update(k*0.1, (x, 0, 0), path))
        self.assertEqual([t for t in said if t], ['Quedan 30 metros.', 'Quedan 20 metros.'])

    def test_obstacle(self):
        announcer = Announcer()
        said = [announcer.update(k*0.1, (0, 0, 0), blocked=10 <= k < 60) for k in range(100)]
        self.assertEqual([t for t in said if t], ['Hay un obstáculo delante. Me paro.',
                                                  'Camino libre. Seguimos.'])
        self.assertEqual(said.index('Hay un obstáculo delante. Me paro.'), 25)

    def test_guided_mode_keeps_quiet_about_the_route(self):
        self.assertEqual(walk([(0, 0), (8, 0), (8, 8)], automatic=False), [])

    def test_outdoor_distance_wins_over_partial_plan(self):
        self.assertEqual(walk([(0, 0), (3, 0)], remaining=120.0)[0][1], 'Quedan 120 metros.')


if __name__ == '__main__':
    unittest.main()


def test_a_new_route_starts_counting_again():
    announcer, path = Announcer(gap=0.0), [(0.0, 0.0), (60.0, 0.0)]
    assert announcer.update(1.0, (0.0, 0.0, 0.0), path, 12.0) == 'Quedan 12 metros.'
    assert announcer.update(5.0, (0.0, 0.0, 0.0), path, 90.0) is None
    announcer.restart()
    assert announcer.update(9.0, (0.0, 0.0, 0.0), path, 90.0) == 'Quedan 90 metros.'


def test_the_first_distance_is_not_followed_by_the_same_mark():
    announcer, path = Announcer(gap=0.0), [(0.0, 0.0), (60.0, 0.0)]
    said = [announcer.update(float(k), (0.0, 0.0, 0.0), path, 20.4-0.2*k) for k in range(100)]
    assert [s for s in said if s] == ['Quedan 20 metros.', 'Quedan 10 metros.', 'Quedan 5 metros.']


def test_a_loop_in_a_corner_is_not_turning_back():
    # After a crossing the way goes to the right. The planner that knows the body begins to the left and makes a loop.
    loop = [(0.4*math.sin(a), 0.4-0.4*math.cos(a)) for a in np.linspace(0.0, 1.5*math.pi, 30)]
    x, y = loop[-1]
    path = np.array(loop+[(x, y-d) for d in np.arange(0.1, 6.0, 0.1)])
    distance, angle = next_turn(path, 0.0)
    assert distance < 0.6 and abs(math.degrees(angle)+90.0) < 25.0, math.degrees(angle)
    back = np.array([(0.4*math.sin(a), 0.4-0.4*math.cos(a)) for a in np.linspace(0.0, math.pi, 20)]+
                    [(-d, 0.8) for d in np.arange(0.1, 6.0, 0.1)])
    assert abs(math.degrees(next_turn(back, 0.0)[1])) > 150.0  # and this one is
