import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from describe_core import clean, describe, free_ahead, merge, only_seen, say_free  # noqa: E402


class DescribeTest(unittest.TestCase):
    def test_sentence(self):
        found = [('car', 0.1, 3.2), ('person', 3.0, 4.0), ('person', 3.5, 5.0)]
        self.assertEqual(describe(found), 'Veo un coche delante, a 3 metros y dos personas a la derecha, '
                                          'la más cercana a 5 metros.')

    def test_nothing(self):
        self.assertEqual(describe([]), 'No reconozco ningún objeto delante.')

    def test_a_glimpse_does_not_count(self):
        steady = [('chair', -1.0, 2.0)]
        frames = [steady, steady+[('bear', 0, 3), ('dog', 0, 3)], steady, steady]
        self.assertEqual([f[0] for f in merge(frames)], ['chair'])

    def test_two_things_in_one_frame_are_two(self):
        frame = [('chair', -0.3, 2.0), ('chair', 0.3, 2.0)]
        self.assertEqual(len(merge([frame, frame])), 2)

    def test_seen_but_not_located(self):
        self.assertEqual(only_seen([['car', 'car'], ['car', 'bench'], ['bench', 'car']]),
                         'Veo un banco y un coche, pero no sé a qué distancia.')
        self.assertEqual(only_seen([[], ['dog'], []]), 'No reconozco ningún objeto delante.')

    def test_free_way(self):
        ranges = [math.inf]*360
        ranges[180] = 3.42  # straight ahead: angle_min = -pi
        ranges[270] = 0.5   # to the left
        self.assertAlmostEqual(free_ahead(ranges, -math.pi, math.radians(1)), 3.0, 2)
        self.assertEqual(say_free(3.0), 'De frente hay unos 3 metros libres.')
        self.assertIn('justo delante', say_free(0.5))

    def test_clean(self):
        self.assertEqual(clean('**Hay** un coche.\n* Uno. Dos. Tres. Cuatro.'), 'Hay un coche. Uno. Dos.')


if __name__ == '__main__':
    unittest.main()
