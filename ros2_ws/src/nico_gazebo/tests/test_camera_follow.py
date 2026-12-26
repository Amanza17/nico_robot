import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from camera_follow import distance  # noqa: E402


class DistanceTest(unittest.TestCase):
    def test_far_camera_of_a_new_window(self):
        self.assertAlmostEqual(distance('position {\n  x: -6\n  z: 6\n}\norientation {\n  y: 0.24\n}', -6, 8), 8)

    def test_orientation_is_not_taken_for_position(self):
        self.assertAlmostEqual(distance('position {\n  z: 6\n}\norientation {\n  x: 9\n  y: 9\n}', 0, 0), 0)

    def test_no_answer(self):
        self.assertEqual(distance('', 0, 0), math.inf)


if __name__ == '__main__':
    unittest.main()
