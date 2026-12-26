"""Joint commands: order, limits and rejection of invalid messages."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from joint_command_bridge import JOINTS, limits, ordered  # noqa: E402


class OrderedTests(unittest.TestCase):
    def setUp(self):
        self.names = list(reversed(JOINTS))
        self.values = [0.0 if 'hip' in j else -1.5 if 'calf' in j else 0.8 for j in self.names]

    def test_order_does_not_depend_on_the_message(self):
        self.assertEqual(ordered(self.names, self.values), list(reversed(self.values)))

    def test_values_stay_inside_the_limits(self):
        for value in (-10.0, 10.0):
            for joint, result in zip(JOINTS, ordered(self.names, [value]*12)):
                self.assertIn(result, limits(joint))

    def test_invalid_messages_are_dropped(self):
        self.assertIsNone(ordered(self.names[1:], self.values[1:]))
        self.assertIsNone(ordered(self.names, self.values[1:]))
        for bad in (math.nan, math.inf):
            self.assertIsNone(ordered(self.names, [bad]+self.values[1:]))


if __name__ == '__main__':
    unittest.main()
