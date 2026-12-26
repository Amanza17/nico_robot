"""Pieces used only on the real robot, checked without hardware."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

import numpy as np
from sensor_msgs.msg import Imu
from tf_transformations import quaternion_from_euler, quaternion_matrix

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from cloud_to_scan import height_over_ground, scan_ranges
from go2_real_posture import euler_target
from tf_tools import Tilt, level


class RealRobot(unittest.TestCase):
    def test_scan_keeps_nearest_return_in_the_right_beam(self):
        points = np.array([(5.0, 0.0), (2.0, 0.0), (0.0, 3.0), (0.1, 0.0), (-4.0, -1e-6), (50.0, 0.0)])
        ranges = scan_ranges(points)
        self.assertEqual(ranges[360], 2.0)       # ahead: nearest, ignoring the robot's own body
        self.assertEqual(ranges[540], 3.0)       # left
        self.assertAlmostEqual(ranges[0], 4.0)   # behind, both sides of the wrap
        self.assertEqual(np.isfinite(ranges).sum(), 3)

    def ground_scene(self, tilt, extra):
        """Level floor seen from a body tilted by `tilt` (roll, pitch), plus some objects."""
        angle, r = np.meshgrid(np.radians(np.arange(0, 360, 1.0)), np.arange(0.6, 12, 0.15))
        floor = np.column_stack(((r*np.cos(angle)).ravel(), (r*np.sin(angle)).ravel(), np.zeros(r.size)))
        points = np.vstack([floor, extra])
        points[:, 2] += -0.32+points[:, 1]*math.tan(tilt[0])-points[:, 0]*math.tan(tilt[1])
        rng = np.random.default_rng(0)
        points[:, 2] += rng.normal(0, 0.01, len(points))
        height = height_over_ground(points)
        r = np.hypot(points[:, 0], points[:, 1])
        return (height > 0.10+0.01*r), len(floor)

    def test_on_a_kerb_the_ground_is_not_an_obstacle(self):
        # Gazebo: with the front legs up, the body tilted 25 degrees, Nico stopped before "an obstacle" that was the ground.
        listeners = []
        tilt = Tilt(NS(create_subscription=lambda *a: listeners.append(a[2])))
        self.assertIsNone(tilt.at(Imu().header.stamp), 'without an IMU everything goes on as before')
        x, y = np.meshgrid(np.arange(-2, 2, 0.05), np.arange(-1.5, 1.5, 0.05))
        ground = np.column_stack((x.ravel(), y.ravel(), np.where(x.ravel() > 0.1, -0.26, -0.32)))
        for k, (roll, pitch, yaw) in enumerate(((0.0, -0.4, 2.0), (0.0, 0.4, -1.0), (0.2, 0.3, 3.0), (-0.3, 0.0, 0.5))):
            msg = Imu()
            msg.header.stamp.sec = k
            q = msg.orientation
            q.x, q.y, q.z, q.w = quaternion_from_euler(roll, pitch, yaw)
            np.testing.assert_allclose(level(q), quaternion_matrix(quaternion_from_euler(roll, pitch, 0.0))[:3, :3], atol=1e-6)
            seen = ground @ quaternion_matrix(quaternion_from_euler(roll, pitch, 0.0))[:3, :3]  # in the axes of the body
            self.assertGreater((seen[:, 2] > -0.18).mean(), 0.1, 'what motion_gate took for obstacles')
            listeners[0](msg)
            flat = seen @ tilt.at(msg.header.stamp).T
            np.testing.assert_allclose(flat, ground, atol=1e-6)
        msg.header.stamp.sec = 9
        self.assertIsNone(tilt.at(msg.header.stamp), 'too old')

    def test_tilted_body_does_not_turn_the_floor_into_walls(self):
        heights = np.arange(0.02, 1.0, 0.03)
        wall = np.array([(x, 4.0, z) for x in np.arange(-3, 3, 0.05) for z in heights])
        box = np.array([(2.5, y, z) for y in np.arange(-0.3, 0.3, 0.03) for z in np.arange(0.02, 0.25, 0.02)])
        for tilt in ((0, 0), (0.05, 0), (0, 0.06), (-0.04, -0.05)):
            obstacle, floor = self.ground_scene(tilt, np.vstack([wall, box]))
            self.assertLess(obstacle[:floor].mean(), 0.001, tilt)
            walls, boxes = obstacle[floor:floor+len(wall)], obstacle[floor+len(wall):]
            self.assertGreater(walls.mean(), 0.75, tilt)
            self.assertGreater(boxes.mean(), 0.3, tilt)  # 25 cm tall: its upper part

    def test_posture_is_level_unless_inspecting(self):
        self.assertEqual(euler_target((0.1, 0.1, 0.0), 0.1), (0.0, 0.0, 0.0))
        self.assertEqual(euler_target((0.05, -0.5, 1.0), 0.3), (0.05, -0.12, 0.12))
        self.assertEqual(euler_target((math.nan, 0.0, 1.0), 0.0), (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
