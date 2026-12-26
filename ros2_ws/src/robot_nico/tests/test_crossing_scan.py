"""Exercise the scan controller with measured-pose feedback, without physics."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import sys
sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
import rclpy
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String

import sys; sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
spec = importlib.util.spec_from_file_location(
    'crossing_scan', Path(__file__).parents[1] / 'scripts/crossing_scan.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Sink:
    def publish(self, message):
        self.last = message


class ScanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.node = module.CrossingScan()
        self.velocity, self.posture, self.status = Sink(), Sink(), Sink()
        self.node.velocity = self.velocity
        self.node.posture = self.posture
        self.node.status = self.status
        self.body_yaw = Sink()
        self.node.body_yaw = self.body_yaw
        self.yaw = self.pitch = 0.0
        self.node.tf = SimpleNamespace(lookup_transform=self.transform)

    def tearDown(self):
        self.node.destroy_node()

    def transform(self, *args):
        msg = TransformStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        q = msg.transform.rotation
        q.x = -math.sin(self.pitch/2)*math.sin(self.yaw/2)
        q.y = math.sin(self.pitch/2)*math.cos(self.yaw/2)
        q.z = math.cos(self.pitch/2)*math.sin(self.yaw/2)
        q.w = math.cos(self.pitch/2)*math.cos(self.yaw/2)
        return msg

    def test_scan_returns_to_front_and_neutral(self):
        self.node.state(String(data='inspect'))
        for i in range(700):
            with patch.object(self.node, 'seconds', return_value=100+i*0.05):
                self.node.tick()
            error_yaw = self.body_yaw.last.data-self.yaw
            self.yaw += max(-0.005, min(0.005, error_yaw))
            error = self.posture.last.y-self.pitch
            self.pitch += max(-0.005, min(0.005, error))
            if self.node.step == 4:
                break
        self.assertEqual(self.node.step, 4, self.status.last.data)
        self.assertLess(abs(self.yaw), 0.06)
        self.assertLess(abs(self.pitch), 0.035)

    def test_body_sway_after_stopping_does_not_block_the_scan(self):
        # Seen in Isaac Sim: the body settled 0.03 rad away and the scan never finished.
        self.node.state(String(data='inspect'))
        rest = -0.03
        for i in range(700):
            with patch.object(self.node, 'seconds', return_value=100+i*0.05):
                self.node.tick()
            sway = 0.06*math.exp(-i*0.05/0.3)
            self.yaw = rest+sway+0.8*self.body_yaw.last.data
            self.pitch = self.posture.last.y
            if self.node.step == 4:
                break
        self.assertEqual(self.node.step, 4, self.status.last.data)
        self.assertLess(i*0.05, 12)

    def test_scan_finishes_on_a_sloping_street(self):
        # Seen in Gazebo: 0.066 rad of slope is more than the tolerance of a view.
        self.node.state(String(data='inspect'))
        slope = 0.066
        self.pitch = slope
        for i in range(700):
            with patch.object(self.node, 'seconds', return_value=100+i*0.05):
                self.node.tick()
            self.yaw = self.body_yaw.last.data
            self.pitch = self.posture.last.y if self.posture.last.z else slope
            if self.node.step == 4:
                break
        self.assertEqual(self.node.step, 4, self.status.last.data)
        self.assertAlmostEqual(self.pitch, slope, delta=0.02)

    def test_pause_removes_both_motion_commands(self):
        self.node.state(String(data='paused'))
        self.node.tick()
        self.assertEqual(self.velocity.last.angular.z, 0.)
        self.assertEqual(self.posture.last.y, 0.)

    def test_missing_tf_fails_stopped(self):
        self.node.state(String(data='inspect'))
        self.node.tf = SimpleNamespace(lookup_transform=lambda *args: (_ for _ in ()).throw(ValueError('no TF')))
        self.node.tick()
        self.assertTrue(self.node.failed)
        self.assertEqual(self.velocity.last.angular.z, 0.)


if __name__ == '__main__':
    unittest.main()
