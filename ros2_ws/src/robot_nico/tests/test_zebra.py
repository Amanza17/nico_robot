"""Painted bands against the joints of paving slabs, drawn on the ground and seen by Nico's camera."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from zebra import SlabFilter, level, stripes  # noqa: E402

FOCAL, HEIGHT = 369.5, 0.35
K = (FOCAL, FOCAL, 640.0, 360.0)
FORWARD = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def picture(paint, turn=0.0):
    """Image of a ground whose grey level is paint(forward, left), with the pattern turned."""
    v, u = np.mgrid[0:720, 0:1280].astype(float)
    down = np.maximum((v-K[3])/FOCAL, 1e-6)
    ahead = np.minimum(HEIGHT/down, 60.0)
    left = -(u-K[2])/FOCAL*ahead
    c, s = math.cos(turn), math.sin(turn)
    grey = paint(c*ahead+s*left, -s*ahead+c*left)
    grey = np.where(v > K[3]+3, grey, 190)+np.random.default_rng(1).normal(0, 6, v.shape)
    return np.repeat(np.clip(grey, 0, 255).astype(np.uint8)[..., None], 3, axis=2)


def slabs(x, y):
    return np.where((x % 0.6 < 0.04) | (y % 0.6 < 0.04), 60, 170)


def shaded_slabs(x, y):
    return slabs(x, y)*np.where(y > 0.3+0.2*x, 0.35, 1.0)


def bands(x, y):
    return np.where((x % 1.05 < 0.5) & (np.abs(y) < 2.0), 220, 50)


AT_FEET, NEAR_BY, FAR_AWAY = [300, 360, 900, 360], [300, 380, 600, 110], [300, 370, 600, 40]


def real(paint, bbox, turn=0.0, now=0.0, judge=None):
    return (judge or SlabFilter()).real(now, picture(paint, turn), bbox, K, FORWARD, HEIGHT)


class ZebraTest(unittest.TestCase):
    def test_bands_are_recognised_from_several_directions(self):
        for degrees in (-35, -15, 0, 20, 40):
            for height in (HEIGHT, HEIGHT-0.12):  # the road is lower than the pavement
                value = stripes(picture(bands, math.radians(degrees)), K, FORWARD, height)
                self.assertGreater(value, 0.65, (degrees, height))

    def test_slabs_are_not_a_crosswalk(self):
        for paint in (slabs, shaded_slabs):
            for degrees in (0, 20, 45):
                for bbox in (AT_FEET, NEAR_BY):
                    self.assertFalse(real(paint, bbox, math.radians(degrees)), (paint.__name__, degrees, bbox))

    def test_real_bands_stop_nico(self):
        for bbox in (AT_FEET, NEAR_BY, FAR_AWAY):
            self.assertTrue(real(bands, bbox), bbox)

    def test_far_away_the_network_is_trusted(self):
        self.assertTrue(real(slabs, FAR_AWAY))

    def test_bands_seen_before_are_not_forgotten_at_once(self):
        judge = SlabFilter()
        self.assertTrue(real(bands, NEAR_BY, now=10.0, judge=judge))
        self.assertTrue(real(slabs, NEAR_BY, now=13.0, judge=judge), 'something hides them for a moment')
        self.assertFalse(real(slabs, NEAR_BY, now=20.0, judge=judge))

    def test_level_removes_only_the_heading(self):
        for yaw in (-3.0, -1.0, 0.5, 2.0):
            c, s = math.cos(yaw), math.sin(yaw)
            turned = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ FORWARD
            np.testing.assert_allclose(level(turned), FORWARD, atol=1e-9)


if __name__ == '__main__':
    unittest.main()
