from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from crossing_images import BlinkMeter  # noqa: E402


def watch(rate, period, size=14, seconds=4.0, start=2.0, noise=6, duty=0.5, shake=0, window=False):
    """Pictures at `rate` Hz of a lamp that blinks after `start`; returns when it is noticed."""
    rng, meter = np.random.default_rng(1), BlinkMeter()
    meter.follow((100, 60, size, size))
    for k in range(int(seconds*rate)):
        t = k/rate
        picture = np.full((160, 240, 3), 90.0)
        x, y = 100+rng.integers(-shake, shake+1), 60+rng.integers(-shake, shake+1)
        if window:
            picture[50:80, 95:103] = (125, 85, 45)
        picture[y:y+size, x:x+size] = 12
        if period is None or t < start or (t-start) % period >= duty*period:
            picture[y+3:y+size-3, x+size//2-2:x+size//2+2] = (90, 150, 60) if window else (110, 230, 30)
        picture = np.clip(picture+rng.normal(0, noise, picture.shape), 0, 255).astype(np.uint8)
        meter.add(picture, t)
        if meter.blinking():
            return t-start
    return None


class Blink(unittest.TestCase):
    def test_noticed_within_one_period(self):
        for rate in (8, 15, 30):
            for period in (0.7, 1.0, 1.4):
                for size in (10, 14, 40):
                    found = watch(rate, period, size)
                    self.assertIsNotNone(found, (rate, period, size))
                    self.assertTrue(0 < found <= 1.1*period+1/rate, (rate, period, size, found))

    def test_dim_lamp_beside_a_blue_window(self):
        self.assertIsNotNone(watch(25, 1.0, window=True))
        self.assertIsNone(watch(25, None, window=True, seconds=10, shake=2))

    def test_steady_lamp(self):
        for shake in (0, 3, 15):
            self.assertIsNone(watch(15, None, seconds=20, shake=shake))
        self.assertIsNotNone(watch(25, 1.0, shake=15))

    def test_turning_off_for_good_is_not_a_blink(self):
        self.assertIsNone(watch(15, 100.0, seconds=8))

    def test_forgets_another_lamp(self):
        meter = BlinkMeter()
        meter.follow((10, 10, 10, 10))
        meter.history = [(0, 1)]
        meter.follow((12, 10, 10, 10))
        self.assertTrue(meter.history)
        meter.follow((90, 10, 10, 10))
        self.assertFalse(meter.history)


if __name__ == '__main__':
    unittest.main()
