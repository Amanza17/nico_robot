"""Geometric tests independent of ROS, model weights and a running simulator."""
import importlib.util
from pathlib import Path
import unittest

import numpy as np

spec = importlib.util.spec_from_file_location(
    'crossing_multiview', Path(__file__).parents[1] / 'scripts/crossing_multiview.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class MosaicTests(unittest.TestCase):
    def setUp(self):
        self.mosaic = module.SphericalMosaic(width=320, height=160, ttl=1.0)
        self.k = np.array([[100., 0, 80], [0, 100., 60], [0, 0, 1]])
        self.position = np.array([0., 0., 0.5])
        self.front = np.zeros((120, 160, 3), np.uint8)
        self.front[:] = (0, 0, 255)
        self.side = np.zeros_like(self.front)
        self.side[:] = (255, 0, 0)
        angle = np.radians(40)
        self.side_rotation = module.rotation_matrix(0, np.sin(angle/2), 0, np.cos(angle/2))

    def add(self, image, rotation, stamp, position=None):
        return self.mosaic.add(image, self.k, np.zeros(5), rotation,
                               self.position if position is None else position, stamp)

    def test_rotation_extends_coverage_and_preserves_previous_view(self):
        _, mask = self.add(self.front, np.eye(3), 10.)
        count = mask.sum()
        image, mask = self.add(self.side, self.side_rotation, 10.2)
        self.assertGreater(mask.sum(), count)
        self.assertTrue(np.any(np.all(image == (0, 0, 255), axis=2)))
        self.assertTrue(np.any(np.all(image == (255, 0, 0), axis=2)))

    def test_expiry_drops_previous_light_colour(self):
        self.add(self.front, np.eye(3), 10.)
        image, _ = self.add(self.side, self.side_rotation, 12.)
        self.assertFalse(np.any(np.all(image == (0, 0, 255), axis=2)))

    def test_translation_resets_instead_of_wrongly_stitching(self):
        self.add(self.front, np.eye(3), 10.)
        image, _ = self.add(self.side, self.side_rotation, 10.2,
                             self.position+np.array([0.1, 0, 0]))
        self.assertFalse(np.any(np.all(image == (0, 0, 255), axis=2)))

    def test_clock_reset_discards_old_observations(self):
        self.add(self.front, np.eye(3), 10.)
        image, _ = self.add(self.side, np.eye(3), 1.)
        self.assertFalse(np.any(np.all(image == (0, 0, 255), axis=2)))

    def test_centre_ray_matches_reference_camera_direction(self):
        self.add(self.front, self.side_rotation, 10.)
        np.testing.assert_allclose(self.mosaic.bearing(160, 80),
                                   self.side_rotation @ np.array([0, 0, 1]))


if __name__ == '__main__':
    unittest.main()
