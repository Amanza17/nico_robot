import unittest
import numpy as np
from satellite import fuse


class FusionTests(unittest.TestCase):
    def test_obstacles_exclusions_distance_and_connectivity(self):
        osm = np.full((30, 30), 255, dtype=np.uint8)
        osm[15, 5] = 12
        osm[:, 10] = 254
        rgb = np.full((30, 30, 3), 150, dtype=np.uint8)
        excluded = np.zeros((30, 30), dtype=bool)
        excluded[14, 5] = True
        result, provenance = fuse(osm, rgb, excluded, 1.0, 12.0)
        self.assertTrue(np.all(result[:, 10] == 254))
        self.assertEqual(result[14, 5], 255)
        self.assertEqual(result[15, 6], 160)
        self.assertEqual(result[15, 11], 255)
        self.assertEqual(result[1, 1], 255)
        self.assertEqual(provenance[15, 6], 2)

    def test_shadow_and_vegetation_do_not_erase_paths(self):
        osm = np.full((9, 9), 255, dtype=np.uint8)
        osm[4, 4] = 12
        for color in ([20, 20, 20], [30, 150, 30]):
            rgb = np.empty((9, 9, 3), dtype=np.uint8)
            rgb[:] = color
            result, _ = fuse(osm, rgb, np.zeros_like(osm, dtype=bool), 0.25)
            self.assertEqual(result[4, 4], 120)
            self.assertEqual(np.count_nonzero(result < 254), 1)

    def test_no_seeds_and_zero_expansion(self):
        osm = np.full((9, 9), 255, dtype=np.uint8)
        rgb = np.full((9, 9, 3), 150, dtype=np.uint8)
        excluded = np.zeros_like(osm, dtype=bool)
        result, _ = fuse(osm, rgb, excluded, 0.25)
        np.testing.assert_array_equal(result, osm)
        osm[4, 4] = 12
        result, _ = fuse(osm, rgb, excluded, 0.25, 0)
        np.testing.assert_array_equal(result, osm)


if __name__ == '__main__':
    unittest.main()
