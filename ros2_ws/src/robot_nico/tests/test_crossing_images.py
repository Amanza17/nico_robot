import sys
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
from crossing_images import ColourImages


class ImageTests(unittest.TestCase):
    def test_bgr_roundtrip(self):
        image = np.arange(36, dtype=np.uint8).reshape(3, 4, 3)
        codec = ColourImages()
        np.testing.assert_array_equal(codec.imgmsg_to_cv2(codec.cv2_to_imgmsg(image)), image)

    def test_rgb_with_padded_rows(self):
        message = Image(height=2, width=1, step=4, encoding='rgb8',
                        data=bytes([255, 0, 0, 99, 0, 255, 0, 99]))
        result = ColourImages().imgmsg_to_cv2(message)
        np.testing.assert_array_equal(result, [[[0, 0, 255]], [[0, 255, 0]]])

    def test_truncated_image_fails(self):
        with self.assertRaises(ValueError):
            ColourImages().imgmsg_to_cv2(Image(height=2, width=2, step=6,
                                                encoding='bgr8', data=b'123'))



class ReadAgainTest(unittest.TestCase):
    """A colour of the sweep only counts if two enlargements agree."""

    def read(self, *reads):
        import crossing_perception
        answers = [[dict(class_id=c, confidence=v, bbox=[0, 0, 1, 1]) for c, v in read] for read in reads]
        with patch.object(crossing_perception, 'zoomed_lights', side_effect=answers):
            return [d['class_id'] for d in crossing_perception.read_again(None, None, [dict(class_id=2, confidence=0.55)])]

    def test_two_must_agree(self):
        self.assertEqual(self.read([(2, 0.59)], [(2, 0.49)]), [2, 2], 'the true lamp of Dolores Ibarruri')
        self.assertEqual(self.read([(0, 0.5), (2, 0.55)], [(2, 0.55)]), [2, 2], 'the housing does not contradict it')
        for reads in (([], []), ([(2, 0.9)], []), ([], [(2, 0.9)]), ([(2, 0.6)], [(1, 0.6)]),
                      ([(2, 0.6), (1, 0.4)], [(2, 0.6)]), ([(1, 0.6)], [(1, 0.6)]), ([(0, 0.6)], [(0, 0.6)]),
                      ([(2, 0.45)], [(2, 0.45)])):
            self.assertEqual(self.read(*reads), [], reads)

    def test_looks_where_the_lamp_may_be(self):
        from crossing_perception import aimed_tiles, scan_tiles
        tiles = scan_tiles(1280, 720)

        def ray(tile):
            return 1.0, -(tile['bbox'][0]+15-640)/369.5
        aimed = aimed_tiles(tiles, (0.0, 0.0, 0.0, 7.5), (0.0, 0.0), ray)
        self.assertLess(len(aimed), len(tiles)*0.7)
        for left in (-4.5, 0.0, 4.5):  # every place where it may stand is well inside a tile
            column = 640-369.5*left/8.5
            self.assertTrue(any(abs(t['bbox'][0]+15-column) < 100 for t in aimed), left)
        self.assertEqual(aimed_tiles(tiles, None, (0.0, 0.0), ray), tiles, 'without a map, everywhere')
        self.assertEqual(aimed_tiles(tiles, (0.0, 0.0, 3.14, 7.5), (0.0, 0.0), ray), tiles)


if __name__ == '__main__':
    unittest.main()
