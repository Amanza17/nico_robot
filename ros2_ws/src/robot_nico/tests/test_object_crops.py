"""Boxes found in the halves of the image return to image coordinates, without cut or repeated ones."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
import object_detector  # noqa: E402

IMAGE = np.zeros((720, 1280, 3), np.uint8)
SIDE = 717


def item(cls, *box):
    return dict(class_id=cls, confidence=0.8, bbox=list(box))


class Crops(unittest.TestCase):
    def found(self, whole, half, **options):
        def fake(session, image, **_):
            return [dict(i, bbox=list(i['bbox'])) for i in (whole if image.shape[1] == 1280 else half)]
        with patch.object(object_detector, 'detect', fake):
            return object_detector.detect_objects(None, IMAGE, 0.35, **options)

    def test_position(self):
        right = self.found([], [item(72, 300, 200, 100, 150)], halves=(1,))
        self.assertEqual(right[0]['bbox'], [300+1280-SIDE, 200+1, 100, 150])

    def test_cut_boxes_are_dropped(self):
        self.assertEqual(self.found([], [item(72, 0, 200, 100, 150)], halves=(1,)), [])
        self.assertEqual(len(self.found([], [item(72, 0, 200, 100, 150)], halves=(0,))), 1, 'edge of the image')
        self.assertEqual(self.found([], [item(72, SIDE-100, 200, 100, 150)], halves=(0,)), [])

    def test_same_object_once(self):
        whole = [item(56, 100, 100, 200, 200)]
        self.assertEqual(len(self.found(whole, [item(56, 104, 99, 198, 200)], halves=(0,))), 1)
        self.assertEqual(len(self.found(whole, [item(57, 104, 99, 198, 200)], halves=(0,))), 2, 'another class')


if __name__ == '__main__':
    unittest.main()
