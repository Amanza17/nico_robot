import sys
from pathlib import Path
import unittest

import numpy as np
from sensor_msgs.msg import Image
from vision_msgs.msg import BoundingBox2D, Detection3DArray, Detection3D, ObjectHypothesisWithPose

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from object_depth_localizer import metric_depth, project_box
from object_frames import object_frames


class DepthTests(unittest.TestCase):
    def test_observation_tf_preserves_capture_stamp_and_optical_parent(self):
        array = Detection3DArray()
        item = Detection3D()
        item.header.frame_id, item.header.stamp.sec = 'camera_optical', 12
        item.bbox.center.position.z, item.bbox.center.orientation.w = 3.5, 1.
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id, hypothesis.hypothesis.score = 'bench', .9
        item.results.append(hypothesis)
        array.detections.append(item)
        transform = object_frames(array)[0]
        self.assertEqual(transform.child_frame_id, 'observed/bench_0')
        self.assertEqual(transform.header.frame_id, 'camera_optical')
        self.assertEqual(transform.header.stamp.sec, 12)
        self.assertEqual(transform.transform.translation.z, 3.5)

    def box(self):
        box = BoundingBox2D()
        box.center.position.x, box.center.position.y = 60., 50.
        box.size_x, box.size_y = 20., 30.
        return box

    def test_millimetres_and_padded_rows(self):
        message = Image(width=2, height=2, encoding='16UC1', step=6,
                        data=np.array([2000, 3000, 999, 4000, 5000, 999], '<u2').tobytes())
        np.testing.assert_allclose(metric_depth(message), [[2, 3], [4, 5]])

    def test_big_endian_metres(self):
        message = Image(width=2, height=1, encoding='32FC1', is_bigendian=1, step=8,
                        data=np.array([2.5, 3.5], '>f4').tobytes())
        np.testing.assert_allclose(metric_depth(message), [[2.5, 3.5]])

    def test_projection_has_metric_scale(self):
        centre, extent = project_box(self.box(), np.full((100, 100), 4.),
                                     [100., 0, 50., 0, 100., 50., 0, 0, 1.])
        np.testing.assert_allclose(centre, [0.4, 0., 4.])
        np.testing.assert_allclose(extent, [.8, 1.2, .05])

    def test_missing_depth_is_rejected(self):
        with self.assertRaises(ValueError):
            project_box(self.box(), np.full((100, 100), np.nan),
                         [100., 0, 50., 0, 100., 50., 0, 0, 1.])

    def test_wrong_units_or_bad_stride_are_rejected(self):
        for image in (Image(encoding='mono8'), Image(encoding='32FC1', width=4, height=4, step=1)):
            with self.assertRaises(ValueError):
                metric_depth(image)


if __name__ == '__main__':
    unittest.main()
