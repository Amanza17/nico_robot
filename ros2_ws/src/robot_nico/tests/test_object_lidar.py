import sys
from pathlib import Path
import unittest

import numpy as np
from vision_msgs.msg import BoundingBox2D
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from vision_msgs.msg import Detection2DArray, Detection2D
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from object_lidar_localizer import localize_box, ObjectLidarLocalizer


class LidarTests(unittest.TestCase):
    def setUp(self):
        self.box = BoundingBox2D()
        self.box.center.position.x = self.box.center.position.y = 100.
        self.box.size_x, self.box.size_y = 40., 20.
        self.k = [100., 0, 100., 0, 100., 100., 0, 0, 1.]

    def test_supported_foreground_beats_background_and_single_outlier(self):
        points = np.array([[0, 0, depth] for depth in [1]+[3]*8+[7]*20], dtype=float)
        pixels = np.full((len(points), 2), 100.)
        centre, extent = localize_box(self.box, pixels, points, self.k)
        np.testing.assert_allclose(centre, [0, 0, 3])
        np.testing.assert_allclose(extent, [1.2, .6, .1])

    def test_sparse_cloud_is_rejected(self):
        with self.assertRaises(ValueError):
            localize_box(self.box, np.full((5, 2), 100.), np.full((5, 3), 3.), self.k)

    def test_returns_outside_object_are_rejected(self):
        with self.assertRaises(ValueError):
            localize_box(self.box, np.full((10, 2), 200.), np.full((10, 3), 3.), self.k)

    def test_node_compensates_motion_between_cloud_and_image(self):
        rclpy.init()
        node = ObjectLidarLocalizer()
        outputs = []
        node.publisher = SimpleNamespace(publish=outputs.append)
        try:
            initial = node.get_clock().now().nanoseconds
            stamps = [rclpy.time.Time(nanoseconds=initial+delta).to_msg() for delta in (0, 50_000_000)]
            for stamp, camera_x in zip(stamps, (.3, .4)):
                camera = TransformStamped(header=Header(frame_id='World', stamp=stamp), child_frame_id='camera_optical')
                camera.transform.translation.x, camera.transform.translation.z = camera_x, .5
                q = camera.transform.rotation
                q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
                lidar = TransformStamped(header=Header(frame_id='World', stamp=stamp), child_frame_id='lidar')
                lidar.transform.rotation.w = 1.
                node.tf.set_transform(camera, 'test')
                node.tf.set_transform(lidar, 'test')
            info = CameraInfo(width=200, height=200, header=Header(frame_id='camera_optical'))
            info.k = self.k
            info.d = [0.]*5
            node.camera_info(info)
            detections = Detection2DArray(header=Header(frame_id='camera_optical', stamp=stamps[1]))
            detection = Detection2D()
            detection.bbox = self.box
            detection.bbox.center.position.x = 100+100*.5/3.6
            detections.detections.append(detection)
            cloud = create_cloud_xyz32(Header(frame_id='lidar', stamp=stamps[0]),
                                       np.array([[4., -.5, .5]]*8, dtype=np.float32))
            node.receive(detections, cloud)
            self.assertEqual(len(outputs[-1].detections), 1)
            centre = outputs[-1].detections[0].bbox.center.position
            np.testing.assert_allclose([centre.x, centre.y, centre.z], [.5, 0., 3.6], atol=1e-5)
            self.assertEqual(outputs[-1].header.stamp, stamps[1])
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    unittest.main()
