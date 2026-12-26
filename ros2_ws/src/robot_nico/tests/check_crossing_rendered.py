"""Replay actual Isaac camera captures/calibration/poses through perception.

Usage: python3 check_crossing_rendered.py /tmp/nico_camera_scan_calibrated
Landmark scene checks geometry and pipeline health, not signal accuracy.
"""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
from crossing_perception import CrossingPerception


class Sink:
    def publish(self, message):
        self.last = message


def main():
    directory = Path(sys.argv[1])
    paths = sorted(directory.glob('frame_*.json'))
    assert len(paths) >= 4, 'Not enough captured views'
    rclpy.init(args=[])
    node = CrossingPerception()
    health, observation, mosaic = Sink(), Sink(), Sink()
    node.health, node.state, node.panorama = health, observation, mosaic
    positions, orientations = [], []
    try:
        # Last twelve views include both sides and the return pose.
        for path in paths[-12:]:
            calibration = json.loads(path.read_text())
            image = cv2.imread(str(path.with_suffix('.png')))
            assert image is not None and float(image.std()) > 5, 'Blank render'
            info = CameraInfo()
            info.height, info.width = image.shape[:2]
            info.header.frame_id = 'rendered_camera_optical'
            info.k = np.array(calibration['k']).reshape(-1).tolist()
            info.d = [0.]*5
            node.camera_info(info)
            transform = TransformStamped()
            p = transform.transform.translation
            p.x, p.y, p.z = calibration['position']
            q = transform.transform.rotation
            q.x, q.y, q.z, q.w = calibration['quaternion_xyzw']
            node.tf = SimpleNamespace(lookup_transform=lambda *args: transform)
            message = node.bridge.cv2_to_imgmsg(image)
            message.header.frame_id = info.header.frame_id
            message.header.stamp = node.get_clock().now().to_msg()
            node.receive(message)
            node.process()
            assert health.last.data, 'Rendered camera pipeline unhealthy'
            positions.append(calibration['position'])
            orientations.append(calibration['quaternion_xyzw'])
        assert np.ptp(np.array(orientations), axis=0).max() > 0.01, 'Camera pose did not update'
        result = json.loads(observation.last.data)
        assert result['safe_to_cross'] is False
        cv2.imwrite(str(directory/'perception_panorama.png'), node.bridge.imgmsg_to_cv2(mosaic.last))
        report = dict(passed=True, views_processed=len(positions),
                      camera_height_range=[min(p[2] for p in positions), max(p[2] for p in positions)],
                      geometry=result['geometry'], detector_accuracy_validated=False,
                      scene='Isaac Go2 with coloured landmarks, no traffic signal ground truth')
        (directory/'perception_result.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
