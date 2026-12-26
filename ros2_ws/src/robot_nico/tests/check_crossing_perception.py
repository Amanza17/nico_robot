"""End-to-end ROS message + calibration + ONNX check on a supplied video.

Usage (ROS sourced): python3 check_crossing_perception.py /path/to/sample.mp4
This uses known synthetic camera geometry; it does not validate robot physics.
"""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import rclpy
from sensor_msgs.msg import CameraInfo
from geometry_msgs.msg import TransformStamped

sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
from crossing_perception import CrossingPerception


class Sink:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def main():
    capture = cv2.VideoCapture(sys.argv[1])
    ok, image = capture.read()
    capture.release()
    assert ok, 'Could not read fixture video'
    rclpy.init(args=[])
    node = CrossingPerception()
    state, health, trigger, panorama = Sink(), Sink(), Sink(), Sink()
    node.state, node.health, node.trigger, node.panorama = state, health, trigger, panorama
    info = CameraInfo()
    info.width, info.height = image.shape[1], image.shape[0]
    info.header.frame_id = 'test_optical'
    info.k = [1000., 0., info.width/2, 0., 1000., info.height/2, 0., 0., 1.]
    info.d = [0.]*5
    node.camera_info(info)
    transform = TransformStamped()
    transform.transform.translation.z = 0.55
    transform.transform.rotation.w = 1.
    node.tf = SimpleNamespace(lookup_transform=lambda *args: transform)
    try:
        for _ in range(3):
            message = node.bridge.cv2_to_imgmsg(image, 'bgr8')
            message.header.frame_id = 'test_optical'
            message.header.stamp = node.get_clock().now().to_msg()
            node.receive(message)
            node.process()
        observation = json.loads(state.messages[-1].data)
        assert health.messages[-1].data
        assert observation['crosswalks'], observation
        assert observation['crosswalk_confirmed'], 'Temporal confirmation never triggered'
        assert trigger.messages and trigger.messages[-1].data
        assert observation['pedestrian_signal'] == 'red', observation
        assert observation['geometry']['camera_position'][2] == 0.55
        assert panorama.messages
        assert observation['safe_to_cross'] is False
        # Missing calibration must inhibit health, regardless of model detections.
        node.camera = None
        node.receive(message)
        node.process()
        assert health.messages[-1].data is False
        print('Camera geometry, red signal, crosswalk, panorama and missing-calibration gate OK')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
