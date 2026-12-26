#!/usr/bin/env python3
"""Everyday objects from a COCO detector, plus doors from YOLO-World. ONNX on CPU."""
import json
import os
from pathlib import Path

import onnxruntime as ort
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from motion_core import stopwatch
from crossing_images import ColourImages
from crossing_perception import detect


def overlap(a, b):
    width = min(a[0]+a[2], b[0]+b[2])-max(a[0], b[0])
    height = min(a[1]+a[3], b[1]+b[3])-max(a[1], b[1])
    common = max(0.0, width)*max(0.0, height)
    return common/(a[2]*a[3]+b[2]*b[3]-common)


def detect_objects(session, image, confidence, halves=(0, 1), closer=0.5):
    """Whole image plus a closer look at its halves: 120 degrees leave a fridge 6 m away tiny."""
    found = detect(session, image, confidence=confidence, every_class=True)
    height, width = image.shape[:2]
    side = min(round(width*0.56), height)
    top = (height-side)//2
    for half in halves:
        left = half*(width-side)
        for item in detect(session, image[top:top+side, left:left+side], confidence=max(confidence, closer),
                           every_class=True):
            x, y, w, h = item['bbox']
            # A box cut by the border of the crop would put the object in the wrong place.
            if x < 4 and left > 0 or x+w > side-4 and left+side < width or (y < 4 or y+h > side-4) and side < height:
                continue
            item['bbox'] = [x+left, y+top, w, h]
            if all(o['class_id'] != item['class_id'] or overlap(o['bbox'], item['bbox']) < 0.45 for o in found):
                found.append(item)
    return found


LOCALIZERS = {'object_lidar_localizer', 'object_depth_localizer'}  # always listening, they only pass detections on


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')
        self.seconds = stopwatch(self)
        self.declare_parameter('image_topic', '/go2/camera/image_raw')
        models = Path(os.getenv('NICO_ROOT', Path.home()/'nico_robot'))/'ros2_ws/models'
        self.declare_parameter('coco_model', str(models/'common/coco.onnx'))
        self.declare_parameter('door_model', str(models/'object_navigation/objects.onnx'))
        self.declare_parameter('confidence', 0.35)
        options = ort.SessionOptions()
        options.intra_op_num_threads = 4
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')  # idle threads sleep
        load = lambda path: ort.InferenceSession(str(path), options, providers=['CPUExecutionProvider'])
        coco, door = (Path(self.get_parameter(n).value) for n in ('coco_model', 'door_model'))
        coco_classes = json.loads(coco.with_suffix('.classes.json').read_text())
        door_classes = json.loads((door.parent/'classes.json').read_text())
        # COCO beats YOLO-World on its own classes, so the second model is only for doors.
        self.models = [(load(coco), coco_classes), (load(door), door_classes)]
        self.bridge = ColourImages()
        self.publisher = self.create_publisher(Detection2DArray, '/detections_2d', 10)
        self.debug = self.create_publisher(Image, '/nico/objects/debug_image', 1)
        self.image = None
        self.sequence = self.processed = self.turn = 0
        self.received = 0.
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.receive, qos_profile_sensor_data)
        self.create_timer(.2, self.process)

    def receive(self, message):
        self.image = message
        self.sequence += 1
        self.received = self.seconds()

    def wanted(self):
        """Is somebody looking for an object? Otherwise leave the processor to the crosswalks and the cars."""
        return (self.count_subscribers('/detections_3d') > 0 or self.debug.get_subscription_count() > 0
                or any(info.node_name not in LOCALIZERS for info in self.get_subscriptions_info_by_topic('/detections_2d')))

    def process(self):
        if not self.wanted():
            return
        if self.image is None or self.processed == self.sequence or self.seconds()-self.received > 1.:
            return
        self.processed = self.sequence
        self.turn += 1  # one half per frame keeps the rate
        message = self.image
        try:
            import cv2
            image = self.bridge.imgmsg_to_cv2(message)
            result = Detection2DArray()
            result.header = message.header
            confidence = self.get_parameter('confidence').value
            coco, names = self.models[0][:2]
            door, door_names = self.models[1][:2]
            found = [(names[item['class_id']], item) for item in detect_objects(
                coco, image, confidence, halves=(self.turn % 2,))]
            found += [('door', item) for item in detect(door, image, confidence=confidence)
                      if door_names[item['class_id']] == 'door']
            for label, item in found:
                x, y, w, h = item['bbox']
                detection = Detection2D()
                detection.header = message.header
                detection.bbox.center.position.x, detection.bbox.center.position.y = x+w/2, y+h/2
                detection.bbox.size_x, detection.bbox.size_y = w, h
                hypothesis = ObjectHypothesisWithPose()
                hypothesis.hypothesis.class_id = label
                hypothesis.hypothesis.score = item['confidence']
                detection.results.append(hypothesis)
                result.detections.append(detection)
                cv2.rectangle(image, (int(x), int(y)), (int(x+w), int(y+h)), (0, 220, 255), 2)
                cv2.putText(image, hypothesis.hypothesis.class_id, (max(0, int(x)), max(15, int(y))),
                            cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 220, 255), 1)
            self.publisher.publish(result)
            debug = self.bridge.cv2_to_imgmsg(image)
            debug.header = message.header
            self.debug.publish(debug)
        except Exception as exc:
            self.get_logger().error(f'Object detection failed: {exc}')


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
