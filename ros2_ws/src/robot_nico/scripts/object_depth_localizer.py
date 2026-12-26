#!/usr/bin/env python3
"""Registered metric depth + standard 2D detections -> metric 3D detections."""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray, Detection3DArray, Detection3D
from tf2_ros import TransformBroadcaster
from object_frames import object_frames


def metric_depth(message):
    if message.encoding not in ('32FC1', '16UC1'):
        raise ValueError('Depth must be metric 32FC1 (m) or 16UC1 (mm)')
    dtype = np.dtype('f4' if message.encoding == '32FC1' else 'u2').newbyteorder(
        '>' if message.is_bigendian else '<')
    if message.step < message.width*dtype.itemsize or len(message.data) < message.step*message.height:
        raise ValueError('Truncated depth image or invalid row stride')
    image = np.ndarray((message.height, message.width), dtype=dtype,
                       buffer=message.data, strides=(message.step, dtype.itemsize)).astype(np.float32)
    return image / 1000. if message.encoding == '16UC1' else image


def project_box(box, depth, k, max_range=12.):
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    u, v, w, h = box.center.position.x, box.center.position.y, box.size_x, box.size_y
    if not all(math.isfinite(n) for n in (fx, fy, cx, cy, u, v, w, h)) or min(fx, fy, w, h) <= 0:
        raise ValueError('Invalid camera intrinsics or detection box')
    if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
        raise ValueError('Object centre outside registered depth image')
    # Sample a central patch to reduce mixing an object with background depth.
    x0, x1 = max(0, int(u-w*.2)), min(depth.shape[1], math.ceil(u+w*.2))
    y0, y1 = max(0, int(v-h*.2)), min(depth.shape[0], math.ceil(v+h*.2))
    values = depth[y0:y1, x0:x1]
    valid = values[np.isfinite(values) & (values >= .2) & (values <= max_range)]
    if valid.size < 9 or valid.size < values.size*.5:
        raise ValueError('Insufficient valid metric depth at object')
    z = float(np.median(valid))
    mad = float(np.median(np.abs(valid-z)))
    if mad > .25:
        raise ValueError('Depth too ambiguous to localize object')
    centre = ((u-cx)*z/fx, (v-cy)*z/fy, z)
    extent = (w*z/fx, h*z/fy, max(.05, 4*mad))
    return centre, extent


class ObjectDepthLocalizer(Node):
    def __init__(self):
        super().__init__('object_depth_localizer')
        for name, value in dict(detections_topic='/detections_2d',
                                depth_topic='/go2/camera/depth/image_raw',
                                camera_info_topic='/go2/camera/camera_info',
                                output_topic='/detections_3d', max_range=12.).items():
            self.declare_parameter(name, value)
        param = lambda name: self.get_parameter(name).value
        self.publisher = self.create_publisher(Detection3DArray, param('output_topic'), 10)
        self.broadcaster = TransformBroadcaster(self)
        self.info = None
        self.create_subscription(CameraInfo, param('camera_info_topic'), self.camera_info,
                                 qos_profile_sensor_data)
        self.depth = Subscriber(self, Image, param('depth_topic'), qos_profile=qos_profile_sensor_data)
        self.detections = Subscriber(self, Detection2DArray, param('detections_topic'),
                                     qos_profile=qos_profile_sensor_data)
        # The detections arrive a while after their image, 2 s with the laptop saving battery: by then the depth of that
        # moment must still be here, or nothing is ever located.
        self.sync = ApproximateTimeSynchronizer([self.detections, self.depth], 40, .08)
        self.sync.registerCallback(self.receive)

    def camera_info(self, message):
        self.info = message

    def receive(self, detections, depth):
        result = Detection3DArray()
        result.header = depth.header
        try:
            info = self.info
            if info is None or not info.header.frame_id:
                raise ValueError('Waiting for registered depth CameraInfo')
            if not (depth.header.frame_id == info.header.frame_id == detections.header.frame_id):
                raise ValueError('RGB detections and depth must share registered optical frame')
            if depth.width != info.width or depth.height != info.height:
                raise ValueError('Depth resolution differs from CameraInfo')
            # Projection assumes rectified images. Never treat distorted rays as pinhole rays.
            if info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial') or any(abs(value) > 1e-8 for value in info.d):
                raise ValueError('Provide registered rectified depth and its CameraInfo')
            image = metric_depth(depth)
            for detection in detections.detections:
                try:
                    centre, extent = project_box(detection.bbox, image, info.k,
                                                 self.get_parameter('max_range').value)
                except ValueError:
                    continue
                item = Detection3D()
                item.header = depth.header
                item.id = detection.id
                item.bbox.center.position.x, item.bbox.center.position.y, item.bbox.center.position.z = centre
                item.bbox.center.orientation.w = 1.
                item.bbox.size.x, item.bbox.size.y, item.bbox.size.z = extent
                item.results = detection.results
                result.detections.append(item)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.)
        self.publisher.publish(result)
        transforms = object_frames(result)
        if transforms:
            self.broadcaster.sendTransform(transforms)


def main():
    rclpy.init()
    node = ObjectDepthLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
