#!/usr/bin/env python3
"""Project synchronized metric LiDAR into rectified RGB object detections."""
import math
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from message_filters import Subscriber, ApproximateTimeSynchronizer
from sensor_msgs.msg import PointCloud2, CameraInfo, Image
from sensor_msgs_py import point_cloud2
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection2DArray, Detection3DArray, Detection3D
from motion_core import stopwatch
from tf_tools import threaded_buffer
from crossing_multiview import rotation_matrix
from object_frames import object_frames


def localize_box(box, pixels, points, k, minimum=6):
    u, v, w, h = box.center.position.x, box.center.position.y, box.size_x, box.size_y
    if not all(math.isfinite(n) for n in (u, v, w, h)) or min(w, h) <= 0:
        raise ValueError('Invalid detection box')
    inside = ((np.abs(pixels[:, 0]-u) < w*.3) & (np.abs(pixels[:, 1]-v) < h*.3))
    candidates = points[inside]
    if len(candidates) < minimum:
        raise ValueError('Not enough LiDAR returns inside object')
    # Prefer a supported foreground cluster over background visible through gaps.
    bins = np.floor(candidates[:, 2]/.2).astype(int)
    supported = [index for index in np.unique(bins) if np.count_nonzero(np.abs(bins-index) <= 1) >= minimum]
    if not supported:
        raise ValueError('No coherent LiDAR surface inside object')
    chosen = candidates[np.abs(bins-min(supported)) <= 1]
    z = float(np.median(chosen[:, 2]))
    if np.median(np.abs(chosen[:, 2]-z)) > .2:
        raise ValueError('Ambiguous LiDAR range')
    fx, fy, cx, cy = k[0], k[4], k[2], k[5]
    centre = ((u-cx)*z/fx, (v-cy)*z/fy, z)
    extent = (w*z/fx, h*z/fy, max(.1, float(np.ptp(chosen[:, 2]))))
    return centre, extent


class ObjectLidarLocalizer(Node):
    def __init__(self):
        super().__init__('object_lidar_localizer')
        self.seconds = stopwatch(self)
        for name, value in dict(detections_topic='/detections_2d',
                                points_topic='/go2/lidar/points',
                                camera_info_topic='/go2/camera/camera_info',
                                output_topic='/detections_3d', max_range=12.).items():
            self.declare_parameter(name, value)
        self.declare_parameter('fixed_frame', 'World')
        # Leave the output to the depth camera while it is publishing; empty disables this.
        self.declare_parameter('yield_to_depth_topic', '')
        self.depth_time = -math.inf
        if self.get_parameter('yield_to_depth_topic').value:
            self.create_subscription(Image, self.get_parameter('yield_to_depth_topic').value,
                                     self.depth_seen, qos_profile_sensor_data)
        param = lambda name: self.get_parameter(name).value
        self.info = None
        self.tf = threaded_buffer(self)
        self.publisher = self.create_publisher(Detection3DArray, param('output_topic'), 10)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(CameraInfo, param('camera_info_topic'), self.camera_info,
                                 qos_profile_sensor_data)
        self.points = Subscriber(self, PointCloud2, param('points_topic'), qos_profile=qos_profile_sensor_data)
        self.detections = Subscriber(self, Detection2DArray, param('detections_topic'), qos_profile=qos_profile_sensor_data)
        # The detections arrive a while after their image, 2 s with the laptop saving battery: by then the cloud of that
        # moment must still be here, or nothing is ever located.
        self.sync = ApproximateTimeSynchronizer([self.detections, self.points], 40, .08)
        self.sync.registerCallback(self.receive)

    def camera_info(self, message):
        self.info = message

    def depth_seen(self, _):
        self.depth_time = self.seconds()

    def receive(self, detections, cloud):
        if self.seconds()-self.depth_time < 1.0:
            return
        result = Detection3DArray()
        result.header = detections.header
        try:
            info = self.info
            if info is None or not info.header.frame_id or info.header.frame_id != detections.header.frame_id:
                raise ValueError('Need matching optical CameraInfo')
            if (not np.isfinite(info.k).all() or info.k[0] <= 0 or info.k[4] <= 0 or
                    info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial') or
                    any(abs(v) > 1e-8 for v in info.d)):
                raise ValueError('Camera must be calibrated and rectified')
            transform = self.tf.lookup_transform_full(
                detections.header.frame_id, rclpy.time.Time.from_msg(detections.header.stamp),
                cloud.header.frame_id, rclpy.time.Time.from_msg(cloud.header.stamp),
                self.get_parameter('fixed_frame').value)
            q, t = transform.transform.rotation, transform.transform.translation
            points = point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
            camera = points @ rotation_matrix(q.x, q.y, q.z, q.w).T + [t.x, t.y, t.z]
            camera = camera[np.isfinite(camera).all(axis=1) & (camera[:, 2] >= .2) &
                             (camera[:, 2] <= self.get_parameter('max_range').value)]
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
            pixels = np.stack((fx*camera[:, 0]/camera[:, 2]+cx,
                               fy*camera[:, 1]/camera[:, 2]+cy), axis=1)
            for detection in detections.detections:
                try:
                    centre, extent = localize_box(detection.bbox, pixels, camera, info.k)
                except ValueError:
                    continue
                item = Detection3D()
                item.header = detections.header
                item.id, item.results = detection.id, detection.results
                item.bbox.center.position.x, item.bbox.center.position.y, item.bbox.center.position.z = centre
                item.bbox.center.orientation.w = 1.
                item.bbox.size.x, item.bbox.size.y, item.bbox.size.z = extent
                result.detections.append(item)
        except Exception as exc:
            self.get_logger().warning(f'Object LiDAR localization unavailable: {exc}', throttle_duration_sec=3.)
        self.publisher.publish(result)
        transforms = object_frames(result)
        if transforms:
            self.broadcaster.sendTransform(transforms)


def main():
    rclpy.init()
    node = ObjectLidarLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
