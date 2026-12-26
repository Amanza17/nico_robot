#!/usr/bin/env python3
"""Track vehicles (camera) and fast unclassified objects (LiDAR) around a crossing."""
import json
import math
import os
from pathlib import Path

import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy import ndimage
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

from motion_core import stopwatch
from tf_tools import threaded_buffer, wait_transform
from crossing_core import Tracker
from crossing_images import ColourImages
from crossing_multiview import rotation_matrix
from crossing_perception import detect

# Typical heights in metres, used to get range from apparent size.
HEIGHTS = {'car': 1.5, 'truck': 2.8, 'bus': 3.0, 'motorcycle': 1.5, 'bicycle': 1.6}


def camera_position(box, k, width, height, kind):
    """Optical-frame position from known object height; None if the box is cut vertically."""
    x, y, w, h = box
    if h < 4 or (y <= 2 and y + h >= height - 2):
        return None
    z = k[4]*HEIGHTS[kind]/h
    return np.array([(x + w/2 - k[2])*z/k[0], (y + h/2 - k[5])*z/k[4], z])


def lidar_clusters(points, cell=0.4, limit=40.0):
    """Centroids of car-sized-or-smaller blobs; points are XY relative to the robot."""
    points = points[np.hypot(points[:, 0], points[:, 1]) < limit]
    if len(points) == 0:
        return []
    size = int(2*limit/cell) + 1
    index = np.floor((points + limit)/cell).astype(int)
    grid = np.zeros((size, size), bool)
    grid[index[:, 0], index[:, 1]] = True
    labels, count = ndimage.label(grid, structure=np.ones((3, 3)))
    owner = labels[index[:, 0], index[:, 1]]
    centres = []
    for label in range(1, count + 1):
        blob = points[owner == label]
        extent = float(np.max(np.ptp(blob, axis=0)))
        if len(blob) >= 5 and 0.3 < extent < 8.0:
            # Box centre is steadier than the mean when the visible side changes.
            centres.append(tuple((blob.min(axis=0) + blob.max(axis=0))/2))
    return centres


class VehicleMonitor(Node):
    def __init__(self):
        super().__init__('vehicle_monitor')
        self.seconds = stopwatch(self)
        for name, value in dict(
                model=str(Path(os.getenv('NICO_ROOT', Path.home()/'nico_robot'))/'ros2_ws/models/common/coco.onnx'),
                image_topic='/go2/camera/image_raw', camera_info_topic='/go2/camera/camera_info',
                points_topic='/go2/lidar/points', fixed_frame='World', base_frame='base',
                confidence=0.35).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        model = Path(self.p('model'))
        self.names = json.loads(model.with_suffix('.classes.json').read_text())
        options = ort.SessionOptions()
        options.intra_op_num_threads = 4
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')  # idle threads sleep
        self.session = ort.InferenceSession(str(model), options,
                                            providers=['CPUExecutionProvider'])
        self.bridge = ColourImages()
        self.image = self.info = None
        self.done = None
        self.phase = 'clear'
        self.last_run = 0.0
        self.camera_tracks, self.lidar_tracks = Tracker(), Tracker(gate=1.5, forget=0.6)
        self.lidar_time = -math.inf
        self.tf = threaded_buffer(self)
        self.output = self.create_publisher(String, '/nico/crossing/vehicles', 10)
        self.create_subscription(Image, self.p('image_topic'), self.set_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.p('camera_info_topic'), self.set_info,
                                 qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.p('points_topic'), self.cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/nico/crossing/phase', self.set_phase, 10)
        self.create_timer(0.05, self.process)

    def set_image(self, msg):
        self.image = msg

    def set_info(self, msg):
        self.info = msg

    def set_phase(self, msg):
        self.phase = msg.data

    def active(self):
        return self.phase in ('inspect', 'waiting', 'ready', 'crossing')

    def pose(self, frame, stamp):
        tf = wait_transform(self.tf, self.p('fixed_frame'), frame, stamp).transform
        q, t = tf.rotation, tf.translation
        return rotation_matrix(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])

    def cloud(self, msg):
        if not self.active():
            return
        try:
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
            rotation, origin = self.pose(msg.header.frame_id, stamp)
            base = self.pose(self.p('base_frame'), stamp)[1]
            points = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
            points = points @ rotation.T + origin - base
            points = points[(points[:, 2] > 0.0) & (points[:, 2] < 2.0)]
            found = [('moving_object', (x + base[0], y + base[1]), None)
                     for x, y in lidar_clusters(points[:, :2])]
            self.lidar_tracks.update(found, stamp.nanoseconds/1e9)
            self.lidar_time = self.seconds()
        except Exception as exc:
            self.get_logger().warning(f'LiDAR tracking: {exc}', throttle_duration_sec=3.0)

    def process(self):
        msg, info, now = self.image, self.info, self.seconds()
        # Away from crossings only a heartbeat is needed, so save CPU.
        if msg is None or info is None or now - self.last_run < (0.1 if self.active() else 0.7):
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.done:
            return
        self.done, self.last_run = stamp, now
        try:
            if (info.width, info.height) != (msg.width, msg.height) or info.k[0] <= 0:
                raise ValueError('CameraInfo does not match the image')
            when = rclpy.time.Time.from_msg(msg.header.stamp)
            rotation, origin = self.pose(msg.header.frame_id, when)
            found, light = [], False
            for item in detect(self.session, self.bridge.imgmsg_to_cv2(msg),
                               confidence=self.p('confidence')):
                kind = self.names[item['class_id']]
                light |= kind == 'traffic light'
                if kind not in HEIGHTS:
                    continue
                position = camera_position(item['bbox'], info.k, msg.width, msg.height, kind)
                if position is None:  # fills the view: treat it as right in front
                    position = np.array([0.0, 0.0, 2.0])
                world = rotation @ position + origin
                found.append((kind, (float(world[0]), float(world[1])), item['bbox'][3]))
            self.camera_tracks.update(found, when.nanoseconds/1e9)
            tracks = list(self.camera_tracks.tracks)
            if now - self.lidar_time < 1.0:
                tracks += self.lidar_tracks.tracks
            self.output.publish(String(data=json.dumps(dict(traffic_light=light, tracks=[
                dict(id=t.id, kind=t.kind, samples=[list(map(float, s)) for s in t.samples],
                     heights=[list(map(float, s)) for s in t.heights]) for t in tracks]))))
        except Exception as exc:
            self.get_logger().warning(f'Vehicle monitor: {exc}', throttle_duration_sec=3.0)


def main():
    rclpy.init()
    node = VehicleMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
