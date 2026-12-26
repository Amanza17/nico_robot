"""Starts the real vision launch files and feeds them pictures, depth and camera geometry.

  ROS_DOMAIN_ID=80 python3 check_vision_nodes.py CAR_IMAGE x,y,w,h OBJECT_IMAGE LABEL
The box (normalised centre and size) crops the car, which is pasted at the size it would have
while approaching at 5 m/s. It checks the plumbing and the speed estimate, not generalisation.
"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection3DArray

os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'SHM'
W, H, F = 1280, 720, 640.0
SPEED = 5.0


def main():
    car_image = cv2.imread(sys.argv[1])
    cx, cy, w, h = map(float, sys.argv[2].split(','))
    rows, cols = car_image.shape[:2]
    car = car_image[int((cy-h/2)*rows):int((cy+h/2)*rows), int((cx-w/2)*cols):int((cx+w/2)*cols)]
    view = cv2.resize(cv2.imread(sys.argv[3]), (W, H))
    rclpy.init()
    node = rclpy.create_node('vision_check')
    pubs = {name: node.create_publisher(kind, name, qos_profile_sensor_data) for name, kind in {
        '/go2/camera/image_raw': Image, '/go2/camera/camera_info': CameraInfo,
        '/go2/camera/depth/image_raw': Image, '/go2/lidar/points': PointCloud2}.items()}
    phase = node.create_publisher(String, '/nico/crossing/phase', 10)
    vehicles, objects, observations = [], [], []
    node.create_subscription(String, '/nico/crossing/vehicles',
                             lambda m: vehicles.append((time.monotonic(), json.loads(m.data))), 10)
    node.create_subscription(String, '/nico/crossing/observation',
                             lambda m: observations.append(json.loads(m.data)), 10)
    node.create_subscription(Detection3DArray, '/detections_3d', objects.append, 10)
    static = StaticTransformBroadcaster(node)
    frames = []
    for parent, child, z, q in (('World', 'base', 0.32, (0., 0., 0., 1.)),
                                ('base', 'camera', 0.1, (-.5, .5, -.5, .5))):
        tf = TransformStamped()
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.transform.translation.z = z
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = q
        frames.append(tf)
    static.sendTransform(frames)

    def picture(array, encoding):
        header = Header(stamp=node.get_clock().now().to_msg(), frame_id='camera')
        return Image(header=header, height=H, width=W, encoding=encoding,
                     step=array.nbytes//H, data=array.tobytes())

    def feed(array, seconds, step=0.1):
        begin = time.monotonic()
        while time.monotonic()-begin < seconds:
            message = picture(array(time.monotonic()-begin), 'bgr8')
            info = CameraInfo(header=message.header, height=H, width=W)
            info.k = [F, 0., W/2, 0., F, H/2, 0., 0., 1.]
            depth = picture(np.full((H, W), 3.0, np.float32), '32FC1')
            depth.header = message.header
            pubs['/go2/camera/camera_info'].publish(info)
            pubs['/go2/camera/image_raw'].publish(message)
            pubs['/go2/camera/depth/image_raw'].publish(depth)
            pubs['/go2/lidar/points'].publish(point_cloud2.create_cloud_xyz32(
                Header(stamp=message.header.stamp, frame_id='base'),
                [(2*math.cos(a), 2*math.sin(a), -0.32) for a in np.arange(0, 6.28, 0.1)]))
            end = time.monotonic()+step
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)

    def road(t):
        distance = max(6.0, 26.0-SPEED*t)
        scale = F*1.5/distance/car.shape[0]
        canvas = np.full((H, W, 3), 120, np.uint8)
        item = cv2.resize(car, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        y, x = H//2-item.shape[0]//2, W//2-item.shape[1]//2
        canvas[y:y+item.shape[0], x:x+item.shape[1]] = item
        phase.publish(String(data='waiting'))
        return canvas

    with tempfile.TemporaryFile() as log:
        processes = [subprocess.Popen(['ros2', 'launch', 'robot_nico', *arguments], stdout=log,
                                      stderr=subprocess.STDOUT, start_new_session=True)
                     for arguments in (
                         ('motion_control.launch.py', 'crossings:=false', 'ring:=false',
                          'use_sim_time:=false'),
                         ('object_perception.launch.py', 'use_sim_time:=false'))]
        # Without the supervisor, so that this check decides the crossing phase.
        processes += [subprocess.Popen(['ros2', 'run', 'robot_nico', name], stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
                      for name in ('crossing_perception.py', 'vehicle_monitor.py')]
        try:
            blank = np.full((H, W, 3), 120, np.uint8)
            feed(lambda _: blank, 14.0)  # model loading
            assert observations and vehicles, 'the vision nodes do not publish'
            assert not observations[-1]['crosswalk_confirmed'], observations[-1]
            vehicles.clear()
            feed(road, 4.0)
            tracks = [t for _, m in vehicles for t in m['tracks'] if len(t['samples']) >= 5]
            assert tracks, 'the car was not tracked'
            best = max(tracks, key=lambda t: len(t['samples']))
            samples = np.array(best['samples'])
            speed = np.polyfit(samples[:, 0], np.hypot(samples[:, 1], samples[:, 2]), 1)[0]
            rate = len(vehicles)/(vehicles[-1][0]-vehicles[0][0])
            objects.clear()
            feed(lambda _: view, 5.0)
            found = [(r.hypothesis.class_id, d.bbox.center.position, m.header.frame_id)
                     for m in objects for d in m.detections for r in d.results]
            matches = [p for name, p, _ in found if name == sys.argv[4]]
            assert matches, sorted({f[0] for f in found})
            assert -7.0 < speed < -3.0, f'speed {speed:.1f} m/s instead of -{SPEED}'
            print('vision nodes: PASS', json.dumps(dict(
                car=best['kind'], radial_speed=round(float(speed), 1), vehicles_hz=round(rate, 1),
                first_seen_m=round(float(max(np.hypot(samples[:, 1], samples[:, 2]))), 1),
                object=sys.argv[4], object_detections=len(matches), frame=found[0][2],
                object_range=round(max(abs(matches[0].x), abs(matches[0].z)), 2))))
        except BaseException:
            log.seek(0)
            print(log.read()[-6000:].decode(errors='replace'))
            raise
        finally:
            for process in processes:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
            for process in processes:
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
