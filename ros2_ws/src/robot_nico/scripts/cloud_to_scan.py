#!/usr/bin/env python3
"""LaserScan from a LiDAR cloud for Nav2, AMCL and SLAM: nearest obstacle per beam.

A walking robot pitches and rolls, so distant ground rises above any fixed height and looks like a wall. The
ground is estimated in every scan, by sectors, and only what stands on it counts. The robot itself is removed.
A step down (drops.py) counts as a wall, except at the crossings.
"""
import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, read_points_numpy
from std_msgs.msg import Header, String
from tf2_ros import TransformException

from drops import Memory, edges
from tf_tools import Tilt, level, threaded_buffer, wait_transform


def height_over_ground(points, ground=-0.32, sectors=24, step=0.5, far=12.0):
    """Height of each point over the local ground. points: Nx3, level axes, origin at the body.

    In every sector the lowest points of each ring give the ground; a straight line through them absorbs
    the tilt of that instant. Rings with no low point (a wall, a hole in the data) do not take part.
    """
    r = np.hypot(points[:, 0], points[:, 1])
    z = points[:, 2]-ground
    sector = ((np.arctan2(points[:, 1], points[:, 0])+math.pi)*sectors/(2*math.pi)).astype(int) % sectors
    rings = int(far/step)
    ring = np.minimum((r/step).astype(int), rings-1)
    # Up to 6 degrees of tilt plus 6 cm; anything higher cannot be the ground.
    low = (np.abs(z) < 0.06+0.1*r) & (r > 0.5) & (r < far)
    lowest = np.full(sectors*rings, np.inf)
    np.minimum.at(lowest, (sector*rings+ring)[low], z[low])
    lowest = lowest.reshape(sectors, rings)
    centre = (np.arange(rings)+0.5)*step
    line = np.zeros((sectors, 2))  # slope, offset
    for k in range(sectors):
        valid = np.isfinite(lowest[k])
        if valid.sum() < 2:
            continue
        x, y = centre[valid], lowest[k][valid]
        for _ in range(3):  # a kerb or a box in one ring must not bend the line
            slope, offset = np.polyfit(x, y, 1, w=1/np.sqrt(x)) if len(x) > 2 else (np.sum(x*y)/np.sum(x*x), 0.0)
            error = y-slope*x-offset
            keep = error < max(0.03, 1.5*np.median(np.abs(error)))
            if keep.all() or keep.sum() < 2:
                break
            x, y = x[keep], y[keep]
        line[k] = np.clip(slope, -0.12, 0.12), np.clip(offset, -0.08, 0.08)
    return z-line[sector, 0]*r-line[sector, 1]


def supported(points, cell=0.15, least=3):
    """True for points with company: a real object returns several, leftover floor only one or two."""
    if len(points) == 0:
        return np.zeros(0, bool)
    index = np.floor(points[:, :2]/cell).astype(int)
    index -= index.min(axis=0)
    _, owner, count = np.unique(index[:, 0]*(index[:, 1].max()+1)+index[:, 1],
                                return_inverse=True, return_counts=True)
    return count[owner] >= least


def scan_ranges(points, beams=720, min_range=0.35, max_range=12.0):
    """points: Nx2 in the scan frame. Beam i looks at -pi + i*2pi/beams."""
    ranges = np.full(beams, np.inf)
    distance = np.hypot(points[:, 0], points[:, 1])
    keep = (distance >= min_range) & (distance <= max_range)
    beam = np.rint((np.arctan2(points[keep, 1], points[keep, 0])+math.pi)*beams/(2*math.pi)).astype(int)
    np.minimum.at(ranges, beam % beams, distance[keep])
    return ranges


def clearing_ranges(ranges, beams=3, margin=0.1):
    """How far each beam proves the floor free: up to the nearest thing its neighbours see.

    Along the side of a car the beams graze it: the ones that pass by would erase what the others have marked,
    and the planner would believe there is a way through the car.
    """
    around = np.stack([np.roll(ranges, k) for k in range(-beams, beams+1)])
    return np.maximum(around.min(axis=0)-margin, 0.0)


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class CloudToScan(Node):
    def __init__(self):
        super().__init__('cloud_to_scan')
        for name, value in dict(points_topic='/go2/lidar/points', scan_topic='/scan', fixed_frame='World',
                                base_frame='base', ground=-0.32, min_height=0.12, max_height=1.1,
                                body_length=0.45, body_width=0.25, imu_topic='/outdoor/input/imu', max_range=12.0, max_points=120000,
                                drops=True).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        self.tf = threaded_buffer(self)
        self.tilt = Tilt(self, self.p('imu_topic'))
        self.publisher = self.create_publisher(LaserScan, self.p('scan_topic'), qos_profile_sensor_data)
        # Marking and clearing apart, for the costmaps: see clearing_ranges.
        self.clearing = self.create_publisher(LaserScan, self.p('scan_topic')+'_clear', qos_profile_sensor_data)
        # The edges of the pavement, in the axes of the body, for motion_gate.
        self.edges = self.create_publisher(PointCloud2, '/nico/drops', qos_profile_sensor_data)
        self.memory, self.crossings, self.ways = Memory(), {}, []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ('/nico/route/crossings', '/nico/map/crossings'):
            self.create_subscription(String, topic, lambda m, t=topic: self.crossings.update({t: json.loads(m.data)}), latched)
        self.create_subscription(PointCloud2, self.p('points_topic'), self.cloud,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def open_ways(self):
        """Where Nico may go down a kerb: the crossings of the trip, or all those of the map. See Memory.walls()."""
        ways, trip = [], self.crossings.get('/nico/route/crossings', {})
        for data in [trip] if trip.get('active') else self.crossings.values():
            try:
                t = self.tf.lookup_transform(self.p('fixed_frame'), data['frame'], rclpy.time.Time()).transform
            except TransformException:
                return self.ways  # the ones of the last time
            turn = 2*math.atan2(t.rotation.z, t.rotation.w)
            c, s = math.cos(turn), math.sin(turn)
            for one in data['crossings']:
                x, y = t.translation.x+c*one['x']-s*one['y'], t.translation.y+s*one['x']+c*one['y']
                yaw, half = one['yaw']+turn, one['kerb']+1.0 if one.get('kind') == 'bypass' else 1.5
                ways.append((x, y, x+one['length']*math.cos(yaw), y+one['length']*math.sin(yaw), half))
        self.ways = ways
        return ways

    def steps_down(self, points, sensor, body, stamp):
        """Nx2, in the axes of the body. sensor: its place in them. body: transform of the body in the fixed frame."""
        t, q = body.translation, body.rotation
        pose = t.x, t.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        found, flat = edges(points, sensor, self.p('ground'))
        self.memory.update(found, flat, pose, sensor)
        walls = self.memory.walls(pose, self.open_ways())-pose[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        walls = walls @ np.array([[c, -s], [s, c]])
        self.edges.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id=self.p('base_frame')),
                                              np.column_stack((walls, np.zeros(len(walls)))).astype(np.float32)))
        return walls

    def cloud(self, msg):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        try:
            sensor = wait_transform(self.tf, self.p('fixed_frame'), msg.header.frame_id, stamp).transform
            base = wait_transform(self.tf, self.p('fixed_frame'), self.p('base_frame'), stamp).transform
        except TransformException as error:
            self.get_logger().warning(f'Scan: {error}', throttle_duration_sec=3.0)
            return
        points = read_points_numpy(msg, ('x', 'y', 'z')).reshape(-1, 3)
        points = points[::max(1, len(points)//self.p('max_points'))]
        points = points[np.isfinite(points).all(axis=1)] @ rotation(sensor.rotation).T
        a, b = sensor.translation, base.translation
        eye = np.array([a.x-b.x, a.y-b.y, a.z-b.z])
        tilt = self.tilt.at(msg.header.stamp)
        # Level axes with the heading of the body, and origin at it.
        turn = rotation(base.rotation) @ (level(base.rotation) if tilt is None else tilt).T
        points, eye = (points+eye) @ turn, eye @ turn
        # Just the body: 13 cm more hid a lamp post in front of the nose, and Nav2 kept pushing against it.
        body = (np.abs(points[:, 0]) < self.p('body_length')) & (np.abs(points[:, 1]) < self.p('body_width'))
        points = points[~body]
        walls = self.steps_down(points, eye, base, msg.header.stamp) if self.p('drops') else np.empty((0, 2))
        height = height_over_ground(points, self.p('ground'))
        r = np.hypot(points[:, 0], points[:, 1])
        points = points[(height > self.p('min_height')+0.01*r) & (height < self.p('max_height'))]
        points = np.vstack((points[supported(points)][:, :2], walls))
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = msg.header.stamp, self.p('base_frame')
        scan.range_min, scan.range_max = 0.30, float(self.p('max_range'))
        ranges = scan_ranges(points, min_range=scan.range_min, max_range=scan.range_max)
        scan.angle_increment = 2*math.pi/len(ranges)
        scan.angle_min, scan.angle_max = -math.pi, math.pi-scan.angle_increment
        scan.ranges = ranges.astype(np.float32).tolist()
        self.publisher.publish(scan)
        scan.ranges = np.maximum(clearing_ranges(ranges), scan.range_min).astype(np.float32).tolist()
        self.clearing.publish(scan)


def main():
    rclpy.init()
    node = CloudToScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
