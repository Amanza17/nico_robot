#!/usr/bin/env python3
"""ONNX crossing perception. Observations never authorize crossing."""
import json
import math
import os
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from crossing_core import Cadence, light_of
from motion_core import stopwatch
from tf_tools import threaded_buffer, wait_transform
from crossing_images import BlinkMeter, ColourImages
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool, String
from crossing_multiview import SphericalMosaic, rotation_matrix
from zebra import SlabFilter, level


def detect(session, image, legacy=False, confidence=0.55, every_class=False):
    """every_class also returns the second options of a box: a white sofa may look more like a bench."""
    height, width = image.shape[:2]
    scale = min(640 / width, 640 / height)
    resized = cv2.resize(image, (round(width*scale), round(height*scale)))
    canvas = np.full((640, 640, 3), 114, np.uint8)
    top, left = (640-resized.shape[0])//2, (640-resized.shape[1])//2
    canvas[top:top+resized.shape[0], left:left+resized.shape[1]] = resized
    tensor = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32)/255
    rows = session.run(None, {session.get_inputs()[0].name: tensor})[0][0]
    if not legacy:
        rows = rows.T
    probabilities = rows[:, 5:]*rows[:, 4:5] if legacy else rows[:, 4:]
    if every_class:
        keep, best = np.nonzero(probabilities >= confidence)
        values = probabilities[keep, best]
    else:
        best = probabilities.argmax(axis=1)
        values = probabilities[np.arange(len(rows)), best]
        keep = np.flatnonzero(values >= confidence)
        best, values = best[keep], values[keep]
    x, y, w, h = rows[keep, :4].T
    boxes = np.stack(((x-w/2-left)/scale, (y-h/2-top)/scale, w/scale, h/scale), 1).tolist()
    scores = values.astype(float).tolist()
    classes = best.astype(int).tolist()
    found = []
    for cls in set(classes):
        indices = [i for i, c in enumerate(classes) if c == cls]
        kept = cv2.dnn.NMSBoxes([boxes[i] for i in indices],
                                 [scores[i] for i in indices], confidence, 0.45)
        for j in np.asarray(kept).reshape(-1):
            i = indices[int(j)]
            found.append(dict(class_id=cls, confidence=scores[i], bbox=boxes[i]))
    return found


def find_lights(session, image, confidence):
    """Classes: 0 lamp without readable colour, 1 red, 2 green."""
    found = detect(session, image, confidence=confidence)
    for item in found:  # dataset order: semaforo, verde, vermelho
        item['class_id'] = {0: 0, 1: 2, 2: 1}[item['class_id']]
    return found


def centre_crosswalks(session, image, confidence=0.55):
    """Second look at the central half: a wide camera flattens a crossing 3 m away to some 40 px."""
    height, width = image.shape[:2]
    left, top = width//4, height//4
    found = detect(session, image[top:top+height//2, left:left+width//2], legacy=True, confidence=confidence)
    return [{**d, 'bbox': [d['bbox'][0]+left, d['bbox'][1]+top, *d['bbox'][2:]]}
            for d in found if d['class_id'] == 0]


SCAN = 240  # side of the tiles (px); a lamp of 20-60 px fits the colour model once enlarged


def scan_tiles(width, height):
    """Tiles around and above the horizon, where a lamp across the road appears."""
    return [dict(bbox=[x+SCAN/2-15, y+SCAN/2-15, 30, 30])
            for y in range(height//2-SCAN-80, height//2, 160) for x in range(0, width-SCAN+1, 173)]


def scan_lights(session, image, tiles, confidence):
    """Look for lamps in some tiles, without help from the crosswalk model."""
    found = zoomed_lights(session, image, tiles, confidence, zoom=8, most=len(tiles), reach=SCAN*0.45)
    return [d for d in found if d['class_id'] in (1, 2) and 10 <= d['bbox'][3] <= SCAN*0.6]


def zoomed_lights(session, image, lamps, confidence, zoom=8, most=3, reach=None):
    """Read the colour of small lamps: enlarge the surroundings of each one.

    A wide camera shows a lamp across the road in 20-40 px, too few for the colour model.
    """
    found = []
    for lamp in sorted(lamps, key=lambda d: -d['bbox'][3])[:most]:
        x, y, w, h = lamp['bbox']
        side = max(48, int(zoom*max(w, h)))
        left, top = int(x+w/2-side/2), int(y+h/2-side/2)
        x0, y0 = max(0, left), max(0, top)
        part = image[y0:top+side, x0:left+side]
        if part.size == 0:
            continue
        tile = np.full((side, side, 3), 114, np.uint8)
        tile[y0-top:y0-top+part.shape[0], x0-left:x0-left+part.shape[1]] = part
        tile = cv2.resize(tile, (640, 640), interpolation=cv2.INTER_CUBIC)
        for item in find_lights(session, tile, confidence):
            bx, by, bw, bh = (v*side/640 for v in item['bbox'])
            # Only what is on the lamp itself, not a neighbour.
            if math.hypot(bx+bw/2-side/2, by+bh/2-side/2) < (reach or max(w, h)):
                found.append({**item, 'bbox': [left+bx, top+by, bw, bh]})
    return found


def read_again(session, image, lamps):
    """Two enlargements must show the colour that the sweep saw, and at least one of them clearly.

    The sweep alone is not enough: it took the green trousers of somebody in front for a green light with 0.55
    (Gazebo), more than a true lamp of 14 px gets (0.43). Enlarged, the trousers are nothing and the lamp gets 0.6."""
    found = []
    for lamp in lamps:
        reads = [[d for d in zoomed_lights(session, image, [lamp], 0.4, zoom=zoom) if d['class_id']] for zoom in (6, 8)]
        if all(read and {d['class_id'] for d in read} == {lamp['class_id']} for read in reads) and max(
                d['confidence'] for read in reads for d in read) >= 0.5:
            found += [d for read in reads for d in read]
    return found


def aimed_tiles(tiles, road, camera, ray):
    """The tiles where the lamp of this crossing may be, or all of them if the map does not know the crossing."""
    return tiles if road is None else [t for t in tiles if light_of(road, camera, ray(t), aside=6.5)] or tiles


class CrossingPerception(Node):
    def __init__(self):
        super().__init__('crossing_perception')
        self.seconds = stopwatch(self)
        self.declare_parameter('model_directory', str(Path(os.getenv('NICO_ROOT', Path.home()/'nico_robot'))/'ros2_ws/models/crossing'))
        self.declare_parameter('image_topic', '/go2/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/go2/camera/camera_info')
        self.declare_parameter('observation_frame', 'World')
        self.declare_parameter('panorama_ttl', 2.0)
        self.declare_parameter('max_camera_translation', 0.04)
        self.mosaic = SphericalMosaic(
            ttl=self.get_parameter('panorama_ttl').value,
            max_translation=self.get_parameter('max_camera_translation').value)
        self.scan_requested = False
        self.at_crossing = self.watching = False
        self.declare_parameter('base_frame', 'base')
        self.declare_parameter('base_height', 0.32)
        self.views = []
        self.slab_filter = SlabFilter()
        self.camera = None
        self.tf = threaded_buffer(self)
        directory = Path(self.get_parameter('model_directory').value)
        options = ort.SessionOptions()
        options.intra_op_num_threads = 4
        options.add_session_config_entry('session.intra_op.allow_spinning', '0')  # idle threads sleep
        self.cross = ort.InferenceSession(str(directory/'crosswalk.onnx'), options,
                                         providers=['CPUExecutionProvider'])
        # The public model misses most pedestrian lights; colours come from the project's own one.
        self.lights = ort.InferenceSession(str(directory/'pedestrian_lights.onnx'), options,
                                           providers=['CPUExecutionProvider'])
        self.bridge = ColourImages()
        self.blink, self.green_time = BlinkMeter(), float('-inf')
        self.image = None
        self.received = 0.0
        self.sequence = self.processed = 0
        self.took = 0.0  # seconds of the last reading
        self.hits = 0
        self.last_hit = 0.0
        self.signal_candidate = 'unknown'
        self.signal_hits = 0
        self.last_lamp, self.lamp_time, self.tile = None, float('-inf'), 0
        self.signal_time = float('-inf')
        self.state = self.create_publisher(String, '/nico/crossing/observation', 10)
        self.health = self.create_publisher(Bool, '/nico/crossing/healthy', 10)
        self.debug = self.create_publisher(Image, '/nico/crossing/debug_image', 1)
        self.panorama = self.create_publisher(Image, '/nico/crossing/panorama', 1)
        self.contact_sheet = self.create_publisher(Image, '/nico/crossing/multiview', 1)
        self.scan = self.create_publisher(String, '/nico/crossing/scan_request', 1)
        self.create_subscription(String, '/nico/crossing/phase', self.navigation_state, 10)
        self.road = None  # the crossing where Nico stands, if the map knows it
        self.heard = None  # the last axis received: it is taken between images, never in the middle of one
        self.create_subscription(String, '/nico/crossing/axis', lambda m: setattr(self, 'heard', json.loads(m.data)), 10)
        # The blink meter wants the pictures that arrive while the networks are busy.
        every_picture = QoSProfile(depth=15, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.receive, every_picture, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.camera_info, qos_profile_sensor_data)
        self.create_timer(0.2, self.process)

    def receive(self, message):
        self.image = message
        self.sequence += 1
        self.received = self.seconds()
        if self.blink.box is not None:
            if not self.watching or self.received-self.green_time > 3.0:
                self.blink.follow(None)
                return
            try:
                self.blink.add(self.bridge.imgmsg_to_cv2(message),
                               message.header.stamp.sec+message.header.stamp.nanosec/1e9)
            except ValueError:
                pass  # process() reports it

    def camera_info(self, message):
        if message.k[0] > 0 and message.k[4] > 0:
            changed = (self.camera is None or list(self.camera.k) != list(message.k)
                       or self.camera.width != message.width or self.camera.height != message.height)
            if changed:
                fx, fy, cx, cy = message.k[0], message.k[4], message.k[2], message.k[5]
                hfov = math.degrees(math.atan(cx/fx)+math.atan((message.width-cx)/fx))
                vfov = math.degrees(math.atan(cy/fy)+math.atan((message.height-cy)/fy))
                self.mosaic = SphericalMosaic(
                    hfov_deg=min(300., hfov+24.), vfov_deg=min(179., vfov+12.),
                    ttl=self.get_parameter('panorama_ttl').value,
                    max_translation=self.get_parameter('max_camera_translation').value)
                self.views = []
        self.camera = message

    def navigation_state(self, message):
        # During the inspection the body turns and the lamp leaves its place in the picture.
        self.watching = message.data in ('waiting', 'ready', 'crossing')
        self.at_crossing = message.data in ('inspect', 'waiting', 'ready', 'crossing')
        if message.data == 'inspect' and not self.scan_requested:
            # A head actuator adapter must acknowledge these requests with actual TF.
            # No movement is inferred from a command or fabricated in perception.
            self.scan.publish(String(data=json.dumps(dict(
                command='inspect_crossing', stopped_only=True,
                yaw_degrees=[0, -35, 35, 0], pitch_up_degrees=[0, 20, 20, 0],
                require_pose_feedback=True))))
            self.scan_requested = True
        elif message.data != 'inspect':
            self.scan_requested = False

    def geometry(self, message, lights):
        info = self.camera
        if info is None or info.k[0] <= 0 or info.k[4] <= 0:
            raise ValueError('Waiting for calibrated CameraInfo')
        if info.distortion_model not in ('', 'plumb_bob', 'rational_polynomial'):
            raise ValueError('Unsupported distortion model; provide a rectified pinhole image')
        if info.width != message.width or info.height != message.height:
            raise ValueError('CameraInfo resolution does not match image')
        if info.header.frame_id != message.header.frame_id:
            raise ValueError('CameraInfo and image must use the same optical frame')
        transform = wait_transform(
            self.tf, self.get_parameter('observation_frame').value, message.header.frame_id,
            rclpy.time.Time.from_msg(message.header.stamp))
        q = transform.transform.rotation
        self.camera_rotation = rotation_matrix(q.x, q.y, q.z, q.w)
        p = transform.transform.translation
        self.camera_position = np.array([p.x, p.y, p.z])
        rays = [self.ray(detection).tolist() for detection in lights]
        position = transform.transform.translation
        return dict(frame=self.get_parameter('observation_frame').value,
                    camera_position=[position.x, position.y, position.z],
                    horizontal_fov_rad=2*math.atan(info.width/(2*info.k[0])),
                    vertical_fov_rad=2*math.atan(info.height/(2*info.k[4])),
                    light_bearings=rays)

    def ray(self, detection):
        """Direction of the centre of a box in observation_frame."""
        x, y, w, h = detection['bbox']
        pixel = np.array([[[x+w/2, y+h/2]]], np.float64)
        normalized = cv2.undistortPoints(pixel, np.array(self.camera.k).reshape(3, 3), np.array(self.camera.d))[0, 0]
        rotated = self.camera_rotation @ np.array([normalized[0], normalized[1], 1.0])
        return rotated/np.linalg.norm(rotated)

    def ours(self, lights):
        """Without those of other crossings, when the map knows where this one goes."""
        road = self.road
        return lights if road is None else [d for d in lights if light_of(
            road, self.camera_position, self.ray(d), d['bbox'][3]/self.camera.k[4])]

    def painted(self, now, image, item):
        """The network also takes some sunny pavements for a crosswalk."""
        base = self.tf.lookup_transform(self.get_parameter('observation_frame').value,
                                        self.get_parameter('base_frame').value, rclpy.time.Time())
        ground = base.transform.translation.z-self.get_parameter('base_height').value
        k = self.camera.k
        return self.slab_filter.real(now, image, item['bbox'], (k[0], k[4], k[2], k[5]),
                                     level(self.camera_rotation), self.camera_position[2]-ground)

    def crosswalk_extent(self, boxes):
        """Forward distance (m) from the robot to the near and far edges on flat ground."""
        if not boxes:
            return None, None
        base = self.tf.lookup_transform(self.get_parameter('observation_frame').value,
                                        self.get_parameter('base_frame').value, rclpy.time.Time())
        t = base.transform.translation
        ground = t.z-self.get_parameter('base_height').value
        k, best = self.camera.k, (None, None)
        for item in boxes:
            x, y, w, h = item['bbox']
            distances = []
            for v in (y+h, y):
                ray = self.camera_rotation @ np.array([(x+w/2-k[2])/k[0], (v-k[5])/k[4], 1.0])
                if ray[2] > -0.02:  # at or above the horizon: no ground intersection
                    distances.append(None)
                    continue
                point = self.camera_position + ray*(ground-self.camera_position[2])/ray[2]
                distances.append(float(math.hypot(point[0]-t.x, point[1]-t.y)))
            if distances[0] is not None and (best[0] is None or distances[0] < best[0]):
                best = tuple(distances)
        return best

    def process(self):
        now = self.seconds()
        if self.image is None or now-self.received > 1.0:
            self.health.publish(Bool(data=False))
            self.hits = 0
            return
        if self.sequence == self.processed:
            return
        self.processed = self.sequence
        message = self.image
        if self.heard != self.road:
            self.road = self.heard
            # What was read without knowing the crossing, or in another one, does not confirm a light of this one.
            self.signal_candidate, self.signal_hits, self.signal_time = 'unknown', 0, -math.inf
            self.last_lamp, self.lamp_time = None, -math.inf
        slow = self.took > 0.6  # then fewer tiles per image: better a longer sweep than a camera given for lost
        try:
            image = self.bridge.imgmsg_to_cv2(message, 'bgr8')
            stamp = rclpy.time.Time.from_msg(message.header.stamp)
            age = (self.get_clock().now().nanoseconds-stamp.nanoseconds)/1e9
            if not 0 <= age <= 1.0:
                raise ValueError('Camera image timestamp stale or in the future')
            self.geometry(message, [])  # where the camera was
            detections = detect(self.cross, image, legacy=True, confidence=0.4)
            crosses = [d for d in detections if d['class_id'] == 0 and d['confidence'] >= 0.55]
            if not crosses:
                crosses = centre_crosswalks(self.cross, image)
            lamps = self.ours([d for d in detections if d['class_id'] == 1])
            weak_lights = self.ours(find_lights(self.lights, image, 0.25))
            if not any(d['confidence'] >= 0.4 and d['class_id'] for d in weak_lights):
                # Somebody may walk in front of it: standing still, it is in the same place when they go.
                near_lamps = self.ours(lamps+([self.last_lamp] if now-self.lamp_time < (10.0 if self.watching else 2.0) else []))
                # Two enlargements: a green lamp of 14 px reads 0.42 with one and 0.53 with the other.
                for zoom in (6, 8):
                    weak_lights += self.ours(zoomed_lights(self.lights, image, near_lamps, 0.25, zoom=zoom))
                if self.at_crossing and not any(
                        d['class_id'] and d['confidence'] >= 0.4 for d in weak_lights):
                    # Standing still: sweep the image a few tiles per frame until one appears.
                    tiles = aimed_tiles(scan_tiles(image.shape[1], image.shape[0]), self.road, self.camera_position, self.ray)
                    chosen = [tiles[(self.tile+i) % len(tiles)] for i in range(2 if slow else 4)]
                    self.tile = (self.tile+len(chosen)) % len(tiles)
                    swept = self.ours(scan_lights(self.lights, image, chosen, 0.3))
                    weak_lights += self.ours(read_again(self.lights, image, swept))
            coloured = [d for d in weak_lights if d['class_id'] and d['confidence'] >= 0.4]
            if coloured:  # look first where it was
                self.last_lamp, self.lamp_time = max(coloured, key=lambda d: d['confidence']), now
            lights = [d for d in weak_lights if d['confidence'] >= 0.4 and d['class_id'] in (1, 2)]
            geometry = self.geometry(message, lights)
            height, width = image.shape[:2]
            relevant = []
            for item in crosses:
                x, y, w, h = item['bbox']
                # A conservative image corridor, not a metric distance estimate.
                if item['class_id'] == 0 and x < width*0.75 and x+w > width*0.25 and y+h > height*0.55:
                    relevant.append(item)
            relevant = [item for item in relevant if self.painted(now, image, item)]
            near, far = self.crosswalk_extent(relevant)
            self.hits = self.hits+1 if relevant and now-self.last_hit < Cadence.GAP else (1 if relevant else 0)
            if relevant:
                self.last_hit = now
            red = any(d['class_id'] == 1 for d in lights)
            green = any(d['class_id'] == 2 for d in lights)
            if green and not red and self.watching:
                self.blink.follow(max((d for d in lights if d['class_id'] == 2),
                                      key=lambda d: d['confidence'])['bbox'])
                self.green_time = now
            signal = 'conflict' if red and green else 'red' if red else 'green' if green else 'unknown'
            if signal == self.signal_candidate and now-self.signal_time < 1.5:
                self.signal_hits += 1
                self.signal_time = now
            elif signal != 'unknown' or now-self.signal_time >= 1.5:
                # One unreadable frame between equal readings does not start the count again.
                self.signal_candidate, self.signal_hits, self.signal_time = signal, 1, now
            raw_signal = signal
            if signal in ('red', 'green') and self.signal_hits < 3:
                signal = 'unknown'
            observation = dict(crosswalk_confirmed=self.hits >= Cadence.FRAMES,
                               pedestrian_signal=signal, signal_association='unknown',
                               safe_to_cross=False, crosswalks=relevant, lights=lights)
            observation['signal'] = signal
            observation['light_evidence'] = bool(weak_lights or lamps)
            observation['crosswalk_distance'] = near
            observation['crossing_length'] = None if far is None else max(0.0, far)
            # Lamp housings are roughly 0.6 m tall.
            ahead = [self.camera.k[4]*0.6/d['bbox'][3] for d in lights if d['bbox'][3] > 0 and
                     abs(d['bbox'][0]+d['bbox'][2]/2-self.camera.k[2]) < 0.6*self.camera.k[0]]
            observation['signal_distance'] = min(ahead, default=None)
            observation['half_fov'] = math.atan(self.camera.k[2]/self.camera.k[0])
            observation['raw_signal'] = raw_signal
            observation['axis'] = self.road  # with which crossing in mind the lights were read
            observation['blinking'] = self.blink.blinking()
            observation['blink_samples'] = len(self.blink.history)
            observation['signal_confirmation_frames'] = self.signal_hits
            observation['geometry'] = geometry
            observation['stamp'] = dict(sec=message.header.stamp.sec,
                                        nanosec=message.header.stamp.nanosec)
            if self.panorama.get_subscription_count() or self.contact_sheet.get_subscription_count():
                self.draw_views(message, image, stamp, lights, geometry, observation)
            self.state.publish(String(data=json.dumps(observation)))
            self.health.publish(Bool(data=True))
            self.took = self.seconds()-now
            for item in relevant + lights:
                x, y, w, h = map(int, item['bbox'])
                colour = {0: (0, 200, 255), 1: (0, 0, 255), 2: (0, 255, 0)}[item['class_id']]
                cv2.rectangle(image, (x, y), (x+w, y+h), colour, 2)
                label = {0: 'crosswalk', 1: 'red signal', 2: 'green signal'}[item['class_id']]
                cv2.putText(image, f"{label} {item['confidence']:.2f}", (max(0, x), max(15, y-5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1)
            debug = self.bridge.cv2_to_imgmsg(image, 'bgr8')
            debug.header = message.header
            self.debug.publish(debug)
        except Exception as exc:
            # One bad frame does not erase the others: hits expire after 1 s without a crosswalk.
            self.health.publish(Bool(data=False))
            self.get_logger().error(f'Crossing inference failed: {exc}')

    def draw_views(self, message, image, stamp, lights, geometry, observation):
        """Panorama and recent views, to look at while debugging. Nobody decides with them, and they cost three more
        networks per image: on a slow computer a reading took 1.6 s and the camera was given for lost at every crossing."""
        k = np.array(self.camera.k).reshape(3, 3)
        panorama, fresh = self.mosaic.add(
            image, k, np.array(self.camera.d), self.camera_rotation,
            self.camera_position, stamp.nanoseconds/1e9)
        # Small overlapping tiles preserve small signals in the wider view.
        contextual = []
        for offset in ((0, 320, 640) if self.at_crossing else ()):
            tile = panorama[:, offset:offset+640]
            for item in find_lights(self.lights, tile, 0.4):
                if item['class_id'] not in (1, 2):
                    continue
                x, y, w, h = item['bbox']
                px, py = int(x+w/2+offset), int(y+h/2)
                if not (0 <= px < 1280 and 0 <= py < 640 and fresh[py, px]):
                    continue
                item['bbox'][0] += offset
                item['bearing'] = self.mosaic.bearing(px, py)
                item['age_seconds'] = float(stamp.nanoseconds/1e9-self.mosaic.times[py, px])
                contextual.append(item)
        observation['multiview_lights'] = contextual
        observation['panorama_coverage'] = float(np.mean(fresh))
        observation['multiview_authorizes_crossing'] = False
        pano_msg = self.bridge.cv2_to_imgmsg(panorama, 'bgr8')
        # Panorama is spherical in a reference orientation, not a pinhole camera.
        pano_msg.header.stamp = message.header.stamp
        pano_msg.header.frame_id = 'crossing_panorama'
        self.panorama.publish(pano_msg)
        # Body yaw translates an offset camera. Keep separate calibrated views
        # rather than pretending a rotation-only panorama removed parallax.
        timestamp = stamp.nanoseconds/1e9
        self.views = [v for v in self.views if 0 <= timestamp-v['time'] <= 6.0]
        direction = self.camera_rotation[:, 2]
        if not self.views or all(np.dot(direction, v['direction']) < math.cos(0.12)
                                 for v in self.views):
            self.views.append(dict(time=timestamp, direction=direction.copy(),
                                   image=image.copy(), lights=lights,
                                   geometry=geometry))
        else:
            closest = max(self.views, key=lambda v: np.dot(direction, v['direction']))
            closest.update(time=timestamp, image=image.copy(), lights=lights, geometry=geometry)
        self.views = self.views[-4:]
        sheet = np.zeros((480, 1280, 3), np.uint8)
        observations = []
        for i, view in enumerate(self.views):
            thumb = cv2.resize(view['image'], (320, 240))
            cv2.putText(thumb, f"age {timestamp-view['time']:.1f}s", (8, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
            sheet[:240, i*320:(i+1)*320] = thumb
            observations.append(dict(age_seconds=timestamp-view['time'],
                                     lights=view['lights'], geometry=view['geometry']))
        observation['separate_views'] = observations
        sheet_msg = self.bridge.cv2_to_imgmsg(sheet, 'bgr8')
        sheet_msg.header.stamp = message.header.stamp
        sheet_msg.header.frame_id = 'crossing_multiview'
        self.contact_sheet.publish(sheet_msg)


def main():
    rclpy.init()
    node = CrossingPerception()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor(2))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
