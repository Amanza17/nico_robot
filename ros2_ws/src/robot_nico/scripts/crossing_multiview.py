"""Rotation-only spherical mosaics with per-pixel observation timestamps."""
import math

import cv2
import numpy as np


def rotation_matrix(x, y, z, w):
    q = np.array([x, y, z, w], dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError('Invalid camera quaternion')
    x, y, z, w = q / norm
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class SphericalMosaic:
    """Reference axes use ROS optical coordinates: x right, y down, z forward.

    Translation beyond max_translation resets the mosaic: a rotation homography
    cannot align nearby objects after the camera translates. Missing pixels are
    black, and old pixels expire rather than retaining stale signal colours.
    """

    def __init__(self, width=1280, height=640, hfov_deg=160.0, vfov_deg=100.0,
                 ttl=2.0, max_translation=0.04):
        self.width, self.height = width, height
        self.hfov, self.vfov = map(math.radians, (hfov_deg, vfov_deg))
        self.ttl, self.max_translation = ttl, max_translation
        longitude = (np.arange(width)+0.5)/width*self.hfov-self.hfov/2
        latitude = (np.arange(height)+0.5)/height*self.vfov-self.vfov/2
        lon, lat = np.meshgrid(longitude, latitude)
        self.rays = np.stack((np.cos(lat)*np.sin(lon), np.sin(lat),
                              np.cos(lat)*np.cos(lon)), axis=-1)
        self.image = np.zeros((height, width, 3), np.uint8)
        self.times = np.full((height, width), -np.inf)
        self.reference_rotation = self.reference_position = None
        self.last_stamp = None

    def reset(self, rotation, position):
        self.reference_rotation = np.array(rotation, dtype=float).copy()
        self.reference_position = np.array(position, dtype=float).copy()
        self.times.fill(-np.inf)
        self.image.fill(0)

    def add(self, image, k, distortion, rotation, position, stamp):
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.reset(rotation, position)
        if (self.reference_rotation is None or
                np.linalg.norm(position-self.reference_position) > self.max_translation):
            self.reset(rotation, position)
        self.last_stamp = stamp
        # Project each panorama ray into the current optical camera.
        current_rays = self.rays @ self.reference_rotation.T @ rotation
        points, _ = cv2.projectPoints(current_rays.reshape(-1, 3),
                                     np.zeros(3), np.zeros(3), k, distortion)
        points = points.reshape(self.height, self.width, 2).astype(np.float32)
        x, y = points[:, :, 0], points[:, :, 1]
        visible = ((current_rays[:, :, 2] > 0) & (x >= 0) &
                   (x < image.shape[1]-1) & (y >= 0) & (y < image.shape[0]-1))
        warped = cv2.remap(image, x, y, cv2.INTER_LINEAR)
        self.image[visible] = warped[visible]
        self.times[visible] = stamp
        fresh = stamp-self.times <= self.ttl
        self.image[~fresh] = 0
        return self.image.copy(), fresh

    def bearing(self, x, y):
        lon = x/self.width*self.hfov-self.hfov/2
        lat = y/self.height*self.vfov-self.vfov/2
        ray = np.array([math.cos(lat)*math.sin(lon), math.sin(lat),
                        math.cos(lat)*math.cos(lon)])
        return (self.reference_rotation @ ray).tolist()
