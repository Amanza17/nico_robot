"""Does the ground ahead have painted stripes, or only the joints of the paving slabs?

The network that finds crosswalks takes sunny slabs for one with 70-80 % confidence, and Nico stopped every few
metres on the pavement. Seen from above they are different: a crosswalk alternates white and dark bands of about
half a metre; slabs are light, with dark lines of a few centimetres."""
import math

import cv2
import numpy as np

STEP = 0.07  # metres per pixel of the view from above
NEAR, FAR, SIDE = 0.8, 6.0, 3.6
ANGLES = np.radians(np.arange(-50, 51, 10))
# One white band and one dark band. The road is a kerb lower than the pavement where the height was measured, so
# from above its bands look up to a third closer together than they are.
PERIODS = (0.6, 0.72, 0.85, 1.0, 1.15, 1.3)


REAL = 0.6  # measured on 170 pictures and on the walks in Loranca: slabs reach 0.58, near crosswalks 0.93 (median)
SHARP = 2.0  # metres from the camera; farther bands are only a few pixels tall and the network is trusted
MEMORY = 5.0  # seconds


class SlabFilter:
    """Discards a "crosswalk" that begins near Nico and shows no bands there.

    Once bands have been seen, nothing is discarded for a while: a tree or a car may hide them when Nico is closer,
    and missing a real crosswalk is much worse than one more stop."""

    def __init__(self):
        self.seen = -math.inf

    def real(self, now, image, bbox, k, rotation, height):
        slope = level(rotation) @ np.array([0.0, (bbox[1]+bbox[3]-k[3])/k[1], 1.0])
        near = height*slope[0]/-slope[2] if slope[2] < -0.02 else math.inf
        if near > SHARP and now-self.seen > MEMORY:
            return True
        if stripes(image, k, rotation, height) >= REAL:
            self.seen = now
        return now-self.seen <= MEMORY


def level(rotation):
    """The same camera rotation (optical axes to world), with the world turned until the camera looks along x."""
    x, y = rotation[0, 2], rotation[1, 2]
    size = math.hypot(x, y)
    c, s = x/size, y/size
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]]) @ rotation


def ground_view(image, k, rotation, height, angle):
    """Grey ground seen from above, turned by angle. Rows: distance from the camera; columns: right to left.

    k = (fx, fy, cx, cy); rotation takes the optical axes to (forward, left, up)."""
    ahead = np.arange(NEAR, FAR, STEP)
    left = np.arange(-SIDE/2, SIDE/2, STEP)
    along, side = np.meshgrid(ahead, left, indexing='ij')
    c, s = math.cos(angle), math.sin(angle)
    points = np.stack((c*along-s*side, s*along+c*side, np.full_like(along, -height)), -1) @ rotation
    depth = np.where(points[..., 2] > 0.1, points[..., 2], np.nan)
    u = (k[0]*points[..., 0]/depth+k[2]).astype(np.float32)
    v = (k[1]*points[..., 1]/depth+k[3]).astype(np.float32)
    grey = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    view = cv2.remap(grey, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    seen = (u >= 0) & (v >= 0) & (u < grey.shape[1]-1) & (v < grey.shape[0]-1)
    return view.astype(np.float32), seen


def stripes(image, k, rotation, height, width=1.2):
    """0..1: how well some patch of ground, two bands of each colour long, matches a crosswalk."""
    best = 0.0
    wide = int(width/STEP)
    for angle in ANGLES:
        view, seen = ground_view(image, k, rotation, height, angle)
        for first in range(0, view.shape[1]-wide+1, wide//2):
            patch, ok = view[:, first:first+wide], seen[:, first:first+wide].all(axis=1)
            mean, square = patch.mean(axis=1), (patch**2).mean(axis=1)
            for period in PERIODS:
                size = int(round(2*period/STEP))
                wave = np.where(np.arange(size) % (size/2) < size/4, 1.0, -1.0)
                wave -= wave.mean()
                windows = np.lib.stride_tricks.sliding_window_view
                average = windows(mean, size).mean(axis=1)
                # Spread of every pixel, not only along the way: joints and shadows across the bands count against.
                spread = np.sqrt(np.maximum(windows(square, size).mean(axis=1)-average**2, 1e-6))
                match = np.abs(windows(mean, size) @ wave)/size/(spread*wave.std())
                match[(spread < 0.10*average) | ~windows(ok, size).all(axis=1)] = 0.0
                best = max(best, float(match.max(initial=0.0)))
    return best
