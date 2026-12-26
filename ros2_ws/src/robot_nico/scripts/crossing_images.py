"""ROS uint8 colour image conversion, including padded row strides."""
import cv2
import numpy as np
from sensor_msgs.msg import Image


class ColourImages:
    def imgmsg_to_cv2(self, message, encoding='bgr8'):
        if encoding != 'bgr8':
            raise ValueError('Only BGR output is supported')
        channels = dict(bgr8=3, rgb8=3, bgra8=4, rgba8=4, mono8=1)
        if message.encoding not in channels:
            raise ValueError(f'Unsupported image encoding: {message.encoding}')
        count = channels[message.encoding]
        if message.step < message.width*count or len(message.data) < message.step*message.height:
            raise ValueError('Invalid image stride or truncated data')
        rows = np.frombuffer(message.data, dtype=np.uint8,
                             count=message.step*message.height).reshape(message.height, message.step)
        pixels = rows[:, :message.width*count].reshape(message.height, message.width, count)
        conversions = dict(rgb8=cv2.COLOR_RGB2BGR, bgra8=cv2.COLOR_BGRA2BGR,
                           rgba8=cv2.COLOR_RGBA2BGR, mono8=cv2.COLOR_GRAY2BGR)
        return pixels.copy() if message.encoding == 'bgr8' else cv2.cvtColor(pixels, conversions[message.encoding])

    def cv2_to_imgmsg(self, image, encoding='bgr8'):
        if image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3 or encoding != 'bgr8':
            raise ValueError('Expected uint8 BGR image')
        message = Image()
        message.height, message.width = image.shape[:2]
        message.encoding = encoding
        message.step = message.width*3
        message.data = np.ascontiguousarray(image).tobytes()
        return message


class BlinkMeter:
    """Is the green lamp blinking? Measures how green its place is in every picture.

    The network reads two or three pictures per second and a lamp blinks about once per second, so
    the readings alone may always fall on the lit half."""

    def __init__(self, window=3.0):
        self.window = window
        self.box, self.history = None, []

    def follow(self, box):
        """Box (x, y, w, h) of the last green lamp seen; None forgets it."""
        if box is None or self.box is None or max(
                abs(box[i]+box[i+2]/2-self.box[i]-self.box[i+2]/2) for i in (0, 1)) > 2*max(box[2:]):
            self.history = []  # another lamp
        self.box = box

    def add(self, image, time):
        box = self.box
        if box is None:
            return
        x, y, w, h = box
        margin = 2*max(w, h)  # walking shakes the picture and the box is some frames old
        part = image[max(0, int(y-margin)):int(y+h+margin), max(0, int(x-margin)):int(x+w+margin)].astype(int)
        if part.size == 0:
            return
        blue, green, red = part[:, :, 0], part[:, :, 1], part[:, :, 2]
        # Bluish windows do not count, but a lamp may look almost cyan.
        score = np.sort((green-red-2*np.maximum(0, blue-green)).ravel())
        value = float(score[-max(3, int(0.03*w*h)):].mean())
        # A new list: the networks' thread may be reading the old one.
        self.history = [s for s in self.history if 0 <= time-s[0] < self.window]+[(time, value)]

    def blinking(self):
        """It went dark for a moment and lit again."""
        history = self.history
        if len(history) < 6:
            return False
        values = np.array([v for _, v in history])
        low, high = np.percentile(values, 5), np.percentile(values, 95)
        if high-low < 20:  # absolute: a bluish window beside the lamp never goes dark
            return False
        dark, was_lit = None, False
        for time, value in history:
            if value > low+0.65*(high-low):
                if was_lit and dark is not None and 0.12 <= time-dark <= 1.2:
                    return True
                dark, was_lit = None, True
            elif value < low+0.35*(high-low) and dark is None:
                dark = time
        return False
