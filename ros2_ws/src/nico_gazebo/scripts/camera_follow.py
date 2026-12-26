#!/usr/bin/env python3
"""Make the Gazebo window follow the dog from behind: camera_follow.py X Y (where the dog starts).

The window accepts the order before it has loaded the dog and then forgets it, so repeat until the camera is there.
"""
import math
import re
import subprocess
import sys
import time

BEHIND, ABOVE, NEAR, LIMIT = 3.5, 1.8, 20.0, 120.0  # metres, and seconds of trying


def gz(*args):
    try:
        return subprocess.run(['gz', *args], capture_output=True, text=True, timeout=6).stdout
    except subprocess.TimeoutExpired:
        return ''


def request(service, kind, text):
    gz('service', '-s', service, '--reqtype', f'gz.msgs.{kind}', '--reptype', 'gz.msgs.Boolean',
       '--timeout', '3000', '--req', text)


def distance(pose, x, y):
    """Distance from the camera of a gz.msgs.Pose text to x, y. Protobuf leaves out the zeros."""
    position = re.search(r'position\s*{([^}]*)}', pose)
    if not position:
        return math.inf
    found = dict(re.findall(r'\b([xy]):\s*(\S+)', position[1]))
    return math.hypot(float(found.get('x', 0))-x, float(found.get('y', 0))-y)


def main():
    x, y = map(float, sys.argv[1:3])
    end = time.monotonic()+LIMIT
    while time.monotonic() < end:
        request('/gui/follow', 'StringMsg', 'data: "go2"')
        request('/gui/follow/offset', 'Vector3d', f'x: {-BEHIND}, z: {ABOVE}')  # in the frame of the dog
        time.sleep(2)
        if distance(gz('topic', '-e', '-n', '1', '-t', '/gui/camera/pose'), x, y) < NEAR:
            print('La ventana sigue al perro', flush=True)
            return
    print('La ventana no ha encontrado al perro: búscalo como «go2» en la lista de objetos', flush=True)


if __name__ == '__main__':
    main()
