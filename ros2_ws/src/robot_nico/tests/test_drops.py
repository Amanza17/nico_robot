"""The edge of the pavement is seen as a wall, and nothing else is. The LiDAR is the one of the Go2 in Gazebo, ray by ray."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from drops import Memory, edges  # noqa: E402

SENSOR = (0.3048, 0.0, -0.125)  # in the body, 32 cm over the floor; tilted 7 degrees upwards
ALONG = np.arange(0.3, 4.2, 0.02)


def cloud(ground, pose, rng, tilt=0.02, posts=(), noise=0.01):
    """ground(x, y): height. tilt: radians of the body that nobody corrects. posts: (x, y, radius)."""
    az, el = np.linspace(-math.pi, math.pi, 512, endpoint=False), np.linspace(-0.3927, 0.3927, 64)[:46]
    x, y = pose[0]+SENSOR[0]*math.cos(pose[2]), pose[1]+SENSOR[0]*math.sin(pose[2])
    px, py = x+np.outer(np.cos(az+pose[2]), ALONG), y+np.outer(np.sin(az+pose[2]), ALONG)
    floor = ground(px, py)-ground(np.array(pose[0]), np.array(pose[1]))
    for a, b, radius in posts:
        floor = np.where(np.hypot(px-a, py-b) < radius, 2.0, floor)
    points = []
    for e in el:
        slope = np.tan(e+math.radians(7.07)*np.cos(az))
        hit = 0.32+SENSOR[2]+slope[:, None]*ALONG <= floor
        some = hit.any(axis=1)
        r = ALONG[hit.argmax(axis=1)][some]+rng.normal(0, noise, int(some.sum()))
        points.append(np.column_stack((SENSOR[0]+r*np.cos(az[some]), r*np.sin(az[some]), SENSOR[2]+slope[some]*r)))
    points = np.vstack(points)
    roll, pitch = rng.normal(0, tilt, 2)
    points[:, 2] += roll*points[:, 1]-pitch*points[:, 0]
    return points


def walk(ground, start=(0.0, 0.0, 0.0), metres=0.5, open_ways=(), memory=None, **kind):
    rng, memory = np.random.default_rng(1), memory or Memory()
    for d in np.linspace(0.0, metres, 12):
        pose = start[0]+d*math.cos(start[2]), start[1]+d*math.sin(start[2]), start[2]
        memory.update(*edges(cloud(ground, pose, rng, **kind), SENSOR), pose, SENSOR)
    return memory.walls(pose, open_ways), pose, memory


def kerb(y, height):
    return lambda px, py: -height*(py < y)


@pytest.mark.parametrize('away,height', [(0.35, 0.14), (0.6, 0.14), (1.0, 0.14), (0.6, 0.10)])
def test_the_kerb_beside_nico_is_a_wall(away, height):
    walls, pose, _ = walk(kerb(-away, height))
    assert np.abs(walls[:, 1]+away).max() < 0.1
    beside = np.unique(np.round(walls[np.abs(walls[:, 0]-pose[0]) < 0.6, 0], 1))
    assert len(beside) >= 9, beside  # without holes, from before the nose to behind the tail


def test_the_kerb_ahead_is_seen_a_metre_before():
    walls, pose, _ = walk(lambda x, y: -0.14*(x > 1.8))
    ahead = walls[np.abs(walls[:, 1]) < 0.4]
    assert len(ahead) > 8 and np.abs(ahead[:, 0]-1.8).max() < 0.1 and 1.8-pose[0] > 1.2


@pytest.mark.parametrize('ground,posts', [
    (lambda x, y: 0*x, ()), (kerb(-0.5, 0.03), ()), (kerb(-0.5, 0.05), ()),
    (lambda x, y: -0.10*x, ()), (lambda x, y: -0.08*np.maximum(0, x-1.5), ()), (lambda x, y: 0.05*y, ()),
    (lambda x, y: 0*x, ((1.5, 0.5, 0.1), (2.5, -0.6, 0.1), (2.0, 1.4, 0.4))),  # lamp posts and a bin
    (lambda x, y: 0.14*(y > 0.8), ())])  # from the road, a kerb goes up: what sticks out is already an obstacle
def test_slopes_lowered_kerbs_and_posts_are_not_edges(ground, posts):
    assert len(walk(ground, posts=posts, tilt=0.03)[0]) == 0


def test_nothing_closes_the_crossings_nor_the_way_back_up():
    ground, crossing = kerb(-0.6, 0.14), (0.8, -0.4, 0.8, -6.0, 1.5)
    walls = walk(ground, metres=0.8, open_ways=[crossing])[0]
    assert len(walls) and np.abs(walls[:, 0]-0.8).min() > 1.3
    # Already on the road: the same edge, from the other side, is where it goes up.
    _, pose, memory = walk(ground)
    assert len(memory.walls(pose)) and not len(memory.walls((pose[0], -1.0, 0.0)))


def test_what_is_no_longer_there_is_forgotten():
    _, pose, memory = walk(kerb(-1.0, 0.14))
    walls, *_ = walk(lambda x, y: 0*x, start=(pose[0], 0.0, 0.0), metres=0.0, memory=memory)
    assert len(walls) < 4
