"""Frame of the outdoor costmaps: parallel to UTM, with its origin less than 100 m from where Nico started.

Nav2 stores the LiDAR points of a costmap as 32-bit floats. At y = 4461457 m they can only be 0.5 m apart, so in
the utm frame every car, kerb or person moved up to 25 cm and gaps of a metre opened or closed by themselves."""
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from PIL import Image
import yaml

from blocked_pavement import strip
from walk_route import CROSSING, ROADWAY, Ground

FRAME = 'outdoor_grid'


def near_origin(x, y):
    return 100.0*round(x/100.0), 100.0*round(y/100.0)


# Cost 60 of 252. Dearer hides the margin around cars and kerbs, and Nico brushes past them.
ESCAPE_GRAY = 194
# Going round something by the road: as dear as 0.6 m from a wall, not to hide the margin around it. The kerb costs more
# than both, so that Nico does not walk along it.
ROAD_COST, KERB_COST = 150, 225


def way_off_the_road(path, image, robot):
    """Roads are walls for Nav2. If Nico already stands on one, open just the way to the pavement."""
    source = path.with_name('walkable.npz')
    if robot is None or not source.is_file():
        return None
    ground = Ground.load(source)
    if ground.at(*robot) not in (ROADWAY, CROSSING):
        return None
    pixels = np.array(Image.open(image))
    if pixels[ground.cell(*robot)][0] > 0:  # on a crossing of the route, or going round something: see open_road
        return None
    opened = ground.disc(*robot, ground.way_out(*robot)+1.5) & np.isin(ground.classes, (ROADWAY, CROSSING))
    pixels[opened] = [ESCAPE_GRAY]*3+[255]
    copy = image.with_name(image.stem+'_grid.png')
    Image.fromarray(pixels).save(copy)
    return copy


def open_road(path, crossings):
    """Leave open only the crossings of the route, and the road beside a pavement that is cut.

    crossings: from walk_route.plan(). With the others open, Nav2 took one to go round something: the supervisor did not
    know it and Nico crossed two streets without stopping (tests/check_blocked_pavement.py street_zebras)."""
    path = Path(path)
    source, ways = path.with_name('walkable.npz'), [c for c in crossings if c.get('kind') == 'bypass']
    if not source.is_file():
        return
    ground, image = Ground.load(source), path.parent/yaml.safe_load(path.read_text())['image']
    pixels = np.array(Image.open(image))
    pieces, _ = label(ground.classes == CROSSING, structure=np.ones((3, 3)))
    used = set()
    for c in crossings:
        for forward in np.arange(0.0, c['length'], ground.resolution):
            row, column = ground.cell(c['x']+math.cos(c['yaw'])*forward, c['y']+math.sin(c['yaw'])*forward)
            if 0 <= row < pieces.shape[0] and 0 <= column < pieces.shape[1]:
                used.add(int(pieces[row, column]))
    pixels[(pieces > 0) & ~np.isin(pieces, list(used))] = [0]*3+[255]
    for way in ways:
        beside = strip(ground, way)
        if not beside.any():
            continue
        # The kerb is no wall here, and only the houses pushed: Nico walked for 5 m along the edge. The pavement
        # keeps the cost that the inflation layer (scale 1.2, body 0.165 m) gives it beside any other road.
        far = distance_transform_edt(~beside)*ground.resolution
        cost = np.where(beside, ROAD_COST, np.where(far < 1.3, 252.0*np.exp(-1.2*(far-0.165)), 0.0)).clip(0, KERB_COST)
        shade = (254-cost).round().astype(np.uint8)
        walk = beside | (pixels[..., 0] > 0) & (ground.classes != CROSSING)
        pixels[walk] = np.dstack([np.where(beside, shade, np.minimum(pixels[..., 0], shade))]*3
                                 + [np.full_like(shade, 255)])[walk]
    Image.fromarray(pixels).save(image)


def both_ways(crossings):
    """The same crossings from either pavement, for whoever walks without a route."""
    found = []
    for c in crossings:
        if c.get('kind') == 'bypass':
            continue
        x, y = c['x']+c['length']*math.cos(c['yaw']), c['y']+c['length']*math.sin(c['yaw'])
        found += [dict(c, free=True), dict(c, x=x, y=y, yaw=c['yaw']+math.pi, free=True)]
    return found


def mapped_crossings(path):
    """All the crossings that a map has open. path: of its YAML."""
    source = Path(path).with_name('walkable.npz')
    if not source.is_file():
        return []
    ground, found = Ground.load(source), []
    for (x, y, u, v, _), unlit, lit in zip(ground.crossings, ground.unlit, ground.lit):
        length, yaw = math.dist((x, y), (u, v)), math.atan2(v-y, u-x)
        # The line goes from pavement to pavement; what counts is the road.
        road = [d for d in np.arange(0.0, length, ground.resolution)
                if ground.at(x+d*math.cos(yaw), y+d*math.sin(yaw)) == CROSSING]
        if road:
            found.append(dict(x=x+road[0]*math.cos(yaw), y=y+road[0]*math.sin(yaw), yaw=yaw,
                              length=max(2.0, road[-1]-road[0]), unlit=bool(unlit), lit=bool(lit)))
    return both_ways(found)


def grid_map(path, offset, robot=None):
    """Copy of a map YAML in UTM, next to it, with its origin seen from the new frame. robot: (x, y) in UTM."""
    path = Path(path)
    metadata = yaml.safe_load(path.read_text())
    x, y, *rest = metadata['origin']
    metadata['origin'] = [x-offset[0], y-offset[1], *rest]
    opened = way_off_the_road(path, path.parent/metadata['image'], robot)
    if opened is not None:
        metadata['image'] = opened.name
    copy = path.with_name(path.stem+'_grid.yaml')
    copy.write_text(yaml.safe_dump(metadata, sort_keys=False))
    return str(copy.resolve())
