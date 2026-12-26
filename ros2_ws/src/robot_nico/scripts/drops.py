"""Edges where the ground goes down (the kerb seen from the pavement, a stair), from a LiDAR cloud. No ROS.

The map says where the road is, but in the street it may be half a metre further in, and the GPS drifts too: in one street of the
model of Loranca Nico walked with two legs off the kerb while the map said pavement. For whoever is on the pavement
the edge is a wall."""
import math

import numpy as np

STEP = 0.07  # metres: less than this is a lowered kerb
SLOPE = 0.1  # metres down per metre that are not a step
SECTORS, RING, REACH = 180, 0.1, 3.5  # polar cells of 2 degrees x 10 cm


def polar(points, ground, reach=REACH):
    """Mean height of the ground in polar cells (NaN: unknown, or not flat), and nearest and furthest range in each.

    points: Nx3, level axes, origin at the body. ground: height of the floor under it."""
    rings = int(round(reach/RING))
    r = np.hypot(points[:, 0], points[:, 1])
    z = points[:, 2]-ground
    keep = (r > 0.35) & (r < reach-1e-6) & (z < 0.1+0.1*r) & (z > -1.0)
    r, z, p = r[keep], z[keep], points[keep]
    sector = ((np.arctan2(p[:, 1], p[:, 0])+math.pi)*SECTORS/(2*math.pi)).astype(int) % SECTORS
    cell, size = sector*rings+(r/RING).astype(int), SECTORS*rings
    count = np.bincount(cell, minlength=size)
    with np.errstate(invalid='ignore', divide='ignore'):
        mean = np.bincount(cell, z, size)/count
    low, high, near, far = np.full(size, np.inf), np.full(size, -np.inf), np.full(size, np.inf), np.zeros(size)
    np.minimum.at(low, cell, z)
    np.maximum.at(high, cell, z)
    np.minimum.at(near, cell, r)
    np.maximum.at(far, cell, r)
    mean[(count == 0) | (high-low > 0.06)] = np.nan  # a post, a wall or the edge itself
    return [a.reshape(SECTORS, rings) for a in (mean, near, far)]


def surface(mean, least=2):
    """Where the height agrees with that of the cells around: the floor, not something that stands on it."""
    around = np.zeros(mean.shape, int)
    padded = np.pad(mean, ((0, 0), (1, 1)), constant_values=np.nan)
    for turn in (-1, 0, 1):
        rolled = np.roll(padded, turn, axis=0)
        for out in (0, 1, 2):
            if turn or out != 1:
                with np.errstate(invalid='ignore'):
                    around += np.abs(rolled[:, out:out+mean.shape[1]]-mean) < 0.04
    return around >= least


def edges(points, sensor=(0.0, 0.0, 0.08), ground=-0.32):
    """(edges, floor): Nx4 (x, y and unit vector towards the lower side) of the steps down in a scan, and the polar
    cells around the LiDAR where the floor is seen. sensor: its place in the body.

    The LiDAR of the Go2 is under its chin, 18 cm over the floor: a kerb a metre ahead hides 80 cm of road."""
    eye = max(0.1, sensor[2]-ground)  # metres over the floor
    mean, near, far = polar(points-[sensor[0], sensor[1], 0.0], ground)
    flat = surface(mean)
    height = np.where(flat, mean, np.nan)
    centre = (np.arange(mean.shape[1])+0.5)*RING
    angle = (np.arange(SECTORS)+0.5)*2*math.pi/SECTORS-math.pi
    limit = 0.1+0.1*centre  # the higher side is about as high as where Nico is
    found = []
    # Outwards: from a cell to the next one that is seen. The edge hides what is right below it, and nothing else.
    waiting = flat & (np.abs(height) < limit)
    for gap in range(1, 16):
        here, there = height[:, :-gap], height[:, gap:]
        first = waiting[:, :-gap] & np.isfinite(there)
        with np.errstate(invalid='ignore'):
            step = here-there
            down = first & (step > STEP+SLOPE*min(gap*RING, 0.2)) & (
                near[:, gap:]-far[:, :-gap] < 0.25+far[:, :-gap]*step/eye)
        k, m = np.nonzero(down)
        beyond = near[k, m+gap]
        grazing = beyond*eye/(eye+step[k, m])
        r = np.clip((far[k, m]+grazing)/2, far[k, m], beyond)
        c, s = np.cos(angle[k]), np.sin(angle[k])
        found.append(np.column_stack((r*c, r*s, c, s)))
        waiting[:, :-gap] &= ~first
    # Sideways: along the kerb, near Nico, the higher side is under the blind cone of the LiDAR and only this sees it.
    for side in (1, -1):
        waiting = flat & (np.abs(height) < limit)
        for gap in (1, 2, 3):
            there = np.roll(height, -side*gap, axis=0)
            first = waiting & np.isfinite(there)
            with np.errstate(invalid='ignore'):
                down = first & (height-there > STEP+SLOPE*gap*2*math.pi/SECTORS*centre)
            k, m = np.nonzero(down)
            a = angle[k]+side*gap*math.pi/SECTORS
            found.append(np.column_stack((centre[m]*np.cos(a), centre[m]*np.sin(a), -side*np.sin(a), side*np.cos(a))))
            waiting &= ~first
    found = np.vstack(found)
    found[:, :2] += sensor[:2]
    return found, flat


class Memory:
    """The edges seen lately, in a fixed frame: near the body the LiDAR no longer sees them."""

    def __init__(self, cell=0.05, least=3, most=12, forget=5.0):
        self.cell, self.least, self.most, self.forget = cell, least, most, forget
        self.seen = {}  # cell: [votes, x and y towards the lower side]

    def update(self, found, flat, pose, sensor=(0.0, 0.0)):
        """found, flat: from edges(). pose: x, y, yaw of the body in the fixed frame. sensor: x, y in the body."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x, y = pose[0]+c*found[:, 0]-s*found[:, 1], pose[1]+s*found[:, 0]+c*found[:, 1]
        new = {}
        for i, j, u, v in zip(np.floor(x/self.cell).astype(int).tolist(), np.floor(y/self.cell).astype(int).tolist(),
                              (c*found[:, 2]-s*found[:, 3]).tolist(), (s*found[:, 2]+c*found[:, 3]).tolist()):
            one = new.setdefault((i, j), [0.0, 0.0])
            one[0] += u
            one[1] += v
        near = {(i+a, j+b) for i, j in new for a in range(-3, 4) for b in range(-3, 4)}
        for key, (u, v) in new.items():
            old = self.seen.setdefault(key, [0, 0.0, 0.0])
            size = math.hypot(u, v) or 1.0
            old[0], old[1], old[2] = min(self.most, old[0]+1), 0.8*old[1]+u/size, 0.8*old[2]+v/size
        for key in list(self.seen):
            dx, dy = (key[0]+0.5)*self.cell-pose[0], (key[1]+0.5)*self.cell-pose[1]
            r = math.hypot(dx, dy)
            if r > self.forget:
                del self.seen[key]
            elif key not in near:  # is there floor where the edge was?
                u, v = c*dx+s*dy-sensor[0], c*dy-s*dx-sensor[1]
                sector, ring = int((math.atan2(v, u)+math.pi)*SECTORS/(2*math.pi)) % SECTORS, int(math.hypot(u, v)/RING)
                if ring < flat.shape[1] and flat[sector, ring]:
                    self.seen[key][0] -= 1
                    if self.seen[key][0] <= 0:
                        del self.seen[key]

    def walls(self, pose, open_ways=()):
        """Nx2, in the fixed frame: the edges of the floor where Nico is. Not the ones it has gone down already.

        open_ways: (x, y, x, y, half width) of the crossings, where it may go down."""
        keys = [k for k, one in self.seen.items() if one[0] >= self.least]
        if len(keys) < 4:
            return np.empty((0, 2))
        p = (np.array(keys)+0.5)*self.cell
        down = np.array([self.seen[k][1:] for k in keys])
        # An edge is a line: a few loose cells are something else. Its lower side is across it, not along the beam.
        close = (np.hypot(*(p[:, None]-p[None]).transpose(2, 0, 1)) < 0.35).astype(float)
        many = close.sum(axis=1)
        middle = close @ p/many[:, None]
        xx, yy, xy = ((close @ (p[:, a]*p[:, b]))/many-middle[:, a]*middle[:, b] for a, b in ((0, 0), (1, 1), (0, 1)))
        angle = 0.5*np.arctan2(2*xy, xx-yy)
        across = np.column_stack((-np.sin(angle), np.cos(angle)))
        across *= np.sign(((close @ down)*across).sum(axis=1))[:, None]
        keep = (many >= 5) & (((np.asarray(pose[:2])-middle)*across).sum(axis=1) < 0.0)
        for ax, ay, bx, by, half in open_ways:
            a, d = np.array([ax, ay]), np.array([bx-ax, by-ay])
            t = np.clip(((p-a) @ d)/max(1e-9, d @ d), 0.0, 1.0)
            keep &= np.hypot(*(p-a-t[:, None]*d).T) > half
        return p[keep]
