"""What to do when something cuts the pavement: where it is, whether the road can be used to go round it. No ROS.

Going round it by the road is the last resort. It is only for streets where people on foot have priority
(living_street in OpenStreetMap), with a kerb that Nico can climb again, and after the person presses A."""
import math

import numpy as np
from scipy.ndimage import label

from walk_route import BLOCKED, CROSSING, FOOT, ROADWAY, SHARED, Ground

LETHAL = 99  # OccupancyGrid: from here on the centre of the body cannot be there
NEAR = 0.6  # metres from the route at which a free place still belongs to it
LONGEST = 12.0  # metres along the road
ROOM = 1.8  # metres of road needed beside the pavement, for Nico and the person
DOWN = 0.9  # metres from the kerb to the point of the road where Nico goes down: its whole body is off the pavement
HIGHEST_KERB = 0.12  # metres. cloud_to_scan.py takes anything higher for an obstacle, so Nico could not come back


def resample(track, step=0.1):
    points = [np.array(track[0], float)]
    for a, b in zip(track, track[1:]):
        a, b = np.array(a, float), np.array(b, float)
        parts = max(1, int(math.ceil(np.hypot(*(b-a))/step)))
        points += [a+(b-a)*k/parts for k in range(1, parts+1)]
    return np.array(points)


def blockage(cost, resolution, origin, track, robot):
    """Where the way ahead is cut, or None.

    cost: values of the global costmap, row 0 in the south. track (what is left of the route) and robot in its frame.
    Returns dict(at, before, after, heading): the first place that cannot be reached, the last one that can, and
    where the route is free again (None if that is not seen)."""
    height, width = cost.shape
    areas, _ = label(cost < LETHAL, structure=np.ones((3, 3)))
    reach = int(round(NEAR/resolution))
    ring = np.arange(-reach, reach+1)
    disc = ring[:, None]**2+ring[None, :]**2 <= reach**2

    def around(p):
        column, row = int((p[0]-origin[0])//resolution), int((p[1]-origin[1])//resolution)
        if not (reach <= row < height-reach and reach <= column < width-reach):
            return None
        return np.where(disc, areas[row-reach:row+reach+1, column-reach:column+reach+1], 0)

    here = around(robot)
    if here is None or not here.any():
        return None
    distance = np.where(here > 0, ring[:, None]**2+ring[None, :]**2, 1 << 30)
    mine = here.flat[int(distance.argmin())]
    path = resample(track)
    start = int(np.hypot(*(path-np.asarray(robot, float)).T).argmin())
    seen = []
    for p in path[start:]:
        window = around(p)
        if window is None:
            break
        seen.append((bool((window == mine).any()), bool(((window > 0) & (window != mine)).any())))
    reached = [k for k, (ok, _) in enumerate(seen) if ok]
    if not reached or len(seen)-1-reached[-1] < 10:  # the last metre is within the tolerance of the planner
        return None
    last = reached[-1]
    after = next((k for k in range(last+1, len(seen)-5) if all(other for _, other in seen[k:k+5])), None)
    ahead = path[min(len(path)-1, start+last+15)]
    behind = path[max(0, start+last-10)]
    heading = math.atan2(ahead[1]-behind[1], ahead[0]-behind[0])

    def edge(k, own):
        """The window reaches NEAR metres ahead: from its centre to the last free cell of this side of the cut."""
        window = around(path[k])
        rows, columns = np.nonzero(window == mine if own else (window > 0) & (window != mine))
        forward = ((columns-reach)*math.cos(heading)+(rows-reach)*math.sin(heading))*resolution
        return path[k]+(forward.max() if own else forward.min())*np.array([math.cos(heading), math.sin(heading)])

    before = edge(start+last, True)
    at = before+0.1*np.array([math.cos(heading), math.sin(heading)])
    return dict(at=tuple(at), before=tuple(before), heading=heading,
                after=None if after is None else tuple(edge(start+after, False)))


def moved(spot, dx, dy):
    """The same place in a frame whose origin is at (dx, dy) of this one."""
    return dict(spot, **{k: spot[k] and (spot[k][0]+dx, spot[k][1]+dy) for k in ('at', 'before', 'after')})


def axes(spot):
    c, s = math.cos(spot['heading']), math.sin(spot['heading'])
    return np.array([c, s]), np.array([-s, c])


def close_off(ground, spots):
    """Ground without the piece of pavement, or the crossing, that is cut."""
    classes, keep = ground.classes.copy(), np.ones(len(ground.crossings), bool)
    rows, columns = np.indices(classes.shape, sparse=True)
    x = ground.origin[0]+(columns+0.5)*ground.resolution
    y = ground.origin[1]-(rows+0.5)*ground.resolution
    for spot in spots:
        along, across = axes(spot)
        dx, dy = x-spot['at'][0], y-spot['at'][1]
        forward, side = dx*along[0]+dy*along[1], dx*across[0]+dy*across[1]
        band = ((forward >= 0.0) & (forward <= 1.0) & (np.abs(side) <= 4.0)
                & ~np.isin(ground.classes, (ROADWAY, CROSSING)))
        pieces, _ = label(band, structure=np.ones((3, 3)))
        near = np.where(pieces > 0, forward**2+side**2, np.inf)
        if np.isfinite(near.min()) and near.min() <= 1.5**2:
            classes[pieces == pieces.flat[int(near.argmin())]] = BLOCKED
        for k, (ax, ay, bx, by, _) in enumerate(ground.crossings):
            a, b, p = np.array([ax, ay]), np.array([bx, by]), np.array(spot['at'])
            t = float(np.clip(np.dot(p-a, b-a)/max(1e-9, np.dot(b-a, b-a)), 0.0, 1.0))
            if ground.at(*spot['at']) in (CROSSING, ROADWAY) and np.hypot(*(a+t*(b-a)-p)) < 1.5:
                keep[k] = False
    return Ground(classes, ground.resolution, ground.origin, ground.crs, ground.crossings[keep],
                  np.asarray(ground.unlit, bool)[keep], ground.calm, ground.gates,
                  np.asarray(ground.lit, bool)[keep])


def way_round(ground, spot, robot):
    """dict(start, end, down, beside, side, kerb, cut, free) to go round it by the road, or None.

    side: +1 if the road is on the left. kerb: metres from the line between start and end to the road.
    cut, free: metres from start to where the pavement is cut and to where it is seen free again.
    beside: on the road too, at the other end: Nico walks along the pavement until it can go back up (way_up).
    down: on the road, right in front of start. Going down askew, the dog of Gazebo stopped with two legs on each side,
    turned and fell; it is also how a guide dog does it: stop at the kerb and straight down."""
    if spot['after'] is None or ground.calm is None:
        return None
    along, across = axes(spot)
    at = np.array(spot['at'])
    here = float(np.dot(np.asarray(robot, float)-at, along))
    start = at+along*min(-0.9, max(-1.6, here))  # with room to turn on the road before what cuts the pavement
    ahead = np.array(spot['after'])-start
    if abs(float(np.dot(ahead, across))) > 1.0 or ground.at(*start) not in (FOOT, SHARED):
        return None
    # From the front the LiDAR does not see how long the thing is. The whole piece that may be used is opened, and Nav2
    # goes back to the pavement as soon as it can, because the road is dearer.
    least = max(2.5, float(np.dot(ahead, along))+1.0)
    for side in (1, -1):
        kerbs, length = [], None
        for forward in np.arange(0.0, LONGEST+0.01, 0.25):
            kinds = [(ground.at(*p), ground.quiet(*p)) for p in
                     (start+along*forward+across*side*o for o in np.arange(0.2, 3.0+ROOM, 0.1))]
            edge = next((k for k, (kind, _) in enumerate(kinds) if kind == ROADWAY), None)
            if edge is None or edge > 28 or not all(quiet for _, quiet in kinds[edge:edge+int(ROOM/0.1)]):
                break
            kerbs.append(0.2+0.1*edge)
            if ground.at(*(start+along*forward)) in (FOOT, SHARED):
                length = float(forward)
        if length is not None and length >= least:
            return dict(start=tuple(start), end=tuple(start+along*length), side=side, kerb=float(min(kerbs)),
                        down=tuple(start+across*side*(kerbs[0]+DOWN)),
                        beside=tuple(start+along*(length-0.8)+across*side*(kerbs[0]+DOWN)), cut=float(np.dot(at-start, along)),
                        free=float(np.dot(ahead, along)))
    return None


def place(way, x, y):
    """(metres from the start of the way round, metres into the road: negative on the pavement)."""
    c, s = math.cos(way['yaw']), math.sin(way['yaw'])
    dx, dy = x-way['x'], y-way['y']
    return c*dx+s*dy, way['side']*(-s*dx+c*dy)-way['kerb']


def roomiest(x, y, heading, cost, reach=0.8, step=0.05):
    """The place beside (x, y), across the heading, with most room around: see way_up for cost(x, y).

    The map and the street differ by some centimetres: waiting on the line of the route, 47 cm from a wall, Nico
    could not turn to go down to the road."""
    places = [(cost(x, y), 0.0, x, y)]
    for side in (1, -1):
        for d in np.arange(step, reach+step/2, step):
            px, py = x-side*d*math.sin(heading), y+side*d*math.cos(heading)
            value = cost(px, py)
            if value > 99:  # what is behind a wall or a kerb does not count
                break
            places.append((value, d, px, py))
    return min(places)[2:]


def heading_at(points, x, y):
    """Direction of the stretch of a route that is nearest to (x, y)."""
    best = math.inf, 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        long = math.dist((ax, ay), (bx, by))
        if long < 0.05:
            continue
        t = min(1.0, max(0.0, ((x-ax)*(bx-ax)+(y-ay)*(by-ay))/long**2))
        best = min(best, (math.dist((x, y), (ax+t*(bx-ax), ay+t*(by-ay))), math.atan2(by-ay, bx-ax)))
    return best[1]


def course_at(points, x, y, far=2.5):
    """Direction from the place of a route nearest to (x, y) to the one that is far metres later.

    After a corner there may be a stretch of one metre that is 14 degrees askew: with heading_at Nico took it as the
    direction of the pavement, went straight along it through a narrow place and stepped down the kerb."""
    best = math.inf, 0, 0.0
    for k, ((ax, ay), (bx, by)) in enumerate(zip(points, points[1:])):
        long = math.dist((ax, ay), (bx, by))
        if long > 0:
            t = min(1.0, max(0.0, ((x-ax)*(bx-ax)+(y-ay)*(by-ay))/long**2))
            best = min(best, (math.dist((x, y), (ax+t*(bx-ax), ay+t*(by-ay))), k, t))
    _, k, t = best
    here = [a+t*(b-a) for a, b in zip(points[k], points[k+1])]
    place, left = here, far
    for end in points[k+1:]:
        step = math.dist(place, end)
        if step >= left:
            place = [a+left/step*(b-a) for a, b in zip(place, end)]
            break
        place, left = end, left-step
    if math.dist(here, place) < 0.5:
        return heading_at(points, x, y)
    return math.atan2(place[1]-here[1], place[0]-here[0])


def free_across(x, y, heading, cost, reach, step=0.05):
    """Where the centre of the body can be on the line across the heading through (x, y): [(from, to)], metres to the left."""
    c, s, runs = math.cos(heading), math.sin(heading), [[]]
    for d in np.arange(-reach, reach+step/2, step):
        if cost(x-s*d, y+c*d) < 99:
            runs[-1].append(float(d))
        elif runs[-1]:
            runs.append([])
    return [(r[0], r[-1]) for r in runs if r]


def gap_axis(x, y, heading, cost, reach=0.5):
    """The middle of the narrowest place from (x, y) to a metre ahead, or None: from there it is passed straight.

    See way_up for cost(x, y)."""
    c, s, best = math.cos(heading), math.sin(heading), None
    for ahead in np.arange(-0.2, 1.01, 0.1):
        px, py = x+c*ahead, y+s*ahead
        for a, b in sorted(free_across(px, py, heading, cost, reach), key=lambda r: max(r[0], -r[1], 0.0))[:1]:
            if best is None or b-a < best[0]-0.01:
                best = b-a, (px-s*(a+b)/2, py+c*(a+b)/2)
    return best and best[1]


NARROW = 0.25  # metres that the centre of the body has from side to side: a gap of 65 cm or less
RUN_UP = 1.6  # metres before the gap where it starts to go straight to it
BEYOND = 0.65  # metres after it: the whole body is out


def in_a_gap(x, y, heading, cost):
    """Whether the body, with its centre at (x, y), is in a narrow gap or its nose in it. Nothing free is not a gap: it is cut."""
    c, s = math.cos(heading), math.sin(heading)
    for ahead in np.arange(-0.5, 1.01, 0.1):
        runs = free_across(x+c*ahead, y+s*ahead, heading, cost, 0.8)
        if runs and max(b-a for a, b in runs) <= NARROW+0.01:
            return True
    return False


def line_up(pose, heading, cost, far=4.0, road=lambda x, y: False):
    """The place to start from to go straight through a narrow gap, or None if there is none ahead.

    pose: x, y, yaw. heading: of the route. road(x, y): whether it is road; between a post and a wall it can measure both
    sides, and the person walks further from the cars than between the post and the kerb. The planner knows the body but reaches the gap at the last moment, 20 to 30
    degrees askew, with 2 cm at each side: the dog of Gazebo, which sways, got jammed there.
    Returns (x, y of the place, x, y of the gap). The place is (pose) itself if Nico can already start from it."""
    c, s, gap = math.cos(heading), math.sin(heading), None
    for ahead in np.arange(0.6, far, 0.1):
        px, py = pose[0]+c*ahead, pose[1]+s*ahead
        runs = free_across(px, py, heading, cost, 0.8)
        if not runs:
            if gap:
                break
            continue
        beside = [any(road(px-s*d, py+c*d) for d in (r[0]-0.35, r[1]+0.35)) for r in runs]
        a, b = max(zip(runs, beside), key=lambda r: (round(r[0][1]-r[0][0]-0.2*r[1], 1), -abs(r[0][0]+r[0][1])))[0]
        if max(r[1]-r[0] for r in runs) > NARROW+0.01:
            if gap:
                break  # the end of the first one
        elif gap is None or b-a < gap[0]-0.01:
            gap = b-a, (a+b)/2, ahead
    if gap is None:
        return None
    _, side, ahead = gap

    def axis(d):
        return pose[0]+c*d-s*side, pose[1]+s*d+c*side
    lean = math.atan2(math.sin(pose[2]-heading), math.cos(pose[2]-heading))
    # Also what comes after it: it goes straight on until the whole body is out.
    if any(cost(*axis(d)) >= 99 for d in np.arange(max(0.0, ahead-RUN_UP), ahead+BEYOND+0.01, 0.1)):
        return None
    # From 1.3 m before, it can get to an axis that is 20 cm aside; from nearer, less.
    if ahead <= RUN_UP+0.6 and abs(side) < min(0.2, 0.2*(ahead-0.3)) and abs(lean) < 0.35:
        return (*pose[:2], *axis(ahead))
    if ahead < RUN_UP+0.3:  # too late to go to the place before it
        return None
    # With a little more room than in the axis, which may be 30 cm from a wall: it would not turn there.
    return (*roomiest(*axis(ahead-RUN_UP), heading, cost, reach=0.15), *axis(ahead))


def gap_sides(points, lean, ahead, side):
    """(metres to the left of its middle, width) of a gap that the LiDAR sees, or None if it does not see both sides.

    points: Nx2 in the axes of the body. lean: yaw of the body from the direction of the gap. ahead, side: metres to
    where the gap should be, along that direction and to its left."""
    c, s = math.cos(lean), math.sin(lean)
    along, across = c*points[:, 0]-s*points[:, 1], s*points[:, 0]+c*points[:, 1]-side
    near = across[(np.abs(along-ahead) < 0.55) & (np.abs(across) < 0.6)]
    left, right = near[near > 0], near[near < 0]
    if len(left) == 0 or len(right) == 0:
        return None
    return side+(left.min()+right.max())/2, left.min()-right.max()


def straight_through(ahead, side, lean, speed=0.2):
    """(v, w) to go along the axis of a gap: see gap_sides. First it turns, and it goes on when it looks almost there.

    After the gap (ahead < -BEYOND) side may be another place across the pavement: beside a wall it cannot turn where it
    is, only little by little while it goes on."""
    after = ahead < -BEYOND
    most = 0.35 if ahead > 0.9 or after else 0.15  # radians that it may look aside to get to the axis
    turn = min(most, max(-most, 2.0*side))-lean
    v = speed if after or abs(turn) < 0.25 else speed/2 if ahead < 0.6 else 0.0
    return v, min(0.5, max(-0.5, 2.5*turn))


def back_to_axis(pose, axis, speed=0.15):
    """(v, w) to go backwards onto a line and end looking along it. pose and axis: x, y, yaw in the same frame."""
    dx, dy = pose[0]-axis[0], pose[1]-axis[1]
    left = -math.sin(axis[2])*dx+math.cos(axis[2])*dy  # metres to the left of the line
    lean = math.atan2(math.sin(pose[2]-axis[2]), math.cos(pose[2]-axis[2]))
    wanted = min(0.3, max(-0.3, 1.6*left))  # with the nose to the right, backwards goes to the left
    return -speed, min(0.4, max(-0.4, 2.0*(wanted-lean)))


def way_up(way, x, y, cost):
    """(x, y, yaw) on the pavement where Nico goes back up from (x, y) on the road, or None if it is still beside the thing.

    cost(x, y): from 0 to 100, for the centre of the body; it cannot be where it is 99 or more. Of the pavement it
    takes the strip with most room, not the line of the route: that one passed too near a wall. It goes up at a clear angle and turns when it is all up:
    along the kerb, with two legs on each side, the dog of Gazebo turned and fell."""
    along, depth = place(way, x, y)
    if depth < 0.1 or along < way['cut']+0.3:
        return None
    c, s = math.cos(way['yaw']), math.sin(way['yaw'])

    def pavement(a, inside):  # inside: metres from the kerb
        across = way['side']*(way['kerb']-inside)
        return way['x']+c*a-s*across, way['y']+s*a+c*across
    best = 99, None
    for inside in sorted(np.arange(0.45, 1.8, 0.1), key=lambda d: abs(d-way['kerb'])):
        end = pavement(along+1.0, inside)
        worst = max(cost(*pavement(a, inside)) for a in np.arange(along-0.2, along+1.9, 0.1))
        if worst < best[0] and all(cost(x+(end[0]-x)*k/20, y+(end[1]-y)*k/20) < 99 for k in range(1, 21)):
            best = worst, end
    return best[1] and (*best[1], way['yaw']-way['side']*math.radians(55))


def strip(ground, way):
    """Cells of the road that may be stepped on to go round it. way: a crossing of plan() with kind 'bypass'."""
    rows, columns = np.indices(ground.classes.shape, sparse=True)
    dx = ground.origin[0]+(columns+0.5)*ground.resolution-way['x']
    dy = ground.origin[1]-(rows+0.5)*ground.resolution-way['y']
    c, s = math.cos(way['yaw']), math.sin(way['yaw'])
    forward, side = c*dx+s*dy, way['side']*(-s*dx+c*dy)
    calm = np.zeros(ground.classes.shape, bool) if ground.calm is None else ground.calm
    # Behind the start too: Nico comes down there, and with the edge at 30 cm Nav2 would not go back to that place.
    return ((forward >= -0.9) & (forward <= way['length']+0.3) & (side > 0.0) & (side <= way['kerb']+ROOM)
            & (ground.classes == ROADWAY) & calm)


def kerb_height(points, reach=3.5, window=(-1.5, 2.5)):
    """Metres that the road is below the pavement, or None if it is not seen.

    points: Nx3 of the LiDAR in level axes, with the origin at the body: x along the pavement, y towards the road.
    window: metres of pavement that count; the kerb is lowered only at the crossing."""
    near = points[(points[:, 0] > window[0]) & (points[:, 0] < window[1]) & (points[:, 1] > 0.0) & (points[:, 1] < reach)
                  & (np.hypot(points[:, 0], points[:, 1]) > 0.45) & (points[:, 2] < 0.1)]
    bins = (near[:, 1]/0.1).astype(int)
    levels = {}
    for k in range(int(reach/0.1)):
        z = near[bins == k, 2]
        if len(z) >= 4:
            levels[k] = float(np.percentile(z, 30))
    if len(levels) < 8 or min(levels) > 8 or max(levels) < 18:
        return None
    # The largest fall between two places less than 60 cm apart: the slope of the pavement is not a kerb.
    fall = [a-b for i, a in levels.items() for j, b in levels.items() if 1 <= j-i <= 6]
    return max(0.0, max(fall))
