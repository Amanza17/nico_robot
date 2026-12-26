"""Turn a street route into a route on foot: along pavements, stepping on a road only at a crossing.

OSRM gives the axis of the street, which is the middle of the road. The map generator says what every cell is
(walkable.npz) and here the cheapest way on foot is searched. No ROS."""
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

OTHER, FOOT, CROSSING, SHARED, ROADWAY, BLOCKED = range(6)  # as in map_creator/main.py
# Price of a metre. A crossing also costs CROSSING_PRICE, so that Nico walks a little to cross less.
PRICE = {OTHER: 8.0, FOOT: 1.0, SHARED: 12.0}  # SHARED: streets without pavement and car parks
CROSSING_PRICE = 15.0
# A corner without a zebra crossing, where nobody has to stop: only if avoiding it takes a longer detour than this.
# In the model of Loranca 118 of 135 of these corners have a 14 cm step; none of the zebra crossings has it.
CORNER_PRICE = 250.0
MARKED = 130  # crossings of the map generator that cost less are drawn on the road
ESCAPE_PRICE = 40.0  # already standing on the road: the shortest way to the pavement
# Going round something that cuts the pavement by the road: only if any other way is this much longer.
BYPASS_PRICE = 150.0
GATE_PRICE = 50.0  # it may be closed, and a fenced place is not a short cut if the street also gets there
LOWERED = 25.0  # metres to look for a crossing, where the kerb is lowered; elsewhere it is a 14 cm step
KERB = 1.3  # metres before and after the road where a leg of the route ends


class NoWalkway(Exception):
    pass


class Ground:
    def __init__(self, classes, resolution, origin, crs='', crossings=(), unlit=(), calm=None, gates=None, lit=()):
        """origin: (x, y) of the north-west corner; row 0 is the northernmost.

        crossings: (x, y, x, y, cost) from pavement to pavement. A road is only stepped on along one of them.
        unlit: for each one, whether OpenStreetMap says that it has no traffic light.
        lit: whether it says that it has one. With neither, it is not known.
        calm: the cells of road where people on foot have priority (living_street).
        gates: the cells where a fence is open."""
        self.calm, self.gates = calm, gates
        self.crossings = np.asarray(crossings, float).reshape(-1, 5)
        self.unlit = list(unlit) if len(unlit) else [False]*len(self.crossings)
        self.lit = list(lit) if len(lit) else [False]*len(self.crossings)
        self.classes, self.resolution = np.asarray(classes), float(resolution)
        self.origin, self.crs = tuple(map(float, origin)), str(crs)

    @classmethod
    def load(cls, path):
        with np.load(Path(path), allow_pickle=False) as data:
            return cls(data['classes'], data['resolution'], data['origin'], data['crs'], data['crossings'],
                       data['unlit'] if 'unlit' in data else (), data['calm'] if 'calm' in data else None,
                       data['gates'] if 'gates' in data else None, data['lit'] if 'lit' in data else ())

    def cell(self, x, y):
        return int((self.origin[1]-y)//self.resolution), int((x-self.origin[0])//self.resolution)

    def point(self, row, column):
        return (self.origin[0]+(column+0.5)*self.resolution, self.origin[1]-(row+0.5)*self.resolution)

    def at(self, x, y):
        row, column = self.cell(x, y)
        inside = 0 <= row < self.classes.shape[0] and 0 <= column < self.classes.shape[1]
        return int(self.classes[row, column]) if inside else OTHER

    def quiet(self, x, y):
        row, column = self.cell(x, y)
        inside = 0 <= row < self.classes.shape[0] and 0 <= column < self.classes.shape[1]
        return bool(self.calm is not None and inside and self.calm[row, column])

    def disc(self, x, y, radius):
        rows, columns = np.indices(self.classes.shape, sparse=True)
        row, column = self.cell(x, y)
        return (rows-row)**2+(columns-column)**2 <= (radius/self.resolution)**2

    def lowered_kerbs(self, x, y):
        """(distance, point) of the ends of the crossings near somebody standing on the road."""
        ends = [tuple(p) for c in self.crossings for p in (c[:2], c[2:4])]
        return sorted((math.dist((x, y), p), p) for p in ends
                      if math.dist((x, y), p) <= LOWERED and self.at(*p) in (FOOT, SHARED))

    def way_out(self, x, y):
        """Metres from somebody standing on the road to the pavement, by a lowered kerb if there is one."""
        kerbs = self.lowered_kerbs(x, y)
        if kerbs:
            return kerbs[0][0]
        safe = np.isin(self.classes, (FOOT, SHARED))
        if not safe.any():
            return math.inf
        rows, columns = np.nonzero(safe)
        row, column = self.cell(x, y)
        return float(np.hypot(rows-row, columns-column).min())*self.resolution


def prices(ground):
    price = np.full(ground.classes.shape, np.inf)
    for kind, value in PRICE.items():
        price[ground.classes == kind] = value
    # Away from the kerb and from the walls when there is room.
    edge = distance_transform_edt(~np.isin(ground.classes, (ROADWAY, BLOCKED)), sampling=ground.resolution)
    price *= 1.0+1.5*np.clip(1.0-edge/0.9, 0.0, 1.0)
    if ground.gates is not None:
        price[ground.gates] += GATE_PRICE/max(0.2, ground.resolution)  # fences are drawn 20 cm thick
    return price


def cheapest(price, links, start, goals, resolution):
    """The cells to the first of the goals that can be reached. links: (cell, cell, price), the crossings.

    Only the cells where one can walk go into the graph: with all of them a trip of 850 m took 750 MB."""
    height, width = price.shape
    cells = np.flatnonzero(np.isfinite(price))
    index = np.full(height*width, -1, np.int32)
    index[cells] = np.arange(len(cells), dtype=np.int32)
    index = index.reshape(height, width)
    rows, columns, weights = [], [], []
    for dr, dc in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = (slice(0, height-dr), slice(max(0, -dc), width-max(0, dc)))
        b = (slice(dr, height), slice(max(0, dc), width-max(0, -dc)))
        cost = (price[a]+price[b])/2*math.hypot(dr, dc)*resolution
        good = np.isfinite(cost)
        rows.append(index[a][good])
        columns.append(index[b][good])
        weights.append(cost[good])
    for one, other, cost in links:
        rows.append([index[one]])
        columns.append([index[other]])
        weights.append([cost])
    graph = coo_matrix((np.concatenate(weights), (np.concatenate(rows), np.concatenate(columns))),
                       shape=(len(cells),)*2).tocsr()
    del rows, columns, weights
    source = index[start]
    distance, previous = dijkstra(graph, directed=False, indices=source, return_predecessors=True)
    goals = index[goals]
    reached = np.isfinite(distance[goals])
    if not reached.any():
        raise NoWalkway('No pavement or crossing leads to the destination')
    path = [int(goals[reached.argmax()])]
    while path[-1] != source:
        path.append(previous[path[-1]])
    return [divmod(int(cells[i]), width) for i in reversed(path)]


def simplify(points, tolerance):
    """Douglas-Peucker."""
    if len(points) < 3:
        return points
    p = np.array(points)
    a, b = p[0], p[-1]
    length = math.hypot(*(b-a))
    d = (np.abs((b[0]-a[0])*(p[:, 1]-a[1])-(b[1]-a[1])*(p[:, 0]-a[0]))/length if length > 0
         else np.hypot(*(p-a).T))
    far = int(d.argmax())
    if d[far] <= tolerance:
        return [points[0], points[-1]]
    return simplify(points[:far+1], tolerance)[:-1]+simplify(points[far:], tolerance)


def far_from_traffic(ground, points, least=5.0, step=1.0):
    """Places along points, one each step metres, with nothing where cars go within least metres.

    A zebra crossing is always beside a road: what the camera takes for one there is not (sunny slabs, in Gazebo)."""
    open_to_cars = np.isin(ground.classes, (ROADWAY, CROSSING, SHARED))
    away = distance_transform_edt(~open_to_cars)*ground.resolution if open_to_cars.any() else None
    places = []
    for (x, y), (u, v) in zip(points, points[1:]):
        for t in np.linspace(0.0, 1.0, max(2, math.ceil(math.dist((x, y), (u, v))/step)+1)):
            place = x+t*(u-x), y+t*(v-y)
            row, column = ground.cell(*place)
            inside = 0 <= row < ground.classes.shape[0] and 0 <= column < ground.classes.shape[1]
            if inside and (away is None or away[row, column] > least):  # outside of the map nothing is known
                places.append((round(float(place[0]), 1), round(float(place[1]), 1)))
    return list(dict.fromkeys(places))


def beside_the_road(ground, edge, yaw):
    """The place of the pavement in front of a crossing, in its axis: from there it is crossed straight. None if there is no room.

    edge: where the road begins. yaw: from the pavement to the road."""
    def at(d):
        return edge[0]-d*math.cos(yaw), edge[1]-d*math.sin(yaw)
    room = 0.3
    while room < 1.6 and ground.at(*at(room+0.1)) not in (BLOCKED, ROADWAY, CROSSING):
        room += 0.1
    # In the middle of a narrow pavement; never with the nose over the road.
    return at(min(max(room/2, 0.55), 0.8)) if room >= 0.8 else None


def plan(ground, start, goal, door=None, max_leg=40.0, ways_round=(), short=0.0):
    """Returns dict(points, crossings, metres by kind of ground, short). start, goal and door in the frame of the map.

    goal is where the street route ends and door the address itself: they decide the side of the street.
    ways_round: see blocked_pavement.py. They come out as crossings with kind 'bypass'.
    short: if nothing leads to the pavement of the destination (inside a closed fence), how many metres before it may
    end. The one returned is the distance from the end to the destination in that case, or 0."""
    price = prices(ground)
    first = ground.cell(*start)
    if not (0 <= first[0] < price.shape[0] and 0 <= first[1] < price.shape[1]):
        raise NoWalkway('Nico is outside the map')
    links, escape = [], not np.isfinite(price[first])
    if escape:  # on the road or beside a wall
        kerbs = ground.lowered_kerbs(*start)[:4]
        for away, kerb in kerbs:
            links.append((first, ground.cell(*kerb), ESCAPE_PRICE*away))
        if not kerbs:
            price[ground.disc(*start, ground.way_out(*start)+1.5) & (ground.classes == ROADWAY)] = ESCAPE_PRICE
        price[first] = ESCAPE_PRICE
    # The last point is where OSRM leaves the street, normally in the middle of the road.
    rows, columns = np.nonzero(np.isin(ground.classes, (FOOT, SHARED)))
    if not len(rows):
        raise NoWalkway('There is no pavement in the map')
    row, column = ground.cell(*goal)
    away = np.hypot(rows-row, columns-column)*ground.resolution
    if away.min() > 40.0:
        raise NoWalkway('There is no pavement near the destination')
    near = away < (away.min()+1e-6 if door is None else max(12.0, away.min()+1.0))
    if door is not None:
        row, column = ground.cell(*door)
        away = np.hypot(rows-row, columns-column)*ground.resolution
    order = np.array([np.argmin(np.where(near, away, np.inf))])
    if short:
        others = np.flatnonzero(away <= away[order[0]]+short)
        order = np.append(order, others[np.argsort(away[others], kind='stable')])
    lasts = rows[order], columns[order]
    plain = {}  # of each crossing, by its ends
    for (x, y, u, v, cost), *lights in zip(ground.crossings, ground.unlit, ground.lit):
        ends = ground.cell(x, y), ground.cell(u, v)
        plain[frozenset(ends)] = tuple(map(bool, lights))
        if all(0 <= r < price.shape[0] and 0 <= c < price.shape[1] and np.isfinite(price[r, c]) for r, c in ends):
            links.append((*ends, CROSSING_PRICE+cost/10.0+2.0*math.dist((x, y), (u, v))
                          + (0.0 if cost < MARKED else CORNER_PRICE)))
    round_it = []
    for way in ways_round:
        ends = ground.cell(*way['start']), ground.cell(*way['end'])
        if ends[0] != ends[1] and all(np.isfinite(price[c]) for c in ends):
            round_it.append(way)
            links.append((*ends, BYPASS_PRICE+2.0*math.dist(way['start'], way['end'])))
    cells = cheapest(price, links, first, lasts, ground.resolution)
    last = int(lasts[0][0]), int(lasts[1][0])
    missing = 0.0 if math.dist(cells[-1], last)*ground.resolution < 2.0 else math.dist(ground.point(*cells[-1]), door or goal)
    # Fill in the crossings, which are a single step of the search.
    track, kinds = [], []
    for k, cell in enumerate(cells):
        if k and max(abs(cell[0]-cells[k-1][0]), abs(cell[1]-cells[k-1][1])) > 1:
            a, b = ground.point(*cells[k-1]), ground.point(*cell)
            parts = max(2, math.ceil(math.dist(a, b)/ground.resolution))
            for n in range(1, parts):
                track.append((a[0]+(b[0]-a[0])*n/parts, a[1]+(b[1]-a[1])*n/parts))
                kinds.append(ROADWAY if escape and k == 1 else CROSSING)
        track.append(ground.point(*cell))
        kinds.append(int(ground.classes[cell]))
    steps = [0.0]
    for a, b in zip(track, track[1:]):
        steps.append(steps[-1]+math.dist(a, b))
    metres = {}
    for k in range(1, len(track)):
        metres[kinds[k]] = metres.get(kinds[k], 0.0)+steps[k]-steps[k-1]

    # Runs of cells on the road.
    runs, k = [], 0
    while k < len(kinds):
        if kinds[k] == CROSSING:
            end = k
            while end+1 < len(kinds) and kinds[end+1] == CROSSING:
                end += 1
            if steps[end]-steps[k] >= 2.0:
                runs.append((k, end))
            k = end
        k += 1

    def index_at(distance):
        return int(np.searchsorted(steps, distance))

    fixed, crossings, down = [0], [], {}
    for a, b in runs:
        before = max(fixed[-1], index_at(steps[a]-KERB))
        after = min(len(track)-1, index_at(steps[b]+KERB))
        fixed += [before, after]
        (x, y), (u, v) = track[a], track[b]
        ends = [min((math.dist(p, ground.point(*c)), sorted(e)) for e in plain for c in e) for p in ((x, y), (u, v))] if plain else []
        same = len(ends) == 2 and max(d for d, _ in ends) < 3.0 and ends[0][1] == ends[1][1]
        way = next((w for w in round_it if math.dist(w['start'], (x, y)) < 1.0 and math.dist(w['end'], (u, v)) < 1.0), None)
        unlit, lit = plain[frozenset(ends[0][1])] if same else (False, False)
        crossings.append(dict(x=x, y=y, yaw=math.atan2(v-y, u-x), length=math.dist((x, y), (u, v)), unlit=unlit, lit=lit))
        if way:
            crossings[-1].update(kind='bypass', side=way['side'], kerb=way['kerb'], unlit=True, lit=False)  # nobody puts a light there
            if way.get('down'):
                crossings[-1].update(cut=way['cut'], free=way['free'], down=tuple(way['down']), beside=tuple(way['beside']))
                down[before] = [tuple(way['down']), tuple(way['beside'])]
        else:
            yaw = crossings[-1]['yaw']
            foot, landing = beside_the_road(ground, (x, y), yaw), beside_the_road(ground, (u, v), yaw+math.pi)
            if foot and landing:
                crossings[-1].update(foot=foot, landing=landing)
                down[before] = [foot, landing]
    fixed.append(len(track)-1)
    points = [track[0]]
    for a, b in zip(fixed, fixed[1:]):
        if b <= a:
            continue
        leg = [track[a], *down[a], track[b]] if a in down else simplify(track[a:b+1], 0.8)
        for p, q in zip(leg, leg[1:]):
            parts = max(1, math.ceil(math.dist(p, q)/max_leg))
            for n in range(1, parts+1):
                points.append((p[0]+(q[0]-p[0])*n/parts, p[1]+(q[1]-p[1])*n/parts))
    return dict(points=points, crossings=crossings, metres=metres, track=track, short=missing)
