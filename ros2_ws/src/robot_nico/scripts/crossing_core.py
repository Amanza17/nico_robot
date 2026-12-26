"""ROS-independent crossing logic: moving-object tracks, risk and the crossing state machine."""
from collections import deque
import math

import numpy as np


class Track:
    def __init__(self, identifier, kind, position, time, height=None):
        self.id, self.kind = identifier, kind
        self.samples = [(time, position[0], position[1])]
        self.heights = [(time, height)] if height else []
        self.seen = time

    def add(self, position, time, height=None):
        self.samples = [s for s in self.samples if time - s[0] <= 1.5] + [(time, *position)]
        if height:
            self.heights = [s for s in self.heights if time - s[0] <= 1.5] + [(time, height)]
        self.seen = time

    @property
    def position(self):
        return self.samples[-1][1:]

    def mature(self):
        return len(self.samples) >= 4 and self.samples[-1][0] - self.samples[0][0] >= 0.5

    def velocity(self):
        if len(self.samples) < 2 or self.samples[-1][0] - self.samples[0][0] < 0.2:
            return 0.0, 0.0
        data = np.array(self.samples)
        t = data[:, 0] - data[:, 0].mean()
        return tuple(float(t @ data[:, i]/(t @ t)) for i in (1, 2))

    def steady(self):
        """It really travels: the straight-line fit leaves little compared with the way covered.

        Blobs of distant walls jump between LiDAR turns and would pass for fast objects."""
        data = np.array(self.samples)
        t = data[:, 0] - data[:, 0].mean()
        velocity = np.array(self.velocity())
        error = data[:, 1:] - data[:, 1:].mean(axis=0) - np.outer(t, velocity)
        travelled = math.hypot(*velocity)*(data[-1, 0]-data[0, 0])
        return len(data) >= 5 and math.sqrt((error**2).sum(axis=1).mean()) < 0.1*travelled

    def looming_time(self):
        """Seconds to contact from apparent growth alone; needs no distance estimate."""
        if len(self.heights) < 4 or self.heights[-1][0] - self.heights[0][0] < 0.5:
            return math.inf
        data = np.array(self.heights)
        t = data[:, 0] - data[:, 0].mean()
        rate = float(t @ data[:, 1]/(t @ t))
        return float(data[-1, 1])/rate if rate > 0.08*data[-1, 1] else math.inf


class Tracker:
    """Nearest-neighbour tracking of ground positions in a fixed frame."""

    def __init__(self, gate=2.5, forget=1.0):
        self.gate, self.forget = gate, forget
        self.tracks = []
        self.next_id = 1

    def update(self, detections, time):
        """detections: list of (kind, (x, y), apparent height or None)."""
        self.tracks = [t for t in self.tracks if 0 <= time - t.seen <= self.forget]
        pairs = []
        for i, track in enumerate(self.tracks):
            dt = time - track.seen
            vx, vy = track.velocity()
            px, py = track.position[0] + vx*dt, track.position[1] + vy*dt
            for j, (_, position, _) in enumerate(detections):
                distance = math.hypot(position[0]-px, position[1]-py)
                # A new track has no velocity yet: allow up to 15 m/s.
                if distance <= self.gate + (0 if track.mature() else 15*dt):
                    pairs.append((distance, i, j))
        used_tracks, used = set(), set()
        for _, i, j in sorted(pairs):
            if i in used_tracks or j in used:
                continue
            used_tracks.add(i)
            used.add(j)
            self.tracks[i].add(detections[j][1], time, detections[j][2])
        for j, (kind, position, height) in enumerate(detections):
            if j not in used:
                self.tracks.append(Track(self.next_id, kind, position, time, height))
                self.next_id += 1
        return self.tracks


class Yielding:
    """Vehicles that were seen arriving and have stopped short of the crossing.

    One that was never seen moving may simply be parked there, and says nothing about the traffic.
    The LiDAR counts too, because the car often stops outside the picture; there, only what was
    going faster than a runner is taken for a vehicle."""

    def __init__(self, reach=12.0, hold=1.5):
        self.reach, self.hold = reach, hold
        self.moving, self.since, self.fast = [], {}, set()

    def update(self, tracks, corridor, now):
        self.moving = [m for m in self.moving if now-m[0] < 20.0]
        stopped = {}
        for track in tracks:
            if not track.mature():
                continue
            speed, (px, py) = math.hypot(*track.velocity()), track.position
            lidar, key = track.kind == 'moving_object', (track.kind == 'moving_object', track.id)
            if lidar and speed >= 4.0 and track.steady():
                self.fast.add(key)
            if speed >= 1.0:
                if not lidar or key in self.fast:
                    self.moving.append((now, px, py))
            elif (speed < 0.5 and (not lidar or key in self.fast)
                  and 0.0 < corridor_distance(corridor, px, py) <= self.reach
                  and any(math.hypot(px-x, py-y) < 1.5 for _, x, y in self.moving)):
                stopped[key] = self.since.get(key, now)
        self.since = stopped
        return any(now-since >= self.hold for since in stopped.values())


def corridor_distance(corridor, px, py, half_width=2.0):
    x, y, yaw, length = corridor
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px-x, py-y
    along, side = c*dx + s*dy, -s*dx + c*dy
    return math.hypot(max(0.0, -along, along-length), max(0.0, abs(side)-half_width))


def assess_traffic(tracks, corridor, crossing_time, half_width=2.0, margin=1.5, runner=4.0):
    """Return the reasons not to cross. corridor = (x, y, yaw, length). runner: m/s that a person does not reach."""
    def distance(px, py):
        return corridor_distance(corridor, px, py, half_width)
    reasons = []
    for track in tracks:
        lidar = track.kind == 'moving_object'
        px, py = track.position
        vx, vy = track.velocity()
        speed = math.hypot(vx, vy)
        if not lidar and distance(px, py) <= 0.0:
            reasons.append('vehicle_in_crossing')
            continue
        if not track.mature():
            if not lidar:
                reasons.append('evaluating_vehicle')
            continue
        # LiDAR clusters carry no class: only something faster than a runner counts.
        if speed >= (runner if lidar else 0.7) and (not lidar or track.steady()):
            times = np.arange(0.0, crossing_time + 2.0, 0.2)
            if min(distance(px+vx*t, py+vy*t) for t in times) < margin:
                reasons.append('vehicle_approaching')
                continue
        if not lidar and track.looming_time() < crossing_time + 2.0:
            reasons.append('vehicle_approaching')
    return sorted(set(reasons))


# A behaviour tree may take the decision, but it can never overrule these.
VETO = ('red_light', 'signal_conflict', 'green_blinking', 'vehicle_in_crossing', 'vehicle_approaching')


class Cadence:
    """Whether the camera is being read often enough to find a crosswalk.

    A crosswalk is confirmed by FRAMES images less than GAP seconds apart. It comes into view about 3.4 m away and
    Nico stops 1.5 m before it: 2.2 s at 0.85 m/s, so 0.7 s per image. With slower images Nico
    would walk into the road (seen in Gazebo with the processor saturated).
    """
    FRAMES, GAP = 3, 0.7

    def __init__(self):
        self.times = []

    def add(self, now):
        if self.times and not 0 <= now-self.times[-1] < self.GAP:
            self.times = []
        self.times = [*self.times, now][-self.FRAMES:]

    def steady(self, now):
        return len(self.times) == self.FRAMES and now-self.times[-1] < self.GAP


def crossing_ahead(crossings, pose, side=1.5, turned=math.radians(75)):
    """(metres to the road, length) of the crossing of the route Nico is about to step on, or None.

    A corner without white lines cannot be seen, but the route knows that a road starts there."""
    x, y, yaw = pose
    found = []
    for c in crossings:
        cs, sn = math.cos(c['yaw']), math.sin(c['yaw'])
        dx, dy = c['x']-x, c['y']-y
        along, across = cs*dx+sn*dy, -sn*dx+cs*dy
        turn = yaw-c['yaw']
        limit = math.radians(45) if c.get('free') else turned  # nobody said that this one is going to be crossed
        if -0.5 <= along <= 6.0 and abs(across) <= side and abs(math.atan2(math.sin(turn), math.cos(turn))) <= limit:
            found.append((max(0.0, along), c['length']))
    return min(found, default=None)


def nose_to_road(crossing, pose, nose=0.42):
    """(metres from the nose to the road, how far it looks from straight across), on the side where the crossing begins."""
    turn = abs(math.atan2(math.sin(pose[2]-crossing['yaw']), math.cos(pose[2]-crossing['yaw'])))
    along = (crossing['x']-pose[0])*math.cos(crossing['yaw'])+(crossing['y']-pose[1])*math.sin(crossing['yaw'])
    return along-nose*math.cos(turn), turn


def at_its_kerb(crossing, pose, turning=False):
    """Whether it is time to stop and look at the crossing of a trip.

    Coming along the pavement, Nico stopped as soon as it was beside the road, looking 68 degrees away from the crossing:
    its camera could not see the light, and it waited for ever (Gazebo). The trip takes it to a place in front of the
    crossing and turns it there: it looks then. Before that, only if the nose is about to be over the road."""
    left, turn = nose_to_road(crossing, pose)
    return left <= 0.2 or (turn <= math.radians(35) and not turning)


def on_its_way(crossings, pose, turning=False, seen=None, reach=3.5):
    """Whether the trip is still taking Nico to its place in front of a crossing, whatever it looks at meanwhile.
    The same just after crossing: looking back for a moment, it waited for a green to cross again (Gazebo).

    seen: metres to the white lines that the camera sees, or None. With them almost under the nose it stops, whatever
    the map says."""
    for c in crossings:
        if not c.get('foot'):
            continue
        back = dict(x=c['x']+c['length']*math.cos(c['yaw']), y=c['y']+c['length']*math.sin(c['yaw']), yaw=c['yaw']+math.pi)
        near = math.dist(c['foot'], pose[:2]) <= reach
        if near and not at_its_kerb(c, pose, turning):
            turn = nose_to_road(c, pose)[1]
        elif c.get('landing') and math.dist(c['landing'], pose[:2]) <= reach and nose_to_road(back, pose)[0] > 0.2:
            turn = nose_to_road(back, pose)[1]
        else:
            continue
        return seen is None or seen > 0.8 or turn > math.radians(60)
    return False


def light_of(road, camera, ray, tall=0.0, aside=4.5):
    """Whether a light seen from camera = (x, y) in the direction ray belongs to the crossing road = (x, y, yaw, length).

    At a corner the light of the other street is also in the picture, and it is green when this one is red. The one of
    this crossing stands at the end of it, beside the white lines.
    tall: height in the image over the focal length. At that distance it must measure what a lamp does: a tree top of
    2.6 m, taken for a lamp without colour, kept Nico waiting for a green at a street without lights (Gazebo)."""
    c, s = math.cos(road[2]), math.sin(road[2])
    forward, left = c*ray[0]+s*ray[1], c*ray[1]-s*ray[0]
    dx, dy = camera[0]-road[0], camera[1]-road[1]
    left_to_go = max(1.0, road[3]+1.0-(c*dx+s*dy))
    return forward > 0.05 and abs(c*dy-s*dx+left*left_to_go/forward) <= aside and tall*left_to_go <= 1.2


def something_in_front(ranges, start, step, reach=2.0, half=math.radians(20), share=0.25):
    """Whether legs, a parked van... cover a good part of what the camera sees ahead. ranges: scan of the body, 0 = ahead."""
    front = [r for i, r in enumerate(ranges) if abs(math.remainder(start+i*step, 2*math.pi)) <= half]
    return bool(front) and sum(0.0 < r < reach for r in front) >= share*len(front)


class OnTheSpot:
    """Whether the robot is turning where it stands."""

    def __init__(self, window=0.6):
        self.window, self.poses = window, []

    def update(self, now, pose):
        self.poses = [(t, p) for t, p in self.poses if 0 < now-t <= self.window]+[(now, pose)]
        since, first = self.poses[0]
        spent = now-since
        turned = abs(math.atan2(math.sin(pose[2]-first[2]), math.cos(pose[2]-first[2])))
        return spent > 0.25 and turned > 0.15*spent and math.dist(first[:2], pose[:2]) < 0.15*spent


def road_ahead(crossings, pose, seen_from):
    """The same crossing as (x, y, yaw, length) in another frame, where the robot is at `seen_from`. Starts at the kerb.

    Returns (that crossing as the route has it, that), or (None, None)."""
    x, y, yaw = pose
    best = None
    for c in crossings:
        ahead = crossing_ahead([c], pose)
        if ahead is None or (best is not None and best[0] <= ahead[0]):
            continue
        cs, sn = math.cos(c['yaw']), math.sin(c['yaw'])
        dx, dy = c['x']-x, c['y']-y
        along, across = cs*dx+sn*dy, -sn*dx+cs*dy
        turned = seen_from[2]-(yaw-c['yaw'])
        cs, sn = math.cos(turned), math.sin(turned)
        best = (ahead[0], c, (seen_from[0]+cs*along-sn*across, seen_from[1]+sn*along+cs*across, turned, c['length']))
    return best[1:] if best else (None, None)


def crossing_near(crossings, pose, reach=15.0):
    """Whether either end of a known crossing is within reach metres of pose = (x, y, yaw)."""
    return any(min(math.hypot(c['x']+d*math.cos(c['yaw'])-pose[0], c['y']+d*math.sin(c['yaw'])-pose[1])
                   for d in (0.0, c['length'])) < reach for c in crossings)


def quiet_place(places, pose, reach=2.0):
    """Whether pose = (x, y, yaw) is in one of the places of the route that the map has far from any road."""
    return any(math.hypot(x-pose[0], y-pose[1]) <= reach for x, y in places)


class TurnAway:
    """In pseudo-guided mode, holding the joystick sideways or backwards at the kerb means 'not this way'.

    Forwards means nothing here: crossing always needs the offer and the A button."""

    def __init__(self, hold=0.8):
        self.hold, self.since = hold, None

    def update(self, now, at_kerb, direction):
        """direction = (forward, left). True once when it has been held long enough."""
        forward, left = direction
        if not at_kerb or not (left or forward < 0):
            self.since = None
            return False
        if self.since is None:
            self.since = now
        if now-self.since < self.hold:
            return False
        self.since = None
        return True


class CrossingFSM:
    """clear -> inspect -> waiting <-> ready -(person confirms)-> crossing -> clear.

    At the kerb the decision comes from the crosswalk tree (update(decision=(order, reason))), which compares
    the measurements in "facts". Without a tree, the same comparisons are made here."""

    def __init__(self, stop_distance=1.5, clear_time=3.0, inspect_timeout=40.0,
                 fresh_green=8.0, require_fresh_green=False, steady_green=3.0, default_length=10.0,
                 speed=0.6, min_half_fov=math.radians(55),
                 sensor_reach=10.0, road_speed=50/3.6, learn_green=False, person_decides=False):
        self.stop_distance, self.clear_time = stop_distance, clear_time
        self.inspect_timeout, self.fresh_green = inspect_timeout, fresh_green
        self.require_fresh_green, self.default_length = require_fresh_green, default_length
        self.speed, self.min_half_fov = speed, min_half_fov
        self.sensor_reach, self.road_speed = sensor_reach, road_speed
        self.learn_green, self.steady_green = learn_green, steady_green
        # Without a light and without seeing far: False, never cross; True, say so and let the person decide.
        self.person_decides = person_decides
        self.phase = 'clear'
        self.rearm = None
        self.reasons = []
        self.last_reason = '', -math.inf  # what was said last while waiting, and when
        self.light_only, self.light_time, self.no_lights_until = False, -math.inf, -math.inf
        self.origin = None
        self.unlit = False  # the map says that this crossing has no traffic light
        self.road = None  # the road of this crossing as the map has it, from kerb to kerb
        # Not a crossing: dict(side, kerb) to go down to the road beside a cut pavement and up again.
        # self.road is then the line along the pavement. See blocked_pavement.py.
        self.bypass, self.down, self.going_up = None, False, False
        self.after_bypass = False  # the last thing done was going round something
        self.facts = {}
        self.reset_evidence()

    def reset_evidence(self):
        self.light_seen = self.light_read = False  # there is one; its colour has been read
        self.looks, self.look, self.doubt_time = deque(maxlen=8), None, -math.inf  # did the last images show one?
        self.red_time = -math.inf
        self.last_red = self.before_green = -math.inf  # last red read, and the last one before this green
        self.green_since = None
        self.green_seen = None  # last green reading
        self.green_whole = False
        self.green_run = None  # since when it is green without losing sight of it
        self.green_length = None  # last complete green seen here
        self.lengths, self.edges = [], []
        self.raw, self.off_since, self.blinks, self.ending = None, None, [], None
        self.yielding = Yielding()
        self.clear_since = None
        self.ready_since = None
        self.old_go = False  # an order to cross that answered an earlier offer
        self.length = self.default_length

    def pavement(self):
        """Metres it can still walk and stop before stepping on the road."""
        return min(3.0, max(0.3, float(np.median(self.edges))-0.8)) if self.edges else 1.0

    def corridor(self):
        x, y, yaw, length = self.road or (*self.origin, self.length)
        if self.bypass:
            away = self.bypass['side']*(self.bypass['kerb']+0.9)
            x, y = x-math.sin(yaw)*away, y+math.cos(yaw)*away
        return x, y, yaw, length

    def danger(self, tracks):
        # Cars go slowly in these streets, and the LiDAR, which sees behind too, takes them for runners.
        narrow = dict(half_width=1.0, runner=2.0) if self.bypass else {}
        return assess_traffic(tracks, self.corridor(), self.crossing_time(), **narrow)

    def crossing_time(self):
        return self.length/self.speed

    def needed_reach(self):
        """Metres at which a car must be seen for the person to finish before it arrives."""
        return self.road_speed*(self.crossing_time()+self.clear_time)

    def far_side(self):
        """Metres of progress() at which the whole body is on the other pavement."""
        return self.length + (0.6 if self.road else 0.5)  # what the camera measures starts at the robot, not at the kerb

    def depth(self, side):
        """Metres into the road, when going round something."""
        return side*self.bypass['side']-self.bypass['kerb']

    def on_pavement(self, along, side=0.0):
        if self.bypass:
            return not self.down and self.depth(side) < -0.4
        # Until the nose is over the kerb: with permission, Nico still goes to the axis of the crossing and turns.
        return along < -0.45 if self.road else along < self.pavement()

    def progress(self, pose):
        """Metres along the crossing and to its left. Nico may have stopped askew: the map knows where the road goes."""
        x, y, yaw = self.road[:3] if self.road else self.origin
        dx, dy = pose[0]-x, pose[1]-y
        return (math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy)

    def near_crossing(self, now, observation):
        distance = observation.get('crosswalk_distance')
        if observation.get('crosswalk_confirmed'):
            return distance is None or distance <= self.stop_distance
        # A red and yellow skip 12 m away was read as a red light, with no crossing in the street (seen in Gazebo). On a
        # trip the road is a wall except in its crossings, so a light far from them is for somebody else.
        if now < self.no_lights_until or (observation.get('trip') and observation.get('crossing_near') is False):
            return False
        light = observation.get('signal_distance')
        return (observation.get('signal') in ('red', 'green', 'conflict')
                and light is not None and light <= 14.0)

    def blinking(self, observation, now):
        """Green, dark, green, dark: the green is about to end. Uses single frames, not the filtered colour."""
        raw = observation.get('raw_signal', observation.get('signal', 'unknown'))
        if raw == 'green' and self.off_since is not None:
            if 0.15 <= now-self.off_since <= 1.2:
                self.blinks.append(now)
            self.off_since = None
        elif raw == 'unknown' and self.raw == 'green':
            self.off_since = now
        elif raw in ('red', 'conflict'):
            self.off_since, self.blinks = None, []
        self.raw = raw
        self.blinks = [t for t in self.blinks if now-t < 3.0]
        if observation.get('blinking') or len(self.blinks) >= 2:
            self.ending = now
        # After blinking comes the red. Only a long steady green proves that it was a mistake.
        elif raw in ('red', 'conflict') or (self.ending is not None and now-self.ending > 8.0):
            self.ending = None
        return self.ending is not None

    def signal_reasons(self, observation, now):
        """Colour evidence; an unread traffic light is never treated as no traffic light."""
        signal = observation.get('signal', 'unknown')
        # A doubt about a light that the map does not have is not one: a lamp post blocked a zebra crossing for good, with
        # a driver giving way. A colour that is really read always counts.
        evidence = bool(observation.get('light_evidence')) and not self.unlit
        blinking = self.blinking(observation, now)
        # One image is judged several times, and on a busy computer it lasts over a second: count images, not time.
        stamp = observation.get('stamp') or now
        if stamp != self.look:
            self.look = stamp
            self.looks.append(False)
        self.looks[-1] |= evidence or signal != 'unknown'
        if self.looks[-1]:
            self.doubt_time = now
        if signal in ('red', 'green', 'conflict'):
            self.light_seen = self.light_read = True
        elif sum(self.looks) >= 3:  # not for a false positive of a moment: Nico waited for ever at a street without lights
            self.light_seen = True
        elif not self.light_read and not any(self.looks) and len(self.looks) == 8 and now-self.doubt_time > 8.0:
            self.light_seen = False  # it never gave a colour and it is not there any more
        if signal in ('red', 'conflict'):
            if signal == 'red' and self.green_since is not None and self.green_whole:
                length = self.green_seen-self.green_since
                if length > 4.0:  # shorter is a misreading, not a pedestrian green
                    self.green_length = length
            if signal == 'red' or self.green_since is None:
                self.green_since = None
            self.red_time = now
            if signal == 'red':
                self.last_red = now
            return ['red_light' if signal == 'red' else 'signal_conflict']
        if signal == 'green':
            if self.green_since is None:
                self.green_since, self.before_green = now, self.last_red
            if self.green_run is None or now-self.green_seen > 1.0:
                self.green_run = now
                self.green_whole = now-self.red_time < 3.0
            self.green_seen = now
            if blinking:
                return ['green_blinking']
            # A green that follows a red is new. Any other must be watched for a while: it might be blinking.
            if not self.green_whole and now-self.green_run < self.steady_green:
                return ['checking_green']
            # Its age counts from the last red: if somebody covered the light in between, the change was not seen.
            if self.require_fresh_green and now-self.before_green > self.fresh_green:
                return ['green_too_old']
            return self.green_reasons(now-self.green_since)
        if blinking:
            return ['green_blinking']
        # Unreadable for a moment: its age keeps counting, or an old green would look new again.
        return ['signal_unreadable'] if self.light_seen or evidence else []

    def green_reasons(self, age):
        """Is there time to reach the other side before it turns red?"""
        if not self.learn_green:
            return []
        if self.green_length is None:
            return ['measuring_green']
        needed = self.crossing_time()+1.0
        if needed > self.green_length:
            return ['green_too_short']
        return ['green_ending'] if age+needed > self.green_length else []

    def update(self, now, pose, observation, traffic, scan='', confirm=False, cancel=False, decision=None):
        """observation/traffic are None when stale. Returns a list of announcements.

        decision: None, or ('wait', reason), ('offer', '') or ('go', '') from the crosswalk tree."""
        say = []
        self.facts = dict(self.facts, sensors=0.0)
        if observation is None or traffic is None or pose is None:
            # Once on the road, stopping blindly is worse: LiDAR still guards the front.
            if self.phase not in ('crossing',):
                if self.phase in ('inspect', 'waiting', 'ready'):
                    if cancel and pose is not None:
                        self.phase, self.rearm = 'leaving', (*pose, 1.0)
                        return ['leaving']
                    self.phase, self.clear_since, self.ready_since = 'waiting', None, None
                    self.reasons = ['perception_lost']
                    if confirm:
                        say.append('perception_lost')
                return say
            if pose is None:
                return say
        if self.phase in ('clear', 'leaving'):
            return say + self._look_for_crossing(now, pose, observation)
        if self.phase == 'crossing':
            along, side = self.progress(pose)
            if self.bypass:
                self.down |= self.depth(side) > 0.1
            danger = [] if traffic is None else self.danger(traffic['tracks'])
            if not self.bypass and self.on_pavement(along) and observation is not None and not danger:
                # Still on the pavement: the light may change just after pressing A.
                danger = [x for x in self.signal_reasons(observation, now) if x in ('red_light', 'green_blinking')]
                if danger:
                    self.phase, self.clear_since, self.ready_since = 'waiting', None, None
                    self.reasons, self.edges, self.lengths = danger, [], []
                    self.origin = (*pose[:2], self.origin[2])
                    return danger
            if self.on_pavement(along, side) and danger:
                self.phase, self.clear_since, self.ready_since = 'waiting', None, None
                self.reasons, self.edges, self.lengths = danger, [], []  # it has moved since they were measured
                self.origin = (*pose[:2], self.origin[2])
                return ['danger_at_start']
            # On the road it does not stop to think: only the other pavement, or going back, ends the crossing.
            if self.bypass and self.down and self.depth(side) < -0.25:
                self.phase, self.after_bypass, self.rearm = 'clear', True, (*pose, 2.5)
                return ['back_up']
            if along >= self.far_side() or abs(side) > 4.0 or along < -(3.0 if self.road else 1.5):
                self.phase = 'clear'
                self.rearm, self.after_bypass = (pose[0], pose[1], pose[2], 2.5), bool(self.bypass)
                return ['crossed'] if along >= self.far_side() and not self.bypass else []
            if (self.bypass and self.down and not self.going_up and self.depth(side) < 1.2
                    # Really going up: beside something long Nav2 also heads for the pavement a little.
                    and self.bypass['side']*math.sin(pose[2]-self.road[2]) < -0.55):
                self.going_up = True
                return ['step_up']
            return say
        # Standing at the kerb.
        if self.bypass and not observation.get('bypass'):
            self.phase, self.rearm = 'clear', None  # the pavement is free again
            return say
        if cancel:
            self.phase = 'leaving'
            self.rearm = (*pose, 1.0)
            return ['leaving']
        if self.phase == 'inspect' and self.road and not observation.get('axis', True):
            # Read on the way here, when the camera did not know yet which crossing this is and any light counted. A tree
            # top read as green in three images became the light of a street without lights, and Nico never forgot it.
            observation = dict(observation, signal='unknown', raw_signal='unknown', light_evidence=False, blinking=False)
        if self.light_only:
            self.light_only = not observation.get('crosswalk_confirmed')
            if observation.get('signal', 'unknown') != 'unknown' or observation.get('light_evidence') or traffic.get('traffic_light'):
                self.light_time = now
            # The map has no crossing here and nothing like one is seen any more.
            if self.light_only and observation.get('crossing_near') is False and (
                    observation.get('trip') or now-self.light_time > 8.0):
                self.phase, self.no_lights_until = 'clear', now+20.0
                return say + ['false_light']
        if observation.get('crosswalk_distance') is not None:
            self.edges = self.edges[-40:]+[observation['crosswalk_distance']]
        if observation.get('crossing_length'):
            # The far edge is seen almost at eye level: one reading may be metres off.
            self.lengths = self.lengths[-40:]+[min(20.0, max(4.0, observation['crossing_length']))]
            self.length = float(np.median(self.lengths))
        if self.road:
            self.length = self.road[3]
        if traffic.get('traffic_light'):
            observation = dict(observation, light_evidence=True)
        reasons = [] if self.bypass else self.signal_reasons(observation, now)
        light_reasons = list(reasons)
        danger = self.danger(traffic['tracks'])
        yielding = self.yielding.update(traffic['tracks'], self.corridor(), now)
        if danger:
            self.clear_since = None
            reasons += danger
        else:
            self.clear_since = self.clear_since or now
            if now - self.clear_since < self.clear_time:
                reasons.append('watching_traffic')
        if observation.get('half_fov', 0.0) < self.min_half_fov:
            reasons.append('narrow_view')
        # Without a light, "I see no cars" only means something if they are visible in time,
        # unless a driver has already stopped to let us pass.
        short = not self.light_seen and not yielding and self.sensor_reach < self.needed_reach()
        if short and not self.person_decides and not self.bypass:
            reasons.append('short_sight')
        self.facts = self.measure(now, observation, danger, yielding, light_reasons)
        if self.phase == 'inspect':
            if (scan.startswith('complete') or scan.startswith('failed')
                    or now - self.started > self.inspect_timeout):
                self.phase = 'waiting'
            else:
                if confirm:
                    say.append('still_looking')
                self.reasons = ['inspecting']
                return say
        if decision is not None:
            order, why = decision
            reasons = [x for x in reasons if x in VETO] or ([why] if order == 'wait' else [])
        previous, self.reasons = self.reasons, reasons
        if reasons:
            if self.phase == 'ready':
                say.append('not_ready_anymore')
            self.phase, self.ready_since = 'waiting', None
            main = reasons[0]
            again = main == self.last_reason[0] and now-self.last_reason[1] < 4.0  # a detection that flickers
            if confirm or (main != 'watching_traffic' and not again
                           and (main not in previous or previous[0] == 'watching_traffic')):
                self.last_reason = main, now
                say.append(main)
            return say
        if self.phase != 'ready':
            self.phase, self.ready_since = 'ready', now
            self.old_go = decision is not None
            if self.bypass:
                return say + ['ready_bypass']
            return say + ['ready_green' if self.light_seen else 'ready_yield' if yielding
                          else 'ready_listen' if short else 'ready_no_light']
        # A press must answer the "ready" message, not an earlier situation.
        if decision is not None:
            self.old_go &= decision[0] == 'go'
            confirm = decision[0] == 'go' and not self.old_go
        if confirm and now - self.ready_since >= 0.5:
            self.phase = 'crossing'
            say.append('go_down' if self.bypass else 'go')
        return say

    def measure(self, now, observation, danger, yielding, light_reasons):
        """What the crosswalk tree compares. Numbers only, so that they can go straight to its scripts."""
        light = observation.get('signal', 'unknown') if not self.bypass else 'none'
        if not self.bypass and light not in ('red', 'green', 'conflict'):
            doubt = observation.get('light_evidence') and not self.unlit
            light = 'unknown' if self.light_seen or doubt else 'none'
        rule = [x for x in light_reasons if x in ('green_too_old', 'measuring_green', 'green_ending', 'green_too_short')]
        steady = light == 'green' and self.green_run is not None
        return dict(
            sensors=1.0, light=light, blinking=float(self.ending is not None),
            green_new=float(steady and self.green_whole), green_for=now-self.green_run if steady else 0.0,
            green_rule=rule[0] if rule else '', traffic=danger[0] if danger else '',
            clear_for=now-self.clear_since if self.clear_since is not None else 0.0,
            yielding=float(yielding), view_deg=math.degrees(observation.get('half_fov', 0.0)),
            sight_m=self.sensor_reach,
            # In a street where people on foot have priority Nico says that it does not see far and the person decides.
            needed_m=min(self.needed_reach(), self.sensor_reach) if self.person_decides or self.bypass
            else self.needed_reach())

    def _look_for_crossing(self, now, pose, observation):
        if self.rearm and (self.phase == 'leaving' or self.after_bypass or not observation.get('bypass')):
            x, y, yaw, distance = self.rearm
            along = math.cos(yaw)*(pose[0]-x) + math.sin(yaw)*(pose[1]-y)
            turned = abs(math.atan2(math.sin(pose[2]-yaw), math.cos(pose[2]-yaw))) > 1.0
            if self.phase == 'leaving':
                # The person chose not to cross: walking on into the road stops again.
                if along > 0.4:
                    self.rearm = None
                elif turned or math.hypot(pose[0]-x, pose[1]-y) > distance:
                    self.rearm, self.phase = None, 'clear'
                else:
                    return []
            elif math.hypot(pose[0]-x, pose[1]-y) > distance or turned and not self.after_bypass:
                self.rearm = None
            else:
                return []
        if not self.near_crossing(now, observation):
            self.phase = 'clear'
            return []
        self.phase, self.started, self.origin = 'inspect', now, tuple(pose)
        self.last_reason = '', -math.inf
        self.light_only, self.light_time = not observation.get('crosswalk_confirmed'), now
        self.reset_evidence()
        self.road, self.unlit = observation.get('road'), bool(observation.get('unlit'))
        # The map has a light here: not finding it with the camera does not mean that there is none.
        self.light_seen = self.light_read = bool(observation.get('lit'))
        self.bypass, self.down, self.going_up = observation.get('bypass') if self.road else None, False, False
        self.after_bypass = False
        if self.road:
            self.length = self.road[3]
        self.reasons = ['inspecting']
        if self.bypass:
            return ['found_bypass']
        if observation.get('from_route'):
            return ['found_corner']
        return ['found_light' if not observation.get('crosswalk_confirmed') else 'found_crosswalk']
