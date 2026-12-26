"""ROS-independent motion arbitration: ring decoding, stop latch and collision envelope."""
import math
import time

import numpy as np

EVENTS = ('stop', 'confirm', 'cancel', 'mode', 'describe')


def stopwatch(node):
    """Seconds for timeouts: simulated time in Isaac, monotonic time on the real robot.

    Isaac runs slower than real time, so wall-clock timeouts would expire early there. On the
    robot, the system clock may jump when it synchronises, so it is not used for timeouts.
    """
    if node.get_parameter('use_sim_time').value:
        return lambda: node.get_clock().now().nanoseconds/1e9
    return time.monotonic


class RingDecoder:
    """Turn Joy samples into button-press events and a held direction."""

    def __init__(self, layout, functions):
        self.layout = layout
        self.functions = functions  # button name -> event
        self.pressed = set()

    def decode(self, axes, buttons):
        """Return (events, (left, forward)). Raises ValueError on another device."""
        if len(buttons) != self.layout['num_buttons'] or len(axes) < 2:
            raise ValueError('Joy message does not match the calibrated ring')
        now = {name for name, spec in self.layout['buttons'].items() if buttons[spec['index']]}
        events = [self.functions[name] for name in sorted(now - self.pressed)
                  if name in self.functions]
        self.pressed = now
        # Stop always wins over anything pressed at the same time.
        if 'stop' in events:
            events = ['stop']

        def side(spec, positive):
            value = axes[spec['index']]
            if not math.isfinite(value) or abs(value) < 0.5:
                return 0
            return 1 if value * spec[positive] > 0 else -1
        horizontal, vertical = self.layout['axes']['horizontal'], self.layout['axes']['vertical']
        return events, (side(horizontal, 'left'), side(vertical, 'up'))


class MotionState:
    """Who may drive: 'auto' (missions), 'guided' (ring direction) or 'none'."""

    HOLD_PHASES = ('inspect', 'waiting', 'ready', 'blind')

    def __init__(self, require_ring=False, require_crossing=False,
                 ring_timeout=0.7, crossing_timeout=1.0):
        self.require_ring = require_ring
        self.require_crossing = require_crossing
        self.ring_timeout = ring_timeout
        self.crossing_timeout = crossing_timeout
        self.estop = False
        self.stop_time = -math.inf
        self.stop_reason = ''
        self.mode = 'auto'
        self.ring_time = None
        self.phase = None
        self.phase_time = -math.inf
        self.direction = (0, 0)

    def ring_alive(self, now):
        return self.ring_time is not None and now - self.ring_time <= self.ring_timeout

    def ring_sample(self, direction, now):
        self.ring_time = now
        self.direction = direction

    def set_phase(self, phase, now):
        self.phase, self.phase_time = phase, now

    def stop(self, reason, now):
        """Latch a stop. Repeated stops never release it."""
        fresh = not self.estop
        self.estop, self.stop_time = True, now
        if fresh:
            self.stop_reason = reason
        return fresh

    def watchdog(self, now):
        """Losing a ring that was in use latches a stop; returns True when it just did."""
        if self.ring_time is not None and not self.ring_alive(now) and not self.estop:
            return self.stop('ring_lost', now)
        return False

    def event(self, name, now):
        """Apply an event and return the outward event other nodes should act on."""
        if name == 'stop':
            return 'stop' if self.stop('user', now) else None
        if name == 'confirm':
            if not self.estop:
                return 'confirm'
            # A nervous double press must not restart the robot.
            if now - self.stop_time < 0.5:
                return None
            if (self.ring_time is not None or self.require_ring) and not self.ring_alive(now):
                return None
            self.estop, self.stop_reason = False, ''
            return 'resume'
        if name == 'mode':
            self.mode = 'auto' if self.mode == 'guided' else 'guided'
            return 'mode_' + self.mode
        if name in ('guided', 'auto'):  # asked by voice: not a toggle
            return self.event('mode', now) if self.mode != name else None
        return name if name in EVENTS else None

    def blocked_by(self, now):
        if self.estop:
            return 'estop'
        if self.require_ring and not self.ring_alive(now):
            return 'ring_missing'
        if self.phase is not None or self.require_crossing:
            if self.phase is None or now - self.phase_time > self.crossing_timeout:
                return 'crossing_lost'
            if self.phase in self.HOLD_PHASES:
                return 'crossing_' + self.phase
        return ''

    def owner(self, now):
        return 'none' if self.blocked_by(now) else self.mode

    def direction_held(self, now):
        return self.direction if self.ring_alive(now) else (0, 0)


def _inside(points, half_length, half_width):
    return (np.abs(points[:, 0]) <= half_length) & (np.abs(points[:, 1]) <= half_width)


def driven(v, w, t, turning=math.inf):
    """(x, y, yaw) after t seconds at (v, w); after the first seconds, turning, it goes on straight."""
    arc = min(t, turning)
    yaw = w*arc
    x, y = (v*arc, 0.0) if abs(w) < 1e-3 else (v/w*math.sin(yaw), v/w*(1 - math.cos(yaw)))
    return x + v*(t-arc)*math.cos(yaw), y + v*(t-arc)*math.sin(yaw), yaw


def time_to_collision(points, v, w, half_length=0.42, half_width=0.22,
                      margin=0.08, horizon=1.5, step=0.1, side_margin=None, turning=math.inf):
    """First time the footprint driven at (v, w) touches a base-frame XY point. turning: see driven."""
    side_margin = margin if side_margin is None else side_margin
    if len(points) == 0 or (abs(v) < 1e-3 and abs(w) < 1e-3):
        return math.inf
    points = points[~_inside(points, half_length, half_width)]  # returns from the robot itself
    points = points[np.hypot(points[:, 0], points[:, 1]) < abs(v)*horizon + half_length + 0.5]
    if len(points) == 0:
        return math.inf
    # Points already inside the margin may stay there, but may not be hit.
    close = _inside(points, half_length + margin, half_width + side_margin)
    grow, grow_side = np.where(close, 0.0, margin), np.where(close, 0.0, side_margin)
    for i in range(1, int(round(horizon/step)) + 1):
        t = i*step
        x, y, yaw = driven(v, w, t, turning)
        dx, dy = points[:, 0] - x, points[:, 1] - y
        px = math.cos(yaw)*dx + math.sin(yaw)*dy
        py = -math.sin(yaw)*dx + math.cos(yaw)*dy
        if np.any((np.abs(px) <= half_length + grow) & (np.abs(py) <= half_width + grow_side)):
            return t
    return math.inf


class MissionWatch:
    """Knows whether some navigation goal is alive, so nothing walks on behalf of a dead one."""

    def __init__(self):
        self.active = {}

    def update(self, action, identifiers):
        """identifiers: goals of that action still running. Returns 'new', 'over' or None."""
        before = set().union(*self.active.values()) if self.active else set()
        self.active[action] = set(identifiers)
        after = set().union(*self.active.values())
        if after-before:
            return 'new'
        return 'over' if before and not after else None


SQUEEZE_SPEED, SQUEEZE_MARGIN = 0.2, 0.03  # m/s and metres at each side
BACK_SPEED, BACK_ROOM = 0.15, 0.5  # m/s and metres that must be free behind
SQUEEZE_TURNING = 0.3  # seconds that a correction lasts
BODY = 0.175  # metres from the middle of the body to its side, with the legs, and 2 cm more
SQUEEZE_ROOM = 0.08  # with this much at the sides it goes where it was told
SQUEEZE_TURNS = (0.0, 0.1, -0.1, 0.2, -0.2, 0.3, -0.3)  # rad/s added to what was asked, the smallest first


def slim(points, half_length, half_width):
    """(half width, side margin) for a narrow place. If something is already nearer than that, up to where it is: with the
    wall at 21 cm no movement at all was allowed, not even away from it."""
    aside = np.abs(points[np.abs(points[:, 0]) < half_length, 1])
    aside = aside[aside > BODY]
    room = float(aside.min())-0.005 if len(aside) else math.inf
    return min(half_width, room), min(SQUEEZE_MARGIN, max(0.0, room-half_width))


def room_after(points, v, w, horizon, half_length=0.42, half_width=0.22, turning=math.inf):
    """Least distance from the body to a point during the second half of the horizon."""
    least = math.inf
    for t in (0.5*horizon, 0.75*horizon, horizon):
        x, y, yaw = driven(v, w, t, turning)
        dx, dy = points[:, 0] - x, points[:, 1] - y
        ahead = np.abs(math.cos(yaw)*dx + math.sin(yaw)*dy) - half_length
        aside = np.abs(math.cos(yaw)*dy - math.sin(yaw)*dx) - half_width
        least = min(least, float(np.hypot(np.maximum(ahead, 0.0), np.maximum(aside, 0.0)).min()))
    return least


def gap_ahead(points, half_length=0.42, half_width=0.22, reach=0.6, aside=0.8):
    """Whether the body fits between the points in front, straight or a little askew. In front of a wall it does not."""
    for yaw in (0.0, 0.15, -0.15, 0.3, -0.3, 0.45, -0.45):
        x = math.cos(yaw)*points[:, 0] + math.sin(yaw)*points[:, 1]
        y = math.cos(yaw)*points[:, 1] - math.sin(yaw)*points[:, 0]
        sides = np.sort(y[(x > half_length) & (x < half_length + reach) & (np.abs(y) < aside)])
        if np.diff(np.r_[-aside, sides, aside]).max() > 2*(half_width + SQUEEZE_MARGIN):
            return True
    return False


def boxed_in(points, **footprint):
    """Whether it has no room to turn in place, not even 20 degrees, to either side."""
    return all(time_to_collision(points, 0.0, w, margin=SQUEEZE_MARGIN, horizon=1.0, **footprint) <= 1.0 for w in (0.35, -0.35))


def back_off(points, v, w, half_length=0.42, half_width=0.22, horizon=1.5):
    """Backwards, always slowly and never with something in the half metre behind."""
    v = max(v, -BACK_SPEED)
    half_width, side_margin = slim(points, half_length, half_width)
    # The further, the narrower: askew in a gap, the wall that is beside further back is not behind.
    far = -half_length-points[:, 0]
    if not np.any((far > 0) & (far < BACK_ROOM) & (np.abs(points[:, 1]) < half_width+side_margin-0.35*far)):
        for turning in (math.inf, SQUEEZE_TURNING):  # see limit_velocity
            for turn in (w, 0.5*w, 0.0):
                if time_to_collision(points, v, turn, half_length, half_width, horizon=horizon, side_margin=side_margin,
                                     turning=turning) > horizon:
                    return v, turn, 'back'
    return 0.0, 0.0, 'obstacle'


def limit_velocity(points, v, w, stop_time=0.6, horizon=1.5, half_length=0.42, half_width=0.22):
    """Slow down before obstacles; still allow turning in place away from one."""
    footprint = dict(half_length=half_length, half_width=half_width)
    if v < 0:
        return back_off(points, v, w, **footprint)
    hit = time_to_collision(points, v, w, horizon=horizon, **footprint)
    if hit > horizon:
        return v, w, ''
    if hit > stop_time:
        scale = (hit - stop_time)/(horizon - stop_time)
        scale = max(0.3, scale)
        return v*scale, w*scale, 'slow'
    # A narrow place, like the 65 cm between a lamp post and a wall: slowly it needs less room at the sides,
    # and the same in front.
    if v > 0.05 and gap_ahead(points):
        slow = min(1.0, SQUEEZE_SPEED/v)
        thin, side_margin = slim(points, half_length, half_width)
        thin = dict(half_length=half_length, half_width=thin)
        # Who already goes slowly is measuring the gap (navigate_outdoor_route_server): if it fits, as asked. Always choosing
        # the turn with most room, Nico went on beside the wall for ever: to leave it, the tail has to get nearer first.
        if v <= SQUEEZE_SPEED and any(time_to_collision(points, v, w, horizon=horizon, side_margin=side_margin,
                                                        turning=turning, **thin) > horizon
                                      for turning in (math.inf, SQUEEZE_TURNING)):
            return v, w, 'squeeze'
        # The path may brush the post by a few centimetres; the LiDAR sees the real gap, so correct it a little. To get
        # straight again it turns for a moment: a turn held for the whole horizon would hit the wall with the tail.
        for turning in (math.inf, SQUEEZE_TURNING):
            best, room = None, -1.0
            for turn in (w*slow + d for d in SQUEEZE_TURNS):
                if time_to_collision(points, v*slow, turn, horizon=horizon, side_margin=side_margin,
                                     turning=turning, **thin) > horizon:
                    left = min(SQUEEZE_ROOM, room_after(points, v*slow, turn, horizon, turning=turning, **thin))
                    if left > room + 0.005:
                        best, room = turn, left
            if best is not None:
                return v*slow, best, 'squeeze'
    # A slow turn sweeps less before it can stop, so it may fit where a fast one does not.
    for turn in (w, 0.3*w):
        if abs(turn) > 1e-3 and time_to_collision(
                points, 0.0, turn, horizon=stop_time, **footprint) > stop_time:
            return 0.0, turn, 'turn_only'
    # A rear corner next to a door frame forbids any turn, but walking straight gets out of there.
    ahead = min(v, 0.2)
    if ahead > 0.05 and time_to_collision(points, ahead, 0.0, horizon=horizon, **footprint) > horizon:
        return ahead, 0.0, 'straight_only'
    return 0.0, 0.0, 'obstacle'
