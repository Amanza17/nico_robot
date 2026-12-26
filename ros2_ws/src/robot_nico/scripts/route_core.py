"""What Nico says while walking, without ROS: turns, distance left and obstacles."""
import math

import numpy as np

MILESTONES = (200, 100, 50, 20, 10, 5)
TURN_BACK = math.radians(140)


def resample(path, step=0.25):
    path = np.asarray(path, float)
    lengths = np.hypot(*np.diff(path, axis=0).T)
    s = np.concatenate(([0.0], np.cumsum(lengths)))
    keep = np.concatenate(([True], np.diff(s) > 1e-6))
    grid = np.arange(0.0, s[-1]+1e-6, step)
    return np.column_stack([np.interp(grid, s[keep], path[keep, i]) for i in (0, 1)])


def remaining_path(path, position):
    """Part of the path still ahead of the robot."""
    path = np.asarray(path, float)
    return path[int(np.argmin(np.hypot(*(path-np.asarray(position)).T))):]


def length(path):
    return float(np.hypot(*np.diff(path, axis=0).T).sum()) if len(path) > 1 else 0.0


def next_turn(path, yaw, reach=3.0, window=1.0, threshold=math.radians(40), course=None):
    """(metres to the turn, signed angle) of the first clear turn, or None. Left is positive.

    course: direction walked lately, steadier than the body of a walking robot."""
    step = 0.25
    points = resample(path, step)
    n = int(window/step)
    if len(points) < n+1:
        return None
    # The robot's own heading stands for the path behind it, so turning on the spot counts.
    chords = points[n:]-points[:-n]
    headings = np.unwrap(np.concatenate((np.full(n, yaw), np.arctan2(chords[:, 1], chords[:, 0]))))
    for k in range(min(int(reach/step)+1, len(headings)-n)):
        change = headings[k+n]-headings[k]
        if abs(change) >= threshold:
            # The turn may go on beyond the window: take the largest change that follows.
            after = headings[k:k+3*n+1]-headings[k]
            change = after[int(np.argmax(np.abs(after)))]
            # Walking round something or a wavy plan ends up in the old direction: not a turn.
            last = len(points)-1
            a, b = min(k+2*n, last-n), min(k+4*n, last)
            later = points[b]-points[a]
            kept = math.atan2(later[1], later[0])-(yaw if course is None else course)
            kept = math.atan2(math.sin(kept), math.cos(kept))
            if abs(kept) < 0.75*threshold:
                continue
            # The planner, which does not turn on the spot, may make a loop in a corner: that is not turning back.
            return k*step, float(kept if abs(change) > TURN_BACK > abs(kept) else change)
    return None


class Announcer:
    """At most one short sentence per update; never repeats the same event."""

    def __init__(self, gap=2.5, blocked_after=1.5, settle=1.2):
        self.gap, self.blocked_after = gap, blocked_after
        self.last_said = -math.inf
        self.trail = []
        self.settle, self.candidate = settle, (None, 0.0)  # side of a possible turn, since when
        self.blocked_since = None
        self.told_blocked = False
        self.turn = None  # x, y, side, already_there of the last announced turn
        self.goal = None
        self.milestone = math.inf

    def restart(self):
        self.turn, self.goal, self.milestone, self.candidate = None, None, math.inf, (None, 0.0)

    def update(self, now, pose, path=None, remaining=None, blocked=False, automatic=True, kerb=False):
        text = self.obstacle(now, blocked, kerb)
        if text is None and automatic and path is not None and len(path) > 1:
            text = self.route(now, pose, path, remaining)
        if text:
            self.last_said = now
        return text

    def obstacle(self, now, blocked, kerb=False):
        if blocked:
            self.blocked_since = now if self.blocked_since is None else self.blocked_since
            if not self.told_blocked and now-self.blocked_since >= self.blocked_after:
                self.told_blocked = True
                return f'Hay un {"bordillo" if kerb else "obstáculo"} delante. Me paro.'
            return None
        if self.told_blocked and self.blocked_since is not None:
            self.blocked_since = None
            self.told_blocked = False
            return 'Camino libre. Seguimos.'
        self.blocked_since = None
        return None

    def course(self, pose):
        """Direction of the last two metres walked; None at the start."""
        if not self.trail or math.dist(self.trail[-1], pose[:2]) > 0.1:
            self.trail = [p for p in self.trail if math.dist(p, pose[:2]) < 2.0]+[tuple(pose[:2])]
        x, y = self.trail[0]
        return math.atan2(pose[1]-y, pose[0]-x) if math.dist((x, y), pose[:2]) > 1.0 else None

    def route(self, now, pose, path, remaining):
        ahead = remaining_path(path, pose[:2])
        end = tuple(np.asarray(path)[-1])
        left = remaining if remaining is not None else length(ahead)
        if self.goal is None or (remaining is None and math.dist(end, self.goal) > 1.0):
            # New destination: only announce the distances still to come.
            self.goal, self.milestone, self.turn = end, math.inf, None
        if now-self.last_said < self.gap:
            return None
        if self.turn and self.turn[3] and math.dist(self.turn[:2], pose[:2]) > 2.5:
            self.turn = None
        found = next_turn(ahead, pose[2], course=self.course(pose)) if left > 1.5 else None
        side = found and (found[1] > 0)
        if found is None or side != self.candidate[0]:
            self.candidate = side, now
        # Nav2 plans once a second: believe a turn that is still there in the next plan.
        if found and now-self.candidate[1] >= self.settle:
            distance, angle = found
            side = 'izquierda' if angle > 0 else 'derecha'
            here = distance < 0.6
            if not self.turn or self.turn[2] != side or (here and not self.turn[3]):
                self.turn = (*pose[:2], side, here)
                if abs(angle) > TURN_BACK and here:
                    return f'Damos la vuelta por la {side}.'
                if here:
                    return f'Giramos a la {side}.'
                metres = max(1, round(distance))
                return f'En {"un metro" if metres == 1 else f"{metres} metros"} giramos a la {side}.'
        for value in reversed(MILESTONES):
            if left <= value:
                if value < self.milestone:
                    first = self.milestone == math.inf
                    # When starting between two marks, say the real distance instead, and not the next mark right after.
                    metres = max(1, round(left)) if first else value
                    self.milestone = 0.85*metres if first else value
                    return f'{"Queda un metro" if metres == 1 else f"Quedan {metres} metros"}.'
                break
        return None
