"""Going down to the road beside a cut pavement: the same state machine of the crossings, with its own rules."""
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from crossing_core import CrossingFSM, Track, road_ahead  # noqa: E402

# Pavement along x with its middle in y = 0; the road starts at y = 0.75, to the left.
CROSSING = dict(x=1.0, y=0.0, yaw=0.0, length=12.0, kind='bypass', side=1, kerb=0.75, unlit=True)


def look(pose, **changes):
    known, road = road_ahead([CROSSING], pose, pose)
    seen = dict(crosswalk_confirmed=False, crosswalk_distance=None, crossing_length=None, signal='unknown',
                light_evidence=False, signal_distance=None, half_fov=1.4)
    if known:
        seen.update(road=road, unlit=True, from_route=True, crosswalk_confirmed=True, crosswalk_distance=max(0, 1.0-pose[0]),
                    bypass=dict(side=known['side'], kerb=known['kerb']))
    return dict(seen, **changes)


def track(kind, x, y, vx, now):
    t = Track(1, kind, (x-vx*0.7, y), now-0.7)
    for k in range(1, 8):
        t.add((x-vx*(0.7-0.1*k), y), now-0.7+0.1*k)
    return t


class Walk:
    def __init__(self):
        self.fsm, self.now, self.said = CrossingFSM(), 100.0, []

    def go(self, pose, seconds=0.1, tracks=lambda now: [], confirm=False, **seen):
        for _ in range(round(seconds/0.1)):
            self.said += self.fsm.update(self.now, pose, look(pose, **seen), dict(tracks=tracks(self.now), traffic_light=False),
                                         'complete', confirm)
            self.now += 0.1
        return self.fsm.phase

    def offered(self):
        assert self.go((0.0, 0.0, 0.0), 5.0) == 'ready'
        return self


def test_asks_the_person_although_it_does_not_see_far():
    walk = Walk().offered()
    assert walk.said == ['found_bypass', 'ready_bypass']
    assert walk.go((0.0, 0.0, 0.0), 10.0) == 'ready', 'never goes down by itself'
    assert walk.fsm.facts['needed_m'] <= walk.fsm.facts['sight_m'], 'the tree would never offer it'
    assert walk.go((0.0, 0.0, 0.0), confirm=True) == 'crossing' and walk.said[-1] == 'go_down'


def test_a_detection_that_flickers_is_said_once():
    walk, n = Walk(), [0]

    def flickers(now):
        n[0] += 1
        return [track('car', 4.0, 30.0, 0.0, now)] if n[0] % 3 == 0 else [track('car', 25.0, 2.5, -4.0, now)]
    assert walk.go((0.0, 0.0, 0.0), 3.0, flickers) == 'waiting'
    assert walk.said.count('vehicle_approaching') == 1
    walk.go((0.0, 0.0, 0.0), confirm=True, tracks=lambda now: [track('car', 25.0, 2.5, -4.0, now)])
    assert walk.said[-1] == 'vehicle_approaching', 'a press is always answered'


def test_a_light_ahead_is_not_for_this():
    walk = Walk()
    assert walk.go((0.0, 0.0, 0.0), 5.0, signal='red') == 'ready' and walk.fsm.facts['light'] == 'none'


@pytest.mark.parametrize('kind, speed', [('car', 4.0), ('car', 1.5), ('moving_object', 3.0)])
@pytest.mark.parametrize('ahead', [1, -1])
def test_waits_for_whoever_comes_along_the_road(kind, speed, ahead):
    walk, began = Walk().offered(), 105.0

    def coming(now):  # from 12 m, until it is past
        x = ahead*(12.0+6.0)+6.0-ahead*speed*(now-began)
        return [track(kind, x, 2.5, -ahead*speed, now)] if abs(x-6.0) < 19 else []
    assert walk.go((0.0, 0.0, 0.0), 1.0, coming) == 'waiting' and 'vehicle_approaching' in walk.said
    assert walk.go((0.0, 0.0, 0.0), 0.1, coming, confirm=True) == 'waiting', 'A does not overrule it'
    assert walk.go((0.0, 0.0, 0.0), 60.0) == 'ready'


def test_people_walking_past_do_not_stop_it():
    assert Walk().offered().go((0.0, 0.0, 0.0), 1.0, lambda now: [track('moving_object', 5.0, 0.3, 1.3, now)]) == 'ready'


def test_a_car_seen_before_going_down_stops_it():
    walk = Walk().offered()
    walk.go((0.0, 0.0, 0.0), confirm=True)
    assert walk.go((0.6, 0.1, 0.3), 0.2, lambda now: [track('car', 14.0, 2.5, -4.0, now)]) == 'waiting'
    assert walk.said[-1] == 'danger_at_start'


def test_on_the_road_it_goes_on_until_the_pavement():
    walk = Walk().offered()
    walk.go((0.0, 0.0, 0.0), confirm=True)
    car = lambda now: [track('car', 14.0, 3.5, -4.0, now)]  # noqa: E731
    assert walk.go((1.0, 0.3, 0.8), 0.3) == 'crossing'
    for pose in ((1.6, 1.0, 0.6), (2.5, 1.4, 0.0), (4.0, 1.5, 0.0)):
        assert walk.go(pose, 0.3, car) == 'crossing', pose
    assert 'step_up' not in walk.said
    assert walk.go((5.0, 1.3, -0.6), 0.2) == 'crossing' and walk.said[-1] == 'step_up'
    assert walk.go((5.6, 0.9, -0.7), 0.2) == 'crossing'
    assert walk.go((6.2, 0.3, -0.4), 0.1) == 'clear' and walk.said[-1] == 'back_up'
    assert walk.go((8.0, 0.0, 0.0), 2.0) == 'clear', 'it is behind'
    assert walk.said.count('step_up') == 1


def test_going_back_does_not_offer_it_again():
    walk = Walk().offered()
    walk.go((0.0, 0.0, 0.0), confirm=True)
    walk.go((1.6, 1.0, 0.6), 0.3)
    walk.go((1.6, 1.0, 3.0), 0.3)
    assert walk.go((1.0, 0.2, -2.4), 0.1) == 'clear'
    assert walk.go((0.9, 0.0, 0.0), 3.0) == 'clear' and walk.said.count('found_bypass') == 1


def test_the_offer_ends_when_the_route_does_not_need_it_any_more():
    walk = Walk().offered()
    assert walk.go((0.0, 0.0, 0.0), bypass=None) == 'clear'


def test_if_it_leaves_before_going_down_nico_goes_on_along_the_pavement():
    walk = Walk().offered()
    walk.go((0.0, 0.0, 0.0), confirm=True)
    for x in range(1, 13):
        assert walk.go((float(x), 0.0, 0.0), 0.2) == 'crossing'
    assert walk.go((13.7, 0.0, 0.0), 0.2) == 'clear' and 'back_up' not in walk.said and 'crossed' not in walk.said
