"""Thousands of random crossings through the real tracker, risk check and state machine.

Worst case on purpose: no traffic light, vehicles never brake, and the person confirms one second
after every "ready". A conflict is a vehicle passing within 1 m of the person on the road.

  python3 montecarlo_crossing.py [trials] > resultados.json
"""
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from crossing_core import CrossingFSM, Tracker

STEP, WIDTH, SPEED = 0.2, 6.5, 0.6
LANES = ((1.0+0.875, 1), (4.625, -1))  # distance from the kerb line, direction


def trial(arguments):
    seed, reach, kmh, flow, detect, clear_time = arguments
    rng = np.random.default_rng(seed)
    horizon = 150.0
    cars = []  # lane, start time at y = -150*direction, speed
    for lane in range(2):
        t = -30.0
        while t < horizon+30:
            t += 1.5+rng.exponential(3600.0/flow)
            cars.append((lane, t, max(3.0, rng.normal(kmh, 0.1*kmh)/3.6)))
    tracker, fsm = Tracker(), CrossingFSM(clear_time=clear_time, speed=SPEED,
                                   sensor_reach=math.inf)  # disables the reach rule under study
    x, ready, start = 0.0, None, None
    for k in range(int(horizon/STEP)):
        now = 100.0+k*STEP
        found = []
        for lane, t0, v in cars:
            offset, direction = LANES[lane]
            y = direction*(v*(now-100.0-t0)-150.0)
            distance = math.hypot(offset-x, y)
            if start is not None and abs(offset-x) < 0.9+1.0 and abs(y) < 2.2+0.5:
                return dict(outcome='conflict', wait=start)
            if distance < reach and rng.random() < detect:
                noise = 1+rng.normal(0, 0.05)
                found.append(('car', (x+(offset-x)*noise, y*noise), 500*1.5/max(1.0, distance)))
        tracker.update(found, now)
        confirm = ready is not None and now-ready >= 1.0 and fsm.phase == 'ready'
        observation = dict(crosswalk_confirmed=True, crosswalk_distance=1.0, crossing_length=WIDTH+1.0,
                           signal='unknown', light_evidence=False, half_fov=1.05)
        fsm.update(now, (x, 0.0, 0.0), observation, dict(tracks=list(tracker.tracks),
                   traffic_light=False), 'complete', confirm)
        ready = (ready or now) if fsm.phase == 'ready' else None
        if fsm.phase == 'crossing':
            start = now-100.0 if start is None else start
            x += SPEED*STEP
        elif start is not None:
            if fsm.phase == 'clear' or x > WIDTH+1:
                return dict(outcome='safe', wait=start)
            x, start = 0.0, None  # went back to the kerb during the first metre
    return dict(outcome='waited', wait=horizon)


def yield_trial(arguments):
    """No light and a sensor that reaches 10 m: Nico only offers to cross once a car has stopped.

    Each driver stops for the person with probability `polite`; whoever comes behind has to stop too.
    The others neither brake nor avoid. A stopped car does not hide the other lane, which is optimistic."""
    seed, polite, kmh, flow = arguments
    rng = np.random.default_rng(seed)
    horizon, brake, line = 150.0, 2.5, 4.0
    lanes = []
    for _ in range(2):
        t, cars = rng.uniform(-30, 0), []
        while t < horizon+30:
            t += 1.5+rng.exponential(3600.0/flow)
            cars.append((t, max(3.0, rng.normal(kmh, 0.1*kmh)/3.6), rng.random() < polite))
        lanes.append(cars)
    tracker, fsm = Tracker(), CrossingFSM(speed=SPEED, sensor_reach=10.0)
    x, ready, start = 0.0, None, None
    for k in range(int(horizon/STEP)):
        now, found = 100.0+k*STEP, []
        for (offset, direction), cars in zip(LANES, lanes):
            for t0, v, stops in cars:
                gone = v*(now-100.0-t0)-150.0  # metres past the crossing
                begin = -line-v*v/2/brake
                # Only who gets there with the person already waiting (from t=0) can yield.
                stops = stops and t0+(begin+150.0)/v > 0
                if stops and gone > begin:
                    tau = min((gone-begin)/v, v/brake)
                    gone = begin+v*tau-brake*tau*tau/2
                y = direction*gone
                if start is not None and abs(offset-x) < 1.9 and abs(y) < 2.7:
                    return dict(outcome='conflict', wait=start)
                distance = math.hypot(offset-x, y)
                if distance < 10.0 and rng.random() < 0.7:
                    noise = 1+rng.normal(0, 0.02)
                    found.append(('car', (x+(offset-x)*noise, y*noise), None))
                if stops:
                    break  # nobody gets past
        tracker.update(found, now)
        confirm = ready is not None and now-ready >= 1.0 and fsm.phase == 'ready'
        observation = dict(crosswalk_confirmed=True, crosswalk_distance=1.0, crossing_length=WIDTH+1.0,
                           signal='unknown', light_evidence=False, half_fov=1.05)
        fsm.update(now, (x, 0.0, 0.0), observation, dict(tracks=list(tracker.tracks),
                   traffic_light=False), 'complete', confirm)
        ready = (ready or now) if fsm.phase == 'ready' else None
        if fsm.phase == 'crossing':
            start = now-100.0 if start is None else start
            x += SPEED*STEP
        elif start is not None:
            if fsm.phase == 'clear' or x > WIDTH+1:
                return dict(outcome='safe', wait=start)
            x, start = 0.0, None
    return dict(outcome='waited', wait=horizon)


def summary(results):
    crossed = [r for r in results if r['outcome'] != 'waited']
    conflicts = sum(r['outcome'] == 'conflict' for r in crossed)
    n, p, z = max(1, len(crossed)), conflicts/max(1, len(crossed)), 1.96  # Wilson interval
    centre, half = (p+z*z/2/n)/(1+z*z/n), z*math.sqrt(p*(1-p)/n+z*z/4/n/n)/(1+z*z/n)
    return dict(trials=len(results), crossed=len(crossed), conflicts=conflicts, rate=p,
                low=max(0, centre-half), high=centre+half, wait=float(np.median([r['wait'] for r in results])))


def run(pool, trials, **changes):
    case = dict(reach=10.0, kmh=30.0, flow=200.0, detect=0.7, clear_time=3.0) | changes
    results = pool.map(trial, [(seed, *case.values()) for seed in range(trials)], chunksize=20)
    return case | summary(results)


def main():
    trials = int(sys.argv[1]) if len(sys.argv) > 1 else 400
    output = {}
    with Pool(8) as pool:
        output['reach'] = [run(pool, trials, reach=r, kmh=v) for v in (20., 30., 50.)
                           for r in (10., 20., 30., 50., 80., 120., 150.)]
        output['detect'] = [run(pool, trials, reach=80., detect=d) for d in (.1, .2, .3, .5, .7, .9)]
        output['clear_time'] = [run(pool, trials, clear_time=c) for c in (0.5, 1., 3., 5., 8.)]
        output['flow'] = [run(pool, trials, reach=120., kmh=50., flow=f) for f in (50., 100., 200., 400.)]
        output['yield'] = [dict(polite=q, kmh=v, flow=f) | summary(pool.map(
            yield_trial, [(seed, q, v, f) for seed in range(trials)], chunksize=20))
            for v, f in ((30., 200.), (50., 200.), (30., 50.)) for q in (.3, .5, .7, .9, 1.)]
    print(json.dumps(output, indent=1))


if __name__ == '__main__':
    main()
