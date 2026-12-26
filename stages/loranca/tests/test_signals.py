"""Ordenes al azar a los semaforos: nunca hay verde para ambos ni se pasa de verde de peatones a verde de coches sin despeje, ni hay atropellos."""
import json, math, random, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'engine'))
from campus_traffic import Traffic
CONF = json.loads((Path(__file__).resolve().parent.parent/'config/traffic.json').read_text())
NAMES = [g['name'] for g in CONF['signal_groups']]
PAIR = [[j for j, o in enumerate(CONF['signal_groups']) if o.get('pair_of') == g['name'] or g.get('pair_of') == o['name']] for g in CONF['signal_groups']]


def run(seed):
    r, T = random.Random(seed), Traffic(CONF['cars'], CONF['pedestrians'], seed); N = len(T.signals); bad = dict(ambos=0, dos_calles=0, cruce_ocupado=0, salto=0, sin_despeje=0, atropello=0); old = None; lastped = [-9]*N; lastveh = [-9]*N; orders = 0
    while T.time < 240:
        if r.random() < .02/4: T.force(r.randrange(N), r.choice((-1, 0, 1))); orders += 1
        T.step(.02); S = T.signals
        for i, s in enumerate(S):
            v, p = s.vehicle, s.ped
            bad['ambos'] += v in (1, 2) and p in (1, 2)
            for j in PAIR[i]:   # la otra calle del mismo cruce
                bad['dos_calles'] += v in (1, 2) and S[j].vehicle in (1, 2)
                if v == 2 and T.time-lastveh[j] < 1.9: bad['cruce_ocupado'] += 1
            if v in (1, 2): lastveh[i] = T.time
            if p in (1, 2): lastped[i] = T.time
            if v == 2 and T.time-lastped[i] < 1.9: bad['sin_despeje'] += 1
            if old and old[i][0] == 2 and v == 0: bad['salto'] += 1
        old = [(s.vehicle, s.ped) for s in S]
        if int(T.time*50) % 5 == 0:
            C = [c for c in T.cars if c.x > -4000 and c.speed > .3]
            for p in T.peds:
                for c in C:
                    dx, dy = p.x-c.x, p.y-c.y
                    if dx*dx+dy*dy < 9:
                        u, w = dx*math.cos(c.yaw)+dy*math.sin(c.yaw), -dx*math.sin(c.yaw)+dy*math.cos(c.yaw); bad['atropello'] += abs(u) < 2.1 and abs(w) < .95
    return orders, bad


if __name__ == '__main__':
    with ProcessPoolExecutor(8) as e: R = list(e.map(run, range(1, 9)))
    tot = {k: sum(b[k] for _, b in R) for k in R[0][1]}; print('ordenes', sum(o for o, _ in R), tot); sys.exit(any(tot.values()))
