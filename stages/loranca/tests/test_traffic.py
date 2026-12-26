"""Comprueba el motor de trafico en varias semillas a la vez: choques, atropellos, rojos, saltos y bloqueos."""
import ctypes as C_
import os, sys, json, math
from multiprocessing import Pool
from pathlib import Path
R = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(R/'engine'))
from campus_traffic import Traffic


CONF = json.loads((R/'config/traffic.json').read_text())
CENTER = [g['center'] for g in CONF['signal_groups']]


def zebras():
    L = (R/'config/network.txt').read_text().split('\n')
    i = next(k for k, l in enumerate(L) if l.startswith('ZEBRAS'))
    return [tuple(map(float, l.split())) for l in L[i+1:i+1+int(L[i].split()[1])]]


def box_hit(a, b, L=4.2, W=1.7):
    if abs(a.x-b.x) > L+1 or abs(a.y-b.y) > L+1:
        return False
    for p, q in ((a, b), (b, a)):   # ejes separadores
        for t in (0, math.pi/2):
            ux, uy = math.cos(p.yaw+t), math.sin(p.yaw+t)
            r = lambda c: L/2*abs(ux*math.cos(c.yaw)+uy*math.sin(c.yaw))+W/2*abs(-ux*math.sin(c.yaw)+uy*math.cos(c.yaw))
            if abs((a.x-b.x)*ux+(a.y-b.y)*uy) > r(a)+r(b):
                return False
    return True


def run(a):
    seed, robot = a
    T = Traffic(CONF['cars'], CONF['pedestrians'], seed); Z = zebras(); dt = .04
    r = dict(seed=seed, robot=robot, car_car=0, car_ped=0, robot_hit=0, red_cars=0, red_peds=0, jumps=0, max_brake=0, frozen=0, passed=0, exits=0, ped_cross=0, moved=0., walked=0.)
    side, last, still, pairs, on, bad = {}, None, {}, set(), {}, []
    for k in range(int(600/dt)):
        if robot:   # robot que cruza despacio, una y otra vez, una cebra sin semaforo y se queda plantado a ratos
            z = Z[robot]; R = z[4]/2+2.2; T1 = 4*R; q = (k*dt) % (2*(T1+30))   # cruza a 0,5 m/s y descansa 30 s
            s = -R+.5*q if q < T1 else R if q < T1+30 else R-.5*(q-T1-30) if q < 2*T1+30 else -R
            rx, ry = z[0]-z[3]*s, z[1]+z[2]*s
            T.obstacles([(rx, ry, .35)])
        T.step(dt); C, P, S = T.cars, T.peds, T.signals
        C = [(c.x, c.y, c.yaw, c.speed, c) for c in C]
        for i, (x, y, yaw, v, c) in enumerate(C):
            if x < -4000:
                still[i] = 0; continue
            still[i] = still.get(i, 0)+dt if v < .1 else 0
            r['moved'] += v*dt
            if still[i] > 120 and i not in side.setdefault('f', set()):
                side['f'].add(i); r['frozen'] += 1; bad.append(('frozen', round(k*dt), round(x), round(y)))
            if last and last[i][0] > -4000 and math.hypot(x-last[i][0], y-last[i][1]) > 1.2:
                r['jumps'] += 1
            if last and last[i][0] > -4000:
                r['max_brake'] = max(r['max_brake'], round((last[i][3]-v)/dt, 1))
            for j in range(i):
                if C[j][0] > -4000 and box_hit(c, C[j][4]) and (i, j) not in pairs:
                    pairs.add((i, j)); r['car_car'] += 1; bad.append(('car', round(k*dt), round(x), round(y), [(T.L.ct_car_lane(C_.c_void_p(T.h), n_), round(C[n_][3], 1), round(math.degrees(C[n_][2]))) for n_ in (i, j)]))
            for q, p in enumerate(P):
                dx, dy = p.x-x, p.y-y
                if abs(dx) < 3 and abs(dy) < 3 and abs(dx*math.cos(yaw)+dy*math.sin(yaw)) < 2.2 and abs(-dx*math.sin(yaw)+dy*math.cos(yaw)) < 1.0 and ('p', i, q) not in pairs:
                    pairs.add(('p', i, q)); r['car_ped'] += 1; bad.append(('ped', round(k*dt), round(x), round(y), round(v, 1)))
            if robot and v > .05:
                dx, dy = rx-x, ry-y
                if abs(dx*math.cos(yaw)+dy*math.sin(yaw)) < 2.3 and abs(-dx*math.sin(yaw)+dy*math.cos(yaw)) < 1.1:
                    r['robot_hit'] += 1
        for zi, z in enumerate(Z):
            g = int(z[5])
            if g < 0:
                continue
            for i, (x, y, yaw, v, c) in enumerate(C):   # el morro entra en la cebra con el rojo ya puesto
                nx, ny = x+2.2*math.cos(yaw), y+2.2*math.sin(yaw)
                a_, b_ = (nx-z[0])*z[2]+(ny-z[1])*z[3], -(nx-z[0])*z[3]+(ny-z[1])*z[2]
                now = abs(a_) < 2 and abs(b_) < z[4]/2
                enter = math.cos(yaw)*(CENTER[g][0]-z[0])+math.sin(yaw)*(CENTER[g][1]-z[1]) > 0   # el semaforo solo manda a quien entra en el cruce
                if now and not on.get((zi, i)) and not enter:
                    r['exits'] += 1
                if now and not on.get((zi, i)) and enter:
                    r['passed'] += 1
                    if S[g].vehicle == 0:
                        r['red_cars'] += 1; bad.append(('red', round(k*dt), g, round(v, 1)))
                on[(zi, i)] = now
            for q, p in enumerate(P):
                a_, b_ = (p.x-z[0])*z[2]+(p.y-z[1])*z[3], -(p.x-z[0])*z[3]+(p.y-z[1])*z[2]
                now = abs(a_) < 2.2 and abs(b_) < z[4]/2-.3
                if now and not on.get((zi, 'p', q)):
                    r['ped_cross'] += 1
                if now and S[g].ped == 0 and ('r', zi, q, k//500) not in pairs:
                    pairs.add(('r', zi, q, k//500)); r['red_peds'] += 1; bad.append(('pedred', round(k*dt), g, round(b_, 1), round(z[4], 1)))
                on[(zi, 'p', q)] = now
        for q, p in enumerate(P):
            r['walked'] += p.speed*dt
        last = [c[:4] for c in C]
    r['rescued'] = T.L.ct_rescued(C_.c_void_p(T.h))
    r['moved'], r['walked'], r['bad'] = round(r['moved']), round(r['walked']), bad[:6]
    return r


if __name__ == '__main__':
    n = len(zebras())
    z = [i for i, q in enumerate(zebras()) if q[5] < 0 and q[4] > 5 and q[0] > 200]
    jobs = [(s, 0) for s in range(1, 6)]+[(s, z[(s*7) % len(z)]) for s in range(6, 11)]
    with Pool(min(10, max(2, (os.cpu_count() or 4)-2))) as P:
        res = P.map(run, jobs, 1)
    for r in res:
        print(json.dumps(r))
    keys = ('car_car', 'car_ped', 'robot_hit', 'red_cars', 'red_peds', 'jumps', 'frozen')
    tot = {k: sum(r[k] for r in res) for k in keys}
    print('TOTAL', tot, 'rescates', sum(r['rescued'] for r in res), 'cruces de coche en semaforos', sum(r['passed'] for r in res), 'salidas del cruce', sum(r['exits'] for r in res), 'de peatones', sum(r['ped_cross'] for r in res))
    sys.exit(any(tot.values()))
