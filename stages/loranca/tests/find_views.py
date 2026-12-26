"""Busca, con el motor, vistas donde haya gente y coches cerca en un instante dado: python3 find_views.py T"""
import math, sys
from pathlib import Path
R = Path(__file__).resolve().parent.parent; sys.path.insert(0, str(R/'engine'))
from campus_traffic import Traffic
import json; K = json.loads((R/"config/traffic.json").read_text()); T = Traffic(K["cars"], K["pedestrians"], K["seed"]); t = float(sys.argv[1])
while T.time < t: T.step(.02)
P, C = T.peds, [c for c in T.cars if c.x > -4000]
best = sorted(P, key=lambda p: -sum(math.hypot(p.x-q.x, p.y-q.y) < 14 for q in P)-1.5*(min(math.hypot(p.x-c.x, p.y-c.y) for c in C) < 18))
out, used = [], []
for p in best:
    if len(out) == 2: break
    if any(math.hypot(p.x-u.x, p.y-u.y) < 20 for u in used): continue
    used.append(p); a = p.yaw+.5; out.append(f'gente{len(out)}:{p.x+4.2*math.cos(a):.2f},{p.y+4.2*math.sin(a):.2f},1.6,{p.x:.2f},{p.y:.2f},1.0')
c = max(C, key=lambda c: sum(math.hypot(c.x-q.x, c.y-q.y) < 25 for q in C)); a = c.yaw+.7
out.append(f'coche:{c.x+8*math.cos(a):.2f},{c.y+8*math.sin(a):.2f},1.7,{c.x:.2f},{c.y:.2f},.7')
print(' '.join(out))
