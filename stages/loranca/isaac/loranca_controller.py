"""Mueve semaforos, coches y peatones de Loranca en Isaac Sim con el motor comun.

- Al abrir loranca.usda y pulsar Play funciona solo (BehaviorScript, ver loranca_behavior.py).
- Desde un script propio:
      from loranca_controller import LorancaController
      barrio = LorancaController(stage, '/Loranca', robots=['/World/Go2/Geometry/base'])
      barrio.update(tiempo_simulado)      # una vez por fotograma
      barrio.signals                      # {'dolores_ibarruri': ('rojo', 'verde'), ...}
      barrio.force('dolores_ibarruri', 'peatones')   # vehiculos | peatones | auto
"""
import json
import math
from pathlib import Path
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdSkel, Vt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'engine'))
from campus_traffic import Traffic  # noqa: E402

VEHICLE, PED = ('rojo', 'ambar', 'verde', 'apagado'), ('rojo', 'verde', 'verde_parpadeo', 'apagado')


class LorancaController:
    def __init__(self, stage, root='/Loranca', robots=()):
        conf = json.loads((HERE.parent/'config/traffic.json').read_text())
        self.stage, self.root, self.robots = stage, root, list(robots)
        self.core = Traffic(conf['cars'], conf['pedestrians'], conf['seed'])
        self.names = [g['name'] for g in conf['signal_groups']]
        self.last, self.signals = None, {}
        self.cars = [self._ops(p) for p in stage.GetPrimAtPath(root+'/Trafico/Coches').GetChildren()]
        self.people = []
        for i, p in enumerate(stage.GetPrimAtPath(root+'/Trafico/Personas').GetChildren()):
            d = np.load(HERE/f'people/p{i % 8}_anim.npz')
            anim = UsdSkel.Animation(stage.GetPrimAtPath(str(p.GetPath())+'/Cuerpo/Esqueleto/Anim'))
            n = len(d['t'])-1     # el ultimo fotograma es la postura parada
            frames = [(Vt.Vec3fArray.FromNumpy(d['t'][k]), Vt.QuatfArray([Gf.Quatf(*map(float, q)) for q in d['r'][k]])) for k in range(n+1)]
            self.people.append(dict(ops=self._ops(p), t=anim.CreateTranslationsAttr(), r=anim.CreateRotationsAttr(), frames=frames, n=n, stride=float(d['stride']), shown=-1))
        self.lamps = []
        for p in stage.GetPrimAtPath(root+'/Semaforos').GetChildren():
            g = p.GetAttribute('loranca:grupo').Get()
            for q in p.GetChildren():
                n = q.GetName()
                if not n.endswith('_off'):
                    kind = 'ped' if '_ped_' in p.GetName() else 'vehicle'
                    op = next(o for o in UsdGeom.Xformable(q).GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTranslate)
                    self.lamps.append([op, Gf.Vec3d(op.Get()), g, kind, {'red': 0, 'amber': 1, 'green': 1 if kind == 'ped' else 2}[n], None])
        self._write()

    @staticmethod
    def _ops(prim):
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        for n in ('xformOp:translate', 'xformOp:rotateXYZ', 'xformOp:orient', 'xformOp:scale'):
            if prim.HasAttribute(n):
                prim.GetAttribute(n).Clear()
        return x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, 'campus'), x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, 'campus')

    def force(self, name, mode):
        code = {'vehiculos': 0, 'peatones': 1, 'auto': -1}[mode]
        for k, n in reversed(list(enumerate(self.names))):   # con 'todos' manda la primera calle de cada cruce
            if name in (n, 'todos'):
                self.core.force(k, code)

    def update(self, now):
        """now: tiempo simulado en segundos. Si retrocede (Stop) vuelve a empezar a contar."""
        dt = 0. if self.last is None or now < self.last else min(now-self.last, .5)
        self.last = now
        if dt <= 0:
            return
        if self.robots:
            cache, obs = UsdGeom.XformCache(), []
            base = cache.GetLocalToWorldTransform(self.stage.GetPrimAtPath(self.root)).GetInverse()
            for r in self.robots:
                p = self.stage.GetPrimAtPath(r)
                if p:
                    q = base.Transform(cache.GetLocalToWorldTransform(p).ExtractTranslation())
                    obs.append((q[0], q[1], .4))
            self.core.obstacles(obs)
        self.core.step(dt)
        self._write()

    def _write(self):
        def quat(yaw, pitch=0.):
            return (Gf.Rotation(Gf.Vec3d(0, 1, 0), math.degrees(pitch))*Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw))).GetQuat()
        S = self.core.signals
        with Sdf.ChangeBlock():
            for i, (c, (t, o)) in enumerate(zip(self.core.cars, self.cars)):
                away = c.x < -4000
                t.Set(Gf.Vec3d(-900-6*i, -950, -60) if away else Gf.Vec3d(c.x, c.y, c.z))
                o.Set(Gf.Quatd(1) if away else Gf.Quatd(quat(c.yaw, c.pitch)))
            for p, q in zip(self.core.peds, self.people):
                q['ops'][0].Set(Gf.Vec3d(p.x, p.y, p.z))
                q['ops'][1].Set(Gf.Quatd(quat(p.yaw)))
                k = int(p.phase/q['stride'] % 1*(q['n']-1)) if p.walking else q['n']
                if k != q['shown']:
                    q['shown'] = k
                    q['t'].Set(q['frames'][k][0]); q['r'].Set(q['frames'][k][1])
            for l in self.lamps:
                op, home, g, kind, colour, shown = l
                on = getattr(S[g], kind) == colour
                if on != shown:   # se adelanta o se esconde dentro de la caja; cambiar la visibilidad tarda mas en RTX
                    l[5] = on
                    op.Set(Gf.Vec3d(.068 if on else -.02, home[1], home[2]))
        self.signals = {n: (VEHICLE[s.vehicle], PED[s.ped]) for n, s in zip(self.names, S)}
