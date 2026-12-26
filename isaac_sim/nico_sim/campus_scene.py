"""Write ~/Documents/dog_urjc_tfg.usda: the dog of the outdoor scene standing on the URJC campus.

  python3 campus_scene.py                     # in front of the library
  python3 campus_scene.py --start 74,268      # campus metres (x east, y north), see the README of the campus
  python3 campus_scene.py --yaw 90            # where the dog looks: 0 east, 90 north

The file only points to the other two scenes, which are never modified. The campus is moved, not the dog: Nico starts
at (0, 0), with X east and Y true north, which is what the simulated GPS expects.
"""
import argparse
import glob
import math
import os
from pathlib import Path
import sys

HOME = Path.home()
ISAAC = HOME/'isaac-sim-standalone-6.0.1-linux-x86_64'
if 'NICO_USD' not in os.environ:  # the USD libraries of Isaac, without opening Isaac
    usd = glob.glob(str(ISAAC/'extscache/omni.usd.libs*'))[0]
    os.execve(ISAAC/'kit/python/bin/python3', [str(ISAAC/'kit/python/bin/python3'), *sys.argv],
              {**os.environ, 'NICO_USD': '1', 'PYTHONPATH': usd, 'LD_LIBRARY_PATH': usd+'/bin'})

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom

DOG = HOME/'Documents/dog_bueno_out_tfg.usd'
CAMPUS = Path(__file__).resolve().parents[2]/'stages/urjc_fuenlabrada/isaac/urjc_fuenlabrada.usda'
OUT = HOME/'Documents/dog_urjc_tfg.usda'
UTM = (430300.0, 4459500.0)  # origin of the campus, EPSG:25830


def to_gps(x, y):
    """UTM zone 30 north to degrees (Snyder's series, better than a centimetre here)."""
    a, f, k = 6378137.0, 1/298.257222101, 0.9996
    e2 = f*(2-f)
    ep2, e1 = e2/(1-e2), (1-math.sqrt(1-e2))/(1+math.sqrt(1-e2))
    mu = (y/k)/(a*(1-e2/4-3*e2**2/64-5*e2**3/256))
    p = (mu+(3*e1/2-27*e1**3/32)*math.sin(2*mu)+(21*e1**2/16-55*e1**4/32)*math.sin(4*mu)
         + 151*e1**3/96*math.sin(6*mu)+1097*e1**4/512*math.sin(8*mu))
    c, t = ep2*math.cos(p)**2, math.tan(p)**2
    n = a/math.sqrt(1-e2*math.sin(p)**2)
    r = a*(1-e2)/(1-e2*math.sin(p)**2)**1.5
    d = (x-500000)/(n*k)
    lat = p-n*math.tan(p)/r*(d**2/2-(5+3*t+10*c-4*c**2-9*ep2)*d**4/24)
    lon = (d-(1+2*t+c)*d**3/6+(5-2*c+28*t-3*c**2+8*ep2+24*t**2)*d**5/120)/math.cos(p)
    return math.degrees(lat), math.degrees(lon)-3


def surface(stage, x, y):
    """Height of the highest ground triangle over (x, y)."""
    best, cache = None, UsdGeom.XformCache()
    for prim in Usd.PrimRange(stage.GetPrimAtPath('/Campus/Estatico/ground')):
        mesh = UsdGeom.Mesh(prim)
        if not mesh or prim.GetParent().GetName() == 'horizon':
            continue
        points = np.array(mesh.GetPointsAttr().Get(), float)
        points = points @ np.array(cache.GetLocalToWorldTransform(prim))[:3, :3] \
            + np.array(cache.GetLocalToWorldTransform(prim))[3, :3]
        if (points[:, :2].min(0) > (x, y)).any() or (points[:, :2].max(0) < (x, y)).any():
            continue
        if set(mesh.GetFaceVertexCountsAttr().Get()) != {3}:
            raise SystemExit(f'{prim.GetPath()} no son triangulos')
        a, b, c = np.moveaxis(points[np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)], 1, 0)
        det = (b[:, 0]-a[:, 0])*(c[:, 1]-a[:, 1])-(c[:, 0]-a[:, 0])*(b[:, 1]-a[:, 1])
        ok = np.abs(det) > 1e-9
        a, b, c, det = a[ok], b[ok], c[ok], det[ok]
        v = ((x-a[:, 0])*(c[:, 1]-a[:, 1])-(c[:, 0]-a[:, 0])*(y-a[:, 1]))/det
        w = ((b[:, 0]-a[:, 0])*(y-a[:, 1])-(x-a[:, 0])*(b[:, 1]-a[:, 1]))/det
        inside = (v >= -1e-6) & (w >= -1e-6) & (v+w <= 1+1e-6)
        for z in (a[:, 2]+v*(b[:, 2]-a[:, 2])+w*(c[:, 2]-a[:, 2]))[inside]:
            if best is None or z > best[0]:
                best = z, prim.GetParent().GetName()
    if best is None:
        raise SystemExit('Ahi no hay suelo del campus')
    return best


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--start', default='34,-120')
    parser.add_argument('--yaw', type=float, default=90)
    parser.add_argument('--out', default=str(OUT))
    args = parser.parse_args()
    x, y = map(float, args.start.split(','))
    campus = Usd.Stage.Open(str(CAMPUS))
    height, kind = surface(campus, x, y)
    lat, lon = to_gps(UTM[0]+x, UTM[1]+y)
    # Grid north is not true north: half a degree here, almost 2 m after 200 m.
    ahead = to_gps(UTM[0]+x, UTM[1]+y+100)
    turn = math.degrees(math.atan2((ahead[1]-lon)*math.cos(math.radians(lat)), ahead[0]-lat))

    layer = Sdf.Layer.CreateNew(args.out) if not os.path.exists(args.out) else Sdf.Layer.FindOrOpen(args.out)
    layer.Clear()
    layer.subLayerPaths.append(os.path.relpath(DOG, Path(args.out).parent)
                               if Path(args.out).parent != DOG.parent else './'+DOG.name)
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(50)
    layer.comment = f'Hecho con campus_scene.py. Salida: latitud {lat:.7f}, longitud {lon:.7f}'
    # Its flat floor, its light and the Google tiles would be in the same place as the campus.
    for path in ('/World/ground', '/World/EnvironmentLight', '/Google_Photorealistic_3D_Tiles'):
        stage.OverridePrim(path).SetActive(False)
    prim = UsdGeom.Xform.Define(stage, '/World/Campus')
    prim.GetPrim().GetReferences().AddReference(str(CAMPUS))
    prim.AddRotateZOp().Set(-turn)
    prim.AddTranslateOp().Set(Gf.Vec3d(-x, -y, -height))
    # The user's file was saved while the dog was falling: stand it up.
    dog = UsdGeom.Xformable(stage.GetPrimAtPath('/World/Go2'))
    half = math.radians(args.yaw)/2
    for op in dog.GetOrderedXformOps():
        if op.GetOpName() == 'xformOp:translate':
            op.Set(type(op.Get())(0, 0, 0.42))
        elif op.GetOpName() == 'xformOp:orient':
            op.Set(type(op.Get())(math.cos(half), 0, 0, math.sin(half)))
    layer.Save()
    print(f'{args.out}\nSuelo: {kind}, cota {height:.2f} m. Giro al norte geografico: {turn:.3f} grados\n'
          f'GPS de salida: latitud {lat:.7f}, longitud {lon:.7f}')


main()
