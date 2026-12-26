"""Synthetic street for run_scene.py: zebra crossing, pedestrian light and cars.

Own geometry and pictograms, so detectors can be tested on it (Google 3D tiles do not allow that).
JSON: {"road": 4.0, "width": 6.0, "light": {"red": 25, "green": 12, "blink": 4, "offset": 0} or null,
       "cars": [{"lane": 0, "speed": 6.0, "start": 5.0, "every": 9.0}], "cars_until": 40}
"blink" are the last seconds of the green; a car with "yields": true brakes and waits 4 m before the crossing.
The road runs along y; the robot crosses it along +x from x < road.
"""
from pathlib import Path
import tempfile

from PIL import Image, ImageDraw
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt

ROOT = '/NicoStreet'


def pictogram(kind):
    """Standing red or walking green figure on a dark lamp, as in Spanish pedestrian lights."""
    colour = (255, 40, 25) if kind == 'red' else (30, 255, 120)
    image = Image.new('RGB', (256, 256), (12, 12, 12))
    d = ImageDraw.Draw(image)
    d.ellipse((108, 28, 148, 68), fill=colour)
    if kind == 'red':
        d.rounded_rectangle((100, 74, 156, 150), 14, fill=colour)
        for x in (84, 160):
            d.rounded_rectangle((x, 78, x+12, 146), 6, fill=colour)
        for x in (104, 132):
            d.rounded_rectangle((x, 140, x+20, 232), 8, fill=colour)
    else:
        d.line((130, 78, 122, 150), fill=colour, width=38)
        d.line((124, 146, 88, 228), fill=colour, width=20)
        d.line((126, 146, 160, 184), fill=colour, width=20)
        d.line((160, 184, 164, 230), fill=colour, width=18)
        d.line((132, 86, 92, 134), fill=colour, width=14)
        d.line((134, 86, 172, 126), fill=colour, width=14)
    path = Path(tempfile.gettempdir())/f'nico_lamp_{kind}.png'
    image.save(path)
    return str(path)


def lamp(stage, path, centre, side, kind):
    """Emissive textured square facing -x (towards the robot)."""
    x, y, z = centre
    h = side/2
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([(x, y+h, z-h), (x, y-h, z-h), (x, y-h, z+h), (x, y+h, z+h)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, 'varying').Set(
        Vt.Vec2fArray([(0, 0), (1, 0), (1, 1), (0, 1)]))
    base = f'{ROOT}/Looks/lamp_{kind}'
    material = UsdShade.Material.Define(stage, base)
    shader = UsdShade.Shader.Define(stage, base+'/s')
    shader.CreateIdAttr('UsdPreviewSurface')
    reader = UsdShade.Shader.Define(stage, base+'/st')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.String).Set('st')
    texture = UsdShade.Shader.Define(stage, base+'/t')
    texture.CreateIdAttr('UsdUVTexture')
    texture.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(pictogram(kind))
    texture.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(
        reader.CreateOutput('result', Sdf.ValueTypeNames.Float2))
    texture.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(6, 6, 6, 1))
    rgb = texture.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
    shader.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.02))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return UsdGeom.XformCommonAPI(mesh)


def extrude(stage, path, outline, half, colour, box_material):
    """Side outline (y, z) extruded along x by +-half."""
    n = len(outline)
    points = [(-half, y, z) for y, z in outline]+[(half, y, z) for y, z in outline]
    counts, indices = [n, n], list(range(n))+[n+i for i in reversed(range(n))]
    for i in range(n):
        j = (i+1) % n
        counts.append(4)
        indices += [i, n+i, n+j, j]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateDoubleSidedAttr(True)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(box_material(colour))


def car(stage, path, colour, look):
    """Hatchback 4.2 m long pointing to +y."""
    root = UsdGeom.Xform.Define(stage, path)
    body = [(-2.1, .35), (-2.1, .85), (-1.95, .98), (1.0, .95), (1.95, .78), (2.1, .6), (2.1, .3), (1.8, .22), (-1.9, .22)]
    cabin = [(-1.95, .95), (-1.55, 1.42), (-1.2, 1.48), (.1, 1.46), (1.0, .95)]
    glass = [(-1.75, 1.0), (-1.45, 1.37), (.05, 1.39), (.8, 1.0)]
    extrude(stage, path+'/body', body, .88, colour, look)
    extrude(stage, path+'/cabin', cabin, .74, colour, look)
    extrude(stage, path+'/glass', glass, .755, (.03, .04, .05), look)
    front = [(.16, 1.41), (.93, 1.0), (.99, 1.0), (.2, 1.42)]
    extrude(stage, path+'/windscreen', front, .68, (.03, .04, .05), look)
    extrude(stage, path+'/pillar', [(-.55, 1.0), (-.55, 1.4), (-.47, 1.4), (-.47, 1.0)], .765, colour, look)
    for i, (x, y) in enumerate([(-.8, 1.3), (.8, 1.3), (-.8, -1.3), (.8, -1.3)]):
        for name, radius, width, tone in (('tyre', .32, .22, (.02, .02, .02)), ('rim', .2, .24, (.55, .55, .57))):
            wheel = UsdGeom.Cylinder.Define(stage, f'{path}/{name}{i}')
            wheel.CreateRadiusAttr(radius)
            wheel.CreateHeightAttr(width)
            wheel.CreateAxisAttr('X')
            UsdGeom.XformCommonAPI(wheel).SetTranslate(Gf.Vec3d(x, y, .32))
            UsdShade.MaterialBindingAPI.Apply(wheel.GetPrim()).Bind(look(tone))
    for i, x in enumerate((-.62, .62)):
        for name, y, tone, glow in (('head', 2.07, (1, 1, .9), 3), ('tail', -2.09, (.8, .02, .02), 1)):
            light = UsdGeom.Cube.Define(stage, f'{path}/{name}{i}')
            light.CreateSizeAttr(1.0)
            api = UsdGeom.XformCommonAPI(light)
            api.SetTranslate(Gf.Vec3d(x, y, .66))
            api.SetScale(Gf.Vec3f(.34, .1, .14))
            UsdShade.MaterialBindingAPI.Apply(light.GetPrim()).Bind(look(tone, glow))
    for i, y in enumerate((2.12, -2.12)):
        plate = UsdGeom.Cube.Define(stage, f'{path}/plate{i}')
        plate.CreateSizeAttr(1.0)
        api = UsdGeom.XformCommonAPI(plate)
        api.SetTranslate(Gf.Vec3d(0, y, .45))
        api.SetScale(Gf.Vec3f(.52, .02, .11))
        UsdShade.MaterialBindingAPI.Apply(plate.GetPrim()).Bind(look((.9, .9, .9)))
    return UsdGeom.XformCommonAPI(root)


def build(stage, config, box):
    import __main__
    road, width = config.get('road', 4.0), config.get('width', 6.0)
    middle, end = road+width/2, road+width

    def look(colour, glow=0.0):
        name = 's' + '_'.join(str(int(c*255)) for c in colour) + ('g' if glow else '')
        return __main__.material(stage, name, colour, glow)
    UsdGeom.Xform.Define(stage, ROOT)
    flat = dict(collide=False)
    box(stage, ROOT+'/kerb_a', (road-10, 0, .002), (20, 90, .004), (.5, .49, .47), **flat)
    box(stage, ROOT+'/kerb_b', (end+10, 0, .002), (20, 90, .004), (.5, .49, .47), **flat)
    box(stage, ROOT+'/asphalt', (middle, 0, .003), (width, 90, .006), (.075, .075, .08), **flat)
    for i, x in enumerate((road-.08, end+.08)):
        box(stage, f'{ROOT}/edge{i}', (x, 0, .004), (.16, 90, .008), (.68, .67, .64), **flat)
    bars = int(width)  # Spanish zebra: 0.5 m bars and gaps, parallel to the traffic
    for k in range(bars):
        box(stage, f'{ROOT}/bar{k}', (road+(k+.5)*width/bars, 0, .005), (.5, 4.0, .009), (.85, .85, .85), **flat)
    for k, y in enumerate(list(range(-42, -4, 5))+list(range(6, 44, 5))):
        box(stage, f'{ROOT}/dash{k}', (middle, y, .005), (.12, 2.0, .009), (.8, .8, .8), **flat)
    tones = [(.62, .45, .33), (.7, .66, .58), (.55, .3, .24), (.75, .72, .66)]
    for k in range(8):
        y, tall = -36+k*10.3, (9, 12, 8, 14)[k % 4]
        box(stage, f'{ROOT}/house{k}', (end+11, y, tall/2), (8, 9.6, tall), tones[k % 4], collide=True)
        for f in range(tall//3):
            for w in range(3):
                box(stage, f'{ROOT}/win{k}_{f}_{w}', (end+6.98, y-3+3*w, 1.9+f*3), (.06, 1.3, 1.4), (.08, .11, .15), **flat)
    if not stage.GetPrimAtPath('/World/Sky'):
        sky = UsdLux.DomeLight.Define(stage, ROOT+'/sky')
        sky.CreateIntensityAttr(700)
        sky.CreateColorAttr(Gf.Vec3f(.75, .87, 1.0))
        sun = UsdLux.DistantLight.Define(stage, ROOT+'/sun')
        sun.CreateIntensityAttr(1800)
        sun.CreateAngleAttr(1.0)
        UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(-40, 25, 0))
    movers = []
    light = config.get('light')
    if light:
        x, y = end+.6, -2.6
        box(stage, ROOT+'/post', (x+.12, y, 1.25), (.1, .1, 2.5), (.25, .27, .25))
        box(stage, ROOT+'/housing', (x+.1, y, 2.45), (.18, .34, .68), (.03, .03, .03), **flat)
        lamps = {kind: lamp(stage, f'{ROOT}/{kind}', (x-.005, y, z), .27, kind)
                 for kind, z in (('red', 2.61), ('green', 2.29))}
        state = [None]

        def switch(now):
            t = (now+light.get('offset', 0)) % (light['red']+light['green'])
            colour = 'red' if t < light['red'] else 'green'
            if t > light['red']+light['green']-light.get('blink', 0) and now % 1.0 < 0.5:
                colour = 'off'
            if colour != state[0]:
                state[0] = colour
                print(f'[street] t={now:.1f} pedestrian light {colour}', flush=True)
                for kind, item in lamps.items():
                    # Hiding takes the renderer about a second, longer than a blink: take it underground.
                    item.SetTranslate(Gf.Vec3d(0, 0, 0 if kind == colour else -20))
        movers.append(switch)
    colours = [(.6, .03, .03), (.75, .76, .78), (.05, .12, .35)]
    for i, spec in enumerate(config.get('cars', [])):
        lane = spec.get('lane', 0)
        api = car(stage, f'{ROOT}/car{i}', colours[i % 3], look)
        x, way = (road+width*.27, 1) if lane == 0 else (road+width*.73, -1)
        api.SetRotate(Gf.Vec3f(0, 0, 0 if way > 0 else 180))

        def drive(now, spec=spec, api=api, x=x, way=way):
            y, last = -45.0, config.get('cars_until', 1e9)
            if spec.get('parked') is not None:
                y = spec['parked']*way
            elif spec.get('yields') and now >= spec['start']:
                v, brake, stop = spec['speed'], 2.0, -2.0-4.0-2.1  # crossing, gap and half a car
                cruise = max(0.0, (stop+40-v*v/2/brake)/v)
                t = now-spec['start']
                tau = min(max(0.0, t-cruise), v/brake)
                y = -40+v*min(t, cruise)+v*tau-brake*tau*tau/2
            elif now >= spec['start']:
                turn = (now-spec['start'])//spec['every']
                if spec['start']+turn*spec['every'] < last:
                    y = min(45.0, -40+spec['speed']*(now-spec['start']-turn*spec['every']))
            api.SetTranslate(Gf.Vec3d(x, way*y, -3.0 if abs(y) >= 45 else 0.0))
        movers.append(drive)
    return movers
