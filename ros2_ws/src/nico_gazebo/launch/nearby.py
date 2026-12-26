"""Lighter copy of a Gazebo world: only the tiles near the dog, at the chosen speed. The original is not touched."""
import json
import math
from pathlib import Path
import re

FOLDER = Path.home()/'.ros/nico_gazebo'


def bounds(path):
    """Box of the first mesh of a GLB, reading only its header."""
    with open(path, 'rb') as file:
        file.seek(12)
        size = int.from_bytes(file.read(4), 'little')
        file.seek(20)
        info = json.loads(file.read(size))
    box = info['accessors'][info['meshes'][0]['primitives'][0]['attributes']['POSITION']]
    return box['min'], box['max']


RAMPS = '''<model name="vados"><static>true</static><link name="link">
<collision name="c"><geometry><mesh><uri>{0}</uri></mesh></geometry></collision>
<visual name="v"><geometry><mesh><uri>{0}</uri></mesh></geometry><material><ambient>0.45 0.44 0.42 1</ambient>
<diffuse>0.45 0.44 0.42 1</diffuse></material></visual></link></model>
'''


def nearby_world(world, x, y, radius, speed, extra='', ramps=''):
    """Path of a copy without the tiles (names ending in _i_j) farther than radius metres from (x, y).

    speed is the real time factor asked to Gazebo: 0.5 gives everything twice the time to compute.
    extra is a file with more SDF models, for instance something that cuts a pavement. ramps: a mesh with the lowered
    kerbs of the crossings, which the model of the neighbourhood lacks.
    """
    world = Path(world)
    folder = world.parent.resolve()
    near = {}

    def keep(match):
        mesh = re.search(r'<uri>(meshes/[^<]+)</uri>', match[0])
        if not mesh:
            return match[0]
        if mesh[1] not in near:
            low, high = bounds(folder/mesh[1])
            near[mesh[1]] = math.hypot(max(low[0]-x, 0, x-high[0]), max(low[1]-y, 0, y-high[1])) <= radius
        return match[0] if near[mesh[1]] else ''
    text = re.sub(r'<(visual|collision) name="[^"]+_n?\d+_n?\d+">.*?</\1>', keep, world.read_text(), flags=re.S)
    text = re.sub(r'(<real_time_factor>)[^<]*', rf'\g<1>{speed}', text)
    # The copy is in another folder, so its relative paths become absolute.
    text = re.sub(r'>((?:\.\./|meshes/|people/)[^<>]+)<', lambda m: f'>{(folder/m[1]).resolve()}<', text)
    more = (Path(extra).expanduser().read_text() if extra else '')+(RAMPS.format(Path(ramps).resolve()) if ramps else '')
    if more:
        head, end = text.rsplit('</world>', 1)
        text = head+more+'</world>'+end
    FOLDER.mkdir(parents=True, exist_ok=True)
    copy = FOLDER/world.name
    copy.write_text(text)
    return copy
