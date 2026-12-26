"""What to tell a blind person about the detections and the LiDAR, in Spanish and without inventing anything."""
import math
import re

# Label of the detector -> singular with its article, plural.
NAMES = {
    'person': ('una persona', 'personas'), 'bicycle': ('una bicicleta', 'bicicletas'), 'car': ('un coche', 'coches'),
    'motorcycle': ('una moto', 'motos'), 'bus': ('un autobús', 'autobuses'), 'truck': ('un camión', 'camiones'),
    'traffic light': ('un semáforo', 'semáforos'), 'fire hydrant': ('una boca de riego', 'bocas de riego'),
    'stop sign': ('una señal de stop', 'señales de stop'), 'parking meter': ('un parquímetro', 'parquímetros'),
    'bench': ('un banco', 'bancos'), 'cat': ('un gato', 'gatos'), 'dog': ('un perro', 'perros'),
    'backpack': ('una mochila', 'mochilas'), 'umbrella': ('un paraguas', 'paraguas'),
    'handbag': ('un bolso', 'bolsos'), 'suitcase': ('una maleta', 'maletas'), 'bottle': ('una botella', 'botellas'),
    'cup': ('una taza', 'tazas'), 'bowl': ('un cuenco', 'cuencos'), 'chair': ('una silla', 'sillas'),
    'couch': ('un sofá', 'sofás'), 'potted plant': ('una planta', 'plantas'), 'bed': ('una cama', 'camas'),
    'dining table': ('una mesa', 'mesas'), 'toilet': ('un váter', 'váteres'), 'tv': ('una televisión', 'televisiones'),
    'laptop': ('un portátil', 'portátiles'), 'cell phone': ('un móvil', 'móviles'), 'book': ('un libro', 'libros'),
    'microwave': ('un microondas', 'microondas'), 'oven': ('un horno', 'hornos'), 'sink': ('un lavabo', 'lavabos'),
    'refrigerator': ('una nevera', 'neveras'), 'clock': ('un reloj', 'relojes'), 'vase': ('un jarrón', 'jarrones'),
    'door': ('una puerta', 'puertas')}
NUMBERS = {2: 'dos', 3: 'tres', 4: 'cuatro'}


def article(name):
    """'coche' -> 'un coche', if it is one of the known objects; otherwise as it is."""
    for one, _ in NAMES.values():
        if one.split(' ', 1)[1] == name.lower():
            return one
    return name


def merge(frames, near=0.8):
    """frames: lists of (label, right, forward) in metres. Keeps what appears in most frames, once each."""
    groups = []
    for index, frame in enumerate(frames):
        for label, right, forward in frame:
            for group in groups:
                a, b = group['at'][-1]
                if group['label'] == label and math.hypot(a-right, b-forward) < near+0.15*forward \
                        and index not in group['frames']:
                    break
            else:
                group = dict(label=label, at=[], frames=set())
                groups.append(group)
            group['at'].append((right, forward))
            group['frames'].add(index)
    least = max(1, math.ceil(len(frames)/2))
    found = []
    for group in groups:
        if len(group['frames']) >= least and group['label'] in NAMES:
            right, forward = (sorted(v)[len(v)//2] for v in zip(*group['at']))
            found.append((group['label'], right, forward))
    return sorted(found, key=lambda f: math.hypot(*f[1:]))


def metres(distance):
    whole = max(1, round(distance))
    return 'a un metro' if whole == 1 else f'a {whole} metros'


def describe(found, most=4):
    """'Veo un coche delante, a 3 metros, y dos personas a la derecha, la más cercana a 5 metros.'"""
    groups = {}
    for label, right, forward in found:
        angle = math.degrees(math.atan2(right, forward))
        side = 'delante' if abs(angle) < 12 else 'a la derecha' if angle > 0 else 'a la izquierda'
        groups.setdefault((label, side), []).append(math.hypot(right, forward))
    parts = []
    for (label, side), distances in list(groups.items())[:most]:
        one, many = NAMES[label]
        if len(distances) == 1:
            parts.append(f'{one} {side}, {metres(distances[0])}')
        else:
            count = NUMBERS.get(len(distances), 'varias' if one.startswith('una') else 'varios')
            nearest = 'la más cercana' if one.startswith('una') else 'el más cercano'
            parts.append(f'{count} {many} {side}, {nearest} {metres(min(distances))}')
    if not parts:
        return 'No reconozco ningún objeto delante.'
    return 'Veo '+('; '.join(parts[:-1])+' y ' if len(parts) > 1 else '')+parts[-1]+'.'


def only_seen(frames):
    """The same without knowing where: frames are lists of labels. For when nothing says at what distance they are."""
    count = {}
    for frame in frames:
        for label in set(frame):
            count[label] = count.get(label, 0)+1
    seen = [NAMES[label][0] for label, n in sorted(count.items()) if label in NAMES and n >= max(1, math.ceil(len(frames)/2))]
    if not seen:
        return describe([])
    return 'Veo '+(', '.join(seen[:-1])+' y ' if len(seen) > 1 else '')+seen[-1]+', pero no sé a qué distancia.'


def free_ahead(ranges, angle_min, step, half_width=0.35, far=8.0):
    """Metres free straight ahead for the dog and the person, from a scan around the body."""
    nearest = far
    for i, r in enumerate(ranges):
        if math.isfinite(r):
            a = angle_min+i*step
            x, y = r*math.cos(a), r*math.sin(a)
            if 0.4 < x < nearest and abs(y) < half_width:
                nearest = x
    return nearest-0.42  # from the nose


def say_free(distance):
    if distance < 1.0:
        return 'Tienes algo justo delante, a menos de un metro.'
    if distance < 6.0:
        return f'De frente hay {"un metro libre" if round(distance) == 1 else f"unos {round(distance)} metros libres"}.'
    return 'De frente el paso está libre al menos seis metros.'


def clean(text, sentences=3):
    """The voice reads it as it is: no Markdown and no speeches."""
    text = re.sub(r'\s+', ' ', re.sub(r'[*_#`>]+', '', text)).strip()
    return ' '.join(re.split(r'(?<=[.!?])\s+', text)[:sentences])
