"""Figures of the thesis from the measured data in resultados/."""
import json
import sys

import numpy as np

from estilo import AQUA, BLUE, CRITICAL, DATA, GOOD, INK, ORANGE, RAMP, SOFT, plt, save


def load(name):
    return json.loads((DATA/f'{name}.json').read_text())


def montecarlo():
    rows = load('montecarlo')['reach']
    figure, (left, right) = plt.subplots(1, 2, figsize=(6.3, 2.7), layout='constrained')
    for colour, speed in zip(RAMP, (20, 30, 50)):
        case = [r for r in rows if r['kmh'] == speed]
        x = [r['reach'] for r in case]
        left.fill_between(x, [100*r['low'] for r in case], [100*r['high'] for r in case], color=colour, alpha=.12, lw=0)
        left.plot(x, [100*r['rate'] for r in case], color=colour, marker='o', ms=4.5, label=f'{speed} km/h')
        right.plot(x, [100*r['crossed']/r['trials'] for r in case], color=colour, marker='o', ms=4.5)
    left.axvline(10, color=SOFT, ls=(0, (6, 4)), lw=1.2)
    left.annotate('alcance\nactual', (10, 4), xytext=(5, 0), textcoords='offset points', color=SOFT, fontsize=8)
    left.set(ylabel='Cruces con conflicto (%)', xlabel='Distancia a la que se ve el coche (m)', ylim=(0, 60), xlim=(0, 155))
    right.set(ylabel='Cruza antes de 150 s (%)', xlabel='Distancia a la que se ve el coche (m)', ylim=(0, 105), xlim=(0, 155))
    left.legend(title='Velocidad del tráfico', fontsize=8, title_fontsize=8)
    save(figure, 'mc_alcance')


def montecarlo_yield():
    rows = load('montecarlo')['yield']
    figure, axis = plt.subplots(figsize=(4.6, 2.7), layout='constrained')
    for colour, (speed, flow) in zip((BLUE, ORANGE, AQUA), ((30, 200), (50, 200), (30, 50))):
        case = [r for r in rows if r['kmh'] == speed and r['flow'] == flow]
        x = [100*r['polite'] for r in case]
        axis.fill_between(x, [100*r['low'] for r in case], [100*r['high'] for r in case], color=colour, alpha=.12, lw=0)
        axis.plot(x, [100*r['rate'] for r in case], color=colour, marker='o', ms=4.5, label=f'{speed} km/h, {flow} coches/h por carril')
    axis.set(xlabel='Conductores que ceden el paso (%)', ylabel='Cruces con conflicto (%)', ylim=(0, 24))
    axis.legend(fontsize=8)
    save(figure, 'mc_ceden')


def montecarlo_sensitivity():
    data = load('montecarlo')
    figure, axes = plt.subplots(1, 3, figsize=(6.3, 2.3), layout='constrained', sharey=True)
    for axis, key, column, label, scale in zip(
            axes, ('detect', 'clear_time', 'flow'), ('detect', 'clear_time', 'flow'),
            ('Detección por imagen (%)', 'Tiempo sin ver coches (s)', 'Coches por hora y carril'), (100, 1, 1)):
        rows = data[key]
        x, y = [scale*r[column] for r in rows], [100*r['rate'] for r in rows]
        axis.errorbar(x, y, yerr=[[100*(r['rate']-r['low']) for r in rows], [100*(r['high']-r['rate']) for r in rows]],
                      color=BLUE, marker='o', ms=4.5, elinewidth=1, capsize=0)
        axis.set(xlabel=label, ylim=(0, 60))
    axes[0].set_title('Alcance 80 m, 30 km/h', fontsize=8.5, color=SOFT)
    axes[1].set_title('Alcance 10 m, 30 km/h', fontsize=8.5, color=SOFT)
    axes[2].set_title('Alcance 120 m, 50 km/h', fontsize=8.5, color=SOFT)
    axes[0].set_ylabel('Conflictos (%)')
    save(figure, 'mc_sensibilidad')


def gait():
    figure, axes = plt.subplots(1, 2, figsize=(6.3, 2.7), layout='constrained')
    for axis, key, unit, top in zip(axes, ('v', 'w'), ('Velocidad lineal (m/s)', 'Velocidad angular (rad/s)'), (1.0, 1.35)):
        axis.plot([0, top], [0, top], color=SOFT, ls=(0, (6, 4)), lw=1.2)
        for name, colour, label in (('marcha_antes', ORANGE, 'Ganancia 1,50 (original)'), ('marcha_despues', BLUE, 'Ganancia 0,80 (calibrada)')):
            rows = [r for r in load(name) if (r['w'] == 0 if key == 'v' else r['v'] == 0 and r['w'] > 0) and (r['v'] or r['w'])]
            up = [r for r in rows if r['height'] > .25]
            down = [r for r in rows if r['height'] <= .25]
            axis.plot([0]+[r[key] for r in up], [0]+[r['measured_'+key] for r in up], color=colour, marker='o', ms=4.5, label=label)
            for r in down:
                axis.plot(r[key], r['measured_'+key], marker='x', ms=9, mew=2, color=CRITICAL, ls='')
                axis.annotate('se cae', (r[key], r['measured_'+key]), xytext=(-8, -13), ha='center', textcoords='offset points', fontsize=8.5, color=INK)
        axis.set(xlabel=unit+' pedida', ylabel='medida', xlim=(0, top), ylim=(0, 1.35))
    axes[0].annotate('ideal', (.93, .93), xytext=(-4, -12), textcoords='offset points', color=SOFT, fontsize=8)
    axes[0].legend(fontsize=8, loc='upper left')
    save(figure, 'marcha')


def stops():
    faults = [r for r in load('rep_faults') if r['ok']]
    groups = [('Botón de parada', [r for r in load('rep_estop') if r['ok']]),
              ('Soltar joystick', [r for r in load('rep_guided') if r['ok'] and r['passed']])]
    groups += [(label, [r for r in faults if r['fault'] == key]) for label, key in (
        ('motion_gate congelado', 'motion_gate'), ('LiDAR sin datos', 'lidar'), ('Anillo desconectado', 'anillo'),
        ('Nav2 congelado', 'nav2'), ('Cámara sin datos', 'camara'))]
    figure, axes = plt.subplots(1, 2, figsize=(6.3, 2.9), layout='constrained', sharey=True)
    rng = np.random.default_rng(0)
    for axis, key, label in zip(axes, ('seconds', 'metres'), ('Tiempo hasta parar (s)', 'Distancia recorrida (m)')):
        for i, (_, rows) in enumerate(groups):
            values = np.array([r[key] for r in rows])
            axis.scatter(values, i+rng.uniform(-.16, .16, len(values)), s=20, color=BLUE, alpha=.55, lw=0)
            axis.plot([values.mean()]*2, [i-.3, i+.3], color=INK, lw=1.6)
            axis.annotate(f'{values.mean():.2f}'.replace('.', ','), (values.max(), i), xytext=(7, -3), textcoords='offset points', fontsize=8.5)
        axis.set(xlabel=label, xlim=(0, None))
        axis.margins(x=.18)
        axis.grid(axis='y', visible=False)
    axes[0].set_yticks(range(len(groups)), [g[0] for g in groups])
    axes[0].invert_yaxis()
    save(figure, 'paradas')


def voice():
    series = [('Instrucciones originales (50)', 'voz_antes', '#b9b9b9'), ('Instrucciones nuevas (50)', 'voz', BLUE),
              ('Instrucciones nuevas, frases no vistas (30)', 'voz_nuevas', AQUA)]
    keys = [('ok_action', 'Intención'), ('ok_place', 'Lugar u objeto'), ('ok_environment', 'Interior o exterior')]
    figure, axis = plt.subplots(figsize=(6.0, 2.7), layout='constrained')
    for s, (label, name, colour) in enumerate(series):
        summary = load(name)['summary']
        for k, (key, _) in enumerate(keys):
            good, total = summary[key]
            axis.barh(k+(s-1)*.27, 100*good/total, height=.24, color=colour, label=label if k == 0 else None)
            axis.annotate(f'{good}/{total}', (100*good/total, k+(s-1)*.27), xytext=(4, -3), textcoords='offset points', fontsize=8.5)
    axis.set_yticks(range(3), [k[1] for k in keys])
    axis.invert_yaxis()
    axis.set(xlabel='Aciertos (%)', xlim=(0, 110), xticks=range(0, 101, 20))
    axis.grid(axis='y', visible=False)
    axis.legend(loc='lower center', bbox_to_anchor=(.45, 1.0), ncols=2, fontsize=8)
    save(figure, 'voz')


def joint_voice():
    rows = load('voz_conjunta')
    total, bars = len(rows), []
    for label, key in (('Modelo de lenguaje', 'llm'), ('Clasificador propio', 'small')):
        good = sum(r[key] for r in rows)
        bars.append((label, good, 0, total-good))
    bars.append(('Los dos juntos', *(sum(r['joint'] == k for r in rows) for k in ('ok', 'asks', 'wrong'))))
    figure, axis = plt.subplots(figsize=(6.0, 2.0), layout='constrained')
    for y, (_, *values) in enumerate(bars):
        left = 0
        for value, colour, label in zip(values, (BLUE, '#b9b9b9', '#d03b3b'), ('Correcta', 'Pregunta', 'Errónea')):
            axis.barh(y, value, left=left, height=.55, color=colour, edgecolor='white', linewidth=1.5, label=label if y == 2 else None)
            left += value
        axis.annotate(' + '.join(str(v) for v in values if v), (total, y), xytext=(4, -3), textcoords='offset points', fontsize=8.5)
    axis.set_yticks(range(3), [b[0] for b in bars])
    axis.invert_yaxis()
    axis.set(xlabel='Frases', xlim=(0, total*1.16), xticks=range(0, total+1, 30))
    axis.grid(axis='y', visible=False)
    axis.legend(loc='lower center', bbox_to_anchor=(.45, 1.0), ncols=3, fontsize=8)
    save(figure, 'voz_conjunta')


def search():
    rows = [r for i in (1, 2, 3) for r in load(f'rep_search{i}') if r['ok']]
    figure, (left, right) = plt.subplots(1, 2, figsize=(6.3, 2.5), layout='constrained')
    left.scatter([r['walked'] for r in rows], [r['time'] for r in rows], s=34, color=BLUE, edgecolor='white', lw=1)
    left.set(xlabel='Distancia recorrida (m)', ylabel='Duración (s)', xlim=(0, None), ylim=(0, None))
    right.scatter([r['distance'] for r in rows], [r['facing'] for r in rows], s=34, color=BLUE, edgecolor='white', lw=1)
    right.set(xlabel='Distancia final al objeto (m)', ylabel='Error de orientación (°)', xlim=(0, 2), ylim=(0, 30))
    save(figure, 'busqueda_rep')


def lights():
    rows = load('semaforo_tamano')
    figure, axis = plt.subplots(figsize=(5.6, 2.9), layout='constrained')
    x = [r['pixels'] for r in rows]
    for key, label, colour, y in (('barrido', 'Con barrido (3 etapas)', AQUA, -13), ('dos_etapas', 'Con ampliación (2 etapas)', ORANGE, 9), ('directo', 'Imagen completa', BLUE, -14)):
        axis.plot(x, [100*r[key]['right']/r['images'] for r in rows], color=colour, marker='o', ms=5, label=label)
    axis.axvspan(20, 45, color=SOFT, alpha=.09, lw=0)
    axis.annotate('tamaño visto por\nNico en un cruce', (32.5, 92), ha='center', fontsize=8, color=SOFT)
    axis.set(xlabel='Altura del semáforo en la imagen (píxeles)', ylabel='Color leído bien (%)', ylim=(0, 100), xlim=(8, 84))
    axis.legend(fontsize=8, loc='upper left', bbox_to_anchor=(0, 1.17), ncols=3, columnspacing=1.0, handlelength=1.4)
    save(figure, 'semaforo_tamano')


def training():
    import csv
    run = next((DATA.parent/'ia_modules/pedestrian_lights').glob('Sem*v11/runs/semaforo_peatones/yolo11s_finetune/results.csv'))
    rows = [{k.strip(): float(v) for k, v in r.items()} for r in csv.DictReader(open(run))]
    epoch = [r['epoch'] for r in rows]
    figure, (left, right) = plt.subplots(1, 2, figsize=(6.3, 2.6), layout='constrained')
    left.plot(epoch, [r['train/cls_loss'] for r in rows], color=BLUE, marker='o', ms=4, label='Entrenamiento')
    left.plot(epoch, [r['val/cls_loss'] for r in rows], color=ORANGE, marker='o', ms=4, label='Validación')
    left.set(xlabel='Época', ylabel='Error de clasificación', ylim=(0, None), xticks=epoch)
    left.legend(fontsize=8)
    right.plot(epoch, [r['metrics/mAP50(B)'] for r in rows], color=BLUE, marker='o', ms=4, label='mAP50')
    right.plot(epoch, [r['metrics/mAP50-95(B)'] for r in rows], color=ORANGE, marker='o', ms=4, label='mAP50-95')
    right.set(xlabel='Época', ylabel='Precisión media', ylim=(0, 1), xticks=epoch)
    right.legend(fontsize=8, loc='lower right')
    save(figure, 'entrenamiento')


def crossings():
    rows = load('rep_crossing')
    figure, axis = plt.subplots(figsize=(6.0, 2.9), layout='constrained')
    for i, r in enumerate(rows):
        axis.barh(i, r['needed'], color='#b9b9b9', height=.55, label='Espera obligada (rojo o tráfico)' if i == 0 else None)
        axis.barh(i, r['waited']-r['needed'], left=r['needed'], color=ORANGE, height=.55, edgecolor='white', label='Comprobación y confirmación' if i == 0 else None)
        axis.barh(i, r['crossing_time'], left=r['waited'], color=BLUE, height=.55, edgecolor='white', label='Cruzando' if i == 0 else None)
    axis.set_yticks(range(len(rows)), [f"{i+1} · {'semáforo' if r['light'] else 'sin semáforo'}" for i, r in enumerate(rows)], fontsize=8)
    axis.invert_yaxis()
    axis.grid(axis='y', visible=False)
    axis.set(xlabel='Tiempo desde que se detiene en el bordillo (s)')
    axis.legend(fontsize=8, loc='lower center', bbox_to_anchor=(.45, 1.0), ncols=3)
    save(figure, 'cruces_rep')


def house():
    """Path of the object missions in Isaac Sim over the map of the house."""
    import matplotlib.image as mpimg
    from matplotlib.patches import Circle
    missions = [p for p in sorted((DATA/'isaac').glob('*.json')) if 'object' in json.loads(p.read_text())]
    grid = mpimg.imread(DATA.parent/'ros2_ws/src/robot_nico/maps/aws_house.pgm').astype(float)
    height, width = grid.shape
    shade = np.where(grid < 100, .25, np.where(grid > 230, 1.0, .88))
    figure, axis = plt.subplots(figsize=(6.0, 4.0), layout='constrained')
    axis.imshow(shade, cmap='gray', vmin=0, vmax=1, extent=(-9.62, -9.62+.05*width, -5.83, -5.83+.05*height))
    for colour, path in zip((BLUE, ORANGE, AQUA), missions):
        data = json.loads(path.read_text())
        track = np.array([p[1:3] for p in data['path']])
        axis.plot(*track.T, color=colour, lw=2, label=data['target'].capitalize())
        axis.plot(*track[0], marker='o', ms=6, color=colour, mec='white')
        axis.plot(*data['object'][:2], marker='*', ms=13, color=colour, mec='white')
    axis.set(xlabel='x (m)', ylabel='y (m)')
    axis.grid(False)
    axis.legend(fontsize=8, loc='upper left', bbox_to_anchor=(0, 1.1), ncols=3)
    save(figure, 'isaac_casa')


def ground():
    """Global costmap on an empty street, before and after estimating the ground."""
    figure, axes = plt.subplots(1, 2, figsize=(6.3, 3.0), layout='constrained', sharey=True)
    for axis, key, title in zip(axes, ('antes', 'despues'), ('Umbral de altura fijo', 'Suelo estimado en cada barrido')):
        data = np.load(DATA/f'isaac/suelo_{key}.npz')
        grid, path, t = data['grid'].astype(int), data['path'], float(data['t'])
        axis.imshow(np.where(grid == 100, .15, np.where(grid > 0, .85, 1.0)), cmap='gray', vmin=0, vmax=1, extent=(-8, 22, -15, 15))
        done = path[path[:, 0] <= t]
        axis.plot(path[:, 1], path[:, 2], color=ORANGE, lw=1.6)
        axis.plot(*done[-1, 1:3], marker='o', ms=7, color=BLUE, mec='white')
        axis.set(xlabel='x (m)', xlim=(-6, 16), ylim=(-9, 9))
        axis.set_title(title, fontsize=9.5)
        axis.grid(False)
    axes[0].set_ylabel('y (m)')
    save(figure, 'suelo')


def isaac_crossing():
    data = json.loads((DATA/'isaac/cruce.json').read_text())
    path = np.array([[p[0], p[1]] for p in data['path']])
    street, end = data['street'], data['end']
    # The street ran on the clock of the scene, faster than the one of physics and ROS.
    street['light'] = {k: v*data.get('clock_ratio', 1.0) for k, v in street['light'].items()}
    light = {'blink': 0, 'offset': 0} | street['light']
    cycle = light['red']+light['green']
    figure, axis = plt.subplots(figsize=(6.3, 3.1), layout='constrained')
    axis.axhspan(street['road'], street['road']+street['width'], color=SOFT, alpha=.13, lw=0)
    axis.annotate('calzada', (end, street['road']+.5), xytext=(-4, -3), textcoords='offset points', ha='right', fontsize=8, color=SOFT)
    axis.plot(path[:, 0], path[:, 1], color=BLUE)
    names = {'inspect': 'mira a los lados', 'waiting': 'espera', 'ready': 'ofrece cruzar', 'crossing': 'cruza'}
    for t, phase in data['phases']:
        if phase in names:
            axis.axvline(t, color=SOFT, lw=.8, ls=(0, (4, 3)))
            axis.annotate(names[phase], (t, 1), xycoords=('data', 'axes fraction'), xytext=(3, -3), textcoords='offset points',
                          rotation=90, va='top', fontsize=8, color=INK)
    steady = light['green']-light['blink']
    spans = [(0, light['red'], CRITICAL), (light['red'], steady, GOOD)]
    spans += [(light['red']+steady+k, .5, GOOD) for k in np.arange(.5, light['blink'], 1.0)]
    for i in range(int((end+light['offset'])//cycle)+1):
        for start, length, colour in spans:
            a, b = i*cycle+start-light['offset'], i*cycle+start+length-light['offset']
            if b > 0 and a < end:
                axis.broken_barh([(max(a, 0), min(b, end)-max(a, 0))], (-1.6, .5), color=colour, lw=0)
    axis.annotate('semáforo', (0, -1.0), fontsize=8, color=SOFT)
    axis.set(xlabel='Tiempo simulado (s)', ylabel='Posición del robot (m)', xlim=(0, end), ylim=(-1.7, max(13.5, path[:, 1].max()+.5)))
    save(figure, 'isaac_cruce')


if __name__ == '__main__':
    chosen = sys.argv[1:] or ['montecarlo', 'montecarlo_yield', 'montecarlo_sensitivity', 'gait', 'stops', 'voice', 'joint_voice', 'search', 'lights', 'training', 'crossings', 'house', 'isaac_crossing', 'ground']
    for name in chosen:
        globals()[name]()
        print(name)
