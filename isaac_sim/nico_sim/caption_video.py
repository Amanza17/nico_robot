"""Add what Nico says (and the ring actions) to a mission video, at real speed.

  python3 caption_video.py MISSION.json VIDEO.mp4 OUT.mp4 ["texto fijo"]
"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

data, video, out = json.loads(Path(sys.argv[1]).read_text()), sys.argv[2], sys.argv[3]
fixed = sys.argv[4] if len(sys.argv) > 4 else 'Simulación (Isaac Sim)'
length = float(subprocess.check_output(['ffprobe', '-v', 'error', '-show_entries', 'format=duration',
                                        '-of', 'csv=p=0', video]))
scale = data['end']/length
names = {'up': 'Joystick: adelante', 'down': 'Joystick: atrás', 'left': 'Joystick: izquierda',
         'right': 'Joystick: derecha', 'stop': 'Botón: parada', 'confirm': 'Botón A', 'mode': 'Botón B: modo guiado',
         '': 'Joystick suelto'}
lines = [(t, f'Nico: {text}') for t, text in data['said']]
lines += [(t, 'Persona: pulsa A') for t in data.get('presses', [])]
lines += [(m[0], f'Persona: {names[m[1]]}') for m in data.get('marks', [])]
lines.sort()


def stamp(t):
    return f'{int(t//3600):02d}:{int(t//60)%60:02d}:{t%60:06.3f}'.replace('.', ',')


with tempfile.TemporaryDirectory() as folder:
    subtitles = Path(folder)/'s.srt'
    subtitles.write_text('\n'.join(
        f'{i+1}\n{stamp(t)} --> {stamp(max(t+.4, min(t+4.5, lines[i+1][0] if i+1 < len(lines) else 1e9)))}\n{text}\n'
        for i, (t, text) in enumerate(lines)))
    note = Path(folder)/'n.txt'
    note.write_text(fixed)
    subprocess.run(['ffmpeg', '-v', 'error', '-y', '-i', video, '-vf',
                    f"setpts=PTS*{scale},subtitles={subtitles}:force_style='Fontsize=20,BorderStyle=4,"
                    f"BackColour=&H90000000,Outline=0,Shadow=0,MarginV=18',"
                    f'drawtext=textfile={note}:x=14:y=12:fontsize=17:fontcolor=white:box=1:boxcolor=black@0.45:boxborderw=6',
                    '-r', '30', '-c:v', 'libx264', '-crf', '23', '-pix_fmt', 'yuv420p', out], check=True)
