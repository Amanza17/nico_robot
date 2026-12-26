"""Copia del mundo con camaras fijas para las pruebas. nombre:x,y,alto,tx,ty,talto ..."""
import math, sys
from pathlib import Path
R = Path(__file__).resolve().parent.parent; sys.path.insert(0, str(R/'tools'))
from lib import terrain
b = ''
for a in sys.argv[1:]:
    n, p = a.split(':'); x, y, h, tx, ty, th = map(float, p.split(',')); z = float(terrain(x, y))+h; d = (tx-x, ty-y, float(terrain(tx, ty))+th-z)
    b += f'<model name="cam_{n}"><static>true</static><pose>{x} {y} {z} 0 {-math.atan2(d[2], math.hypot(d[0], d[1]))} {math.atan2(d[1], d[0])}</pose><link name="l"><sensor name="c" type="camera"><always_on>1</always_on><update_rate>1</update_rate><topic>/cam/{n}</topic><camera><horizontal_fov>1.25</horizontal_fov><image><width>1280</width><height>720</height></image><clip><near>.1</near><far>3000</far></clip></camera></sensor></link></model>'
(R/'gazebo/_prueba.sdf').write_text((R/'gazebo/urjc_fuenlabrada.sdf').read_text().replace('</world>', b+'</world>'))
