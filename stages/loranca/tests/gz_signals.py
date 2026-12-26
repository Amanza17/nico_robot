"""Gazebo en marcha (gz sim -s): fuerza un semaforo, mira que la lente y el estado cambian, y que un robot parado en la calzada detiene los coches."""
import glob, json, sys, time
for p in glob.glob('/opt/ros/jazzy/opt/gz_*_vendor/lib/python*')+glob.glob('/opt/ros/jazzy/opt/gz_*_vendor/lib/python*/site-packages'): sys.path.insert(0, p)
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.boolean_pb2 import Boolean
n = Node(); S, P = {}, {}
n.subscribe(StringMsg, '/campus/traffic_lights', lambda m: S.update(json.loads(m.data)))
n.subscribe(Pose_V, '/world/loranca/pose/info', lambda m: P.update({q.name: (q.position.x, q.position.y, q.position.z) for q in m.pose if q.name.startswith(('coche_', 'robot'))}))
t = time.time()
while (not S or not P) and time.time()-t < 40: time.sleep(.2)
pub = n.advertise('/campus/force_signal', StringMsg); time.sleep(1); g, otra = 'dolores_ibarruri', 'avenida_fraternidad'; ok, cruzado = True, False
for mode, want in (('peatones', ('rojo', 'verde')), ('vehiculos', ('verde', 'rojo')), ('auto', None)):
    pub.publish(StringMsg(data=f'{g} {mode}')); t = time.time(); trace = []
    while time.time()-t < 22:
        s = (S[g]['vehiculos'], S[g]['peatones']); cruzado |= S[g]['vehiculos'] in ('verde', 'ambar') and S[otra]['vehiculos'] in ('verde', 'ambar')
        if not trace or trace[-1] != s: trace.append(s)
        if want is None or s == want: break
        time.sleep(.05)
    r = want is None or trace[-1] == want; ok &= r; print(mode, 'OK' if r else 'FALLO', trace)
print('verde a la vez en las dos calles:', 'SI' if cruzado else 'nunca'); ok &= not cruzado
# robot delante de un coche en marcha
A = dict(P); time.sleep(1); B = dict(P); fast = [(k, A[k], B[k]) for k in B if k in A and B[k][2] > -20 and 6 < ((B[k][0]-A[k][0])**2+(B[k][1]-A[k][1])**2)**.5 < 14]
k, a, b = fast[0]; d = ((b[0]-a[0])**2+(b[1]-a[1])**2)**.5; r = (b[0]+(b[0]-a[0])/d*32, b[1]+(b[1]-a[1])/d*32)
q = EntityFactory(); q.sdf = f'<sdf version="1.9"><model name="robot_prueba"><pose>{r[0]} {r[1]} {b[2]+.8} 0 0 0</pose><link name="l"><inertial><mass>20</mass></inertial><collision name="c"><geometry><box><size>.5 .5 .4</size></box></geometry></collision><visual name="v"><geometry><box><size>.5 .5 .4</size></box></geometry></visual></link></model></sdf>'
print('robot creado', n.request('/world/loranca/create', q, EntityFactory, Boolean, 5000)); near, t = 99, time.time()
while time.time()-t < 9:
    time.sleep(.1)
    if 'robot_prueba' in P: near = min(near, min(((p[0]-P['robot_prueba'][0])**2+(p[1]-P['robot_prueba'][1])**2)**.5 for c, p in P.items() if c.startswith('coche_')))
z = P.get('robot_prueba'); v = P[k]; time.sleep(1); w = P[k]
print(f'robot en {z}; {k} a {((w[0]-z[0])**2+(w[1]-z[1])**2)**.5:.1f} m, velocidad {((w[0]-v[0])**2+(w[1]-v[1])**2)**.5:.2f} m/s; distancia minima de cualquier coche {near:.1f} m'); ok &= near > 2.4
print('TODO OK' if ok else 'HAY FALLOS'); sys.exit(not ok)
