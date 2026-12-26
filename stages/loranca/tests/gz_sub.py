"""Se suscribe a la camara de render_cost.sh (sin suscriptores Gazebo no dibuja) y cuenta fotogramas."""
import glob, sys, time
for p in glob.glob('/opt/ros/jazzy/opt/gz_*_vendor/lib/python*')+glob.glob('/opt/ros/jazzy/opt/gz_*_vendor/lib/python*/site-packages'): sys.path.insert(0, p)
from gz.transport13 import Node, SubscribeOptions
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
n, c = Node(), [0]
n.subscribe(Image, '/k/image', lambda m: c.__setitem__(0, c[0]+1)); n.subscribe(Image, '/k/depth_image', lambda m: None); n.subscribe(PointCloudPacked, '/k/points', lambda m: None)
time.sleep(float(sys.argv[1])); a = c[0]; time.sleep(5); print(f'{(c[0]-a)/5:.1f} imagenes/s', end=' ', flush=True)
