"""The Go2 in Gazebo Harmonic, ready for Nico: same topics, frames and walking controller as in Isaac.

Put only ONE walking controller: this file already starts it (walk:=false to use another).
"""
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, UnsetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ground import ground_height  # noqa: E402
from nearby import nearby_world  # noqa: E402

SHARE = Path(get_package_share_directory('nico_gazebo'))
STAND = {'hip': 0.0, 'thigh': 0.838, 'calf': -1.676}  # stance of the walking controller, body at 0.285 m
STAGES = Path(os.getenv('NICO_ROOT', Path.home()/'nico_robot'))/'stages'
# World file, starting x, y and yaw (radians), turn from the grid of the map to true north (degrees), and GPS of the start
# loranca: where the dog of the Isaac scene (dog_bueno_out_tfg.usd) stands, looking west
# semaforos: pavement by the traffic lights of Dolores Ibarruri
# campus: in front of the library
WORLDS = {'loranca': (STAGES/'loranca/gazebo/loranca.sdf', -112.4, 190.74, -3.0846, 0.54188,
                      (40.3005840, -3.8391200)),
          'semaforos': (STAGES/'loranca/gazebo/loranca.sdf', 194.0, -10.0, 0.0, 0.54188,
                        (40.2988017, -3.8354927)),
          'campus': (STAGES/'urjc_fuenlabrada/gazebo/urjc_fuenlabrada.sdf', 34.0, -120.0, 1.5708, 0.52783,
                     (40.2820057, -3.8195229)),
          'llano': (SHARE/'worlds/llano.sdf', 0.0, 0.0, 0.0, 0.0, None)}

LIDAR = '''<gazebo reference="lidar"><sensor name="lidar" type="gpu_lidar">
  <topic>/go2/lidar</topic><update_rate>10</update_rate><gz_frame_id>lidar</gz_frame_id><lidar>
  <scan><horizontal><samples>{width}</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>
  <vertical><samples>{rows}</samples><min_angle>-0.3927</min_angle><max_angle>0.3927</max_angle></vertical></scan>
  <range><min>0.3</min><max>60</max></range>
  <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar></sensor></gazebo>'''
# 120 degrees, like the front camera of the real Go2.
CAMERA = '''<gazebo reference="camera"><sensor name="camera" type="rgbd_camera">
  <topic>/go2/camera</topic><update_rate>10</update_rate><gz_frame_id>go2_camera</gz_frame_id><camera>
  <optical_frame_id>go2_camera</optical_frame_id><horizontal_fov>2.0944</horizontal_fov>
  <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
  <clip><near>0.05</near><far>300</far></clip></camera></sensor></gazebo>'''

# Behind and above the dog, only to record videos.
CHASE = '''<gazebo reference="base"><sensor name="chase" type="camera"><pose>-2.6 0 1.5 0 0.34 0</pose>
  <topic>/go2/chase</topic><update_rate>8</update_rate><camera><horizontal_fov>1.3</horizontal_fov>
  <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
  <clip><near>0.1</near><far>300</far></clip></camera></sensor></gazebo>'''


def robot(camera, lidar, chase=None):
    """The official URDF, plus sensors, contacts and ros2_control."""
    source = Path(get_package_share_directory('go2_description'))
    root = ET.fromstring((source/'urdf/go2_description.urdf').read_text())
    for element in root.iter():  # Nico calls the body "base"
        for key in ('name', 'link'):
            if element.get(key) == 'base_link':
                element.set(key, 'base')
        if element.tag == 'mesh':
            element.set('filename', element.get('filename').replace('package://go2_description', f'file://{source}'))
    for element in list(root):
        if element.get('name') in ('imu', 'imu_joint', 'radar', 'radar_joint'):
            root.remove(element)

    def add(text):
        root.extend(ET.fromstring(f'<r>{text}</r>'))
    for name, xyz, pitch in (('lidar', '0.3048 0 -0.1257', math.radians(-7.07)), ('camera', '0.3264 0 0.0443', 0.0)):
        add(f'''<link name="{name}"/><joint name="{name}_joint" type="fixed"><parent link="base"/><child link="{name}"/>
            <origin xyz="{xyz}" rpy="0 {pitch:.5f} 0"/></joint>''')
    if lidar:
        add(LIDAR.format(width=lidar[0], rows=lidar[1]))
    if camera:
        add(CAMERA.format(width=camera[0], height=camera[1]))
    if chase:
        add(CHASE.format(width=chase[0], height=chase[1]))
    joints = ''
    for leg in ('FL', 'FR', 'RL', 'RR'):
        add(f'<gazebo reference="{leg}_calf"><mu1>1.0</mu1><mu2>1.0</mu2></gazebo>')
        for part, start in STAND.items():
            joints += f'''<joint name="{leg}_{part}_joint"><command_interface name="position"/>
                <state_interface name="position"><param name="initial_value">{start}</param></state_interface>
                <state_interface name="velocity"/><state_interface name="effort"/></joint>'''
    add(f'''<ros2_control name="go2" type="system"><hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>
        {joints}</ros2_control>
        <gazebo><plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
        <parameters>{SHARE/'config/controllers.yaml'}</parameters></plugin>
        <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <odom_frame>gz_world</odom_frame><robot_base_frame>base</robot_base_frame><dimensions>3</dimensions>
        <odom_publish_frequency>50</odom_publish_frequency><odom_topic>/go2/odom_gz</odom_topic>
        <tf_topic>/go2/tf_gz</tf_topic></plugin></gazebo>''')
    return ET.tostring(root, encoding='unicode')


def size(text):
    return tuple(map(int, text.split('x'))) if text not in ('', 'no') else None


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    world, x0, y0, yaw, north, gps = WORLDS[arg('world')]
    x, y, yaw = (float(arg(n) or v) for n, v in (('x', x0), ('y', y0), ('yaw', yaw)))
    meshes = Path(world).parent/'meshes'
    z = ground_height(meshes, x, y) if meshes.is_dir() else 0.0
    urdf = robot(size(arg('camera')), size(arg('lidar')), size(arg('chase')))
    for needed in (world, SHARE/'config/controllers.yaml', arg('walk_config')):
        if not Path(needed).is_file():  # ROS would only ignore a missing parameter file
            raise RuntimeError(f'No existe {needed}')
    scene = nearby_world(world, x, y, float(arg('radius')) or math.inf, float(arg('speed')), arg('extra'),
                         SHARE/'config/vados_loranca.stl' if arg('ramps') == 'true' and Path(world).name == 'loranca.sdf' else '')
    env = dict(GZ_SIM_SYSTEM_PLUGIN_PATH=os.pathsep.join(filter(None, [
                   str(Path(world).parent/'plugin/build'), '/opt/ros/jazzy/lib', os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH')])),
               GZ_SIM_RESOURCE_PATH=os.pathsep.join(filter(None, [
                   str(Path(world).parent), os.environ.get('GZ_SIM_RESOURCE_PATH')])))
    if Path('/usr/share/glvnd/egl_vendor.d/10_nvidia.json').exists():  # laptops with two graphics cards
        env.update(__NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia',
                   __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/10_nvidia.json')
    headless = ['--headless-rendering'] if arg('gui') != 'true' else []
    server = ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', *headless, str(scene)], name='gz_server',
                            additional_env=env, output='screen',
                            sigterm_timeout='3', sigkill_timeout='2')  # sometimes it never ends by itself
    sim_time = {'use_sim_time': True}
    actions = [server, RegisterEventHandler(OnProcessExit(target_action=server, on_exit=[
        EmitEvent(event=Shutdown(reason='Gazebo se ha cerrado'))]))]
    if arg('gui') == 'true':
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g'], name='gz_gui', additional_env=env, output='screen'))
        # The window opens hundreds of metres away
        follow = Node(package='nico_gazebo', executable='camera_follow.py', output='screen', additional_env=env,
                      arguments=[str(x), str(y)])
    bridges = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/go2/tf_gz@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
               '/go2/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
               '/go2/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
               '/go2/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
               '/go2/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
    if size(arg('chase')):
        bridges.append('/go2/chase@sensor_msgs/msg/Image[gz.msgs.Image')
    if arg('world') != 'llano':  # same topics in both neighbourhoods
        bridges += ['/campus/traffic_lights@std_msgs/msg/String[gz.msgs.StringMsg',
                    '/campus/force_signal@std_msgs/msg/String]gz.msgs.StringMsg']
    # World: starts where the dog does, X to the true east and Y to the true north, as the simulated GPS expects.
    turn = math.radians(north)
    # A big world can keep Gazebo busy for a good while after the dog appears, hence the long limits. Without
    # these controllers the dog would only lie there, so the launch says how it went.
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['joint_state_broadcaster', 'legs_controller', '--controller-manager-timeout', '120',
                              '--service-call-timeout', '90', '--switch-timeout', '60'])
    bridge = Node(package='nico_gazebo', executable='bridge.py', name='gz_bridge', output='screen',
         additional_env={'FASTRTPS_DEFAULT_PROFILES_FILE': str(SHARE/'config/fastdds_bridge.xml')},
         arguments=bridges, parameters=[sim_time],
         remappings=[('/go2/tf_gz', '/tf'), ('/go2/camera/image', '/go2/camera/image_raw'),
                     ('/go2/camera/depth_image', '/go2/camera/depth/image_raw')])
    actions += [
        Node(package='tf2_ros', executable='static_transform_publisher', name='world_tf', parameters=[sim_time],
             arguments=['--x', str(-(math.cos(turn)*x-math.sin(turn)*y)), '--y', str(-(math.sin(turn)*x+math.cos(turn)*y)),
                        '--z', str(-z), '--yaw', str(turn), '--frame-id', 'World', '--child-frame-id', 'gz_world']),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[sim_time, {'robot_description': urdf}]),
        create := Node(package='ros_gz_sim', executable='create', output='screen', parameters=[sim_time],
                       arguments=['-topic', '/robot_description', '-name', 'go2', '-allow_renaming', 'false',
                                  '-x', str(x), '-y', str(y), '-z', str(z+0.32), '-Y', str(yaw)]),
        RegisterEventHandler(OnProcessExit(target_action=create, on_exit=[
            bridge, spawner, *([follow] if arg('gui') == 'true' else [])])),
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=lambda event, _: [LogInfo(
            msg='Controladores de las patas activos' if event.returncode == 0
            else 'ERROR: los controladores de las patas no han arrancado')])),
        Node(package='nico_gazebo', executable='joint_command_bridge.py', output='screen',
             parameters=[{'expect_commands': arg('walk') == 'true'}])]
    if gps:  # where on Earth the World frame starts, for the simulated GPS of Nico
        east = math.cos(turn)*(x-x0)-math.sin(turn)*(y-y0)
        north_m = math.sin(turn)*(x-x0)+math.cos(turn)*(y-y0)
        latitude = gps[0]+math.degrees(north_m/6378137.0)
        longitude = gps[1]+math.degrees(east/(6378137.0*math.cos(math.radians(gps[0]))))
        actions.append(ExecuteProcess(name='world_gps', output='log', cmd=[
            'ros2', 'topic', 'pub', '-r', '0.2', '--qos-durability', 'transient_local', '--qos-reliability', 'reliable',
            '/nico/sim/world_gps', 'geometry_msgs/msg/Point', f'{{x: {longitude:.8f}, y: {latitude:.8f}, z: 0.0}}']))
    if arg('walk') == 'true':
        actions.append(Node(
            package='go2_cmdvel_controller', executable='controller', name='go2_cmdvel_controller', output='screen',
            parameters=[os.path.join(get_package_share_directory('go2_cmdvel_controller'), 'config/go2.yaml'),
                        arg('walk_config'), sim_time]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # The profile of the terminal reserves 64 MB in every process; here only the bridge needs a big one.
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        DeclareLaunchArgument('world', default_value='loranca', choices=list(WORLDS)),
        DeclareLaunchArgument('gui', default_value='true', description='false: sin ventana'),
        DeclareLaunchArgument('walk', default_value='true', description='Lanzar go2_cmdvel_controller'),
        DeclareLaunchArgument('walk_config', default_value=str(SHARE/'config/walk.yaml')),
        DeclareLaunchArgument('camera', default_value='1280x720', description='Resolucion, o "no"'),
        DeclareLaunchArgument('lidar', default_value='1024x64', description='Puntos por vuelta x capas, o "no"'),
        DeclareLaunchArgument('chase', default_value='no', description='Camara detras del perro para videos: 960x540'),
        DeclareLaunchArgument('radius', default_value='250',
                              description='Metros de barrio que se cargan alrededor del perro; 0: entero'),
        DeclareLaunchArgument('speed', default_value='1.0',
                              description='Velocidad respecto al tiempo real; 0.5 si el equipo se calienta'),
        DeclareLaunchArgument('ramps', default_value='true',
                              description='Bordillos rebajados en los cruces de Loranca, que el modelo del barrio no tiene'),
        DeclareLaunchArgument('extra', default_value='',
                              description='Fichero con mas modelos SDF, por ejemplo config/acera_cortada.sdf'),
        *(DeclareLaunchArgument(n, default_value='', description='Salida; vacio: la del mundo')
          for n in ('x', 'y', 'yaw')),
        OpaqueFunction(function=setup)])
