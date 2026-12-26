"""Ring, emergency stop, pseudo-guided mode and (optionally) crossings.

motion_gate is the only publisher of cmd_vel_topic; Nav2 must publish to /nico/cmd_vel_nav.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('robot_nico')
    lc = LaunchConfiguration

    def flag(name):
        return ParameterValue(lc(name), value_type=bool)
    clock = {'use_sim_time': flag('use_sim_time')}
    camera = {'image_topic': lc('image_topic'), 'camera_info_topic': lc('camera_info_topic')}
    crossings = IfCondition(lc('crossings'))
    defaults = dict(
        use_sim_time='true', cmd_vel_topic='/cmd_vel', pointcloud_topic='/go2/lidar/points',
        robot_base_frame='base', fixed_frame='World', attitude_frame='World', ring='true', require_ring='false',
        crossings='false', announcements='true', camera_tf='true', image_topic='/go2/camera/image_raw',
        camera_info_topic='/go2/camera/camera_info')
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        # The Isaac scenes stamp images with go2_camera but do not publish that frame.
        Node(package='tf2_ros', executable='static_transform_publisher', name='camera_tf',
             condition=IfCondition(lc('camera_tf')),
             arguments=['--x', '0.3264', '--z', '0.0443', '--qx', '-0.5', '--qy', '0.5',
                        '--qz', '-0.5', '--qw', '0.5', '--frame-id', lc('robot_base_frame'),
                        '--child-frame-id', 'go2_camera']),
        # Matching by name avoids picking a keyboard or another gamepad as the ring.
        Node(package='joy', executable='joy_node', name='anillo_joy', output='screen',
             condition=IfCondition(lc('ring')), remappings=[('joy', '/nico/ring/joy')],
             parameters=[{'device_name': 'Magicsee R1', 'autorepeat_rate': 20.0}]),
        Node(package='robot_nico', executable='motion_gate.py', output='screen',
             parameters=[clock, {
                 'ring_config': os.path.join(share, 'config', 'ring_joystick.yaml'),
                 'output_topic': lc('cmd_vel_topic'), 'points_topic': lc('pointcloud_topic'),
                 'base_frame': lc('robot_base_frame'), 'require_ring': flag('require_ring'),
                 'require_crossing': flag('crossings')}]),
        Node(package='robot_nico', executable='pseudo_guided.py', output='screen',
             parameters=[clock, {'base_frame': lc('robot_base_frame')}]),
        Node(package='robot_nico', executable='route_announcer.py', output='screen',
             condition=IfCondition(lc('announcements')),
             parameters=[clock, {'base_frame': lc('robot_base_frame')}]),
        # The neural networks yield the processor to the gate that stops the robot (and to the simulator).
        Node(package='robot_nico', executable='crossing_perception.py', prefix='nice -n 10', output='screen',
             condition=crossings, parameters=[clock, camera, {
                 'observation_frame': lc('fixed_frame'), 'base_frame': lc('robot_base_frame')}]),
        Node(package='robot_nico', executable='vehicle_monitor.py', prefix='nice -n 10', output='screen',
             condition=crossings, parameters=[clock, camera, {
                 'points_topic': lc('pointcloud_topic'), 'fixed_frame': lc('fixed_frame'),
                 'base_frame': lc('robot_base_frame')}]),
        # outdoor_odom is flat, so there the body never seems to tilt: the scan needs the real attitude.
        Node(package='robot_nico', executable='crossing_scan.py', output='screen',
             condition=crossings, parameters=[clock, {
                 'global_frame': lc('attitude_frame'), 'base_frame': lc('robot_base_frame')}]),
        Node(package='robot_nico', executable='crossing_supervisor.py', output='screen',
             condition=crossings, parameters=[os.path.join(share, 'config', 'crossing.yaml'), clock, {
                 'global_frame': lc('fixed_frame'), 'base_frame': lc('robot_base_frame'),
                 'person_decides': ParameterValue(EnvironmentVariable('NICO_PERSON_DECIDES', default_value='false'), value_type=bool)}]),
    ])
