"""Exercise the actual C++ BT plugin with metric detections, TF and fake Nav2.

Run with ROS sourced and ROS_DOMAIN_ID=202, without simulation.
"""
import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from vision_msgs.msg import Detection3DArray, Detection3D, ObjectHypothesisWithPose
from simple_hri_interfaces.srv import Speech


class Fixture(Node):
    def __init__(self):
        super().__init__('object_navigation_fixture')
        self.mode = 'fresh'
        self.goals = []
        self.object_transforms = []
        self.pub = self.create_publisher(Detection3DArray, '/detections_3d', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/global_costmap/costmap',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = TransformBroadcaster(self)
        self.create_subscription(TFMessage, '/tf_static', self.observe_tf,
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.action = ActionServer(self, NavigateToPose, '/navigate_to_pose', self.execute)
        self.create_service(Speech, '/tts_service', self.speak)
        self.create_timer(0.05, self.publish)

    def observe_tf(self, message):
        self.object_transforms.extend(t for t in message.transforms
                                      if t.child_frame_id == 'nico_target_object')

    def speak(self, request, response):
        response.success = True
        return response

    def execute(self, handle):
        self.goals.append(handle.request.pose)
        handle.succeed()
        return NavigateToPose.Result()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        robot = TransformStamped()
        robot.header.stamp, robot.header.frame_id, robot.child_frame_id = stamp, 'World', 'base'
        robot.transform.rotation.w = 1.
        camera = TransformStamped()
        camera.header.stamp, camera.header.frame_id, camera.child_frame_id = stamp, 'World', 'camera_optical'
        camera.transform.translation.x, camera.transform.translation.z = 0.3, 0.5
        q = camera.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        self.tf.sendTransform([robot, camera])
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = stamp, 'World'
        grid.info.resolution, grid.info.width, grid.info.height = 0.1, 150, 150
        grid.info.origin.position.x = grid.info.origin.position.y = -5.
        grid.info.origin.orientation.w = 1.
        grid.data = [100 if self.mode == 'blocked' else 0] * (150*150)
        if self.mode == 'obstacle':
            offset = math.hypot(.4, .25)+.8
            bearing = math.atan2(-.5, -4.3)
            x, y = 4.3+offset*math.cos(bearing), .5+offset*math.sin(bearing)
            grid.data[int((y+5)/.1)*150+int((x+5)/.1)] = 100
        self.map_pub.publish(grid)
        array = Detection3DArray()
        array.header.stamp, array.header.frame_id = stamp, 'camera_optical'
        if self.mode == 'stale':
            array.header.stamp.sec -= 5
        detection = Detection3D()
        detection.header = array.header
        detection.bbox.center.position.x, detection.bbox.center.position.z = -0.5, 4.
        detection.bbox.center.orientation.w = 1.
        detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = 0.8, 0.7, 0.5
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = 'door' if self.mode == 'door' else 'bench'
        hypothesis.hypothesis.score = 0.95
        detection.results.append(hypothesis)
        array.detections.append(detection)
        self.pub.publish(array)


def run_case(node, directory, mode):
    node.mode, node.goals = mode, []
    node.object_transforms = []
    root = ET.Element('root', BTCPP_format='4')
    if mode == 'guide':
        root.set('main_tree_to_execute', 'Test')
        ET.SubElement(root, 'include', path=str(Path(get_package_share_directory('robot_nico'))/
                                               'behaviors/dummy_guide.xml'))
    tree = ET.SubElement(root, 'BehaviorTree', ID='Test')
    sequence = ET.SubElement(tree, 'Sequence')
    if mode == 'guide':
        for key, value in dict(heard='Guiame a un banco', place='banco', mode='in').items():
            ET.SubElement(sequence, 'SetBlackboard', output_key=key, value=value)
        ET.SubElement(sequence, 'SubTree', ID='Guide', _autoremap='true')
    else:
        ET.SubElement(sequence, 'GetObjectApproach', target='puerta' if mode == 'door' else 'banco',
                      timeout='3.0', x='{x}', y='{y}', yaw='{yaw}', error_msg='{error}')
        ET.SubElement(sequence, 'NavigateTo', x='{x}', y='{y}', yaw='{yaw}',
                      frame_id='World', timeout='5.0', error_msg='{nav_error}')
    xml = Path(directory)/f'{mode}.xml'
    ET.ElementTree(root).write(xml, encoding='unicode')
    prefix = Path(get_package_prefix('social_bt_nodes'))
    plugins = [str(prefix/'lib/libsocial_bt_nodes_plugin.so')]
    if mode == 'guide':
        plugins.append(str(Path(get_package_prefix('robot_nico'))/'lib/librobot_nico_bt_nodes.so'))
    command = [str(prefix/'lib/social_bt_nodes/social_bt_nodes_main'), '--ros-args',
               '-p', f'bt_xml:={xml}', '-p', 'use_sim_time:=false',
               '-p', 'plugin_list:='+json.dumps(plugins)]
    with open(Path(directory)/f'{mode}.log', 'w+') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+15
            while process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
            assert process.poll() is not None, f'{mode}: BT did not terminate'
            log.seek(0)
            output = log.read()
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
    if mode in ('blocked', 'stale'):
        assert not node.goals, f'{mode}: unsafe goal sent'
        assert 'Behavior tree failed' in output, output
    else:
        # The full guide refines the approach once after arriving.
        assert len(node.goals) == (2 if mode == 'guide' else 1), output
        assert node.object_transforms, 'Object TF was not published'
        transform = node.object_transforms[-1]
        assert transform.header.frame_id == 'World'
        t = transform.transform.translation
        np_actual = [t.x, t.y, t.z]
        assert max(abs(a-b) for a, b in zip(np_actual, [4.3, .5, .5])) < 1e-6, np_actual
        goal = node.goals[0]
        assert goal.header.frame_id == 'World'
        position = goal.pose.position
        # Optical (-.5,0,4) transforms to World (4.3,.5,.5).
        clearance = math.hypot(position.x-4.3, position.y-0.5)
        expected = math.hypot(0.8/2, 0.5/2)+0.8
        assert abs(clearance-expected) < 1e-5, (position, clearance, expected)
        assert position.x < 4.3, 'Goal is behind or inside object'
        q = goal.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        expected_yaw = math.atan2(.5-position.y, 4.3-position.x)
        assert abs(math.atan2(math.sin(yaw-expected_yaw), math.cos(yaw-expected_yaw))) < 1e-6
        if mode == 'obstacle':
            direct_y = .5-expected*.5/math.hypot(4.3, .5)
            assert abs(position.y-direct_y) > .2, 'Did not avoid the blocked approach'
        assert 'Behavior tree succeeded' in output, output
    print(f'{mode}: PASS')


def main():
    rclpy.init()
    node = Fixture()
    try:
        with tempfile.TemporaryDirectory(prefix='nico_object_test_') as directory:
            for mode in ('fresh', 'door', 'obstacle', 'blocked', 'stale', 'guide'):
                run_case(node, directory, mode)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
