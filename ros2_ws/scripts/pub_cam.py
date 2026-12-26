#!/usr/bin/env python3

import argparse
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class WebcamPublisher(Node):
    def __init__(self, camera_index: int, topic: str, rate_hz: float):
        super().__init__('webcam_publisher')
        self.publisher = self.create_publisher(Image, topic, 10)
        self.topic = topic
        self.period = 1.0 / rate_hz if rate_hz > 0.0 else 0.1

        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f'No se pudo abrir la camara index={camera_index}')

        self.get_logger().info(f'Publicando webcam en {topic}')

    def publish_once(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No se pudo leer frame de la camara')
            return

        frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = frame.tobytes()

        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap'):
            self.cap.release()
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description='Publish webcam frames as sensor_msgs/Image.')
    parser.add_argument('--camera', type=int, default=0, help='OpenCV camera index')
    parser.add_argument('--topic', default='/camera/image_raw', help='Output image topic')
    parser.add_argument('--rate', type=float, default=10.0, help='Publish rate in Hz')
    args = parser.parse_args()

    rclpy.init()
    node = WebcamPublisher(args.camera, args.topic, args.rate)

    try:
        while rclpy.ok():
            node.publish_once()
            rclpy.spin_once(node, timeout_sec=0.001)
            time.sleep(node.period)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
