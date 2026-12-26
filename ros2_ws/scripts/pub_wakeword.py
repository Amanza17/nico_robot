#!/usr/bin/env python3

import argparse
import time

import rclpy
from rclpy.node import Node
from speech_action_interfaces.msg import Wakeword


def main():
    parser = argparse.ArgumentParser(description="Publish fake wakeword messages continuously.")
    parser.add_argument("--word", default="nico", help="Wakeword text to publish")
    parser.add_argument("--topic", default="/speech_detect/wakeword", help="Wakeword topic")
    parser.add_argument("--rate", type=float, default=2.0, help="Publish rate in Hz")
    args = parser.parse_args()

    rclpy.init()
    node = Node("fake_wakeword_pub")
    pub = node.create_publisher(Wakeword, args.topic, 10)

    period = 1.0 / args.rate if args.rate > 0 else 0.5
    node.get_logger().info(f"Publishing wakeword '{args.word}' on {args.topic} at {args.rate} Hz")

    try:
        time.sleep(1.0)
        while rclpy.ok():
            msg = Wakeword()
            msg.word = args.word
            msg.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
