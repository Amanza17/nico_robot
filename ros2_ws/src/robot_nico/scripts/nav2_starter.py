#!/usr/bin/env python3
"""Bring Nav2 up again if its first start fails.

The lifecycle manager gives each node 2 s to answer and then gives up for good, which happens on a busy
computer. This node asks it whether everything is active, restarts it when it is not, and then exits.
"""
import time

import rclpy
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Trigger

MANAGER = '/lifecycle_manager_navigation'


def ask(node, client, request, timeout):
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result() if future.done() else None


def bring_up(node, attempts=5):
    active = node.create_client(Trigger, f'{MANAGER}/is_active')
    manage = node.create_client(ManageLifecycleNodes, f'{MANAGER}/manage_nodes')
    for attempt in range(attempts):
        # The manager does not answer while it is starting the nodes: two "no" in a row mean that it has given up.
        # An answer may also be lost, so it is asked again and again; without any for a minute it is restarted.
        end, refused = time.monotonic()+60.0, 0
        while refused < 2 and time.monotonic() < end:
            answer = ask(node, active, Trigger.Request(), 6.0)
            if answer is not None and answer.success:
                node.get_logger().info('Nav2 is active')
                return True
            refused = 0 if answer is None else refused+1
            time.sleep(2.0)
        node.get_logger().warning(f'Nav2 did not start; restarting it ({attempt+1}/{attempts})')
        for command in (ManageLifecycleNodes.Request.RESET, ManageLifecycleNodes.Request.STARTUP):
            ask(node, manage, ManageLifecycleNodes.Request(command=command), 60.0)
    node.get_logger().error('Nav2 could not be started: the robot cannot navigate')
    return False


def main():
    rclpy.init()
    node = rclpy.create_node('nav2_starter')
    try:
        bring_up(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
