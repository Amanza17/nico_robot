"""Nav2 left half configured, as after a failed start, must be recovered by nav2_starter.

  ROS_DOMAIN_ID=88 python3 check_nav2_restart.py
"""
from pathlib import Path
import sys
import tempfile
import time

import rclpy
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import ManageLifecycleNodes
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).parents[1]/'scripts'))
from check_closed_loop import Bench  # noqa: E402
from nav2_starter import MANAGER, ask  # noqa: E402


def main():
    rclpy.init()
    with tempfile.TemporaryDirectory() as folder:
        bench = Bench(folder)
        try:
            node = rclpy.create_node('restart_check')
            active = node.create_client(Trigger, f'{MANAGER}/is_active')
            manage = node.create_client(ManageLifecycleNodes, f'{MANAGER}/manage_nodes')
            bench.until(lambda: 'Nav2 is active' in (Path(folder)/'nav2.log').read_text(), 60, 'first start')
            ask(node, manage, ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.RESET), 30.0)
            for name in ('map_server', 'controller_server', 'planner_server'):
                request = ChangeState.Request()
                request.transition.id = 1  # configure
                assert ask(node, node.create_client(ChangeState, f'/{name}/change_state'), request, 20.0).success
            assert not ask(node, active, Trigger.Request(), 10.0).success, 'Nav2 should be down now'
            start = time.monotonic()
            bench.run('starter', 'ros2', 'run', 'robot_nico', 'nav2_starter.py')
            bench.until(lambda: 'Nav2 is active' in (Path(folder)/'starter.log').read_text(), 90, 'recovered')
            assert ask(node, active, Trigger.Request(), 10.0).success
            print(f'nav2 restart: PASS {{"seconds": {time.monotonic()-start:.1f}}}')
        finally:
            bench.close()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
