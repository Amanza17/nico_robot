"""The voice services start several seconds after the main program: Nico has to greet, listen and answer all the same.

Before, two failures in a row looked like a single one to the orchestrator, and Nico heard its name but never answered.
Takes 25 s:  ROS_DOMAIN_ID=88 python3 check_late_voice.py
"""
import json
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from simple_hri_interfaces.srv import Extract, Speech
from speech_action_interfaces.msg import Wakeword
from std_srvs.srv import SetBool

LATE = 8.0  # seconds


def main():
    rclpy.init()
    node, began, said, asked = rclpy.create_node('late_voice'), time.monotonic(), [], []
    share = Path(get_package_share_directory('robot_nico'))
    nico = subprocess.Popen([f"{get_package_prefix('robot_nico')}/lib/robot_nico/robot_nico_main",
                             str(share/'config/dummy_mission.yaml'), '--ros-args', '-p', 'log_transitions:=false'],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    wake = node.create_publisher(Wakeword, '/speech_detect/wakeword', 10)

    def speak(request, response):
        said.append(request.text)
        response.success = True
        return response

    def listen(_, response):
        asked.append(round(time.monotonic()-began))
        response.success, response.message = True, 'descansa'
        return response

    def extract(_, response):
        response.result = json.dumps(dict(action='reposo', place='', environment='out'))
        return response
    last = 0.0
    try:
        while nico.poll() is None and time.monotonic()-began < 45 and not any('reposo' in t for t in said):
            now = time.monotonic()-began
            if now > LATE and node.get_name() and not getattr(node, 'ready', False):
                node.ready = [node.create_service(Speech, '/tts_service', speak), node.create_service(SetBool, '/stt_service', listen),
                              node.create_service(Extract, '/extract_service', extract)]
            if said and now-last > 1.0:
                last = now
                wake.publish(Wakeword(word='nico', stamp=node.get_clock().now().to_msg()))
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        nico.terminate()
        log = nico.communicate(timeout=15)[0]
    good = len(said) >= 3 and said[0].startswith('Hola') and said[1] == 'Dime' and 'reposo' in said[-1]
    print('late voice:', 'PASS' if good else 'FAIL', said, 'listened', asked)
    if not good:
        print(log[-1800:])
    node.destroy_node()
    rclpy.shutdown()
    return 0 if good else 1


if __name__ == '__main__':
    raise SystemExit(main())
