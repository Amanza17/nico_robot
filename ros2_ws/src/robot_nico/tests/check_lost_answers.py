"""The voice services are there but do not answer at first, as when ROS loses a connection at start-up.

Before, Nico went on with the same dead connection, or waited for ever, and stayed mute or deaf. Takes 80 s:
  ROS_DOMAIN_ID=88 python3 check_lost_answers.py
"""
from pathlib import Path
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from simple_hri_interfaces.srv import Speech
from std_srvs.srv import SetBool

TREE = """<root BTCPP_format="4"><BehaviorTree ID="T"><Sequence>
  <Speak text="Hola" timeout="500"/>
  <RetryUntilSuccessful num_attempts="2"><Listen transcribed_text="{heard}"/></RetryUntilSuccessful>
  <Speak text="{heard}"/>
</Sequence></BehaviorTree></root>"""


def main():
    rclpy.init()
    began, said, asked = time.monotonic(), [], []
    # Nobody spins a node: its service is found, but what it is asked gets lost.
    voice, ear = rclpy.create_node('fake_voice'), rclpy.create_node('fake_ear')

    def speak(request, response):
        said.append((round(time.monotonic()-began), request.text))
        response.success = True
        return response

    def listen(_, response):
        asked.append(round(time.monotonic()-began))
        response.success, response.message = True, 'Adiós'
        return response
    voice.create_service(Speech, '/tts_service', speak)
    ear.create_service(SetBool, '/stt_service', listen)
    with tempfile.TemporaryDirectory() as folder:
        tree = Path(folder)/'tree.xml'
        tree.write_text(TREE)
        prefix = get_package_prefix('social_bt_nodes')
        nico = subprocess.Popen([f'{prefix}/lib/social_bt_nodes/social_bt_nodes_main', '--ros-args', '-p', f'bt_xml:={tree}',
                                 '-p', f'plugin_list:=["{prefix}/lib/libsocial_bt_nodes_plugin.so"]'],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            while nico.poll() is None and time.monotonic()-began < 110 and not (said and said[-1][1] == 'Adiós'):
                now = time.monotonic()-began
                if now > 14:
                    rclpy.spin_once(voice, timeout_sec=0.02)
                if now > 14+64:
                    rclpy.spin_once(ear, timeout_sec=0.02)
                time.sleep(0.02)
        finally:
            nico.terminate()
            log = nico.communicate(timeout=10)[0]
    good = said and said[-1][1] == 'Adiós' and [t for _, t in said].count('Hola') == 2 and 'Listen: no answer' in log
    print('lost answers:', 'PASS' if good else 'FAIL', said, 'listened', asked)
    if not good:
        print(log[-2500:])
    rclpy.shutdown()
    return 0 if good else 1


if __name__ == '__main__':
    raise SystemExit(main())
