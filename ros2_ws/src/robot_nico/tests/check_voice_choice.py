"""The listening tree with the real intent service: a doubtful order is asked and nothing starts without a yes.

  python3 check_voice_choice.py        (fake microphone, voice and language model; about 15 s)
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from simple_hri_interfaces.srv import Extract, Speech
from speech_action_interfaces.msg import Wakeword
from std_srvs.srv import SetBool

CASES = {
    'doubt': (['Llévame al banco a sacar dinero', 'No', 'Ves la puerta', 'Sí'], 'busqueda',
              ['¿Quieres que te lleve a este sitio: banco?', 'Vale. ¿Qué quieres que haga?',
               '¿Quieres que busque una puerta?', 'busqueda']),
    'clear': (['Llévame a la cocina'], 'guiado', ['guiado']),
    'describe': (['Qué hay delante'], 'reconocimiento', ['reconocimiento']),
}
MODEL = {'Llévame al banco a sacar dinero': ('guiado', 'dinero', 'out'), 'Ves la puerta': ('reconocimiento', '', 'unknown'),
         'Llévame a la cocina': ('guiado', 'cocina', 'in')}


def main():
    rclpy.init()
    node = rclpy.create_node('check_voice_choice')
    heard, spoken, asked = [], [], []

    def listen(_, response):
        response.success = bool(heard)
        response.message = heard.pop(0) if heard else 'silence'
        return response

    def speak(request, response):
        spoken.append(request.text)
        response.success = True
        return response

    def extract(request, response):
        asked.append(request.text)
        action, place, environment = MODEL[request.text]
        response.result = json.dumps(dict(action=action, place=place, environment=environment))
        return response
    node.create_service(SetBool, '/stt_service', listen)
    node.create_service(Speech, '/tts_service', speak)
    node.create_service(Extract, '/extract_service_llm', extract)
    share = Path(get_package_share_directory('robot_nico'))
    # The orchestrator chooses the greeting; here there is none, and the choice is spoken.
    source = (share/'behaviors/dummy_idle.xml').read_text().replace(
        '<SequenceWithMemory>', '<SequenceWithMemory><Script code="greeting := \'Hola\'"/>', 1).replace(
        '</SequenceWithMemory>', '<Speak text="{action}"/></SequenceWithMemory>')
    wake = node.create_publisher(Wakeword, '/speech_detect/wakeword', 10)
    prefix = Path(get_package_prefix('social_bt_nodes'))
    plugins = [str(prefix/'lib/libsocial_bt_nodes_plugin.so'),
               str(Path(get_package_prefix('robot_nico'))/'lib/librobot_nico_bt_nodes.so')]
    service = subprocess.Popen(['ros2', 'run', 'robot_nico', 'intent_service.py'], start_new_session=True,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for name, (phrases, action, expected) in CASES.items():
            heard[:], spoken[:], asked[:] = phrases, [], []
            with tempfile.TemporaryDirectory() as folder:
                xml, log = Path(folder)/'idle.xml', Path(folder)/'log'
                xml.write_text(source)
                process = subprocess.Popen(
                    [str(prefix/'lib/social_bt_nodes/social_bt_nodes_main'), '--ros-args', '-p', f'bt_xml:={xml}',
                     '-p', 'plugin_list:='+json.dumps(plugins)], stdout=log.open('w'), stderr=subprocess.STDOUT)
                try:
                    end = time.monotonic()+20
                    while process.poll() is None and time.monotonic() < end:
                        if 'Hola' in spoken and 'Dime' not in spoken:
                            message = Wakeword(word='nico')
                            message.stamp = node.get_clock().now().to_msg()
                            wake.publish(message)
                        rclpy.spin_once(node, timeout_sec=0.05)
                    assert process.poll() is not None, f'{name}: did not end\n{spoken}\n{log.read_text()[-1500:]}'
                finally:
                    if process.poll() is None:
                        process.kill()
            talk = [s for s in spoken if s not in ('Hola', 'Dime')]
            assert talk == expected and not heard, (name, spoken, heard)
            assert name != 'describe' or not asked, 'a description must not wait for the language model'
            print('PASS', name, talk)
    finally:
        os.killpg(service.pid, signal.SIGINT)
        service.wait(timeout=10)


if __name__ == '__main__':
    main()
