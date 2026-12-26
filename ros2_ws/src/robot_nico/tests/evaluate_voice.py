"""Ask the real extractor (DialoStack + model) about every phrase in voice_phrases.yaml.

  python3 evaluate_voice.py OUTPUT.json [provider] [model] [phrases file] [solo]
By default both models answer together, as in the robot; 'solo' asks only the language model.
Measures intention, place and environment, and the time per phrase. Speech to text is not included.
"""
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import unicodedata

import rclpy
from simple_hri_interfaces.srv import Extract
import yaml


def plain(text):
    text = unicodedata.normalize('NFD', text.lower())
    return ''.join(c for c in text if unicodedata.category(c) != 'Mn')


def main():
    output = sys.argv[1]
    provider = sys.argv[2] if len(sys.argv) > 2 else 'ollama'
    model = sys.argv[3] if len(sys.argv) > 3 else 'qwen2.5:3b'
    name = sys.argv[4] if len(sys.argv) > 4 else 'voice_phrases.yaml'
    phrases = yaml.safe_load((Path(__file__).parent/name).read_text())
    log = open(os.devnull, 'w')
    solo = sys.argv[5:6] == ['solo']
    processes = [subprocess.Popen(c, stdout=log, stderr=log, start_new_session=True) for c in (
        ['ros2', 'launch', 'ros2_llm_manager', 'llm_manager.launch.py'],
        ['ros2', 'run', 'simple_hri', 'extract_service_dialostack', '--ros-args',
         '-r', 'extract_service:='+('/extract_service' if solo else '/extract_service_llm'),
         '-p', f'provider:={provider}', '-p', f'model:={model}'],
        *([] if solo else [['ros2', 'run', 'robot_nico', 'intent_service.py']]))]
    rclpy.init()
    node = rclpy.create_node('evaluate_voice')
    client = node.create_client(Extract, '/extract_service')
    rows = []

    def ask(text):
        begin = time.monotonic()
        future = client.call_async(Extract.Request(interest='acción, lugar y entorno', text=text))
        rclpy.spin_until_future_complete(node, future, timeout_sec=60)
        return (future.result().result if future.done() else ''), time.monotonic()-begin
    try:
        if not client.wait_for_service(30):
            raise RuntimeError('extract_service is not available')
        while not solo and not node.count_services('/extract_service_llm'):
            time.sleep(0.1)
        ask('Vamos a la cocina')  # loads the model
        for text, action, place, environment in phrases:
            raw, seconds = ask(text)
            try:
                data = json.loads(raw)
            except json.JSONDecodeError:
                data = {}
            got = plain(str(data.get('place', '')))
            row = dict(text=text, action=action, got_action=data.get('action', ''), place=place,
                       got_place=got, environment=environment,
                       got_environment=data.get('environment', ''),
                       question=data.get('question', ''), seconds=seconds)
            row['ok_action'] = row['got_action'] in action.split('|')
            # A question or a greeting has no destination, whatever the model writes there.
            row['ok_place'] = None if not place else bool(re.search(plain(place), got))
            row['ok_environment'] = None if environment == 'any' or not place \
                else row['got_environment'] == environment
            rows.append(row)
            marks = ''.join({True: '.', False: 'X', None: '-'}[row[k]]
                            for k in ('ok_action', 'ok_place', 'ok_environment'))
            print(f'{marks} {seconds:4.1f}s {text} -> {row["got_action"]}|{got}|{row["got_environment"]} {row["question"]}', flush=True)
    finally:
        for p in processes:
            os.killpg(p.pid, signal.SIGINT)
        for p in processes:
            p.wait(timeout=15)
    summary = {k: (sum(r[k] is True for r in rows), sum(r[k] is not None for r in rows))
               for k in ('ok_action', 'ok_place', 'ok_environment')}
    wrong = [r for r in rows if not r['question'] and (not r['ok_action'] or r['ok_place'] is False)]
    summary.update(asks=sum(bool(r['question']) for r in rows), wrong=len(wrong),
                   wrong_moves=sum(r['got_action'] in ('guiado', 'busqueda') for r in wrong))
    print(summary, 'mean', round(sum(r['seconds'] for r in rows)/len(rows), 2), 's')
    json.dump(dict(model=model, summary=summary, rows=rows), open(output, 'w'), ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
