#!/usr/bin/env python3
"""Comprueba que los JSON, YAML y XML del repositorio se pueden leer y que no se ha colado ningún fichero grande."""
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
LIMIT = 5_000_000  # lo que pese más va en la rama «recursos»
SKIP = {'ros2_ws/src/social_bt_nodes/config/nao_set_leds_examples.xml'}  # ejemplos sueltos del original, sin raíz común


def read_yaml(path):
    for _ in yaml.parse(path.read_text()):  # solo la sintaxis: admite etiquetas propias
        pass


READERS = {'.json': lambda p: json.loads(p.read_text()), '.yaml': read_yaml, '.yml': read_yaml, '.repos': read_yaml,
           '.xml': ET.parse, '.sdf': ET.parse}


def main():
    files = subprocess.run(['git', 'ls-files', '-z'], cwd=ROOT, capture_output=True, text=True, check=True).stdout
    errors = []
    for name in filter(None, files.split('\0')):
        path = ROOT/name
        if name in SKIP:
            continue
        if path.stat().st_size > LIMIT:
            errors.append(f'{name}: pesa {path.stat().st_size/1e6:.1f} MB')
        try:
            READERS.get(path.suffix, lambda p: None)(path)
        except Exception as error:
            errors.append(f'{name}: {error}')
    print('\n'.join(errors) or 'Todo correcto')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
