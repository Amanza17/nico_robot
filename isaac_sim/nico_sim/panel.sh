#!/bin/bash
# Window to launch and debug Nico. Opens nothing heavy until you press "Lanzar".
cd "$(dirname "$(realpath "$0")")" && exec python3 panel.py
