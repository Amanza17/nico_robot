#!/bin/bash
# Buttons for the whole outdoor system. Closing this terminal (or Ctrl+C) stops everything launched from the page.
cd "$(dirname "$(realpath "$0")")" || exit 1
url=http://127.0.0.1:8765/exterior.html
if curl -sf -o /dev/null "http://127.0.0.1:8765/api/exterior"; then
    exec xdg-open "$url"
fi
(sleep 1; xdg-open "$url" >/dev/null 2>&1) &
exec /usr/bin/python3 server.py
