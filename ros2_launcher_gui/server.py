#!/usr/bin/env python3
import argparse
import json
import os
import re
import shlex
import signal
import socket
import subprocess
import threading
import time
import uuid
from collections import deque
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse


APP_DIR = Path(__file__).resolve().parent
CONFIG_PATH = APP_DIR / "config.json"
OUTDOOR_PATH = APP_DIR / "exterior.json"
STATIC_DIR = APP_DIR / "static"
LOG_LIMIT = 900

START_RE = re.compile(r"\[INFO\]\s+\[(?P<name>[^\]]+)\]: process started with pid \[(?P<pid>\d+)\]")
ANSI_RE = re.compile(r"\x1b\[[0-9;]*m")
EXIT_RE = re.compile(r"\[[A-Z]+\]\s+\[(?P<name>[^\]]+)\]: process has (?:finished cleanly|died).*pid (?P<pid>\d+).*exit code (?P<code>-?\d+)")


def now_ms():
    return int(time.time() * 1000)


def load_config():
    with CONFIG_PATH.open("r", encoding="utf-8") as fh:
        return json.load(fh)


def save_config(config):
    tmp = CONFIG_PATH.with_suffix(".json.tmp")
    with tmp.open("w", encoding="utf-8") as fh:
        json.dump(config, fh, indent=2, ensure_ascii=True)
        fh.write("\n")
    tmp.replace(CONFIG_PATH)


class RosRunner:
    def __init__(self, config):
        self.config = config

    def shell_script(self, command):
        workspace = (APP_DIR / self.config["workspace"]).resolve()
        ros_setup = self.config.get("ros_setup")
        workspace_setup = self.config.get("workspace_setup")
        lines = [f"cd {sh_quote(workspace)}", f"export NICO_ROOT={sh_quote(APP_DIR.parent)}"]
        if ros_setup:
            lines.append(f"if [ -f {sh_quote(ros_setup)} ]; then . {sh_quote(ros_setup)}; else echo '[ros2-gui] no existe ros_setup: {ros_setup}'; fi")
        if workspace_setup:
            setup_path = str(Path(workspace_setup))
            lines.append(f"if [ -f {sh_quote(setup_path)} ]; then . {sh_quote(setup_path)}; else echo '[ros2-gui] no existe workspace_setup: {setup_path}'; fi")
        for index, extra_setup in enumerate(self.config.get("extra_setups", []), start=1):
            setup_path = str(Path(extra_setup))
            lines.append(f"if [ -f {sh_quote(setup_path)} ]; then . {sh_quote(setup_path)}; else echo '[ros2-gui] no existe extra_setup {index}: {setup_path}'; fi")
        command = normalize_shell_command(command)
        lines.append(command)
        return "\n".join(lines)

    def run_text(self, command, timeout=4):
        try:
            completed = subprocess.run(
                ["bash", "-lc", self.shell_script(command)],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=timeout,
            )
            return completed.returncode, completed.stdout.strip()
        except subprocess.TimeoutExpired as exc:
            output = exc.stdout or ""
            if isinstance(output, bytes):
                output = output.decode("utf-8", "replace")
            return 124, output.strip() or "Timeout"

    def popen(self, command):
        return subprocess.Popen(
            ["bash", "-lc", self.shell_script(command)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )


def outdoor_command(step, values, options):
    """Fill the step's command, accepting only sensible values."""
    lat, lon = float(values["lat"]), float(values["lon"])
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("La latitud va de -90 a 90 y la longitud de -180 a 180")
    city = str(values["city"]).strip()
    if not city or not re.fullmatch(r"[\w .,'-]+", city):
        raise ValueError("Escribe una ciudad válida")
    for name, allowed in options.items():
        if values[name] not in allowed:
            raise ValueError(f"Opción desconocida: {values[name]}")
    return step["command"].format(
        place=values["place"], speed=values["speed"], window="true" if values["window"] else "false",
        lat=f"{lat:.7f}", lon=f"{lon:.7f}", city=shlex.quote(city),
        ring="true" if values["ring"] else "false")


def outdoor_checks():
    """What is already open, also when it was not launched from here."""
    with socket.socket() as probe:
        probe.settimeout(0.3)
        osrm = probe.connect_ex(("127.0.0.1", 5001)) == 0
    isaac = subprocess.run(["pgrep", "-f", "kit/kit .*isaacsim"], stdout=subprocess.DEVNULL).returncode == 0
    gazebo = subprocess.run(["pgrep", "-f", r"gz sim .*\.sdf"], stdout=subprocess.DEVNULL).returncode == 0
    free = re.search(r"MemAvailable:\s+(\d+)", Path("/proc/meminfo").read_text())
    return {"osrm": osrm, "isaac": isaac, "gazebo": gazebo, "gemini_key": bool(os.environ.get("GEMINI_API_KEY")),
            "free_gb": round(int(free.group(1)) / 1048576, 1) if free else None}


def sh_quote(value):
    return "'" + str(value).replace("'", "'\"'\"'") + "'"


def normalize_shell_command(command):
    stripped = command.strip()
    if stripped.startswith("source "):
        return ". " + stripped[len("source "):]
    return command


def component_key(name, known):
    candidates = [name, re.sub(r"-\d+$", "", name)]
    expanded = []
    for candidate in candidates:
        expanded.append(candidate)
        if candidate.endswith(".py"):
            expanded.append(candidate[:-3])
    for candidate in expanded:
        if candidate in known:
            return candidate
    return expanded[0]


def process_children():
    try:
        output = subprocess.check_output(["ps", "-eo", "pid=,ppid="], text=True)
    except Exception:
        return {}
    children = {}
    for line in output.splitlines():
        parts = line.split()
        if len(parts) != 2:
            continue
        pid, ppid = map(int, parts)
        children.setdefault(ppid, []).append(pid)
    return children


def process_tree(pid):
    children = process_children()
    result = []
    stack = [pid]
    seen = set()
    while stack:
        current = stack.pop()
        if current in seen:
            continue
        seen.add(current)
        result.append(current)
        stack.extend(children.get(current, []))
    return list(reversed(result))


def process_alive(pid):
    stat_path = Path(f"/proc/{pid}/stat")
    try:
        stat = stat_path.read_text(errors="ignore")
    except FileNotFoundError:
        return False
    except Exception:
        stat = ""
    parts = stat.split()
    if len(parts) > 2 and parts[2] == "Z":
        return False
    try:
        os.kill(pid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def group_alive(pgid):
    """A launch can end before some of its nodes do."""
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False


def signal_process_tree(pid, sig):
    for target in process_tree(pid):
        try:
            os.kill(target, sig)
        except ProcessLookupError:
            pass


class ManagedProcess:
    def __init__(self, session_id, launcher, command, runner):
        self.session_id = session_id
        self.launcher_id = launcher.get("id", "custom")
        self.launcher_name = launcher.get("name", self.launcher_id)
        self.command = command
        self.runner = runner
        self.created_at = now_ms()
        self.updated_at = self.created_at
        self.proc = runner.popen(command)
        self.logs = deque(maxlen=LOG_LIMIT)
        self.components = {}
        self.config_components = {c["name"]: c for c in launcher.get("components", []) if c.get("name")}
        for name, component in self.config_components.items():
            self.components[name] = {
                "name": name,
                "pid": None,
                "status": "pending",
                "exit_code": None,
                "restartable": bool(component.get("command")),
                "command": component.get("command"),
                "updated_at": self.created_at,
            }
        self.status = "starting"
        self.returncode = None
        self.stop_requested = False
        self.ready_re = re.compile(launcher["ready"]) if launcher.get("ready") else None
        self.ready = False
        if len(self.components) == 1 and "ros2 launch" not in command:
            component = next(iter(self.components.values()))
            component["pid"] = self.proc.pid
            component["status"] = "running"
            component["updated_at"] = self.created_at
            self.status = "running"
        self._reader = threading.Thread(target=self._read_output, daemon=True)
        self._reader.start()
        self._watcher = threading.Thread(target=self._watch, daemon=True)
        self._watcher.start()

    def _append_log(self, line):
        item = {"ts": now_ms(), "line": ANSI_RE.sub("", line.rstrip("\n"))}
        self.logs.append(item)
        self.updated_at = item["ts"]
        if self.ready_re and self.ready_re.search(item["line"]):
            self.ready = True
        self._parse_ros_launch_line(item["line"])

    def _parse_ros_launch_line(self, line):
        started = START_RE.search(line)
        if started:
            raw_name = started.group("name")
            name = component_key(raw_name, self.config_components)
            self.components[name] = {
                **self.components.get(name, {"name": name}),
                "pid": int(started.group("pid")),
                "status": "running",
                "exit_code": None,
                "restartable": bool(self.config_components.get(name, {}).get("command")),
                "command": self.config_components.get(name, {}).get("command"),
                "launch_name": raw_name,
                "updated_at": now_ms(),
            }
            self.status = "running"
            return
        exited = EXIT_RE.search(line)
        if exited:
            raw_name = exited.group("name")
            name = component_key(raw_name, self.config_components)
            code = int(exited.group("code"))
            previous = self.components.get(name, {"name": name})
            stopped_by_user = previous.get("status") == "stopping"
            self.components[name] = {
                **previous,
                "pid": int(exited.group("pid")),
                "status": "stopped" if code == 0 or stopped_by_user else "failed",
                "exit_code": code,
                "restartable": bool(self.config_components.get(name, {}).get("command")),
                "command": self.config_components.get(name, {}).get("command"),
                "launch_name": raw_name,
                "updated_at": now_ms(),
            }

    def _read_output(self):
        assert self.proc.stdout is not None
        for line in self.proc.stdout:
            self._append_log(line)

    def _watch(self):
        self.returncode = self.proc.wait()
        user_stopped = self.stop_requested or self.status == "stopping"
        while self.status == "stopping" and group_alive(self.proc.pid):
            time.sleep(0.1)  # _terminate_later ends the stragglers
        if self.returncode == 0 or user_stopped:
            self.status = "stopped"
        else:
            self.status = "failed"
        self.updated_at = now_ms()
        final_status = "stopped" if self.returncode == 0 or user_stopped else "failed"
        for component in self.components.values():
            if component.get("status") in ("running", "pending", "starting", "stopping"):
                component["status"] = final_status
                component["exit_code"] = self.returncode
                component["updated_at"] = self.updated_at
        if not self.components and self.returncode is not None:
            self.components[self.launcher_name] = {
                "name": self.launcher_name,
                "pid": self.proc.pid,
                "status": final_status,
                "exit_code": self.returncode,
                "restartable": True,
                "command": self.command,
                "updated_at": self.updated_at,
            }

    def stop(self):
        if not group_alive(self.proc.pid):
            return
        self.status = "stopping"
        self.stop_requested = True
        try:
            os.killpg(self.proc.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        threading.Thread(target=self._terminate_later, daemon=True).start()

    def stop_component(self, component_name):
        component = self.components.get(component_name)
        if not component:
            raise KeyError(component_name)
        pid = component.get("pid")
        if not pid:
            raise ValueError("component has no pid")
        if component.get("status") not in ("running", "starting", "pending"):
            return component
        self.stop_requested = True
        if pid == self.proc.pid:
            self.status = "stopping"
        component["status"] = "stopping"
        component["updated_at"] = now_ms()
        self._append_log(f"[ros2-gui] parando componente {component_name} con pid {pid}")
        if not process_alive(pid):
            component["status"] = "stopped"
            component["exit_code"] = 0
            component["updated_at"] = now_ms()
            return component
        signal_process_tree(pid, signal.SIGINT)
        threading.Thread(target=self._terminate_component_later, args=(component_name, pid), daemon=True).start()
        return component

    def _terminate_later(self):
        for delay, sig, label in ((4, signal.SIGTERM, "SIGTERM"), (3, signal.SIGKILL, "SIGKILL")):
            time.sleep(delay)
            if not group_alive(self.proc.pid):
                return
            self._append_log(f"[ros2-gui] launcher sigue vivo; enviando {label} al grupo {self.proc.pid}")
            try:
                os.killpg(self.proc.pid, sig)
            except ProcessLookupError:
                return

    def _terminate_component_later(self, component_name, pid):
        for delay, sig, label in ((2, signal.SIGTERM, "SIGTERM"), (3, signal.SIGKILL, "SIGKILL")):
            time.sleep(delay)
            component = self.components.get(component_name)
            if not component or component.get("status") != "stopping":
                return
            if not process_alive(pid):
                component["status"] = "stopped"
                component["exit_code"] = 0
                component["updated_at"] = now_ms()
                return
            self._append_log(f"[ros2-gui] {component_name} sigue vivo; enviando {label} a pid {pid}")
            signal_process_tree(pid, sig)
        time.sleep(1)
        component = self.components.get(component_name)
        if component and component.get("status") == "stopping":
            if process_alive(pid):
                self._append_log(f"[ros2-gui] no se pudo matar {component_name} con pid {pid}")
                component["status"] = "failed"
            else:
                component["status"] = "stopped"
                component["exit_code"] = 0
            component["updated_at"] = now_ms()

    def to_dict(self):
        return {
            "id": self.session_id,
            "launcher_id": self.launcher_id,
            "launcher_name": self.launcher_name,
            "command": self.command,
            "pid": self.proc.pid,
            "status": self.status,
            "ready": self.ready,
            "returncode": self.returncode,
            "created_at": self.created_at,
            "updated_at": self.updated_at,
            "components": sorted(self.components.values(), key=lambda c: c["name"]),
            "logs": list(self.logs)[-300:],
        }


class AppState:
    def __init__(self):
        self.config = load_config()
        self.runner = RosRunner(self.config)
        self.sessions = {}
        self.lock = threading.Lock()
        self.graph_cache = {"ts": 0, "nodes": [], "topics": [], "services": [], "error": None}

    def reload_config(self):
        with self.lock:
            self.config = load_config()
            self.runner = RosRunner(self.config)

    def start_launcher(self, launcher_id, command_override=None, name_override=None):
        with self.lock:
            launcher = next((l for l in self.config["launchers"] if l["id"] == launcher_id), None)
            if launcher is None and command_override:
                launcher = {"id": "custom", "name": name_override or "Comando custom", "command": command_override, "components": [{"name": name_override or "Comando custom", "command": command_override}]}
            if launcher is None:
                raise KeyError(launcher_id)
            command = command_override or launcher["command"]
            session_id = uuid.uuid4().hex[:10]
            self.sessions[session_id] = ManagedProcess(session_id, launcher, command, self.runner)
            return self.sessions[session_id]

    def outdoor(self):
        steps = json.loads(OUTDOOR_PATH.read_text(encoding="utf-8"))
        with self.lock:
            sessions = {s.launcher_id: s.to_dict() for s in self.sessions.values()
                        if s.launcher_id.startswith("exterior:")}
        for step in steps["steps"]:
            step["session"] = sessions.get("exterior:" + step["id"])
        return {**steps, "checks": outdoor_checks()}

    def start_outdoor(self, step_id, values):
        config = json.loads(OUTDOOR_PATH.read_text(encoding="utf-8"))
        step = next((s for s in config["steps"] if s["id"] == step_id), None)
        if step is None:
            raise KeyError(step_id)
        command = outdoor_command(step, {**config["values"], **values}, config["options"])
        if step.get("check") and outdoor_checks()[step["check"]]:
            raise ValueError(f"{step['name']} ya está abierto")
        launcher = {"id": "exterior:" + step_id, "name": f"Exterior {step['number']} - {step['name']}",
                    "ready": step.get("ready")}
        with self.lock:
            for key, old in list(self.sessions.items()):
                if old.launcher_id == launcher["id"]:
                    if group_alive(old.proc.pid):
                        raise ValueError(f"{step['name']} ya está en marcha")
                    del self.sessions[key]
            session_id = uuid.uuid4().hex[:10]
            self.sessions[session_id] = ManagedProcess(session_id, launcher, command, self.runner)
            return self.sessions[session_id]

    def stop_session(self, session_id):
        with self.lock:
            session = self.sessions[session_id]
            session.stop()
            return session

    def remove_session(self, session_id):
        with self.lock:
            session = self.sessions.pop(session_id)
            session.stop()
            return session

    def restart_session(self, session_id):
        with self.lock:
            old = self.sessions.pop(session_id)
            old.stop()
            launcher = next((l for l in self.config["launchers"] if l["id"] == old.launcher_id), None)
            if launcher is None:
                launcher = {
                    "id": old.launcher_id,
                    "name": old.launcher_name,
                    "command": old.command,
                    "components": [
                        {"name": c.get("name"), "command": c.get("command")}
                        for c in old.components.values()
                        if c.get("name") and c.get("command")
                    ],
                }
            session_id = uuid.uuid4().hex[:10]
            self.sessions[session_id] = ManagedProcess(session_id, launcher, old.command, self.runner)
            return self.sessions[session_id]

    def restart_component(self, session_id, component_name):
        with self.lock:
            parent = self.sessions[session_id]
            component = parent.components.get(component_name) or parent.config_components.get(component_name)
            command = component.get("command") if component else None
            if not command:
                raise ValueError("component has no restart command")
            launcher = {
                "id": f"{parent.launcher_id}:{component_name}",
                "name": component_name,
                "command": command,
                "components": [{"name": component_name, "command": command}],
            }
            new_id = uuid.uuid4().hex[:10]
            self.sessions[new_id] = ManagedProcess(new_id, launcher, command, self.runner)
            parent._append_log(f"[ros2-gui] relanzado componente {component_name}: {command}")
            return self.sessions[new_id]

    def stop_component(self, session_id, component_name):
        with self.lock:
            session = self.sessions[session_id]
            component = session.stop_component(component_name)
            return session, component

    def subscribe_topic(self, topic, mode):
        if not topic.startswith("/"):
            raise ValueError("invalid topic")
        commands = {
            "echo": f"ros2 topic echo {sh_quote(topic)}",
            "hz": f"ros2 topic hz {sh_quote(topic)}",
            "bw": f"ros2 topic bw {sh_quote(topic)}",
            "once": f"ros2 topic echo --once {sh_quote(topic)}",
        }
        command = commands.get(mode)
        if command is None:
            raise ValueError("invalid topic subscription mode")
        launcher = {
            "id": f"topic:{mode}:{topic}",
            "name": f"Topic {mode}: {topic}",
            "command": command,
            "components": [{"name": topic, "command": command}],
        }
        session_id = uuid.uuid4().hex[:10]
        with self.lock:
            self.sessions[session_id] = ManagedProcess(session_id, launcher, command, self.runner)
            return self.sessions[session_id]

    def graph(self):
        if now_ms() - self.graph_cache["ts"] < 2000:
            return self.graph_cache
        nodes_code, nodes = self.runner.run_text("ros2 node list", timeout=3)
        topics_code, topics = self.runner.run_text("ros2 topic list -t", timeout=3)
        services_code, services = self.runner.run_text("ros2 service list -t", timeout=3)
        error = None
        if nodes_code not in (0, 1) or topics_code not in (0, 1) or services_code not in (0, 1):
            error = "\n".join(x for x in [nodes, topics, services] if x)
        self.graph_cache = {
            "ts": now_ms(),
            "nodes": split_lines(nodes),
            "topics": split_lines(topics),
            "services": split_lines(services),
            "error": error,
        }
        return self.graph_cache

    def add_launcher(self, payload):
        name = payload.get("name", "").strip()
        command = payload.get("command", "").strip()
        if not name or not command:
            raise ValueError("name and command are required")
        launcher_id = re.sub(r"[^a-z0-9_]+", "_", name.lower()).strip("_") or uuid.uuid4().hex[:8]
        with self.lock:
            existing = {item["id"] for item in self.config["launchers"]}
            base = launcher_id
            index = 2
            while launcher_id in existing:
                launcher_id = f"{base}_{index}"
                index += 1
            item = {
                "id": launcher_id,
                "name": name,
                "description": payload.get("description", "").strip(),
                "command": command,
                "components": payload.get("components", []),
            }
            self.config["launchers"].append(item)
            save_config(self.config)
            return item


def split_lines(text):
    return [line for line in text.splitlines() if line.strip()]


STATE = AppState()


class Handler(SimpleHTTPRequestHandler):
    def translate_path(self, path):
        parsed = urlparse(path)
        clean = parsed.path
        if clean == "/":
            clean = "/index.html"
        return str(STATIC_DIR / clean.lstrip("/"))

    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path == "/api/config":
            return self.json_response({"config": STATE.config})
        if parsed.path == "/api/state":
            with STATE.lock:
                sessions = [session.to_dict() for session in STATE.sessions.values()]
            return self.json_response({"sessions": sessions, "graph": STATE.graph()})
        if parsed.path == "/api/exterior":
            return self.json_response(STATE.outdoor())
        if parsed.path == "/api/topic-info":
            topic = parse_qs(parsed.query).get("topic", [""])[0]
            return self.topic_info(topic)
        return super().do_GET()

    def do_POST(self):
        parsed = urlparse(self.path)
        origin = self.headers.get("Origin")
        if origin and origin != f"http://{self.headers.get('Host')}":
            # Any web page open in the browser could otherwise run commands here.
            return self.error_json(HTTPStatus.FORBIDDEN, "request from another site")
        try:
            if parsed.path == "/api/exterior/start":
                payload = self.read_json()
                session = STATE.start_outdoor(payload.get("step", ""), payload.get("values", {}))
                return self.json_response({"ok": True, "session": session.to_dict()})
            if parsed.path == "/api/reload-config":
                STATE.reload_config()
                return self.json_response({"ok": True, "config": STATE.config})
            if parsed.path == "/api/launchers":
                item = STATE.add_launcher(self.read_json())
                return self.json_response({"ok": True, "launcher": item})
            if parsed.path == "/api/start":
                payload = self.read_json()
                session = STATE.start_launcher(
                    payload.get("launcher_id", ""),
                    command_override=payload.get("command"),
                    name_override=payload.get("name"),
                )
                return self.json_response({"ok": True, "session": session.to_dict()})
            if parsed.path == "/api/stop":
                payload = self.read_json()
                session = STATE.stop_session(payload["session_id"])
                return self.json_response({"ok": True, "session": session.to_dict()})
            if parsed.path == "/api/remove":
                payload = self.read_json()
                STATE.remove_session(payload["session_id"])
                return self.json_response({"ok": True})
            if parsed.path == "/api/restart-session":
                payload = self.read_json()
                session = STATE.restart_session(payload["session_id"])
                return self.json_response({"ok": True, "session": session.to_dict()})
            if parsed.path == "/api/stop-component":
                payload = self.read_json()
                session, component = STATE.stop_component(payload["session_id"], payload["component"])
                return self.json_response({"ok": True, "session": session.to_dict(), "component": component})
            if parsed.path == "/api/restart-component":
                payload = self.read_json()
                session = STATE.restart_component(payload["session_id"], payload["component"])
                return self.json_response({"ok": True, "session": session.to_dict()})
            if parsed.path == "/api/subscribe-topic":
                payload = self.read_json()
                session = STATE.subscribe_topic(payload.get("topic", "").strip(), payload.get("mode", "echo").strip())
                return self.json_response({"ok": True, "session": session.to_dict()})
        except KeyError as exc:
            return self.error_json(HTTPStatus.NOT_FOUND, str(exc))
        except ValueError as exc:
            return self.error_json(HTTPStatus.BAD_REQUEST, str(exc))
        except Exception as exc:
            return self.error_json(HTTPStatus.INTERNAL_SERVER_ERROR, str(exc))
        return self.error_json(HTTPStatus.NOT_FOUND, "unknown endpoint")

    def topic_info(self, topic):
        topic = unquote(topic).strip()
        if not topic.startswith("/"):
            return self.error_json(HTTPStatus.BAD_REQUEST, "invalid topic")
        code, output = STATE.runner.run_text(f"ros2 topic info {sh_quote(topic)} --verbose", timeout=4)
        return self.json_response({"ok": code == 0, "topic": topic, "output": output})

    def read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length).decode("utf-8")
        return json.loads(raw or "{}")

    def json_response(self, payload, status=HTTPStatus.OK):
        data = json.dumps(payload).encode("utf-8")
        try:
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except BrokenPipeError:
            pass

    def error_json(self, status, message):
        return self.json_response({"ok": False, "error": message}, status)


def main():
    parser = argparse.ArgumentParser(description="Panel web local para lanzar y depurar ROS2.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"ROS2 launcher GUI: http://{args.host}:{args.port}")
    print(f"Config: {CONFIG_PATH}")
    print(f"Exterior: http://{args.host}:{args.port}/exterior.html", flush=True)

    def leave(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, leave)
    signal.signal(signal.SIGHUP, leave)  # closing the terminal
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        with STATE.lock:
            sessions = list(STATE.sessions.values())
        for session in sessions:
            session.stop()
        # stop() insists for 7 s from its own thread; leaving earlier would orphan them.
        deadline = time.monotonic() + 9
        while time.monotonic() < deadline and any(group_alive(s.proc.pid) for s in sessions):
            time.sleep(0.1)


if __name__ == "__main__":
    main()
