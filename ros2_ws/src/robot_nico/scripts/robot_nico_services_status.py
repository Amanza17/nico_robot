#!/usr/bin/env python3

import argparse
import shutil
import time
from dataclasses import dataclass
from typing import List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


GREEN = "\033[32m"
YELLOW = "\033[33m"
RED = "\033[31m"
CYAN = "\033[36m"
BOLD = "\033[1m"
RESET = "\033[0m"
CLEAR = "\033[2J\033[H"


@dataclass(frozen=True)
class Check:
    name: str
    node: str
    service: Optional[str] = None
    extra: str = ""


CHECKS = [
    Check("TTS Kokoro", "/tts_service_kokoro", "/tts_service", "Speech output"),
    Check("Sound Play", "/soundplay_node", None, "Audio playback node"),
    Check("STT Local", "/stt_service_local", "/stt_service", "Speech to text"),
    Check("Eleccion de modo", "/intent_service", "/extract_service", "Fast classifier"),
    Check("Segunda opinion", "/extract_service_dialostack", "/extract_service_llm", "Language model"),
    Check("Analyze Image", "/describe_scene", "/analyze_image_service", "Vision analysis"),
]


class ServicesStatus(Node):
    def __init__(self):
        super().__init__("robot_nico_services_status")

    def node_names(self) -> List[str]:
        names = []
        for name, namespace in self.get_node_names_and_namespaces():
            ns = namespace.rstrip("/")
            names.append(f"{ns}/{name}" if ns else f"/{name}")
        return names

    def service_names(self) -> List[str]:
        return [name for name, _ in self.get_service_names_and_types()]


def color_status(ok: bool, waiting: bool = False) -> str:
    if ok:
        return f"{GREEN}OK{RESET}"
    if waiting:
        return f"{YELLOW}WAIT{RESET}"
    return f"{RED}FAIL{RESET}"


def plain_len(value: str) -> int:
    for code in [GREEN, YELLOW, RED, CYAN, BOLD, RESET]:
        value = value.replace(code, "")
    return len(value)


def pad(value: str, width: int) -> str:
    return value + " " * max(0, width - plain_len(value))


def render_table(node: ServicesStatus, waiting: bool, started_at: float, timeout: float) -> str:
    nodes = node.node_names()
    services = node.service_names()
    rows = []
    all_ok = True

    for check in CHECKS:
        node_count = nodes.count(check.node)
        node_ok = node_count == 1
        service_ok = True if check.service is None else check.service in services
        ok = node_ok and service_ok
        all_ok = all_ok and ok

        if node_count == 0:
            node_detail = "missing"
        elif node_count == 1:
            node_detail = "running"
        else:
            node_detail = f"duplicate x{node_count}"
            node_ok = False
            ok = False
            all_ok = False

        if check.service is None:
            service_detail = "-"
        else:
            service_detail = "ready" if service_ok else "missing"

        rows.append([
            color_status(ok, waiting=waiting and not ok),
            check.name,
            check.node,
            node_detail,
            check.service or "-",
            service_detail,
            check.extra,
        ])

    headers = ["STATE", "COMPONENT", "NODE", "NODE STATE", "SERVICE", "SERVICE STATE", "DETAIL"]
    widths = [len(h) for h in headers]
    for row in rows:
        for i, value in enumerate(row):
            widths[i] = max(widths[i], plain_len(value))

    term_width = shutil.get_terminal_size((140, 20)).columns
    total_width = sum(widths) + 3 * (len(widths) - 1) + 4
    if total_width > term_width:
        widths[-1] = max(8, widths[-1] - (total_width - term_width))

    def sep(char: str = "-") -> str:
        return "+" + "+".join(char * (w + 2) for w in widths) + "+"

    elapsed = time.monotonic() - started_at
    title_state = f"{GREEN}ALL SERVICES READY{RESET}" if all_ok else f"{YELLOW}WAITING FOR SERVICES{RESET}"
    if not waiting and not all_ok:
        title_state = f"{RED}SERVICES MISSING{RESET}"

    lines = [
        f"{BOLD}{CYAN}robot_nico services status{RESET}  {title_state}  elapsed={elapsed:.1f}s timeout={timeout:.1f}s",
        sep("-"),
        "| " + " | ".join(pad(headers[i], widths[i]) for i in range(len(headers))) + " |",
        sep("="),
    ]
    for row in rows:
        clipped = []
        for i, value in enumerate(row):
            if plain_len(value) > widths[i]:
                value = value[: max(0, widths[i] - 1)] + "~"
            clipped.append(pad(value, widths[i]))
        lines.append("| " + " | ".join(clipped) + " |")
    lines.append(sep("-"))
    lines.append("Launch: ros2 launch robot_nico robot_nico_services.launch.py")
    lines.append("Exit: Ctrl+C    One shot: ros2 run robot_nico robot_nico_services_status.py --once")
    return "\n".join(lines)


def all_ready(node: ServicesStatus) -> bool:
    nodes = node.node_names()
    services = node.service_names()
    for check in CHECKS:
        if nodes.count(check.node) != 1:
            return False
        if check.service is not None and check.service not in services:
            return False
    return True


def main():
    parser = argparse.ArgumentParser(description="Show robot_nico service launch status as a table")
    parser.add_argument("--once", action="store_true", help="print once and exit")
    parser.add_argument("--timeout", type=float, default=20.0, help="seconds to wait before reporting FAIL")
    parser.add_argument("--period", type=float, default=1.0, help="refresh period in seconds")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = ServicesStatus()
    started_at = time.monotonic()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            elapsed = time.monotonic() - started_at
            waiting = elapsed < args.timeout
            output = render_table(node, waiting=waiting, started_at=started_at, timeout=args.timeout)

            if args.once:
                print(output)
                break

            print(CLEAR + output, flush=True)
            if all_ready(node):
                time.sleep(args.period)
            else:
                time.sleep(args.period)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
