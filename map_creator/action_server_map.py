#!/usr/bin/env python3
"""ROS runs in system Python; geospatial work runs in its own Conda process."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from map_creator_interfaces.action import GenerateCostmap


class MapActionServer(Node):
    def __init__(self):
        super().__init__("map_action_server")
        here = Path(__file__).resolve().parent
        self.declare_parameter("generator_script", str(here / "main.py"))
        self.declare_parameter("generator_python", str(Path.home() / "miniconda3/envs/map_generator/bin/python"))
        self.declare_parameter("output_root", str(here / "output_actions"))
        self.declare_parameter("generation_timeout", 600.0)
        self.declare_parameter("cache_generation_timeout", 1800.0)
        self.script = Path(self.get_parameter("generator_script").value).expanduser().resolve()
        self.python = Path(self.get_parameter("generator_python").value).expanduser().resolve()
        self.output_root = Path(self.get_parameter("output_root").value).expanduser().resolve()
        self.timeout = float(self.get_parameter("generation_timeout").value)
        self.cache_timeout = float(self.get_parameter("cache_generation_timeout").value)
        if not self.script.is_file() or not self.python.is_file():
            raise ValueError("generator_script o generator_python no existe")
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError("generation_timeout debe ser > 0")
        if not math.isfinite(self.cache_timeout) or self.cache_timeout <= 0:
            raise ValueError('cache_generation_timeout debe ser > 0')
        self.lock = threading.Lock()
        self.busy = False
        self.server = ActionServer(
            self, GenerateCostmap, "generate_costmap",
            execute_callback=self.execute, goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.get_logger().info("Accion /generate_costmap lista")

    def accept_goal(self, goal):
        values = (goal.latitude_a, goal.longitude_a, goal.latitude_b,
                  goal.longitude_b, goal.resolution, goal.expansion_m)
        valid = all(math.isfinite(v) for v in values)
        valid = valid and all(-80 < v < 84 for v in (goal.latitude_a, goal.latitude_b))
        valid = valid and all(-180 <= v <= 180 for v in (goal.longitude_a, goal.longitude_b))
        valid = valid and goal.resolution > 0 and goal.expansion_m >= 0
        valid = valid and goal.latitude_a != goal.latitude_b and goal.longitude_a != goal.longitude_b
        with self.lock:
            if not valid or self.busy:
                self.get_logger().warning("Goal rechazado: parametros invalidos o generador ocupado")
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    @staticmethod
    def stop_process(process):
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        except ProcessLookupError:
            process.wait()

    def execute(self, handle):
        result = GenerateCostmap.Result()
        process = None
        try:
            goal = handle.request
            timeout = self.cache_timeout if goal.prepare_cache else self.timeout
            directory = self.output_root / bytes(handle.goal_id.uuid).hex()
            directory.mkdir(parents=True, exist_ok=False)
            command = [str(self.python), "-u", str(self.script),
                       "--point-a", str(goal.latitude_a), str(goal.longitude_a),
                       "--point-b", str(goal.latitude_b), str(goal.longitude_b),
                       "--resolution", str(goal.resolution),
                       "--expansion-m", str(goal.expansion_m),
                       "--output-dir", str(directory), "--progress-json"]
            if not goal.use_satellite:
                command.append("--osm-only")
            if goal.prepare_cache:
                command.extend(['--prepare-cache', '--cache-dir', str(directory / 'route_cache')])
            elif goal.cache_path:
                command.extend(['--cache-dir', goal.cache_path])
            env = os.environ.copy()
            # ROS PYTHONPATH must not load system binary extensions in Conda.
            env.pop("PYTHONPATH", None)
            env.pop("PYTHONHOME", None)
            env["MAP_GENERATOR_NO_REEXEC"] = "1"
            log_path = directory / "generation.log"
            with log_path.open("w") as output, log_path.open() as reader:
                process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                           env=env, start_new_session=True)
                started = time.monotonic()
                buffer = ""
                while True:
                    if handle.is_cancel_requested:
                        self.stop_process(process)
                        handle.canceled()
                        result.message = f"Generacion cancelada. Log: {log_path}"
                        return result
                    if not rclpy.ok() or time.monotonic() - started > timeout:
                        raise TimeoutError("Generacion interrumpida o tiempo limite excedido")
                    finished = process.poll() is not None
                    buffer += reader.read()
                    lines = buffer.split("\n")
                    buffer = lines.pop()
                    for line in lines:
                        if line.startswith("MAP_PROGRESS "):
                            event = json.loads(line[len("MAP_PROGRESS "):])
                            feedback = GenerateCostmap.Feedback()
                            feedback.progress = float(event["progress"])
                            feedback.stage = event["stage"]
                            handle.publish_feedback(feedback)
                    if finished:
                        break
                    time.sleep(0.1)
            if process.returncode != 0:
                raise RuntimeError(f"Generador termino con codigo {process.returncode}. Log: {log_path}")
            if goal.prepare_cache:
                cache = directory / 'route_cache'
                if not (cache / 'cache.json').is_file():
                    raise RuntimeError('El generador no produjo la cache')
                if handle.is_cancel_requested:
                    handle.canceled()
                    result.message = 'Descarga de cache cancelada'
                    return result
                result.success = True
                result.cache_path = str(cache)
                result.message = 'Cache OSM/ortofoto preparada'
                handle.succeed()
                return result
            map_path = directory / "costmap_nav2.yaml"
            if not map_path.is_file() or not (directory / "costmap_nav2.png").is_file():
                raise RuntimeError("El generador no produjo los archivos del mapa")
            if handle.is_cancel_requested:
                handle.canceled()
                result.message = "Generacion cancelada"
                return result
            result.success = True
            result.map_yaml_path = str(map_path)
            result.message = "Mapa generado (coordenadas UTM absolutas)"
            handle.succeed()
            return result
        except Exception as exc:
            result.message = str(exc)
            if rclpy.ok():
                self.get_logger().error(result.message)
                handle.abort()
            return result
        finally:
            self.stop_process(process)
            with self.lock:
                self.busy = False


def main():
    rclpy.init()
    node = MapActionServer()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        executor.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
