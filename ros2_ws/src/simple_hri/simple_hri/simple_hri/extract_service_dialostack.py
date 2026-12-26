#!/usr/bin/env python3

import json
import re
import threading

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ros2_llm_interfaces.action import LlmInference
from ros2_llm_interfaces.srv import CreateSession
from simple_hri_interfaces.srv import Extract


class DialoStackExtractService(Node):
    """Adapt DialoStack structured inference to the existing Extract service."""

    SCHEMA = {
        "type": "object",
        "properties": {
            "action": {
                "type": "string",
                "enum": ["guiado", "pseudo_guiado", "busqueda", "deteccion", "reconocimiento", "reposo", "desconocido"],
            },
            "place": {"type": "string"},
            "environment": {
                "type": "string",
                "enum": ["interior", "exterior", "desconocido"],
            },
        },
        "required": ["action", "place", "environment"],
    }

    def __init__(self):
        super().__init__("extract_service_dialostack")

        self.declare_parameter("provider", "gemini")
        self.declare_parameter("model", "")
        self.declare_parameter("max_tokens", 120)
        self.declare_parameter("timeout_sec", 30.0)

        self._provider = self.get_parameter("provider").value
        self._model = self.get_parameter("model").value
        self._max_tokens = int(self.get_parameter("max_tokens").value)
        self._timeout = float(self.get_parameter("timeout_sec").value)
        self._session_id = ""
        self._session_lock = threading.Lock()
        self._cb_group = ReentrantCallbackGroup()

        self._create_client = self.create_client(
            CreateSession,
            "/llm/session/create",
            callback_group=self._cb_group,
        )
        self._inference_client = ActionClient(
            self,
            LlmInference,
            "/llm/inference",
            callback_group=self._cb_group,
        )
        self._service = self.create_service(
            Extract,
            "extract_service",
            self._extract_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f'DialoStack extractor ready: provider={self._provider}, model={self._model or "default"}'
        )

    def _system_prompt(self) -> str:
        return (
            "Eres el extractor de intenciones de un perro guía llamado Nico. "
            "Analiza el texto del usuario y devuelve únicamente un objeto JSON válido. "
            "action: guiado si quiere ir, que le lleven, acompañen o guíen a un lugar; "
            "busqueda si quiere encontrar, localizar o saber dónde está un objeto o persona; "
            "reconocimiento si quiere que describas lo que hay alrededor; "
            "deteccion si pide una lista de los objetos que hay o que los detectes; "
            "pseudo_guiado si quiere dirigirte la propia persona, con el mando, el joystick o el anillo; "
            "reposo si pide que pares, esperes, descanses o te quedes quieto; "
            "desconocido para saludos, charla o cualquier otra petición. "
            "place: en guiado, el destino; en busqueda, el objeto o persona que busca, sin "
            "artículos ni posesivos; en los demás casos, cadena vacía. No lo inventes. "
            "environment: interior si es una habitación o algo propio de una casa; exterior si es "
            "una calle, comercio o servicio de la ciudad; si no está claro, desconocido.\n"
            "Ejemplos:\n"
            'Encuéntrame una mesa -> {"action":"busqueda","place":"mesa","environment":"desconocido"}\n'
            'Sabes dónde he dejado la taza -> {"action":"busqueda","place":"taza","environment":"interior"}\n'
            'Vamos a la biblioteca -> {"action":"guiado","place":"biblioteca","environment":"exterior"}\n'
            'Llévame al trastero -> {"action":"guiado","place":"trastero","environment":"interior"}\n'
            'Qué ves -> {"action":"reconocimiento","place":"","environment":"desconocido"}\n'
            'Qué objetos hay -> {"action":"deteccion","place":"","environment":"desconocido"}\n'
            'Te dirijo yo con el mando -> {"action":"pseudo_guiado","place":"","environment":"desconocido"}\n'
            'Espera aquí -> {"action":"reposo","place":"","environment":"desconocido"}\n'
            'Buenos días -> {"action":"desconocido","place":"","environment":"desconocido"}\n'
            'Cómo te llamas -> {"action":"desconocido","place":"","environment":"desconocido"}'
        )

    def _wait_future(self, future, label: str):
        event = threading.Event()
        holder = {}

        def done_callback(done_future):
            holder["future"] = done_future
            event.set()

        future.add_done_callback(done_callback)
        if not event.wait(self._timeout):
            raise TimeoutError(f"timeout esperando {label}")
        return holder["future"].result()

    def _ensure_session(self) -> str:
        with self._session_lock:
            if self._session_id:
                return self._session_id

            if not self._create_client.wait_for_service(timeout_sec=self._timeout):
                raise RuntimeError("/llm/session/create no esta disponible")

            request = CreateSession.Request()
            request.provider = self._provider
            request.model = self._model
            request.system_prompt = self._system_prompt()
            request.stateful = False

            response = self._wait_future(
                self._create_client.call_async(request),
                "/llm/session/create",
            )
            if not response.success:
                raise RuntimeError(response.message or "no se pudo crear la sesion")

            self._session_id = response.session_id
            self.get_logger().info(f"Sesion DialoStack creada: {self._session_id}")
            return self._session_id

    def _infer(self, text: str) -> str:
        if not self._inference_client.wait_for_server(timeout_sec=self._timeout):
            raise RuntimeError("/llm/inference no esta disponible")

        for attempt in range(2):
            goal = LlmInference.Goal()
            goal.session_id = self._ensure_session()
            goal.prompt = f"Texto del usuario: {text}"
            goal.max_tokens = self._max_tokens
            goal.format_schema = json.dumps(self.SCHEMA, ensure_ascii=False)

            goal_handle = self._wait_future(
                self._inference_client.send_goal_async(goal),
                "/llm/inference goal",
            )
            if not goal_handle.accepted:
                raise RuntimeError("DialoStack rechazo la inferencia")

            result = self._wait_future(
                goal_handle.get_result_async(),
                "/llm/inference result",
            ).result
            if result.success:
                return result.answer

            session_lost = "session not found" in (result.answer or "").lower()
            if session_lost and attempt == 0:
                with self._session_lock:
                    self._session_id = ""
                self.get_logger().warn(
                    "Sesion DialoStack perdida; creando una nueva y reintentando"
                )
                continue

            raise RuntimeError(result.answer or result.status or "inferencia fallida")

    @staticmethod
    def _parse_json(answer: str) -> dict:
        answer = answer.strip()
        try:
            value = json.loads(answer)
            return value if isinstance(value, dict) else {}
        except json.JSONDecodeError:
            match = re.search(r"\{.*\}", answer, re.DOTALL)
            if not match:
                return {}
            try:
                value = json.loads(match.group(0))
                return value if isinstance(value, dict) else {}
            except json.JSONDecodeError:
                return {}

    @staticmethod
    def _select_result(interest: str, data: dict) -> str:
        lowered = interest.lower()
        requested = []
        if "acci" in lowered or "intenc" in lowered:
            requested.append("action")
        if "lugar" in lowered or "destino" in lowered or "sitio" in lowered:
            requested.append("place")
        if "interior" in lowered or "exterior" in lowered or "entorno" in lowered:
            requested.append("environment")

        if len(requested) == 1:
            value = str(data.get(requested[0], ""))
            if requested[0] == "place":
                return DialoStackExtractService._normalize_place(value)
            if requested[0] == "environment":
                return DialoStackExtractService._normalize_environment(value)
            return value

        normalized = dict(data)
        normalized["place"] = DialoStackExtractService._normalize_place(
            str(normalized.get("place", ""))
        )
        normalized["environment"] = DialoStackExtractService._normalize_environment(
            str(normalized.get("environment", ""))
        )
        return json.dumps(normalized, ensure_ascii=False)

    @staticmethod
    def _normalize_environment(value: str) -> str:
        value = value.strip().lower()
        if value in {"interior", "dentro", "dentro de la casa", "in"}:
            return "in"
        if value in {"exterior", "fuera", "fuera de la casa", "out"}:
            return "out"
        return "unknown"

    @staticmethod
    def _normalize_place(value: str) -> str:
        """Return a place ready for the BT/geocoder, without leading articles."""
        value = value.strip().strip("\"'.,;:!?¿¡")
        value = " ".join(value.split())
        if not value or value.lower() in {"none", "null", "desconocido"}:
            return ""

        # Handles common forms such as "a la cocina", "al dormitorio" and
        # "en el parque" without damaging the rest of the place name.
        leading_words = {
            "a", "al", "a la", "a el", "a los", "a las",
            "de", "del", "de la", "de el", "de los", "de las",
            "en", "en el", "en la", "en los", "en las",
        }
        changed = True
        while changed:
            changed = False
            lowered = value.lower()
            for prefix in sorted(leading_words, key=len, reverse=True):
                if lowered == prefix:
                    return ""
                if lowered.startswith(prefix + " "):
                    value = value[len(prefix):].strip()
                    changed = True
                    break

        articles = {"el", "la", "los", "las", "un", "una", "unos", "unas"}
        first, separator, rest = value.partition(" ")
        if first.lower() in articles:
            value = rest.strip()
        return value.strip("\"'.,;:!?¿¡").strip()

    def _extract_callback(self, request, response):
        if not request.text.strip():
            response.result = "NONE"
            return response

        try:
            answer = self._infer(request.text.strip())
            data = self._parse_json(answer)
            if not data:
                raise RuntimeError(f"respuesta no JSON: {answer}")
            response.result = self._select_result(request.interest, data)
            self.get_logger().info(f"Extracted: {response.result}")
        except Exception as exc:
            self.get_logger().error(f"DialoStack extract error: {exc}")
            response.result = f"ERROR_DIALOSTACK: {exc}"
        return response


def main(args=None):
    rclpy.init(args=args)
    node = DialoStackExtractService()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
