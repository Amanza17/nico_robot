#!/usr/bin/env python3
"""Gemini text extraction service with model fallbacks."""
import os
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import String
from simple_hri_interfaces.srv import Extract

from simple_hri.gemini_generate import GeminiApiError, generate_content, retryable_status


class ExtractServiceGemini(Node):
    def __init__(self):
        super().__init__('extract_service_gemini_node')
        self.declare_parameter('prompt_file', 'basic_prompt_es.txt')
        self.declare_parameter('model', 'gemini-3.8-flash')
        self.declare_parameter(
            'fallback_models',
            'gemini-3.7-flash,gemini-3.5-flash,gemini-3.1-flash-lite,gemini-2.5-flash-lite')
        self.declare_parameter('api_timeout', 30.0)
        self.declare_parameter('max_output_tokens', 150)

        self.api_key = os.getenv('GEMINI_API_KEY')
        self.model = str(self.get_parameter('model').value)
        self.models = [self.model] + [m.strip() for m in str(
            self.get_parameter('fallback_models').value).split(',')
            if m.strip() and m.strip() != self.model]
        self.timeout = float(self.get_parameter('api_timeout').value)
        self.max_output_tokens = int(self.get_parameter('max_output_tokens').value)
        self.system_prompt = self._load_prompt(str(self.get_parameter('prompt_file').value))

        self.pub = self.create_publisher(String, '/extracted_text', 10)
        self.srv = self.create_service(Extract, 'extract_service', self.callback)
        self.get_logger().info(f'Extract Gemini listo: {" -> ".join(self.models)}')

    def _load_prompt(self, prompt_file):
        path = Path(prompt_file)
        if not path.is_absolute():
            path = Path(get_package_share_directory('simple_hri')) / 'params' / prompt_file
        try:
            content = path.read_text(encoding='utf-8')
            self.get_logger().info(f'Prompt cargado desde: {path}')
            return content
        except OSError:
            self.get_logger().warning(f'No se encontro {path}; usando prompt por defecto')
            return ('Eres un extractor de informacion. Devuelve SOLO la informacion solicitada. '
                    'Si no existe, devuelve exactamente NONE.')

    @staticmethod
    def _clean(value):
        value = value.strip()
        if value.lower().startswith('respuesta:'):
            value = value.split(':', 1)[1].strip()
        return value or 'NONE'

    def _extract(self, interest, text):
        user = (f'interest: "{interest}"\n'
                f'texto del usuario: "{text}"\n\n'
                'Devuelve exclusivamente el dato extraido, sin explicaciones.')
        parts = [{'text': user}]
        last_error = None
        for index, model in enumerate(self.models):
            try:
                result = generate_content(
                    self.api_key, model, self.system_prompt, parts,
                    max_output_tokens=self.max_output_tokens,
                    temperature=0.1, timeout=self.timeout)
                if index:
                    self.get_logger().warning(f'Fallback Gemini activo: {model}')
                return self._clean(result)
            except GeminiApiError as exc:
                last_error = exc
                if not retryable_status(exc.status) or index == len(self.models) - 1:
                    raise
                self.get_logger().warning(
                    f'{model} no disponible ({exc}); probando {self.models[index + 1]}')
        raise last_error or GeminiApiError(0, 'No hay modelos Gemini disponibles')

    def callback(self, request, response):
        if not request.interest:
            response.result = 'ERROR: Missing interest'
            return response
        if not request.text:
            response.result = 'NONE'
            return response
        try:
            self.get_logger().info(f'Extrayendo "{request.interest}"')
            result = self._extract(request.interest, request.text)
        except GeminiApiError as exc:
            result = f'ERROR_API: {exc}'
            self.get_logger().error(result)
        self.pub.publish(String(data=result))
        response.result = result
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ExtractServiceGemini()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
