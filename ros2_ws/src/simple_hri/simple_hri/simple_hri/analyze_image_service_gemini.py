#!/usr/bin/env python3
"""Gemini image analysis service with model fallbacks."""
import base64
import io
import os
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from PIL import Image as PILImage
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String
from simple_hri_interfaces.srv import AnalyzeImage

from simple_hri.gemini_generate import GeminiApiError, generate_content, retryable_status


class AnalyzeImageServiceGemini(Node):
    def __init__(self):
        super().__init__('analyze_image_service_gemini_node')
        self.declare_parameter('prompt_file', 'visial_basic_prompt_es.txt')
        self.declare_parameter('model', 'gemini-3.8-flash')
        self.declare_parameter(
            'fallback_models', 'gemini-3.7-flash,gemini-3.5-flash,gemini-2.5-flash')
        self.declare_parameter('image_topic', '/rgbd_camera/image')
        self.declare_parameter('api_timeout', 45.0)
        self.declare_parameter('max_output_tokens', 250)

        self.api_key = os.getenv('GEMINI_API_KEY')
        self.model = str(self.get_parameter('model').value)
        self.models = [self.model] + [m.strip() for m in str(
            self.get_parameter('fallback_models').value).split(',')
            if m.strip() and m.strip() != self.model]
        self.image_topic = str(self.get_parameter('image_topic').value)
        self.timeout = float(self.get_parameter('api_timeout').value)
        self.max_output_tokens = int(self.get_parameter('max_output_tokens').value)
        self.system_prompt = self._load_prompt(str(self.get_parameter('prompt_file').value))
        self.last_image = None

        self.image_sub = self.create_subscription(
            RosImage, self.image_topic, self._image_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(String, '/analyzed_image_text', 10)
        self.srv = self.create_service(
            AnalyzeImage, 'analyze_image_service', self.callback)
        self.get_logger().info(
            f'Analyze Image Gemini listo: {" -> ".join(self.models)}; imagenes: {self.image_topic}')

    def _load_prompt(self, prompt_file):
        path = Path(prompt_file)
        if not path.is_absolute():
            path = Path(get_package_share_directory('simple_hri')) / 'params' / prompt_file
        try:
            return path.read_text(encoding='utf-8')
        except OSError:
            self.get_logger().warning(f'No se encontro {path}; usando prompt visual por defecto')
            return ('Analiza esta imagen para una persona ciega. Describe brevemente lo que hay '
                    'delante, obstaculos y si parece seguro avanzar. Responde en espanol.')

    def _image_callback(self, message):
        self.last_image = message

    def _image_part(self, message):
        encoding = message.encoding.lower()
        if encoding not in ('rgb8', 'bgr8', 'mono8', '8uc1', 'rgba8', 'bgra8'):
            raise ValueError(f'Encoding no soportado: {message.encoding}')
        raw = bytes(message.data)
        rows = []
        channels = 1 if encoding in ('mono8', '8uc1') else (4 if 'a8' in encoding else 3)
        for y in range(message.height):
            row = bytearray(raw[y * message.step:y * message.step + message.width * channels])
            if encoding in ('bgr8', 'bgra8'):
                stride = 3 if encoding == 'bgr8' else 4
                for i in range(0, len(row), stride):
                    row[i], row[i + 2] = row[i + 2], row[i]
            rows.append(bytes(row))
        if channels == 1:
            image = PILImage.frombytes('L', (message.width, message.height), b''.join(rows)).convert('RGB')
        elif channels == 4:
            image = PILImage.frombytes('RGBA', (message.width, message.height), b''.join(rows)).convert('RGB')
        else:
            image = PILImage.frombytes('RGB', (message.width, message.height), b''.join(rows))
        buffer = io.BytesIO()
        image.save(buffer, format='JPEG', quality=85)
        return {'inline_data': {
            'mime_type': 'image/jpeg',
            'data': base64.b64encode(buffer.getvalue()).decode('ascii')}}

    def _analyze(self, prompt):
        if self.last_image is None:
            return 'ERROR_NO_IMAGE'
        image_part = self._image_part(self.last_image)
        text = prompt.strip() or self.system_prompt
        parts = [{'text': text}, image_part]
        last_error = None
        for index, model in enumerate(self.models):
            try:
                result = generate_content(
                    self.api_key, model, self.system_prompt, parts,
                    max_output_tokens=self.max_output_tokens,
                    temperature=0.1, timeout=self.timeout)
                if index:
                    self.get_logger().warning(f'Fallback Vision Gemini activo: {model}')
                return result
            except GeminiApiError as exc:
                last_error = exc
                if not retryable_status(exc.status) or index == len(self.models) - 1:
                    raise
                self.get_logger().warning(
                    f'{model} no disponible ({exc}); probando {self.models[index + 1]}')
        raise last_error or GeminiApiError(0, 'No hay modelos Vision Gemini disponibles')

    def callback(self, request, response):
        try:
            result = self._analyze(request.prompt)
        except GeminiApiError as exc:
            result = f'ERROR_API: {exc}'
            self.get_logger().error(result)
        except (ValueError, OSError) as exc:
            result = f'ERROR_IMAGE: {exc}'
            self.get_logger().error(result)
        self.get_logger().info(f'Resultado analisis imagen: {result}')
        self.pub.publish(String(data=result))
        response.result = result
        return response


def main(args=None):
    rclpy.init(args=args)
    node = AnalyzeImageServiceGemini()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
