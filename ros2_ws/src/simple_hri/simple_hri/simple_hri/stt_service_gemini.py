#!/usr/bin/env python3
"""Standalone Gemini STT service; same ROS interface as stt_service."""
import os
import base64
import json
import subprocess
import tempfile
import time
import wave

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
import sounddevice as sd
from std_msgs.msg import String
from std_srvs.srv import SetBool
import webrtcvad

from simple_hri import local_stt


class GeminiRequestError(RuntimeError):
    """Sanitized error safe to publish through ROS."""


def transcribe_http(path, api_key, model, language, timeout=30.0):
    if '\n' in api_key or '\r' in api_key:
        raise GeminiRequestError('GEMINI_API_KEY contiene un salto de linea')
    with open(path, 'rb') as audio:
        data = audio.read(14 * 1024 * 1024 + 1)
    if len(data) > 14 * 1024 * 1024:
        raise GeminiRequestError('Audio demasiado grande para envio inline')
    body = {'model': model, 'input': [{'type': 'audio', 'mime_type': 'audio/wav',
            'data': base64.b64encode(data).decode('ascii')}],
            'generation_config': {'transcription_config': {
                'language_codes': [language], 'mode': {'type': 'verbatim'}}}}
    # Keep credentials out of process arguments; TemporaryDirectory is private (0700).
    with tempfile.TemporaryDirectory(prefix='nico_gemini_http_') as directory:
        headers = os.path.join(directory, 'headers')
        with open(headers, 'w') as stream:
            stream.write('x-goog-api-key: ' + api_key + '\nContent-Type: application/json\n')
        try:
            response = subprocess.run([
                'curl', '--silent', '--show-error', '--connect-timeout', '5',
                '--max-time', str(timeout), '--header', '@' + headers,
                '--data-binary', '@-', '--write-out', '\n%{http_code}',
                'https://generativelanguage.googleapis.com/v1beta/interactions'],
                input=json.dumps(body), capture_output=True, text=True, timeout=timeout + 2)
        except subprocess.TimeoutExpired:
            raise GeminiRequestError('Timeout esperando Gemini') from None
        except FileNotFoundError:
            raise GeminiRequestError('Falta instalar curl') from None
    if response.returncode:
        raise GeminiRequestError(f'Fallo de conexion con Gemini (curl {response.returncode})')
    payload, _, status = response.stdout.rpartition('\n')
    if status != '200':
        # Preserve the status for the optional local fallback.
        raise GeminiRequestError(f'HTTP_{status}: revisa clave, modelo o cuota')
    try:
        result = json.loads(payload)
        if result.get('status') != 'completed':
            raise GeminiRequestError('Gemini no completo la transcripcion')
        # Interactions REST returns text inside model_output steps, not output_text.
        text = ' '.join(part['text'] for step in result.get('steps', [])
                        if step.get('type') == 'model_output'
                        for part in step.get('content', [])
                        if part.get('type') == 'text').strip()
    except (ValueError, TypeError, KeyError, AttributeError):
        raise GeminiRequestError('Respuesta Gemini invalida') from None
    if not text:
        raise GeminiRequestError('Gemini no devolvio texto')
    return text


class STTServiceGemini(Node):
    def __init__(self):
        super().__init__('stt_service_gemini')
        key = os.getenv('GEMINI_API_KEY')
        if not key:
            raise RuntimeError('Exporta GEMINI_API_KEY antes de lanzar el servicio')
        self.declare_parameter('model', os.getenv('GEMINI_STT_MODEL', 'gemini-3.5-transcribe'))
        self.declare_parameter('fallback_to_local', True)
        self.declare_parameter('local_model', 'small')
        self.declare_parameter('language', 'es-ES')
        self.model = self.get_parameter('model').value
        self.fallback_to_local = bool(self.get_parameter('fallback_to_local').value)
        self.local_model = str(self.get_parameter('local_model').value)
        self.language = self.get_parameter('language').value
        self.api_key = key
        self.declare_parameter('api_timeout', 30.0)
        self.api_timeout = float(self.get_parameter('api_timeout').value)
        if not np.isfinite(self.api_timeout) or self.api_timeout <= 0:
            raise ValueError('api_timeout debe ser positivo y finito')
        self.declare_parameter('vad_mode', 2)
        self.declare_parameter('min_rms', 500.0)
        self.declare_parameter('silence_duration', 1.0)
        self.declare_parameter('max_recording_duration', 15.0)
        self.min_rms = float(self.get_parameter('min_rms').value)
        self.silence_duration = float(self.get_parameter('silence_duration').value)
        self.max_recording_duration = float(self.get_parameter('max_recording_duration').value)
        if not np.isfinite(self.min_rms) or not 0 <= self.min_rms < 32768:
            raise ValueError('min_rms debe estar entre 0 y 32768 (excluido)')
        if any(not np.isfinite(v) or v <= 0 for v in
               (self.silence_duration, self.max_recording_duration)):
            raise ValueError('Los tiempos de grabacion deben ser positivos')
        self.vad = webrtcvad.Vad(self.get_parameter('vad_mode').value)
        self.pub = self.create_publisher(String, '/listened_text', 10)
        self.srv = self.create_service(SetBool, 'stt_service', self.stt_callback)
        self.get_logger().info(f'STT Gemini listo: {self.model}, idioma {self.language}')

    def record_audio(self):
        self.get_logger().info('Escuchando; habla ahora')
        start = time.monotonic()
        last_voice = None
        chunks = []
        reason = 'duracion maxima'
        with sd.InputStream(samplerate=16000, channels=1, dtype='int16') as stream:
            while rclpy.ok() and time.monotonic() - start < self.max_recording_duration:
                frame, overflow = stream.read(480)
                if overflow:
                    raise RuntimeError('Desbordamiento del microfono durante la grabacion')
                now = time.monotonic()
                # Compute energy in float to avoid int16 multiplication overflow.
                rms = float(np.sqrt(np.mean(frame.astype(np.float32) ** 2)))
                voiced = self.vad.is_speech(frame.tobytes(), 16000) and rms >= self.min_rms
                if voiced:
                    if last_voice is None:
                        self.get_logger().info('Voz detectada; grabando')
                    last_voice = now
                if last_voice is not None:
                    # Preserve pauses between words, unlike retaining only voiced frames.
                    chunks.append(frame.copy())
                    if now - last_voice >= self.silence_duration:
                        reason = 'silencio'
                        break
                elif now - start >= 10.0:
                    reason = 'sin voz'
                    break
        if not rclpy.ok():
            raise RuntimeError('Grabacion interrumpida')
        self.get_logger().info(f'Grabacion terminada: {reason}')
        return np.concatenate(chunks) if chunks else np.empty((0, 1), dtype=np.int16)

    def transcribe(self, path):
        self.get_logger().info('Enviando grabacion a Gemini; esperando transcripcion')
        try:
            return transcribe_http(path, self.api_key, self.model, self.language, self.api_timeout)
        except GeminiRequestError as exc:
            if not self.fallback_to_local or not str(exc).startswith(('HTTP_429', 'HTTP_503')):
                raise
            self.get_logger().warn(
                f'Gemini STT sin cuota ({exc}); usando Whisper local {self.local_model}')
            try:
                text = local_stt.transcribe(path, self.local_model, self.language.split('-')[0])
                if not text:
                    raise GeminiRequestError('Whisper local no devolvio texto')
                return text
            except GeminiRequestError:
                raise
            except Exception as local_exc:
                raise GeminiRequestError(
                    f'Gemini sin cuota y Whisper local fallo: {type(local_exc).__name__}: {local_exc}') from None

    def stt_callback(self, request, response):
        response.success = False
        if not request.data:
            response.message = 'Usa data: true para iniciar el reconocimiento'
            return response
        try:
            data = self.record_audio()
            if not len(data):
                response.message = 'No se detecto voz'
                return response
            with tempfile.TemporaryDirectory(prefix='nico_stt_') as directory:
                path = os.path.join(directory, 'audio.wav')
                with wave.open(path, 'wb') as wav:
                    wav.setnchannels(1)
                    wav.setsampwidth(2)
                    wav.setframerate(16000)
                    wav.writeframes(data.tobytes())
                text = self.transcribe(path)
            self.pub.publish(String(data=text))
            response.success = True
            response.message = text
            self.get_logger().info(f'Transcripcion: {text}')
        except Exception as exc:
            # Avoid exposing API keys or request URLs in ROS responses/logs.
            detail = str(exc) if isinstance(exc, GeminiRequestError) else type(exc).__name__
            response.message = f'Error STT Gemini: {detail}'
            self.get_logger().error(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = STTServiceGemini()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
