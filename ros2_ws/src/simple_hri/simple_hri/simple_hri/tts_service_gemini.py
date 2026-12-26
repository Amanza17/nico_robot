#!/usr/bin/env python3
"""Gemini TTS over bounded HTTP, compatible with the Speak BT node."""
import base64
import io
import json
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile
import wave

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from simple_hri_interfaces.srv import Speech
from sound_play.libsoundplay import SoundClient


class TTSError(RuntimeError):
    """Safe diagnostic without credentials or API response contents."""


def synthesize(text, key, model, voice, style, timeout):
    if not re.fullmatch(r'[a-zA-Z0-9._-]+', model):
        raise TTSError('Nombre de modelo invalido')
    if '\n' in key or '\r' in key:
        raise TTSError('La clave contiene saltos de linea')
    # Gemini detecta el idioma automaticamente a partir de `text`; `language`
    # se conserva como parametro de configuracion/documentacion del nodo.
    body = {'contents': [{'role': 'user', 'parts': [
        {'text': text, 'speech_metadata': {'style': style}}]}],
        'generationConfig': {'responseModalities': ['AUDIO'],
                             'speechConfig': {'voiceConfig': {'voice': voice}}}}
    with tempfile.TemporaryDirectory(prefix='nico_tts_http_') as directory:
        header_path = Path(directory) / 'headers'
        header_path.write_text('x-goog-api-key: ' + key + '\nContent-Type: application/json\n')
        try:
            response = subprocess.run([
                'curl', '--silent', '--show-error', '--connect-timeout', '5',
                '--max-time', str(timeout), '--header', '@' + str(header_path),
                '--data-binary', '@-', '--write-out', '\n%{http_code}',
                f'https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent'],
                input=json.dumps(body), text=True, capture_output=True, timeout=timeout + 2)
        except subprocess.TimeoutExpired:
            raise TTSError('Timeout esperando audio de Gemini') from None
        except FileNotFoundError:
            raise TTSError('Falta instalar curl') from None
    if response.returncode:
        raise TTSError(f'Error de conexion (curl {response.returncode})')
    payload, _, status = response.stdout.rpartition('\n')
    if status != '200':
        # Keep the status machine-readable for model fallback.
        raise TTSError(f'HTTP_{status}: revisa clave, modelo o cuota')
    try:
        result = json.loads(payload)
        candidate = result['candidates'][0]
        if candidate.get('finishReason', 'STOP') != 'STOP':
            raise TTSError('Generacion de audio incompleta o bloqueada')
        parts = candidate['content']['parts']
        audio_parts = [p['inlineData'] for p in parts if 'inlineData' in p]
        if len(audio_parts) != 1:
            raise TTSError('Se esperaba un unico audio de Gemini')
        data = base64.b64decode(audio_parts[0]['data'], validate=True)
        # 3.8 TTS returns WAV, not raw PCM: validate before handing to sound_play.
        with wave.open(io.BytesIO(data), 'rb') as wav:
            if wav.getnframes() == 0:
                raise TTSError('Audio vacio')
            duration = wav.getnframes() / wav.getframerate()
    except (ValueError, KeyError, IndexError, TypeError, wave.Error, EOFError):
        raise TTSError('Respuesta de audio WAV invalida') from None
    return data, duration


class TTSServiceGemini(Node):
    def __init__(self):
        super().__init__('tts_service_gemini')
        self.key = os.getenv('GEMINI_API_KEY')
        if not self.key:
            raise TTSError('Exporta GEMINI_API_KEY')
        # Parametros modificables al lanzar el nodo:
        #
        #   - model: 'gemini-3.8-flash-tts' da mas calidad; puedes probar
        #     'gemini-3.8-flash-lite-tts' si necesitas menor latencia/coste.
        #   - voice: voces preconstruidas disponibles actualmente:
        #       Zephyr, Puck, Charon, Kore, Fenrir, Leda, Orus, Aoede,
        #       Callirrhoe, Autonoe, Enceladus, Iapetus, Umbriel, Algieba,
        #       Despina, Erinome, Algenib, Rasalgethi, Laomedeia, Achernar,
        #       Alnilam, Schedar, Gacrux, Pulcherrima, Achird,
        #       Zubenelgenubi, Vindemiatrix, Sadachbia, Sadaltager, Sulafat.
        #     Ejemplos de caracter: Kore= firme, Puck= animada, Aoede= ligera,
        #     Achird= amistosa, Sulafat= calida, Charon= informativa.
        #   - language: el modelo detecta automaticamente el idioma del texto.
        #     El codigo no se envia en la peticion TTS, pero sirve para documentar
        #     la configuracion esperada. Admite, por ejemplo, es-ES, en-US, en-GB,
        #     fr-FR, de-DE, it-IT o pt-BR. Para cambiar de idioma, escribe el
        #     texto en ese idioma y ajusta este parametro como referencia.
        #   - style: instrucciones de interpretacion, no texto que deba leer.
        #     Ejemplos: 'voz tranquila y pausada', 'tono alegre y cercano',
        #     'voz firme, clara y profesional', 'susurrado y urgente',
        #     'ritmo lento, adecuado para una persona mayor'.
        #   - volume: volumen de SoundClient entre 0.0 y 1.0.
        #   - play_sound: false genera el WAV pero no lo reproduce.
        #   - api_timeout: segundos maximos de espera de la API.
        #
        # Ejemplo de lanzamiento:
        # ros2 run simple_hri tts_service_gemini --ros-args \
        #   -p voice:=Achird -p style:='voz amable y calmada' \
        #   -p language:=es-ES -p volume:=0.8
        defaults = dict(model='gemini-3.8-flash-tts',
                        fallback_models='gemini-3.8-flash-lite-tts,gemini-3.1-flash-tts,gemini-2.5-flash-preview-tts',
                        voice='Puck', language='es-ES', volume=1.0,
                        style='Voz natural, clara y amable, en espanol de Espana.',
                        api_timeout=45.0, play_sound=True)
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.model = self.get_parameter('model').value
        self.fallback_models = [item.strip() for item in
                                str(self.get_parameter('fallback_models').value).split(',')
                                if item.strip() and item.strip() != self.model]
        self.voice = self.get_parameter('voice').value
        self.language = self.get_parameter('language').value
        self.style = self.get_parameter('style').value
        self.volume = float(self.get_parameter('volume').value)
        self.timeout = float(self.get_parameter('api_timeout').value)
        self.play_sound = self.get_parameter('play_sound').value
        if not math.isfinite(self.volume) or not 0 <= self.volume <= 1:
            raise ValueError('volume debe estar entre 0 y 1')
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('api_timeout debe ser positivo')
        self.sound = SoundClient(self, blocking=False) if self.play_sound else None
        # Retain files until node shutdown: sound_play opens them asynchronously.
        self.audio_directory = tempfile.TemporaryDirectory(prefix='nico_gemini_tts_')
        self.service = self.create_service(Speech, 'tts_service', self.callback)
        self.get_logger().info(f'TTS Gemini listo: {self.model}, voz {self.voice}')

    def callback(self, request, response):
        response.success = False
        text = request.text.strip()
        if not text or len(text) > 5000:
            response.debug = 'El texto debe tener entre 1 y 5000 caracteres'
            return response
        if self.play_sound and self.count_subscribers('/robotsound') == 0:
            response.debug = 'No hay receptor /robotsound; lanza sound_play'
            return response
        try:
            self.get_logger().info('Solicitando audio a Gemini')
            models = [self.model] + self.fallback_models
            last_error = None
            for index, model in enumerate(models):
                try:
                    data, duration = synthesize(
                        text, self.key, model, self.voice, self.style, self.timeout)
                    if index:
                        self.get_logger().warn(
                            f'Fallback TTS activo: {model} (modelo principal sin cuota)')
                    break
                except TTSError as exc:
                    last_error = exc
                    if not str(exc).startswith(('HTTP_429', 'HTTP_503')) or index == len(models) - 1:
                        raise
                    self.get_logger().warn(
                        f'{models[index]} no disponible ({exc}); probando {models[index + 1]}')
            else:
                raise last_error or TTSError('No hay modelos TTS disponibles')
            with tempfile.NamedTemporaryFile(dir=self.audio_directory.name, suffix='.wav', delete=False) as audio:
                audio.write(data)
                path = audio.name
            if self.play_sound:
                self.sound.playWave(path, self.volume)
            response.success = True
            response.debug = f'Generated {path} via Gemini/{model} ({duration:.2f} s)'
            self.get_logger().info(response.debug)
        except Exception as exc:
            response.debug = str(exc) if isinstance(exc, TTSError) else type(exc).__name__
            self.get_logger().error(response.debug)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TTSServiceGemini()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.audio_directory.cleanup()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
