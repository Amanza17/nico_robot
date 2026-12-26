#!/usr/bin/env python3

import os
import tempfile
import time
import wave

import rclpy
from rclpy.node import Node
from simple_hri_interfaces.srv import Speech
from sound_play.libsoundplay import SoundClient


class PiperTTSService(Node):
    """Expose Piper through the same Speech service used by the BT Speak node."""

    def __init__(self):
        super().__init__("tts_service_piper")

        self.declare_parameter("model_path", "")
        self.declare_parameter("play_sound", True)
        self.declare_parameter("volume", 1.0)
        self.declare_parameter("length_scale", 1.0)

        self.model_path = str(self.get_parameter("model_path").value)
        self.play_sound = bool(self.get_parameter("play_sound").value)
        self.volume = float(self.get_parameter("volume").value)
        self.length_scale = float(self.get_parameter("length_scale").value)

        if not self.model_path:
            self.get_logger().warn(
                "No se ha configurado model_path. Usa un modelo Piper .onnx."
            )
        elif not os.path.isfile(self.model_path):
            self.get_logger().warn(f"Modelo Piper no encontrado: {self.model_path}")

        self.voice, self.turn, self.busy_until = None, 0, 0.0
        self.folder = tempfile.TemporaryDirectory(prefix="nico_piper_")
        if os.path.isfile(self.model_path):
            self._synthesize("Hola.")  # ready for the first sentence
        self.sound_client = SoundClient(self, blocking=False)
        self.service = self.create_service(Speech, "/tts_service", self._callback)
        self.get_logger().info(
            f"Piper TTS listo. Modelo: {self.model_path or '<no configurado>'}"
        )

    def _callback(self, request, response):
        text = request.text.strip()
        if not text:
            response.success = False
            response.debug = "Texto vacio"
            return response

        if not self.model_path or not os.path.isfile(self.model_path):
            response.success = False
            response.debug = "model_path no apunta a un modelo Piper .onnx valido"
            self.get_logger().error(response.debug)
            return response

        self.get_logger().info(f"Piper TTS: '{text}'")
        try:
            output_path, seconds = self._synthesize(text)
            if self.play_sound:
                # One sentence at a time: two voices at once cannot be understood.
                time.sleep(max(0.0, min(8.0, self.busy_until-time.monotonic())))
                self.sound_client.playWave(output_path, self.volume)
                self.busy_until = time.monotonic()+seconds
            response.success = True
            response.debug = f"Audio Piper generado: {output_path}"
        except Exception as exc:
            response.success = False
            response.debug = str(exc)
            self.get_logger().error(f"Piper TTS fallo: {exc}")
        return response

    def _synthesize(self, text):
        """WAV file and its seconds. The voice is loaded once: doing it for every sentence took up to 20 s."""
        if self.voice is None:
            from piper import PiperVoice
            self.voice = PiperVoice.load(self.model_path)
        try:
            from piper import SynthesisConfig
            chunks = self.voice.synthesize(text, SynthesisConfig(length_scale=max(0.1, self.length_scale)))
        except ImportError:
            chunks = self.voice.synthesize(text)
        self.turn = (self.turn+1) % 6  # few files, used again and again
        path = os.path.join(self.folder.name, f"{self.turn}.wav")
        with wave.open(path, "wb") as wav:
            wav.setnchannels(1)
            wav.setsampwidth(2)
            wav.setframerate(self.voice.config.sample_rate)
            for chunk in chunks:
                wav.writeframes(chunk.audio_int16_bytes)
            seconds = wav.getnframes()/wav.getframerate()
        if seconds == 0:
            raise RuntimeError("Piper no genero audio")
        return path, seconds


def main(args=None):
    rclpy.init(args=args)
    node = PiperTTSService()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
