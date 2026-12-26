#!/usr/bin/env python3

# Copyright 2024 Antonio Bono
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#    http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.import openai

import os
import rclpy
import wave
import numpy as np
import sounddevice as sd
import webrtcvad
from rclpy.node import Node
from std_srvs.srv import SetBool
from std_msgs.msg import String
import openai
import time

# Parámetros
SAMPLE_RATE = 16000
FRAME_DURATION = 30
CHANNELS = 1
VAD_SENSITIVITY = 0
SILENCE_DURATION = 1.5

class STTService(Node):
    def __init__(self):
        super().__init__("stt_service_node")

        self.api_key = os.getenv("OPENAI_API_KEY")
        if not self.api_key:
            self.get_logger().error("❌ No se encontró la clave de API de OpenAI. Exporta OPENAI_API_KEY antes de ejecutar.")
            exit(1)

        # Servicio
        self.srv = self.create_service(SetBool, "stt_service", self.stt_callback)
        # Publisher
        self.pub = self.create_publisher(String, "/listened_text", 10)

        self.get_logger().info('✅ STTService con Whisper API inicializado')

        # Inicializar el detector de actividad de voz (VAD)
        self.vad = webrtcvad.Vad()
        self.vad.set_mode(VAD_SENSITIVITY)

    def record_audio_with_vad(self):
        self.get_logger().info('🎙 Esperando detección de voz...')

        audio_buffer = []
        last_voice_time = None

        stream = sd.InputStream(samplerate=SAMPLE_RATE, channels=CHANNELS, dtype=np.int16)
        with stream:
            while True:
                frame, _ = stream.read(int(SAMPLE_RATE * FRAME_DURATION / 1000))
                frame_bytes = frame.tobytes()

                is_speech = self.vad.is_speech(frame_bytes, SAMPLE_RATE)

                if is_speech:
                    if last_voice_time is None:
                        self.get_logger().info('🔊 ¡Detección de voz iniciada! Comenzando grabación...')
                    last_voice_time = time.time()
                    audio_buffer.append(frame)
                elif last_voice_time is not None and time.time() - last_voice_time > SILENCE_DURATION:
                    self.get_logger().info('🛑 Se detectó silencio prolongado. Terminando grabación.')
                    break

        if audio_buffer:
            audio_data = np.concatenate(audio_buffer, axis=0)
            return audio_data
        else:
            return np.array([])



    # GEMINI STT FALLBACK (inactivo): descomentar GEMINI STT METHOD y GEMINI RECOVERY.
    # Requiere google-genai actualizado y GEMINI_API_KEY. OpenAI sigue siendo primario.
    # GEMINI_STT_MODEL es opcional; por defecto gemini-3.5-transcribe.
    # API: https://ai.google.dev/gemini-api/docs/transcribe
    # BEGIN GEMINI STT METHOD
    # def transcribe_with_gemini(self, audio_path):
    #     from google import genai
    #     from google.genai import types
    #
    #     api_key = os.getenv("GEMINI_API_KEY")
    #     if not api_key:
    #         raise RuntimeError("Configura GEMINI_API_KEY")
    #     model = os.getenv("GEMINI_STT_MODEL", "gemini-3.5-transcribe")
    #     with genai.Client(api_key=api_key,
    #                       http_options=types.HttpOptions(timeout=30000)) as client:
    #         uploaded = client.files.upload(
    #             file=audio_path, config=types.UploadFileConfig(mime_type="audio/wav"))
    #         try:
    #             result = client.interactions.create(
    #                 model=model,
    #                 input=[{"type": "audio", "uri": uploaded.uri,
    #                         "mime_type": uploaded.mime_type}],
    #                 generation_config={"transcription_config": {
    #                     "language_codes": ["es-ES"],
    #                     "mode": {"type": "verbatim"},
    #                 }},
    #             )
    #             text = (result.output_text or "").strip()
    #             if not text:
    #                 raise RuntimeError("Gemini STT no devolvio una transcripcion")
    #             return text
    #         finally:
    #             try:
    #                 client.files.delete(name=uploaded.name)
    #             except Exception as cleanup_error:
    #                 self.get_logger().warning(
    #                     f'No se pudo borrar audio remoto: {type(cleanup_error).__name__}')
    # END GEMINI STT METHOD

    def stt_callback(self, sRequest, sResponse):
        if not sRequest.data:
            sResponse.success = False
            sResponse.message = "El servicio debe llamarse con 'True' para iniciar reconocimiento."
            return sResponse

        try:
            audio_data = self.record_audio_with_vad()
            if len(audio_data) == 0:
                self.get_logger().info("⚠️ No se detectó voz.")
                sResponse.success = True
                sResponse.message = "No se detectó voz en la grabación."
                return sResponse

            # Guardar en WAV temporal
            audio_path = "/tmp/audio.wav"
            with wave.open(audio_path, "wb") as wf:
                wf.setnchannels(CHANNELS)
                wf.setsampwidth(2)
                wf.setframerate(SAMPLE_RATE)
                wf.writeframes(audio_data.tobytes())

            self.get_logger().info("🔍 Enviando audio a OpenAI Whisper API")

            with open(audio_path, "rb") as audio_file:
                client = openai.OpenAI(api_key=self.api_key)
                response = client.audio.transcriptions.create(
                    model="whisper-1",
                    file=audio_file,
                    language="es",
                )

            transcribed_text = response.text
            self.get_logger().info(f'📝 Transcripción: {transcribed_text}')

            # Publicar en el topic /listened_text
            msg = String()
            msg.data = transcribed_text
            self.pub.publish(msg)
            self.get_logger().info("📢 Texto publicado en /listened_text")

            # Responder al servicio
            sResponse.success = True
            sResponse.message = transcribed_text

        except Exception as e:
            # GEMINI FALLBACK: reutiliza el WAV solo si falla la API de OpenAI.
            # No reintenta errores de microfono, escritura o publicacion ROS.
            # BEGIN GEMINI RECOVERY
            # if isinstance(e, openai.APIError):
            #     self.get_logger().warning("OpenAI fallo; intentando Gemini")
            #     try:
            #         transcribed_text = self.transcribe_with_gemini(audio_path)
            #         msg = String()
            #         msg.data = transcribed_text
            #         self.pub.publish(msg)
            #         self.get_logger().info(f'Transcripcion Gemini: {transcribed_text}')
            #         sResponse.success = True
            #         sResponse.message = transcribed_text
            #         return sResponse
            #     except Exception as gemini_error:
            #         self.get_logger().error(
            #             f'Fallback Gemini fallo: {type(gemini_error).__name__}')
            # END GEMINI RECOVERY
            self.get_logger().error(f'❌ Error en el reconocimiento de voz: {e}')
            sResponse.success = False
            sResponse.message = str(e)

        return sResponse

def main():
    rclpy.init()
    stt_service = STTService()
    rclpy.spin(stt_service)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
