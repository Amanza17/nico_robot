#!/usr/bin/env python3
"""Generate a WAV voice reference with Gemini TTS.

The Gemini response is usually raw PCM. This script wraps it in a standard
mono 24 kHz WAV, which can be used as reference audio by F5-TTS, XTTS-v2 or
Chatterbox.
"""

from __future__ import annotations

import argparse
import os
import sys
import wave
from pathlib import Path


DEFAULT_TEXT = (
    "Hola, soy Nico, tu asistente robótico. Puedo ayudarte a orientarte, "
    "describirte lo que hay a tu alrededor y acompañarte hasta un destino."
)


def generate(text: str, output: Path, model: str, voice: str, sample_rate: int) -> None:
    try:
        from google import genai
        from google.genai import types
    except ImportError as exc:
        raise RuntimeError(
            "Falta el SDK de Gemini. Instálalo con: python3 -m pip install google-genai"
        ) from exc

    api_key = os.environ.get("GEMINI_API_KEY") or os.environ.get("GOOGLE_API_KEY")
    if not api_key:
        raise RuntimeError("Define GEMINI_API_KEY antes de ejecutar el script.")

    client = genai.Client(api_key=api_key)
    response = client.models.generate_content(
        model=model,
        contents=text,
        config=types.GenerateContentConfig(
            response_modalities=["AUDIO"],
            speech_config=types.SpeechConfig(
                voice_config=types.VoiceConfig(
                    prebuilt_voice_config=types.PrebuiltVoiceConfig(voice_name=voice)
                )
            ),
        ),
    )

    audio_bytes = None
    mime_type = ""
    for candidate in response.candidates or []:
        content = candidate.content
        for part in content.parts or []:
            if getattr(part, "inline_data", None) is not None:
                audio_bytes = part.inline_data.data
                mime_type = part.inline_data.mime_type or ""
                break
        if audio_bytes is not None:
            break

    if not audio_bytes:
        raise RuntimeError("Gemini no devolvió datos de audio. Respuesta: " + str(response))

    output.parent.mkdir(parents=True, exist_ok=True)
    # Some models/providers may already return a complete WAV.
    if audio_bytes[:4] == b"RIFF":
        output.write_bytes(audio_bytes)
    else:
        # Gemini TTS normally returns signed 16-bit little-endian PCM.
        with wave.open(str(output), "wb") as wav_file:
            wav_file.setnchannels(1)
            wav_file.setsampwidth(2)
            wav_file.setframerate(sample_rate)
            wav_file.writeframes(audio_bytes)

    print(f"WAV generado: {output}")
    print(f"Modelo: {model} | Voz: {voice} | MIME recibido: {mime_type or 'PCM'}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Genera un WAV de referencia con Gemini TTS")
    parser.add_argument("--text", default=DEFAULT_TEXT, help="Texto que debe pronunciar Gemini")
    parser.add_argument("--output", default="/tmp/nico_gemini_reference.wav", type=Path)
    parser.add_argument(
        "--model",
        default=os.environ.get("GEMINI_TTS_MODEL", "gemini-2.5-flash-preview-tts"),
        help="Modelo TTS; también se puede definir GEMINI_TTS_MODEL",
    )
    parser.add_argument("--voice", default=os.environ.get("GEMINI_TTS_VOICE", "Kore"))
    parser.add_argument("--sample-rate", default=24000, type=int)
    args = parser.parse_args()

    try:
        generate(args.text, args.output, args.model, args.voice, args.sample_rate)
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
