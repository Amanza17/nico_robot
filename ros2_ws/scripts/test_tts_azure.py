#!/usr/bin/env python3
"""Quick Azure Speech TTS test for Spanish voices."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description="Genera un WAV con Azure Speech TTS")
    parser.add_argument(
        "--text",
        default="Hola, soy Nico. Te ayudaré a orientarte y a llegar a tu destino.",
    )
    parser.add_argument("--voice", default=os.environ.get("AZURE_SPEECH_VOICE", "es-ES-AlvaroNeural"))
    parser.add_argument("--output", type=Path, default=Path("/tmp/nico_azure.wav"))
    args = parser.parse_args()

    key = os.environ.get("AZURE_SPEECH_KEY")
    region = os.environ.get("AZURE_SPEECH_REGION")
    if not key or not region:
        print("Define AZURE_SPEECH_KEY y AZURE_SPEECH_REGION.", file=sys.stderr)
        return 1

    try:
        import azure.cognitiveservices.speech as speechsdk
    except ImportError:
        print(
            "Falta el SDK. Instala: python3 -m pip install azure-cognitiveservices-speech",
            file=sys.stderr,
        )
        return 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    speech_config = speechsdk.SpeechConfig(subscription=key, region=region)
    speech_config.speech_synthesis_voice_name = args.voice
    audio_config = speechsdk.audio.AudioOutputConfig(filename=str(args.output))
    synthesizer = speechsdk.SpeechSynthesizer(
        speech_config=speech_config,
        audio_config=audio_config,
    )

    result = synthesizer.speak_text_async(args.text).get()
    if result.reason != speechsdk.ResultReason.SynthesizingAudioCompleted:
        details = getattr(result, "cancellation_details", None)
        reason = getattr(details, "reason", "desconocido")
        error = getattr(details, "error_details", "sin detalles")
        print(f"Azure TTS fallo: {reason}: {error}", file=sys.stderr)
        return 1

    print(f"WAV generado: {args.output}")
    print(f"Voz: {args.voice}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
