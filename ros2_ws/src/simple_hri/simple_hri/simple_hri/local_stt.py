"""Speech to text on this computer, for when Gemini has no quota left (free tier: 25 requests a day).

It uses faster-whisper on the CPU because the Python of ROS has no torch. NICO_LOCAL_STT_DIR holds
python/ (tokenizers and huggingface_hub, installed with pip --target) and faster-whisper-<model>/.
"""
import os
from pathlib import Path
import sys
import wave

import numpy as np

FOLDER = Path(os.getenv('NICO_LOCAL_STT_DIR',
                        Path(os.getenv('NICO_ROOT', Path.home()/'nico_robot'))/'models/stt_local'))
HOTWORDS = 'Nico, pseudo guiado, modo guiado'  # words it does not expect
_models = {}


def load(name='small', threads=4):
    """Load the model once; it takes a few seconds and later calls reuse it."""
    if name not in _models:
        folder = FOLDER/f'faster-whisper-{name}'
        if not (folder/'model.bin').is_file():
            raise FileNotFoundError(f'Falta el modelo local en {folder}')
        extra = str(FOLDER/'python')
        if extra not in sys.path:
            sys.path.append(extra)  # last: what is already installed goes first
        from faster_whisper import WhisperModel
        _models[name] = WhisperModel(str(folder), device='cpu', compute_type='int8', cpu_threads=threads)
    return _models[name]


def read_wav(path):
    """16 kHz mono, 16 bits, as the service records it. faster-whisper cannot open files with av >= 19."""
    with wave.open(path, 'rb') as wav:
        if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (16000, 1, 2):
            raise ValueError('El audio debe ser WAV mono de 16 kHz y 16 bits')
        return np.frombuffer(wav.readframes(wav.getnframes()), np.int16).astype(np.float32)/32768


def transcribe(path, name='small', language='es'):
    segments, _ = load(name).transcribe(read_wav(path), language=language, beam_size=5,
                                        condition_on_previous_text=False, hotwords=HOTWORDS,
                                        vad_filter=True)  # it makes up sentences from noise
    return ' '.join(segment.text.strip() for segment in segments).strip()
