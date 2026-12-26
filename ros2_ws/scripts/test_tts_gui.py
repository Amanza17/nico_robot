#!/usr/bin/env python3
"""Small GUI to compare local Spanish TTS engines.

The engines are imported only when selected. This keeps the GUI usable even if
only one of the four backends is installed.
"""

from __future__ import annotations

import os
import queue
import shutil
import subprocess
import tempfile
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk


MODELS = ("F5-Spanish", "Chatterbox", "XTTS-v2", "Piper")


class TTSGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Prueba TTS local en español")
        self.root.geometry("760x570")
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self.output_dir = Path.home() / ".ros" / "tts_tests"
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.model = tk.StringVar(value=MODELS[0])
        default_reference = Path(__file__).resolve().parents[1] / "models" / "nico_reference.wav"
        self.reference = tk.StringVar(
            value=str(default_reference) if default_reference.is_file() else ""
        )
        self.piper_model = tk.StringVar(value=os.environ.get("PIPER_MODEL", ""))
        self.f5_checkpoint = tk.StringVar(value=os.environ.get("F5_CHECKPOINT", ""))
        self.f5_vocab = tk.StringVar(value=os.environ.get("F5_VOCAB", ""))
        self.status = tk.StringVar(value="Listo")

        self._build_ui()
        self.root.after(100, self._poll_events)

    def _build_ui(self) -> None:
        root = self.root
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        controls = ttk.Frame(root, padding=12)
        controls.grid(row=0, column=0, sticky="ew")
        controls.columnconfigure(1, weight=1)

        ttk.Label(controls, text="Modelo:").grid(row=0, column=0, sticky="w", padx=(0, 8))
        combo = ttk.Combobox(controls, textvariable=self.model, values=MODELS,
                             state="readonly", width=22)
        combo.grid(row=0, column=1, sticky="w")
        combo.bind("<<ComboboxSelected>>", lambda _event: self._update_help())

        ttk.Label(controls, text="Audio de referencia (.wav, opcional):").grid(
            row=1, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(controls, textvariable=self.reference).grid(
            row=1, column=1, sticky="ew", pady=(10, 0))
        ttk.Button(controls, text="Examinar", command=self._choose_reference).grid(
            row=1, column=2, padx=(8, 0), pady=(10, 0))

        ttk.Label(controls, text="Modelo Piper (.onnx):").grid(
            row=2, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(controls, textvariable=self.piper_model).grid(
            row=2, column=1, sticky="ew", pady=(10, 0))
        ttk.Button(controls, text="Examinar", command=self._choose_piper).grid(
            row=2, column=2, padx=(8, 0), pady=(10, 0))

        ttk.Label(controls, text="Checkpoint F5 (.safetensors, opcional):").grid(
            row=3, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(controls, textvariable=self.f5_checkpoint).grid(
            row=3, column=1, sticky="ew", pady=(10, 0))
        ttk.Button(controls, text="Examinar", command=self._choose_f5).grid(
            row=3, column=2, padx=(8, 0), pady=(10, 0))

        ttk.Label(controls, text="Vocabulario F5 (.txt, opcional):").grid(
            row=4, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(controls, textvariable=self.f5_vocab).grid(
            row=4, column=1, sticky="ew", pady=(10, 0))

        text_frame = ttk.Frame(root, padding=(12, 0, 12, 0))
        text_frame.grid(row=1, column=0, sticky="nsew")
        text_frame.columnconfigure(0, weight=1)
        text_frame.rowconfigure(1, weight=1)
        ttk.Label(text_frame, text="Texto:").grid(row=0, column=0, sticky="w")
        self.text = tk.Text(text_frame, height=7, wrap="word")
        self.text.grid(row=1, column=0, sticky="nsew", pady=(5, 0))
        self.text.insert("1.0", "Hola, soy Nico. Te voy a acompañar hasta la cocina.")

        actions = ttk.Frame(root, padding=12)
        actions.grid(row=2, column=0, sticky="ew")
        self.generate_button = ttk.Button(actions, text="Generar y reproducir", command=self._generate)
        self.generate_button.pack(side="left")
        ttk.Button(actions, text="Abrir carpeta", command=self._open_output_dir).pack(
            side="left", padx=(8, 0))
        ttk.Label(actions, textvariable=self.status).pack(side="left", padx=(15, 0))

        self.help = ttk.Label(root, padding=(12, 0, 12, 12), wraplength=720,
                              foreground="#555")
        self.help.grid(row=3, column=0, sticky="w")
        self._update_help()

    def _update_help(self) -> None:
        help_text = {
            "F5-Spanish": "F5 necesita una referencia de voz. Se intenta usar f5_tts.api; "
                          "para un checkpoint español configurado, define F5_CHECKPOINT y F5_VOCAB.",
            "Chatterbox": "Chatterbox Multilingual necesita una referencia .wav para clonar la voz. "
                          "Usa español (es) y requiere bastante memoria.",
            "XTTS-v2": "XTTS-v2 necesita una referencia .wav. La primera ejecución descarga el modelo "
                       "desde Coqui/Hugging Face.",
            "Piper": "Piper es el más ligero. Selecciona un modelo español .onnx; no necesita audio de referencia.",
        }
        self.help.configure(text=help_text[self.model.get()])

    def _choose_reference(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("WAV", "*.wav"), ("Audio", "*.wav *.mp3"), ("Todos", "*")])
        if path:
            self.reference.set(path)

    def _choose_piper(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("Piper model", "*.onnx"), ("Todos", "*")])
        if path:
            self.piper_model.set(path)

    def _choose_f5(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("F5 checkpoint", "*.safetensors *.pt"), ("Todos", "*")])
        if path:
            self.f5_checkpoint.set(path)

    def _generate(self) -> None:
        text = self.text.get("1.0", "end").strip()
        if not text:
            messagebox.showwarning("Texto vacío", "Escribe algo para sintetizar.")
            return
        self.generate_button.configure(state="disabled")
        self.status.set(f"Generando con {self.model.get()}...")
        threading.Thread(target=self._worker, args=(self.model.get(), text), daemon=True).start()

    def _worker(self, model: str, text: str) -> None:
        try:
            output = self.output_dir / f"{model.lower().replace('-', '_')}.wav"
            if model == "F5-Spanish":
                self._f5(text, output)
            elif model == "Chatterbox":
                self._chatterbox(text, output)
            elif model == "XTTS-v2":
                self._xtts(text, output)
            else:
                self._piper(text, output)
            self.events.put(("ok", output))
        except Exception as exc:  # Report backend errors in the GUI.
            self.events.put(("error", f"{type(exc).__name__}: {exc}"))

    def _require_reference(self) -> str:
        path = self.reference.get().strip()
        if not path:
            raise RuntimeError("Este modelo necesita un audio WAV de referencia.")
        if not Path(path).is_file():
            raise RuntimeError(f"No existe el audio de referencia: {path}")
        return path

    def _f5(self, text: str, output: Path) -> None:
        try:
            from f5_tts.api import F5TTS
        except ImportError as exc:
            raise RuntimeError("Falta F5-TTS. Instala el paquete 'f5-tts'.") from exc
        ref = self._require_reference()
        kwargs = {}
        if self.f5_checkpoint.get().strip():
            kwargs["ckpt_file"] = self.f5_checkpoint.get().strip()
        if self.f5_vocab.get().strip():
            kwargs["vocab_file"] = self.f5_vocab.get().strip()
        tts = F5TTS(**kwargs)
        tts.infer(ref_file=ref, ref_text="", gen_text=text, file_wave=str(output))

    def _chatterbox(self, text: str, output: Path) -> None:
        try:
            import torch
            import torchaudio
            from chatterbox.mtl_tts import ChatterboxMultilingualTTS
        except ImportError as exc:
            raise RuntimeError("Faltan Chatterbox, torch o torchaudio.") from exc
        device = "cuda" if torch.cuda.is_available() else "cpu"
        model = ChatterboxMultilingualTTS.from_pretrained(device=device)
        wav = model.generate(text, language_id="es", audio_prompt_path=self._require_reference())
        torchaudio.save(str(output), wav.cpu(), model.sr)

    def _xtts(self, text: str, output: Path) -> None:
        try:
            import torch
            from TTS.api import TTS
        except ImportError as exc:
            raise RuntimeError("Faltan Coqui TTS y/o torch. Instala 'TTS'.") from exc
        device = "cuda" if torch.cuda.is_available() else "cpu"
        tts = TTS("tts_models/multilingual/multi-dataset/xtts_v2").to(device)
        tts.tts_to_file(text=text, speaker_wav=self._require_reference(), language="es",
                        file_path=str(output))

    def _piper(self, text: str, output: Path) -> None:
        model = self.piper_model.get().strip()
        if not model:
            raise RuntimeError("Selecciona el modelo Piper .onnx o define PIPER_MODEL.")
        executable = shutil.which("piper")
        if not executable:
            raise RuntimeError("No encuentro el ejecutable 'piper' en PATH.")
        subprocess.run([executable, "--model", model, "--output_file", str(output)],
                       input=text, text=True, check=True)

    def _poll_events(self) -> None:
        try:
            kind, value = self.events.get_nowait()
        except queue.Empty:
            self.root.after(100, self._poll_events)
            return
        self.generate_button.configure(state="normal")
        if kind == "error":
            self.status.set("Error")
            messagebox.showerror("Error TTS", str(value))
        else:
            path = Path(value)
            self.status.set(f"Guardado en {path}")
            self._play(path)
        self.root.after(100, self._poll_events)

    def _play(self, path: Path) -> None:
        # Prefer ffplay because it handles WAV reliably; fall back to aplay.
        if shutil.which("ffplay"):
            subprocess.Popen(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", str(path)])
        elif shutil.which("aplay"):
            subprocess.Popen(["aplay", "-q", str(path)])

    def _open_output_dir(self) -> None:
        opener = shutil.which("xdg-open")
        if opener:
            subprocess.Popen([opener, str(self.output_dir)])


def main() -> None:
    root = tk.Tk()
    TTSGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
