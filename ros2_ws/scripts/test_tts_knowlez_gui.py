#!/usr/bin/env python3
"""GUI test client for the Knowlez TTS API."""

from __future__ import annotations

import json
import os
import queue
import shutil
import subprocess
import threading
import tkinter as tk
import urllib.error
import urllib.request
from pathlib import Path
from tkinter import filedialog, messagebox, ttk


DEFAULT_ENDPOINT = "https://api-tts.knowlez.com/v1/tts/synthesise"


class KnowlezTTSGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Knowlez TTS - Nico")
        self.root.geometry("760x570")
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self.output = Path("/tmp/nico_knowlez.mp3")

        self.key = tk.StringVar(value=os.environ.get("KNOWLEZ_API_KEY", ""))
        self.endpoint = tk.StringVar(value=DEFAULT_ENDPOINT)
        self.voice = tk.StringVar(value=os.environ.get("KNOWLEZ_TTS_VOICE", "af_bella"))
        self.audio_format = tk.StringVar(value="mp3")
        self.speed = tk.DoubleVar(value=1.0)
        self.status = tk.StringVar(value="Listo")
        self._build_ui()
        self.root.after(100, self._poll)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)

        fields = ttk.Frame(self.root, padding=12)
        fields.grid(row=0, column=0, sticky="ew")
        fields.columnconfigure(1, weight=1)

        ttk.Label(fields, text="API key:").grid(row=0, column=0, sticky="w", padx=(0, 8))
        ttk.Entry(fields, textvariable=self.key, show="*").grid(row=0, column=1, sticky="ew")

        ttk.Label(fields, text="Endpoint:").grid(row=1, column=0, sticky="w", pady=(9, 0))
        ttk.Entry(fields, textvariable=self.endpoint).grid(row=1, column=1, sticky="ew", pady=(9, 0))

        ttk.Label(fields, text="Voz:").grid(row=2, column=0, sticky="w", pady=(9, 0))
        ttk.Entry(fields, textvariable=self.voice).grid(row=2, column=1, sticky="ew", pady=(9, 0))

        ttk.Label(fields, text="Formato:").grid(row=3, column=0, sticky="w", pady=(9, 0))
        ttk.Combobox(fields, textvariable=self.audio_format, values=("mp3", "pcm"),
                     state="readonly", width=10).grid(row=3, column=1, sticky="w", pady=(9, 0))

        ttk.Label(fields, text="Velocidad:").grid(row=4, column=0, sticky="w", pady=(9, 0))
        ttk.Spinbox(fields, from_=0.5, to=2.0, increment=0.05, textvariable=self.speed,
                    width=8).grid(row=4, column=1, sticky="w", pady=(9, 0))

        text_frame = ttk.Frame(self.root, padding=(12, 0, 12, 0))
        text_frame.grid(row=1, column=0, sticky="nsew")
        text_frame.columnconfigure(0, weight=1)
        text_frame.rowconfigure(1, weight=1)
        ttk.Label(text_frame, text="Texto (máximo 4000 caracteres):").grid(row=0, column=0, sticky="w")
        self.text = tk.Text(text_frame, wrap="word", height=8)
        self.text.grid(row=1, column=0, sticky="nsew", pady=(5, 0))
        self.text.insert("1.0", "Hola, soy Nico. Te ayudaré a llegar hasta tu destino.")

        actions = ttk.Frame(self.root, padding=12)
        actions.grid(row=2, column=0, sticky="ew")
        self.button = ttk.Button(actions, text="Generar y reproducir", command=self._generate)
        self.button.pack(side="left")
        ttk.Button(actions, text="Guardar como...", command=self._choose_output).pack(
            side="left", padx=(8, 0))
        ttk.Label(actions, textvariable=self.status).pack(side="left", padx=(14, 0))

        ttk.Label(
            self.root,
            text="La clave solo se mantiene en memoria. La API usa x-api-key y devuelve audio directamente.",
            padding=(12, 0, 12, 12),
            foreground="#555",
        ).grid(row=3, column=0, sticky="w")

    def _choose_output(self) -> None:
        extension = ".wav" if self.audio_format.get() == "pcm" else ".mp3"
        path = filedialog.asksaveasfilename(
            title="Guardar audio",
            defaultextension=extension,
            initialfile="nico_knowlez" + extension,
            filetypes=[("Audio", "*.mp3 *.wav"), ("Todos", "*")],
        )
        if path:
            self.output = Path(path)
            self.status.set(f"Salida: {self.output}")

    def _generate(self) -> None:
        text = self.text.get("1.0", "end").strip()
        if not self.key.get().strip():
            messagebox.showwarning("API key", "Introduce la API key de Knowlez.")
            return
        if not text:
            messagebox.showwarning("Texto vacío", "Introduce el texto que debe pronunciar.")
            return
        if len(text) > 4000:
            messagebox.showwarning("Texto demasiado largo", "La API admite como máximo 4000 caracteres.")
            return
        self.output = self.output.with_suffix(".wav" if self.audio_format.get() == "pcm" else ".mp3")
        self.button.configure(state="disabled")
        self.status.set("Generando audio...")
        args = (self.key.get().strip(), self.endpoint.get().strip(), self.voice.get().strip(),
                self.audio_format.get(), float(self.speed.get()), text)
        threading.Thread(target=self._worker, args=args, daemon=True).start()

    def _worker(self, key: str, endpoint: str, voice: str, audio_format: str,
                speed: float, text: str) -> None:
        try:
            payload = json.dumps({
                "text": text,
                "voice": voice,
                "format": audio_format,
                "speed": speed,
                "return": "audio",
            }).encode("utf-8")
            request = urllib.request.Request(
                endpoint,
                data=payload,
                headers={
                    "x-api-key": key,
                    "Content-Type": "application/json",
                    "Accept": "audio/*",
                    "User-Agent": "Nico-TTS-Test/1.0",
                },
                method="POST",
            )
            with urllib.request.urlopen(request, timeout=90) as response:
                audio = response.read()
            self.output.parent.mkdir(parents=True, exist_ok=True)
            self.output.write_bytes(audio)
            self.events.put(("ok", self.output))
        except urllib.error.HTTPError as exc:
            body = exc.read().decode("utf-8", errors="replace")
            self.events.put(("error", f"HTTP {exc.code}: {body}"))
        except Exception as exc:
            self.events.put(("error", f"{type(exc).__name__}: {exc}"))

    def _poll(self) -> None:
        try:
            kind, value = self.events.get_nowait()
        except queue.Empty:
            self.root.after(100, self._poll)
            return
        self.button.configure(state="normal")
        if kind == "error":
            self.status.set("Error")
            messagebox.showerror("Knowlez TTS", str(value))
        else:
            self.status.set(f"Generado: {value}")
            self._play(Path(value))
        self.root.after(100, self._poll)

    @staticmethod
    def _play(path: Path) -> None:
        if shutil.which("ffplay"):
            subprocess.Popen(["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", str(path)])
        elif shutil.which("aplay"):
            subprocess.Popen(["aplay", "-q", str(path)])


def main() -> None:
    root = tk.Tk()
    KnowlezTTSGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
