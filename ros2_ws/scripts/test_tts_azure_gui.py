#!/usr/bin/env python3
"""GUI to test Azure Speech TTS voices in Spanish."""

from __future__ import annotations

import os
import queue
import shutil
import subprocess
import threading
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk


VOICES = (
    "es-ES-AlvaroNeural",
    "es-ES-ElviraNeural",
    "es-ES-Marta:MAI-Voice-2",
    "es-ES-XimenaNeural",
    "es-MX-DaliaNeural",
    "es-MX-JorgeNeural",
    "es-US-AlonsoNeural",
    "es-US-PalomaNeural",
)


class AzureTTSGui:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("Azure Speech TTS - Nico")
        self.root.geometry("720x520")
        self.events: queue.Queue[tuple[str, object]] = queue.Queue()
        self.output = Path("/tmp/nico_azure.wav")

        self.key = tk.StringVar(value=os.environ.get("AZURE_SPEECH_KEY", ""))
        self.region = tk.StringVar(value=os.environ.get("AZURE_SPEECH_REGION", "westeurope"))
        self.voice = tk.StringVar(value=os.environ.get("AZURE_SPEECH_VOICE", VOICES[0]))
        self.status = tk.StringVar(value="Listo")
        self._build_ui()
        self.root.after(100, self._poll)

    def _build_ui(self) -> None:
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(1, weight=1)

        fields = ttk.Frame(self.root, padding=12)
        fields.grid(row=0, column=0, sticky="ew")
        fields.columnconfigure(1, weight=1)

        ttk.Label(fields, text="Azure Speech Key:").grid(row=0, column=0, sticky="w", padx=(0, 8))
        ttk.Entry(fields, textvariable=self.key, show="*").grid(row=0, column=1, sticky="ew")

        ttk.Label(fields, text="Región:").grid(row=1, column=0, sticky="w", pady=(10, 0))
        ttk.Entry(fields, textvariable=self.region).grid(row=1, column=1, sticky="ew", pady=(10, 0))

        ttk.Label(fields, text="Voz:").grid(row=2, column=0, sticky="w", pady=(10, 0))
        voice_box = ttk.Combobox(fields, textvariable=self.voice, values=VOICES, width=42)
        voice_box.grid(row=2, column=1, sticky="ew", pady=(10, 0))

        text_frame = ttk.Frame(self.root, padding=(12, 0, 12, 0))
        text_frame.grid(row=1, column=0, sticky="nsew")
        text_frame.columnconfigure(0, weight=1)
        text_frame.rowconfigure(1, weight=1)
        ttk.Label(text_frame, text="Texto:").grid(row=0, column=0, sticky="w")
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
            text="La clave no se guarda. Puedes escribir también una voz no incluida en la lista.",
            padding=(12, 0, 12, 12),
            foreground="#555",
        ).grid(row=3, column=0, sticky="w")

    def _choose_output(self) -> None:
        path = filedialog.asksaveasfilename(
            title="Guardar audio",
            defaultextension=".wav",
            initialfile="nico_azure.wav",
            filetypes=[("WAV", "*.wav"), ("Todos", "*")],
        )
        if path:
            self.output = Path(path)
            self.status.set(f"Salida: {self.output}")

    def _generate(self) -> None:
        text = self.text.get("1.0", "end").strip()
        if not self.key.get().strip() or not self.region.get().strip():
            messagebox.showwarning("Credenciales", "Introduce la clave y la región de Azure.")
            return
        if not text:
            messagebox.showwarning("Texto vacío", "Introduce el texto que debe pronunciar.")
            return
        self.button.configure(state="disabled")
        self.status.set("Generando audio...")
        threading.Thread(target=self._worker, args=(text,), daemon=True).start()

    def _worker(self, text: str) -> None:
        try:
            import azure.cognitiveservices.speech as speechsdk

            self.output.parent.mkdir(parents=True, exist_ok=True)
            config = speechsdk.SpeechConfig(
                subscription=self.key.get().strip(),
                region=self.region.get().strip(),
            )
            config.speech_synthesis_voice_name = self.voice.get().strip()
            audio = speechsdk.audio.AudioOutputConfig(filename=str(self.output))
            synthesizer = speechsdk.SpeechSynthesizer(config, audio)
            result = synthesizer.speak_text_async(text).get()
            if result.reason != speechsdk.ResultReason.SynthesizingAudioCompleted:
                details = getattr(result, "cancellation_details", None)
                reason = getattr(details, "reason", "desconocido")
                error = getattr(details, "error_details", "sin detalles")
                raise RuntimeError(f"{reason}: {error}")
            self.events.put(("ok", self.output))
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
            messagebox.showerror("Azure Speech", str(value))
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
    AzureTTSGui(root)
    root.mainloop()


if __name__ == "__main__":
    main()
