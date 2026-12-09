#!/usr/bin/env python3
"""Voz del robot: lee frases por la entrada estándar (una por línea) y las dice con Piper.

- Piper (es_MX-ald-medium, ~63 MB) corre en CPU y queda cargado: cada frase sale en
  fracciones de segundo.
- Mientras suena una frase ya se sintetiza la siguiente (dos hilos), así el robot empieza
  a hablar antes de que Cosmos termine de escribir.
- Sale por el bafle Bluetooth/USB si está conectado; si no, por el parlante del monitor
  (HDMI). Se puede forzar con VOZ_SALIDA=<sink>. El audio se normaliza (más fuerte, sin
  saturar). Ojo: en la Jetson el Bluetooth necesita A2DP activado
  (/etc/systemd/system/bluetooth.service.d/zz-a2dp-robot.conf) o suena como llamada.
- Comandos: una línea "!callar" corta lo que esté diciendo y vacía la cola.

Uso:  echo "Hola, soy el robot de reparto." | .venv/bin/python voz_robot.py
"""

import os
import queue
import re
import subprocess
import sys
import threading
import time
import unicodedata

import numpy as np
from piper import PiperVoice, SynthesisConfig

AQUI = os.path.dirname(os.path.abspath(__file__))
MODELO = os.path.join(AQUI, "modelos", "voz", "es_MX-ald-medium.onnx")
VELOCIDAD = float(os.environ.get("VOZ_VELOCIDAD", "0.95"))  # <1 = más rápido


def _pactl(*args):
    try:
        return subprocess.run(["pactl", *args], capture_output=True, text=True,
                              timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def elegir_salida():
    """Bafle Bluetooth/USB si está conectado; si no, el parlante del monitor (HDMI).

    Se consulta en cada frase: si conectas o desconectas el bafle, la voz lo sigue.
    """
    if os.environ.get("VOZ_SALIDA"):
        return os.environ["VOZ_SALIDA"]
    sinks = [linea.split("\t")[1] for linea in _pactl("list", "short", "sinks").splitlines()
             if "\t" in linea]
    for prefijo in ("bluez_output.", "alsa_output.usb-"):
        for s in sinks:
            if s.startswith(prefijo):
                return s
    for s in sinks:
        if "hdmi" in s.lower() or ".hda." in s.lower():
            return s
    return None


def normalizar(audio, pico=0.92, ganancia_max=4.0):
    """Sube el volumen de la voz hasta casi el máximo sin saturar."""
    muestras = np.frombuffer(audio, dtype=np.int16).astype(np.float32)
    mayor = float(np.abs(muestras).max()) if muestras.size else 0.0
    if mayor == 0:
        return audio
    g = min(ganancia_max, pico * 32767 / mayor)
    return np.clip(muestras * g, -32768, 32767).astype(np.int16).tobytes()


def limpiar(texto):
    """Quita markdown, emojis y símbolos que Piper leería raro."""
    texto = re.sub(r"[*_#`>\[\]{}|]", " ", texto)
    texto = "".join(c for c in texto
                    if unicodedata.category(c)[0] in "LMNPZ" or c in "¿¡%°")
    return re.sub(r"\s+", " ", texto).strip()


def log(msg):
    print(f"[voz] {msg}", file=sys.stderr, flush=True)


class Voz:
    def __init__(self):
        t = time.monotonic()
        self.voz = PiperVoice.load(MODELO)
        self.config = SynthesisConfig(length_scale=VELOCIDAD)
        self.tasa = self.voz.config.sample_rate
        self.textos = queue.Queue()
        self.audios = queue.Queue(maxsize=3)
        self.reproductor = None
        self.generacion = 0  # sube con !callar para descartar lo pendiente
        self.fin_ultimo_audio = 0.0
        self.pendientes = 0  # frases recibidas que todavía no terminan de sonar
        self.lock = threading.Lock()
        log(f"lista en {time.monotonic() - t:.1f}s · salida: {elegir_salida() or 'por defecto'}")
        threading.Thread(target=self._sintetizar, daemon=True).start()
        threading.Thread(target=self._reproducir, daemon=True).start()

    def decir(self, texto):
        texto = limpiar(texto)
        if texto:
            with self.lock:
                self.pendientes += 1
            self.textos.put((self.generacion, texto))

    def _listo(self):
        with self.lock:
            self.pendientes = max(0, self.pendientes - 1)

    def callar(self):
        self.generacion += 1
        with self.lock:
            self.pendientes = 0
        for q in (self.textos, self.audios):
            while not q.empty():
                try:
                    q.get_nowait()
                except queue.Empty:
                    break
        if self.reproductor and self.reproductor.poll() is None:
            self.reproductor.terminate()

    def _sintetizar(self):
        while True:
            gen, texto = self.textos.get()
            if gen != self.generacion:
                self._listo()
                continue
            t = time.monotonic()
            audio = normalizar(b"".join(
                c.audio_int16_bytes for c in self.voz.synthesize(texto, syn_config=self.config)))
            dur = len(audio) / 2 / self.tasa
            log(f"{dur:.1f}s de audio en {time.monotonic() - t:.2f}s: {texto[:50]}")
            self.audios.put((gen, audio))

    def _reproducir(self):
        while True:
            gen, audio = self.audios.get()
            if gen != self.generacion:
                self._listo()
                continue
            salida = elegir_salida()
            # Un parlante Bluetooth dormido se "come" el comienzo: silencio previo si estuvo
            # callado más de 2 s.
            if time.monotonic() - self.fin_ultimo_audio > 2.0:
                espera = 0.6 if salida and salida.startswith("bluez_") else 0.15
                audio = b"\0\0" * int(self.tasa * espera) + audio
            cmd = ["paplay", "--raw", "--format=s16le", f"--rate={self.tasa}", "--channels=1",
                   "--latency-msec=200"]
            if salida:
                cmd.append(f"--device={salida}")
            try:
                self.reproductor = subprocess.Popen(cmd, stdin=subprocess.PIPE)
                self.reproductor.communicate(audio)
            except (OSError, BrokenPipeError) as e:
                log(f"no pude reproducir: {e}")
            self.fin_ultimo_audio = time.monotonic()
            self._listo()


def main():
    voz = Voz()
    print("LISTO", flush=True)
    for linea in sys.stdin:
        linea = linea.strip()
        if linea == "!callar":
            voz.callar()
        elif linea:
            voz.decir(linea)
    # fin de la entrada: esperar a que termine de decir todo
    while voz.pendientes > 0:
        time.sleep(0.1)


if __name__ == "__main__":
    main()
