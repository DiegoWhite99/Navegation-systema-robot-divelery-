#!/usr/bin/env python3
"""Asistente Cosmos para la consola web (sin HTTP: lo usa panel_url.py en /sistema/asistente).

Cosmos Reason 2 (2B) corre como servicio systemd cosmos-vision (llama-server en la GPU, puerto 8090)
y ocupa ~2.7 GB de RAM: se enciende solo cuando alguien lo pide desde la consola y se apaga tras
APAGAR_S sin preguntas (solo si lo encendió la consola y el panel Tk no está abierto: el panel maneja
el suyo). Igual que el panel: ve la última foto de la cámara (clip/actual.jpg, la escribe
vision/detector_objetos.py) junto con lo que detecta YOLO (detecciones.json) y responde en español.
No mueve los motores: solo informa.
"""

import base64
import json
import os
import subprocess
import threading
import time
import urllib.request

COSMOS_URL = "http://127.0.0.1:8090"
SERVICIO = "cosmos-vision"
CACHE = os.environ.get("PANEL_SLAM_CACHE", os.path.expanduser("~/.cache/panel_slam"))
DETECCIONES = os.path.join(CACHE, "detecciones.json")
FOTO = os.path.join(CACHE, "clip", "actual.jpg")
SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
ESTADO_MAPEO = os.path.join(SHM, "estado.json")
MARCA = os.path.join(SHM, "cosmos_consola")      # existe si lo encendió la consola (para apagarlo luego)
APAGAR_S = 300            # sin preguntas este tiempo: se apaga (libera ~2.7 GB)
RAM_MIN_GB = 2.0          # Cosmos ocupa ~2.7 GB: con menos libre no se enciende (el swap cubre la diferencia)
FOTO_VIEJA_S = 5          # la foto de la cámara sirve si tiene menos que esto
PANEL_TK = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "slam_control_panel.py")

# El mismo que usa el panel Tk (slam_control_panel.SYSTEM_PROMPT_COSMOS).
PROMPT = (
    "Eres el sistema de visión de un robot de reparto (delivery) que trabaja dentro de "
    "oficinas. Ves la imagen real de su cámara 3D (Orbbec Astra Pro) y además recibes: los "
    "objetos que detecta YOLO con su distancia medida por la cámara de profundidad, y los "
    "objetos ya ubicados en el mapa 3D de la oficina.\n"
    "Tu trabajo:\n"
    "1) Identificar qué hay y dónde está (a la izquierda, al frente, a la derecha, y a qué "
    "distancia).\n"
    "2) Nombrar los obstáculos que se ven. NO digas si el paso está libre: eso lo mide la cámara de profundidad.\n"
    "3) Ayudar a reconocer destinos de entrega (oficinas, escritorios, puertas, recepción).\n"
    "Reglas:\n"
    "- Responde SIEMPRE en español de Colombia, directo y breve (máximo 4 frases).\n"
    "- Describe solo lo que realmente se ve; si no estás seguro, dilo.\n"
    "- Para distancias usa los datos medidos del detector; no inventes números.\n"
    "- Tú no mueves los motores: solo informas (la navegación esquiva los obstáculos).\n"
    "- No muestres tu razonamiento: da directamente la respuesta."
)

_lock = threading.Lock()
_cambiando = None         # "encender" | "apagar" mientras corre systemctl
_ultimo_uso = time.time()
_error = ""


def _leer_json(ruta, defecto):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


def _activo():
    return subprocess.run(["systemctl", "is-active", "--quiet", SERVICIO]).returncode == 0


def _listo():
    try:
        return b"ok" in urllib.request.urlopen(f"{COSMOS_URL}/health", timeout=1.5).read()
    except Exception:          # cargando o apagado
        return False


def _ram_libre_gb():
    try:
        with open("/proc/meminfo") as f:
            for linea in f:
                if linea.startswith("MemAvailable:"):
                    return int(linea.split()[1]) / 1024 / 1024
    except OSError:
        pass
    return 0.0


def _mapeando():
    e = _leer_json(ESTADO_MAPEO, {})
    try:
        fresco = time.time() - os.path.getmtime(ESTADO_MAPEO) < 3
    except OSError:
        fresco = False
    return fresco and bool(e.get("mapeando") or e.get("preparando"))


def _foto_fresca():
    try:
        return time.time() - os.path.getmtime(FOTO) < FOTO_VIEJA_S
    except OSError:
        return False


def _panel_tk_abierto():
    return subprocess.run(["pgrep", "-u", str(os.getuid()), "-f", f"^(/usr/bin/)?python3 {PANEL_TK}$"],
                          capture_output=True).returncode == 0


def estado():
    activo = _activo()
    listo = activo and _listo()
    if _cambiando == "encender" or (activo and not listo):
        fase = "encendiendo"
    elif _cambiando == "apagar":
        fase = "apagando"
    else:
        fase = "listo" if listo else "apagado"
    return {"fase": fase, "camara": _foto_fresca(), "mapeando": _mapeando(),
            "ram_libre_gb": round(_ram_libre_gb(), 1), "ram_min_gb": RAM_MIN_GB,
            "apaga_en_s": (max(0, int(APAGAR_S - (time.time() - _ultimo_uso)))
                           if listo and os.path.exists(MARCA) else None),
            "error": _error}


def _systemctl(accion):
    global _cambiando, _error
    r = subprocess.run(["sudo", "-n", "systemctl", accion, SERVICIO], capture_output=True, text=True)
    if r.returncode:
        _error = f"No pude {'encender' if accion == 'start' else 'apagar'} Cosmos: {r.stderr.strip()[:160]}"
    with _lock:
        _cambiando = None


def encender():
    """(ok, texto). Arranca el servicio en segundo plano (tarda ~20–40 s en cargar el modelo)."""
    global _cambiando, _ultimo_uso, _error
    with _lock:
        if _cambiando:
            return True, "Ya se está encendiendo." if _cambiando == "encender" else "Se está apagando: espera un momento."
        if _activo():
            _ultimo_uso = time.time()
            return True, "Cosmos ya está encendido."
        if _mapeando():
            return False, "Termina primero el mapeo: Cosmos ocupa ~2.7 GB de RAM y el mapa la necesita."
        libre = _ram_libre_gb()
        if libre < RAM_MIN_GB:
            return False, (f"Poca memoria libre ({libre:.1f} GB; Cosmos necesita ~{RAM_MIN_GB:.0f} GB). "
                           "Apaga la cámara o lo que no uses y reintenta.")
        _cambiando, _error, _ultimo_uso = "encender", "", time.time()
    open(MARCA, "w").close()
    threading.Thread(target=_systemctl, args=("start",), daemon=True).start()
    return True, "Encendiendo Cosmos: tarda unos 30 s en cargar el modelo."


def apagar():
    global _cambiando
    with _lock:
        if _cambiando:
            return False, "Espera: Cosmos está cambiando de estado."
        if not _activo():
            return True, "Cosmos ya está apagado."
        _cambiando = "apagar"
    try:
        os.remove(MARCA)
    except OSError:
        pass
    threading.Thread(target=_systemctl, args=("stop",), daemon=True).start()
    return True, "Apagando Cosmos (libera ~2.7 GB de RAM)."


def _contexto():
    d = _leer_json(DETECCIONES, {})
    edad = max(0.0, time.time() - d.get("actualizado", 0))
    lineas = [f"DATOS DEL DETECTOR (hace {edad:.0f} s):"]
    if d.get("camara"):
        lineas.append("Frente a la cámara ahora:")
        for o in d["camara"]:
            dist = f", a {o['distancia_m']} m" if o.get("distancia_m") else ""
            lineas.append(f"- {o['clase']} ({o['confianza'] * 100:.0f}%), {o['direccion']}{dist}")
    else:
        lineas.append("Frente a la cámara: ningún objeto conocido.")
    if d.get("mapeando") and d.get("mapa"):
        lineas.append("Objetos ya ubicados en el mapa 3D:")
        for o in d["mapa"]:
            dd = f", a {o['distancia_desde_camara_m']} m de la cámara" if "distancia_desde_camara_m" in o else ""
            lineas.append(f"- {o['clase']} #{o['id']}{dd}")
    return "\n".join(lineas)


def preguntar(pregunta, historial):
    """Genera la respuesta por trozos (texto). `historial`: [{"role", "content"}] de la conversación."""
    global _ultimo_uso
    _ultimo_uso = time.time()
    if not _listo():
        yield "[Cosmos no está listo: enciéndelo y espera a que diga «listo».]"
        return
    contenido = []
    if _foto_fresca():
        with open(FOTO, "rb") as f:
            b64 = base64.b64encode(f.read()).decode()
        contenido.append({"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64}"}})
    else:
        yield "(La cámara está apagada: respondo sin ver la imagen. Enciéndela en el Cockpit.)\n\n"
    contenido.append({"type": "text", "text": f"{_contexto()}\n\nINSTRUCCIÓN: {pregunta}"})
    hist = [m for m in (historial or [])[-4:]
            if isinstance(m, dict) and m.get("role") in ("user", "assistant") and isinstance(m.get("content"), str)]
    mensajes = [{"role": "system", "content": PROMPT}] + [{"role": m["role"], "content": m["content"][:2000]}
                                                          for m in hist] + [{"role": "user", "content": contenido}]
    cuerpo = {"messages": mensajes, "stream": True, "temperature": 0.2, "max_tokens": 220}
    req = urllib.request.Request(f"{COSMOS_URL}/v1/chat/completions", data=json.dumps(cuerpo).encode(),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=180) as resp:
            for crudo in resp:
                linea = crudo.decode("utf-8", "replace").strip()
                if not linea.startswith("data:"):
                    continue
                dato = linea[5:].strip()
                if dato == "[DONE]":
                    break
                trozo = (json.loads(dato).get("choices") or [{}])[0].get("delta", {}).get("content") or ""
                if trozo:
                    yield trozo
    except Exception as e:     # noqa: BLE001 - se le cuenta a la persona
        yield f"\n[No pude hablar con Cosmos: {e}]"
    _ultimo_uso = time.time()


def usar():
    """Alguien lo está usando: no lo apagues todavía."""
    global _ultimo_uso
    _ultimo_uso = time.time()


def vigilar():
    """Hilo: apaga Cosmos tras APAGAR_S sin preguntas, si lo encendió la consola y el panel Tk está cerrado."""
    while True:
        time.sleep(30)
        try:
            if (os.path.exists(MARCA) and not _cambiando and time.time() - _ultimo_uso > APAGAR_S
                    and _activo() and not _panel_tk_abierto()):
                apagar()
            elif os.path.exists(MARCA) and not _activo() and not _cambiando:
                os.remove(MARCA)       # lo apagó otro (el mapeo, el panel): ya no es de la consola
        except OSError:
            pass
