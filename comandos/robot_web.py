#!/usr/bin/env python3
"""Servidor web del Robot Delivery (puerto en ~/.config/robot_delivery/robot.conf, 6395).

Escucha solo dentro de la Orin (127.0.0.1): la consola es el panel de escritorio, que se abre por
URL (panel_url.py, puerto 6080, con clave); esta API la usan el panel, el agente, stop_now,
calibration y prueba_enlace. WEB_ESCUCHA=0.0.0.0 en robot.conf la abre a la red (sin clave: cualquiera
en la red podría mover el robot). La app web de antes quedó archivada en archivo/app_web_2026-12-04/;
web/index.html ahora solo manda al panel. Motores: ESP32-S3 por WiFi (UDP) a través de
esp32_puente.py (paradas de seguridad aquí y en la ESP32).
HTTP/1.1 con conexiones persistentes y sin Nagle: las órdenes de manejo (10 por segundo) no
abren una conexión TCP cada vez (un paquete de conexión perdido se reintenta a 1 s).
Modo Explorar: el agente (navegacion/agente_ros.py, lo lanza el servicio robot-mapeo) maneja por
esta misma API con "origen": "agente", solo con permiso (ver ControlAgente): cualquier orden de
una persona se lo quita.
Modo calibración (pestaña CALIBRAR): /api/calibracion*, la lógica está en calibracion.py; cualquier
orden de una persona corta la prueba que esté moviendo las ruedas.
"""
import glob
import json
import math
import os
import re
import select
import subprocess
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from calibracion import Calibracion
from esp32_puente import PuenteESP32

# ROBOT_CONF: otro robot.conf solo en pruebas (probar_calibracion.py)
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
PAGINA_HTML = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web", "index.html")
puente = None  # se crea al arrancar
calibracion = None  # ídem (modo calibración)
_cv2 = None
SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")   # otra carpeta solo en pruebas
VISTA = SHM + "/vista.ppm"                   # imagen en vivo (la escribe el detector)
VISTA_JPG = SHM + "/vista.jpg"               # la misma a 30 fps en JPEG, mientras alguien mira
MIRANDO_CAMARA = SHM + "/mirando_camara"     # lo toca el video: el detector escribe vista.jpg
PEDIDO_OJOS = SHM + "/pedido_ojos"           # el panel lo lee y enciende la cámara
ESTADO_WEB = SHM + "/estado.json"            # lo escribe el panel cada 300 ms
PEDIDOS_DIR = SHM + "/pedidos"               # el panel los atiende
PLANO_PNG, PLANO_JSON = SHM + "/plano.png", SHM + "/plano.json"
MAPAS_3D = os.environ.get("ROBOT_MAPAS_3D", os.path.expanduser("~/Documents/ROS/mapas/3d"))  # otra solo en pruebas
MAPAS_2D = os.path.expanduser("~/Documents/ROS/mapas/2d")    # los del LIDAR (servicio robot-mapeo)
BASE_RE = re.compile(r"^mapa[23]d_\d{8}_\d{6}$")


def carpeta_mapa(base):
    return MAPAS_2D if base.startswith("mapa2d_") else MAPAS_3D
VISION = os.path.expanduser("~/Documents/ROS/vision")
VENV_PY = os.path.join(VISION, ".venv", "bin", "python")
ORDEN_JSON = SHM + "/orden.json"   # última orden de manejo: la graba vision/grabador_lugares.py al mapear
UBICACION_JSON = SHM + "/ubicacion.json"   # dónde está el robot en un mapa guardado (vision/ubicacion.py)
VISTA_PEDIDA = SHM + "/vista_pedida.json"     # mapa_web.py dibuja el plano en vivo desde otro ángulo
PLANO_VISTA_PNG, PLANO_VISTA_JSON = SHM + "/plano_vista.png", SHM + "/plano_vista.json"
RAM_MIN_VISTAS_GB = 1.2                       # el dibujante de vistas ocupa unos 0.8 GB
# Modo Explorar: navegacion/agente_ros.py (lo lanza el servicio robot-mapeo) maneja por esta API
AGENTE_JSON = SHM + "/agente.json"            # estado del agente (lo escribe él)
AGENTE_LATIDO = SHM + "/agente_latido"        # la página que lo supervisa lo toca cada 0.5 s
SIN_LATIDO_S = 2.0                            # sin latido este tiempo -> el agente no mueve más
HUMANO_S = 0.5                                # una persona manejó hace menos de esto: está al mando
# Misión (navegacion/mision.py recorre un mapa guardado) y «Cosmos al volante»: usan el mismo permiso del agente.
MISION_JSON = SHM + "/mision.json"


def leer_json(ruta, defecto=None):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


# Quién mapea: el servicio robot-mapeo (sin ventana) o, si está abierto, el panel Tk.
SIN_MAPEO = ("No hay quien mapee: el servicio de mapeo está apagado y el panel cerrado. "
             "En la Orin: systemctl --user start robot-mapeo (o abre el panel con «delivery»).")
# El mapeo 3D gasta casi 3 veces la RAM y la CPU del 2D (medido el 2026-12-04: ~1.3 GB y 1.5
# núcleos contra ~0.5 GB y medio núcleo): va apagado y solo se enciende con MAPEO_3D=si en
# robot.conf. Mismo texto en robot_mapeo.py, que también lo revisa.
MAPEO_3D_APAGADO = ("El mapeo 3D está apagado: gasta casi 3 veces la RAM y la CPU del 2D (~1.3 GB "
                    "y 1.5 núcleos). Si de verdad lo necesitas, pon MAPEO_3D=si en "
                    "~/.config/robot_delivery/robot.conf.")
PANEL_SOLO_3D = ("Ahora atiende el panel Tk, que solo hace mapas 3D, y el 3D está apagado (gasta casi "
                 "3 veces la RAM y la CPU del 2D). Para mapear en 2D desde aquí, instala una vez el "
                 "servicio de mapeo: ~/Documents/ROS/comandos/instalar_mapeo_web.sh. Si ya está "
                 "instalado, cierra el panel: entonces atiende el servicio.")


def mapeo_3d_permitido():
    try:
        v = leer_conf().get("MAPEO_3D", "no")
    except OSError:
        return False
    return v.strip().strip('"').strip("'").lower() in ("si", "sí", "1", "true", "yes")


def consola():
    e = leer_json(ESTADO_WEB, {}) or {}
    e["panel"] = bool(e) and time.time() - e.get("t", 0) < 3
    e["mapeo_3d"] = mapeo_3d_permitido()
    e["plano"] = leer_json(PLANO_JSON)
    e["vista"] = leer_json(PLANO_VISTA_JSON)
    return e


def escribir_json(ruta, datos):
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta + ".tmp", "w", encoding="utf-8") as f:
        json.dump(datos, f, ensure_ascii=False)
    os.replace(ruta + ".tmp", ruta)


def anotar_orden(direccion, vel, origen, ok):
    """orden.json: qué se mandó a los motores, quién y cuándo (para el dataset del mapeo)."""
    try:
        escribir_json(ORDEN_JSON, {"t": time.time(), "dir": str(direccion or "").upper()[:8],
                                   "vel": int(vel) if isinstance(vel, (int, float)) and math.isfinite(vel) else 0,
                                   "origen": origen, "ok": bool(ok)})
    except (OSError, ValueError, OverflowError):
        pass


def estado_ubicacion():
    u = leer_json(UBICACION_JSON, {}) or {}
    u["vivo"] = bool(u) and time.time() - u.get("t", 0) < 3
    return u


def ram_libre_gb():
    try:
        with open("/proc/meminfo") as f:
            for linea in f:
                if linea.startswith("MemAvailable:"):
                    return int(linea.split()[1]) / 1048576
    except OSError:
        pass
    return 0.0


class Dibujante:
    """Vistas de los mapas guardados (calor, 2D y 2.5D), dibujadas en la GPU por
    vision/render_web.py con el Python del venv. Un solo proceso: se lanza con el primer pedido
    y se cierra solo a los 2 min sin pedidos (libera la GPU y ~0.8 GB de RAM)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.p = None
        self.n = 0

    def _lanzar(self):
        libre = ram_libre_gb()
        if libre < RAM_MIN_VISTAS_GB:
            raise RuntimeError(f"Poca RAM libre ({libre:.1f} GB): termina el mapeo o sal del "
                               "asistente y vuelve a intentar.")
        os.makedirs(SHM, exist_ok=True)
        with open(SHM + "/render_web.log", "wb") as log:
            self.p = subprocess.Popen([VENV_PY, os.path.join(VISION, "render_web.py")],
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log,
                                      cwd=VISION, text=True)

    def dibujar(self, pedido, plazo=90.0):
        with self.lock:
            self.n += 1
            salida = os.path.join(SHM, f"vista_web_{os.getpid()}_{self.n}.png")
            try:
                for intento in (1, 2):   # si el proceso se cerró justo por inactividad, se relanza
                    if self.p is None or self.p.poll() is not None:
                        self._lanzar()
                    try:
                        self.p.stdin.write(json.dumps(dict(pedido, salida=salida)) + "\n")
                        self.p.stdin.flush()
                    except OSError:
                        self.p = None
                        continue
                    listo, _, _ = select.select([self.p.stdout], [], [], plazo)
                    if not listo:
                        self.p.kill()
                        self.p = None
                        return {"ok": False, "error": "La vista tardó demasiado."}
                    linea = self.p.stdout.readline()
                    if not linea:
                        self.p = None
                        if intento == 1:
                            continue
                        return {"ok": False, "error": "El dibujante de vistas se cerró "
                                "(detalle en /dev/shm/panel_slam/render_web.log)."}
                    r = json.loads(linea)
                    if r.get("ok"):
                        with open(salida, "rb") as f:
                            r["png"] = f.read()
                    return r
                return {"ok": False, "error": "No pude hablar con el dibujante de vistas."}
            except (OSError, ValueError, RuntimeError) as e:
                return {"ok": False, "error": str(e)}
            finally:
                try:
                    os.remove(salida)
                except OSError:
                    pass


dibujante = Dibujante()


def mapas_guardados():
    """Mapas 3D (RTAB-Map, .db) y 2D (LIDAR, .yaml), del más nuevo al más viejo."""
    salida = []
    infos = (glob.glob(os.path.join(MAPAS_3D, "mapa3d_*_info.json"))
             + glob.glob(os.path.join(MAPAS_2D, "mapa2d_*_info.json")))
    for info_ruta in sorted(infos, key=lambda r: os.path.basename(r)[7:], reverse=True):
        base = os.path.basename(info_ruta)[:-len("_info.json")]
        carpeta, es_2d = os.path.dirname(info_ruta), base.startswith("mapa2d_")
        if not BASE_RE.match(base) or not os.path.exists(
                os.path.join(carpeta, base + (".yaml" if es_2d else ".db"))):
            continue
        info = leer_json(info_ruta, {}) or {}
        unido = info.get("tipo") == "unido"
        salida.append({"base": base, "nombre": info.get("nombre", base), "tipo": "2d" if es_2d else "3d",
                       "unido": unido, "unido_de": len(info.get("unido_de") or []) if unido else 0,
                       "union": info.get("union") if unido else None,
                       "ruta": (info.get("ruta") or {}) if os.path.exists(
                           os.path.join(carpeta, base + "_ruta.yaml")) else None,
                       "estado": info.get("estado", ""), "creado": info.get("creado", ""),
                       "lugares": info.get("lugares", []),
                       "area_m2": ((info.get("medicion") or {}).get("area_libre_m2")
                                   or (info.get("calidad2d") or {}).get("area_m2")),
                       # semáforo de medir_mapa.py (verde/amarillo/rojo) y su nota 0–100
                       "semaforo": (info.get("calificacion") or {}).get("semaforo"),
                       "nota": (info.get("calificacion") or {}).get("nota"),
                       "plano": os.path.exists(os.path.join(carpeta, base + "_plano.png")),
                       # «nube» = se puede dibujar en la GPU (calor, real, 2.5D): la nube 3D o la grilla 2D
                       "nube": os.path.exists(os.path.join(carpeta, base + ".yaml" if es_2d
                                                           else base + "_cloud.ply"))})
    return salida


UNION_JSON = SHM + "/union.json"
UNIR_PY = os.path.join(os.path.dirname(os.path.abspath(__file__)), "unir_mapas.py")
UNION_MAX = 12
RAM_MIN_UNION_GB = 1.0


class Union:
    """Unir varios mapas 3D del mismo lugar en uno (comandos/unir_mapas.py, proceso aparte).
    El avance lo escribe ese proceso en union.json; aquí solo se lanza, se cancela y se lee."""

    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None

    def andando(self):
        return self.proc is not None and self.proc.poll() is None

    def estado(self):
        e = leer_json(UNION_JSON, {}) or {}
        vivo = self.andando()
        if e.get("estado") == "uniendo" and not vivo:      # se murió sin avisar (o reiniciaron robot-web)
            e.update(estado="error", texto="La unión se cortó antes de terminar: no se guardó nada.")
        e["andando"] = vivo
        return e

    def empezar(self, bases, nombre):
        if not isinstance(bases, list) or not all(isinstance(b, str) for b in bases):
            return "Lista de mapas inválida."
        bases = sorted(dict.fromkeys(bases))
        if not 2 <= len(bases) <= UNION_MAX:
            return f"Escoge de 2 a {UNION_MAX} mapas 3D."
        for b in bases:
            if not (BASE_RE.match(b) and b.startswith("mapa3d_")
                    and os.path.exists(os.path.join(MAPAS_3D, b + ".db"))):
                return f"Solo se unen mapas 3D de la cámara ({b} no lo es o no está)."
        c = consola()
        if c["panel"] and (c.get("mapeando") or c.get("preparando") or c.get("guardando")):
            return "Espera a que termine el mapeo: unir mapas usa mucha memoria y CPU."
        if ram_libre_gb() < RAM_MIN_UNION_GB:
            return f"Hay muy poca memoria libre (< {RAM_MIN_UNION_GB} GB): apaga el asistente u otros procesos."
        nombre = re.sub(r"[\x00-\x1f]", "", str(nombre or "")).strip()[:60]
        with self.lock:
            if self.andando():
                return "Ya se están uniendo mapas: espera a que termine."
            escribir_json(UNION_JSON, {"estado": "uniendo", "bases": bases, "nombre": nombre, "pct": 0,
                                       "paso": "", "texto": "Preparando…", "t_inicio": time.time(), "t": time.time()})
            self.proc = subprocess.Popen(
                ["nice", "-n", "10", "python3", UNIR_PY, "--carpeta", MAPAS_3D, "--nombre", nombre, *bases],
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                stderr=open(os.path.join(SHM, "union.log"), "w"), start_new_session=True)
        return None

    def cancelar(self):
        with self.lock:
            if not self.andando():
                return False
            self.proc.terminate()          # unir_mapas.py corta RTAB-Map y borra lo que iba
            return True


union = Union()


def pedir_al_panel(pedido):
    os.makedirs(PEDIDOS_DIR, exist_ok=True)
    ruta = os.path.join(PEDIDOS_DIR, f"{time.time():.6f}.json")
    with open(ruta + ".tmp", "w", encoding="utf-8") as f:
        json.dump(pedido, f, ensure_ascii=False)
    os.replace(ruta + ".tmp", ruta)


_tope = {"mtime": None, "vel": 40, "giro": 40}


def tope_agente(direccion, vel):
    """Velocidad máxima para las órdenes del agente: AGENTE_VEL_TOPE / AGENTE_VEL_GIRO_TOPE de
    robot.conf (los escribe «Aplicar al robot» del simulador; 40 % si no están). Se relee solo si
    robot.conf cambió. El firmware sigue con su tope de PWM."""
    try:
        mt = os.path.getmtime(CONF)
        if mt != _tope["mtime"]:
            conf, nuevo = {}, {"vel": 40, "giro": 40}
            with open(CONF, encoding="utf-8") as f:
                for linea in f:
                    if "=" in linea and not linea.lstrip().startswith("#"):
                        k, v = linea.split("=", 1)
                        conf[k.strip()] = v.strip().strip('"').strip("'")
            for clave, campo in (("AGENTE_VEL_TOPE", "vel"), ("AGENTE_VEL_GIRO_TOPE", "giro")):
                try:
                    nuevo[campo] = max(5, min(40, int(float(conf.get(clave, 40)))))
                except ValueError:
                    pass
            _tope.update(nuevo, mtime=mt)
    except OSError:
        pass
    try:
        vel = int(vel)
    except (TypeError, ValueError):
        return vel                # inválida: el puente la rechaza y frena
    tope = _tope["giro"] if str(direccion).upper() in ("ROTL", "ROTR", "LEFT", "RIGHT") else _tope["vel"]
    return min(vel, tope)


class ControlAgente:
    """Cuándo puede mover el robot el agente (modo Explorar). Solo con permiso: lo da
    POST /api/agente (explorar) y lo quita cualquier orden de una persona (STOP, manejo manual,
    mover por distancia o ajustes, desde la web, el panel o stop_now), el botón DETENER o la
    página que lo supervisa sin latido por SIN_LATIDO_S. Sin permiso, las órdenes del agente se
    rechazan (y él se apaga al saberlo): un STOP de una persona nunca lo deshace el agente.
    Aparte, cada latido toca AGENTE_LATIDO: si este servidor se cuelga, el agente lo nota ahí."""

    def __init__(self):
        self.lock = threading.Lock()
        self.permitido = False
        self.t_latido = 0.0
        self.t_humano = -1e9
        self.motivo = ""

    def permitir(self):
        with self.lock:
            self.permitido, self.t_latido, self.motivo = True, time.monotonic(), ""
        self._tocar_latido()

    def quitar(self, motivo):
        with self.lock:
            habia, self.permitido = self.permitido, False
            if habia:
                self.motivo = motivo
        return habia

    def humano(self, motivo):
        """Una persona dio una orden: manda ella."""
        with self.lock:
            self.t_humano = time.monotonic()
        self.quitar(motivo)

    def humano_manejando(self):
        return time.monotonic() - self.t_humano < HUMANO_S

    def latido(self):
        with self.lock:
            if not self.permitido:
                return False
            self.t_latido = time.monotonic()
        self._tocar_latido()
        return True

    def _tocar_latido(self):
        os.makedirs(SHM, exist_ok=True)
        with open(AGENTE_LATIDO, "w"):
            pass

    def porque_no(self):
        """None si el agente puede mover; si no, la frase que explica por qué no."""
        with self.lock:
            if self.permitido and time.monotonic() - self.t_latido > SIN_LATIDO_S:
                self.permitido = False
                self.motivo = ("La página que me supervisaba se cerró o perdió la conexión: "
                               "me detengo.")
            if self.permitido:
                return None
            return self.motivo or "No tengo permiso para mover el robot: enciéndeme con EXPLORAR."

    def resumen(self):
        porque = self.porque_no()
        r = {"permitido": porque is None, "motivo": porque or ""}
        m = leer_json(MISION_JSON, {}) or {}
        if m.get("activa") and time.time() - m.get("t", 0) < 1 and m.get("pose"):
            r["mision"] = {"base": m.get("base"), "pose": m["pose"]}      # el simulador copia al robot con esto, cada 0.25 s
        return r


control_agente = ControlAgente()


def humano(motivo):
    """Una persona dio una orden de manejo: el agente pierde el control."""
    control_agente.humano(motivo)


def estado_mision():
    m = leer_json(MISION_JSON, {}) or {}
    m["activa"] = bool(m.get("activa")) and time.time() - m.get("t", 0) < 3
    m.update(control_agente.resumen())
    return m


def limpiar_plan(p):
    """Solo lo que mision.py necesita, con tipos y rangos revisados. ValueError si algo no cuadra."""
    if not isinstance(p, dict) or not BASE_RE.match(str(p.get("base", ""))) or not str(p["base"]).startswith("mapa3d_"):
        raise ValueError
    def num(v):
        v = float(v)
        if not math.isfinite(v) or abs(v) > 1000:
            raise ValueError
        return v
    paradas = []
    for q in p["paradas"][:60]:
        d = {"nombre": str(q["nombre"])[:40]}
        d.update({"aqui": True} if q.get("aqui") is True else {"x": num(q["x"]), "y": num(q["y"])})
        paradas.append(d)
    r = {"base": p["base"], "mapa": str(p.get("mapa", ""))[:80], "nombre": str(p.get("nombre", ""))[:40], "paradas": paradas,
         "veces": max(1, min(20, int(p.get("veces", 1)))), "ida_vuelta": p.get("ida_vuelta") is True, "espera_s": 3}
    if p.get("pose"):
        r["pose"] = {k: num(p["pose"][k]) for k in ("x", "y", "yaw")}
    if not paradas:
        raise ValueError
    return r


def estado_agente():
    a = leer_json(AGENTE_JSON, {}) or {}
    a["edad_s"] = round(time.time() - a["t"], 1) if isinstance(a.get("t"), (int, float)) else None
    a["vivo"] = bool(a.get("activo")) and a["edad_s"] is not None and a["edad_s"] < 1.5
    a.update(control_agente.resumen())
    return a


def porque_no_explorar(mision=False):
    """Lo que falta para el modo Explorar (None si se puede). El servicio y el agente lo revisan
    otra vez; esto es para contestarle a la página al instante."""
    if calibracion is not None and calibracion.probando:
        return "Hay una prueba de calibración andando: espera a que termine."
    c = consola()
    if not c["panel"]:
        return SIN_MAPEO
    if c.get("dueno") != "servicio":
        return ("Explorar lo hace el servicio de mapeo, y ahora atiende el panel Tk: ciérralo "
                "para que atienda el servicio.")
    if c.get("guardando"):
        return "Espera: se está guardando el mapa."
    if mision and (c.get("mapeando") or c.get("preparando")):
        return "Hay un mapa en curso: termínalo y guárdalo primero."
    if mision or not c.get("lidar_conectado"):    # sin LIDAR explora con la cámara de profundidad (mapa 3D)
        if c.get("camara_conectada") is False:
            return "La cámara Orbbec no está conectada (USB 3, puerto azul): sin ella el robot no ve los obstáculos."
        if not c.get("mapeo_3d"):
            return MAPEO_3D_APAGADO
    m = puente.estado()
    if not m["conectada"]:
        return ("Los motores no responden: revisa que la ESP32 tenga batería y esté en la WiFi "
                "del robot.")
    if not m["enlace"].get("gira_en_sitio"):
        return ("La ESP32 tiene un firmware que no gira en el sitio. Carga el nuevo con las ruedas "
                "en el aire: cd ~/Documents/ROS/esp32 && ./cargar_esp32.sh (por cable la primera "
                "vez; si ya tiene el v2, ./cargar_esp32.sh wifi).")
    if m["enlace"].get("estado") == "caido":
        return "El enlace con la ESP32 está caído: el robot no se puede mover."
    return None


def jpg_de_vista():
    """Último cuadro de la cámara en JPEG, o None si la cámara está apagada (>3 s sin cuadros)."""
    global _cv2
    try:
        if time.time() - os.path.getmtime(VISTA) > 3:
            return None
        if _cv2 is None:
            import cv2
            _cv2 = cv2
        img = _cv2.imread(VISTA)
        if img is None:
            return None
        ok, jpg = _cv2.imencode(".jpg", img, [_cv2.IMWRITE_JPEG_QUALITY, 75])
        return jpg.tobytes() if ok else None
    except (OSError, ImportError):
        return None


def estado_camara():
    try:
        edad = time.time() - os.path.getmtime(VISTA)
    except OSError:
        edad = None
    panel = subprocess.run(["pgrep", "-f", "slam_control_panel.py"],
                           capture_output=True).returncode == 0
    return {"viva": edad is not None and edad < 3, "panel": panel,
            "pedida": os.path.exists(PEDIDO_OJOS)}


def leer_conf():
    conf = {}
    with open(CONF) as f:
        for linea in f:
            if "=" in linea and not linea.lstrip().startswith("#"):
                k, v = linea.strip().split("=", 1)
                conf[k] = v
    return conf


def sh(*cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def estado():
    conf = leer_conf()
    con = sh("nmcli", "-g", "GENERAL.CONNECTION", "dev", "show", conf["IFACE_WIFI"])
    if con in ("", "--"):
        red, red_nivel = "WiFi sin conexión", "warn"
    elif con == conf["AP_CON"]:
        red, red_nivel = f"hotspot {conf['AP_SSID']}", "ok"
    else:
        ssid = sh("nmcli", "-g", "802-11-wireless.ssid", "con", "show", con)
        red, red_nivel = f"conectada a {ssid or con}", "ok"
    modo = re.search(r"NV Power Mode: (\S+)", sh("nvpmodel", "-q"))
    temp = None
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            temp = round(int(f.read()) / 1000, 1)
    except OSError:
        pass
    mem = {}
    with open("/proc/meminfo") as f:
        for linea in f:
            k, v = linea.split(":")
            mem[k] = int(v.split()[0])
    return {"red": red, "red_nivel": red_nivel, "ip": sh("hostname", "-I").split(),
            "energia": modo.group(1) if modo else "?", "temperatura_c": temp,
            "ram_gb": round((mem["MemTotal"] - mem["MemAvailable"]) / 1048576, 1),
            "ram_total_gb": round(mem["MemTotal"] / 1048576, 1)}


class Manejador(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"     # conexiones persistentes (keep-alive)
    disable_nagle_algorithm = True    # TCP_NODELAY: cada respuesta sale de inmediato
    timeout = 60                      # una conexión quieta se cierra al minuto

    def _responder(self, cuerpo, tipo="application/json", codigo=200, extra=None):
        if isinstance(cuerpo, (dict, list)):
            cuerpo = json.dumps(cuerpo)
        if isinstance(cuerpo, str):
            cuerpo = cuerpo.encode()
        self.send_response(codigo)
        self.send_header("Content-Type", tipo)
        self.send_header("Content-Length", str(len(cuerpo)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(cuerpo)

    def do_GET(self):
        if self.path == "/api/estado":
            self._responder(estado())
        elif self.path == "/api/motores":
            self._responder(dict(puente.estado(), agente=control_agente.resumen()))
        elif self.path == "/api/agente":
            self._responder(estado_agente())
        elif self.path == "/api/mision":
            self._responder(estado_mision())
        elif self.path == "/api/ubicacion":
            self._responder(estado_ubicacion())
        elif self.path == "/api/enlace":
            self._responder(puente.enlace())
        elif self.path.split("?")[0] == "/api/calibracion":
            # ?revisar=1: corre la revisión otra vez (si no, vale la de hace menos de 10 s)
            q = urllib.parse.parse_qs(urllib.parse.urlsplit(self.path).query)
            self._responder(calibracion.resumen(revisar="revisar" in q))
        elif self.path == "/api/calibracion/enlace":
            self._responder(calibracion.progreso_enlace())
        elif self.path == "/api/camara":
            self._responder(estado_camara())
        elif self.path == "/api/consola":
            self._responder(consola())
        elif self.path == "/api/mapas":
            self._responder(mapas_guardados())
        elif self.path == "/api/mapas/union":
            self._responder(union.estado())
        elif self.path.startswith("/api/plano.png"):
            self._archivo(PLANO_PNG, "image/png")
        elif self.path.startswith("/api/plano_vista.png"):
            self._archivo(PLANO_VISTA_PNG, "image/png")
        elif self.path.startswith("/api/mapa/") and "/vista.png" in self.path:
            self._vista_mapa()
        elif self.path.startswith("/api/mapa/"):
            # /api/mapa/<base>.png  o  /api/mapa/<base>.json  (plano guardado de un mapa)
            nombre = self.path.split("?")[0].rsplit("/", 1)[-1]
            base, _, ext = nombre.rpartition(".")
            if not BASE_RE.match(base) or ext not in ("png", "json"):
                self.send_error(404)
                return
            self._archivo(os.path.join(carpeta_mapa(base), f"{base}_plano.{ext}"),
                          "image/png" if ext == "png" else "application/json")
        elif self.path.startswith("/api/camara.mjpg"):
            self._video()
        elif self.path in ("/", "/index.html"):
            with open(PAGINA_HTML, "rb") as f:
                self._responder(f.read(), "text/html; charset=utf-8")
        else:
            self.send_error(404)

    def _vista_mapa(self):
        """/api/mapa/<base>/vista.png?modo=calor|real&yaw=&pitch=&zoom=&W=&H= (dibujada en la GPU)."""
        ruta, _, consulta = self.path.partition("?")
        base = ruta[len("/api/mapa/"):].split("/")[0]
        if not BASE_RE.match(base):
            self.send_error(404)
            return
        q = {k: v[-1] for k, v in urllib.parse.parse_qs(consulta).items()}
        r = dibujante.dibujar({"base": base, "modo": q.get("modo", "calor"), "yaw": q.get("yaw", 90),
                               "pitch": q.get("pitch", 90), "zoom": q.get("zoom", 1),
                               "W": q.get("W", 1100), "H": q.get("H", 760)})
        if not r.get("ok"):
            self._responder({"ok": False, "error": r.get("error") or "no pude dibujar la vista"},
                            codigo=503)
            return
        self._responder(r["png"], "image/png",
                        extra={"X-Vista-Ms": str(r.get("ms", "")),
                               "X-Vista-Gpu": "1" if r.get("gpu") else "0",
                               "X-Vista-Puntos": str(r.get("puntos", ""))})

    def _archivo(self, ruta, tipo):
        try:
            with open(ruta, "rb") as f:
                self._responder(f.read(), tipo)
        except OSError:
            self.send_error(404)

    def _video(self):
        """Video en vivo (MJPEG) hasta que el navegador se desconecte. A la velocidad de la cámara
        (vista.jpg, ~30 fps, sin volver a comprimir); si no hay, la vista de 5 Hz (vista.ppm)."""
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=cuadro")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")   # flujo sin largo fijo: no se reutiliza
        self.end_headers()
        self.close_connection = True
        ultimo, t_marca = 0.0, 0.0
        try:
            while True:
                ahora = time.time()
                if ahora - t_marca > 1.0:          # «alguien mira»: el detector escribe vista.jpg
                    t_marca = ahora
                    try:
                        with open(MIRANDO_CAMARA, "a"):
                            os.utime(MIRANDO_CAMARA)
                    except OSError:
                        pass
                try:
                    mt_jpg = os.path.getmtime(VISTA_JPG)
                except OSError:
                    mt_jpg = 0.0
                jpg, mt = None, 0.0
                if ahora - mt_jpg < 1.0:           # el video rápido está andando
                    if mt_jpg != ultimo:
                        try:
                            with open(VISTA_JPG, "rb") as f:
                                jpg = f.read()
                        except OSError:
                            jpg = None
                        mt = mt_jpg
                else:
                    try:
                        mt = os.path.getmtime(VISTA)
                    except OSError:
                        mt = 0.0
                    if mt != ultimo:
                        jpg = jpg_de_vista()
                if jpg:
                    ultimo = mt
                    self.wfile.write(b"--cuadro\r\nContent-Type: image/jpeg\r\n"
                                     b"Content-Length: " + str(len(jpg)).encode() +
                                     b"\r\n\r\n" + jpg + b"\r\n")
                    self.wfile.flush()
                time.sleep(0.01)
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def do_POST(self):
        try:
            # Con conexiones persistentes hay que leer el cuerpo entero (si no, lo que sobre
            # se mezcla con la siguiente petición).
            largo = int(self.headers.get("Content-Length", 0))
            if largo > 65536:
                self.close_connection = True
                raise ValueError
            datos = json.loads(self.rfile.read(largo) or b"{}")
            if not isinstance(datos, dict):
                raise ValueError
            # "origen": "agente" = el modo Explorar (navegacion/agente_ros.py); lo demás es una persona
            del_agente = datos.get("origen") == "agente"
            if self.path == "/api/mapas/unir":          # no es una orden de manejo: no frena
                if datos.get("accion") == "cancelar":
                    self._responder({"ok": union.cancelar()})
                else:
                    error = union.empezar(datos.get("bases"), datos.get("nombre", ""))
                    self._responder({"ok": error is None, "error": error} if error else {"ok": True})
                return
            if self.path.startswith("/api/calibracion/"):
                r = self._calibracion(datos)
                if r is None:
                    self.send_error(404)
                else:
                    self._responder(dict(r, enlace=puente.estado_enlace()))
                return
            if not del_agente and self.path in ("/api/manejar", "/api/parar", "/api/mover",
                                                "/api/accion", "/api/agente"):
                calibracion.cortar()      # una persona dio una orden: la prueba de ruedas se corta
            if self.path == "/api/mision":
                # recorrer un mapa guardado. origen "cosmos": solo si la persona ya le dio el control con el botón
                accion, de_cosmos = datos.get("accion"), datos.get("origen") == "cosmos"
                if accion in ("tomar", "empezar", "explorar"):
                    error = porque_no_explorar(accion != "explorar")
                    if not error and de_cosmos and control_agente.porque_no():
                        error = "Para moverme necesito que me des el control con el botón «Darle el control a Cosmos»."
                    if error:
                        self._responder({"ok": False, "error": error})
                        return
                    plan = limpiar_plan(datos.get("plan")) if accion == "empezar" else None
                    if not de_cosmos:
                        control_agente.permitir()
                    if accion == "empezar":
                        pedir_al_panel({"accion": "agente", "orden": "mision", "plan": plan})
                    elif accion == "explorar":
                        pedir_al_panel({"accion": "agente", "orden": "explorar", "nombre": ""})
                    ok = True
                elif accion == "detener":
                    control_agente.quitar("Me detuvieron desde la consola.")
                    ok = puente.parar("web")
                    if consola().get("dueno") == "servicio":
                        pedir_al_panel({"accion": "agente", "orden": "detener"})
                else:
                    raise ValueError
            elif self.path == "/api/manejar":
                if del_agente:
                    porque = control_agente.porque_no()
                    if porque:            # sin permiso: rechazada (el agente se apaga al leer esto)
                        self._responder({"ok": False, "agente": porque,
                                         "enlace": puente.estado_enlace()})
                        return
                else:
                    humano("Tomaron el control manual: dejo de explorar.")
                vel = datos.get("vel", 35)
                if del_agente:            # tope aprendido en el simulador (AGENTE_VEL_TOPE en robot.conf)
                    vel = tope_agente(datos.get("dir"), vel)
                ok = puente.manejar(datos.get("dir"), vel)
                anotar_orden(datos.get("dir"), vel, "agente" if del_agente else "persona", ok)
            elif self.path == "/api/parar":
                if del_agente and control_agente.humano_manejando():
                    ok = True             # manda una persona: un STOP atrasado del agente no la frena
                elif del_agente:
                    ok = puente.parar("agente")
                else:
                    humano("Me detuvieron con STOP.")
                    ok = puente.parar("web")
                anotar_orden("STOP", 0, "agente" if del_agente else "persona", ok)
            elif self.path == "/api/mover":
                humano("Me movieron por distancia a mano: dejo de explorar.")
                ok = puente.mover_cm(datos.get("cm", 0), datos.get("vel", 45))
            elif self.path == "/api/accion":
                humano("Ajuste manual de los motores: dejo de explorar.")
                ok = puente.accion(datos.get("nombre", ""))
            elif self.path == "/api/agente":
                # modo Explorar: el agente maneja y el LIDAR hace el mapa 2D (servicio robot-mapeo)
                accion = datos.get("accion")
                if accion == "explorar":
                    error = porque_no_explorar()
                    if error:
                        self._responder({"ok": False, "error": error})
                        return
                    control_agente.permitir()
                    pedir_al_panel({"accion": "agente", "orden": "explorar",
                                    "nombre": str(datos.get("nombre", ""))[:40]})
                    ok = True
                elif accion == "detener":
                    control_agente.quitar("Exploración detenida desde la web.")
                    ok = puente.parar("web")
                    c = consola()
                    if c["panel"] and c.get("dueno") == "servicio":
                        pedir_al_panel({"accion": "agente", "orden": "detener"})
                else:
                    raise ValueError
            elif self.path == "/api/agente/latido":
                ok = control_agente.latido()    # False: el agente ya no tiene permiso
            elif self.path == "/api/enlace/reiniciar":
                puente.reiniciar_mediciones()
                ok = True
            elif self.path == "/api/mapeo" and datos.get("accion") in ("ubicar", "dejar_ubicar"):
                # ubicarse en un mapa 3D guardado (solo cámara; servicio robot-mapeo)
                c = consola()
                if not c["panel"] or c.get("dueno") != "servicio":
                    self._responder({"ok": False, "error": "Ubicarse en un mapa lo hace el servicio "
                                     "robot-mapeo, y no está atendiendo."})
                    return
                pedido = {"accion": datos["accion"]}
                if datos["accion"] == "ubicar":
                    base = str(datos.get("base", ""))
                    if not BASE_RE.match(base) or not base.startswith("mapa3d_"):
                        self._responder({"ok": False, "error": "Solo me puedo ubicar en un mapa 3D."})
                        return
                    if not c["mapeo_3d"]:
                        self._responder({"ok": False, "error": MAPEO_3D_APAGADO})
                        return
                    pedido["base"] = base
                pedir_al_panel(pedido)
                ok = True
            elif self.path == "/api/mapeo":
                accion = datos.get("accion")
                if accion not in ("mapear", "terminar"):
                    raise ValueError
                c = consola()
                if not c["panel"]:
                    self._responder({"ok": False, "error": SIN_MAPEO})
                    return
                pedido = {"accion": accion, "nombre": str(datos.get("nombre", ""))[:40]}
                if accion == "mapear":
                    servicio = c.get("dueno") == "servicio"     # el panel Tk solo hace 3D
                    # 3d = cámara, 2d = LIDAR, fusion = Cámara + LIDAR (solo el servicio robot-mapeo)
                    tipo = str(datos.get("tipo", "2d")).lower()
                    tipo = "3d" if not servicio else tipo if tipo in ("3d", "fusion") else "2d"
                    if tipo != "2d" and not c["mapeo_3d"]:
                        self._responder({"ok": False, "error": MAPEO_3D_APAGADO if servicio else PANEL_SOLO_3D})
                        return
                    pedido["tipo"] = tipo
                pedir_al_panel(pedido)
                ok = True
            elif self.path == "/api/lugar":
                nombre = str(datos.get("nombre", "")).strip()[:40]
                if not nombre:
                    self._responder({"ok": False, "error": "Falta el nombre del lugar."})
                    return
                if not consola()["panel"]:
                    self._responder({"ok": False, "error": SIN_MAPEO})
                    return
                pedir_al_panel({"accion": "lugar", "nombre": nombre})
                ok = True
            elif self.path == "/api/ir":
                self._responder({"ok": False, "error": "La navegación autónoma llega en la "
                                 "siguiente fase (necesita la ESP32 conectada y calibrada)."})
                return
            elif self.path == "/api/vista":
                # plano en vivo desde otro ángulo o como mapa de calor: mapa_web.py lo dibuja
                # mientras el pedido tenga menos de 3 s (la página lo repite mientras lo muestra)
                nums = {k: float(datos.get(k, d)) for k, d in
                        (("yaw", 90), ("pitch", 90), ("zoom", 1), ("W", 900), ("H", 600))}
                if not all(math.isfinite(v) for v in nums.values()):
                    raise ValueError
                lugares = [{"nombre": str(l.get("nombre", ""))[:40], "x": float(l["x"]),
                            "y": float(l["y"])} for l in (consola().get("lugares") or [])
                           if isinstance(l, dict) and "x" in l and "y" in l]
                pedido = {
                    "t": time.time(), "modo": "calor" if datos.get("modo") == "calor" else "real",
                    "yaw": nums["yaw"], "pitch": min(max(nums["pitch"], 5), 90),
                    "zoom": min(max(nums["zoom"], 0.2), 8), "W": int(nums["W"]), "H": int(nums["H"]),
                    "lugares": lugares}
                # encuadre fijo de la consola (px/m y centro x,y del mapa): opcional, solo números
                if datos.get("escala") is not None:
                    esc = float(datos["escala"])
                    if not math.isfinite(esc):
                        raise ValueError
                    pedido["escala"] = min(max(esc, 2.0), 2000.0)
                c = datos.get("centro")
                if isinstance(c, list) and len(c) == 2:
                    cx, cy = float(c[0]), float(c[1])
                    if not (math.isfinite(cx) and math.isfinite(cy)) or max(abs(cx), abs(cy)) > 10000:
                        raise ValueError
                    pedido["centro"] = [cx, cy]
                escribir_json(VISTA_PEDIDA, pedido)
                ok = True
            elif self.path == "/api/camara/encender":
                os.makedirs(os.path.dirname(PEDIDO_OJOS), exist_ok=True)
                open(PEDIDO_OJOS, "w").close()
                ok = estado_camara()["panel"]
            else:
                self.send_error(404)
                return
        except (ValueError, TypeError, KeyError):
            puente.parar("orden inválida")
            self._responder({"ok": False, "error": "orden inválida"}, codigo=400)
            return
        # "enlace": ok | lento (velocidad limitada) | caido (no se deja mover)
        self._responder({"ok": bool(ok), "enlace": puente.estado_enlace()})

    def _calibracion(self, datos):
        """POST /api/calibracion/<prueba> (pestaña CALIBRAR). Un dato mal puesto da su propio
        error y no frena los motores: no es una orden de manejo."""
        prueba = self.path.split("?")[0].rsplit("/", 1)[-1]
        try:
            if prueba == "medidas":
                return {"ok": True, "medidas": calibracion.guardar_medidas(datos.get("medidas"))}
            if prueba == "ruedas":
                if datos.get("fase") == "veredicto":
                    return dict(calibracion.veredicto_ruedas(datos.get("vio")), ok=True)
                if datos.get("en_el_aire") is not True:
                    return {"ok": False, "error": "Primero confirma que las ruedas están en el aire."}
                return calibracion.probar_ruedas()
            if prueba == "imu":
                return calibracion.probar_imu()
            if prueba == "enlace":
                segundos = float(datos.get("segundos", 30))
                if not math.isfinite(segundos):
                    raise ValueError("La duración no es un número.")
                segundos = min(max(segundos, 5.0), 120.0)
                if not calibracion.medir_enlace(segundos):
                    return {"ok": False, "error": "Ya se está midiendo el enlace."}
                return {"ok": True, "segundos": segundos}
        except ValueError as e:
            return {"ok": False, "error": str(e) or "Dato inválido."}
        except TypeError:
            return {"ok": False, "error": "Dato inválido."}
        return None

    def log_message(self, *_):
        pass


if __name__ == "__main__":
    conf = leer_conf()
    puerto = int(os.environ.get("ROBOT_WEB_PUERTO") or conf.get("PUERTO_WEB", 6395))
    # ESP_CLAVE_ORDENES: firma de las órdenes (firmware v3). En el entorno manda aunque esté vacía
    # (las pruebas la fijan para no usar la del robot.conf de verdad).
    clave = os.environ.get("ESP_CLAVE_ORDENES")
    if clave is None:
        clave = conf.get("ESP_CLAVE_ORDENES", "")
    puente = PuenteESP32(os.environ.get("ESP_PUERTO") or conf.get("ESP_PUERTO", "auto"),
                         transporte=os.environ.get("ESP_TRANSPORTE") or conf.get("ESP_TRANSPORTE", "wifi"),
                         esp_ip=os.environ.get("ESP_IP") or conf.get("ESP_IP", ""),
                         clave=clave.strip().strip("\"'"))
    calibracion = Calibracion(puente, CONF, puerto,
                              antes_de_mover=lambda: control_agente.quitar("Calibración: dejo de explorar."))
    escucha = (os.environ.get("ROBOT_WEB_ESCUCHA") or conf.get("WEB_ESCUCHA", "").strip().strip("\"'")
               or "127.0.0.1")
    ThreadingHTTPServer.daemon_threads = True
    ThreadingHTTPServer((escucha, puerto), Manejador).serve_forever()
