#!/usr/bin/env python3
"""Consola del Robot Delivery por URL, con clave, en el navegador del PC o del celular:
    http://IP-del-robot:6080

  /            la consola (comandos/consola_web/): Cockpit, Mapas, Salud, Calibrar, Ajustes
  /api/...     la API de los motores y del mapeo (robot_web.py, que solo escucha dentro de la Orin):
               este servicio la pasa tal cual, solo con la sesión iniciada
  /sistema/... salud de la Orin, redes WiFi, mapas (información, papelera, medir y calificar, grilla
               para el simulador), ajustes y clave
               (consola_sistema.py)
Con PANEL_URL_CLAVE=no en robot.conf abre sin clave (pruebas); si no, nada queda abierto sin la clave. Servicio de usuario robot-panel-url (lo instala
comandos/instalar_panel_url.sh).
  Clave:     panel_url clave
  Registro:  journalctl --user -u robot-panel-url -f
"""
import hashlib
import hmac
import http.client
import json
import os
import re
import fcntl
import secrets
import socket
import struct
import termios
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import asistente  # noqa: E402
import consola_sistema  # noqa: E402
import consola_wifi  # noqa: E402
import cosmos_piloto  # noqa: E402
import rutas_mapa  # noqa: E402
import entrenamiento  # noqa: E402

WEB = os.path.join(AQUI, "panel_url_web")
CONSOLA = os.path.join(AQUI, "consola_web")
FUENTES = {"fuente.ttf": "/usr/share/fonts/truetype/ubuntu/UbuntuSans[wdth,wght].ttf",
           "fuente-mono.ttf": "/usr/share/fonts/truetype/ubuntu/UbuntuSansMono[wght].ttf"}
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
CLAVE_JSON = os.path.join(os.path.dirname(CONF), "panel_url.json")
SESION_S = 12 * 3600
ITERACIONES = 200_000        # PBKDF2: ~0.3 s por intento en la Orin
ESPERA_FALLO_S = 1.0         # tras una clave equivocada (sin bloqueo: se puede volver a probar enseguida)
TIPOS = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8", ".svg": "image/svg+xml", ".png": "image/png",
         ".json": "application/json", ".ico": "image/x-icon", ".ttf": "font/ttf"}
SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
PROFUNDIDAD = os.path.join(SHM, "profundidad.jpg")   # la escribe vision/detector_objetos.py
MIRANDO_PROFUNDIDAD = os.path.join(SHM, "mirando_profundidad")   # mientras alguien mira: 30 fps
VISTA_JPG = os.path.join(SHM, "vista.jpg")                       # la cámara con recuadros (detector)
MIRANDO_CAMARA = os.path.join(SHM, "mirando_camara")             # mientras alguien mira: 30 fps
# Video al ritmo de la red: un cuadro nuevo sale solo cuando el anterior ya casi se entregó (cola de
# envío del socket, TIOCOUTQ). Por una WiFi lenta baja los fps, pero nunca se atrasa ni la llena.
COLA_MAX = 24 * 1024
# Calidad adaptable: si la red no alcanza (pocos fps y cuadros esperando), se baja la calidad y luego
# el tamaño para mantener los fps; con la red holgada se sube. (ancho, calidad JPEG); 0 = como viene.
NIVELES_VIDEO = [(0, 0), (640, 70), (480, 70), (480, 55), (360, 55), (240, 50)]
# Lo que dice la esquina del video en cada nivel (palabras, no píxeles: «240px» confundía; solo ASCII).
CALIDAD_VIDEO = ["calidad maxima", "calidad alta", "calidad alta", "calidad media - red lenta",
                 "calidad media - red lenta", "calidad baja - red muy lenta"]
FPS_META = 21            # con menos y cuadros esperando, se baja un nivel (el usuario pidió ~25 fps, 2026-12-23)
NIVEL_PISO = 3           # 480 px: más chico solo si ni así llega a FPS_MINIMO (la imagen se veía mal)
FPS_MINIMO = 10
CUADROS_EN_CAMINO = 3    # con 1 solo, los fps quedan en 1/retraso de la red (90 ms -> 11 fps)
VIDEO_FPS = os.path.join(SHM, "video_fps")          # último «fps nivel» enviado (diagnóstico)
LIDAR = os.path.join(SHM, "lidar.json")              # puntos del LIDAR en vivo (vision/mapa_web.py)
MAX_CUERPO_API = 65536       # la API de los motores acepta hasta esto
OPERADOR_S = 20              # una sesión con pedidos en estos segundos cuenta como operador conectado
# La consola solo carga lo suyo: nada de scripts de otros sitios ni dentro del HTML.
CSP = ("default-src 'self'; img-src 'self' blob: data:; style-src 'self' 'unsafe-inline'; "
       "script-src 'self'; connect-src 'self'; font-src 'self'; frame-ancestors 'none'; base-uri 'none'; "
       "form-action 'self'")


def log(msg):
    print(time.strftime("%H:%M:%S"), msg, flush=True)


def puerto_api():
    conf = leer_conf()
    return int(os.environ.get("ROBOT_WEB_PUERTO") or conf.get("PUERTO_WEB") or 6395)


def leer_conf():
    conf = {}
    try:
        with open(CONF, encoding="utf-8") as f:
            for linea in f:
                m = re.match(r"\s*([A-Z][A-Z0-9_]*)=(.*)", linea)
                if m:
                    conf[m.group(1)] = m.group(2).strip().strip('"').strip("'")
    except OSError:
        pass
    return conf


# ------------------------------------------------------------------ clave
def hash_clave(clave, sal, iteraciones=ITERACIONES):
    return hashlib.pbkdf2_hmac("sha256", clave.encode(), bytes.fromhex(sal), iteraciones).hex()


def guardar_clave(clave):
    sal = secrets.token_hex(16)
    datos = {"sal": sal, "iteraciones": ITERACIONES, "hash": hash_clave(clave, sal)}
    os.makedirs(os.path.dirname(CLAVE_JSON), exist_ok=True)
    tmp = CLAVE_JSON + ".tmp"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(datos, f)
    os.replace(tmp, CLAVE_JSON)


def clave_correcta(clave):
    try:
        with open(CLAVE_JSON) as f:
            d = json.load(f)
        return hmac.compare_digest(hash_clave(clave, d["sal"], d.get("iteraciones", ITERACIONES)), d["hash"])
    except (OSError, ValueError, KeyError):
        return False


def hay_clave():
    return os.path.exists(CLAVE_JSON)


def clave_nueva():
    """Fácil de dictar: 3 grupos de 4 (sin 0/O ni 1/l)."""
    letras = "abcdefghjkmnpqrstuvwxyz23456789"
    return "-".join("".join(secrets.choice(letras) for _ in range(4)) for _ in range(3))


sesiones = {}                 # token -> vence (monotonic)
vistos = {}                   # token -> último pedido (monotonic): operadores conectados
lock_sesiones = threading.Lock()


def sin_clave():
    """PANEL_URL_CLAVE=no en robot.conf: la consola abre directo, sin pedir clave (modo de pruebas)."""
    return leer_conf().get("PANEL_URL_CLAVE", "si").lower() in ("no", "0", "false", "off")


def sesion_valida(cabecera_cookie):
    m = re.search(r"(?:^|;\s*)rd_sesion=([A-Za-z0-9_\-]+)", cabecera_cookie or "")
    if not m:
        return False
    with lock_sesiones:
        ahora = time.monotonic()
        vence = sesiones.get(m.group(1))
        if vence is None or vence < ahora:
            sesiones.pop(m.group(1), None)
            vistos.pop(m.group(1), None)
            return False
        vistos[m.group(1)] = ahora
        return True


def operadores():
    with lock_sesiones:
        ahora = time.monotonic()
        for k in [k for k, v in vistos.items() if ahora - v > 3600]:
            del vistos[k]
        return sum(1 for v in vistos.values() if ahora - v < OPERADOR_S)


def pagina(nombre, **reemplazos):
    with open(os.path.join(WEB, nombre), encoding="utf-8") as f:
        texto = f.read()
    for k, v in reemplazos.items():
        texto = texto.replace("{{" + k + "}}", v)
    return texto.encode()


def esc(texto):
    return (texto.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
            .replace('"', "&quot;"))



_cv2 = None


def adaptar_cuadro(jpg, nivel, fps, calidad_txt):
    """El cuadro al tamaño y calidad del nivel, con «24 fps · calidad alta» en una esquina (None si no se puede)."""
    global _cv2
    ancho, calidad = nivel
    try:
        if _cv2 is None:
            import cv2
            cv2.setNumThreads(1)
            _cv2 = cv2
        import numpy as np
        img = _cv2.imdecode(np.frombuffer(jpg, np.uint8), _cv2.IMREAD_COLOR)
        if img is None:
            return None
        if ancho and img.shape[1] > ancho:
            img = _cv2.resize(img, (ancho, round(img.shape[0] * ancho / img.shape[1])), interpolation=_cv2.INTER_AREA)
        texto = f"{fps:.0f} fps - {calidad_txt}"   # OpenCV solo dibuja ASCII
        escala = 0.5 if img.shape[1] >= 600 else 0.4 if img.shape[1] >= 360 else 0.33
        y = img.shape[0] - 6
        _cv2.putText(img, texto, (6, y), _cv2.FONT_HERSHEY_SIMPLEX, escala, (0, 0, 0), 3, _cv2.LINE_AA)
        _cv2.putText(img, texto, (6, y), _cv2.FONT_HERSHEY_SIMPLEX, escala, (255, 255, 255), 1, _cv2.LINE_AA)
        ok, salida = _cv2.imencode(".jpg", img, [_cv2.IMWRITE_JPEG_QUALITY, calidad or 90])
        return salida.tobytes() if ok else None
    except Exception:          # sin OpenCV o un cuadro roto: va tal cual
        return None


def pocos_cuadros_en_cola(conexion):
    """Video (MJPEG): búfer de envío chico. Por una WiFi lenta el sistema juntaba segundos de cuadros
    viejos; con poco búfer la escritura espera y el siguiente cuadro que sale es el más nuevo."""
    try:
        conexion.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 192 * 1024)
    except OSError:
        pass

class Manejador(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "RobotDelivery"
    sys_version = ""

    def log_message(self, fmt, *args):
        pass

    def _enviar(self, codigo, cuerpo=b"", tipo="text/html; charset=utf-8", extra=None):
        self.send_response(codigo)
        self.send_header("Content-Type", tipo)
        self.send_header("Content-Length", str(len(cuerpo)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(cuerpo)

    def _json(self, datos, codigo=200):
        self._enviar(codigo, json.dumps(datos, ensure_ascii=False).encode(), "application/json")

    def _ir(self, destino, extra=None):
        self._enviar(303, b"", extra=dict({"Location": destino}, **(extra or {})))

    def _autorizado(self):
        if sin_clave():
            with lock_sesiones:
                vistos["abierta-" + self.client_address[0]] = time.monotonic()   # cuenta como operador
            return True
        return sesion_valida(self.headers.get("Cookie"))

    def _entrada(self, error=""):
        if not hay_clave():
            error = "Todavía no hay clave: en la Orin, escribe «panel_url clave»."
        aj = consola_sistema.ajustes()
        self._enviar(200, pagina("entrar.html", ERROR=esc(error), CLASE_ERROR="on" if error else "",
                                 NOMBRE=esc(aj["nombre"]), ACENTO=aj["acento"]))

    def do_HEAD(self):
        self.do_GET()

    def do_GET(self):
        ruta = self.path.split("?")[0]
        if ruta.startswith("/consola/"):
            return self._consola_estatico(ruta[len("/consola/"):])
        if ruta == "/favicon.ico":
            return self._consola_estatico("icono.svg")
        if ruta == "/salir":
            m = re.search(r"rd_sesion=([A-Za-z0-9_\-]+)", self.headers.get("Cookie") or "")
            if m:
                with lock_sesiones:
                    sesiones.pop(m.group(1), None)
            return self._ir("/", {"Set-Cookie": "rd_sesion=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict"})
        if ruta in ("/entrar", "/index.html"):          # la entrada vieja o un marcador: a la consola
            return self._ir("/")
        if not self._autorizado():
            if ruta.startswith(("/api/", "/sistema/")):
                return self._json({"error": "sesion"}, 401)
            return self._entrada()
        if ruta == "/":
            with open(os.path.join(CONSOLA, "index.html"), "rb") as f:
                return self._enviar(200, f.read(), extra={"Content-Security-Policy": CSP})
        if ruta == "/api/camara.mjpg" and self._camara_rapida():
            return self._mjpeg(VISTA_JPG, MIRANDO_CAMARA, "cámara")
        if ruta.startswith("/api/"):
            return self._proxy()
        if ruta.startswith("/sistema/"):
            return self._sistema_get(ruta[len("/sistema/"):])
        self._enviar(404, b"No existe.", "text/plain; charset=utf-8")

    def do_POST(self):
        ruta = self.path.split("?")[0]
        try:
            largo = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            largo = -1
        maximo = MAX_CUERPO_API if ruta.startswith(("/api/", "/sistema/")) else 4096
        if not 0 <= largo <= maximo:
            self.close_connection = True
            return self._enviar(413, b"Demasiado grande.", "text/plain; charset=utf-8")
        crudo = self.rfile.read(largo)
        cuerpo = crudo.decode(errors="replace")
        if ruta == "/entrar":
            if sin_clave():
                return self._ir("/")
            ip = self.client_address[0]
            ahora = time.monotonic()
            clave = (parse_qs(cuerpo).get("clave") or [""])[0].strip()   # el celular a veces agrega un espacio
            if hay_clave() and clave_correcta(clave):
                token = secrets.token_urlsafe(32)
                with lock_sesiones:
                    for k in [k for k, v in sesiones.items() if v < ahora]:
                        del sesiones[k]
                    sesiones[token] = time.monotonic() + SESION_S
                log(f"Entró {self.client_address[0]}.")
                return self._ir("/", {"Set-Cookie": f"rd_sesion={token}; Path=/; Max-Age={SESION_S}; "
                                                    "HttpOnly; SameSite=Strict"})
            log(f"Clave equivocada desde {ip}.")
            time.sleep(ESPERA_FALLO_S)
            return self._entrada("Clave incorrecta.")
        if not self._autorizado():
            return self._json({"error": "sesion"}, 401)
        if not self._mismo_origen():                  # otra página no puede mandar órdenes con tu sesión
            return self._json({"error": "origen"}, 403)
        if ruta.startswith("/api/"):
            return self._proxy(crudo)
        if ruta.startswith("/sistema/"):
            return self._sistema_post(ruta[len("/sistema/"):], cuerpo)
        self._json({"error": "no existe"}, 404)

    def _mismo_origen(self):
        origen = self.headers.get("Origin")
        if not origen or origen == "null":
            return not origen      # sin Origin (curl, navegadores viejos): vale; "null" no
        return re.sub(r"^https?://", "", origen) == self.headers.get("Host")

    # ---------------------------------------------------------------- consola
    def _consola_estatico(self, relativa):
        if relativa in FUENTES:
            ruta = FUENTES[relativa]
        else:
            relativa = os.path.normpath(relativa).lstrip("/")
            if relativa.startswith("..") or "/" in relativa or relativa == "index.html":
                return self._enviar(404, b"No existe.", "text/plain; charset=utf-8")
            ruta = os.path.join(CONSOLA, relativa)
        try:
            with open(ruta, "rb") as f:
                datos = f.read()
        except OSError:
            return self._enviar(404, b"No existe.", "text/plain; charset=utf-8")
        # la consola se actualiza con solo recargar; las fuentes no cambian
        cache = "max-age=604800" if relativa in FUENTES else "no-cache"
        self._enviar(200, datos, TIPOS.get(os.path.splitext(ruta)[1], "application/octet-stream"),
                     {"Cache-Control": cache})

    def _proxy(self, cuerpo=None):
        """Pasa el pedido a robot_web.py (127.0.0.1) y devuelve su respuesta; el video (MJPEG) se pasa
        cuadro a cuadro hasta que el navegador se va."""
        try:
            con = http.client.HTTPConnection("127.0.0.1", puerto_api(), timeout=60)
            cabeceras = {"Content-Type": "application/json"} if cuerpo is not None else {}
            con.request("POST" if cuerpo is not None else "GET", self.path, body=cuerpo, headers=cabeceras)
            r = con.getresponse()
        except OSError:
            return self._json({"ok": False, "error": "El servicio de motores (robot-web) no responde: "
                               "en la Orin, «start_robot»."}, 502)
        tipo = r.getheader("Content-Type") or "application/octet-stream"
        if tipo.startswith("multipart/"):
            pocos_cuadros_en_cola(self.connection)
            self.send_response(r.status)
            self.send_header("Content-Type", tipo)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            try:
                while True:
                    trozo = r.read1(65536)
                    if not trozo:
                        break
                    self.wfile.write(trozo)
                    self.wfile.flush()
            except OSError:
                pass
            finally:
                con.close()
            return
        try:
            datos = r.read()
        except OSError:
            datos = b""
        finally:
            con.close()
        extra = {k: r.getheader(k) for k in ("X-Vista-Ms", "X-Vista-Gpu", "X-Vista-Puntos") if r.getheader(k)}
        self._enviar(r.status, datos, tipo, extra)

    def _sistema_get(self, que):
        if que == "estado":
            try:
                edad_prof = round(time.time() - os.path.getmtime(PROFUNDIDAD), 1)
            except OSError:
                edad_prof = None
            return self._json(dict(consola_sistema.ajustes(), operadores=operadores(), profundidad_s=edad_prof))
        if que == "profundidad.mjpg":
            return self._profundidad()
        if que == "asistente":
            return self._json(asistente.estado())
        if que == "lidar":
            try:
                with open(LIDAR, encoding="utf-8") as f:
                    datos = json.load(f)
                datos["edad_s"] = round(time.time() - float(datos.get("t", 0)), 2)
                datos["vivo"] = datos["edad_s"] < 2.0
            except (OSError, ValueError, TypeError):
                datos = {"vivo": False, "puntos": []}
            return self._json(datos)
        if que == "salud":
            return self._json(consola_sistema.salud())
        if que == "plano.png":                       # plano limpio en vivo (vision/plano_limpio.py)
            try:
                with open(os.path.join(SHM, "plano_limpio.png"), "rb") as f:
                    return self._enviar(200, f.read(), "image/png", {"Cache-Control": "no-store"})
            except OSError:
                return self._enviar(404, b"No hay plano.", "text/plain; charset=utf-8")
        if que == "wifi":
            return self._json(consola_sistema.redes_wifi())
        if que == "wifi/buscar":
            return self._json(consola_wifi.buscar())
        if que == "cosmos/chat":
            return self._json(cosmos_piloto.estado())
        if que.startswith("recorrer/"):               # lugares y rutas de un mapa
            try:
                return self._json(dict(rutas_mapa.leer(que[9:]), ok=True))
            except rutas_mapa.Error as e:
                return self._json({"ok": False, "error": str(e)})
        if que == "wifi/estado":
            return self._json(dict(consola_wifi.estado(), ok=True))
        if que == "entrenamiento/registro":
            return self._json(entrenamiento.registro())
        if que == "entrenamiento/guardados":
            return self._json(entrenamiento.guardados())
        m = re.fullmatch(r"entrenamiento(?:/([a-z0-9_]+))?", que)     # /sistema/entrenamiento[/<mapa>]
        if m:
            return self._json(entrenamiento.estado(m.group(1)))
        if que.startswith("mapa/") and que.endswith("/grilla"):
            g = consola_sistema.grilla_mapa(que[len("mapa/"):-len("/grilla")])
            if g is None:
                return self._json({"error": "Ese mapa no existe."}, 404)
            return self._json(g, 200 if g.get("ok") else 409)
        if que.startswith("mapa/"):
            info = consola_sistema.info_mapa(que[len("mapa/"):])
            return self._json(info) if info else self._json({"error": "Ese mapa no existe."}, 404)
        self._json({"error": "no existe"}, 404)

    def _profundidad(self):
        """La profundidad de la cámara a color (MJPEG) mientras el navegador mire."""
        self._mjpeg(PROFUNDIDAD, MIRANDO_PROFUNDIDAD, "profundidad")

    @staticmethod
    def _marcar(marca):
        try:
            with open(marca, "a"):
                os.utime(marca)
        except OSError:
            pass

    def _camara_rapida(self):
        """True si el detector da vista.jpg (el video a 30 fps); si no, el video va por robot_web."""
        self._marcar(MIRANDO_CAMARA)
        limite = time.monotonic() + 1.5
        while time.monotonic() < limite:
            try:
                if time.time() - os.path.getmtime(VISTA_JPG) < 0.5:
                    return True
            except OSError:
                pass
            time.sleep(0.05)
        return False

    def _en_cola(self):
        """Bytes del video que el socket todavía no entregó al navegador."""
        try:
            return struct.unpack("i", fcntl.ioctl(self.connection.fileno(), termios.TIOCOUTQ, b"\0" * 4))[0]
        except OSError:
            return 0

    def _mjpeg(self, archivo, marca, nombre):
        """MJPEG con el cuadro más nuevo de `archivo`, al ritmo que aguante la red."""
        pocos_cuadros_en_cola(self.connection)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=cuadro")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        ultimo, quieto, t_marca = 0.0, time.monotonic(), 0.0
        t0, enviados = time.monotonic(), 0
        nivel, t_eval, n_eval, espero, holgado, fps = 1, time.monotonic(), 0, False, 0, 0.0   # arranca nítido (640)
        cola_max = COLA_MAX              # hasta ~un cuadro sin entregar (un cuadro nítido pesa ~45 KB)
        try:
            while time.monotonic() - quieto < 30:        # 30 s sin cuadros nuevos: se corta
                if time.time() - t_marca > 1.0:          # «alguien mira»: el detector lo da a 30 fps
                    t_marca = time.time()
                    self._marcar(marca)
                try:
                    mt = os.path.getmtime(archivo)
                except OSError:
                    mt = 0.0
                ahora = time.monotonic()
                if ahora - t_eval >= 1.0:              # cada segundo: ¿la red alcanza?
                    fps = n_eval / (ahora - t_eval)
                    if (fps < (FPS_META if nivel < NIVEL_PISO else FPS_MINIMO) and espero
                            and nivel < len(NIVELES_VIDEO) - 1):
                        nivel, holgado = nivel + 1, 0
                    elif fps >= FPS_META - 3 and (not espero or nivel > NIVEL_PISO):
                        holgado += 1
                        if holgado >= 2 and nivel > 0:
                            nivel, holgado = nivel - 1, 0
                    else:
                        holgado = 0
                    t_eval, n_eval, espero = ahora, 0, False
                    try:
                        with open(VIDEO_FPS, "w") as f:
                            f.write(f"{self.client_address[0]} {fps:.0f} {nivel}\n")
                    except OSError:
                        pass
                cola = self._en_cola()
                if mt and mt != ultimo and cola >= cola_max:
                    espero = True                      # hay cuadro nuevo pero la red no lo deja salir
                if mt and mt != ultimo and cola < cola_max:
                    try:
                        with open(archivo, "rb") as f:
                            jpg = f.read()
                    except OSError:
                        jpg = b""
                    if jpg:
                        jpg = adaptar_cuadro(jpg, NIVELES_VIDEO[nivel], fps, CALIDAD_VIDEO[nivel]) or jpg
                        n_eval += 1
                        cola_max = max(COLA_MAX, min(CUADROS_EN_CAMINO * len(jpg), 160 * 1024))
                        ultimo, quieto = mt, time.monotonic()
                        self.wfile.write(b"--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                                         str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                        self.wfile.flush()
                        enviados += 1
                time.sleep(0.005)
        except OSError:
            pass
        dur = time.monotonic() - t0
        if dur > 5:
            log(f"Video ({nombre}) a {self.client_address[0]}: {enviados} cuadros en {dur:.0f} s "
                f"({enviados / dur:.1f} fps)")

    def _respuesta_por_trozos(self, trozos):
        """Texto que va llegando (la respuesta de Cosmos palabra a palabra): sin largo, hasta cerrar."""
        self.send_response(200)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        try:
            for trozo in trozos:
                self.wfile.write(trozo.encode("utf-8"))
                self.wfile.flush()
        except OSError:
            pass

    def _sistema_post(self, que, cuerpo):
        try:
            datos = json.loads(cuerpo or "{}")
            if not isinstance(datos, dict):
                raise ValueError
        except ValueError:
            return self._json({"ok": False, "error": "Datos inválidos."}, 400)
        if que in ("asistente/encender", "asistente/apagar"):
            ok, texto = (asistente.encender if que.endswith("encender") else asistente.apagar)()
            if ok:
                log(f"Asistente: {texto} (desde {self.client_address[0]}).")
            return self._json({"ok": ok, "texto" if ok else "error": texto, "estado": asistente.estado()})
        if que == "asistente/preguntar":
            pregunta = str(datos.get("pregunta", "")).strip()[:500]
            if not pregunta:
                return self._json({"ok": False, "error": "Escribe una pregunta."})
            return self._respuesta_por_trozos(asistente.preguntar(pregunta, datos.get("historial")))
        if que == "ajustes":
            try:
                return self._json({"ok": True, "ajustes": consola_sistema.guardar_ajustes(datos)})
            except ValueError as e:
                return self._json({"ok": False, "error": str(e)})
        if que == "cosmos/enviar":
            error = cosmos_piloto.enviar(datos.get("texto"), datos.get("mapa"))
            return self._json({"ok": False, "error": error} if error else {"ok": True})
        if que == "cosmos/cortar":
            return self._json({"ok": True, "corto": cosmos_piloto.cortar()})
        if que == "mision":                           # botones «Ir» y «Empezar» de Mapas
            ok, texto = cosmos_piloto.lanzar(str(datos.get("base", "")), datos.get("destino"), datos.get("veces", 1),
                                             datos.get("ida_vuelta") is True, datos.get("pose"))
            if ok:
                log(f"Misión: {texto} (desde {self.client_address[0]}).")
            return self._json({"ok": ok, "texto" if ok else "error": texto})
        if que == "recorrer":
            base, nombre = str(datos.get("base", "")), datos.get("nombre")
            try:
                texto = {"lugar": lambda: rutas_mapa.poner_lugar(base, nombre, datos.get("x"), datos.get("y")),
                         "quitar_lugar": lambda: rutas_mapa.quitar_lugar(base, nombre),
                         "ruta": lambda: rutas_mapa.poner_ruta(base, nombre, datos.get("paradas")),
                         "quitar_ruta": lambda: rutas_mapa.quitar_ruta(base, nombre)}[datos.get("accion")]()
            except rutas_mapa.Error as e:
                return self._json({"ok": False, "error": str(e)})
            except (KeyError, TypeError, ValueError):
                return self._json({"ok": False, "error": "Datos inválidos."}, 400)
            return self._json(dict(rutas_mapa.leer(base), ok=True, texto=texto))
        if que == "wifi/conectar":
            error = consola_wifi.conectar(datos.get("ssid"), datos.get("clave", ""), datos.get("oculta"))
            if not error:
                log(f"WiFi: conectar a «{datos.get('ssid')}» (desde {self.client_address[0]}).")
            return self._json({"ok": False, "error": error} if error else {"ok": True})
        if que == "clave":
            actual, nueva = str(datos.get("actual", "")), str(datos.get("nueva", ""))
            if not clave_correcta(actual):
                time.sleep(ESPERA_FALLO_S)
                return self._json({"ok": False, "error": "La clave actual no es esa."})
            if len(nueva) < 8 or len(nueva) > 128:
                return self._json({"ok": False, "error": "La clave nueva debe tener entre 8 y 128 caracteres."})
            guardar_clave(nueva)
            log(f"Clave cambiada desde {self.client_address[0]}.")
            return self._json({"ok": True})
        if que == "entrenamiento":
            accion = datos.get("accion")
            if accion == "empezar":
                error = entrenamiento.empezar(str(datos.get("mapa", "")), str(datos.get("nivel", "normal")))
                if not error:
                    log(f"Entrenamiento en el simulador: {datos.get('mapa')} ({datos.get('nivel')}) desde {self.client_address[0]}.")
                return self._json({"ok": error is None, "error": error} if error else {"ok": True})
            if accion == "cancelar":
                return self._json({"ok": entrenamiento.cancelar()})
            if accion == "guardar":
                ok, texto, gid = entrenamiento.guardar(str(datos.get("mapa", "")), datos.get("nombre", ""))
                return self._json({"ok": ok, "texto" if ok else "error": texto, "id": gid})
            if accion == "enlazar":
                ok, texto, estado = entrenamiento.enlazar(str(datos.get("id", "")), datos.get("ruedas_en_el_aire"))
                if ok:
                    log(f"Entrenamiento guardado {datos.get('id')}: {estado} (desde {self.client_address[0]}).")
                return self._json({"ok": ok, "texto" if ok else "error": texto, "estado": estado})
            if accion == "cancelar_envio":
                ok, texto = entrenamiento.cancelar_envio(str(datos.get("id", "")))
                return self._json({"ok": ok, "texto" if ok else "error": texto})
            if accion in ("aplicar", "deshacer"):
                if accion == "aplicar":
                    ok, texto = entrenamiento.aplicar(str(datos.get("mapa", "")), datos.get("ruedas_en_el_aire"))
                else:
                    ok, texto = entrenamiento.deshacer()
                if ok:
                    log(f"Entrenamiento: {accion} ({datos.get('mapa', '')}) desde {self.client_address[0]}: {texto}")
                return self._json({"ok": ok, "texto" if ok else "error": texto})
            return self._json({"ok": False, "error": "Acción desconocida."}, 400)
        m = re.fullmatch(r"mapa/([a-z0-9_]+)/borrar", que)
        if m:
            ok, texto = consola_sistema.borrar_mapa(m.group(1))
            if ok:
                log(f"Mapa {m.group(1)} a la papelera (desde {self.client_address[0]}).")
            return self._json({"ok": ok, "texto" if ok else "error": texto})
        m = re.fullmatch(r"mapa/([a-z0-9_]+)/medir", que)
        if m:
            return self._json(consola_sistema.medir_mapa(m.group(1)))
        self._json({"error": "no existe"}, 404)

class Servidor(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "clave":
        import getpass
        if len(sys.argv) > 2 and sys.argv[2] == "--generar":
            c = clave_nueva()
            guardar_clave(c)
            print(f"Clave del panel por URL: {c}")
            return
        c1 = getpass.getpass("Clave nueva para entrar al panel por URL (mínimo 8 caracteres): ")
        if len(c1) < 8:
            sys.exit("Muy corta: usa 8 caracteres o más.")
        if getpass.getpass("Repítela: ") != c1:
            sys.exit("No coinciden: no cambié nada.")
        guardar_clave(c1)
        print("✓ Clave guardada. Los navegadores que ya estaban dentro siguen hasta cerrar sesión.")
        return
    conf = leer_conf()
    puerto = int(os.environ.get("PANEL_URL_PUERTO") or conf.get("PANEL_URL_PUERTO") or 6080)
    servidor = Servidor(("0.0.0.0", puerto), Manejador)
    entrenamiento.iniciar_vigilante()   # enlaza solo el entrenamiento pendiente cuando la ESP32 vuelve
    modo = "SIN pedir clave (PANEL_URL_CLAVE=no)" if sin_clave() else \
        ("con clave" if hay_clave() else "SIN clave creada")
    log(f"Consola en el puerto {puerto} ({modo}).")
    threading.Thread(target=asistente.vigilar, daemon=True).start()   # apaga Cosmos si nadie lo usa
    servidor.serve_forever()


if __name__ == "__main__":
    main()
