#!/usr/bin/env python3
"""Servicio de mapeo del Robot Delivery, sin ventana: con él la app web mapea sola.

Hace lo de la página MAPEAR del panel Tk, sin pantalla ni ssh:
  2D  LIDAR YDLIDAR + slam_toolbox + plano en vivo con mapa de calor (liviano; el de siempre)
  3D  cámara Orbbec + RTAB-Map + detector YOLO + plano en vivo (igual que el panel). Apagado:
      gasta casi 3 veces la RAM y la CPU del 2D; solo con MAPEO_3D=si en robot.conf.
Usa el contrato de /dev/shm/panel_slam/ del panel (ver CLAUDE.md): atiende pedidos/*.json
(mapear con "tipo" 2d|3d, terminar, lugar, agente explorar|detener) y pedido_ojos, y escribe
estado.json con "dueno": "servicio".
Explorar: el agente (navegacion/agente_ros.py) maneja solo con el LIDAR mientras se hace el mapa
2D (si no había mapeo, lo empieza). robot_web.py solo le obedece con el permiso que da EXPLORAR y
que quita cualquier orden de una persona; al terminar el mapa o al detener el servicio, se apaga.
Nunca manda a la vez que el panel: si el panel Tk está abierto se queda quieto y atiende el
panel; cuando se cierra, atiende él. abrir_panel no abre el panel mientras esto mapea.
Los comandos de ROS, las rutas y la medición de calidad salen de slam_control_panel.py, así
que el mapeo 3D es el mismo del panel.
Mapas: 3D en mapas/3d (como el panel); 2D en mapas/2d/mapa2d_AAAAMMDD_HHMMSS{.pgm,.yaml,
_info.json,_plano.png,_plano.json}.

Servicio de usuario:  systemctl --user status robot-mapeo · journalctl --user -u robot-mapeo -f
A mano (con el servicio detenido):  python3 robot_mapeo.py
"""
import glob
import math
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import urllib.request
from datetime import datetime

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)
import slam_control_panel as P  # noqa: E402  (comandos, rutas y calidad; no abre ventanas)

PANEL = os.path.join(RAIZ, "slam_control_panel.py")
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
MAPS_2D_DIR = os.environ.get("ROBOT_MAPAS_2D") or os.path.join(P.MAPS_DIR, "2d")   # otra solo en pruebas
# El LIDAR se busca por su chip (CP2102 de Silicon Labs), nunca como /dev/ttyUSB0 a ciegas: la
# ESP32 enchufada por USB (chip CH340/CH341) también aparece como /dev/ttyUSB*.
LIDAR_CMD = "ros2 launch slam_toolbox_bringup bringup_launch.py serial_port:={puerto}"
# Solo pruebas (navegacion/probar_explorar.py): sin LIDAR, el /scan lo da navegacion/sim_lidar.py.
# Nunca en el dominio ROS 0, que es el del robot.
LIDAR_SIMULADO = (os.environ.get("LIDAR_SIMULADO") == "1"
                  and os.environ.get("ROS_DOMAIN_ID", "0") not in ("", "0"))
LIDAR_SIM_CMD = "ros2 launch slam_toolbox_bringup bringup_launch.py lidar:=false"
# Mapeo «Cámara + LIDAR» (pedido con tipo "fusion"; es un mapa 3D, con "sensores": "camara+lidar"): el
# LIDAR da la odometría (icp_odometry, sin slam_toolbox: no se pierde al girar ni con paredes lisas)
# y RTAB-Map junta la cámara (nube a color, objetos, cierres de ciclo por imagen) con el /scan
# (plano 2D de 360°). Dónde va la cámara respecto del centro del robot: CAMARA_X (adelante),
# CAMARA_Y (izquierda), CAMARA_Z (arriba), en m, y CAMARA_CABECEO_GRADOS (+ = mira hacia abajo).
LIDAR_ODOM_CMD = ("ros2 launch slam_toolbox_bringup bringup_launch.py serial_port:={puerto} slam:=false "
                  "camara:=true camara_x:={x} camara_y:={y} camara_z:={z} camara_cabeceo:={cab}")
RTABMAP_FUSION_CMD = (
    "ros2 launch rtabmap_launch rtabmap.launch.py"
    " rgb_topic:=/camera/color/image_raw depth_topic:=/camera/depth/image_raw"
    " camera_info_topic:=/camera/color/camera_info frame_id:=base_footprint"
    " rgbd_sync:=true approx_rgbd_sync:=true approx_sync_max_interval:=0.05"
    " visual_odometry:=false icp_odometry:=false odom_topic:=/odom"
    " subscribe_scan:=true scan_topic:=/scan approx_sync:=true"
    " rtabmap_viz:=false rviz:=false database_path:={db} sigterm_timeout:=30 sigkill_timeout:=10"
    " args:='--Reg/Strategy 1 --Reg/Force3DoF true --Grid/Sensor 2 --Grid/RangeMax 6 --Grid/RayTracing true"
    " --RGBD/NeighborLinkRefining true --Icp/VoxelSize 0.05 --Icp/PointToPlane true"
    " --Icp/MaxCorrespondenceDistance 0.15'")
# icp_odometry: «Odom: ratio=0.6…» (parte de los puntos que calzan; 0 = perdido) -> calidad 0-100
ICP_ODOM_RE = re.compile(r"Odom: ratio=([\d.]+)")
AGENTE_PY = os.path.join(RAIZ, "navegacion", "agente_ros.py")
AGENTE_CMD = f"python3 {AGENTE_PY}"
AGENTE_PATRON = "navegacion/agente_ros.py"
# Sin LIDAR, Explorar maneja con la cámara de profundidad mientras se hace el mapa 3D
AGENTE_CAM_CMD = f"python3 {os.path.join(RAIZ, 'navegacion', 'explorar_camara.py')}"
AGENTE_CAM_PATRON = "navegacion/explorar_camara.py"
# Misión: recorrer un mapa guardado (navegacion/mision.py)
MISION_PATRON = "navegacion/mision.py"
MISION_PLAN = os.path.join(P.SHM_DIR, "mision_plan.json")
MISION_JSON = os.path.join(P.SHM_DIR, "mision.json")
MISION_CMD = f"python3 {os.path.join(RAIZ, 'navegacion', 'mision.py')} --plan {MISION_PLAN}"
# Odometría de las ruedas + IMU para RTAB-Map: no se pierde frente a paredes lisas ni al girar. RTAB-Map la corrige
# con las imágenes (NeighborLinkRefining y cierres). Sin ESP32 o sin IMU se usa la odometría visual de antes.
RUEDAS_CMD = f"python3 {os.path.join(RAIZ, 'navegacion', 'odometria_ruedas.py')}"
RUEDAS_PATRON = "navegacion/odometria_ruedas.py"
RTABMAP_RUEDAS_CMD = (P.RTABMAP_CMD.replace("visual_odometry:=true", "visual_odometry:=false odom_frame_id:=odom"
                                            " odom_tf_linear_variance:=0.002 odom_tf_angular_variance:=0.005")
                      + " args:='--RGBD/NeighborLinkRefining true --Reg/Force3DoF true --RGBD/ProximityBySpace true"
                        " --RGBD/LinearUpdate 0.05 --RGBD/AngularUpdate 0.05 --Vis/MinInliers 15"
                        " --RGBD/OptimizeMaxError 3.0{extra}'")


def ruedas_listas():
    """¿La ESP32 responde y tiene IMU? (para usar sus ruedas como odometría)"""
    if (leer_conf().get("ODOMETRIA_RUEDAS", "si")).lower() in ("no", "0", "off"):
        return False
    try:
        with urllib.request.urlopen(P.MOTORES_URL + "/api/motores", timeout=2) as r:
            m = json.loads(r.read() or b"{}")
        t = m.get("telemetria") or {}
        return bool(m.get("conectada") and t.get("imuOk") and "odoIzq" in t)
    except (OSError, ValueError):
        return False
AGENTE_JSON = os.path.join(P.SHM_DIR, "agente.json")
LIDAR_FALLO_RE = re.compile(r"Failed to check the lidar|Device Failed|ydlidar_ros2_driver_node-\d+\]: "
                            r"process has (finished|died)")
# save_map_timeout: map_saver espera 2 s por defecto a recibir /map, y con la Orin cargada no alcanza
GUARDAR_2D_CMD = ("ros2 run nav2_map_server map_saver_cli -f {destino} "
                  "--ros-args -p save_map_timeout:=10.0")
PLANO_JSON = P.PLANO_VIVO[1]
CICLO_S = 0.3              # cada cuánto atiende pedidos y escribe el estado
ESPERA_CAMARA_S = 25       # la cámara tiene este tiempo para arrancar (se reintenta una vez)
ESPERA_MAPA_2D_S = 25      # el LIDAR tiene este tiempo para dar el primer mapa
RAM_MIN_PLANO_GPU_GB = 1.5 # menos RAM libre al empezar un mapeo 2D -> el plano en vivo va en la CPU
                           # (VISTA_SIN_GPU=1: ~0.35 GB menos, pero ~1 s de CPU por dibujo)
HITOS_AREA = (5, 10, 25, 50, 100, 200, 400)      # m² mapeados que la guía celebra (2D)
NIVEL = {P.CIAN: "info", P.ACERO: "info", P.LIMA: "ok", P.AMBAR: "aviso", P.ROJO: "error"}
CLAVES_3D = ("detector", "plano", "rtabmap", "ruedas", "camera")
# Reconocer dónde está (solo cámara; ver vision/lugares_comun.py):
#   fase 1  al guardar un 3D, lugares_datos.py saca de la .db los cuadros con su pose para entrenar
#           (siempre: ~3 s); con GRABAR_DATASET=si en robot.conf, además grabador_lugares.py graba
#           durante el mapeo cuadros con la pose en vivo y la orden de manejo
#   fases 0 y 4  pedido «ubicar» {base}: cámara + RTAB-Map en modo localización sobre una COPIA de
#           la .db (el mapa no se toca) + vision/ubicacion.py (RTAB-Map y la red de lugares,
#           híbrido) -> ubicacion.json; «dejar_ubicar» lo apaga
VENV_PY = f"{P.VISION_DIR}/.venv/bin/python"
GRABADOR_CMD = f"{VENV_PY} {P.VISION_DIR}/grabador_lugares.py --base {{base}}"
UBICACION_CMD = f"{VENV_PY} {P.VISION_DIR}/ubicacion.py --base {{base}}"
LUGARES_DATOS = [VENV_PY, os.path.join(P.VISION_DIR, "lugares_datos.py")]
PATRONES_LUGARES = ["vision/grabador_lugares.py", "vision/ubicacion.py"]
UBICAR_DIR = os.path.join(os.environ.get("PANEL_SLAM_CACHE") or os.path.expanduser("~/.cache/panel_slam"),
                          "ubicar")              # la copia de la .db con que trabaja RTAB-Map
UBICACION_JSON = os.path.join(P.SHM_DIR, "ubicacion.json")
BASE_3D_RE = re.compile(r"^mapa3d_\d{8}_\d{6}$")
CLAVES_2D = ("plano", "lidar")


def log(msg):
    print(msg, flush=True)


def leer_conf():
    conf = {}
    try:
        with open(CONF, encoding="utf-8") as f:
            for linea in f:
                m = re.match(r'\s*([A-Z][A-Z0-9_]*)=(.*)', linea)
                if m:
                    conf[m.group(1)] = m.group(2).strip().strip('"').strip("'")
    except OSError:
        pass
    return conf


# Medido el 2026-12-04 en esta Orin (cámara imitada con cuadros reales, LIDAR simulado): el mapeo
# 3D (RTAB-Map + odometría visual + detector YOLO + plano) le quita al sistema ~1.3 GB de RAM y usa
# 1.5 núcleos; el 2D (slam_toolbox + icp_odometry + plano), ~0.5 GB y medio núcleo. Por eso el 3D
# va apagado y solo se enciende con MAPEO_3D=si en robot.conf (los mapas 3D guardados se siguen
# viendo en MAPAS). Mismo texto en robot_web.py.
MAPEO_3D_APAGADO = ("El mapeo 3D está apagado: gasta casi 3 veces la RAM y la CPU del 2D (~1.3 GB "
                    "y 1.5 núcleos). Si de verdad lo necesitas, pon MAPEO_3D=si en "
                    "~/.config/robot_delivery/robot.conf.")


def conf_camara():
    """Posición de la cámara para el mapeo Cámara + LIDAR (valores raros -> los de por defecto)."""
    conf = leer_conf()

    def num(clave, defecto, lo, hi):
        try:
            v = float(conf.get(clave, defecto))
        except ValueError:
            return defecto
        return v if lo <= v <= hi else defecto
    return {"x": num("CAMARA_X", 0.0, -1, 1), "y": num("CAMARA_Y", 0.0, -1, 1),
            "z": num("CAMARA_Z", 0.25, 0, 2),
            "cab": round(math.radians(num("CAMARA_CABECEO_GRADOS", 0.0, -45, 45)), 4)}


def grabar_dataset():
    return leer_conf().get("GRABAR_DATASET", "no").lower() in ("si", "sí", "1", "true", "yes")


def ubicacion_actual():
    """Lo esencial de ubicacion.json (si tiene menos de 3 s)."""
    u = P.leer_json(UBICACION_JSON, {}) or {}
    if time.time() - float(u.get("t", 0)) > 3:
        return None
    return {k: u.get(k) for k in ("estado", "fuente", "pose", "texto", "modo", "acuerdo_m")}


def mapeo_3d_permitido():
    return leer_conf().get("MAPEO_3D", "no").lower() in ("si", "sí", "1", "true", "yes")


def panel_abierto():
    """True si el panel Tk está corriendo (entonces atiende él y este servicio espera)."""
    r = subprocess.run(["pgrep", "-u", str(os.getuid()), "-f", f"^(/usr/bin/)?python3 {PANEL}$"],
                       capture_output=True)
    return r.returncode == 0


def puerto_lidar():
    """Ruta estable del YDLIDAR (/dev/serial/by-id/...CP2102...) o None si no está."""
    if LIDAR_SIMULADO:
        return "simulado"
    for ruta in sorted(glob.glob("/dev/serial/by-id/*")):
        nombre = os.path.basename(ruta).lower()
        if "silicon_labs" in nombre or "cp210" in nombre:
            return ruta
    return None


def ram_libre_gb():
    try:
        with open("/proc/meminfo") as f:
            for linea in f:
                if linea.startswith("MemAvailable:"):
                    return int(linea.split()[1]) / 1048576
    except OSError:
        pass
    return 0.0


def parar_motores():
    """STOP a los motores por robot_web.py en nombre del agente (si una persona está manejando,
    robot_web.py no la frena)."""
    try:
        pedido = urllib.request.Request(P.MOTORES_URL + "/api/parar", b'{"origen": "agente"}',
                                        {"Content-Type": "application/json"})
        with urllib.request.urlopen(pedido, timeout=1):
            pass
    except OSError:
        pass                     # sin robot-web: el hombre muerto del puente y la ESP32 frenan


def borrar(*rutas):
    for r in rutas:
        try:
            os.remove(r)
        except OSError:
            pass


class Voz:
    """Guía hablada por el bafle (voz_robot.py, Piper), igual que el panel."""

    def __init__(self, activa):
        self.activa = activa
        self.proc = None
        self.lock = threading.Lock()

    def decir(self, texto, urgente=False):
        if not self.activa:
            return
        with self.lock:
            if self.proc is None or self.proc.poll() is not None:
                if not os.path.exists(P.VOZ_CMD[1]):
                    return
                env = dict(os.environ, XDG_RUNTIME_DIR=os.environ.get(
                    "XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}"))
                self.proc = subprocess.Popen(P.VOZ_CMD, stdin=subprocess.PIPE,
                                             stdout=subprocess.DEVNULL,
                                             stderr=subprocess.DEVNULL, text=True, env=env)
            try:
                if urgente:
                    self.proc.stdin.write("!callar\n")
                self.proc.stdin.write(texto.replace("\n", " ") + "\n")
                self.proc.stdin.flush()
            except (BrokenPipeError, OSError):
                self.proc = None

    def cerrar(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()


class Mapeo:
    def __init__(self):
        conf = leer_conf()
        voz = os.environ.get("VOZ_GUIA") or conf.get("VOZ_GUIA", "si")   # robot.conf; "no" la calla
        self.voz = Voz(voz.lower() not in ("no", "0", "false"))
        self.lock = threading.RLock()
        self.procs = {}                 # clave -> Popen (en su propio grupo de procesos)
        self.esperados = set()          # claves que se están cerrando a propósito
        self.camara_lista = False
        self.ojos_encendiendo = False   # la cámara + detector se están encendiendo (pedido_ojos)
        self.sesion = None              # {"tipo", "base", "db", "nombre", "inicio", ...}
        self.guardando = False
        self.respuesta = None
        self.activo = False             # True: atiende la web (el panel Tk está cerrado)
        self.saliendo = False
        self.ult_log = {}
        self.guia = {"activa": False, "texto": None, "nivel": "info", "t": 0.0, "avisos": {}}
        self._conectados = (0.0, False, False)
        self.lidar_fallo = None         # texto si el driver del LIDAR se rindió en esta sesión
        self.agente_desde = None        # time.time() en que empezó a explorar
        self.agente_aviso = None        # último estado del agente que se dijo en voz alta
        self.ubic = None                # {"base", "db", "inicio"}: ubicándose en un mapa guardado

    # ------------------------------------------------------------ procesos
    def vivo(self, clave):
        p = self.procs.get(clave)
        return p is not None and p.poll() is None

    def lanzar(self, clave, cmd, msg):
        log(msg)
        p = P.run_shell(cmd)
        self.procs[clave] = p
        self.esperados.discard(clave)
        threading.Thread(target=self._leer, args=(clave, p), daemon=True).start()
        return p

    def parar(self, clave, espera=8.0):
        """Ctrl+C ordenado al grupo; si no responde, se fuerza (bloquea: usar en hilos)."""
        p = self.procs.get(clave)
        if p is None:
            return
        self.esperados.add(clave)
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                p.wait(espera)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                p.wait()
        self.procs[clave] = None
        if clave == "camera":
            self.camara_lista = False

    def _leer(self, clave, p):
        try:
            for linea in p.stdout:
                self._linea(clave, linea.rstrip("\n"))
        except (ValueError, OSError):
            pass

    def _linea(self, clave, linea):
        if not linea.strip():
            return
        if clave == "camera" and P.CAMERA_READY_RE.search(linea):
            self.camara_lista = True
        if clave == "lidar" and LIDAR_FALLO_RE.search(linea) and clave not in self.esperados:
            self.lidar_fallo = self.lidar_fallo or linea
        m = ICP_ODOM_RE.search(linea) if clave == "lidar" and self.sesion and self.sesion.get("fusion") else None
        if m:      # Cámara + LIDAR: la calidad de la ubicación es la del ICP
            self.guia["q"] = int(min(1.0, float(m.group(1)) / 0.3) * 100)
            self.guia["q_t"] = time.monotonic()
            return
        m = P.ODOM_RE.search(linea)
        if m:
            self.guia["q"], self.guia["q_t"] = int(m.group(1)), time.monotonic()
            return
        m = P.RTABMAP_NODES_RE.search(linea)
        if m:
            nodos = int(m.group(1))
            if nodos > self.guia.get("nodos", 0):
                self.guia["nodos"], self.guia["nodos_t"] = nodos, time.monotonic()
            return
        if P.DETECTOR_STATE_RE.search(linea) or any(n in linea for n in P.NOISE):
            return
        ahora = time.monotonic()
        k = re.sub(r"[\d.]+", "#", linea)[:90]
        if ahora - self.ult_log.get(k, -1e9) < P.THROTTLE_S:
            return
        if len(self.ult_log) > 5000:
            self.ult_log.clear()
        self.ult_log[k] = ahora
        log(f"[{clave}] {linea}")

    def conectados(self):
        """(cámara, LIDAR) conectados; se revisa como mucho cada 2 s."""
        t, cam, lidar = self._conectados
        if time.monotonic() - t > 2:
            cam, lidar = P.camara_conectada(), puerto_lidar() is not None
            self._conectados = (time.monotonic(), cam, lidar)
        return cam, lidar

    def ocupado(self):
        return bool(self.sesion or self.guardando or self.ubic)

    def principal(self):
        """El proceso que hace el mapa en la sesión actual."""
        if not self.sesion:
            return None
        return "rtabmap" if self.sesion["tipo"] == "3d" else "lidar"

    # ------------------------------------------------------------ cámara y detector
    def encender_camara(self):
        if self.vivo("camera"):
            return True
        if not P.camara_conectada():
            return False
        P.kill_patterns(["astra_camera_node"])
        self.camara_lista = False
        self.lanzar("camera", P.CAMERA_CMD, "Encendiendo la cámara Orbbec Astra Pro…")
        return True

    def esperar_camara(self):
        """Bloquea hasta que la cámara está lista (un reintento). Devuelve True o False."""
        for intento in (1, 2):
            limite = time.monotonic() + ESPERA_CAMARA_S
            while time.monotonic() < limite and not self.saliendo:
                if self.camara_lista:
                    return True
                if not self.vivo("camera"):
                    log("La cámara se cerró al arrancar. ¿Cable USB 3 bien conectado?")
                    return False
                time.sleep(0.3)
            if intento == 1 and P.camara_conectada() and not self.saliendo:
                log("La cámara no respondió; la reinicio una vez…")
                self.parar("camera", 5)
                if not self.encender_camara():
                    return False
        self.parar("camera", 5)
        return False

    def lanzar_detector(self):
        if self.vivo("detector"):
            return
        if not os.path.exists(os.path.join(P.VISION_DIR, "modelos", "yolo11n.onnx")):
            log("Falta el modelo YOLO en vision/modelos: el mapa sale sin objetos.")
            return
        P.kill_patterns(["detector_objetos.py"])
        self.lanzar("detector", P.DETECTOR_CMD, "Encendiendo el detector de objetos…")

    def encender_ojos(self):
        """La web pidió ver la cámara: cámara + detector (como el panel)."""
        if self.vivo("detector") or self.ojos_encendiendo:
            return                       # ya está o ya se está encendiendo: no lanzar un segundo detector
        if not self.encender_camara():
            self.responder("La cámara Orbbec no está conectada (USB 3, puerto azul).", False)
            return
        self.ojos_encendiendo = True

        def hilo():
            try:
                if self.esperar_camara():
                    self.lanzar_detector()
                else:
                    self.responder("La cámara no respondió. Desconéctala, conéctala y reintenta.",
                                   False)
            finally:
                self.ojos_encendiendo = False
        threading.Thread(target=hilo, daemon=True).start()

    # ------------------------------------------------------------ Cosmos
    def apagar_cosmos(self):
        """Antes del mapeo 3D se apaga Cosmos (~2.7 GB de RAM), igual que el panel."""
        if subprocess.run(["systemctl", "is-active", "--quiet", "cosmos-vision"]).returncode:
            return
        log("Apagando Cosmos para liberar memoria (~2.7 GB).")
        r = subprocess.run(["sudo", "-n", "systemctl", "stop", "cosmos-vision"],
                           capture_output=True, text=True)
        if r.returncode:
            log(f"⚠ No pude apagar Cosmos: {r.stderr.strip()[:120]}")

    # ------------------------------------------------------------ empezar
    def empezar(self, tipo, nombre, intro=None):
        with self.lock:
            if self.ocupado():
                return False, "Ya hay un mapeo en curso."
            nombre = (nombre or "").strip()[:40] or f"Zona {datetime.now():%d-%b %H:%M}"
            cam, lidar = self.conectados()
            if tipo == "2d":
                puerto = puerto_lidar()
                if not puerto:
                    return False, ("El LIDAR no está conectado (no veo su adaptador USB CP2102). "
                                   "Conéctalo y reintenta.")
                return self._empezar_2d(nombre, puerto, intro)
            if not cam:
                return False, "La cámara Orbbec no está conectada (USB 3, puerto azul)."
            puerto = None
            if tipo == "fusion":
                puerto = puerto_lidar()
                if not puerto:
                    return False, ("El LIDAR no está conectado (no veo su adaptador USB CP2102): "
                                   "conéctalo o mapea solo con la cámara.")
            return self._empezar_3d(nombre, puerto)

    def _empezar_3d(self, nombre, puerto=None):
        """3D con la cámara; con `puerto` (el del LIDAR), Cámara + LIDAR."""
        os.makedirs(P.MAPS_3D_DIR, exist_ok=True)
        P.kill_patterns(["lib/rtabmap_slam/", "lib/rtabmap_odom/", "lib/rtabmap_viz/",
                         "lib/rtabmap_sync/"] + (P.KNOWN_2D_PATTERNS if puerto else []))
        db = os.path.join(P.MAPS_3D_DIR, datetime.now().strftime("mapa3d_%Y%m%d_%H%M%S.db"))
        P.guardar_info(db, {"nombre": nombre, "estado": "prueba",
                            "creado": datetime.now().isoformat(timespec="seconds"),
                            "sensores": "camara+lidar" if puerto else "camara",
                            "lugares": [], "checklist": {}})
        self.sesion = {"tipo": "3d", "db": db, "base": P.base_de(db), "nombre": nombre,
                       "inicio": time.time(), "info": db, "fusion": bool(puerto), "puerto": puerto}
        log(f"Mapeo 3D de «{nombre}» → {db}" + (" (cámara + LIDAR)" if puerto else ""))
        threading.Thread(target=self._arrancar_3d, args=(self.sesion,), daemon=True).start()
        return True, ("Empezando a mapear con la cámara y el LIDAR…" if puerto else
                      "Empezando a mapear en 3D (encendiendo la cámara)…")

    def _arrancar_3d(self, s):
        self.apagar_cosmos()
        if not self.encender_camara() or not self.esperar_camara():
            log("✗ La cámara no arrancó: se cancela el mapeo.")
            self.responder("La cámara no respondió: no se pudo mapear. Reconéctala y reintenta.",
                           False)
            with self.lock:
                if self.sesion is s:
                    borrar(s["base"] + "_info.json")
                    self.sesion = None
            return
        self.lanzar_detector()
        time.sleep(2)
        if self.sesion is not s or self.saliendo:
            return
        if s.get("fusion"):
            self.lidar_fallo = None
            self.lanzar("lidar", LIDAR_ODOM_CMD.format(puerto=s["puerto"], **conf_camara()),
                        f"Encendiendo el LIDAR ({os.path.basename(s['puerto'])}) para la odometría…")
            time.sleep(4)                         # que /odom y la TF de la cámara ya estén
            if self.sesion is not s or self.saliendo:
                return
            self.lanzar("rtabmap", RTABMAP_FUSION_CMD.format(db=s["db"]),
                        "Lanzando RTAB-Map con la cámara y el LIDAR. Mueve el robot despacio.")
        else:
            self.lanzar_rtabmap(s, "Lanzando RTAB-Map. Mueve el robot despacio.")
        if grabar_dataset():
            self.lanzar("grabador", GRABADOR_CMD.format(base=os.path.basename(s["base"])),
                        "Grabando cuadros del recorrido para entrenar (GRABAR_DATASET=si)…")
        borrar(*P.PLANO_VIVO)                     # el plano de la sesión anterior no sirve
        if not self.vivo("plano"):
            self.lanzar("plano", P.PLANO_CMD, "Plano en vivo para la web…")
        self.guia_iniciar("Empecemos. Avanza despacio y apunta la cámara a paredes y muebles.")
        if self.vivo("detector"):
            subprocess.Popen(["bash", "-c", f"{P.SOURCE_CMD} && {P.RESET_OBJETOS_CMD}"],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def lanzar_rtabmap(self, s, texto, ubicar=False):
        """RTAB-Map con la odometría de las ruedas si la ESP32 está; si no, con la visual."""
        s["ruedas"] = ruedas_listas()
        fin = " localization:=true" if ubicar else ""
        if s["ruedas"]:
            P.kill_patterns([RUEDAS_PATRON])
            self.lanzar("ruedas", RUEDAS_CMD, "Ubicación con las ruedas y la IMU, corregida con la cámara.")
            time.sleep(1.5)                           # que la TF ya esté
            extra = " --RGBD/StartAtOrigin false" if ubicar else ""
            self.lanzar("rtabmap", RTABMAP_RUEDAS_CMD.format(viz="false", db=s["db"], extra=extra) + fin, texto)
        else:
            self.lanzar("rtabmap", P.RTABMAP_CMD.format(viz="false", db=s["db"]) + fin, texto)

    def _empezar_2d(self, nombre, puerto, intro=None):
        os.makedirs(MAPS_2D_DIR, exist_ok=True)
        P.kill_patterns(P.KNOWN_2D_PATTERNS)
        base = os.path.join(MAPS_2D_DIR, datetime.now().strftime("mapa2d_%Y%m%d_%H%M%S"))
        info = base + ".pgm"                       # leer_info/guardar_info solo usan la base
        P.guardar_info(info, {"nombre": nombre, "estado": "prueba", "tipo": "2d",
                              "creado": datetime.now().isoformat(timespec="seconds"),
                              "lugares": [], "checklist": {}})
        self.sesion = {"tipo": "2d", "base": base, "nombre": nombre, "inicio": time.time(),
                       "info": info}
        log(f"Mapeo 2D de «{nombre}» → {base}")
        borrar(*P.PLANO_VIVO)
        self.lidar_fallo = None
        self.lanzar("lidar", LIDAR_SIM_CMD if puerto == "simulado" else LIDAR_CMD.format(puerto=puerto),
                    f"Encendiendo el LIDAR ({os.path.basename(puerto)}) y slam_toolbox…")
        plano, libre = P.PLANO_CMD, ram_libre_gb()
        if libre < RAM_MIN_PLANO_GPU_GB:          # p. ej. con Cosmos encendido
            plano = "VISTA_SIN_GPU=1 " + plano
            log(f"Poca RAM libre ({libre:.1f} GB): el plano en vivo se dibuja en la CPU.")
        self.lanzar("plano", plano, "Plano en vivo para la web…")
        self.guia_iniciar(intro or "Empecemos. Avanza despacio: el LIDAR mira todo alrededor del "
                                   "robot.")
        return True, "Empezando a mapear en 2D (encendiendo el LIDAR)…"

    # ------------------------------------------------------------ terminar y guardar
    def terminar(self, motivo=None):
        with self.lock:
            if self.guardando:
                return False, "Ya estoy guardando el mapa."
            if not self.sesion:
                return False, "No hay un mapeo en curso."
            s, self.guardando = self.sesion, True
            self.guia["activa"] = False
        if motivo:
            log(motivo)
        self.mostrar_guia("Guardando el mapa… espera un momento.", P.ACERO, hablar=False)
        destino = self._guardar_3d if s["tipo"] == "3d" else self._guardar_2d
        hilo = threading.Thread(target=self._guardar, args=(destino, s), daemon=True)
        hilo.start()
        return True, "Guardando el mapa…"

    def _guardar(self, destino, s):
        try:
            self.apagar_agente("Termino el mapa: dejo de explorar.")
            destino(s)
        except Exception as e:  # noqa: BLE001  (que nunca quede "guardando" para siempre)
            log(f"✗ Error guardando el mapa: {e}")
            self.responder(f"Hubo un error al guardar el mapa: {e}", False)
        finally:
            with self.lock:
                self.guardando = False
                if self.sesion is s:
                    self.sesion = None

    def _copiar_plano(self, base):
        for f, ext in zip(P.PLANO_VIVO, ("png", "json")):
            if os.path.exists(f):
                shutil.copy(f, f"{base}_plano.{ext}")

    def _guardar_3d(self, s):
        db, con_detector = s["db"], self.vivo("detector")
        self.parar("grabador", 60)               # primero: al cerrarse junta lo grabado en disco
        self.parar("detector", 5)
        if self.vivo("rtabmap") or os.path.exists(db):
            self._copiar_plano(s["base"])
        self.parar("plano", 3)
        self.parar("rtabmap", 45)
        self.parar("ruedas", 3)
        self.parar("camera", 6)
        if s.get("fusion"):
            self.parar("lidar", 8)
            P.kill_patterns(P.KNOWN_2D_PATTERNS)
        P.kill_patterns(P.KNOWN_3D_PATTERNS)
        if not os.path.exists(db):
            borrar(s["base"] + "_info.json", s["base"] + "_plano.png", s["base"] + "_plano.json")
            self.responder("RTAB-Map no dejó mapa (¿se cerró antes de empezar?).", False)
            return
        if con_detector:
            datos = P.leer_json(P.DETECCIONES_FILE, {})
            P.escribir_json(s["base"] + "_objetos.json",
                            {"mapa": db, "objetos": datos.get("mapa", [])})
        log("Exportando la nube 3D…")
        P.run_shell(P.EXPORT_CMD.format(out=P.MAPS_3D_DIR, db=db), new_group=False).communicate()
        log("Midiendo la calidad del mapa…")
        info = P.leer_info(db)
        info["calidad"] = P.medir_calidad(db)
        P.guardar_info(db, info)
        sem, chequeos = P.evaluar(info["calidad"])
        self.responder(f"Mapa «{info['nombre']}» guardado. Calidad: {sem}.", True)
        self._resumen_3d(info["nombre"], sem, chequeos)
        self._datos_lugares(os.path.basename(s["base"]), sem)

    def _datos_lugares(self, base, sem):
        """Fase 1: los cuadros del mapa con su pose, para entrenar (no toca la .db)."""
        cmd = LUGARES_DATOS + [base] + ([f"--semaforo={sem.lower()}"] if sem in ("VERDE", "AMARILLO", "ROJO") else [])
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=300, cwd=P.VISION_DIR,
                               env=dict(os.environ, OMP_NUM_THREADS="2", OPENBLAS_NUM_THREADS="2"))
            linea = [x for x in (r.stdout or "").splitlines() if x.startswith(base)]
            log("Datos para reconocer lugares: " + (linea[-1] if linea else (r.stderr or "sin salida")[-200:]))
        except (OSError, subprocess.TimeoutExpired) as e:
            log(f"⚠ No pude sacar los datos para reconocer lugares: {e}")

    # ------------------------------------------------------------ ubicarse en un mapa guardado
    def ubicar(self, base):
        base = str(base or "")
        with self.lock:
            if self.ocupado():
                return False, "Ya hay un mapeo o una ubicación en curso: termínalo primero."
            if not BASE_3D_RE.match(base):
                return False, "Ese mapa no existe (solo mapas 3D)."
            db = os.path.join(P.MAPS_3D_DIR, base + ".db")
            if not os.path.exists(db):
                return False, "No encuentro la base de datos de ese mapa."
            if not self.conectados()[0]:
                return False, "La cámara Orbbec no está conectada (USB 3, puerto azul)."
            os.makedirs(UBICAR_DIR, exist_ok=True)
            for viejo in glob.glob(os.path.join(UBICAR_DIR, "*.db")):
                borrar(viejo)                    # copias de antes (nunca son los mapas)
            copia = os.path.join(UBICAR_DIR, base + ".db")
            shutil.copy2(db, copia)              # RTAB-Map escribe en la .db: se trabaja en una copia
            self.ubic = {"base": base, "db": copia, "inicio": time.time(),
                         "nombre": P.leer_info(db).get("nombre", base)}
        borrar(UBICACION_JSON)
        threading.Thread(target=self._arrancar_ubicar, args=(self.ubic,), daemon=True).start()
        return True, f"Buscando dónde estoy en «{self.ubic['nombre']}» (encendiendo la cámara)…"

    def _arrancar_ubicar(self, u):
        self.apagar_cosmos()
        if not self.encender_camara() or not self.esperar_camara():
            self.responder("La cámara no respondió: no me pude ubicar.", False)
            with self.lock:
                if self.ubic is u:
                    self.ubic = None
            return
        if self.ubic is not u or self.saliendo:
            return
        P.kill_patterns(["lib/rtabmap_slam/", "lib/rtabmap_odom/", "lib/rtabmap_sync/"] + PATRONES_LUGARES)
        self.lanzar_rtabmap(u, f"RTAB-Map en modo localización sobre «{u['nombre']}».", ubicar=True)
        borrar(*P.PLANO_VIVO)
        if not self.vivo("plano"):
            self.lanzar("plano", P.PLANO_CMD, "Plano en vivo para la web…")
        self.lanzar("ubicacion", UBICACION_CMD.format(base=u["base"]), "Juntando RTAB-Map y la red de lugares…")
        self.mostrar_guia("Buscando dónde estoy: gira despacio en el sitio para que la cámara vea el lugar.",
                          P.CIAN)

    def dejar_ubicar(self, texto="Dejé de ubicarme."):
        with self.lock:
            u = self.ubic
            if not u:
                return False, "No me estoy ubicando."
        def apagar():
            for clave in ("agente", "ubicacion", "plano", "rtabmap", "ruedas", "camera"):
                self.parar(clave, 8)
            P.kill_patterns(["lib/rtabmap_slam/", "lib/rtabmap_odom/", "lib/rtabmap_sync/",
                             "mapa_web.py", "astra_camera_node"] + PATRONES_LUGARES)
            borrar(u["db"])
            with self.lock:
                if self.ubic is u:
                    self.ubic = None
            self.mostrar_guia(texto, P.ACERO, hablar=False)
        threading.Thread(target=apagar, daemon=True).start()
        return True, texto

    def _resumen_3d(self, nombre, sem, chequeos):
        malos = [k for k, ok in chequeos.items() if not ok]
        if "cierres" in malos and "error" in malos:
            malos.remove("error")
        faltan = [P.Panel.FRASES_CHEQUEOS[k] for k in malos if k in P.Panel.FRASES_CHEQUEOS]
        if sem == "VERDE":
            texto = f"Mapa {nombre} guardado con calidad verde. ¡Excelente trabajo!"
        else:
            palabra = {"AMARILLO": "amarilla", "ROJO": "roja"}.get(sem, "sin medir")
            texto = f"Mapa {nombre} guardado con calidad {palabra}."
            if faltan:
                texto += " Para la próxima, faltó " + " y ".join(faltan[:2]) + "."
        self.mostrar_guia(texto, P.COLOR_SEMAFORO.get(sem, P.ACERO))

    def _guardar_2d(self, s):
        base = s["base"]
        self._copiar_plano(base)
        guardado = False
        for intento in (1, 2):                       # un reintento: guardar es lo que no se puede perder
            if not self.vivo("lidar"):
                break
            log("Guardando el mapa 2D (map_saver)…" if intento == 1 else "Reintento guardar el mapa 2D…")
            p = P.run_shell(GUARDAR_2D_CMD.format(destino=base), new_group=False)
            try:
                salida, _ = p.communicate(timeout=40)
            except subprocess.TimeoutExpired:
                p.kill()
                salida, _ = p.communicate()
            guardado = os.path.exists(base + ".pgm") and os.path.exists(base + ".yaml")
            if guardado:
                break
            ultimas = [x for x in (salida or "").strip().splitlines() if x.strip()][-3:]
            log("⚠ map_saver no guardó: " + (" | ".join(ultimas)[:300] or "sin mensajes"))
        self.parar("plano", 3)
        self.parar("lidar", 10)
        P.kill_patterns(P.KNOWN_2D_PATTERNS)
        if not guardado:
            borrar(base + "_info.json", base + "_plano.png", base + "_plano.json",
                   base + ".pgm", base + ".yaml")
            self.responder("No se pudo guardar el mapa 2D: ¿el LIDAR alcanzó a ver algo?", False)
            return
        meta = P.leer_json(base + "_plano.json", {})
        info = P.leer_info(s["info"])
        info["calidad2d"] = {"area_m2": meta.get("area_m2"), "recorrido_m": meta.get("recorrido_m"),
                             "duracion_s": round(time.time() - s["inicio"])}
        P.guardar_info(s["info"], info)
        area = meta.get("area_m2")
        extra = f" ({area:g} m²)" if area else ""
        self.responder(f"Mapa 2D «{info['nombre']}» guardado{extra}.", True)
        self.mostrar_guia(f"Mapa {info['nombre']} guardado{extra}.", P.LIMA)

    # ------------------------------------------------------------ lugares
    def lugar(self, nombre):
        nombre = (nombre or "").strip()[:40]
        s = self.sesion
        if not s or not self.vivo(self.principal()) or self.guardando:
            return False, "Primero empieza a mapear."
        if not nombre:
            return False, "Falta el nombre del lugar."
        if s["tipo"] == "3d":
            datos = P.leer_json(P.DETECCIONES_FILE, {})
            pose, t = datos.get("pose_camara"), datos.get("actualizado", 0)
            if pose:
                pose = {"x": pose[0], "y": pose[1], "z": pose[2]}
        else:
            meta = P.leer_json(PLANO_JSON, {})
            pose, t = meta.get("pose"), meta.get("t_pose", 0)
            if pose:
                pose = {"x": pose["x"], "y": pose["y"], "z": 0.0}
        if not pose or time.time() - t > 5:
            return False, "Todavía no sé dónde está el robot en el mapa. Reintenta en unos segundos."
        info = P.leer_info(s["info"])
        info["lugares"].append({"nombre": nombre, **pose})
        P.guardar_info(s["info"], info)
        log(f"📍 Lugar «{nombre}» guardado en x={pose['x']:.2f} y={pose['y']:.2f}")
        self.voz.decir(f"Lugar {nombre} guardado.")
        return True, f"Lugar «{nombre}» guardado."

    # ------------------------------------------------------------ explorar (agente)
    def explorar(self, nombre):
        """El agente maneja solo mientras se hace el mapa (si no había mapeo, lo empieza): con el LIDAR en 2D,
        o con la cámara de profundidad en 3D si no hay LIDAR."""
        with self.lock:
            if self.guardando:
                return False, "Espera: estoy guardando el mapa."
            if self.vivo("agente"):
                if (P.leer_json(AGENTE_JSON, {}) or {}).get("estado") != "APAGADO":
                    return True, "Ya estoy explorando."
                self.parar("agente", 3)              # el anterior se está cerrando: se espera
            camara = self.sesion["tipo"] == "3d" if self.sesion else not self.conectados()[1]
            intro = ("Voy a explorar solo. Si algo se me cruza, me detengo y busco por dónde "
                     "seguir.")
            nueva = not self.sesion
            if nueva:
                ok, texto = self.empezar("3d" if camara else "2d", nombre, intro)
                if not ok:
                    return False, texto
            P.kill_patterns([AGENTE_PATRON, AGENTE_CAM_PATRON])        # nunca dos agentes (uno huérfano, por ejemplo)
            borrar(AGENTE_JSON)
            self.agente_desde = time.time()
            self.agente_aviso = None
            self.guia["explorado"] = False
            self.lanzar("agente", AGENTE_CAM_CMD if camara else AGENTE_CMD,
                        f"Explorar: el agente maneja con {'la cámara de profundidad' if camara else 'el LIDAR'}.")
        if not nueva:
            self.mostrar_guia(intro, P.CIAN)
        return True, f"Explorando: el robot avanza solo y hace el mapa {'3D con la cámara' if camara else '2D'}."

    # ------------------------------------------------------------ misión (recorrer un mapa guardado)
    def _soltando_ubic(self, hacer):
        """Empezar un mapa o explorar cuando quedó encendida la ubicación de una misión: primero la cierra."""
        if not self.ubic:
            self.responder(*hacer()[::-1])
            return

        def ir():
            self.dejar_ubicar("Cierro el mapa guardado para empezar uno nuevo.")
            fin = time.monotonic() + 25
            while self.ubic and time.monotonic() < fin:
                time.sleep(0.3)
            self.responder(*hacer()[::-1])
        threading.Thread(target=ir, daemon=True).start()

    def mision(self, plan):
        base = str(plan.get("base") or "")
        with self.lock:
            if self.sesion or self.guardando:
                return False, "Termina y guarda primero el mapa que estás haciendo."
            if self.vivo("agente"):
                self.parar("agente", 3)
            otro = self.ubic and self.ubic["base"] != base
        if otro:
            self.dejar_ubicar("Cambio de mapa.")
            fin = time.monotonic() + 20
            while self.ubic and time.monotonic() < fin:
                time.sleep(0.3)
        nueva = not self.ubic
        if nueva:
            ok, texto = self.ubicar(base)
            if not ok:
                return False, texto
        u = self.ubic
        P.kill_patterns([AGENTE_PATRON, AGENTE_CAM_PATRON, MISION_PATRON])
        borrar(AGENTE_JSON, MISION_JSON)
        P.escribir_json(MISION_PLAN, plan)
        self.agente_desde, self.agente_aviso, self.mision_voz = time.time(), None, 0
        self.lanzar("agente", MISION_CMD, f"Misión «{plan.get('nombre')}» en «{u['nombre'] if u else base}».")
        if plan.get("pose"):
            threading.Thread(target=self._marcar_pose, args=(plan["pose"],), daemon=True).start()
        return True, f"Misión «{plan.get('nombre')}»: me ubico en el mapa y salgo."

    def _marcar_pose(self, pose):
        """«Estoy aquí»: la persona marcó en el mapa dónde está el robot."""
        fin = time.monotonic() + 40
        while time.monotonic() < fin and not (self.vivo("rtabmap") and os.path.exists(UBICACION_JSON)):
            time.sleep(0.5)
        x, y, a = float(pose["x"]), float(pose["y"]), math.radians(float(pose.get("yaw", 0))) / 2
        msg = json.dumps({"header": {"frame_id": "map"}, "pose": {"pose": {
            "position": {"x": x, "y": y}, "orientation": {"z": math.sin(a), "w": math.cos(a)}},
            "covariance": [0.1] + [0.0] * 6 + [0.1] + [0.0] * 27 + [0.1]}})
        for _ in range(2):
            P.run_shell("ros2 topic pub --once /rtabmap/initialpose geometry_msgs/msg/PoseWithCovarianceStamped "
                        f"'{msg}' > /dev/null").wait()

    def _voz_mision(self):
        m = P.leer_json(MISION_JSON, {}) or {}
        v = m.get("voz") or {}
        if v.get("n", 0) > getattr(self, "mision_voz", 0):
            self.mision_voz = v["n"]
            self.mostrar_guia(v["texto"], P.CIAN if m.get("activa") else P.LIMA if m.get("bien") else P.AMBAR)

    def detener_agente(self):
        if not self.vivo("agente"):
            return False, "El robot no estaba explorando."
        parar_motores()
        threading.Thread(target=self.parar, args=("agente", 3), daemon=True).start()
        self.mostrar_guia("Misión detenida: el robot queda quieto." if self.ubic else
                          "Dejo de explorar. El mapa sigue abierto: maneja tú o termina y guarda.", P.ACERO)
        return True, "Exploración detenida: el robot quedó quieto y el mapa sigue."

    def apagar_agente(self, texto):
        """Frena y cierra el agente (bloquea hasta 3 s: usar en hilos)."""
        if self.vivo("agente"):
            log(texto)
            parar_motores()
            self.parar("agente", 3)

    def revisar_agente(self):
        """Si el agente se apagó solo (lo frenaron, sin latido, sin firmware v2…, o terminó de
        explorar), lo dice."""
        p = self.procs.get("agente")
        if p is None or p.poll() is None:
            return
        self.procs["agente"] = None
        if "agente" in self.esperados:
            return
        parar_motores()                       # por si se cerró a mitad de una orden
        final = P.leer_json(AGENTE_JSON, {}) or {}
        texto = final.get("texto") if final.get("estado") == "APAGADO" else None
        log(f"El agente se apagó (código {p.returncode}): {texto or 'sin motivo'}")
        if final.get("fin") == "completo" and texto:     # terminó de explorar: es un logro, no una falla
            self.mostrar_guia(texto, P.LIMA)
            if not self.sesion:                           # era una misión: no hay mapa que guardar
                return
            self.guia["explorado"] = True                 # la guía ya no pide recorrer más, sino guardar
            self.guia.setdefault("avisos", {})["guardar"] = time.monotonic()
            return
        extra = " El mapa sigue abierto." if self.sesion else ""
        self.mostrar_guia((texto or "El agente se cerró inesperadamente.") + extra, P.AMBAR,
                          urgente=True)

    # ------------------------------------------------------------ guía
    def mostrar_guia(self, texto, color, hablar=True, urgente=False):
        self.guia.update(texto=texto, nivel=NIVEL.get(color, "info"), t=time.time())
        log(f"Guía: {texto}")
        if hablar:
            self.voz.decir(texto, urgente)

    def avisar(self, clave, texto, color, espera, urgente=False):
        """Muestra y dice un consejo, como mucho una vez cada `espera` segundos."""
        ahora = time.monotonic()
        if ahora - self.guia["avisos"].get(clave, -1e9) < espera:
            return
        self.guia["avisos"][clave] = ahora
        self.mostrar_guia(texto, color, urgente=urgente)

    def guia_iniciar(self, texto):
        ahora = time.monotonic()
        self.guia.update({"activa": True, "q": None, "q_t": 0.0, "nodos": 0, "nodos_t": ahora,
                          "inicio": ahora, "avisos": {}, "perdida_desde": None,
                          "debil_desde": None, "estaba_perdida": False, "ult_hito": 0,
                          "dijo_cierre": False, "area": 0.0, "area_t": ahora, "explorado": False})
        self.avisar("inicio", texto, P.CIAN, 0)

    def guia_tick(self):
        g = self.guia
        if not g["activa"] or not self.sesion or not self.vivo(self.principal()):
            return
        ahora = time.monotonic()
        explorando = self.vivo("agente")
        if self.sesion["tipo"] == "2d":
            self._guia_2d(g, ahora, explorando)
        else:
            self._guia_3d(g, ahora)
        if explorando:
            self._guia_agente()
        elif g.get("explorado"):        # el agente terminó de explorar: falta guardar, no recorrer
            self.avisar("guardar", "El mapa ya está completo: pulsa TERMINAR Y GUARDAR para guardarlo.",
                        P.LIMA, 120)
        elif ahora - g["inicio"] > 180 and not g["dijo_cierre"]:
            g["dijo_cierre"] = True
            self.avisar("cierre", "Cuando termines, vuelve al punto de partida para cerrar el "
                                  "ciclo.", P.CIAN, 0)

    def _guia_3d(self, g, ahora):
        """Mismas reglas que el panel: un aviso de «me perdí» tiene que salir al instante."""
        # icp_odometry (Cámara + LIDAR) informa cada ~3 s; la odometría visual, con cada cuadro
        if self.sesion and self.sesion.get("ruedas") and self.vivo("ruedas"):
            g["q"], g["q_t"] = 100, ahora          # con las ruedas no hay odometría visual que se pierda
        q = g["q"] if ahora - g["q_t"] < (6 if self.sesion and self.sesion.get("fusion") else 3) else None
        if q is None:
            if ahora - g["inicio"] > 25:
                self.avisar("sin_odom", "Todavía no logro ubicarme: apunta la cámara a un lugar "
                                        "con muebles y objetos.", P.AMBAR, 30)
        elif q == 0:
            g["perdida_desde"] = g["perdida_desde"] or ahora
            if ahora - g["perdida_desde"] > 1.0:
                texto = ("¡Perdí la ubicación! Detente y vuelve despacio a donde ya pasaste."
                         if not g["estaba_perdida"] else
                         "Sigo perdido. Regresa al último lugar donde íbamos bien.")
                self.avisar("perdida", texto, P.ROJO, 10, urgente=True)
                g["estaba_perdida"] = True
        else:
            g["perdida_desde"] = None
            if g["estaba_perdida"] and q >= 50:
                g["estaba_perdida"] = False
                self.avisar("recuperada", "Listo, ya me ubiqué de nuevo. Sigue despacio.",
                            P.LIMA, 3, urgente=True)
            if q < 50:
                g["debil_desde"] = g["debil_desde"] or ahora
                if ahora - g["debil_desde"] > 2.5:
                    self.avisar("debil", "Vas un poco rápido o hay poco detalle. Más despacio y "
                                         "apunta a muebles.", P.AMBAR, 20)
            else:
                g["debil_desde"] = None
                if (ahora - g["nodos_t"] > 40 and ahora - g["inicio"] > 40
                        and not g["estaba_perdida"]):
                    self.avisar("quieto", "Sigue recorriendo la zona para que el mapa crezca.",
                                P.ACERO, 60)
        alcanzados = [h for h in P.Panel.HITOS_NODOS if g["ult_hito"] < h <= g["nodos"]]
        if alcanzados:
            g["ult_hito"] = alcanzados[-1]
            if not g["estaba_perdida"]:
                self.avisar(f"hito{g['ult_hito']}", f"Vamos bien: ya llevo {g['ult_hito']} fotos "
                                                    "clave del mapa.", P.LIMA, 0)

    def _guia_2d(self, g, ahora, explorando=False):
        area = P.leer_json(PLANO_JSON, {}).get("area_m2") or 0.0
        if area > g["area"] + 0.5:
            g["area"], g["area_t"] = area, ahora
        if not area:
            if ahora - g["inicio"] > ESPERA_MAPA_2D_S:
                self.avisar("sin_mapa", "Todavía no veo el mapa: revisa que el LIDAR esté "
                                        "conectado y girando.", P.AMBAR, 30)
            return
        alcanzados = [h for h in HITOS_AREA if g["ult_hito"] < h <= area]
        if alcanzados:
            g["ult_hito"] = alcanzados[-1]
            self.avisar(f"hito{g['ult_hito']}", f"Vamos bien: ya llevo {g['ult_hito']} metros "
                                                "cuadrados mapeados.", P.LIMA, 0)
        elif ahora - g["area_t"] > 45 and ahora - g["inicio"] > 45 and not explorando and not g.get("explorado"):
            self.avisar("quieto", "Sigue recorriendo la zona para que el mapa crezca.", P.ACERO, 60)

    # Lo que el agente dice en voz alta (para la gente alrededor), como mucho cada tantos segundos
    AVISOS_AGENTE = {
        "OBSTACULO": ("Hay algo adelante: me detengo.", "AMBAR", 20),
        "ATASCADO": ("Estoy atascado: no encuentro por dónde seguir. Ayúdame o detenme.", "ROJO", 30),
        "SIN_LIDAR": ("No recibo la imagen del sensor: me quedo quieto.", "ROJO", 30),
        "SIN_MOTORES": ("No me comunico con los motores: me quedo quieto.", "ROJO", 30),
        "SIN_ENLACE": ("El enlace con los motores está caído: me quedo quieto.", "ROJO", 30),
    }

    def _guia_agente(self):
        estado = (P.leer_json(AGENTE_JSON, {}) or {}).get("estado")
        if estado == self.agente_aviso:
            return
        if estado == "SIN_LIDAR" and time.time() - (self.agente_desde or 0) < 45:
            return                                   # el LIDAR todavía está arrancando
        self.agente_aviso = estado
        if estado in self.AVISOS_AGENTE:
            texto, color, espera = self.AVISOS_AGENTE[estado]
            self.avisar("agente_" + estado, texto, getattr(P, color), espera)

    # ------------------------------------------------------------ web
    def responder(self, texto, ok):
        self.respuesta = {"texto": texto, "ok": ok, "t": time.time()}
        log(("✓ " if ok else "✗ ") + texto)

    def atender_pedidos(self):
        # Sin la carpeta pedidos/ (nadie pidió nada desde que se prendió la Orin) igual hay que
        # mirar pedido_ojos: antes se salía aquí y la cámara no se encendía desde la consola.
        nombres = sorted(os.listdir(P.PEDIDOS_DIR)) if os.path.isdir(P.PEDIDOS_DIR) else []
        for nombre in nombres:
            if nombre.endswith(".tmp"):
                continue
            ruta = os.path.join(P.PEDIDOS_DIR, nombre)
            pedido = P.leer_json(ruta, {})
            borrar(ruta)
            accion = pedido.get("accion")
            if accion == "mapear":
                tipo = str(pedido.get("tipo", "2d")).lower()
                tipo = tipo if tipo in ("3d", "fusion") else "2d"
                if tipo != "2d" and not mapeo_3d_permitido():
                    self.responder(MAPEO_3D_APAGADO, False)
                else:
                    self._soltando_ubic(lambda p=pedido, t=tipo: self.empezar(t, p.get("nombre")))
            elif accion == "terminar":
                self.responder(*self.terminar()[::-1])
            elif accion == "lugar":
                self.responder(*self.lugar(pedido.get("nombre"))[::-1])
            elif accion == "ubicar":
                if not mapeo_3d_permitido():
                    self.responder(MAPEO_3D_APAGADO, False)
                else:
                    self.responder(*self.ubicar(pedido.get("base"))[::-1])
            elif accion == "dejar_ubicar":
                self.responder(*self.dejar_ubicar()[::-1])
            elif accion == "agente":
                if pedido.get("orden") == "mision":
                    threading.Thread(target=lambda p=pedido: self.responder(*self.mision(p.get("plan") or {})[::-1]),
                                     daemon=True).start()
                elif pedido.get("orden") == "explorar":
                    self._soltando_ubic(lambda p=pedido: self.explorar(p.get("nombre")))
                else:
                    self.responder(*self.detener_agente()[::-1])
        if os.path.exists(P.PEDIDO_OJOS):
            borrar(P.PEDIDO_OJOS)
            if not self.vivo("detector"):
                log("La página web pidió encender la cámara.")
                self.encender_ojos()

    def revisar(self):
        """Si el proceso del mapa se cae a mitad del mapeo, se guarda lo que alcanzó."""
        if self.vivo("agente") and self.ubic:
            self._voz_mision()
        self.revisar_agente()
        u = self.ubic
        if u and time.time() - u["inicio"] > 20:
            for clave, nombre in (("rtabmap", "RTAB-Map"), ("camera", "La cámara"), ("ubicacion", "El nodo de ubicación")):
                p = self.procs.get(clave)
                if p is not None and p.poll() is not None and clave not in self.esperados:
                    self.dejar_ubicar(f"{nombre} se cerró: dejé de ubicarme.")
                    break
        s = self.sesion
        if not s or self.guardando:
            return
        if (s["tipo"] == "2d" or s.get("fusion")) and self.lidar_fallo:   # el launch sigue vivo sin el driver
            self.mostrar_guia("El LIDAR dejó de responder: guardo lo que alcanzó. Revisa su cable "
                              "USB y que esté girando.", P.ROJO, urgente=True)
            self.terminar(f"⚠ Falló el driver del LIDAR: {self.lidar_fallo.strip()[:160]}")
            self.lidar_fallo = None
            return
        claves = [self.principal()]
        if s["tipo"] == "3d" and self.vivo("rtabmap"):
            claves.append("camera")              # sin cámara RTAB-Map sigue, pero a ciegas
            if s.get("fusion"):
                claves.append("lidar")           # sin LIDAR no hay odometría
        for clave in claves:
            p = self.procs.get(clave)
            if p is not None and p.poll() is not None and clave not in self.esperados:
                nombre = {"rtabmap": "RTAB-Map", "lidar": "El LIDAR",
                          "camera": "La cámara"}[clave]
                self.mostrar_guia(f"{nombre} se cerró inesperadamente: guardo lo que alcanzó.",
                                  P.ROJO, urgente=True)
                self.terminar(f"⚠ {nombre} se cerró inesperadamente (código {p.returncode}).")
                return

    def escribir_estado(self):
        s = self.sesion
        cam, lidar = self.conectados()
        principal = self.principal()
        vivo = bool(principal and self.vivo(principal))
        meta = P.leer_json(PLANO_JSON, {}) if s and s["tipo"] == "2d" else {}
        g = self.guia
        lugares = P.leer_info(s["info"]).get("lugares", []) if s else []
        estado = {
            "t": time.time(), "dueno": "servicio",
            "mapeando": bool(s and vivo and not self.guardando),
            "preparando": bool(s and not vivo and not self.guardando),
            "guardando": self.guardando,
            "tipo": s["tipo"] if s else None,
            "sensores": ("camara+lidar" if s.get("fusion") else "camara" if s["tipo"] == "3d" else "lidar")
                        if s else None,
            "zona": s["nombre"] if s else None, "lugares": lugares,
            "nodos": g.get("nodos", 0) if s and s["tipo"] == "3d" and g["activa"] else 0,
            "odom_q": g.get("q") if s and s["tipo"] == "3d" and g["activa"] else None,
            "area_m2": meta.get("area_m2"), "recorrido_m": meta.get("recorrido_m"),
            "camara": self.vivo("camera") and self.camara_lista, "detector": self.vivo("detector"),
            "camara_conectada": cam, "lidar_conectado": lidar,
            "explorando": self.vivo("agente"),
            "ubicando": self.ubic["base"] if self.ubic else None,
            "ubicacion": ubicacion_actual() if self.ubic else None,
            "explorando_desde": self.agente_desde if self.vivo("agente") else None,
            "guia": {k: g.get(k) for k in ("texto", "nivel", "t")} if g.get("texto") else None,
            "respuesta": self.respuesta,
        }
        os.makedirs(os.path.dirname(P.ESTADO_WEB), exist_ok=True)
        P.escribir_json(P.ESTADO_WEB, estado)

    # ------------------------------------------------------------ bucle
    def ciclo(self):
        if panel_abierto() and not self.ocupado():
            if self.activo:
                log("El panel Tk se abrió: atiende él (este servicio espera).")
                self.activo = False
                for clave in ("detector", "plano", "camera", "lidar"):   # que no haya dos cámaras
                    if self.vivo(clave):
                        threading.Thread(target=self.parar, args=(clave, 5), daemon=True).start()
            return
        if not self.activo:
            log("Atiendo la app web (el panel Tk está cerrado).")
            self.activo = True
        self.atender_pedidos()
        self.revisar()
        self.guia_tick()
        self.escribir_estado()

    def salir(self):
        """Al detener el servicio: si estaba mapeando, guarda antes de cerrar."""
        self.apagar_agente("Me piden cerrar: el agente deja de manejar.")
        if self.ubic:
            self.parar("ubicacion", 5)
            borrar(self.ubic["db"])
        if self.sesion and not self.guardando:
            self.terminar("Me piden cerrar: guardo el mapa antes.")
        limite = time.monotonic() + 100
        while self.guardando and time.monotonic() < limite:
            time.sleep(0.3)
        self.saliendo = True
        for clave in list(self.procs):
            self.parar(clave, 5)
        self.voz.cerrar()


def main():
    mapeo = Mapeo()
    if P.kill_patterns([AGENTE_PATRON, AGENTE_CAM_PATRON, MISION_PATRON, RUEDAS_PATRON]):       # de un servicio anterior que murió sin cerrarlo
        log("⚠ Había un agente huérfano: lo cerré.")
        parar_motores()
    if P.kill_patterns(PATRONES_LUGARES):
        log("⚠ Había un grabador o un nodo de ubicación huérfano: lo cerré.")
    if LIDAR_SIMULADO:
        log(f"⚠ PRUEBA: LIDAR simulado (dominio ROS {os.environ.get('ROS_DOMAIN_ID')}).")
    fin = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: fin.set())
    log("Servicio de mapeo listo (2D con el LIDAR, 3D con la cámara).")
    while not fin.is_set():
        try:
            mapeo.ciclo()
        except Exception as e:  # noqa: BLE001  (el servicio no se cae por un pedido raro)
            log(f"⚠ {e.__class__.__name__}: {e}")
        fin.wait(CICLO_S)
    mapeo.salir()
    log("Servicio de mapeo detenido.")


if __name__ == "__main__":
    main()
