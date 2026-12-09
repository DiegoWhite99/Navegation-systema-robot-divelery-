#!/usr/bin/env python3
"""Robot Delivery: panel de control (Jetson Orin Nano · ROS 2 Jazzy · modo 15W).

Páginas:
  MAPEAR     un botón: cámara Orbbec Astra Pro + detector YOLO + RTAB-Map + vista 3D.
  ASISTENTE  Cosmos Reason 2 2B (servicio cosmos-vision) ve la cámara y responde con voz.
  MAPAS      🧪 Pruebas (calibración: calidad automática + revisión) y 🏠 Proyecto (zonas
             aprobadas que se unen en la "casa"). Ver en 3D, renombrar, corregir objetos y
             lugares de entrega.
  AVANZADO   LIDAR 2D + slam_toolbox, controles sueltos, rendimiento y registro.

Archivos de cada mapa (en ~/Documents/ROS/mapas/3d):
  <base>.db (RTAB-Map) · <base>_cloud.ply (nube) · <base>_objetos.json · <base>_info.json
"""

import base64
import glob
import json
import math
import os
import queue
import re
import shlex
import shutil
import signal
import subprocess
import threading
import time
import tkinter as tk
import urllib.request
from datetime import datetime
from tkinter import font as tkfont
from tkinter import messagebox, simpledialog, ttk

# ================================================================ rutas y comandos
ROS_WS = os.path.expanduser("~/Documents/ROS/ros2_ws")
MAPS_DIR = os.path.expanduser("~/Documents/ROS/mapas")
MAPS_3D_DIR = os.path.join(MAPS_DIR, "3d")
PAPELERA_DIR = os.path.join(MAPS_3D_DIR, "papelera")
PROYECTO_DIR = os.path.join(MAPS_DIR, "proyecto")
PROYECTO_JSON = os.path.join(PROYECTO_DIR, "proyecto.json")
CASA_DB = os.path.join(PROYECTO_DIR, "casa.db")
RVIZ_CONFIG = os.path.join(
    ROS_WS, "install/slam_toolbox_bringup/share/slam_toolbox_bringup/rviz/slam_view.rviz")
RVIZ_CAMERA_CONFIG = os.path.expanduser("~/Documents/ROS/rviz/camara_3d.rviz")
RVIZ_MAP_CONFIG = os.path.expanduser("~/Documents/ROS/rviz/mapa_3d.rviz")
PERF_SCRIPT = os.path.expanduser("~/Documents/ROS/modo_15w.sh")
MODO_ENERGIA = "15W"  # presupuesto de energía del robot (nvpmodel ID 0)
SOURCE_CMD = f"source /opt/ros/jazzy/setup.bash && source {ROS_WS}/install/setup.bash"

# tf_publish_rate:=0.0 -> TF estática (con 10 Hz dinámica RTAB-Map perdía imágenes).
CAMERA_CMD = ("ros2 launch astra_camera astra_pro.launch.xml"
              " depth_registration:=true tf_publish_rate:=0.0")
# rgbd_sync junta color+profundidad (la Astra Pro no los sincroniza por hardware).
RTABMAP_CMD = (
    "ros2 launch rtabmap_launch rtabmap.launch.py"
    " rgb_topic:=/camera/color/image_raw depth_topic:=/camera/depth/image_raw"
    " camera_info_topic:=/camera/color/camera_info frame_id:=camera_link"
    " rgbd_sync:=true approx_rgbd_sync:=true approx_sync_max_interval:=0.05"
    " approx_sync:=false visual_odometry:=true rtabmap_viz:={viz} rviz:=false"
    " database_path:={db} sigterm_timeout:=30 sigkill_timeout:=10")
EXPORT_CMD = "rtabmap-export --cloud --output_dir {out} {db}"
VISION_DIR = os.path.expanduser("~/Documents/ROS/vision")
# Archivos compartidos con la web, el servicio robot-mapeo y mapa_web.py (otra carpeta solo en pruebas)
SHM_DIR = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
DETECTOR_CMD = f"{VISION_DIR}/.venv/bin/python {VISION_DIR}/detector_objetos.py"
PLANO_CMD = f"{VISION_DIR}/.venv/bin/python {VISION_DIR}/mapa_web.py"
DETECCIONES_FILE = os.path.expanduser("~/.cache/panel_slam/detecciones.json")
DIR_CLIP = os.path.expanduser("~/.cache/panel_slam/clip")
VISTA_FILE = f"{SHM_DIR}/vista.ppm"  # imagen en vivo con recuadros (la escribe el detector)
RESET_OBJETOS_CMD = "ros2 topic pub --once /deteccion/reiniciar std_msgs/msg/Empty '{}'"
VOZ_CMD = [f"{VISION_DIR}/.venv/bin/python", f"{VISION_DIR}/voz_robot.py"]
COSMOS_URL = "http://127.0.0.1:8090"
COSMOS_APAGAR_S = 120  # fuera del asistente este tiempo -> se apaga Cosmos
# Control manual: el panel manda las teclas al servidor web (robot_web.py), que es el único
# que habla con la ESP32 por WiFi (con su parada de seguridad y la medición del enlace).
MOTORES_URL = os.environ.get("MOTORES_URL", "http://127.0.0.1:6395")   # otro solo en pruebas
PEDIDO_OJOS = f"{SHM_DIR}/pedido_ojos"   # la web pide encender la cámara
# Consola web <-> panel: la web deja pedidos (JSON) en PEDIDOS_DIR y lee ESTADO_WEB.
PEDIDOS_DIR = f"{SHM_DIR}/pedidos"
ESTADO_WEB = f"{SHM_DIR}/estado.json"
PLANO_VIVO = (f"{SHM_DIR}/plano.png", f"{SHM_DIR}/plano.json")
# Vistas desde otros ángulos (cubo): el panel las pide y mapa_web.py las dibuja en la GPU
VISTA_PEDIDA = f"{SHM_DIR}/vista_pedida.json"
VISTA_VIVA = (f"{SHM_DIR}/plano_vista.png", f"{SHM_DIR}/plano_vista.json")
VISOR_CMD = f"{VISION_DIR}/.venv/bin/python {VISION_DIR}/visor_mapa.py"

SYSTEM_PROMPT_COSMOS = (
    "Eres el sistema de visión de un robot de reparto (delivery) que trabaja dentro de "
    "oficinas. Ves la imagen real de su cámara 3D (Orbbec Astra Pro) y además recibes: los "
    "objetos que detecta YOLO con su distancia medida por la cámara de profundidad, y los "
    "objetos ya ubicados en el mapa 3D de la oficina.\n"
    "Tu trabajo:\n"
    "1) Identificar qué hay y dónde está (a la izquierda, al frente, a la derecha, y a qué "
    "distancia).\n"
    "2) Señalar obstáculos en el camino del robot y decir si el paso al frente está libre.\n"
    "3) Ayudar a reconocer destinos de entrega (oficinas, escritorios, puertas, recepción).\n"
    "Reglas:\n"
    "- Responde SIEMPRE en español de Colombia, directo y breve (máximo 4 frases).\n"
    "- Describe solo lo que realmente se ve; si no estás seguro, dilo.\n"
    "- Para distancias usa los datos medidos del detector; no inventes números.\n"
    "- Si recibes dos imágenes, la primera es de hace unos segundos y la segunda es la actual.\n"
    "- Tú no mueves los motores: solo informas (la navegación esquiva los obstáculos).\n"
    "- No muestres tu razonamiento: da directamente la respuesta."
)

CAMERA_READY_RE = re.compile(r"device\s+started")
ODOM_RE = re.compile(r"Odom: quality=(\d+)")
RTABMAP_NODES_RE = re.compile(r"rtabmap \((\d+)\): Rate=")
DETECTOR_STATE_RE = re.compile(
    r"Estado: ([\d.]+) det/s, (\d+) ms por imagen, (\d+) objetos en el mapa")
FIN_FRASE_RE = re.compile(r"(.+?[.!?…:;])(\s+|$)", re.S)

KNOWN_2D_PATTERNS = ["ydlidar_ros2_driver_node", "async_slam_toolbox_node",
                     "static_transform_publisher", "rplidar_composition"]
KNOWN_3D_PATTERNS = ["mapa_web.py", "astra_camera_node", "lib/rtabmap_slam/", "lib/rtabmap_odom/",
                     "lib/rtabmap_viz/", "lib/rtabmap_sync/", "detector_objetos.py"]
NOISE = ("cannot undeclare a statically typed parameter", "namespace collision has occurred",
         "failed to set priority", "Dropping image/scan data",
         "Detected not valid consecutive stamps",
         "subscribe_depth and subscribe_rgbd cannot be true",
         "vtkOpenGLPolyDataMapper", "was deprecated for VTK", "setUseVbos")
THROTTLE_S = 3.0
MAX_LOG_LINES = 1500

PROC_NAMES = {
    "bringup": "LIDAR + SLAM 2D", "rviz": "RViz 2D", "camera": "Cámara 3D",
    "rtabmap": "RTAB-Map", "detector": "Detector de objetos", "rviz_cam": "Vista de cámara",
    "rviz_map": "Vista del mapa 3D", "visor3d": "Visor 3D", "inspector": "Inspector de mapas",
    "unir": "Unión de zonas", "plano": "Plano 2D (web)",
}

# ================================================================ estética
# Grafito + plata fría, acentos acero / cian / lima militar, ámbar con moderación.
BG = "#14181e"
PANEL = "#1c222a"
PANEL2 = "#242b35"
LINEA = "#323d4b"
TEXTO = "#dde3ea"
TENUE = "#8b97a6"
ACERO = "#6199d1"
CIAN = "#42bdc2"
LIMA = "#a8c761"
AMBAR = "#f28f29"
ROJO = "#e5534b"
OSCURO = "#0f1216"


def spaced(texto):
    """MAYÚSCULAS con letras separadas (etiquetas)."""
    return " ".join(texto.upper())


def camara_conectada():
    """True si la Orbbec Astra Pro (sensor de profundidad 2bc5:0403) está en el USB."""
    for d in glob.glob("/sys/bus/usb/devices/*"):
        try:
            with open(d + "/idVendor") as f1, open(d + "/idProduct") as f2:
                if f1.read().strip() == "2bc5" and f2.read().strip() == "0403":
                    return True
        except OSError:
            continue
    return False


def run_shell(cmd, new_group=True):
    """Lanza un comando de shell con el entorno de ROS cargado."""
    env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0")
    kwargs = {"preexec_fn": os.setsid} if new_group else {}
    return subprocess.Popen(["bash", "-c", f"{SOURCE_CMD} && {cmd}"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            errors="replace", bufsize=1, env=env, **kwargs)


def kill_patterns(patterns):
    killed = False
    for pattern in patterns:
        if subprocess.run(["pkill", "-9", "-f", pattern], capture_output=True).returncode == 0:
            killed = True
    return killed


# ================================================================ datos de mapas
def base_de(db):
    return os.path.splitext(db)[0]


def fecha_de(db):
    m = re.search(r"(\d{8})_(\d{6})", os.path.basename(db))
    if not m:
        return datetime.fromtimestamp(os.path.getmtime(db))
    return datetime.strptime(m.group(1) + m.group(2), "%Y%m%d%H%M%S")


def leer_json(ruta, defecto):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


def escribir_json(ruta, datos):
    tmp = ruta + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(datos, f, ensure_ascii=False, indent=2)
    os.replace(tmp, ruta)


def leer_info(db):
    info = leer_json(base_de(db) + "_info.json", {})
    info.setdefault("nombre", "Zona " + fecha_de(db).strftime("%d-%b %H:%M"))
    info.setdefault("estado", "prueba")
    info.setdefault("lugares", [])
    info.setdefault("checklist", {})
    if info.get("calidad"):
        # la nube se exporta después de cerrar el mapa: el conteo se lee siempre del archivo
        info["calidad"]["puntos"] = puntos_ply(db)
    return info


def guardar_info(db, info):
    escribir_json(base_de(db) + "_info.json", info)


def leer_objetos(db):
    return leer_json(base_de(db) + "_objetos.json", {"mapa": db, "objetos": []})


def puntos_ply(db):
    try:
        with open(base_de(db) + "_cloud.ply", "rb") as f:
            cabecera = f.read(600).decode("ascii", "ignore")
        m = re.search(r"element vertex (\d+)", cabecera)
        return int(m.group(1)) if m else 0
    except OSError:
        return 0


def medir_calidad(db):
    """Calidad del mapa con rtabmap-info (bloquea: llamar desde un hilo)."""
    proc = run_shell(f"rtabmap-info {db}", new_group=False)
    salida, _ = proc.communicate(timeout=120)
    salida = re.sub(r"\x1b\[[0-9;]*m", "", salida or "")

    def numero(patron, defecto=0.0):
        m = re.search(patron, salida)
        return float(m.group(1)) if m else defecto

    return {
        "db_mtime": os.path.getmtime(db),
        "recorrido_m": round(numero(r"Total odometry length:\s*([\d.]+)"), 2),
        "duracion_s": round(numero(r"Total time:\s*([\d.]+)")),
        "nodos": int(numero(r"Global graph:\s*(\d+) poses")),
        "cierres": int(numero(r"GlobalClosure:\s*(\d+)")),
        "cierres_proximidad": int(numero(r"LocalSpaceClosure:\s*(\d+)")),
        "error_cierre_max_m": numero(r"GlobalClosure:\s*\d+\s*\(length avg: [\d.]+m, std: "
                                     r"[\d.]+m, max: ([\d.]+)m"),
        "puntos": puntos_ply(db),
        "zonas_en_grafo": salida.split("Maps in graph:")[1].split()[0]
        if "Maps in graph:" in salida else "?",
    }


CHEQUEOS_AUTO = [
    ("recorrido", "Recorrido suficiente (2 m o más)"),
    ("nodos", "Mapa con detalle (30 nodos o más)"),
    ("cierres", "Volvió a lugares ya vistos (cierre de ciclo)"),
    ("error", "Error al cerrar el ciclo bajo (30 cm o menos)"),
    ("nube", "Nube 3D densa (100 mil puntos o más)"),
]
CHEQUEOS_MANUALES = [
    ("rectos", "Paredes y muebles se ven rectos, sin dobles (revisar en VER EN 3D)"),
    ("completo", "Se recorrió toda la zona"),
    ("objetos", "Objetos revisados (se borraron los falsos)"),
    ("lugares", "Lugares de entrega marcados"),
]


def evaluar(calidad):
    """Devuelve (semaforo, {chequeo: True/False}) a partir de la calidad medida."""
    if not calidad:
        return "?", {}
    c = {
        "recorrido": calidad["recorrido_m"] >= 2.0,
        "nodos": calidad["nodos"] >= 30,
        "cierres": calidad["cierres"] >= 1,
        "error": calidad["cierres"] >= 1 and calidad["error_cierre_max_m"] <= 0.30,
        "nube": calidad["puntos"] >= 100_000,
    }
    if calidad["recorrido_m"] < 1.0 or calidad["nodos"] < 10:
        return "ROJO", c
    return ("VERDE" if all(c.values()) else "AMARILLO"), c


COLOR_SEMAFORO = {"VERDE": LIMA, "AMARILLO": AMBAR, "ROJO": ROJO, "?": TENUE}


# ================================================================ panel
class Panel(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Robot Delivery")
        self.geometry("1580x1010+0+32")
        self.minsize(1280, 860)
        self.configure(bg=BG)

        self.procs = {k: None for k in PROC_NAMES}
        self._was_alive = {k: False for k in PROC_NAMES}
        self._expected_stop = set()
        self.out_queue = queue.Queue()
        self._last_seen = {}
        self.camera_ready = False
        self.busy_3d = False
        self.sesion_db = None
        self.chat_hist = []
        self.chat_busy = False
        self.voz_proc = None
        self.voz_lock = threading.Lock()
        self._voz_buf = ""
        self._hablar = False
        self.modo_mapas = "prueba"
        self.mapa_sel = None
        self.guia = {"activa": False, "q": None, "q_t": 0.0, "nodos": 0, "nodos_t": 0.0,
                     "inicio": 0.0, "avisos": {}}
        self._img_vista = None
        self._vista_mtime = 0.0
        self._vista_estado = None
        self._ultimo_ve = 0.0
        self._pagina = None  # página visible: la vista en vivo solo se dibuja en «asistente»
        self._ultimo_cosmos = 0.0
        self._cosmos_cambiando = False   # start/stop del servicio en curso
        self._cosmos_salida = None       # cuándo se salió del asistente (para apagarlo luego)

        self._fuentes()
        self._estilo()
        self._construir()
        self.mostrar("mapear")
        self._poll_status()
        self._drain_output()
        self._monitor_sistema()
        self._actualizar_vista()
        self._guia_tick()
        threading.Thread(target=self._leer_energia, daemon=True).start()
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ------------------------------------------------------------ estilo
    def _fuentes(self):
        familias = set(tkfont.families(self))
        sans = next((f for f in ("Space Grotesk", "Inter", "DejaVu Sans") if f in familias),
                    "TkDefaultFont")
        mono = next((f for f in ("JetBrains Mono", "DejaVu Sans Mono", "Noto Sans Mono")
                     if f in familias), "TkFixedFont")
        self.F_TITULO = (sans, 17, "bold")
        self.F_H2 = (sans, 13, "bold")
        self.F_ETIQ = (sans, 8, "bold")
        self.F_TXT = (sans, 11)
        self.F_PEQ = (sans, 9)
        self.F_BTN = (sans, 10, "bold")
        self.F_BIG_BTN = (sans, 15, "bold")
        self.F_NUM = (mono, 20, "bold")
        self.F_MONO = (mono, 10)

    def _estilo(self):
        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure("Treeview", background=PANEL, fieldbackground=PANEL, foreground=TEXTO,
                     rowheight=28, borderwidth=0, font=self.F_TXT)
        st.map("Treeview", background=[("selected", ACERO)], foreground=[("selected", OSCURO)])
        st.configure("Treeview.Heading", background=PANEL2, foreground=TENUE, relief="flat",
                     font=self.F_ETIQ)
        st.map("Treeview.Heading", background=[("active", LINEA)])
        st.configure("Vertical.TScrollbar", background=PANEL2, troughcolor=PANEL,
                     bordercolor=PANEL, arrowcolor=TENUE)

    def boton(self, padre, texto, comando, color=PANEL2, fg=TEXTO, fuente=None, **kw):
        b = tk.Button(padre, text=texto, command=comando, bg=color, fg=fg,
                      activebackground=LINEA if color == PANEL2 else color,
                      activeforeground=fg, relief="flat", bd=0, highlightthickness=0,
                      font=fuente or self.F_BTN, cursor="hand2", padx=14, pady=8,
                      disabledforeground="#5b6573", **kw)
        return b

    def etiqueta(self, padre, texto, fuente=None, fg=TEXTO, bg=None, **kw):
        return tk.Label(padre, text=texto, font=fuente or self.F_TXT, fg=fg,
                        bg=bg or padre["bg"], **kw)

    def marco(self, padre, bg=PANEL, **kw):
        return tk.Frame(padre, bg=bg, highlightbackground=LINEA, highlightthickness=1, **kw)

    def cuadrito(self, padre, color=TENUE):
        c = tk.Frame(padre, bg=color, width=10, height=10)
        c.pack_propagate(False)
        return c

    # ------------------------------------------------------------ estructura
    def _construir(self):
        # ---- encabezado
        cab = tk.Frame(self, bg=OSCURO, height=62)
        cab.pack(fill="x")
        cab.pack_propagate(False)
        izq = tk.Frame(cab, bg=OSCURO)
        izq.pack(side="left", padx=18)
        self.etiqueta(izq, "ROBOT DELIVERY", self.F_TITULO, bg=OSCURO).pack(anchor="w",
                                                                             pady=(8, 0))
        self.etiqueta(izq, spaced("panel de control · jetson orin nano · 15w"), self.F_ETIQ, fg=TENUE,
                      bg=OSCURO).pack(anchor="w")
        der = tk.Frame(cab, bg=OSCURO)
        der.pack(side="right", padx=14)
        self.chip_motores = self._chip(der, "MOTORES (ESP32)", "buscando…")
        self.chip_cosmos = self._chip(der, "COSMOS", "…")
        self.chip_energia = self._chip(der, "ENERGÍA", "…")
        ram = tk.Frame(der, bg=OSCURO)
        ram.pack(side="left", padx=10)
        self.etiqueta(ram, spaced("ram"), self.F_ETIQ, fg=TENUE, bg=OSCURO).pack(anchor="w")
        self.lbl_ram = self.etiqueta(ram, "…", self.F_MONO, bg=OSCURO)
        self.lbl_ram.pack(anchor="w")
        self.barra_ram = tk.Canvas(ram, width=130, height=6, bg=PANEL2, highlightthickness=0)
        self.barra_ram.pack(anchor="w", pady=(2, 0))

        # ---- cuerpo: menú + páginas
        cuerpo = tk.Frame(self, bg=BG)
        cuerpo.pack(fill="both", expand=True)
        menu = tk.Frame(cuerpo, bg=OSCURO, width=168)
        menu.pack(side="left", fill="y")
        menu.pack_propagate(False)
        self.contenido = tk.Frame(cuerpo, bg=BG)
        self.contenido.pack(side="left", fill="both", expand=True)

        self.paginas, self.botones_menu = {}, {}
        for clave, texto in (("mapear", "MAPEAR"), ("asistente", "ASISTENTE"),
                             ("mapas", "MAPAS"), ("avanzado", "AVANZADO")):
            fila = tk.Frame(menu, bg=OSCURO, cursor="hand2")
            fila.pack(fill="x", pady=(12 if clave == "mapear" else 2, 0))
            marca = tk.Frame(fila, bg=OSCURO, width=5)
            marca.pack(side="left", fill="y")
            lbl = tk.Label(fila, text=spaced(texto), font=self.F_BTN, fg=TENUE, bg=OSCURO,
                           anchor="w", padx=16, pady=14, cursor="hand2")
            lbl.pack(side="left", fill="x", expand=True)
            for w in (fila, lbl):
                w.bind("<Button-1>", lambda _e, c=clave: self.mostrar(c))
            self.botones_menu[clave] = (marca, lbl)
            pagina = tk.Frame(self.contenido, bg=BG)
            pagina.place(relx=0, rely=0, relwidth=1, relheight=1)
            self.paginas[clave] = pagina

        self._pagina_mapear(self.paginas["mapear"])
        self._pagina_asistente(self.paginas["asistente"])
        self._pagina_mapas(self.paginas["mapas"])
        self._pagina_avanzado(self.paginas["avanzado"])

    def _chip(self, padre, titulo, valor):
        f = tk.Frame(padre, bg=OSCURO)
        f.pack(side="left", padx=10)
        self.etiqueta(f, spaced(titulo), self.F_ETIQ, fg=TENUE, bg=OSCURO).pack(anchor="w")
        fila = tk.Frame(f, bg=OSCURO)
        fila.pack(anchor="w")
        cuadro = self.cuadrito(fila)
        cuadro.pack(side="left", padx=(0, 6))
        lbl = self.etiqueta(fila, valor, self.F_MONO, bg=OSCURO)
        lbl.pack(side="left")
        return cuadro, lbl

    def _poner_chip(self, chip, texto, color):
        chip[0].configure(bg=color)
        chip[1].configure(text=texto)

    def mostrar(self, clave):
        self._pagina = clave
        self.paginas[clave].tkraise()
        for c, (marca, lbl) in self.botones_menu.items():
            activo = c == clave
            marca.configure(bg=ACERO if activo else OSCURO)
            lbl.configure(fg=TEXTO if activo else TENUE, bg=PANEL if activo else OSCURO)
            lbl.master.configure(bg=PANEL if activo else OSCURO)
        if clave == "mapas":
            self.refrescar_mapas()
        if clave == "asistente":
            self._cosmos_salida = None
            self.cosmos_servicio(True)
        elif self._cosmos_salida is None:
            self._cosmos_salida = time.time()

    # ------------------------------------------------------------ Cosmos bajo demanda
    # Cosmos ocupa ~2.7 GB de RAM: solo se enciende en ASISTENTE y se apaga al mapear
    # o tras COSMOS_APAGAR_S fuera del asistente (así la cámara y el mapa van fluidos).
    def cosmos_servicio(self, encender):
        activo = subprocess.run(["systemctl", "is-active", "--quiet", "cosmos-vision"]).returncode == 0
        if encender == activo or self._cosmos_cambiando:
            return
        self._cosmos_cambiando = True
        self._log("Encendiendo Cosmos (tarda unos segundos)…" if encender
                  else "Apagando Cosmos para liberar memoria (~2.7 GB).")
        if encender:
            self._poner_chip(self.chip_cosmos, "cargando…", AMBAR)

        def hilo():
            r = subprocess.run(["sudo", "-n", "systemctl", "start" if encender else "stop",
                                "cosmos-vision"], capture_output=True, text=True)
            if r.returncode != 0:
                self.out_queue.put(("panel", f"⚠ No pude {'encender' if encender else 'apagar'} "
                                           f"Cosmos: {r.stderr.strip()[:120]}"))
            self._cosmos_cambiando = False
            self._ultimo_cosmos = 0.0
        threading.Thread(target=hilo, daemon=True).start()

    # ------------------------------------------------------------ página MAPEAR
    def _pagina_mapear(self, p):
        """Consola: video en vivo + plano 2D + mapear + puntos de referencia + W A S D."""
        cont = tk.Frame(p, bg=BG)
        cont.pack(fill="both", expand=True, padx=18, pady=12)

        # ---- fila 1: nombre de la zona + botón grande + guía
        arriba = tk.Frame(cont, bg=BG)
        arriba.pack(fill="x")
        self.etiqueta(arriba, spaced("zona"), self.F_ETIQ, fg=TENUE, bg=BG).pack(side="left")
        self.entry_zona = tk.Entry(arriba, font=self.F_H2, bg=PANEL, fg=TEXTO, width=22,
                                   insertbackground=TEXTO, relief="flat",
                                   highlightthickness=1, highlightbackground=LINEA,
                                   highlightcolor=ACERO)
        self.entry_zona.pack(side="left", ipady=7, padx=(8, 10))
        self.entry_zona.insert(0, "Oficina 1")
        self.btn_mapear = self.boton(arriba, "▶   EMPEZAR A MAPEAR", self.toggle_mapeo, color=LIMA,
                                     fg=OSCURO, fuente=self.F_BIG_BTN)
        self.btn_mapear.configure(pady=8, width=24)
        self.btn_mapear.pack(side="left")
        guia = self.marco(arriba, bg=PANEL)
        guia.pack(side="left", fill="x", expand=True, padx=(12, 0))
        fila_g = tk.Frame(guia, bg=PANEL)
        fila_g.pack(fill="x", padx=10, pady=8)
        self.guia_cuadro = self.cuadrito(fila_g, TENUE)
        self.guia_cuadro.pack(side="left", padx=(0, 8))
        self.lbl_guia = self.etiqueta(fila_g, "Te voy guiando por voz mientras mapeas.",
                                      self.F_TXT, anchor="w", justify="left", wraplength=560)
        self.lbl_guia.pack(side="left", fill="x", expand=True)
        self.guia_voz = tk.BooleanVar(value=True)
        tk.Checkbutton(fila_g, text="🔊", variable=self.guia_voz, bg=PANEL, fg=TEXTO,
                       selectcolor=PANEL2, activebackground=PANEL, activeforeground=TEXTO,
                       font=self.F_BTN, highlightthickness=0, bd=0).pack(side="right")

        # ---- fila 2: video en vivo | plano 2D
        medio = tk.Frame(cont, bg=BG)
        medio.pack(fill="both", expand=True, pady=(12, 0))
        for c in range(2):
            medio.columnconfigure(c, weight=1, uniform="m")
        medio.rowconfigure(0, weight=1)

        cv = self.marco(medio, bg=PANEL)
        cv.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        cab = tk.Frame(cv, bg=PANEL)
        cab.pack(fill="x", padx=12, pady=(8, 4))
        self.etiqueta(cab, spaced("cámara en vivo"), self.F_ETIQ, fg=CIAN).pack(side="left")
        self.btn_cam_on = self.boton(cab, "👁  ENCENDER CÁMARA", self.encender_ojos)
        self.btn_cam_on.configure(pady=2)
        self.btn_cam_on.pack(side="right")
        self.lbl_video = tk.Label(cv, bg=OSCURO, fg=TENUE, font=self.F_H2,
                                  text="Cámara apagada\n\nSe enciende al mapear, al activar el "
                                       "control\no con 👁 ENCENDER CÁMARA")
        self.lbl_video.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        cp = self.marco(medio, bg=PANEL)
        cp.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        cab = tk.Frame(cp, bg=PANEL)
        cab.pack(fill="x", padx=12, pady=(8, 4))
        self.etiqueta(cab, spaced("plano en vivo"), self.F_ETIQ, fg=CIAN).pack(side="left")
        self.lbl_plano_vista = self.etiqueta(cab, "ARRIBA", self.F_PEQ, fg=CIAN)
        self.lbl_plano_vista.pack(side="left", padx=(10, 0))
        self._calor_plano = False
        self.btn_calor = tk.Button(cab, text="🔥 CALOR", command=self._alternar_calor,
                                   bg=PANEL2, fg=TEXTO, activebackground=AMBAR,
                                   activeforeground=OSCURO, relief="flat", bd=0, padx=8,
                                   font=self.F_PEQ, cursor="hand2")
        self.btn_calor.pack(side="left", padx=(10, 0))
        self.lbl_plano_info = self.etiqueta(cab, "", self.F_PEQ, fg=TENUE)
        self.lbl_plano_info.pack(side="right")
        self.cv_plano = tk.Canvas(cp, bg=OSCURO, highlightthickness=0)
        self.cv_plano.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        self._vista_plano = (90.0, 90.0)     # (yaw, pitch): arriba con x a la derecha
        try:
            import sys
            if VISION_DIR not in sys.path:
                sys.path.insert(0, VISION_DIR)
            import cubo_vistas
            self._cubo_vistas = cubo_vistas
            self.cubo_plano = cubo_vistas.CuboVistas(self.cv_plano, self._cambiar_vista_plano,
                                                     bg=OSCURO, tam=116,
                                                     fuente=("DejaVu Sans", 8, "bold"))
            self.cubo_plano.place(relx=1.0, x=-6, y=6, anchor="ne")
        except Exception as e:  # noqa: BLE001  (sin cubo el plano sigue funcionando)
            self._cubo_vistas = None
            self._log(f"⚠ cubo de vistas: {e}")

        # ---- fila 3: control W A S D | puntos de referencia
        abajo = tk.Frame(cont, bg=BG)
        abajo.pack(fill="x", pady=(12, 0))
        for c in range(2):
            abajo.columnconfigure(c, weight=1, uniform="a")
        col_cm = tk.Frame(abajo, bg=BG)
        col_cm.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        self._seccion_control_manual(col_cm)

        ref = self.marco(abajo, bg=PANEL)
        ref.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        cab = tk.Frame(ref, bg=PANEL)
        cab.pack(fill="x", padx=14, pady=(10, 6))
        self.etiqueta(cab, spaced("puntos de referencia"), self.F_ETIQ, fg=CIAN).pack(side="left")
        fila = tk.Frame(ref, bg=PANEL)
        fila.pack(fill="x", padx=14)
        self.entry_lugar = tk.Entry(fila, font=self.F_H2, bg=PANEL2, fg=TEXTO,
                                    insertbackground=TEXTO, relief="flat",
                                    highlightthickness=1, highlightbackground=LINEA,
                                    highlightcolor=ACERO)
        self.entry_lugar.pack(side="left", fill="x", expand=True, ipady=6)
        self.entry_lugar.bind("<Return>", lambda _e: self._marcar_desde_consola())
        self.boton(fila, "📍  MARCAR AQUÍ", self._marcar_desde_consola, color=AMBAR,
                   fg=OSCURO).pack(side="left", padx=(8, 0))
        self.lbl_ref = self.etiqueta(ref, "Maneja hasta el lugar, escribe su nombre y márcalo.",
                                     self.F_PEQ, fg=TENUE, anchor="w")
        self.lbl_ref.pack(fill="x", padx=14, pady=(6, 2))
        self.lbl_lugares = self.etiqueta(ref, "—", self.F_TXT, anchor="w", justify="left")
        self.lbl_lugares.pack(fill="x", padx=14, pady=(0, 10))

        # ---- fila 4: tarjetas de estado (compactas)
        tarjetas = tk.Frame(cont, bg=BG)
        tarjetas.pack(fill="x", pady=(12, 0))
        self.tarjetas = {}
        for i, (clave, titulo) in enumerate((("camara", "cámara"), ("odom", "odometría"),
                                             ("mapa", "mapa"), ("objetos", "objetos"))):
            t = self.marco(tarjetas)
            t.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else 8, 0))
            tarjetas.columnconfigure(i, weight=1)
            cab = tk.Frame(t, bg=PANEL)
            cab.pack(fill="x", padx=12, pady=(8, 0))
            cuadro = self.cuadrito(cab)
            cuadro.pack(side="left", padx=(0, 8))
            self.etiqueta(cab, spaced(titulo), self.F_ETIQ, fg=TENUE).pack(side="left")
            valor = self.etiqueta(t, "—", self.F_H2)
            valor.pack(anchor="w", padx=12, pady=(2, 0))
            detalle = self.etiqueta(t, "", self.F_PEQ, fg=TENUE)
            detalle.pack(anchor="w", padx=12, pady=(0, 8))
            self.tarjetas[clave] = (cuadro, valor, detalle)
        self._tarjetas_reposo()
        self._img_video = self._img_plano = None
        self._video_mtime = self._plano_t = 0
        self.after(300, self._consola_vista_tick)

    def _marcar_desde_consola(self):
        ok, msg = self.guardar_lugar(self.entry_lugar.get())
        self.lbl_ref.configure(text=msg, fg=LIMA if ok else AMBAR)
        if ok:
            self.entry_lugar.delete(0, "end")
            self.focus_set()   # para seguir manejando con las teclas

    def _consola_vista_tick(self):
        """Video y plano de la consola (solo cuando MAPEAR está a la vista)."""
        espera = 1000
        if self._pagina == "mapear":
            espera = 150
            try:
                self._consola_video()
                if time.time() - getattr(self, "_t_plano_rev", 0) > 0.5:
                    self._t_plano_rev = time.time()
                    self._consola_plano()
            except Exception:  # noqa: BLE001  (archivo reemplazándose, ventana cambiando…)
                pass
        self.after(espera, self._consola_vista_tick)

    def _consola_video(self):
        from PIL import Image, ImageTk
        fresca = (os.path.exists(VISTA_FILE) and self._alive("detector")
                  and time.time() - os.path.getmtime(VISTA_FILE) < 3)
        if not fresca:
            if self._img_video is not None or not self.lbl_video.cget("text"):
                self._img_video = None
                self.lbl_video.configure(image="", text=(
                    "Encendiendo la cámara…" if self._alive("camera") or self._alive("detector")
                    else "Cámara apagada\n\nSe enciende al mapear, al activar el control\n"
                         "o con 👁 ENCENDER CÁMARA"))
            return
        mt = os.path.getmtime(VISTA_FILE)
        if mt == self._video_mtime:
            return
        self._video_mtime = mt
        w, h = max(self.lbl_video.winfo_width(), 320), max(self.lbl_video.winfo_height(), 240)
        im = Image.open(VISTA_FILE)
        esc = min(w / im.width, h / im.height)
        im = im.resize((max(1, int(im.width * esc)), max(1, int(im.height * esc))), Image.BILINEAR)
        self._img_video = ImageTk.PhotoImage(im)
        self.lbl_video.configure(image=self._img_video, text="")

    def _alternar_calor(self):
        """Mapa de calor de distancias: rojo = el robot no cabe, verde = libre; pasos medidos."""
        self._calor_plano = not self._calor_plano
        self.btn_calor.configure(bg=AMBAR if self._calor_plano else PANEL2,
                                 fg=OSCURO if self._calor_plano else TEXTO,
                                 text="🔥 CALOR ✓" if self._calor_plano else "🔥 CALOR")
        self._img_plano_vista = None
        self._plano_t = None
        self._vista_mtime = 0
        self._t_plano_rev = 0

    def _cambiar_vista_plano(self, yaw, pitch):
        self._vista_plano = (yaw, pitch)
        if self._cubo_vistas:
            self.lbl_plano_vista.configure(text=self._cubo_vistas.nombre_vista(yaw, pitch))
        self._plano_t = None              # redibujar ya
        self._vista_mtime = 0
        self._t_plano_rev = 0

    def _consola_plano_vista(self, lugares):
        """Vista desde otro ángulo: se la pide a mapa_web.py (GPU) y se muestra tal cual."""
        from PIL import Image, ImageTk
        c = self.cv_plano
        W, H = c.winfo_width(), c.winfo_height()
        yaw, pitch = self._vista_plano
        modo = "calor" if self._calor_plano else "real"
        pedido = {"t": time.time(), "yaw": yaw, "pitch": pitch, "zoom": 1.0, "W": W, "H": H,
                  "modo": modo,
                  "lugares": [{"nombre": l["nombre"], "x": l["x"], "y": l["y"]} for l in lugares]}
        escribir_json(VISTA_PEDIDA, pedido)
        meta = leer_json(VISTA_VIVA[1], {}) if os.path.exists(VISTA_VIVA[1]) else {}
        vigente = (meta and meta.get("modo", "real") == modo
                   and abs(meta.get("yaw", 999) - yaw) < 0.5
                   and abs(meta.get("pitch", 999) - pitch) < 0.5
                   and time.time() - meta.get("t", 0) < 5)
        if not vigente:
            if getattr(self, "_img_plano_vista", None) is None:
                c.delete("all")
                c.create_text(W / 2, H / 2, fill=TENUE, font=self.F_H2, justify="center",
                              text="Dibujando la vista en la GPU…" if modo == "real" else
                              "Calculando distancias entre obstáculos…")
            return
        mt = os.path.getmtime(VISTA_VIVA[0])
        if mt != getattr(self, "_vista_mtime", 0) or getattr(self, "_vista_tam", None) != (W, H):
            self._vista_mtime, self._vista_tam = mt, (W, H)
            im = Image.open(VISTA_VIVA[0]).convert("RGB")
            if im.size != (W, H):
                esc = min(W / im.width, H / im.height)
                im = im.resize((max(1, int(im.width * esc)), max(1, int(im.height * esc))),
                               Image.BILINEAR)
            self._img_plano_vista = ImageTk.PhotoImage(im)
            c.delete("all")
            c.create_image(W / 2, H / 2, image=self._img_plano_vista, anchor="center")

    def _consola_plano(self):
        from PIL import Image, ImageTk
        c = self.cv_plano
        W, H = c.winfo_width(), c.winfo_height()
        meta = leer_json(PLANO_VIVO[1], {}) if os.path.exists(PLANO_VIVO[1]) else {}
        lugares = leer_info(self.sesion_db).get("lugares", []) if self.sesion_db else []
        # lista de puntos de referencia
        texto = ("   ".join(f"{i + 1}· {l['nombre']}" for i, l in enumerate(lugares))
                 if lugares else ("Aún no hay puntos marcados." if self.sesion_db
                                  else "Los puntos se marcan mientras mapeas."))
        if self.lbl_lugares.cget("text") != texto:
            self.lbl_lugares.configure(text=texto, wraplength=max(300, W - 20))
        if self.sesion_db and meta.get("w") and self._alive("plano") \
                and (self._vista_plano != (90.0, 90.0) or self._calor_plano):
            self._consola_plano_vista(lugares)
            self.lbl_plano_info.configure(
                text=f"recorrido {meta.get('recorrido_m', 0):.1f} m · {len(lugares)} puntos")
            return
        self._img_plano_vista = None
        if not self.sesion_db or not meta.get("w"):
            c.delete("all")
            c.create_text(W / 2, H / 2, fill=TENUE, font=self.F_H2, justify="center",
                          text=("Esperando el primer plano…\nmuévete un poco" if self.sesion_db
                                else "Empieza a mapear para ver el plano"))
            self.lbl_plano_info.configure(text="")
            return
        if meta.get("t_mapa") != self._plano_t or getattr(self, "_plano_tam", None) != (W, H):
            self._plano_t, self._plano_tam = meta.get("t_mapa"), (W, H)
            im = Image.open(PLANO_VIVO[0]).convert("RGBA")
            esc = min(W / im.width, H / im.height) * 0.94
            self._plano_esc = esc
            self._plano_off = ((W - im.width * esc) / 2, (H - im.height * esc) / 2)
            fondo = Image.new("RGBA", im.size, (10, 14, 19, 255))
            fondo.alpha_composite(im)
            fondo = fondo.resize((max(1, int(im.width * esc)), max(1, int(im.height * esc))),
                                 Image.BILINEAR)
            self._img_plano = ImageTk.PhotoImage(fondo)
        c.delete("all")
        ox, oy = self._plano_off
        esc = self._plano_esc
        c.create_image(ox, oy, image=self._img_plano, anchor="nw")
        res, (mx, my), mh = meta["res"], meta["origen"], meta["h"]

        def a_pix(x, y):
            return ox + (x - mx) / res * esc, oy + (mh - (y - my) / res) * esc
        for i, l in enumerate(lugares):
            x, y = a_pix(l["x"], l["y"])
            c.create_oval(x - 8, y - 8, x + 8, y + 8, fill=AMBAR, outline="")
            c.create_text(x, y, text=str(i + 1), fill=OSCURO, font=self.F_BTN)
            c.create_text(x, y - 16, text=l["nombre"], fill="#ffd89a", font=self.F_PEQ)
        pose = meta.get("pose")
        if pose:   # cian = posición actual · gris = última conocida (odometría perdida)
            color = CIAN if time.time() - meta.get("t_pose", 0) < 3 else TENUE
            x, y = a_pix(pose["x"], pose["y"])
            yaw = pose["yaw"]
            pts = []
            for ang, r in ((0, 15), (2.5, 10), (math.pi, 4), (-2.5, 10)):
                pts += [x + r * math.cos(yaw + ang), y - r * math.sin(yaw + ang)]
            c.create_oval(x - 18, y - 18, x + 18, y + 18, fill="", outline=color, width=1)
            c.create_polygon(pts, fill=color, outline="")
        self.lbl_plano_info.configure(
            text=f"{meta['w'] * res:.1f} × {mh * res:.1f} m · recorrido "
                 f"{meta.get('recorrido_m', 0):.1f} m · {len(lugares)} puntos")

    # ------------------------------------------------------------ CONSOLA WEB
    def _consola_tick(self):
        try:
            self._atender_pedidos()
            self._escribir_estado_web()
        except Exception as e:  # noqa: BLE001  (la consola nunca debe tumbar el panel)
            self._log(f"⚠ consola web: {e}")
        self.after(300, self._consola_tick)

    def _atender_pedidos(self):
        if not os.path.isdir(PEDIDOS_DIR):
            return
        for nombre in sorted(os.listdir(PEDIDOS_DIR)):
            ruta = os.path.join(PEDIDOS_DIR, nombre)
            pedido = leer_json(ruta, {})
            try:
                os.remove(ruta)
            except OSError:
                pass
            accion = pedido.get("accion")
            if accion == "mapear":
                if self._alive("rtabmap") or self.sesion_db or self.busy_3d:
                    self._respuesta_web("Ya hay un mapeo en curso.", False)
                else:
                    zona = (pedido.get("nombre") or "").strip()[:40]
                    if zona:
                        self.entry_zona.delete(0, "end")
                        self.entry_zona.insert(0, zona)
                    self.mostrar("mapear")
                    self.empezar_mapeo()
                    self._respuesta_web("Empezando a mapear…", True)
            elif accion == "terminar":
                if self._alive("rtabmap") or self.sesion_db:
                    self.terminar_mapeo()
                    self._respuesta_web("Guardando el mapa…", True)
                else:
                    self._respuesta_web("No hay un mapeo en curso.", False)
            elif accion == "lugar":
                ok, msg = self.guardar_lugar(pedido.get("nombre"))
                self._respuesta_web(msg, ok)

    def _respuesta_web(self, texto, ok):
        self._ultima_respuesta_web = {"texto": texto, "ok": ok, "t": time.time()}

    def _escribir_estado_web(self):
        vivo = {k: self._alive(k) for k in ("camera", "detector", "rtabmap", "plano")}
        g = self.guia
        lugares, nombre = [], None
        if self.sesion_db:
            info = leer_info(self.sesion_db)
            lugares, nombre = info.get("lugares", []), info.get("nombre")
        estado = {
            "t": time.time(),
            "mapeando": bool(vivo["rtabmap"] and self.sesion_db),
            "preparando": bool(self.sesion_db and not vivo["rtabmap"] and not self.busy_3d),
            "guardando": bool(self.busy_3d),
            "zona": nombre, "lugares": lugares,
            "nodos": g.get("nodos", 0) if g.get("activa") else 0,
            "odom_q": g.get("q") if g.get("activa") else None,
            "camara": vivo["camera"] and self.camera_ready, "detector": vivo["detector"],
            "respuesta": getattr(self, "_ultima_respuesta_web", None),
        }
        os.makedirs(os.path.dirname(ESTADO_WEB), exist_ok=True)
        escribir_json(ESTADO_WEB, estado)

    # ------------------------------------------------------------ CONTROL MANUAL (W A S D)
    def _seccion_control_manual(self, cont):
        self.cm_activo = False
        self.cm_vel = 35
        self.cm_teclas = {}          # tecla -> [última pulsación, última suelta]
        self.cm_manejando = False
        self.cm_ultimo_estado = 0.0
        self.cm_cola = queue.Queue()
        threading.Thread(target=self._cm_hilo_red, daemon=True).start()

        caja = self.marco(cont, bg=PANEL)
        caja.pack(fill="both", expand=True)
        cab = tk.Frame(caja, bg=PANEL)
        cab.pack(fill="x", padx=14, pady=(10, 6))
        self.cm_cuadro = self.cuadrito(cab, TENUE)
        self.cm_cuadro.pack(side="left", padx=(0, 8))
        self.etiqueta(cab, spaced("control manual"), self.F_ETIQ, fg=CIAN).pack(side="left")
        self.cm_lbl_motor = self.etiqueta(cab, "motores: —", self.F_PEQ, fg=TENUE)
        self.cm_lbl_motor.pack(side="right")

        cuerpo = tk.Frame(caja, bg=PANEL)
        cuerpo.pack(fill="x", padx=14, pady=(0, 12))
        teclas = tk.Frame(cuerpo, bg=PANEL)
        teclas.pack(side="left")
        self.cm_cajas = {}
        for k, fila, col, txt in (("w", 0, 1, "W"), ("a", 1, 0, "A"), ("s", 1, 1, "S"),
                                  ("d", 1, 2, "D")):
            l = tk.Label(teclas, text=txt, width=3, height=1, font=self.F_NUM, bg=PANEL2,
                         fg=TEXTO, relief="flat")
            l.grid(row=fila, column=col, padx=3, pady=3)
            self.cm_cajas[k] = l
        der = tk.Frame(cuerpo, bg=PANEL)
        der.pack(side="left", fill="x", expand=True, padx=(16, 0))
        self.cm_btn = self.boton(der, "🎮  ACTIVAR CONTROL MANUAL", self.cm_alternar, color=ACERO,
                                 fg=OSCURO)
        self.cm_btn.pack(fill="x")
        self.cm_lbl = self.etiqueta(der, "Actívalo y maneja con W A S D o las flechas · "
                                         "Q/E velocidad · ESPACIO frena", self.F_PEQ, fg=TENUE,
                                    anchor="w", justify="left", wraplength=360)
        self.cm_lbl.pack(fill="x", pady=(6, 0))
        self.cm_lbl_vel = self.etiqueta(der, f"velocidad {self.cm_vel}%", self.F_H2, anchor="w")
        self.cm_lbl_vel.pack(fill="x", pady=(4, 0))

        for ev in ("<KeyPress>", "<KeyRelease>"):
            self.bind_all(ev, self._cm_tecla, add="+")
        self.bind("<FocusOut>", lambda _e: self._cm_parar(), add="+")
        self.after(100, self._cm_tick)
        self.after(500, self._consola_tick)

    MAPA_TECLAS = {"w": "w", "a": "a", "s": "s", "d": "d", "up": "w", "left": "a",
                   "down": "s", "right": "d"}

    def cm_alternar(self):
        self.cm_activo = not self.cm_activo
        if self.cm_activo:
            self.focus_set()   # que las teclas no se escriban en el nombre de la zona
            self.cm_btn.configure(text="■  DESACTIVAR CONTROL MANUAL", bg=AMBAR)
            self.cm_cuadro.configure(bg=LIMA)
            self._log("🎮 Control manual activado: W A S D para mover, ESPACIO para frenar.")
            # pestaña con la cámara en vivo y los mismos controles (página web del robot)
            if not self._alive("detector"):
                self.encender_ojos()   # sin ojos encendidos la pestaña no tiene video
        else:
            self._cm_parar()
            self.cm_btn.configure(text="🎮  ACTIVAR CONTROL MANUAL", bg=ACERO)
            self.cm_cuadro.configure(bg=TENUE)
            self._log("Control manual desactivado.")

    def _cm_tecla(self, e):
        if not self.cm_activo or isinstance(e.widget, (tk.Entry, ttk.Entry, tk.Text)):
            return
        k = e.keysym.lower()
        ahora = time.monotonic()
        if e.type == tk.EventType.KeyPress:
            if k == "space":
                self._cm_parar()
            elif k == "q":
                self._cm_set_vel(self.cm_vel - 5)
            elif k == "e":
                self._cm_set_vel(self.cm_vel + 5)
        k = self.MAPA_TECLAS.get(k)
        if not k:
            return
        t = self.cm_teclas.setdefault(k, [0.0, 0.0])
        t[0 if e.type == tk.EventType.KeyPress else 1] = ahora

    def _cm_set_vel(self, v):
        self.cm_vel = max(10, min(100, v))
        self.cm_lbl_vel.configure(text=f"velocidad {self.cm_vel}%")

    def _cm_presionada(self, k, ahora):
        # X11 repite la tecla como suelta+pulsa casi simultáneas: se ignora una suelta
        # si llega otra pulsación en < 60 ms
        t = self.cm_teclas.get(k)
        return bool(t) and (t[0] >= t[1] or (ahora - t[1] < 0.06 and t[0] > 0))

    def _cm_tick(self):
        ahora = time.monotonic()
        p = {k for k in "wasd" if self.cm_activo and self._cm_presionada(k, ahora)}
        for k, l in self.cm_cajas.items():
            l.configure(bg=LIMA if k in p else PANEL2, fg=OSCURO if k in p else TEXTO)
        w, s_, a, d = ("w" in p), ("s" in p), ("a" in p), ("d" in p)
        dirc = ("REV" if s_ and not w else "LEFT" if a and not d else "RIGHT" if d and not a
                else "FWD" if w else None)
        if dirc:
            self.cm_manejando = True
            self.cm_cola.put(("/api/manejar", {"dir": dirc, "vel": self.cm_vel}))
        elif self.cm_manejando:
            self._cm_parar()
        if ahora - self.cm_ultimo_estado > 1.0:
            self.cm_ultimo_estado = ahora
            self.cm_cola.put(("estado", None))
        self.after(100, self._cm_tick)

    def _cm_parar(self):
        self.cm_teclas.clear()
        self.cm_manejando = False
        self.cm_cola.put(("/api/parar", {}))

    def _cm_hilo_red(self):
        """Envía las órdenes sin congelar la ventana (si se acumulan, solo vale la última)."""
        while True:
            ruta, datos = self.cm_cola.get()
            while not self.cm_cola.empty():   # descartar órdenes viejas, quedarse con la última
                siguiente = self.cm_cola.get()
                if siguiente[0] == "/api/parar" or ruta != "/api/parar":
                    ruta, datos = siguiente
            try:
                if ruta == "estado":
                    with urllib.request.urlopen(MOTORES_URL + "/api/motores", timeout=1) as r:
                        d = json.loads(r.read())
                    txt = ("motores: conectados" if d.get("conectada") else
                           "motores: " + (d.get("error") or "sin conexión"))
                    self.out_queue.put(("cm_motor", (txt, d.get("conectada"), d.get("puerto"))))
                else:
                    req = urllib.request.Request(MOTORES_URL + ruta, json.dumps(datos).encode(),
                                                 {"Content-Type": "application/json"})
                    urllib.request.urlopen(req, timeout=0.5).read()
            except Exception:  # noqa: BLE001
                self.out_queue.put(("cm_motor", ("motores: servidor web apagado (delivery)",
                                                 False, None)))

    def _tarjeta(self, clave, valor, detalle="", color=TENUE):
        cuadro, v, d = self.tarjetas[clave]
        cuadro.configure(bg=color)
        v.configure(text=valor)
        d.configure(text=detalle)

    def _tarjetas_reposo(self):
        self._tarjeta("camara", "Apagada", "Se enciende con el botón de arriba")
        self._tarjeta("odom", "—", "Calidad del seguimiento de la cámara")
        self._tarjeta("mapa", "—", "Nodos (fotos clave) del mapa")
        self._tarjeta("objetos", "—", "Objetos ubicados en el mapa")

    # ------------------------------------------------------------ página ASISTENTE
    def _pagina_asistente(self, p):
        cont = tk.Frame(p, bg=BG)
        cont.pack(fill="both", expand=True, padx=22, pady=16)
        cab = tk.Frame(cont, bg=BG)
        cab.pack(fill="x")
        self.etiqueta(cab, "Asistente Cosmos", self.F_TITULO, bg=BG).pack(side="left")
        self.btn_ojos = self.boton(cab, "👁  ENCENDER OJOS", self.encender_ojos)
        self.btn_ojos.pack(side="right")
        self.lbl_ojos = self.etiqueta(cont, "", self.F_PEQ, fg=TENUE, bg=BG)
        self.lbl_ojos.pack(anchor="w", pady=(2, 10))

        # ---- cámara en vivo (con los recuadros del detector) + lo que ve ahora
        vista = tk.Frame(cont, bg=BG)
        vista.pack(fill="x", pady=(0, 10))
        cuadro = tk.Frame(vista, bg=OSCURO, width=482, height=362, highlightthickness=1,
                          highlightbackground=LINEA)
        cuadro.pack(side="left")
        cuadro.pack_propagate(False)
        self.lbl_vista = tk.Label(cuadro, bg=OSCURO, fg=TENUE, font=self.F_TXT,
                                  text="Cámara apagada\n\nPresiona  👁 ENCENDER OJOS")
        self.lbl_vista.pack(fill="both", expand=True)
        ve = self.marco(vista)
        ve.pack(side="left", fill="both", expand=True, padx=(10, 0))
        self.etiqueta(ve, spaced("lo que ve ahora"), self.F_ETIQ, fg=CIAN).pack(
            anchor="w", padx=12, pady=(10, 6))
        self.lbl_ve = self.etiqueta(ve, "—", self.F_PEQ, justify="left", anchor="nw",
                                    wraplength=230)
        self.lbl_ve.pack(fill="both", expand=True, padx=12, pady=(0, 10))

        abajo = tk.Frame(cont, bg=BG)
        abajo.pack(side="bottom", fill="x")
        rapidas = tk.Frame(abajo, bg=BG)
        rapidas.pack(fill="x", pady=(8, 0))
        for i, (etq, preg, dos) in enumerate((
                ("¿Qué ves?", "¿Qué ves ahora frente a la cámara?", False),
                ("¿Paso libre?", "¿El paso al frente está libre? ¿Hay obstáculos?", False),
                ("¿Qué cambió?", "Compara la imagen de hace unos segundos con la actual: "
                                 "¿qué cambió o se movió?", True),
                ("¿Qué hay en el mapa?", "¿Qué objetos has identificado en el mapa?", False))):
            self.boton(rapidas, etq, lambda p_=preg, d=dos: self.preguntar(p_, d)).grid(
                row=0, column=i, sticky="ew", padx=(0 if i == 0 else 6, 0))
            rapidas.columnconfigure(i, weight=1)
        fila = tk.Frame(abajo, bg=BG)
        fila.pack(fill="x", pady=(8, 0))
        self.chat_entry = tk.Entry(fila, font=self.F_H2, bg=PANEL, fg=TEXTO,
                                   insertbackground=TEXTO, relief="flat", highlightthickness=1,
                                   highlightbackground=LINEA, highlightcolor=ACERO)
        self.chat_entry.pack(side="left", fill="x", expand=True, ipady=8)
        self.chat_entry.bind("<Return>", lambda _e: self.preguntar())
        self.btn_send = self.boton(fila, "ENVIAR", self.preguntar, color=ACERO, fg=OSCURO)
        self.btn_send.pack(side="left", padx=(8, 0), fill="y")
        self.voz_activa = tk.BooleanVar(value=True)
        tk.Checkbutton(fila, text="🔊 VOZ", variable=self.voz_activa, command=self._cambio_voz,
                       bg=BG, fg=TEXTO, selectcolor=PANEL, activebackground=BG,
                       activeforeground=TEXTO, font=self.F_BTN, highlightthickness=0,
                       bd=0).pack(side="left", padx=(10, 0))

        marco = self.marco(cont, bg=OSCURO)
        marco.pack(fill="both", expand=True)
        self.chat_text = tk.Text(marco, bg=OSCURO, fg=TEXTO, font=self.F_TXT, relief="flat",
                                 wrap="word", padx=14, pady=12, highlightthickness=0,
                                 spacing1=2, spacing3=4)
        self.chat_text.pack(fill="both", expand=True)
        self.chat_text.tag_configure("yo", foreground=ACERO, font=self.F_BTN)
        self.chat_text.tag_configure("bot", foreground=LIMA, font=self.F_BTN)
        self.chat_text.tag_configure("sistema", foreground=TENUE, font=self.F_PEQ)
        self.chat_text.configure(state="disabled")
        self._chat_insert("Cosmos ve la imagen de la cámara y los datos del detector, y te "
                          "responde con voz. Cada respuesta tarda unos 5 s.\n\n", "sistema")

    # ------------------------------------------------------------ página MAPAS
    def _pagina_mapas(self, p):
        cont = tk.Frame(p, bg=BG)
        cont.pack(fill="both", expand=True, padx=22, pady=16)
        cab = tk.Frame(cont, bg=BG)
        cab.pack(fill="x")
        self.etiqueta(cab, "Mapas", self.F_TITULO, bg=BG).pack(side="left")
        self.btn_seg = {}
        seg = tk.Frame(cab, bg=LINEA)
        seg.pack(side="left", padx=18)
        for clave, texto in (("prueba", "🧪  PRUEBAS"), ("proyecto", "🏠  PROYECTO")):
            b = self.boton(seg, texto, lambda c=clave: self._modo_mapas(c))
            b.pack(side="left", padx=1, pady=1)
            self.btn_seg[clave] = b
        self.boton(cab, "↻", self.refrescar_mapas).pack(side="right")

        self.lbl_modo = self.etiqueta(cont, "", self.F_PEQ, fg=TENUE, bg=BG, justify="left")
        self.lbl_modo.pack(anchor="w", pady=(6, 8))

        # barra del proyecto (solo en modo proyecto)
        self.barra_proyecto = tk.Frame(cont, bg=BG)
        self.etiqueta(self.barra_proyecto, spaced("proyecto"), self.F_ETIQ, fg=TENUE,
                      bg=BG).pack(side="left")
        self.entry_proyecto = tk.Entry(self.barra_proyecto, font=self.F_TXT, bg=PANEL, fg=TEXTO,
                                       insertbackground=TEXTO, relief="flat", width=22,
                                       highlightthickness=1, highlightbackground=LINEA)
        self.entry_proyecto.pack(side="left", padx=8, ipady=4)
        self.entry_proyecto.bind("<FocusOut>", lambda _e: self._guardar_nombre_proyecto())
        self.entry_proyecto.bind("<Return>", lambda _e: self._guardar_nombre_proyecto())
        self.boton(self.barra_proyecto, "🔗  UNIR ZONAS EN LA CASA", self.unir_casa,
                   color=ACERO, fg=OSCURO).pack(side="left", padx=(8, 0))
        self.boton(self.barra_proyecto, "🏠  VER CASA EN 3D", self.ver_casa).pack(
            side="left", padx=(8, 0))

        lista = tk.Frame(cont, bg=BG)
        lista.pack(fill="x")
        cols = ("nombre", "fecha", "recorrido", "nodos", "cierres", "objetos", "lugares",
                "calidad")
        self.tabla = ttk.Treeview(lista, columns=cols, show="headings", height=7,
                                  selectmode="browse")
        for col, titulo, ancho in (("nombre", "NOMBRE", 160), ("fecha", "FECHA", 100),
                                   ("recorrido", "RECORRIDO", 82), ("nodos", "NODOS", 56),
                                   ("cierres", "CIERRES", 62), ("objetos", "OBJ.", 44),
                                   ("lugares", "LUG.", 44), ("calidad", "CALIDAD", 118)):
            self.tabla.heading(col, text=titulo, anchor="w")
            self.tabla.column(col, width=ancho, anchor="w", stretch=col == "nombre")
        for sem, color in COLOR_SEMAFORO.items():
            self.tabla.tag_configure(sem, foreground=color)
        barra = ttk.Scrollbar(lista, orient="vertical", command=self.tabla.yview)
        self.tabla.configure(yscrollcommand=barra.set)
        self.tabla.pack(side="left", fill="x", expand=True)
        barra.pack(side="left", fill="y")
        self.tabla.bind("<<TreeviewSelect>>", lambda _e: self._seleccion_mapa())

        # detalle del mapa seleccionado
        self.detalle = tk.Frame(cont, bg=BG)
        self.detalle.pack(fill="both", expand=True, pady=(12, 0))
        self.lbl_vacio = self.etiqueta(self.detalle, "Selecciona un mapa de la lista.",
                                       self.F_TXT, fg=TENUE, bg=BG)
        self.lbl_vacio.pack(anchor="w")
        self.panel_det = tk.Frame(self.detalle, bg=BG)

        f1 = tk.Frame(self.panel_det, bg=BG)
        f1.pack(fill="x")
        self.entry_nombre = tk.Entry(f1, font=self.F_H2, bg=PANEL, fg=TEXTO,
                                     insertbackground=TEXTO, relief="flat", highlightthickness=1,
                                     highlightbackground=LINEA, highlightcolor=ACERO)
        self.entry_nombre.pack(side="left", fill="x", expand=True, ipady=6)
        self.entry_nombre.bind("<Return>", lambda _e: self.guardar_nombre())
        self.boton(f1, "GUARDAR NOMBRE", self.guardar_nombre).pack(side="left", padx=(8, 0))

        f2 = tk.Frame(self.panel_det, bg=BG)
        f2.pack(fill="x", pady=(8, 0))
        for i, (texto, cmd, color, fg) in enumerate((
                ("👁  VER EN 3D", self.ver_mapa_3d, ACERO, OSCURO),
                ("🔬  INSPECCIONAR", self.inspeccionar, PANEL2, TEXTO),
                ("✅  PASAR A PROYECTO", self.cambiar_estado, LIMA, OSCURO),
                ("🗑  BORRAR", self.borrar_mapa, PANEL2, ROJO))):
            b = self.boton(f2, texto, cmd, color=color, fg=fg)
            b.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 6, 0))
            f2.columnconfigure(i, weight=1)
            if i == 2:
                self.btn_estado = b
            if i == 3:
                self.btn_borrar = b

        f3 = tk.Frame(self.panel_det, bg=BG)
        f3.pack(fill="both", expand=True, pady=(10, 0))
        calib = self.marco(f3)
        calib.pack(side="left", fill="both", expand=True)
        self.etiqueta(calib, spaced("calibración"), self.F_ETIQ, fg=CIAN).pack(
            anchor="w", padx=12, pady=(10, 2))
        self.lbl_calidad = self.etiqueta(calib, "", self.F_PEQ, fg=TENUE, justify="left")
        self.lbl_calidad.pack(anchor="w", padx=12)
        self.lbls_auto = {}
        for clave, texto in CHEQUEOS_AUTO:
            l = self.etiqueta(calib, texto, self.F_PEQ, anchor="w")
            l.pack(anchor="w", padx=12)
            self.lbls_auto[clave] = (l, texto)
        self.etiqueta(calib, spaced("revisión humana"), self.F_ETIQ, fg=TENUE).pack(
            anchor="w", padx=12, pady=(8, 0))
        self.vars_manual = {}
        for clave, texto in CHEQUEOS_MANUALES:
            v = tk.BooleanVar()
            tk.Checkbutton(calib, text=texto, variable=v, command=self._guardar_checklist,
                           bg=PANEL, fg=TEXTO, selectcolor=PANEL2, activebackground=PANEL,
                           activeforeground=TEXTO, font=self.F_PEQ, highlightthickness=0, bd=0,
                           anchor="w", wraplength=330, justify="left").pack(anchor="w",
                                                                            padx=8)
            self.vars_manual[clave] = v
        tk.Frame(calib, bg=PANEL, height=8).pack()

        listas = tk.Frame(f3, bg=BG)
        listas.pack(side="left", fill="both", expand=True, padx=(10, 0))
        self.lista_obj = self._lista_editable(listas, "objetos",
                                              self.renombrar_objeto, self.borrar_objeto)
        self.lista_lug = self._lista_editable(listas, "lugares",
                                              self.renombrar_lugar, self.borrar_lugar)
        self._modo_mapas("prueba")

    def _lista_editable(self, padre, titulo, renombrar, borrar):
        m = self.marco(padre)
        m.pack(fill="both", expand=True, pady=(0, 8))
        cab = tk.Frame(m, bg=PANEL)
        cab.pack(fill="x", padx=10, pady=(8, 4))
        self.etiqueta(cab, spaced(titulo), self.F_ETIQ, fg=CIAN).pack(side="left")
        for texto, cmd in (("BORRAR", borrar), ("RENOMBRAR", renombrar)):
            tk.Button(cab, text=texto, command=cmd, bg=PANEL2, fg=TEXTO, relief="flat", bd=0,
                      font=self.F_ETIQ, padx=8, pady=3, cursor="hand2",
                      activebackground=LINEA).pack(side="right", padx=(4, 0))
        lb = tk.Listbox(m, bg=PANEL, fg=TEXTO, selectbackground=ACERO, selectforeground=OSCURO,
                        relief="flat", highlightthickness=0, font=self.F_PEQ, height=5,
                        activestyle="none")
        lb.pack(fill="both", expand=True, padx=10, pady=(0, 8))
        return lb

    # ------------------------------------------------------------ página AVANZADO
    def _pagina_avanzado(self, p):
        cont = tk.Frame(p, bg=BG)
        cont.pack(fill="both", expand=True, padx=22, pady=16)
        self.etiqueta(cont, "Avanzado", self.F_TITULO, bg=BG).pack(anchor="w")

        def seccion(titulo, botones):
            m = self.marco(cont)
            m.pack(fill="x", pady=(12, 0))
            self.etiqueta(m, spaced(titulo), self.F_ETIQ, fg=CIAN).pack(anchor="w", padx=12,
                                                                       pady=(10, 6))
            g = tk.Frame(m, bg=PANEL)
            g.pack(fill="x", padx=12, pady=(0, 12))
            for i, (texto, cmd) in enumerate(botones):
                self.boton(g, texto, cmd).grid(row=i // 3, column=i % 3, sticky="ew",
                                               padx=(0 if i % 3 == 0 else 6, 0),
                                               pady=(0 if i < 3 else 6, 0))
            for c in range(3):
                g.columnconfigure(c, weight=1)
            return m

        seccion("mapeo 2d · lidar + slam_toolbox", (
            ("▶  INICIAR LIDAR", self.start_bringup), ("■  DETENER LIDAR", self.stop_2d),
            ("💾  GUARDAR MAPA 2D", self.save_map), ("🖵  RVIZ 2D", self.open_rviz)))
        m3d = seccion("piezas del mapeo 3d", (
            ("📷  SOLO CÁMARA", self._start_camera), ("🔎  DETECTOR ON", self.start_detector),
            ("■  DETECTOR OFF", self.stop_detector), ("📂  CARPETA DE MAPAS",
                                                     self.open_maps_folder)))
        self.usar_rtabmap_viz = tk.BooleanVar(value=False)
        tk.Checkbutton(m3d, text="Abrir también el visor propio de RTAB-Map al mapear "
                                 "(usa ~0.4 GB más de RAM)", variable=self.usar_rtabmap_viz,
                       bg=PANEL, fg=TEXTO, selectcolor=PANEL2, activebackground=PANEL,
                       activeforeground=TEXTO, font=self.F_PEQ, highlightthickness=0,
                       bd=0).pack(anchor="w", padx=8, pady=(0, 10))
        seccion("sistema", (("🔋  FIJAR MODO 15W", self.fijar_modo_15w),
                            ("■  DETENER TODO", self.stop_all)))

        m = self.marco(cont)
        m.pack(fill="x", pady=(12, 0))
        self.etiqueta(m, spaced("procesos"), self.F_ETIQ, fg=CIAN).pack(anchor="w", padx=12,
                                                                        pady=(10, 4))
        g = tk.Frame(m, bg=PANEL)
        g.pack(fill="x", padx=12, pady=(0, 10))
        self.luces = {}
        for i, (clave, nombre) in enumerate(PROC_NAMES.items()):
            f = tk.Frame(g, bg=PANEL)
            f.grid(row=i // 4, column=i % 4, sticky="w", padx=(0, 16), pady=2)
            c = self.cuadrito(f)
            c.pack(side="left", padx=(0, 6))
            self.etiqueta(f, nombre, self.F_PEQ).pack(side="left")
            self.luces[clave] = c

        reg = self.marco(cont, bg=OSCURO)
        reg.pack(fill="both", expand=True, pady=(12, 0))
        self.log_text = tk.Text(reg, bg=OSCURO, fg="#b8c2cf", font=self.F_MONO, relief="flat",
                                wrap="word", padx=10, pady=8, highlightthickness=0, height=8)
        self.log_text.pack(fill="both", expand=True)
        self.log_text.configure(state="disabled")
        self._log("Panel listo. Cámara Orbbec Astra Pro por USB 3 · LIDAR por su adaptador USB CP2102 (no por /dev/ttyUSB0: ahí puede estar la ESP32).")

    # ================================================================ registro / colas
    def _log(self, msg):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[{datetime.now():%H:%M:%S}] {msg}\n")
        lineas = int(self.log_text.index("end-1c").split(".")[0])
        if lineas > MAX_LOG_LINES:
            self.log_text.delete("1.0", f"{lineas - MAX_LOG_LINES}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _qlog(self, msg):
        self.out_queue.put(("panel", msg))

    def _attach_reader(self, proc, tag):
        def reader():
            try:
                for line in proc.stdout:
                    self.out_queue.put((tag, line.rstrip("\n")))
            except (ValueError, OSError):
                pass
        threading.Thread(target=reader, daemon=True).start()

    def _drain_output(self):
        now = time.monotonic()
        for _ in range(300):
            try:
                tag, dato = self.out_queue.get_nowait()
            except queue.Empty:
                break
            if tag == "panel":
                self._log(dato)
            elif tag == "chat":
                self._chat_insert(dato)
            elif tag == "chat_fin":
                self._fin_respuesta(*dato)
            elif tag == "energia":
                ok = dato == MODO_ENERGIA
                self._poner_chip(self.chip_energia, dato, LIMA if ok else ROJO)
                if not ok and dato != "?":
                    self._log(f"⚠ La Orin está en modo {dato}, no en {MODO_ENERGIA}. "
                              "Usa 🔋 FIJAR MODO 15W (Avanzado → sistema).")
            elif tag == "cosmos":
                if self._cosmos_cambiando:
                    pass
                elif dato is None:
                    self._poner_chip(self.chip_cosmos, "apagado", TENUE)
                else:
                    self._poner_chip(self.chip_cosmos, "listo" if dato else "sin respuesta",
                                     LIMA if dato else ROJO)
            elif tag == "cm_motor":
                texto, ok, donde = dato
                self.cm_lbl_motor.configure(text=texto, fg=LIMA if ok else AMBAR)
                # testigo arriba: verde = ESP32 respondiendo (con su IP), rojo = sin enlace
                self._poner_chip(self.chip_motores,
                                 (donde or "conectada") if ok else "sin conexión",
                                 LIMA if ok else ROJO)
            elif tag == "aviso":
                messagebox.showinfo("Robot Delivery", dato, parent=self)
            elif tag == "mapas":
                self.refrescar_mapas()
            elif tag == "lanzar":
                self._launch(*dato)
            elif tag == "resumen_guia":
                self._guia_resumen(*dato)
            else:
                self._handle_ros_line(tag, dato, now)
        self.after(150, self._drain_output)

    def _handle_ros_line(self, tag, line, now):
        if not line.strip():
            return
        if tag == "voz" and not ("no pude" in line or "Error" in line or "Traceback" in line):
            return
        if tag == "camera" and CAMERA_READY_RE.search(line):
            self.camera_ready = True
        m = ODOM_RE.search(line)
        if m:
            q = int(m.group(1))
            self.guia["q"], self.guia["q_t"] = q, time.monotonic()
            if q == 0:
                self._tarjeta("odom", "PERDIDA", "Vuelve despacio a una zona ya vista", ROJO)
            elif q < 50:
                self._tarjeta("odom", f"{q}", "Débil: más despacio o más detalle a la vista",
                              AMBAR)
            else:
                self._tarjeta("odom", f"{q}", "Buena: la cámara sabe dónde está", LIMA)
            return
        m = RTABMAP_NODES_RE.search(line)
        if m:
            nodos = int(m.group(1))
            if nodos > self.guia["nodos"]:
                self.guia["nodos"], self.guia["nodos_t"] = nodos, time.monotonic()
            self._tarjeta("mapa", m.group(1), "Nodos (fotos clave) del mapa", LIMA)
            return
        m = DETECTOR_STATE_RE.search(line)
        if m:
            self._tarjeta("objetos", m.group(3),
                          f"En el mapa · detector a {m.group(1)} imágenes/s", CIAN)
            return
        if any(n in line for n in NOISE):
            return
        key = re.sub(r"[\d.]+", "#", line)[:90]
        if now - self._last_seen.get(key, -1e9) < THROTTLE_S:
            return
        if len(self._last_seen) > 5000:
            self._last_seen.clear()
        self._last_seen[key] = now
        self._log(line)

    # ================================================================ procesos
    def _alive(self, key):
        proc = self.procs[key]
        return proc is not None and proc.poll() is None

    def _launch(self, key, cmd, msg):
        self._log(msg)
        proc = run_shell(cmd)
        self.procs[key] = proc
        self._expected_stop.discard(key)
        self._attach_reader(proc, key)
        return proc

    def _stop_proc(self, key, timeout=8.0):
        """Ctrl+C ordenado al grupo; si no responde, se fuerza. Bloquea (usar en hilos)."""
        proc = self.procs[key]
        if proc is None:
            return
        self._expected_stop.add(key)
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait()
        self.procs[key] = None

    # ================================================================ MAPEAR
    def toggle_mapeo(self):
        if self.busy_3d:
            return
        if self._alive("rtabmap") or (self.sesion_db and self.procs["rtabmap"] is not None):
            self.terminar_mapeo()
        elif not self.sesion_db:
            self.empezar_mapeo()

    def empezar_mapeo(self):
        if not camara_conectada():
            self._log("✗ No puedo mapear: la cámara Orbbec no está conectada (USB 3, puerto azul).")
            self._tarjeta("camara", "Desconectada", "Conecta la cámara al USB 3", ROJO)
            return
        self.cosmos_servicio(False)
        nombre = self.entry_zona.get().strip() or f"Zona {datetime.now():%d-%b %H:%M}"
        os.makedirs(MAPS_3D_DIR, exist_ok=True)
        kill_patterns(["lib/rtabmap_slam/", "lib/rtabmap_odom/", "lib/rtabmap_viz/",
                       "lib/rtabmap_sync/"])
        db = os.path.join(MAPS_3D_DIR, datetime.now().strftime("mapa3d_%Y%m%d_%H%M%S.db"))
        guardar_info(db, {"nombre": nombre, "estado": "prueba",
                          "creado": datetime.now().isoformat(timespec="seconds"),
                          "lugares": [], "checklist": {}})
        self.sesion_db = db
        self._tarjeta("camara", "Encendiendo…", "Cámara Orbbec Astra Pro", AMBAR)
        self._tarjeta("mapa", "0", "Nodos (fotos clave) del mapa", AMBAR)
        self.btn_mapear.configure(text="…   PREPARANDO", state="disabled", bg=PANEL2, fg=TEXTO)
        self._log(f"Mapeando la zona «{nombre}» → {db}")
        self._start_camera()
        self._when_camera_ready(self._arrancar_todo, "arrancar el mapeo")

    def _arrancar_todo(self):
        self._tarjeta("camara", "Lista", "Profundidad + color alineados", LIMA)
        if not self._alive("detector"):
            self._launch_detector()
        self.after(2000, self._arrancar_rtabmap)

    def _arrancar_rtabmap(self):
        if not self.sesion_db or not self._alive("camera"):
            return
        viz = "true" if self.usar_rtabmap_viz.get() else "false"
        self._launch("rtabmap", RTABMAP_CMD.format(viz=viz, db=self.sesion_db),
                     "Lanzando RTAB-Map. Mueve la cámara despacio.")
        for f in PLANO_VIVO:   # el plano de la sesión anterior no sirve
            try:
                os.remove(f)
            except OSError:
                pass
        if not self._alive("plano"):
            self._launch("plano", PLANO_CMD, "Plano 2D para la consola web…")
        self._guia_iniciar()
        if self._alive("detector"):
            self._attach_reader(run_shell(RESET_OBJETOS_CMD, new_group=False), "reset")
        # sin ventanas extra: el plano 2D y el video se ven en la consola (MAPEAR)

    def terminar_mapeo(self, then=None):
        if self.busy_3d:
            return
        corriendo = [k for k in ("rtabmap", "rviz_cam", "rviz_map", "detector", "camera")
                     if self._alive(k)]
        db = self.sesion_db if self.sesion_db and (
            self._alive("rtabmap") or os.path.exists(self.sesion_db)) else None
        if not corriendo and not db:
            self.sesion_db = None
            if then:
                then()
            return
        self.busy_3d = True
        self.guia["activa"] = False
        con_detector = self._alive("detector")
        self.btn_mapear.configure(text="…   GUARDANDO EL MAPA", state="disabled", bg=PANEL2,
                                  fg=TEXTO)
        self._guia_mostrar("Guardando el mapa… espera un momento.", ACERO)
        self._log("Cerrando y guardando el mapa (puede tardar un poco)…")

        def worker():
            try:
                self._stop_proc("detector", timeout=5)
                if db:   # el plano 2D queda guardado junto al mapa (<base>_plano.png/json)
                    for f, ext in zip(PLANO_VIVO, ("png", "json")):
                        if os.path.exists(f):
                            shutil.copy(f, f"{base_de(db)}_plano.{ext}")
                self._stop_proc("plano", timeout=3)
                self._stop_proc("rtabmap", timeout=45)
                for k in ("rviz_cam", "rviz_map"):
                    self._stop_proc(k, timeout=5)
                self._stop_proc("camera", timeout=6)
                kill_patterns(KNOWN_3D_PATTERNS)
                if db and os.path.exists(db):
                    if con_detector:
                        datos = leer_json(DETECCIONES_FILE, {})
                        escribir_json(base_de(db) + "_objetos.json",
                                      {"mapa": db, "objetos": datos.get("mapa", [])})
                    self._qlog("Exportando la nube 3D…")
                    run_shell(EXPORT_CMD.format(out=MAPS_3D_DIR, db=db),
                              new_group=False).communicate()
                    self._qlog("Midiendo la calidad del mapa…")
                    info = leer_info(db)
                    info["calidad"] = medir_calidad(db)
                    guardar_info(db, info)
                    sem, chequeos = evaluar(info["calidad"])
                    self.out_queue.put(("resumen_guia", (info["nombre"], sem, chequeos)))
                    self.out_queue.put(("aviso", f"Mapa «{info['nombre']}» guardado en "
                                                 f"MAPAS › PRUEBAS.\nCalidad: {sem}."))
                    self.out_queue.put(("mapas", None))
                elif db:
                    self._qlog("RTAB-Map no dejó base de datos (¿se cerró antes de mapear?).")
            finally:
                self.busy_3d = False
                self.sesion_db = None
                if then:
                    then()

        threading.Thread(target=worker, daemon=True).start()

    # ---------------------------------------------------------------- guía por voz
    # Reglas rápidas (no Cosmos): un aviso de "me perdí" tiene que salir al instante.
    HITOS_NODOS = (50, 100, 200, 300, 400, 500, 750, 1000)
    FRASES_CHEQUEOS = {
        "recorrido": "recorrer más de dos metros",
        "nodos": "recorrer más la zona para tener más detalle",
        "cierres": "volver a un lugar ya visto para cerrar el ciclo",
        "error": "cerrar el ciclo con más precisión, despacio al volver",
        "nube": "mapear más de cerca para tener una nube más densa",
    }

    def _guia_mostrar(self, texto, color):
        self.lbl_guia.configure(text=texto, fg=color)
        self.guia_cuadro.configure(bg=color)

    def _guia_hablar(self, texto, urgente=False):
        if self.guia_voz.get():
            if urgente:
                self._voz_enviar("!callar")
            self._voz_enviar(texto)

    def _guia_avisar(self, clave, texto, color, espera, urgente=False):
        """Muestra y dice un consejo, como mucho una vez cada `espera` segundos."""
        ahora = time.monotonic()
        if ahora - self.guia["avisos"].get(clave, -1e9) < espera:
            return
        self.guia["avisos"][clave] = ahora
        self._guia_mostrar(texto, color)
        self._guia_hablar(texto, urgente)
        self._log(f"Guía: {texto}")

    def _guia_iniciar(self):
        ahora = time.monotonic()
        self.guia.update({"activa": True, "q": None, "q_t": 0.0, "nodos": 0,
                          "nodos_t": ahora, "inicio": ahora, "avisos": {},
                          "perdida_desde": None, "debil_desde": None, "estaba_perdida": False,
                          "ult_hito": 0, "dijo_cierre": False})
        self._guia_avisar("inicio", "Empecemos. Camina despacio y apunta a paredes y muebles.",
                          CIAN, 0)

    def _guia_tick(self):
        g = self.guia
        if g["activa"] and self._alive("rtabmap"):
            ahora = time.monotonic()
            q = g["q"] if ahora - g["q_t"] < 3 else None  # odometría reciente
            if q is None:
                if ahora - g["inicio"] > 25:
                    self._guia_avisar("sin_odom", "Todavía no logro ubicarme: apunta la cámara "
                                                  "a un lugar con muebles y objetos.", AMBAR, 30)
            elif q == 0:
                g["perdida_desde"] = g.get("perdida_desde") or ahora
                if ahora - g["perdida_desde"] > 1.0:
                    texto = ("¡Perdí la ubicación! Detente y vuelve despacio a donde ya pasaste."
                             if not g["estaba_perdida"] else
                             "Sigo perdido. Regresa al último lugar donde íbamos bien.")
                    self._guia_avisar("perdida", texto, ROJO, 10, urgente=True)
                    g["estaba_perdida"] = True
            else:
                g["perdida_desde"] = None
                if g["estaba_perdida"] and q >= 50:
                    g["estaba_perdida"] = False
                    self._guia_avisar("recuperada", "Listo, ya me ubiqué de nuevo. Sigue "
                                                    "despacio.", LIMA, 3, urgente=True)
                if q < 50:
                    g["debil_desde"] = g.get("debil_desde") or ahora
                    if ahora - g["debil_desde"] > 2.5:
                        self._guia_avisar("debil", "Vas un poco rápido o hay poco detalle. Más "
                                                   "despacio y apunta a muebles.", AMBAR, 20)
                else:
                    g["debil_desde"] = None
                    if (ahora - g["nodos_t"] > 40 and ahora - g["inicio"] > 40
                            and not g["estaba_perdida"]):
                        self._guia_avisar("quieto", "Sigue recorriendo la zona para que el mapa "
                                                    "crezca.", ACERO, 60)
            alcanzados = [h for h in self.HITOS_NODOS if g["ult_hito"] < h <= g["nodos"]]
            if alcanzados:
                hito = alcanzados[-1]  # solo el mayor, si el mapa saltó varios de golpe
                g["ult_hito"] = hito
                if not g["estaba_perdida"]:
                    self._guia_avisar(f"hito{hito}", f"Vamos bien: ya llevo {hito} fotos "
                                                     "clave del mapa.", LIMA, 0)
            if ahora - g["inicio"] > 180 and not g["dijo_cierre"]:
                g["dijo_cierre"] = True
                self._guia_avisar("cierre", "Cuando termines, vuelve al punto de partida para "
                                            "cerrar el ciclo.", CIAN, 0)
        self.after(500, self._guia_tick)

    def _guia_resumen(self, nombre, sem, chequeos):
        """Al guardar: dice la calidad y qué faltó."""
        color = COLOR_SEMAFORO.get(sem, TENUE)
        malos = [k for k, ok in chequeos.items() if not ok]
        if "cierres" in malos and "error" in malos:
            malos.remove("error")  # sin cierre de ciclo no hay error que medir
        faltan = [self.FRASES_CHEQUEOS[k] for k in malos]
        if sem == "VERDE":
            texto = f"Mapa {nombre} guardado con calidad verde. ¡Excelente trabajo!"
        else:
            palabra = {"AMARILLO": "amarilla", "ROJO": "roja"}.get(sem, "sin medir")
            texto = f"Mapa {nombre} guardado con calidad {palabra}."
            if faltan:
                texto += " Para la próxima, faltó " + " y ".join(faltan[:2]) + "."
        self._guia_mostrar(texto, color)
        self._guia_hablar(texto)

    def guardar_lugar(self, nombre):
        """Guarda un lugar en la posición actual. Devuelve (ok, mensaje). Sin ventanas."""
        nombre = (nombre or "").strip()[:40]
        if not self._alive("rtabmap") or not self.sesion_db:
            return False, "Primero empieza a mapear."
        if not nombre:
            return False, "Falta el nombre del lugar."
        datos = leer_json(DETECCIONES_FILE, {})
        pose = datos.get("pose_camara")
        if not pose or time.time() - datos.get("actualizado", 0) > 5:
            return False, "Todavía no sé dónde está el robot en el mapa. Reintenta en unos segundos."
        info = leer_info(self.sesion_db)
        info["lugares"].append({"nombre": nombre, "x": pose[0], "y": pose[1], "z": pose[2]})
        guardar_info(self.sesion_db, info)
        self._log(f"📍 Lugar «{nombre}» guardado en x={pose[0]:.2f} y={pose[1]:.2f}")
        self._decir(f"Lugar {nombre} guardado.")
        return True, f"Lugar «{nombre}» guardado."

    def marcar_lugar(self):
        if not self._alive("rtabmap") or not self.sesion_db:
            messagebox.showinfo("Marcar lugar", "Primero empieza a mapear: el lugar se guarda "
                                                "en la posición actual de la cámara.", parent=self)
            return
        datos = leer_json(DETECCIONES_FILE, {})
        pose = datos.get("pose_camara")
        if not pose or time.time() - datos.get("actualizado", 0) > 5:
            messagebox.showwarning("Marcar lugar", "Todavía no sé dónde está la cámara en el "
                                                   "mapa. Espera unos segundos y reintenta.",
                                   parent=self)
            return
        nombre = simpledialog.askstring("Marcar lugar", "Nombre del lugar de entrega "
                                                        "(ej. Oficina 1, Recepción):",
                                        parent=self)
        if not nombre or not nombre.strip():
            return
        info = leer_info(self.sesion_db)
        info["lugares"].append({"nombre": nombre.strip(), "x": pose[0], "y": pose[1],
                                "z": pose[2]})
        guardar_info(self.sesion_db, info)
        self._log(f"📍 Lugar «{nombre.strip()}» guardado en x={pose[0]:.2f} y={pose[1]:.2f}")
        self._decir(f"Lugar {nombre.strip()} guardado.")

    # ---------------------------------------------------------------- cámara / detector
    def _start_camera(self):
        if self._alive("camera"):
            return
        if not camara_conectada():
            self._log("✗ La cámara Orbbec no está conectada. Conéctala a un puerto USB 3 (azul) "
                      "y vuelve a intentarlo.")
            self._tarjeta("camara", "Desconectada", "Conecta la cámara al USB 3", ROJO)
            return
        kill_patterns(["astra_camera_node"])
        self.camera_ready = False
        self._launch("camera", CAMERA_CMD, "Encendiendo la cámara Orbbec Astra Pro…")

    def _when_camera_ready(self, callback, que, limite=None, reintento=False):
        limite = limite or time.monotonic() + 25
        if not self._alive("camera"):
            if not camara_conectada():
                return  # _start_camera ya avisó que no está conectada
            self._log(f"La cámara se cerró antes de {que}. ¿Cable USB 3 bien conectado?")
            self._tarjeta("camara", "Error", "Revisa el cable USB 3", ROJO)
            return
        if self.camera_ready:
            callback()
            return
        if time.monotonic() > limite:
            if not reintento and camara_conectada():
                self._log("La cámara no respondió; la reinicio una vez…")
                def reiniciar():
                    self._stop_proc("camera", 5)
                    self.after(0, lambda: (self._start_camera(), self._when_camera_ready(
                        callback, que, time.monotonic() + 25, True)))
                threading.Thread(target=reiniciar, daemon=True).start()
                return
            self._log(f"✗ La cámara no respondió a tiempo; no se pudo {que}. "
                      "Desconéctala, conéctala de nuevo y vuelve a intentar.")
            self._tarjeta("camara", "Sin respuesta", "Reconecta la cámara", ROJO)
            threading.Thread(target=lambda: self._stop_proc("camera", 5), daemon=True).start()
            return
        self.after(300, lambda: self._when_camera_ready(callback, que, limite, reintento))

    def _launch_detector(self):
        if not os.path.exists(os.path.join(VISION_DIR, "modelos", "yolo11n.onnx")):
            self._log("Falta el modelo YOLO en ~/Documents/ROS/vision/modelos.")
            return
        kill_patterns(["detector_objetos.py"])
        self._launch("detector", DETECTOR_CMD, "Encendiendo el detector de objetos…")

    def start_detector(self):
        if self._alive("detector"):
            return
        self._start_camera()
        self._when_camera_ready(self._launch_detector, "encender el detector")

    def encender_ojos(self):
        self.start_detector()
        self._log("Encendiendo los ojos del asistente (cámara + detector)…")

    def stop_detector(self):
        if self._alive("detector"):
            threading.Thread(target=lambda: self._stop_proc("detector", 5), daemon=True).start()

    def view_camera(self):
        if self._alive("rviz_cam"):
            return
        self._start_camera()
        self._when_camera_ready(lambda: self._launch(
            "rviz_cam", f"rviz2 -d {RVIZ_CAMERA_CONFIG}", "Abriendo la vista de la cámara…"),
            "abrir la vista de la cámara")

    def view_map_3d(self):
        if self._alive("rviz_map"):
            return
        self._launch("rviz_map", f"rviz2 -d {RVIZ_MAP_CONFIG}",
                     "Abriendo la vista del mapa 3D con objetos…")

    def open_maps_folder(self):
        os.makedirs(MAPS_3D_DIR, exist_ok=True)
        proc = subprocess.Popen(["xdg-open", MAPS_3D_DIR], stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL)
        threading.Thread(target=proc.wait, daemon=True).start()

    # ================================================================ MAPAS
    def _modo_mapas(self, modo):
        self.modo_mapas = modo
        for clave, b in self.btn_seg.items():
            activo = clave == modo
            b.configure(bg=ACERO if activo else PANEL2, fg=OSCURO if activo else TEXTO)
        if modo == "prueba":
            self.lbl_modo.configure(text="Mapas nuevos a revisar. Mira su CALIBRACIÓN y, si "
                                         "están bien, pásalos al proyecto.")
            self.barra_proyecto.pack_forget()
            self.btn_estado.configure(text="✅  PASAR A PROYECTO", bg=LIMA)
            self.btn_borrar.configure(state="normal")
        else:
            self.lbl_modo.configure(text="Zonas aprobadas que forman la casa. UNIR ZONAS junta "
                                         "las que comparten un pedazo (ej. el pasillo).")
            self.barra_proyecto.pack(fill="x", pady=(0, 8), before=self.tabla.master)
            proy = leer_json(PROYECTO_JSON, {"nombre": "Mi oficina"})
            self.entry_proyecto.delete(0, "end")
            self.entry_proyecto.insert(0, proy.get("nombre", "Mi oficina"))
            self.btn_estado.configure(text="↩  DEVOLVER A PRUEBAS", bg=AMBAR)
            self.btn_borrar.configure(state="disabled")
        self.refrescar_mapas()

    def _mapas(self):
        dbs = sorted(glob.glob(os.path.join(MAPS_3D_DIR, "*.db")), reverse=True)
        return [db for db in dbs if db != self.sesion_db]

    def refrescar_mapas(self):
        seleccion = self.mapa_sel
        self.tabla.delete(*self.tabla.get_children())
        pendientes = []
        for db in self._mapas():
            info = leer_info(db)
            if info["estado"] != self.modo_mapas:
                continue
            cal = info.get("calidad")
            if not cal or cal.get("db_mtime") != os.path.getmtime(db):
                pendientes.append(db)
            sem, _ = evaluar(cal)
            objetos = len(leer_objetos(db).get("objetos", []))
            self.tabla.insert("", "end", iid=db, tags=(sem,), values=(
                info["nombre"], fecha_de(db).strftime("%d-%b %H:%M"),
                f"{cal['recorrido_m']:.1f} m" if cal else "…", cal["nodos"] if cal else "…",
                cal["cierres"] if cal else "…", objetos, len(info["lugares"]),
                f"■ {sem}" if cal else "midiendo…"))
        if seleccion and self.tabla.exists(seleccion):
            self.tabla.selection_set(seleccion)
        else:
            self.mapa_sel = None
            self._mostrar_detalle(None)
        if pendientes:
            threading.Thread(target=self._medir_pendientes, args=(pendientes,),
                             daemon=True).start()

    def _medir_pendientes(self, dbs):
        for db in dbs:
            try:
                info = leer_info(db)
                info["calidad"] = medir_calidad(db)
                guardar_info(db, info)
            except Exception as e:  # noqa: BLE001
                self._qlog(f"No pude medir {os.path.basename(db)}: {e}")
        self.out_queue.put(("mapas", None))

    def _seleccion_mapa(self):
        sel = self.tabla.selection()
        self.mapa_sel = sel[0] if sel else None
        self._mostrar_detalle(self.mapa_sel)

    def _mostrar_detalle(self, db):
        if not db:
            self.panel_det.pack_forget()
            self.lbl_vacio.pack(anchor="w")
            return
        self.lbl_vacio.pack_forget()
        self.panel_det.pack(fill="both", expand=True)
        info = leer_info(db)
        self.entry_nombre.delete(0, "end")
        self.entry_nombre.insert(0, info["nombre"])
        cal = info.get("calidad")
        sem, chequeos = evaluar(cal)
        if cal:
            puntos = f"{cal['puntos']:,}".replace(",", ".")
            self.lbl_calidad.configure(
                text=f"Semáforo: {sem}   ·   {cal['duracion_s'] // 60} min · "
                     f"{cal['recorrido_m']:.1f} m · {cal['nodos']} nodos · {puntos} puntos",
                fg=COLOR_SEMAFORO[sem])
        else:
            self.lbl_calidad.configure(text="Midiendo la calidad…", fg=TENUE)
        for clave, (lbl, texto) in self.lbls_auto.items():
            ok = chequeos.get(clave)
            lbl.configure(text=("✓  " if ok else "✗  ") + texto if cal else "·  " + texto,
                          fg=LIMA if ok else (AMBAR if cal else TENUE))
        for clave, var in self.vars_manual.items():
            var.set(bool(info["checklist"].get(clave)))
        self.lista_obj.delete(0, "end")
        for o in leer_objetos(db).get("objetos", []):
            self.lista_obj.insert("end", f"{o['clase']}  #{o['id']}   "
                                         f"(visto {o.get('veces_visto', '?')} veces)")
        self.lista_lug.delete(0, "end")
        for l in info["lugares"]:
            self.lista_lug.insert("end", f"📍 {l['nombre']}   (x={l['x']:.1f}, y={l['y']:.1f})")

    def guardar_nombre(self):
        if not self.mapa_sel:
            return
        info = leer_info(self.mapa_sel)
        nuevo = self.entry_nombre.get().strip()
        if nuevo:
            info["nombre"] = nuevo
            guardar_info(self.mapa_sel, info)
            self.refrescar_mapas()

    def _guardar_checklist(self):
        if not self.mapa_sel:
            return
        info = leer_info(self.mapa_sel)
        info["checklist"] = {k: v.get() for k, v in self.vars_manual.items()}
        guardar_info(self.mapa_sel, info)

    def _guardar_nombre_proyecto(self):
        os.makedirs(PROYECTO_DIR, exist_ok=True)
        proy = leer_json(PROYECTO_JSON, {})
        proy["nombre"] = self.entry_proyecto.get().strip() or "Mi oficina"
        escribir_json(PROYECTO_JSON, proy)

    def cambiar_estado(self):
        db = self.mapa_sel
        if not db:
            return
        info = leer_info(db)
        if info["estado"] == "prueba":
            sem, _ = evaluar(info.get("calidad"))
            if sem == "ROJO":
                messagebox.showerror("Calibración", "Este mapa está en ROJO (muy poco "
                                                    "recorrido o pocos nodos). Vuelve a "
                                                    "mapear la zona.", parent=self)
                return
            faltan = [t for k, t in CHEQUEOS_MANUALES if not info["checklist"].get(k)]
            if faltan and not messagebox.askyesno(
                    "Calibración", "Faltan revisiones:\n\n• " + "\n• ".join(faltan) +
                    "\n\n¿Pasarlo al proyecto de todas formas?", parent=self):
                return
            info["estado"] = "proyecto"
            self._log(f"«{info['nombre']}» pasó al PROYECTO.")
        else:
            info["estado"] = "prueba"
            self._log(f"«{info['nombre']}» volvió a PRUEBAS.")
        guardar_info(db, info)
        self.mapa_sel = None
        self.refrescar_mapas()

    def borrar_mapa(self):
        db = self.mapa_sel
        if not db:
            return
        info = leer_info(db)
        if not messagebox.askyesno("Borrar", f"¿Mandar «{info['nombre']}» a la papelera?\n"
                                             f"(Queda en {PAPELERA_DIR})", parent=self):
            return
        os.makedirs(PAPELERA_DIR, exist_ok=True)
        for ruta in glob.glob(base_de(db) + "*"):
            shutil.move(ruta, os.path.join(PAPELERA_DIR, os.path.basename(ruta)))
        self._log(f"«{info['nombre']}» enviado a la papelera.")
        self.mapa_sel = None
        self.refrescar_mapas()

    def _sel_lista(self, lista):
        sel = lista.curselection()
        return sel[0] if sel and self.mapa_sel else None

    def renombrar_objeto(self):
        i = self._sel_lista(self.lista_obj)
        if i is None:
            return
        datos = leer_objetos(self.mapa_sel)
        obj = datos["objetos"][i]
        nuevo = simpledialog.askstring("Objeto", "¿Qué es realmente?", initialvalue=obj["clase"],
                                       parent=self)
        if nuevo and nuevo.strip():
            obj["clase"] = nuevo.strip()
            escribir_json(base_de(self.mapa_sel) + "_objetos.json", datos)
            self._mostrar_detalle(self.mapa_sel)

    def borrar_objeto(self):
        i = self._sel_lista(self.lista_obj)
        if i is None:
            return
        datos = leer_objetos(self.mapa_sel)
        datos["objetos"].pop(i)
        escribir_json(base_de(self.mapa_sel) + "_objetos.json", datos)
        self.refrescar_mapas()
        self._mostrar_detalle(self.mapa_sel)

    def renombrar_lugar(self):
        i = self._sel_lista(self.lista_lug)
        if i is None:
            return
        info = leer_info(self.mapa_sel)
        nuevo = simpledialog.askstring("Lugar", "Nombre del lugar:",
                                       initialvalue=info["lugares"][i]["nombre"], parent=self)
        if nuevo and nuevo.strip():
            info["lugares"][i]["nombre"] = nuevo.strip()
            guardar_info(self.mapa_sel, info)
            self._mostrar_detalle(self.mapa_sel)

    def borrar_lugar(self):
        i = self._sel_lista(self.lista_lug)
        if i is None:
            return
        info = leer_info(self.mapa_sel)
        info["lugares"].pop(i)
        guardar_info(self.mapa_sel, info)
        self.refrescar_mapas()
        self._mostrar_detalle(self.mapa_sel)

    def _abrir_ply(self, db, titulo):
        ply = base_de(db) + "_cloud.ply"

        def abrir():
            if not os.path.exists(ply):
                self._qlog(f"Exportando la nube de «{titulo}»…")
                run_shell(EXPORT_CMD.format(out=os.path.dirname(db), db=db),
                          new_group=False).communicate()
            if not os.path.exists(ply):
                self._qlog("No se pudo exportar la nube 3D de este mapa.")
                return
            # visor propio dibujado en la GPU (CUDA): fluido también por "ssh -Y"
            self.out_queue.put(("panel", f"Abriendo «{titulo}» en 2.5D/3D (arrastrar: girar · "
                                         "rueda: zoom · cubo: vistas · q: cerrar)…"))
            self.out_queue.put(("lanzar", (
                "visor3d", f"{VISOR_CMD} {shlex.quote(db)} {shlex.quote(titulo)}",
                f"Visor 3D (GPU): {os.path.basename(ply)}")))

        if self._alive("visor3d"):
            threading.Thread(target=lambda: (self._stop_proc("visor3d", 3), abrir()),
                             daemon=True).start()
        else:
            threading.Thread(target=abrir, daemon=True).start()

    def ver_mapa_3d(self):
        if self.mapa_sel:
            self._abrir_ply(self.mapa_sel, leer_info(self.mapa_sel)["nombre"])

    def inspeccionar(self):
        if not self.mapa_sel:
            return
        if self._alive("inspector"):
            self._stop_proc("inspector", 3)
        self._launch("inspector", f"rtabmap-databaseViewer '{self.mapa_sel}'",
                     "Abriendo el inspector de RTAB-Map (grafo, fotos clave, cierres)…")

    def unir_casa(self):
        zonas = [db for db in self._mapas() if leer_info(db)["estado"] == "proyecto"]
        if len(zonas) < 2:
            messagebox.showinfo("Unir zonas", "Necesitas al menos 2 zonas en el proyecto.",
                                parent=self)
            return
        if self._alive("unir") or self._alive("rtabmap"):
            messagebox.showinfo("Unir zonas", "Espera a que termine el mapeo o la unión en "
                                              "curso.", parent=self)
            return
        os.makedirs(PROYECTO_DIR, exist_ok=True)
        for viejo in glob.glob(os.path.join(PROYECTO_DIR, "casa*")):
            if not viejo.endswith("_anterior"):
                shutil.move(viejo, viejo + "_anterior")
        entrada = ";".join(sorted(zonas))
        nombres = ", ".join(leer_info(db)["nombre"] for db in sorted(zonas))
        self._log(f"Uniendo zonas: {nombres}. Puede tardar varios minutos…")
        self._launch("unir", f"rtabmap-reprocess \"{entrada}\" \"{CASA_DB}\" && "
                             f"{EXPORT_CMD.format(out=PROYECTO_DIR, db=CASA_DB)}",
                     "Uniendo zonas con RTAB-Map (multisesión)…")
        self._esperar_union(nombres)

    def _esperar_union(self, nombres):
        if self._alive("unir"):
            self.after(2000, lambda: self._esperar_union(nombres))
            return

        def revisar():
            if not os.path.exists(CASA_DB):
                self.out_queue.put(("aviso", "No se pudo unir las zonas (revisa AVANZADO › "
                                             "registro)."))
                return
            cal = medir_calidad(CASA_DB)
            zonas = cal["zonas_en_grafo"]
            proy = leer_json(PROYECTO_JSON, {})
            proy.update({"casa_db": CASA_DB, "zonas": nombres, "unido": zonas,
                         "actualizado": datetime.now().isoformat(timespec="seconds")})
            escribir_json(PROYECTO_JSON, proy)
            if zonas.startswith("1/"):
                msg = f"¡Casa lista! Todas las zonas quedaron unidas en un solo mapa ({zonas})."
            else:
                msg = (f"Casa creada, pero quedaron {zonas.split('/')[0]} partes sin unir. "
                       "Para conectarlas, mapea también un pedazo de la zona vecina (por "
                       "ejemplo, el pasillo) en cada zona.")
            self.out_queue.put(("aviso", msg))

        threading.Thread(target=revisar, daemon=True).start()

    def ver_casa(self):
        if not os.path.exists(CASA_DB):
            messagebox.showinfo("Casa", "Todavía no hay casa: pasa zonas al proyecto y usa "
                                        "UNIR ZONAS EN LA CASA.", parent=self)
            return
        self._abrir_ply(CASA_DB, leer_json(PROYECTO_JSON, {}).get("nombre", "Casa"))

    # ================================================================ ASISTENTE
    def _chat_insert(self, texto, tag=None):
        self.chat_text.configure(state="normal")
        self.chat_text.insert("end", texto, tag)
        self.chat_text.see("end")
        self.chat_text.configure(state="disabled")

    def _contexto(self, datos):
        if not datos or not self._alive("detector"):
            return "DATOS DEL DETECTOR: no disponibles (detector apagado)."
        edad = max(0.0, time.time() - datos.get("actualizado", 0))
        lineas = [f"DATOS DEL DETECTOR (hace {edad:.0f} s):"]
        if datos.get("camara"):
            lineas.append("Frente a la cámara ahora:")
            for o in datos["camara"]:
                dist = f", a {o['distancia_m']} m" if o.get("distancia_m") else ""
                lineas.append(f"- {o['clase']} ({o['confianza'] * 100:.0f}%), "
                              f"{o['direccion']}{dist}")
        else:
            lineas.append("Frente a la cámara: ningún objeto conocido.")
        if datos.get("mapeando") and datos.get("mapa"):
            lineas.append("Objetos ya ubicados en el mapa 3D:")
            for o in datos["mapa"]:
                d = (f", a {o['distancia_desde_camara_m']} m de la cámara"
                     if "distancia_desde_camara_m" in o else "")
                lineas.append(f"- {o['clase']} #{o['id']}{d}")
        return "\n".join(lineas)

    def _imagenes(self, dos):
        rutas = []
        if dos:
            cuadros = leer_json(os.path.join(DIR_CLIP, "clip.json"), {}).get("cuadros", [])
            if len(cuadros) >= 2:
                rutas.append(os.path.join(DIR_CLIP, cuadros[-2]["archivo"]))
        rutas.append(os.path.join(DIR_CLIP, "actual.jpg"))
        imagenes = []
        for ruta in rutas:
            try:
                with open(ruta, "rb") as f:
                    imagenes.append(base64.b64encode(f.read()).decode())
            except OSError:
                pass
        return imagenes

    def preguntar(self, texto=None, dos_imagenes=False):
        if self.chat_busy:
            return
        pregunta = (texto or self.chat_entry.get()).strip()
        if not pregunta:
            return
        if subprocess.run(["systemctl", "is-active", "--quiet", "cosmos-vision"]).returncode != 0:
            self.cosmos_servicio(True)
            self._chat_insert("Cosmos se está encendiendo; pregunta de nuevo en unos segundos.\n",
                              "sistema")
            return
        self.chat_entry.delete(0, "end")
        self._chat_insert("TÚ   ", "yo")
        self._chat_insert(pregunta + "\n")
        imagenes = self._imagenes(dos_imagenes) if self._alive("detector") else []
        if not imagenes:
            self._chat_insert("Los ojos están apagados: presiona 👁 ENCENDER OJOS para que "
                              "Cosmos vea la cámara.\n", "sistema")
        contenido = [{"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b}"}}
                     for b in imagenes]
        contenido.append({"type": "text", "text": f"{self._contexto(leer_json(DETECCIONES_FILE, {}))}"
                                                  f"\n\nINSTRUCCIÓN: {pregunta}"})
        mensajes = ([{"role": "system", "content": SYSTEM_PROMPT_COSMOS}] + self.chat_hist[-4:]
                    + [{"role": "user", "content": contenido}])
        self.chat_busy = True
        self.btn_send.configure(state="disabled", bg=PANEL2)
        self._hablar = self.voz_activa.get()
        self._voz_buf = ""
        if self._hablar:
            self._voz_enviar("!callar")
        self._chat_insert("COSMOS   ", "bot")
        threading.Thread(target=self._worker_chat, args=(mensajes, pregunta),
                         daemon=True).start()

    def _worker_chat(self, mensajes, pregunta):
        cuerpo = {"messages": mensajes, "stream": True, "temperature": 0.2, "max_tokens": 220}
        partes = []
        try:
            req = urllib.request.Request(f"{COSMOS_URL}/v1/chat/completions",
                                         data=json.dumps(cuerpo).encode(),
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=180) as resp:
                for crudo in resp:
                    linea = crudo.decode("utf-8", "replace").strip()
                    if not linea.startswith("data:"):
                        continue
                    dato = linea[5:].strip()
                    if dato == "[DONE]":
                        break
                    d = json.loads(dato)
                    trozo = (d.get("choices") or [{}])[0].get("delta", {}).get("content") or ""
                    if trozo:
                        partes.append(trozo)
                        self.out_queue.put(("chat", trozo))
                        self._voz_trozo(trozo)
        except Exception as e:  # noqa: BLE001
            self.out_queue.put(("chat", f"[No pude hablar con Cosmos: {e}. "
                                        "Revisa: sudo systemctl restart cosmos-vision]"))
        self._voz_flush()
        self.out_queue.put(("chat_fin", (pregunta, "".join(partes))))

    def _fin_respuesta(self, pregunta, respuesta):
        self._chat_insert("\n\n")
        if respuesta.strip():
            self.chat_hist += [{"role": "user", "content": pregunta},
                               {"role": "assistant", "content": respuesta}]
            self.chat_hist = self.chat_hist[-8:]
        self.chat_busy = False
        self.btn_send.configure(state="normal", bg=ACERO)

    # ---------------------------------------------------------------- voz
    def _iniciar_voz(self):
        if self.voz_proc is not None and self.voz_proc.poll() is None:
            return True
        if not os.path.exists(VOZ_CMD[1]):
            return False
        env = dict(os.environ, XDG_RUNTIME_DIR=os.environ.get("XDG_RUNTIME_DIR",
                                                              f"/run/user/{os.getuid()}"))
        self.voz_proc = subprocess.Popen(VOZ_CMD, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.STDOUT, text=True, bufsize=1, env=env)
        self._attach_reader(self.voz_proc, "voz")
        return True

    def _voz_enviar(self, linea):
        with self.voz_lock:
            if not self._iniciar_voz():
                return
            try:
                self.voz_proc.stdin.write(linea.replace("\n", " ") + "\n")
                self.voz_proc.stdin.flush()
            except (BrokenPipeError, OSError):
                self.voz_proc = None

    def _decir(self, texto):
        if self.voz_activa.get():
            self._voz_enviar(texto)

    def _voz_trozo(self, trozo):
        if not self._hablar:
            return
        self._voz_buf += trozo
        while True:
            m = FIN_FRASE_RE.match(self._voz_buf)
            if not m:
                break
            self._voz_enviar(m.group(1).strip())
            self._voz_buf = self._voz_buf[m.end():]

    def _voz_flush(self):
        if self._hablar and self._voz_buf.strip():
            self._voz_enviar(self._voz_buf.strip())
        self._voz_buf = ""

    def _cambio_voz(self):
        if not self.voz_activa.get():
            self._voz_enviar("!callar")

    # ================================================================ LIDAR 2D
    def start_bringup(self):
        if self._alive("bringup"):
            return
        kill_patterns(KNOWN_2D_PATTERNS)
        self._launch("bringup", "ros2 launch slam_toolbox_bringup bringup_launch.py",
                     "Lanzando LIDAR + TFs + slam_toolbox…")

    def open_rviz(self):
        if not self._alive("rviz"):
            self._launch("rviz", f"rviz2 -d {RVIZ_CONFIG}", "Abriendo RViz 2D…")

    def save_map(self):
        nombre = simpledialog.askstring("Guardar mapa 2D", "Nombre (vacío = fecha y hora):",
                                        parent=self)
        if nombre is None:
            return
        os.makedirs(MAPS_DIR, exist_ok=True)
        destino = os.path.join(MAPS_DIR, nombre.strip() or
                               datetime.now().strftime("mapa_%Y%m%d_%H%M%S"))

        def worker():
            run_shell(f"ros2 run nav2_map_server map_saver_cli -f '{destino}' "
                      "--ros-args -p save_map_timeout:=10.0",      # 2 s por defecto: poco
                      new_group=False).communicate()
            self._qlog("Mapa 2D guardado." if os.path.exists(destino + ".pgm")
                       else "No se pudo guardar el mapa 2D (¿slam_toolbox corriendo?).")

        threading.Thread(target=worker, daemon=True).start()

    def stop_2d(self, then=None):
        def worker():
            self._stop_proc("bringup", 10)
            self._stop_proc("rviz", 5)
            if kill_patterns(KNOWN_2D_PATTERNS):
                self._qlog("Limpieza: se cerraron procesos residuales del LIDAR.")
            if then:
                then()
        threading.Thread(target=worker, daemon=True).start()

    # ================================================================ sistema
    def fijar_modo_15w(self):
        if not os.path.exists(PERF_SCRIPT):
            messagebox.showerror("No encontrado", f"No existe {PERF_SCRIPT}", parent=self)
            return
        self._log("Fijando el modo de energía de 15W…")

        def worker():
            proc = subprocess.run(["sudo", "-n", "bash", PERF_SCRIPT], capture_output=True,
                                  text=True, stdin=subprocess.DEVNULL)
            if proc.returncode != 0:
                proc = subprocess.run(["pkexec", "bash", PERF_SCRIPT], capture_output=True,
                                      text=True, stdin=subprocess.DEVNULL)
            self._qlog("Modo 15W activo." if proc.returncode == 0 else
                       "No se pudo fijar el modo 15W: " + (proc.stderr or proc.stdout).strip()[-300:])
            self._leer_energia()

        threading.Thread(target=worker, daemon=True).start()

    def _leer_energia(self):
        try:
            out = subprocess.run(["nvpmodel", "-q"], capture_output=True, text=True,
                                 timeout=5).stdout
            modo = out.split("NV Power Mode:")[1].split()[0]
        except (OSError, subprocess.SubprocessError, IndexError):
            modo = "?"
        self.out_queue.put(("energia", modo))

    def _monitor_sistema(self):
        try:
            mem = {}
            with open("/proc/meminfo") as f:
                for linea in f:
                    k, v = linea.split(":")
                    mem[k] = int(v.split()[0])
            total = mem["MemTotal"] / 1048576
            usado = total - mem["MemAvailable"] / 1048576
            frac = usado / total
            color = LIMA if frac < 0.75 else AMBAR if frac < 0.9 else ROJO
            self.lbl_ram.configure(text=f"{usado:.1f} / {total:.1f} GB", fg=color)
            self.barra_ram.delete("all")
            self.barra_ram.create_rectangle(0, 0, int(130 * frac), 6, fill=color, width=0)
        except (OSError, KeyError, ValueError):
            pass

        if (self._cosmos_salida and self._pagina != "asistente" and not self.chat_busy
                and time.time() - self._cosmos_salida > COSMOS_APAGAR_S):
            self._cosmos_salida = None
            self.cosmos_servicio(False)

        if os.path.exists(PEDIDO_OJOS):
            try:
                os.remove(PEDIDO_OJOS)
            except OSError:
                pass
            if not self._alive("detector"):
                self._log("La página web pidió encender la cámara.")
                self.encender_ojos()

        # salud de Cosmos: cada 5 s en el asistente, cada 15 s en las demás páginas
        intervalo = 5 if self._pagina == "asistente" else 15
        if time.time() - self._ultimo_cosmos < intervalo:
            self.after(3000, self._monitor_sistema)
            return
        self._ultimo_cosmos = time.time()

        def cosmos():
            try:
                ok = b"ok" in urllib.request.urlopen(f"{COSMOS_URL}/health", timeout=2).read()
            except Exception:  # noqa: BLE001
                ok = False
            if not ok and subprocess.run(["systemctl", "is-active", "--quiet",
                                          "cosmos-vision"]).returncode != 0:
                ok = None  # servicio apagado a propósito
            self.out_queue.put(("cosmos", ok))

        threading.Thread(target=cosmos, daemon=True).start()
        self.after(3000, self._monitor_sistema)

    def _actualizar_vista(self):
        """Muestra la cámara en vivo (la imagen que deja el detector) y lo que ve.

        Solo trabaja con la página «asistente» a la vista: decodificar la imagen en Tk
        varias veces por segundo gasta CPU aunque nadie la esté mirando.
        """
        if self._pagina != "asistente":
            self.after(1000, self._actualizar_vista)
            return
        try:
            fresca = (self._alive("detector") and os.path.exists(VISTA_FILE)
                      and time.time() - os.path.getmtime(VISTA_FILE) < 3)
            if fresca:
                mtime = os.path.getmtime(VISTA_FILE)
                if mtime != self._vista_mtime:
                    self._vista_mtime = mtime
                    img = tk.PhotoImage(file=VISTA_FILE)
                    self.lbl_vista.configure(image=img, text="")
                    self._img_vista = img  # mantener la referencia (si no, Tk la borra)
                self._vista_estado = "viva"
            else:
                estado = "esperando" if self._alive("detector") else "apagada"
                if estado != self._vista_estado:
                    self._vista_estado = estado
                    self._img_vista = None
                    self.lbl_vista.configure(
                        image="", text="Encendiendo la cámara…" if estado == "esperando"
                        else "Cámara apagada\n\nPresiona  👁 ENCENDER OJOS")
            if time.time() - self._ultimo_ve > 1.0:
                self._ultimo_ve = time.time()
                datos = leer_json(DETECCIONES_FILE, {}) if fresca else {}
                objetos = datos.get("camara", [])
                if not fresca:
                    texto = "—"
                elif not objetos:
                    texto = "Ningún objeto conocido a la vista."
                else:
                    lineas = []
                    for o in sorted(objetos, key=lambda o: o.get("distancia_m") or 99)[:12]:
                        dist = f"{o['distancia_m']:.1f} m" if o.get("distancia_m") else "? m"
                        lineas.append(f"■ {o['clase']}  ·  {dist}\n    {o['direccion']}  "
                                      f"({o['confianza'] * 100:.0f}%)")
                    texto = "\n".join(lineas)
                self.lbl_ve.configure(text=texto)
        except (tk.TclError, OSError, ValueError):
            pass  # el archivo se estaba reemplazando justo en ese instante
        # el detector escribe ~5 imágenes/s: revisar cada 200 ms basta
        self.after(200 if self._vista_estado == "viva" else 1000, self._actualizar_vista)

    def stop_all(self, then=None):
        pendientes = {"n": 2}
        lock = threading.Lock()

        def uno():
            with lock:
                pendientes["n"] -= 1
                listo = pendientes["n"] == 0
            if listo and then:
                then()

        self.stop_2d(then=uno)
        self.terminar_mapeo(then=uno)
        for k in ("visor3d", "inspector"):
            if self._alive(k):
                threading.Thread(target=lambda k_=k: self._stop_proc(k_, 3), daemon=True).start()

    # ================================================================ estado
    def _poll_status(self):
        vivo = {k: self._alive(k) for k in PROC_NAMES}
        for k, c in self.luces.items():
            c.configure(bg=LIMA if vivo[k] else TENUE)
        for k in PROC_NAMES:
            if self._was_alive[k] and not vivo[k] and k not in self._expected_stop:
                if k in ("visor3d", "inspector", "rviz_cam", "rviz_map", "rviz"):
                    pass  # ventanas que el usuario cierra
                elif k == "unir":
                    self._log("Terminó la unión de zonas.")
                else:
                    self._log(f"⚠ {PROC_NAMES[k]} se cerró inesperadamente (ver registro).")
                if k == "camera":
                    self.camera_ready = False
            if not vivo[k]:
                self._expected_stop.discard(k)
            self._was_alive[k] = vivo[k]

        if (self.sesion_db and not self.busy_3d and not vivo["rtabmap"] and not vivo["camera"]
                and not os.path.exists(self.sesion_db)):
            # la cámara falló antes de arrancar RTAB-Map: se cancela la sesión vacía
            try:
                os.remove(base_de(self.sesion_db) + "_info.json")
            except OSError:
                pass
            self.sesion_db = None
        if self.busy_3d:
            pass
        elif vivo["rtabmap"] or (self.sesion_db and self.procs["rtabmap"] is not None):
            self.btn_mapear.configure(text="■   TERMINAR Y GUARDAR", state="normal", bg=AMBAR,
                                      fg=OSCURO)
        elif not self.sesion_db:
            self.btn_mapear.configure(text="▶   EMPEZAR A MAPEAR", state="normal", bg=LIMA,
                                      fg=OSCURO)
            if not vivo["camera"]:
                self._tarjetas_reposo()
        if vivo["camera"] and self.camera_ready and not vivo["rtabmap"]:
            self._tarjeta("camara", "Lista", "Profundidad + color alineados", LIMA)
        ojos = vivo["detector"]
        self.lbl_ojos.configure(text="Ojos encendidos: Cosmos ve la cámara." if ojos else
                                "Ojos apagados: Cosmos no ve nada hasta que los enciendas.",
                                fg=LIMA if ojos else AMBAR)
        self.btn_ojos.configure(state="disabled" if ojos else "normal")
        self.after(1000, self._poll_status)

    def _on_close(self):
        if getattr(self, "cm_activo", False):
            self._cm_parar()
        if any(self._alive(k) for k in PROC_NAMES) or self.busy_3d:
            if not messagebox.askyesno("Salir", "Hay procesos corriendo. ¿Detenerlos "
                                                "(guardando el mapa) y salir?", parent=self):
                return
            self._log("Cerrando todo antes de salir…")
            self.stop_all()
            self._esperar_y_salir()
            return
        self.destroy()

    def _esperar_y_salir(self):
        if not self.busy_3d and not any(self._alive(k) for k in PROC_NAMES):
            self.destroy()
            return
        self.after(500, self._esperar_y_salir)

    def destroy(self):
        if self.voz_proc is not None and self.voz_proc.poll() is None:
            self.voz_proc.terminate()
        super().destroy()


if __name__ == "__main__":
    Panel().mainloop()
