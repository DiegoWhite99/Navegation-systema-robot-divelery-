"""Piezas comunes del reconocimiento de lugares (solo cámara): rutas, formato del dataset y poses.

Fases (ver ROBOT_DELIVERY.md, «Reconocer dónde está»):
  0  RTAB-Map en modo localización contra un mapa guardado (vision/ubicacion.py)
  1  datos reales: cuadros de cada mapa con su pose (lugares_datos.py, grabador_lugares.py)
  2  datos simulados: vistas de cámara generadas desde la nube del mapa (lugares_sim.py)
  3  red de lugares: huella de cada vista e índice por mapa (lugares_red.py); se entrena en la
     Thor con TensorFlow (navegacion/entrenar_lugares_tf.py) y en la Orin corre en ONNX
  4  híbrido: RTAB-Map cuando está seguro, la red cuando se pierde (vision/ubicacion.py)

Formato de un conjunto (datasets/lugares/<base>/<conjunto>/datos.npz, ~mismo para real y simulado):
  prof   uint16 (N, 120, 160)    profundidad en mm (0 = sin lectura), 160x120 como la Astra / 4
  color  uint8  (N, 120, 160, 3) BGR
  pose   float32 (N, 5)          x, y, z, yaw, cabeceo de la cámara en el marco del mapa
                                 (m y grados; yaw 0 = eje x del mapa, cabeceo + = mira abajo)
  t      float64 (N,)            sello de tiempo (real) o índice (simulado)
Los grabados durante el mapeo traen además orden (int8: código de ORDENES, -1 = ninguna o vieja),
orden_vel (int8, %) y orden_humano (bool: la dio una persona; si no, el agente),
y manifiesto.json con el origen ("real", "grabado" o "sim"), la cámara y de qué mapa sale.
Sin ROS: lo importan los scripts con el Python de vision/.venv.
"""
import json
import math
import os
import re

import numpy as np

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAPAS_3D = os.environ.get("ROBOT_MAPAS_3D") or os.path.join(RAIZ, "mapas", "3d")
DATASETS = os.environ.get("ROBOT_DATASETS_LUGARES") or os.path.join(RAIZ, "datasets", "lugares")
MODELOS = os.path.join(RAIZ, "vision", "modelos")
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
BASE_RE = re.compile(r"^mapa3d_\d{8}_\d{6}$")

# Astra Pro a 640x480: fx = fy = 570.3, centro (319.5, 239.5) (lo que guarda RTAB-Map). Todo el
# reconocimiento trabaja a 1/4: 160x120 basta para la forma del lugar y es 16 veces más liviano.
W, H = 160, 120
FX_640, CX_640, CY_640 = 570.342, 319.5, 239.5
ESCALA = W / 640.0
FX = FX_640 * ESCALA
CX = (CX_640 + 0.5) * ESCALA - 0.5
CY = (CY_640 + 0.5) * ESCALA - 0.5
ORDENES = ("STOP", "FWD", "REV", "LEFT", "RIGHT", "ROTL", "ROTR")   # código = posición
ORDEN_JSON = "orden.json"          # en SHM: la última orden de manejo (la escribe robot_web.py)
PROF_MIN, PROF_MAX = 0.3, 6.0          # m: fuera de eso la Astra no da lecturas útiles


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


def num_conf(conf, clave, defecto, lo, hi):
    try:
        v = float(conf.get(clave, defecto))
    except ValueError:
        return defecto
    return v if lo <= v <= hi and math.isfinite(v) else defecto


def escribir_json(ruta, datos):
    tmp = ruta + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(datos, f, ensure_ascii=False, indent=2)
    os.replace(tmp, ruta)


def leer_json(ruta, defecto=None):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


def carpeta_mapa(base):
    if not BASE_RE.match(base):
        raise ValueError(f"nombre de mapa inválido: {base}")
    return os.path.join(DATASETS, base)


def guardar_conjunto(carpeta, prof, color, pose, t, manifiesto, **extra):
    """Escribe datos.npz + manifiesto.json (en .tmp y luego os.replace). `extra`: más arreglos de
    N filas (p. ej. la orden de manejo de cada cuadro en los grabados)."""
    os.makedirs(carpeta, exist_ok=True)
    tmp = os.path.join(carpeta, "datos.tmp.npz")
    np.savez_compressed(tmp, prof=np.asarray(prof, np.uint16), color=np.asarray(color, np.uint8),
                        pose=np.asarray(pose, np.float32), t=np.asarray(t, np.float64), **extra)
    os.replace(tmp, os.path.join(carpeta, "datos.npz"))
    manifiesto = dict(manifiesto, cuadros=int(len(pose)), resolucion=[W, H],
                      camara={"fx": FX, "fy": FX, "cx": CX, "cy": CY},
                      pose_campos=["x", "y", "z", "yaw_grados", "cabeceo_grados"])
    escribir_json(os.path.join(carpeta, "manifiesto.json"), manifiesto)


def cargar_conjunto(carpeta):
    d = np.load(os.path.join(carpeta, "datos.npz"))
    return {k: d[k] for k in d.files}, leer_json(os.path.join(carpeta, "manifiesto.json"), {})


def conjuntos(base, origenes=("real", "grabado", "sim")):
    """Carpetas de conjuntos de un mapa (las que tienen datos.npz), filtradas por origen."""
    raiz = carpeta_mapa(base)
    if not os.path.isdir(raiz):
        return []
    salida = []
    for nombre in sorted(os.listdir(raiz)):
        c = os.path.join(raiz, nombre)
        man = leer_json(os.path.join(c, "manifiesto.json"), {})
        if os.path.exists(os.path.join(c, "datos.npz")) and man.get("origen") in origenes:
            salida.append(c)
    return salida


# ------------------------------------------------------------------ poses
def quat_a_matriz(qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    x, y, z, w = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def adelante_a_angulos(f):
    """Vector «adelante» de la cámara en el mapa -> (yaw, cabeceo) en grados (+ = mira abajo)."""
    f = np.asarray(f, float)
    f = f / (np.linalg.norm(f) or 1.0)
    return math.degrees(math.atan2(f[1], f[0])), math.degrees(math.asin(max(-1.0, min(1.0, -f[2]))))


def pose_optica(x, y, z, qx, qy, qz, qw):
    """Pose del marco óptico (z adelante, x derecha, y abajo; la que exporta RTAB-Map con
    --poses_camera) -> [x, y, z, yaw, cabeceo]."""
    R = quat_a_matriz(qx, qy, qz, qw)
    yaw, cab = adelante_a_angulos(R[:, 2])
    return [x, y, z, yaw, cab]


def pose_camara_link(x, y, z, qx, qy, qz, qw):
    """Pose de camera_link (x adelante, y izquierda, z arriba; la TF map->camera_link)."""
    R = quat_a_matriz(qx, qy, qz, qw)
    yaw, cab = adelante_a_angulos(R[:, 0])
    return [x, y, z, yaw, cab]


def base_camara(yaw, cabeceo):
    """Columnas: adelante, izquierda, arriba de la cámara en el mapa (sin alabeo)."""
    a, b = math.radians(yaw), math.radians(cabeceo)
    f = np.array([math.cos(b) * math.cos(a), math.cos(b) * math.sin(a), -math.sin(b)])
    izq = np.array([-math.sin(a), math.cos(a), 0.0])
    arriba = np.cross(f, izq)
    return np.stack([f, izq, arriba], axis=1)


def dif_angulo(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


# ------------------------------------------------------------------ imágenes
def reducir_prof(prof_mm):
    """Profundidad en mm de cualquier tamaño -> 160x120 (el mínimo válido de cada bloque: la
    superficie más cercana; promediar mezclaría el borde de un mueble con la pared de atrás)."""
    p = np.asarray(prof_mm)
    if p.shape == (H, W):
        return p.astype(np.uint16)
    fy, fx = p.shape[0] // H, p.shape[1] // W
    if fy >= 1 and fx >= 1 and p.shape[0] == H * fy and p.shape[1] == W * fx:
        b = p.reshape(H, fy, W, fx).astype(np.float32)
        b[b <= 0] = np.inf
        m = b.min(axis=(1, 3))
        m[~np.isfinite(m)] = 0
        return m.astype(np.uint16)
    import cv2
    return cv2.resize(p, (W, H), interpolation=cv2.INTER_NEAREST).astype(np.uint16)


def reducir_color(bgr):
    import cv2
    if bgr.shape[:2] == (H, W):
        return bgr
    return cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)


# ------------------------------------------------------------------ mapa 2D
def cargar_grilla(ruta_yaml):
    """map_saver (.yaml + .pgm) -> (grid int16 HxW: 100 ocupado, 0 libre, -1 sin ver; fila 0 abajo,
    res, ox, oy). Igual que vista_mapa.cargar_mapa_2d, sin importar CuPy."""
    import cv2
    conf = {}
    with open(ruta_yaml, encoding="utf-8") as f:
        for linea in f:
            if ":" in linea:
                k, v = linea.split(":", 1)
                conf[k.strip()] = v.strip()
    ruta_img = conf.get("image", "")
    if not os.path.isabs(ruta_img):
        ruta_img = os.path.join(os.path.dirname(os.path.abspath(ruta_yaml)), ruta_img)
    img = cv2.imread(ruta_img, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(ruta_img)
    p = (255.0 - img.astype(np.float32)) / 255.0
    if conf.get("negate", "0").lower() not in ("0", "false"):
        p = 1.0 - p
    g = np.full(img.shape, -1, np.int16)
    g[p > float(conf.get("occupied_thresh", 0.65))] = 100
    g[p < min(float(conf.get("free_thresh", 0.196)), 0.196)] = 0
    origen = [float(t) for t in conf.get("origin", "[0, 0, 0]").strip("[]").split(",")]
    return np.ascontiguousarray(g[::-1]), float(conf.get("resolution", 0.05)), origen[0], origen[1]


# ------------------------------------------------------------------ mensajes de ROS (sin importar ROS)
def imagen_a_bgr(msg):
    """sensor_msgs/Image de color -> BGR (igual que detector_objetos.py, sin cargar onnxruntime)."""
    import cv2
    canales = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
    n = canales.get(msg.encoding)
    if n is None:
        return None
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    arr = arr[:, : msg.width * n].reshape(msg.height, msg.width, n)
    conv = {"rgb8": cv2.COLOR_RGB2BGR, "rgba8": cv2.COLOR_RGBA2BGR, "bgra8": cv2.COLOR_BGRA2BGR,
            "mono8": cv2.COLOR_GRAY2BGR}.get(msg.encoding)
    return cv2.cvtColor(arr, conv) if conv is not None else arr.copy()


def profundidad_mm(msg):
    """sensor_msgs/Image de profundidad (16UC1 en mm o 32FC1 en m) -> uint16 mm (0 = sin lectura)."""
    if msg.encoding in ("16UC1", "mono16"):
        arr = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        return arr[:, : msg.width].copy()
    if msg.encoding == "32FC1":
        arr = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, : msg.width]
        return np.where(np.isfinite(arr) & (arr > 0), np.round(arr * 1000), 0).clip(0, 65535).astype(np.uint16)
    return None
