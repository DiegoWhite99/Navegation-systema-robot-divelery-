#!/usr/bin/env python3
"""Detector de objetos YOLO11n (ONNX en CPU) para la cámara Orbbec Astra Pro.

- Usa la imagen de color, la profundidad alineada (depth_registration:=true) y
  camera_info para saber QUÉ hay, A QUÉ DISTANCIA y HACIA DÓNDE.
- Si RTAB-Map está mapeando (TF map -> cámara), ubica cada objeto dentro del
  mapa 3D y lo recuerda; un objeto se da por confirmado al verlo 3 veces.
- Publica:
    /deteccion/imagen      sensor_msgs/Image        imagen con recuadros
    /deteccion/objetos     std_msgs/String (JSON)   lo que ve ahora + memoria
    /deteccion/marcadores  visualization_msgs/MarkerArray  etiquetas en el mapa
- Escribe ~/.cache/panel_slam/detecciones.json para que el Panel SLAM se lo
  pase a Nemotron.
- Escucha /deteccion/reiniciar (std_msgs/Empty) para olvidar los objetos
  cuando empieza un mapa nuevo.

Se ejecuta con el venv de ~/Documents/ROS/vision (onnxruntime) después de
cargar el entorno de ROS 2.
"""

import colorsys
import json
import os
import threading
import time
import unicodedata
import zlib
from collections import deque

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
import tf2_ros
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker, MarkerArray

AQUI = os.path.dirname(os.path.abspath(__file__))
MODELO = os.path.join(AQUI, "modelos", "yolo11n.onnx")
# PANEL_SLAM_DIR / PANEL_SLAM_CACHE: solo para pruebas (mediciones) sin pisar lo del robot.
CACHE = os.environ.get("PANEL_SLAM_CACHE", os.path.expanduser("~/.cache/panel_slam"))
SALIDA = os.path.join(CACHE, "detecciones.json")
# Imagen actual y mini-clip (últimos cuadros cada ~1.5 s) para el modelo de visión (Cosmos).
DIR_CLIP = os.path.join(CACHE, "clip")
# Vista en vivo para el panel (imagen con recuadros). En RAM (/dev/shm) para no gastar
# el disco: se reescribe varias veces por segundo. PPM porque Tk lo abre sin librerías.
VISTA = os.path.join(os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam"), "vista.ppm")
VISTA_TAM = (480, 360)
# Profundidad a color (cerca = rojo, lejos = azul, sin lectura = gris) para la consola web: JPEG.
PROFUNDIDAD_JPG = os.path.join(os.path.dirname(VISTA), "profundidad.jpg")
PROF_MAX_M = 6.0
# Video en vivo para la consola a la velocidad de la cámara (30 fps), aparte de YOLO (5 Hz): cada
# cuadro nuevo va en JPEG con los últimos recuadros dibujados encima. robot_web.py lo pasa tal
# cual (sin volver a comprimir). Mientras nadie mira (sin MIRANDO_* en 3 s) no se hace: ahorra CPU.
VISTA_JPG = os.path.join(os.path.dirname(VISTA), "vista.jpg")
MIRANDO_CAMARA = os.path.join(os.path.dirname(VISTA), "mirando_camara")         # lo toca robot_web.py
MIRANDO_PROFUNDIDAD = os.path.join(os.path.dirname(VISTA), "mirando_profundidad")  # lo toca panel_url.py
MIRANDO_S = 3.0
VIDEO_CALIDAD = 88           # nítido: la consola lo baja solo si la red no alcanza
VIDEO_TAM = (640, 480)       # la resolución de la cámara (vista.ppm del panel sigue en 480x360)
CLIP_CUADROS = 4
CLIP_INTERVALO_S = 1.5

# 80 clases COCO en el orden del modelo, en español.
CLASES = [
    "persona", "bicicleta", "carro", "moto", "avión", "bus", "tren", "camión",
    "bote", "semáforo", "hidrante", "señal de pare", "parquímetro", "banca",
    "pájaro", "gato", "perro", "caballo", "oveja", "vaca", "elefante", "oso",
    "cebra", "jirafa", "morral", "sombrilla", "bolso", "corbata", "maleta",
    "frisbee", "esquís", "snowboard", "balón", "cometa", "bate", "guante de béisbol",
    "patineta", "tabla de surf", "raqueta", "botella", "copa", "taza", "tenedor",
    "cuchillo", "cuchara", "tazón", "banano", "manzana", "sándwich", "naranja",
    "brócoli", "zanahoria", "perro caliente", "pizza", "dona", "pastel", "silla",
    "sofá", "planta", "cama", "mesa", "inodoro", "monitor", "portátil", "mouse",
    "control remoto", "teclado", "celular", "microondas", "horno", "tostadora",
    "lavaplatos", "nevera", "libro", "reloj", "florero", "tijeras", "peluche",
    "secador", "cepillo de dientes",
]
# Cosas que se mueven solas: se reportan en vivo pero no se guardan en el mapa.
NO_EN_MAPA = {"persona", "perro", "gato", "pájaro"}
# Clases que en una oficina son casi siempre falsos positivos de YOLO
# (en la prueba del 26-nov salieron "parquímetro" y "cama" donde había escritorios).
IGNORAR = {
    "carro", "moto", "avión", "bus", "tren", "camión", "bote", "semáforo", "hidrante",
    "señal de pare", "parquímetro", "caballo", "oveja", "vaca", "elefante", "oso",
    "cebra", "jirafa", "esquís", "snowboard", "tabla de surf", "cama", "inodoro",
}
VECES_CONFIRMADO = 3


def sin_tildes(texto):
    """cv2.putText no dibuja tildes ni eñes."""
    return "".join(c for c in unicodedata.normalize("NFD", texto)
                   if unicodedata.category(c) != "Mn")


def color_clase(clase):
    h = (zlib.crc32(clase.encode()) % 360) / 360.0
    r, g, b = colorsys.hsv_to_rgb(h, 0.75, 1.0)
    return r, g, b


def imagen_a_bgr(msg):
    canales = {"rgb8": 3, "bgr8": 3, "rgba8": 4, "bgra8": 4, "mono8": 1}
    n = canales.get(msg.encoding)
    if n is None:
        return None
    arr = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    arr = arr[:, : msg.width * n].reshape(msg.height, msg.width, n)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if msg.encoding == "rgba8":
        return cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
    if msg.encoding == "bgra8":
        return cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
    if msg.encoding == "mono8":
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    return arr.copy()


def profundidad_a_metros(msg):
    if msg.encoding in ("16UC1", "mono16"):
        arr = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)
        return arr[:, : msg.width].astype(np.float32) / 1000.0
    if msg.encoding == "32FC1":
        arr = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)
        return arr[:, : msg.width].copy()
    return None


def letterbox(img, size):
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nh, nw = round(h * r), round(w * r)
    top, left = (size - nh) // 2, (size - nw) // 2
    lienzo = np.full((size, size, 3), 114, np.uint8)
    lienzo[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh))
    return lienzo, r, left, top


def rotacion(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class Detector(Node):
    def __init__(self):
        super().__init__("detector_objetos")
        self.hz = self.declare_parameter("hz", 5.0).value
        self.umbral = self.declare_parameter("confianza", 0.45).value
        self.radio_fusion = self.declare_parameter("radio_fusion_m", 0.6).value
        hilos = self.declare_parameter("hilos", 3).value

        opciones = ort.SessionOptions()
        opciones.intra_op_num_threads = int(hilos)
        opciones.inter_op_num_threads = 1
        # GPU (CUDA) primero: ~23 ms por imagen contra ~160 ms en CPU, y deja la CPU
        # libre para RTAB-Map. Si CUDA no está disponible, sigue en CPU.
        ort.set_default_logger_severity(3)
        self.sesion = ort.InferenceSession(
            MODELO, opciones, providers=["CUDAExecutionProvider", "CPUExecutionProvider"])
        self.dispositivo = ("GPU" if "CUDAExecutionProvider" in self.sesion.get_providers()
                            else "CPU")
        entrada = self.sesion.get_inputs()[0]
        self.nombre_entrada = entrada.name
        self.tam = int(entrada.shape[2])

        self.color = None
        self.profundidad = None
        self.info = None
        self.ultimo_stamp = None
        self.memoria = []
        self.siguiente_id = 1
        self.tiempos = []
        self.ultimo_estado = time.monotonic()
        self.clip = deque(maxlen=CLIP_CUADROS)
        self.ultimo_clip = 0.0

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        sd = qos_profile_sensor_data
        # Las imágenes en su propio grupo: llegan mientras YOLO trabaja (ejecutor de varios hilos),
        # así el video no se frena cada vez que corre la detección.
        g_img = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Image, "/camera/color/image_raw", self._cb_color, sd, callback_group=g_img)
        self.create_subscription(Image, "/camera/depth/image_raw", self._cb_prof, sd, callback_group=g_img)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self._cb_info, sd, callback_group=g_img)
        self.create_subscription(Empty, "/deteccion/reiniciar", self._cb_reiniciar, 10)
        self.pub_img = self.create_publisher(Image, "/deteccion/imagen", 2)
        self.pub_obj = self.create_publisher(String, "/deteccion/objetos", 2)
        self.pub_mk = self.create_publisher(MarkerArray, "/deteccion/marcadores", 2)

        self.create_timer(1.0 / self.hz, self.procesar, callback_group=MutuallyExclusiveCallbackGroup())
        self.cajas = []                  # últimos recuadros [(x1, y1, x2, y2, color, texto)] en la imagen original
        self.nuevo_color = threading.Event()
        self.prof_escrita = 0.0          # cuándo escribió profundidad.jpg el hilo de video
        threading.Thread(target=self._hilo_video, daemon=True).start()
        self.create_timer(1.0, self.publicar_marcadores)
        os.makedirs(os.path.dirname(SALIDA), exist_ok=True)
        os.makedirs(DIR_CLIP, exist_ok=True)
        os.makedirs(os.path.dirname(VISTA), exist_ok=True)
        self.get_logger().info(
            f"Detector listo: YOLO11n {self.tam}px en {self.dispositivo}, {self.hz} Hz")

    # ------------------------------------------------------------ entradas
    def _cb_color(self, msg):
        self.color = msg
        self.nuevo_color.set()

    def _cb_prof(self, msg):
        self.profundidad = msg

    def _cb_info(self, msg):
        self.info = msg

    def _cb_reiniciar(self, _msg):
        self.memoria = []
        self.siguiente_id = 1
        self.get_logger().info("Memoria de objetos reiniciada (mapa nuevo).")

    # ------------------------------------------------------------ YOLO
    def detectar(self, img):
        lienzo, r, izq, arriba = letterbox(img, self.tam)
        x = lienzo[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        salida = self.sesion.run(None, {self.nombre_entrada: x})[0][0].T  # (8400, 84)
        puntajes = salida[:, 4:]
        clases = puntajes.argmax(1)
        conf = puntajes[np.arange(len(clases)), clases]
        keep = conf > self.umbral
        if not keep.any():
            return []
        cajas, clases, conf = salida[keep, :4], clases[keep], conf[keep]
        x1 = (cajas[:, 0] - cajas[:, 2] / 2 - izq) / r
        y1 = (cajas[:, 1] - cajas[:, 3] / 2 - arriba) / r
        w = cajas[:, 2] / r
        h = cajas[:, 3] / r
        # NMS por clase (desplazando cada clase para que no se mezclen)
        desplaz = clases * 4096.0
        rects = np.stack([x1 + desplaz, y1, w, h], 1).tolist()
        idx = cv2.dnn.NMSBoxes(rects, conf.tolist(), self.umbral, 0.5)
        idx = np.array(idx).flatten() if len(idx) else []
        alto, ancho = img.shape[:2]
        dets = []
        for i in idx:
            bx1 = int(max(0, x1[i]))
            by1 = int(max(0, y1[i]))
            bx2 = int(min(ancho - 1, x1[i] + w[i]))
            by2 = int(min(alto - 1, y1[i] + h[i]))
            clase = CLASES[int(clases[i])]
            if bx2 > bx1 and by2 > by1 and clase not in IGNORAR:
                dets.append((clase, float(conf[i]), (bx1, by1, bx2, by2)))
        return dets

    # ------------------------------------------------------------ geometría
    def distancia(self, prof, caja, forma_color):
        if prof is None:
            return None
        sy = prof.shape[0] / forma_color[0]
        sx = prof.shape[1] / forma_color[1]
        x1, y1, x2, y2 = caja
        bw, bh = x2 - x1, y2 - y1
        # Primero el centro del recuadro; si ahí no hay lecturas (ropa oscura,
        # vidrio, pantallas negras absorben el infrarrojo) se usa casi todo el recuadro.
        for margen, percentil in ((0.3, 50), (0.1, 35)):
            cx1, cx2 = int((x1 + margen * bw) * sx), int((x2 - margen * bw) * sx)
            cy1, cy2 = int((y1 + margen * bh) * sy), int((y2 - margen * bh) * sy)
            region = prof[cy1:max(cy2, cy1 + 1), cx1:max(cx2, cx1 + 1)]
            vals = region[(region > 0.2) & (region < 8.0)]
            if vals.size >= 10:
                return float(np.percentile(vals, percentil))
        return None

    def tf_al_mapa(self, frame, stamp):
        try:
            return self.tf_buffer.lookup_transform(
                "map", frame, Time.from_msg(stamp), timeout=Duration(seconds=0.05))
        except Exception:
            try:
                return self.tf_buffer.lookup_transform("map", frame, Time())
            except Exception:
                return None

    def recordar(self, clase, pos, conf):
        for o in self.memoria:
            if o["clase"] == clase and np.linalg.norm(np.subtract(o["pos"], pos)) < self.radio_fusion:
                n = min(o["veces"], 20)
                o["pos"] = [(a * n + b) / (n + 1) for a, b in zip(o["pos"], pos)]
                o["veces"] += 1
                o["confianza"] = max(o["confianza"], conf)
                o["ultima_vez"] = time.time()
                return
        self.memoria.append({"id": self.siguiente_id, "clase": clase, "pos": list(pos),
                             "veces": 1, "confianza": conf, "ultima_vez": time.time()})
        self.siguiente_id += 1

    # ------------------------------------------------------------ ciclo
    def procesar(self):
        msg, info = self.color, self.info
        if msg is None or info is None:
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == self.ultimo_stamp:
            return
        self.ultimo_stamp = stamp
        img = imagen_a_bgr(msg)
        if img is None:
            self.get_logger().warn(f"Codificación de color no soportada: {msg.encoding}",
                                   throttle_duration_sec=10.0)
            return
        prof = None
        if self.profundidad is not None:
            t_c = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t_p = self.profundidad.header.stamp.sec + self.profundidad.header.stamp.nanosec * 1e-9
            if abs(t_c - t_p) < 0.2:
                prof = profundidad_a_metros(self.profundidad)
        if prof is None:
            self.get_logger().warn("Sin profundidad sincronizada: no puedo medir distancias.",
                                   throttle_duration_sec=10.0)

        self.guardar_cuadro(img)
        t0 = time.monotonic()
        dets = self.detectar(img)
        self.tiempos.append(time.monotonic() - t0)

        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        tf = self.tf_al_mapa(msg.header.frame_id, msg.header.stamp)
        pose_cam = None
        if tf is not None:
            R = rotacion(tf.transform.rotation)
            tr = tf.transform.translation
            T = np.array([tr.x, tr.y, tr.z])
            pose_cam = T.tolist()

        alto, ancho = img.shape[:2]
        en_camara = []
        cajas = []
        for clase, conf, (x1, y1, x2, y2) in dets:
            u, v = (x1 + x2) / 2, (y1 + y2) / 2
            dist = self.distancia(prof, (x1, y1, x2, y2), img.shape)
            direccion = ("a la izquierda" if u < ancho * 0.35
                         else "a la derecha" if u > ancho * 0.65 else "al frente")
            item = {"clase": clase, "confianza": round(conf, 2), "direccion": direccion,
                    "distancia_m": round(dist, 2) if dist else None}
            en_camara.append(item)
            if dist and tf is not None and fx > 0 and clase not in NO_EN_MAPA:
                p_cam = np.array([(u - cx) * dist / fx, (v - cy) * dist / fy, dist])
                self.recordar(clase, (R @ p_cam + T).tolist(), conf)
            # dibujo
            rr, gg, bb = color_clase(clase)
            col = (int(bb * 255), int(gg * 255), int(rr * 255))
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
            texto = f"{sin_tildes(clase)} {conf * 100:.0f}%" + (f" {dist:.1f}m" if dist else "")
            cajas.append((x1 / ancho, y1 / alto, x2 / ancho, y2 / alto, col, texto))
            (tw, th), _ = cv2.getTextSize(texto, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
            cv2.rectangle(img, (x1, max(0, y1 - th - 8)), (x1 + tw + 6, y1), col, -1)
            cv2.putText(img, texto, (x1 + 3, max(th, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (20, 20, 20), 1, cv2.LINE_AA)

        self.cajas = cajas               # el hilo de video los dibuja en cada cuadro nuevo
        out = Image()
        out.header = msg.header
        out.height, out.width = img.shape[:2]
        out.encoding = "bgr8"
        out.step = out.width * 3
        out.data = img.tobytes()
        self.pub_img.publish(out)
        ok, ppm = cv2.imencode(".ppm", cv2.resize(img, VISTA_TAM, interpolation=cv2.INTER_AREA))
        if ok:
            self._escribir(VISTA, ppm.tobytes())
        if prof is not None and time.monotonic() - self.prof_escrita > 1.0:   # si no la escribe el video
            self._escribir_profundidad(prof)

        confirmados = []
        for o in self.memoria:
            if o["veces"] < VECES_CONFIRMADO:
                continue
            item = {"id": o["id"], "clase": o["clase"],
                    "x": round(o["pos"][0], 2), "y": round(o["pos"][1], 2),
                    "z": round(o["pos"][2], 2), "veces_visto": o["veces"]}
            if pose_cam is not None:
                item["distancia_desde_camara_m"] = round(
                    float(np.linalg.norm(np.subtract(o["pos"], pose_cam))), 2)
            confirmados.append(item)

        datos = {"actualizado": time.time(), "mapeando": tf is not None,
                 "pose_camara": [round(v, 3) for v in pose_cam] if pose_cam else None,
                 "camara": en_camara, "mapa": confirmados}
        texto = json.dumps(datos, ensure_ascii=False)
        self.pub_obj.publish(String(data=texto))
        tmp = SALIDA + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(texto)
        os.replace(tmp, SALIDA)

        ahora = time.monotonic()
        if ahora - self.ultimo_estado > 5 and self.tiempos:
            ms = 1000 * sum(self.tiempos) / len(self.tiempos)
            tasa = len(self.tiempos) / (ahora - self.ultimo_estado)
            self.get_logger().info(
                f"Estado: {tasa:.1f} det/s, {ms:.0f} ms por imagen, "
                f"{len(confirmados)} objetos en el mapa")
            self.tiempos = []
            self.ultimo_estado = ahora

    def guardar_cuadro(self, img):
        """Guarda la imagen limpia (sin recuadros) y el mini-clip para Cosmos."""
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            return
        datos = jpg.tobytes()
        self._escribir(os.path.join(DIR_CLIP, "actual.jpg"), datos)
        ahora = time.time()
        if ahora - self.ultimo_clip >= CLIP_INTERVALO_S:
            self.ultimo_clip = ahora
            self.clip.append((ahora, datos))
            nombres = []
            for i, (t, d) in enumerate(self.clip):
                nombre = f"cuadro_{i}.jpg"
                self._escribir(os.path.join(DIR_CLIP, nombre), d)
                nombres.append({"archivo": nombre, "t": t})
            self._escribir(os.path.join(DIR_CLIP, "clip.json"),
                           json.dumps({"cuadros": nombres}).encode())

    @staticmethod
    def _escribir(ruta, datos):
        tmp = f"{ruta}.{os.getpid()}.{threading.get_ident()}.tmp"   # propio de este proceso e hilo: no se pisan
        with open(tmp, "wb") as f:
            f.write(datos)
        os.replace(tmp, ruta)

    # ------------------------------------------------------------ video en vivo (30 fps)
    @staticmethod
    def _mirando(marca):
        try:
            return time.time() - os.path.getmtime(marca) < MIRANDO_S
        except OSError:
            return False

    def _hilo_video(self):
        """Cada cuadro nuevo de la cámara -> vista.jpg (y profundidad.jpg) mientras alguien mira."""
        ultimo = None
        while rclpy.ok():
            if not self.nuevo_color.wait(0.5):
                continue
            self.nuevo_color.clear()
            msg = self.color
            if msg is None or msg is ultimo:
                continue
            ultimo = msg
            try:
                if self._mirando(MIRANDO_CAMARA):
                    self._escribir_video(msg)
                prof = self.profundidad
                if prof is not None and self._mirando(MIRANDO_PROFUNDIDAD):
                    metros = profundidad_a_metros(prof)
                    if metros is not None:
                        self._escribir_profundidad(metros)
                        self.prof_escrita = time.monotonic()
            except Exception as e:     # el video nunca tumba al detector
                self.get_logger().warn(f"Video en vivo: {e}", throttle_duration_sec=10.0)

    def _escribir_video(self, msg):
        img = imagen_a_bgr(msg)
        if img is None:
            return
        if (img.shape[1], img.shape[0]) != VIDEO_TAM:
            img = cv2.resize(img, VIDEO_TAM, interpolation=cv2.INTER_AREA)
        w, h = VIDEO_TAM
        for x1, y1, x2, y2, col, texto in self.cajas:
            a, b, c, d = int(x1 * w), int(y1 * h), int(x2 * w), int(y2 * h)
            cv2.rectangle(img, (a, b), (c, d), col, 2)
            (tw, th), _ = cv2.getTextSize(texto, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
            cv2.rectangle(img, (a, max(0, b - th - 8)), (a + tw + 6, b), col, -1)
            cv2.putText(img, texto, (a + 3, max(th, b - 5)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (20, 20, 20), 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, VIDEO_CALIDAD])
        if ok:
            self._escribir(VISTA_JPG, jpg.tobytes())

    def _escribir_profundidad(self, prof):
        valida = (prof > 0.2) & (prof < PROF_MAX_M + 2)
        norma = (255 - np.clip(prof / PROF_MAX_M, 0, 1) * 255).astype(np.uint8)
        img = cv2.applyColorMap(norma, cv2.COLORMAP_TURBO)
        img[~valida] = (38, 30, 34)
        img = cv2.resize(img, VISTA_TAM, interpolation=cv2.INTER_NEAREST)
        h, w = img.shape[:2]
        centro = prof[prof.shape[0] * 2 // 5:prof.shape[0] * 3 // 5, prof.shape[1] * 2 // 5:prof.shape[1] * 3 // 5]
        vals = centro[(centro > 0.2) & (centro < 8)]
        texto = f"{np.median(vals):.2f} m" if vals.size > 20 else "sin lectura"
        cv2.drawMarker(img, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 22, 2)
        cv2.putText(img, texto, (w // 2 + 14, h // 2 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, texto, (w // 2 + 14, h // 2 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if ok:
            self._escribir(PROFUNDIDAD_JPG, jpg.tobytes())

    def publicar_marcadores(self):
        arr = MarkerArray()
        borrar = Marker()
        borrar.action = Marker.DELETEALL
        arr.markers.append(borrar)
        ahora = self.get_clock().now().to_msg()
        for o in self.memoria:
            if o["veces"] < VECES_CONFIRMADO:
                continue
            r, g, b = color_clase(o["clase"])
            esfera = Marker()
            esfera.header.frame_id = "map"
            esfera.header.stamp = ahora
            esfera.ns, esfera.id = "objetos", o["id"]
            esfera.type, esfera.action = Marker.SPHERE, Marker.ADD
            esfera.pose.position.x, esfera.pose.position.y, esfera.pose.position.z = o["pos"]
            esfera.pose.orientation.w = 1.0
            esfera.scale.x = esfera.scale.y = esfera.scale.z = 0.15
            esfera.color.r, esfera.color.g, esfera.color.b, esfera.color.a = r, g, b, 0.9
            texto = Marker()
            texto.header = esfera.header
            texto.ns, texto.id = "etiquetas", o["id"]
            texto.type, texto.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            texto.pose.position.x, texto.pose.position.y = o["pos"][0], o["pos"][1]
            texto.pose.position.z = o["pos"][2] + 0.25
            texto.pose.orientation.w = 1.0
            texto.scale.z = 0.18
            texto.color.r = texto.color.g = texto.color.b = texto.color.a = 1.0
            texto.text = f"{o['clase']} #{o['id']}"
            arr.markers += [esfera, texto]
        self.pub_mk.publish(arr)


def main():
    rclpy.init()
    nodo = Detector()
    ejecutor = MultiThreadedExecutor(num_threads=3)   # imágenes y YOLO en paralelo
    ejecutor.add_node(nodo)
    try:
        ejecutor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
