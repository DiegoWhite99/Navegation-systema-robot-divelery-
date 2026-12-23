#!/usr/bin/env python3
"""Plano en vivo (vista desde arriba, como el mapa de RTAB-Map) para la consola del panel.

Junta lo que publica RTAB-Map y lo dibuja visto desde arriba:
  /rtabmap/cloud_map   nube de puntos con los COLORES reales de la cámara (piso, muebles, paredes)
  /rtabmap/map         mapa de ocupación (espacio libre de fondo)
  /rtabmap/mapPath     recorrido del robot (línea)
  TF map -> camera_link  posición actual del robot
Mapeo 2D (LIDAR + slam_toolbox): /map (ocupación) y TF map -> base_footprint; el recorrido se
arma con las poses (slam_toolbox no lo publica) y el mapa de calor sale de la grilla.
Deja en /dev/shm/panel_slam/:
  plano.png   la imagen (fondo transparente)
  plano.json  resolución, origen y tamaño de la imagen + pose del robot {x, y, yaw}
El panel lo dibuja en MAPEAR (con el robot y los puntos de referencia encima) y lo guarda
junto al mapa al terminar. Lo lanza el panel junto con RTAB-Map.

Dibuja en la GPU (CUDA, vista_mapa.py). Si el panel pide otra vista con el cubo de ángulos
(vista_pedida.json: yaw, pitch, zoom, W, H, lugares), también deja plano_vista.png/.json
(con el robot, el recorrido y los lugares ya dibujados).
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

import plano_limpio
import vista_mapa as vm

# PANEL_SLAM_DIR / PANEL_SLAM_CACHE: solo para pruebas (simulador, mediciones) sin pisar lo del robot.
DIR = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
PNG = os.path.join(DIR, "plano.png")
META = os.path.join(DIR, "plano.json")
LIMPIO = os.path.join(DIR, "plano_limpio.png")   # el que muestra la consola (piso y paredes)
MARCOS_ROBOT = ("camera_link", "base_footprint")   # 3D (RTAB-Map) o 2D (LIDAR)
PASO_CAMINO = 0.05    # m: en 2D se agrega un punto al recorrido cada 5 cm
RES = 0.02            # m por píxel de la imagen (2 cm: se ven los detalles de la nube)
MAX_LADO = 1600       # px; si el mapa crece, se baja la resolución para no pasar de aquí
Z_TECHO = 0.5         # m sobre la altura de la cámara: más arriba es techo y se recorta
MARGEN = 0.3          # m alrededor del mapa
INTERVALO = 1.0 if vm.GPU else 2.5   # s mínimo entre redibujos del plano (en la CPU tarda ~1 s)
PLANO_W, PLANO_H = 1400, 1050   # px del plano (4:3, como la consola web)
PEDIDO = os.path.join(DIR, "vista_pedida.json")
VISTA_PNG = os.path.join(DIR, "plano_vista.png")
VISTA_META = os.path.join(DIR, "plano_vista.json")
INTERVALO_VISTA = 0.4 if vm.GPU else 1.5   # s entre redibujos de la vista pedida (sigue al robot)
LIDAR_JSON = os.path.join(DIR, "lidar.json")   # puntos del LIDAR en vivo para la consola (cuadro LIDAR)
LIDAR_CADA_S = 0.2    # s entre escrituras de lidar.json
LIDAR_MAX_PUNTOS = 360
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
DETECCIONES = os.path.join(os.environ.get("PANEL_SLAM_CACHE", os.path.expanduser("~/.cache/panel_slam")),
                           "detecciones.json")


def conf_lidar():
    """LIDAR_GIRO_GRADOS y LIDAR_X de robot.conf (como el agente): el 0° del LIDAR respecto al frente
    y cuánto está adelante del centro del robot."""
    giro, x = 0.0, 0.0
    try:
        for linea in open(CONF, encoding="utf-8"):
            k, _, v = linea.strip().partition("=")
            v = v.strip().strip("\"'")
            try:
                if k == "LIDAR_GIRO_GRADOS":
                    giro = float(v)
                elif k == "LIDAR_X":
                    x = float(v)
            except ValueError:
                pass
    except OSError:
        pass
    return giro, x


def escribir(ruta, datos):
    tmp = ruta + ".tmp"
    with open(tmp, "wb") as f:
        f.write(datos)
    os.replace(tmp, ruta)


class MapaWeb(Node):
    def __init__(self):
        super().__init__("mapa_web")
        os.makedirs(DIR, exist_ok=True)
        self.meta = None
        self.grid = None        # (array, res, origen x, origen y)
        self.nube = None        # (xyz Nx3, bgr Nx3)
        self.camino = []        # [(x, y, z)]
        self.camino_rtabmap = False   # True si llega /rtabmap/mapPath (si no, se arma con la pose)
        self.escena = None
        self.t_vista = 0.0
        self.cambio = False
        self.t_dibujo = 0.0
        self._ultima_pose = None
        self.tf_buffer = Buffer()
        self.tf = TransformListener(self.tf_buffer, self)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        for topico in ("/rtabmap/map", "/map"):
            self.create_subscription(OccupancyGrid, topico, self._cb_grid, latch)
        self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self._cb_nube, 1)
        self.create_subscription(Path, "/rtabmap/mapPath", self._cb_camino, 1)
        # Puntos del LIDAR en vivo para la consola: en su propio grupo, así el dibujo del plano
        # (hasta ~1 s en la CPU) no los atrasa.
        self.lidar_giro, self.lidar_x = conf_lidar()
        self.t_lidar = 0.0
        self.t_scans = []
        self.create_subscription(LaserScan, "/scan", self._cb_scan, qos_profile_sensor_data,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.25, self._tick)
        self.get_logger().info("Plano listo: nube de color + ocupación + recorrido de RTAB-Map")

    # ------------------------------------------------------------ entradas
    def _cb_scan(self, msg):
        ahora = time.monotonic()
        self.t_scans = [t for t in self.t_scans if ahora - t < 3.0] + [ahora]
        if ahora - self.t_lidar < LIDAR_CADA_S:
            return
        self.t_lidar = ahora
        r = np.asarray(msg.ranges, dtype=np.float64)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment + math.radians(self.lidar_giro)
        ok = np.isfinite(r) & (r >= max(msg.range_min, 0.05)) & (r <= msg.range_max)
        x = r[ok] * np.cos(a[ok]) + self.lidar_x        # marco del robot: x adelante, y izquierda
        y = r[ok] * np.sin(a[ok])
        if len(x) > LIDAR_MAX_PUNTOS:
            i = np.linspace(0, len(x) - 1, LIDAR_MAX_PUNTOS).astype(int)
            x, y = x[i], y[i]
        hz = (len(self.t_scans) - 1) / (self.t_scans[-1] - self.t_scans[0]) if len(self.t_scans) > 2 else 0.0
        datos = {"t": time.time(), "hz": round(hz, 1), "rayos": int(len(r)), "validos": int(ok.sum()),
                 "puntos": [[round(float(px), 2), round(float(py), 2)] for px, py in zip(x, y)]}
        escribir(LIDAR_JSON, json.dumps(datos).encode())

    def _cb_grid(self, msg):
        w, h = msg.info.width, msg.info.height
        if w and h:
            o = msg.info.origin.position
            self.grid = (np.asarray(msg.data, dtype=np.int16).reshape(h, w),
                         msg.info.resolution, o.x, o.y)
            self.cambio = True

    def _cb_nube(self, msg):
        try:
            if "rgb" not in [f.name for f in msg.fields]:
                return
            pts = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z", "rgb"),
                                                 skip_nans=True)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"nube ilegible: {e}")
            return
        if pts.size == 0:
            return
        xyz = pts[:, :3].astype(np.float32)
        rgb = np.ascontiguousarray(pts[:, 3].astype(np.float32)).view(np.uint32)
        bgr = np.stack([rgb & 0xFF, (rgb >> 8) & 0xFF, (rgb >> 16) & 0xFF],
                       axis=1).astype(np.uint8)
        self.nube = (xyz, bgr)
        self.cambio = True

    def _cb_camino(self, msg):
        self.camino_rtabmap = True
        self.camino = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
                       for p in msg.poses]
        self.cambio = True

    # ------------------------------------------------------------ dibujo (GPU)
    def _objetos(self):
        try:
            with open(DETECCIONES, encoding="utf-8") as f:
                return json.load(f).get("mapa", []) or []
        except (OSError, ValueError):
            return []

    def _armar_escena(self):
        if self.nube is None and self.grid is None:
            return None
        if self.nube is not None:
            xyz, bgr = self.nube
            rgb = bgr[:, ::-1]
        else:
            xyz, rgb = np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8)
        # la nube de RTAB-Map ya viene filtrada (un punto cada ~5 cm): no se limpia
        # objetos del detector solo en 3D (en 2D serían de una sesión anterior con la cámara)
        return vm.Escena(xyz, rgb, separacion=0.05, grid=self.grid, camino=self.camino,
                         objetos=self._objetos() if self.nube is not None else [],
                         limpiar_ruido=False)

    def _dibujar(self):
        self.escena = self._armar_escena()
        if self.escena is None:
            return
        img, m = vm.render(self.escena, 90.0, 90.0, PLANO_W, PLANO_H)
        ok, png = cv2.imencode(".png", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        if ok:
            escribir(PNG, png.tobytes())
            res = 1.0 / m["s"]
            cx, cy = m["centro"][0], m["centro"][1]
            x0 = cx + m["u0"] - PLANO_W / 2 * res
            y0 = cy + m["v0"] - PLANO_H / 2 * res
            cam = [(p[0], p[1]) for p in self.camino]
            self.meta = {"res": res, "w": PLANO_W, "h": PLANO_H, "origen": [x0, y0],
                         "t_mapa": time.time(), "gpu": m["gpu"],
                         "puntos": 0 if self.nube is None else int(len(self.nube[0])),
                         "tipo": "3d" if self.nube is not None else "2d",
                         "area_m2": self._area_libre(),
                         "recorrido_m": round(sum(math.dist(a, b) for a, b in
                                                  zip(cam, cam[1:])), 2),
                         # recorrido (máx. 400 puntos) para el visor de mapas guardados
                         "camino": [[round(c, 3) for c in p] for p in
                                    self.camino[::max(1, len(self.camino) // 400)]]}
            if self.grid is not None:
                png, limpio = plano_limpio.dibujar(self.grid, self.camino)
                if png:
                    escribir(LIMPIO, png)
                    self.meta["limpio"] = limpio

    def _area_libre(self):
        """m² de piso visto libre en el mapa de ocupación (lo que lleva mapeado)."""
        if self.grid is None:
            return None
        g, r = self.grid[0], self.grid[1]
        return round(float(((g >= 0) & (g < 35)).sum()) * r * r, 1)

    def _vista_pedida(self, pose):
        """Vista desde otro ángulo, solo mientras el panel la está mirando."""
        try:
            with open(PEDIDO, encoding="utf-8") as f:
                ped = json.load(f)
        except (OSError, ValueError):
            return
        if time.time() - ped.get("t", 0) > 3 or self.escena is None:
            return
        if time.time() - self.t_vista < INTERVALO_VISTA:
            return
        self.t_vista = time.time()
        self.escena.pose = pose
        self.escena.lugares = ped.get("lugares", [])
        W = int(min(max(ped.get("W", 900), 320), 1920))
        H = int(min(max(ped.get("H", 600), 240), 1200))
        modo = "calor" if ped.get("modo") == "calor" else "real"
        # encuadre fijo que pide la consola (escala en px/m y centro x,y en el mapa): el mapa no se
        # encoge de golpe cuando crece o RTAB-Map suma un pedazo lejos
        escala, centro = ped.get("escala"), ped.get("centro")
        try:
            escala = float(escala) if escala is not None else None
            centro = ([float(centro[0]), float(centro[1]), self.escena.z_piso]
                      if isinstance(centro, (list, tuple)) and len(centro) == 2 else None)
        except (TypeError, ValueError):
            escala = centro = None
        img, m = vm.render(self.escena, float(ped.get("yaw", 45)), float(ped.get("pitch", 38)),
                           W, H, zoom=float(ped.get("zoom", 1.0)), modo=modo, escala=escala, centro_xyz=centro)
        ok, png = cv2.imencode(".png", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        if ok:
            escribir(VISTA_PNG, png.tobytes())
            m["t"] = time.time()
            m["pedido_t"] = ped.get("t", 0)
            escribir(VISTA_META, json.dumps(m).encode())

    def _tick(self):
        if self.cambio and time.time() - self.t_dibujo > INTERVALO:
            self.cambio = False
            self.t_dibujo = time.time()
            try:
                self._dibujar()
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"no pude dibujar el plano: {e}")
        pose = None
        for marco in MARCOS_ROBOT:
            try:
                t = self.tf_buffer.lookup_transform("map", marco, Time())
            except Exception:  # noqa: BLE001  (aún no hay mapa / TF, u otro tipo de mapeo)
                continue
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            pose = {"x": round(t.transform.translation.x, 3),
                    "y": round(t.transform.translation.y, 3), "yaw": round(yaw, 3)}
            break
        if pose and not self.camino_rtabmap:          # 2D: el recorrido sale de las poses
            ult = self.camino[-1] if self.camino else None
            if ult is None or math.hypot(pose["x"] - ult[0], pose["y"] - ult[1]) >= PASO_CAMINO:
                self.camino.append((pose["x"], pose["y"], 0.0))
                self.camino = self.camino[-5000:]
                self.cambio = True
        datos = dict(self.meta or {})
        if pose:
            datos["pose"], datos["t_pose"] = pose, time.time()
            self._ultima_pose = (pose, datos["t_pose"])
        elif self._ultima_pose:
            datos["pose"], datos["t_pose"] = self._ultima_pose
        if datos:
            escribir(META, json.dumps(datos).encode())
        try:
            self._vista_pedida(pose or (self._ultima_pose[0] if self._ultima_pose else None))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"no pude dibujar la vista pedida: {e}")


def main():
    rclpy.init()
    nodo = MapaWeb()
    ejecutor = MultiThreadedExecutor(num_threads=2)
    ejecutor.add_node(nodo)
    try:
        ejecutor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
