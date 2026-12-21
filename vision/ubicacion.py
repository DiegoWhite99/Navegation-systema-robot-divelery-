#!/usr/bin/env python3
"""Fases 0 y 4 · ¿Dónde estoy? El robot se ubica en un mapa 3D guardado, solo con la cámara.

Corre junto a RTAB-Map en modo localización (robot_mapeo.py, pedido «ubicar»: cámara + RTAB-Map
con localization:=true sobre una copia de la .db, que no se modifica) y junta dos fuentes:
  rtabmap  /rtabmap/localization_pose: RTAB-Map reconoció el lugar (cierre con el mapa) y entre
           reconocimientos la odometría visual sigue la pose (TF map -> camera_link)
  red      la huella de lo que ve la cámara contra el índice del mapa (lugares_red.py): no
           necesita historia, sirve recién encendido o si movieron el robot a mano
Modos (UBICACION_MODO en robot.conf o --modo):
  hibrido  (por defecto) manda RTAB-Map cuando está seguro; si lleva UBICACION_PERDIDO_S sin
           reconocer y la red da el mismo lugar 3 veces seguidas con confianza, la red da la pose
           (estado dudoso) y se la pasa a RTAB-Map como pista (/rtabmap/initialpose, cada 10 s
           como mucho) para que confirme. Cuando las dos ven, se mide cuánto coinciden.
  rtabmap  solo RTAB-Map (la base: fase 0)
  red      solo la red (para probarla en el campo)
Escribe /dev/shm/panel_slam/ubicacion.json cada 0.5 s: estado ubicado|dudoso|perdido|buscando,
fuente, pose {x, y, yaw}, texto para la persona y el detalle de cada fuente. No mueve el robot.

Uso: vision/.venv/bin/python ubicacion.py --base mapa3d_AAAAMMDD_HHMMSS [--modo hibrido]
"""
import argparse
import math
import os
import signal
import threading
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

import lugares_comun as L

SALIDA = os.path.join(L.SHM, "ubicacion.json")
CONSECUTIVAS = 3             # la red tiene que dar el mismo lugar estas veces seguidas
PISTA_CADA_S = 10.0
RED_HZ = 2.0


def conf_ubicacion():
    c = L.leer_conf()
    return {"modo": c.get("UBICACION_MODO", "hibrido").lower(),
            "perdido_s": L.num_conf(c, "UBICACION_PERDIDO_S", 8.0, 1, 120),
            "loc_vale_s": L.num_conf(c, "UBICACION_VALE_S", 20.0, 2, 300),
            "conf_red": L.num_conf(c, "UBICACION_CONF_RED", 0.05, 0.0, 1.0)}


class Ubicacion(Node):
    def __init__(self, base, modo, ajustes):
        super().__init__("ubicacion_lugares")
        self.base, self.modo, self.aj = base, modo, ajustes
        self.lock = threading.Lock()
        self.inicio = time.time()
        self.t_loc = None              # último reconocimiento de RTAB-Map (time.time())
        self.n_loc = 0
        self.prof = None
        self.red = None                # último resultado de la red
        self.racha = []                # resultados confiados seguidos de la red
        self.t_pista = 0.0
        self.n_pistas = 0
        self.acuerdo = []              # distancias red - rtabmap cuando las dos ven (m)
        self.indice = self.huella = None
        self.red_error = None
        if modo != "rtabmap":
            try:
                from lugares_red import Huella, Indice
                self.huella = Huella()
                self.indice = Indice.cargar(base, self.huella.nombre)
            except Exception as e:  # noqa: BLE001  (sin índice sigue con RTAB-Map)
                self.red_error = (f"sin índice de lugares para este mapa ({e.__class__.__name__}): "
                                  f"corre lugares_sim.py {base} rejilla y lugares_red.py indexar {base}")
                self.get_logger().warn(self.red_error)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseWithCovarianceStamped, "/rtabmap/localization_pose", self._cb_loc, 10)
        if self.indice is not None:
            self.create_subscription(Image, "/camera/depth/image_raw", self._cb_prof, qos_profile_sensor_data)
            self.create_timer(1.0 / RED_HZ, self._red)
        self.pista_pub = self.create_publisher(PoseWithCovarianceStamped, "/rtabmap/initialpose", 1)
        self.create_timer(0.5, self._tick)
        self.get_logger().info(f"Ubicándome en {base} (modo {modo}, huella "
                               f"{self.huella.nombre if self.indice is not None else 'ninguna'})")

    # ------------------------------------------------------------ fuentes
    def _cb_loc(self, msg):
        with self.lock:
            self.t_loc = time.time()
            self.n_loc += 1

    def _cb_prof(self, msg):
        with self.lock:
            self.prof = (time.monotonic(), msg)

    def _red(self):
        with self.lock:
            p = self.prof
        if not p or time.monotonic() - p[0] > 0.5:
            return
        mm = L.profundidad_mm(p[1])
        if mm is None:
            return
        t0 = time.perf_counter()
        r = self.indice.consultar(self.huella(L.reducir_prof(mm))[0])
        r["ms"] = round((time.perf_counter() - t0) * 1000, 1)
        r["t"] = time.time()
        with self.lock:
            self.red = r
            if r["conf"] >= self.aj["conf_red"]:
                ult = self.racha[-1] if self.racha else None
                if ult and not (math.hypot(r["x"] - ult["x"], r["y"] - ult["y"]) < 0.7
                                and L.dif_angulo(r["yaw"], ult["yaw"]) < 40):
                    self.racha = []
                self.racha = (self.racha + [r])[-CONSECUTIVAS:]
            else:
                self.racha = []

    def _pose_tf(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "camera_link", Time())
        except Exception:
            return None
        tr, q = tf.transform.translation, tf.transform.rotation
        x, y, z, yaw, _ = L.pose_camara_link(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)
        return {"x": x, "y": y, "z": z, "yaw": yaw}

    def _pista(self, r, z):
        """La pose de la red como pista para RTAB-Map (lo hace buscar cerca de ahí)."""
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = r["x"], r["y"], z
        a = math.radians(r["yaw"]) / 2
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a), math.cos(a)
        cov = np.zeros(36)
        cov[0] = cov[7] = 0.5 ** 2
        cov[35] = math.radians(30) ** 2
        m.pose.covariance = cov.tolist()
        self.pista_pub.publish(m)
        self.t_pista, self.n_pistas = time.time(), self.n_pistas + 1

    # ------------------------------------------------------------ decisión
    def _tick(self):
        ahora = time.time()
        with self.lock:
            t_loc, red, racha = self.t_loc, self.red, list(self.racha)
        tf = self._pose_tf()
        edad_loc = ahora - t_loc if t_loc else None
        rt_ok = self.modo != "red" and tf is not None and edad_loc is not None and edad_loc < self.aj["loc_vale_s"]
        red_ok = len(racha) >= CONSECUTIVAS and red is not None and ahora - red["t"] < 2.0
        if red is not None and tf is not None and edad_loc is not None and edad_loc < 3.0:
            d = math.hypot(red["x"] - tf["x"], red["y"] - tf["y"])
            self.acuerdo = (self.acuerdo + [d])[-200:]
        estado, fuente, pose = "buscando", None, None
        if rt_ok:
            estado, fuente, pose = "ubicado", "rtabmap", tf
            texto = "Ubicado en el mapa (RTAB-Map reconoció el lugar)."
        elif self.modo != "rtabmap" and red_ok:
            fuente, pose = "red", {k: red[k] for k in ("x", "y", "yaw")}
            estado = "ubicado" if self.modo == "red" else "dudoso"
            texto = ("La red reconoce el lugar; espero que RTAB-Map lo confirme." if self.modo == "hibrido"
                     else "Ubicado por la red de lugares.")
            perdido = edad_loc is None or edad_loc > self.aj["perdido_s"]
            if self.modo == "hibrido" and perdido and ahora - self.t_pista > PISTA_CADA_S:
                self._pista(red, tf["z"] if tf else 0.0)
        elif tf is not None and t_loc is not None and self.modo != "red":
            estado, fuente, pose = "dudoso", "odometria", tf
            texto = f"Sigo con la odometría: hace {edad_loc:.0f} s que no reconozco el lugar. Muévete despacio frente a paredes y muebles."
        elif t_loc is None and ahora - self.inicio < 30:
            texto = "Buscando dónde estoy: gira despacio en el sitio para que la cámara vea el lugar."
        else:
            estado = "perdido"
            texto = "No sé dónde estoy: llévame a un lugar que esté en el mapa y gira despacio."
        datos = {
            "t": ahora, "base": self.base, "modo": self.modo, "estado": estado, "fuente": fuente,
            "pose": {k: round(float(v), 3) for k, v in pose.items() if k in ("x", "y", "yaw")} if pose else None,
            "texto": texto,
            "rtabmap": {"reconocimientos": self.n_loc, "hace_s": round(edad_loc, 1) if edad_loc is not None else None},
            "red": ({"huella": self.huella.nombre, "conf": round(red["conf"], 3), "sim": round(red["sim"], 3),
                     "x": round(red["x"], 2), "y": round(red["y"], 2), "yaw": round(red["yaw"], 1),
                     "racha": len(racha), "ms": red.get("ms"), "hace_s": round(ahora - red["t"], 1)}
                    if red else {"huella": self.huella.nombre if self.huella else None, "error": self.red_error}),
            "pistas": self.n_pistas,
            "acuerdo_m": round(float(np.median(self.acuerdo)), 2) if self.acuerdo else None,
        }
        L.escribir_json(SALIDA, datos)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--modo", choices=("hibrido", "rtabmap", "red"))
    a = ap.parse_args()
    aj = conf_ubicacion()
    modo = a.modo or (aj["modo"] if aj["modo"] in ("hibrido", "rtabmap", "red") else "hibrido")
    os.makedirs(L.SHM, exist_ok=True)
    rclpy.init()
    nodo = Ubicacion(a.base, modo, aj)
    fin = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: fin.set())
    threading.Thread(target=rclpy.spin, args=(nodo,), daemon=True).start()
    while not fin.is_set() and rclpy.ok():
        fin.wait(0.2)
    L.escribir_json(SALIDA, {"t": time.time(), "base": a.base, "modo": modo, "estado": "apagado",
                             "fuente": None, "pose": None, "texto": "Dejé de ubicarme."})
    nodo.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
