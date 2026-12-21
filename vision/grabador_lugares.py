#!/usr/bin/env python3
"""Fase 1 · Grabador del mapeo 3D: mientras RTAB-Map hace el mapa, guarda cuadros de la cámara
(profundidad + color a 160x120) con la pose en vivo (TF map -> camera_link) y la orden de manejo
de ese momento (orden.json de robot_web.py: quién manejaba y cómo). Así cada mapeo deja, además del
mapa, cómo se recorrió el lugar: más cuadros que los que guarda RTAB-Map y la «respuesta» para
enseñar a manejar más adelante.

Lo lanza robot_mapeo.py con GRABAR_DATASET=si en robot.conf (clave «grabador») y lo cierra con
Ctrl+C antes que a RTAB-Map: al cerrarse escribe datasets/lugares/<base>/grabado/datos.npz (formato
en lugares_comun.py, con orden/orden_vel/orden_humano) y recorrido.csv. Las poses son las de ese
momento, sin la optimización final del mapa (manifiesto: "pose_fuente": "en_vivo").
Costo: ~2 cuadros/s, ~100 KB por cuadro en RAM hasta cerrar (10 min ≈ 120 MB, se guarda por partes).

Uso: vision/.venv/bin/python grabador_lugares.py --base mapa3d_AAAAMMDD_HHMMSS [--hz 2]
"""
import argparse
import csv
import os
import signal
import threading
import time
from datetime import datetime

import numpy as np
import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image

import lugares_comun as L

PARTE = 300            # cuadros por parte en disco (no se juntan todos en RAM)
ORDEN_VIEJA_S = 0.5    # una orden más vieja que esto ya no manda (el puente frena a los 0.35 s)


class Grabador(Node):
    def __init__(self, base, hz):
        super().__init__("grabador_lugares")
        self.base = base
        self.carpeta = os.path.join(L.carpeta_mapa(base), "grabado")
        os.makedirs(self.carpeta, exist_ok=True)
        self.lock = threading.Lock()
        self.color = None
        self.prof = None
        self.filas = []
        self.partes = []
        self.descartes = {"sin_tf": 0, "sin_imagen": 0}
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        sd = qos_profile_sensor_data
        self.create_subscription(Image, "/camera/color/image_raw", self._cb_color, sd)
        self.create_subscription(Image, "/camera/depth/image_raw", self._cb_prof, sd)
        self.create_timer(1.0 / hz, self._tomar)
        self.get_logger().info(f"Grabando cuadros para reconocer lugares en {self.carpeta} ({hz} por s)")

    def _cb_color(self, msg):
        with self.lock:
            self.color = (time.monotonic(), msg)

    def _cb_prof(self, msg):
        with self.lock:
            self.prof = (time.monotonic(), msg)

    def _orden(self):
        o = L.leer_json(os.path.join(L.SHM, L.ORDEN_JSON), {}) or {}
        edad = time.time() - float(o.get("t", 0))
        d = str(o.get("dir", "")).upper()
        if edad > ORDEN_VIEJA_S or d not in L.ORDENES:
            return -1, 0, True, None
        return L.ORDENES.index(d), int(o.get("vel", 0) or 0), o.get("origen") != "agente", round(edad, 3)

    def _tomar(self):
        ahora = time.monotonic()
        with self.lock:
            c, p = self.color, self.prof
        if not c or not p or ahora - c[0] > 0.3 or ahora - p[0] > 0.3:
            self.descartes["sin_imagen"] += 1
            return
        try:
            tf = self.tf_buffer.lookup_transform("map", "camera_link", Time.from_msg(p[1].header.stamp))
        except Exception:
            try:
                tf = self.tf_buffer.lookup_transform("map", "camera_link", Time())
            except Exception:
                self.descartes["sin_tf"] += 1
                return
        bgr = L.imagen_a_bgr(c[1])
        mm = L.profundidad_mm(p[1])
        if bgr is None or mm is None:
            self.descartes["sin_imagen"] += 1
            return
        tr, q = tf.transform.translation, tf.transform.rotation
        pose = L.pose_camara_link(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)
        orden, vel, humano, edad = self._orden()
        st = p[1].header.stamp
        self.filas.append((L.reducir_prof(mm), L.reducir_color(bgr), pose, st.sec + st.nanosec * 1e-9,
                           orden, vel, humano, edad))
        if len(self.filas) >= PARTE:
            self._volcar()

    def _volcar(self):
        if not self.filas:
            return
        ruta = os.path.join(self.carpeta, f"parte_{len(self.partes):03d}.npz")
        f = list(zip(*self.filas))
        np.savez(ruta, prof=np.stack(f[0]), color=np.stack(f[1]), pose=np.array(f[2], np.float32),
                 t=np.array(f[3]), orden=np.array(f[4], np.int8), orden_vel=np.array(f[5], np.int8),
                 orden_humano=np.array(f[6], bool),
                 orden_edad=np.array([-1.0 if e is None else e for e in f[7]], np.float32))
        self.partes.append(ruta)
        self.filas = []

    def cerrar(self):
        """Junta las partes en datos.npz + recorrido.csv y las borra."""
        self._volcar()
        if not self.partes:
            self.get_logger().info("No grabé ningún cuadro (¿sin TF del mapa?).")
            return
        ds = [np.load(r) for r in self.partes]
        junto = {k: np.concatenate([d[k] for d in ds]) for k in ds[0].files}
        man = {"origen": "grabado", "mapa": self.base, "pose_fuente": "en_vivo",
               "creado": datetime.now().isoformat(timespec="seconds"), "descartes": self.descartes,
               "ordenes": list(L.ORDENES)}
        L.guardar_conjunto(self.carpeta, junto["prof"], junto["color"], junto["pose"], junto["t"], man,
                           orden=junto["orden"], orden_vel=junto["orden_vel"],
                           orden_humano=junto["orden_humano"], orden_edad=junto["orden_edad"])
        tmp = os.path.join(self.carpeta, "recorrido.csv.tmp")
        with open(tmp, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "z", "yaw", "cabeceo", "orden", "vel", "humano"])
            for i in range(len(junto["t"])):
                o = int(junto["orden"][i])
                w.writerow([f"{junto['t'][i]:.3f}", *[f"{v:.3f}" for v in junto["pose"][i]],
                            L.ORDENES[o] if o >= 0 else "", int(junto["orden_vel"][i]),
                            int(junto["orden_humano"][i])])
        os.replace(tmp, os.path.join(self.carpeta, "recorrido.csv"))
        for r in self.partes:
            os.remove(r)
        self.get_logger().info(f"Guardé {len(junto['t'])} cuadros en {self.carpeta}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", required=True)
    ap.add_argument("--hz", type=float, default=2.0)
    a = ap.parse_args()
    rclpy.init()
    nodo = Grabador(a.base, min(max(a.hz, 0.2), 10.0))
    fin = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: fin.set())
    hilo = threading.Thread(target=rclpy.spin, args=(nodo,), daemon=True)
    hilo.start()
    while not fin.is_set() and rclpy.ok():
        fin.wait(0.2)
    try:
        nodo.cerrar()
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
