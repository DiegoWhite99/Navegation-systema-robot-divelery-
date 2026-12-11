#!/usr/bin/env python3
"""Guardia de obstáculos para el manejo rápido (botón «Turbo 80 %» de la consola).

Mientras el robot va hacia adelante (FWD, LEFT o RIGHT) con velocidad >= VEL_GUARDIA, revisa cada
10 ms la última medida de la cámara de profundidad y, si hay algo en el ancho del robot más cerca que
la distancia de frenado de esa velocidad (o una pared pegada que la cámara ya no mide, o no hay
profundidad fresca), manda STOP por la API de robot_web. Con las órdenes más lentas no hace nada:
ahí frena la persona (y ruta_recta.py tiene su propio reflejo).

La cámara da un cuadro cada ~50 ms (20 Hz): la decisión se toma cada 10 ms, pero un obstáculo nuevo
se ve, como mucho, 50 ms después de aparecer.

Escribe su estado en /dev/shm/panel_slam/guardia.json (cada 0.2 s).

Uso (con el entorno de ROS cargado):  python3 navegacion/guardia_obstaculos.py
"""
import json
import os
import threading
import time
import urllib.request

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

MOTORES_URL = os.environ.get("MOTORES_URL", "http://127.0.0.1:6395")
DIR_SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
ARCHIVO = os.path.join(DIR_SHM, "guardia.json")

VEL_GUARDIA = 70           # % desde el que la guardia frena sola (el turbo es 80)
CICLO_S = 0.010            # decide cada 10 ms
SONDEO_MOTORES_S = 0.02    # lee la orden del puente cada 20 ms
PROF_VIEJA_S = 0.4         # sin profundidad más nueva que esto, yendo rápido: frena
ALTURA_CAMARA = 0.29       # m sobre el piso
MEDIO_ANCHO = 0.30         # mitad del robot (23 cm) + margen
K_POR_DEFECTO = (570.34, 319.5, 570.34, 239.5)   # fx, cx, fy, cy de la Astra Pro (color 640x480)


def distancia_parar(vel):
    """Frenada medida: ~19 cm a 35 %, ~55 cm a 50-60 %, ~75 cm a 100 %; más la zona ciega de la
    cámara (0.6 m) y un margen: 80 % → 1.38 m."""
    return 0.5 + 1.1 * vel / 100.0


def api(ruta, datos=None, timeout=0.5):
    cuerpo = json.dumps(datos).encode() if datos is not None else None
    req = urllib.request.Request(MOTORES_URL + ruta, data=cuerpo,
                                 headers={"Content-Type": "application/json"} if cuerpo else {},
                                 method="POST" if cuerpo is not None else "GET")
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b"{}")


class Guardia(Node):
    def __init__(self):
        super().__init__("guardia_obstaculos")
        self.lock = threading.Lock()
        self.k = None
        self.obst = None          # distancia al obstáculo en el camino (m) o None
        self.pegado = False       # pared a < 0.6 m: la cámara no la mide
        self.t_prof = 0.0
        self.orden = "STOP"
        self.t_orden = 0.0
        self.frenadas = 0
        self.ultima_frenada = None
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self._info, 1)
        self.create_subscription(Image, "/camera/depth/image_raw", self._prof, qos_profile_sensor_data)

    def _info(self, m):
        if self.k is None and m.k[0] > 0:
            self.k = (m.k[0], m.k[2], m.k[4], m.k[5])

    def _prof(self, m):
        if m.encoding != "16UC1":
            return
        fx, cx, fy, cy = self.k or K_POR_DEFECTO
        z = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)[::2, ::2].astype(np.float32) / 1000
        v, u = np.mgrid[0:m.height:2, 0:m.width:2]
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy                 # hacia abajo
        valido = (z > 0.3) & (z < 4.0)
        h = ALTURA_CAMARA
        camino = valido & (np.abs(x) < MEDIO_ANCHO) & (y < h - 0.07) & (y > h - 1.0)
        zs = np.sort(z[camino])
        d = float(zs[min(40, len(zs) - 1)]) if len(zs) > 40 else None
        # zona ciega: con una pared pegada, del horizonte para arriba en el centro falta > 85 %
        # (normalmente 20-40 %; medido en los datasets de las pruebas 6 a 8c)
        zona = (v < cy + 40) & (np.abs(u - cx) < 150)
        pegado = float((z[zona] == 0).mean()) > 0.85
        with self.lock:
            self.obst, self.pegado, self.t_prof = d, pegado, time.monotonic()

    # --- hilos ---------------------------------------------------------------------------------
    def sondear_motores(self):
        while rclpy.ok():
            try:
                d = api("/api/motores")
                with self.lock:
                    self.orden, self.t_orden = d.get("orden") or "STOP", time.monotonic()
            except Exception:
                pass
            time.sleep(SONDEO_MOTORES_S)

    def vigilar(self):
        t_stop = t_estado = t_camara = 0.0
        while rclpy.ok():
            ahora = time.monotonic()
            with self.lock:
                orden, obst, pegado, edad = self.orden, self.obst, self.pegado, ahora - self.t_prof
            partes = orden.split()
            direc = partes[0] if partes else "STOP"
            vel = int(partes[1]) if len(partes) > 1 and partes[1].isdigit() else 0
            rapido = direc in ("FWD", "LEFT", "RIGHT") and vel >= VEL_GUARDIA
            motivo = None
            if rapido:
                lim = distancia_parar(vel)
                if edad > PROF_VIEJA_S:
                    motivo = "sin profundidad de la cámara"
                    if ahora - t_camara > 2.0:          # que la enciendan
                        t_camara = ahora
                        threading.Thread(target=self._encender_camara, daemon=True).start()
                elif pegado:
                    motivo = "pared pegada (< 0.6 m)"
                elif obst is not None and obst < lim:
                    motivo = f"obstáculo a {obst:.2f} m (frena a {lim:.2f} m con {vel} %)"
            if motivo and ahora - t_stop > 0.1:
                t_stop = ahora
                try:
                    api("/api/parar", {})
                    with self.lock:
                        self.orden = "STOP"          # no repetir hasta el próximo sondeo
                    self.frenadas += 1
                    self.ultima_frenada = {"t": time.time(), "motivo": motivo, "orden": orden}
                    self.get_logger().info(f"STOP: {motivo} ({orden})")
                except Exception as e:
                    self.get_logger().warn(f"no pude frenar: {e}")
            if ahora - t_estado > 0.2:
                t_estado = ahora
                self._escribir(orden, obst, pegado, edad)
            time.sleep(CICLO_S)

    def _encender_camara(self):
        try:
            api("/api/camara/encender", {}, timeout=2)
        except Exception:
            pass

    def _escribir(self, orden, obst, pegado, edad):
        estado = {"t": time.time(), "vel_guardia": VEL_GUARDIA, "ciclo_ms": CICLO_S * 1000,
                  "orden": orden, "obst_m": None if obst is None else round(obst, 2),
                  "pegado": pegado, "edad_prof_s": round(edad, 2), "frenadas": self.frenadas,
                  "ultima_frenada": self.ultima_frenada}
        try:
            os.makedirs(DIR_SHM, exist_ok=True)
            tmp = ARCHIVO + ".tmp"
            with open(tmp, "w") as f:
                json.dump(estado, f)
            os.replace(tmp, ARCHIVO)
        except OSError:
            pass


def main():
    rclpy.init()
    g = Guardia()
    for f in (g.sondear_motores, g.vigilar):
        threading.Thread(target=f, daemon=True).start()
    g.get_logger().info(f"guardia lista: frena sola desde {VEL_GUARDIA} % hacia adelante, revisa cada "
                        f"{CICLO_S * 1000:.0f} ms (80 % → frena a {distancia_parar(80):.2f} m)")
    try:
        rclpy.spin(g)
    except KeyboardInterrupt:
        pass
    finally:
        g.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
