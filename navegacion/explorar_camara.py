#!/usr/bin/env python3
"""«Explorar solo» con la cámara de profundidad, sin LIDAR (lógica: agente_camara.py).

Usa el mismo nodo del agente del LIDAR (agente_ros.py), con todas sus protecciones: permiso de robot_web, latido de
la página, enlace, STOP al salir y tope de velocidad. Cambia de dónde ve (profundidad de la Astra), cómo mide el giro
(IMU de la ESP32) y el avance (pulsos de las ruedas). Hacia dónde ir sale de las fronteras del mapa de RTAB-Map
cuando las hay; si no, de lo que ve y de por dónde ya pasó. Lo lanza robot_mapeo.py. robot.conf: CAMARA_X (m del
centro del robot a la cámara, 0.17), CAMARA_ALTO (m, 0.29), PULSOS_M_IZQ (188) y las AGENTE_* y ROBOT_* de siempre."""
import math
import os
import sys
import time
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import agente_ros as A  # noqa: E402
from agente import Orden, _dif  # noqa: E402
from agente_camara import AgenteCamara, percibir  # noqa: E402
from fronteras import Cierre  # noqa: E402
from fuerza import Fuerza
from odometria_ruedas import Ruedas  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402
from tf2_ros import TransformException  # noqa: E402

ESPERA_MAPA_S = float(os.environ.get("AGENTE_ESPERA_MAPA_S", "45"))         # lo que espera a que RTAB-Map se ubique antes de arrancar
VEL_TOPE = 30                # %: la cámara no ve a menos de 0.6 m, hay que poder frenar antes


class Adaptador:
    """Le da a NodoAgente la forma de llamar que ya usa (angulos, scan) con el agente de la cámara."""

    def __init__(self, nodo, cfg):
        self.n, self.a = nodo, AgenteCamara(cfg)

    def __getattr__(self, k):
        return getattr(self.a, k)

    def paso(self, _angulos, vista, t, edad_scan=0.0, enlace="ok", objetivo=None):
        n = self.n
        yaw, avance = n.leer_ruedas()
        if yaw is None:
            return Orden("STOP", 0, "SIN_IMU", "No recibo la IMU de los motores: quieto", {})
        vista = n.al_presente(vista, yaw)
        ubicado = t - n.t_odom < 1.5
        if not n.arranco:
            if not ubicado and t - n.t_inicio < ESPERA_MAPA_S:
                self.a.yaw = yaw
                return Orden("STOP", 0, "BUSCA", "Esperando a que el mapa se ubique con la cámara…", {})
            n.arranco = True
        # sin haberse ubicado nunca no hay adónde volver: explora con lo que ve
        return self.a.paso(vista, yaw, avance, t, edad=edad_scan, enlace=enlace, objetivo=objetivo,
                           ubicado=ubicado or not n.t_odom)


class NodoCamara(A.NodoAgente):
    def __init__(self, a):
        self.k, self.t_odom, self.arranco, self.tele = None, 0.0, False, {}
        self.ruedas, self.giros = Ruedas(), deque(maxlen=60)       # giros: (hora, yaw) de los últimos segundos
        super().__init__(a)
        conf = A.leer_conf()

        def num(clave, defecto):
            try:
                return float(conf.get(clave) or defecto)
            except ValueError:
                return defecto
        self.cam_x, self.cam_alto = num("CAMARA_X", 0.17), num("CAMARA_ALTO", 0.29)
        self.cfg.vel, self.cfg.vel_giro = min(self.cfg.vel, VEL_TOPE), min(self.cfg.vel_giro, VEL_TOPE)
        self.cfg.vel_min = min(self.cfg.vel_min, self.cfg.vel)
        self.cfg.d_parar, self.cfg.d_lento, self.cfg.margen = AgenteCamara.PARAR, AgenteCamara.LENTO, AgenteCamara.MARGEN
        self.agente = Adaptador(self, self.cfg)
        self.fuerza, mandar = Fuerza(self.ruedas.pulsos), self.motores.manejar      # el agente pide velocidad; a la placa va fuerza

        def manejar(cmd, vel):
            return mandar(cmd, self.fuerza.paso(cmd, vel, self.tele, time.monotonic()))
        self.motores.manejar = manejar
        self.cierre = Cierre(5, 30, 90.0, 12.0)     # con la cámara el mapa crece más lento: sin apuro por terminar
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self._cb_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/depth/image_raw", self._cb_prof,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        for tema in ("/rtabmap/odom", "/odom"):
            self.create_subscription(Odometry, tema, self._cb_odom, qos_profile_sensor_data)
        if self.fronteras:
            self.create_subscription(OccupancyGrid, "/rtabmap/map", self._cb_mapa, QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    # ---- sensores
    def _cb_scan(self, msg):
        pass                                        # aquí manda la cámara, aunque haya un /scan

    def _cb_info(self, m):
        if m.k[0] > 0:
            self.k = (m.k[0], m.k[2], m.k[4], m.k[5])

    def _cb_prof(self, m):
        ahora = time.monotonic()
        if self.k is None or m.encoding != "16UC1" or ahora - self.t_scan < 0.07:
            return
        z = np.frombuffer(m.data, np.uint16).reshape(m.height, -1)[:, :m.width].astype(np.float32) / 1000
        self.scan = percibir(z, self.k, self.cam_alto, self.cam_x)
        self.angulos, self.t_scan = None, ahora
        sello = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        retraso = self.get_clock().now().nanoseconds * 1e-9 - sello
        self.retraso_scan = retraso if 0 <= retraso < 5 else 0.0

    def _cb_odom(self, m):
        c = m.pose.covariance[0]
        q = m.pose.pose.orientation
        if math.isfinite(c) and c < 9999 and (q.w or q.x or q.y or q.z):
            self.t_odom = time.monotonic()

    def _leer_motores(self):
        pedir = self.motores.estado
        guardado = {}

        def estado():
            guardado["m"] = pedir()
            return guardado["m"]
        self.motores.estado = estado
        try:
            super()._leer_motores()
        finally:
            del self.motores.estado                 # vuelve al método de la clase
        m = guardado.get("m") or {}
        self.tele = m.get("telemetria") or {}
        if isinstance(self.tele.get("yawAct"), (int, float)):
            self.giros.append((time.monotonic() - float(m.get("telemetria_edad_s") or 0.05), float(self.tele["yawAct"])))

    def al_presente(self, vista, yaw):
        """La imagen se tomó hace unas décimas: si el robot venía girando, corre los puntos a como mira ahora."""
        if vista is None or not len(vista[0]) or len(self.giros) < 2:
            return vista
        t = self.t_scan - self.retraso_scan
        hs = list(self.giros)
        k = next((i for i in range(len(hs) - 1, 0, -1) if hs[i - 1][0] <= t), None)
        if k is None:
            return vista
        (t0, y0), (t1, y1) = hs[k - 1], hs[k]
        f = min(1.0, (t - t0) / max(1e-3, t1 - t0))
        a = math.radians(_dif(y0 + _dif(y1, y0) * f, yaw))
        if abs(a) < 0.005:
            return vista
        c, s = math.cos(a), math.sin(a)
        return vista[0] @ np.array([[c, s], [-s, c]]), vista[1]

    def leer_ruedas(self):
        """(yaw de la IMU, m avanzados desde la última vez)."""
        t = self.tele
        if t.get("imuOk") is False or not isinstance(t.get("yawAct"), (int, float)):
            return None, 0.0
        return float(t["yawAct"]), self.ruedas.paso(t) or 0.0

    def _pose(self):
        for base, dx in (("camera_link", self.cam_x), ("base_footprint", 0.0)):
            try:
                tr = self.tf.lookup_transform("map", base, Time())
            except TransformException:
                continue
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return (tr.transform.translation.x - dx * math.cos(yaw), tr.transform.translation.y - dx * math.sin(yaw), yaw)
        return None

    def _objetivo(self, ahora):
        return super()._objetivo(ahora) if ahora - self.t_odom < 1.5 else None   # perdido: el rumbo no vale

    def ciclo(self):
        self.t_enlace = 0.0                         # rumbo y ruedas frescos en cada decisión
        if self.scan is None and self.motores_ok and not self.sin_permiso:
            t = time.monotonic() - self.t_inicio
            if t > 90:
                self.terminar = "La cámara de profundidad no manda imagen: revisa su cable USB."
        super().ciclo()


if __name__ == "__main__":
    A.NodoAgente = NodoCamara
    A.main()
