#!/usr/bin/env python3
"""Claude al volante: ir derecho N metros y volver al punto de partida, solo con la cámara.

- Arranca un mapeo 3D (POST /api/mapeo) y usa su odometría visual (/rtabmap/odom) para saber
  cuánto avanzó y dónde está el origen; el rumbo lo mantiene con la IMU de la ESP32 (yawAct,
  + = izquierda). Si la odometría visual se pierde, sigue con la IMU y estima la distancia
  con la velocidad medida.
- Obstáculos con la profundidad de la Astra: puntos a más de 7 cm sobre el piso, hasta 1 m
  de alto, dentro del ancho del robot + margen. A menos de PARAR_M se pausa (una persona que
  se atraviesa); sigue cuando lleva LIBRE_S despejado. Bloqueado más de FIN_BLOQUEO_S a la
  ida = fin del camino: da la vuelta.
- Seguridad: STOP en finally y con SIGINT/SIGTERM; si alguien manda STOP desde la consola,
  `stop_now` o maneja a mano (la orden del puente deja de ser la mía), aborta. También
  aborta con el archivo /dev/shm/panel_slam/ruta_parar. Velocidad tope 35 %.
- Métricas de la ESP32 en un CSV (esp32/metricas/ruta_<fecha>.csv) a ~10 Hz y un resumen.

Uso (Python del sistema con el entorno de ROS):
    python3 navegacion/ruta_recta.py [--metros 50] [--vel 30] [--sin-mapeo]
"""
import argparse
import csv
import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import shutil
import urllib.request

import cv2
import numpy as np
import rclpy
import rclpy.executors
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

URL = os.environ.get("MOTORES_URL", "http://127.0.0.1:6395")
SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
ARCHIVO_PARAR = f"{SHM}/ruta_parar"
DIR_METRICAS = os.path.expanduser("~/Documents/ROS/esp32/metricas")
DIR_DATASET = os.path.expanduser("~/Documents/ROS/datasets/ruta")
DETECCIONES = os.path.join(os.environ.get("PANEL_SLAM_CACHE", os.path.expanduser("~/.cache/panel_slam")),
                           "detecciones.json")


def persona_al_frente(max_m=1.8):
    """Distancia a una persona al frente según el detector (YOLO), o None."""
    try:
        with open(DETECCIONES) as f:
            d = json.load(f)
        if time.time() - d.get("actualizado", 0) > 1.5:
            return None
        ds = [o["distancia_m"] for o in d.get("camara", [])
              if o.get("clase") == "persona" and o.get("direccion") == "al frente"
              and o.get("distancia_m") and o["distancia_m"] <= max_m]
        return min(ds) if ds else None
    except (OSError, ValueError, KeyError, TypeError):
        return None
def persona_cerca(max_m=3.0):
    """¿El detector ve una persona a menos de max_m, en cualquier dirección?"""
    try:
        with open(DETECCIONES) as f:
            d = json.load(f)
        if time.time() - d.get("actualizado", 0) > 1.5:
            return False
        return any(o.get("clase") == "persona" and (o.get("distancia_m") or 99) <= max_m
                   for o in d.get("camara", []))
    except (OSError, ValueError, KeyError, TypeError):
        return False


VOZ = [os.path.expanduser("~/Documents/ROS/vision/.venv/bin/python"),
       os.path.expanduser("~/Documents/ROS/vision/voz_robot.py")]

ALTURA_CAMARA = 0.29          # m sobre el piso (medida en el pasillo, 2026-12-10)
MEDIO_ANCHO = 0.23 + 0.07     # mitad del robot (46 cm) + margen
PARAR_M = 1.0                 # obstáculo más cerca que esto: pausa
SEGUIR_M = 1.3                # para seguir, nada más cerca que esto...
LIBRE_S = 1.5                 # ...durante este tiempo
FIN_BLOQUEO_S = 25.0          # a la ida, bloqueado tanto tiempo = fin del camino
MAX_BLOQUEO_VUELTA_S = 120.0  # a la vuelta, más que esto: aborta
TOL_RUMBO = 5.0               # grados: dentro, derecho; fuera, arco
GIRO_EN_SITIO = 15.0          # grados: fuera, gira en el sitio (el arco corrige poco)
CENTRAR_M = 0.6              # una pared más cerca que esto (de costado) empuja el rumbo
CENTRAR_MAX = 8.0            # grados, como máximo
ESPERA_QUIETO_S = 0.6        # sin persona a la vista (pared, mueble): esquiva casi de una
ESPERA_PERSONA_S = 2.5       # con algo en el camino, espera esto antes de esquivarlo
LIBRE_ESQUIVAR_M = 1.6       # un rumbo sirve para esquivar si está libre hasta aquí
ESQUIVE_M = 0.8              # lo que avanza por el rumbo de esquive antes de retomar
RUMBOS_ESQUIVE = range(-15, 16, 5)   # grados (+ = izquierda) que ve la cámara con el robot entero
MAX_TOTAL_S = 25 * 60
LENTO_M = 2.5                # con potencia total: algo más cerca que esto → baja a 35 %
VEL_ARCO = 50                # arcos de corrección y esquive, como máximo
VEL_GIRO = 50                # giros en el sitio y reversa, como máximo
VEL_IMPULSO = 83             # 83 % de 744 = 620 ≈ 0.5 V: el toque cuando una rueda se traba
IMPULSO_TRAS_S = 1.0         # una rueda sin pulsos este tiempo mandando moverse → impulso
IMPULSO_S = 0.35             # duración del impulso
ENLACE_ESPERA_S = 30.0       # enlace con la ESP32 caído: espera esto antes de abortar
TRABADO_S = 6.0              # mandando moverse sin pulsos en los odómetros: se detiene (cuida los motores)
CICLO = 0.1
GIRO_PULSO_S = 0.8           # giro en pulsos: tanto girando (0.3 s no lo arrancaba)...
GIRO_PULSO_MAX_S = 1.5       # si un pulso no lo movió, el siguiente es más largo, hasta esto
GIRO_QUIETO_S = 0.7          # ...y tanto quieto


def post(ruta, datos):
    req = urllib.request.Request(URL + ruta, json.dumps(datos).encode(),
                                 {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=1.0) as r:
        return json.loads(r.read() or b"{}")


def get(ruta):
    with urllib.request.urlopen(URL + ruta, timeout=1.0) as r:
        return json.loads(r.read())


def decir(texto):
    try:
        p = subprocess.Popen(VOZ, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
        p.stdin.write(texto.encode())
        p.stdin.close()
    except Exception:
        pass


class Abortar(Exception):
    pass


class Ojos(Node):
    """Profundidad → distancia al obstáculo más cercano en el camino; odometría visual."""

    def __init__(self):
        super().__init__("claude_ruta_recta")
        self.lock = threading.Lock()
        self.k = None
        self.h_piso = None
        self.obst = None          # m al obstáculo más cercano en el camino (None = nada a < 4 m)
        self.t_obst = 0.0
        self.t_cerca = -1e9       # última vez con algo a < 1.3 m (para cuando la Astra se ciega)
        self.libres_g = {}        # rumbo (grados, + = izquierda) → m libres en el ancho del robot
        self.odo = None           # (x, y, yaw_rad, t)
        self.odo_ok_t = -1e9
        self.ult_color = None     # (msg, t monotónico) para el dataset
        self.ult_prof = None
        self.t_cerca_ini = None   # cuándo entró algo a < PARAR_M (para medir la reacción)
        self.reflejo = None       # función(d) que frena en cuanto un cuadro ve algo cerca
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self._info, 5)
        self.create_subscription(Image, "/camera/color/image_raw", self._color, 2)
        self.create_subscription(Image, "/camera/depth/image_raw", self._prof, 2)
        for t in ("/rtabmap/odom", "/odom"):
            self.create_subscription(Odometry, t, self._odom, 10)

    def _color(self, m):
        with self.lock:
            self.ult_color = (m, time.monotonic())

    def _info(self, m):
        if self.k is None and m.k[0] > 0:
            self.k = (m.k[0], m.k[2], m.k[4], m.k[5])

    def _prof(self, m):
        if self.k is None or m.encoding != "16UC1":
            return
        fx, cx, fy, cy = self.k
        z = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000
        z = z[::2, ::2]
        v, u = np.mgrid[0:m.height:2, 0:m.width:2]
        x = (u - cx) * z / fx
        y = (v - cy) * z / fy             # hacia abajo
        valido = (z > 0.3) & (z < 4.0)
        if self.h_piso is None:
            piso = valido & (v > cy + 60) & (np.abs(x) < 0.5) & (z < 2.5)
            h = float(np.median(y[piso])) if piso.sum() > 50 else 0.29
            self.h_piso = h if 0.25 < h < 0.33 else ALTURA_CAMARA   # algo tapa el piso: la medida fija
            self.get_logger().info(f"altura de la cámara sobre el piso: {self.h_piso:.2f} m")
        h = self.h_piso
        camino = valido & (np.abs(x) < MEDIO_ANCHO) & (y < h - 0.07) & (y > h - 1.0)
        zs = np.sort(z[camino])
        d = float(zs[min(40, len(zs) - 1)]) if len(zs) > 40 else None
        alto = valido & (y < h - 0.07) & (y > h - 1.0)
        xa, za = x[alto], z[alto]
        libres = {}
        for g in RUMBOS_ESQUIVE:
            t = math.radians(g)
            a = -xa * math.sin(t) + za * math.cos(t)      # a lo largo del rumbo
            lat = xa * math.cos(t) + za * math.sin(t)     # de costado
            sa = np.sort(a[(np.abs(lat) < MEDIO_ANCHO) & (a > 0)])
            libres[g] = float(sa[min(40, len(sa) - 1)]) if len(sa) > 40 else 9.0
        # zona ciega: una pared a < 0.6 m no da lectura y parecería libre. En el centro, del
        # horizonte para arriba, normalmente falta el 20-40 %; con una pared pegada, > 85 %
        # (medido en los datasets de las pruebas 6, 7b, 8b y 8c).
        zona = (v < cy + 40) & (np.abs(u - cx) < 150)
        sin_lectura = float((z[zona] == 0).mean())
        pegado = sin_lectura > 0.85
        # distancia lateral a cada pared (puntos altos entre 0.5 y 2 m adelante, fuera del pasillo del robot)
        # (con algo al frente a < 2 m no vale: sus bordes parecen paredes; medido en la prueba 9)
        lado = alto & (z > 0.5) & (z < 1.5)
        xl, xr = -x[lado & (x < -0.23)], x[lado & (x > 0.23)]
        libre_frente = d is None or d > 2.0
        dl = float(np.percentile(xl, 5)) if libre_frente and len(xl) > 30 else None
        dr = float(np.percentile(xr, 5)) if libre_frente and len(xr) > 30 else None
        ahora = time.monotonic()
        cerca = pegado or (d is not None and d < PARAR_M)
        with self.lock:
            self.pegado = pegado
            self.lados = (dl, dr, ahora)
            self.obst, self.t_obst = d, ahora
            self.libres_g = libres
            self.ult_prof = (m, ahora)
            if cerca and self.t_cerca_ini is None:
                self.t_cerca_ini = ahora
            elif not cerca:
                self.t_cerca_ini = None
        if cerca and self.reflejo:
            self.reflejo(d if d is not None else 0.5)
            if d is not None and d < SEGUIR_M:
                self.t_cerca = ahora

    def _odom(self, m):
        c = m.pose.covariance[0]
        if c >= 9999 or not math.isfinite(c):
            return                       # odometría perdida
        p, q = m.pose.pose.position, m.pose.pose.orientation
        if p.x == 0 and p.y == 0 and q.w == 1 and self.odo is not None:
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.odo = (p.x, p.y, yaw, time.monotonic())
            self.odo_ok_t = time.monotonic()

    def camino(self):
        """(distancia al obstáculo o None, edad de la medida, ciego_cerca)."""
        with self.lock:
            ahora = time.monotonic()
            ciego = getattr(self, "pegado", False) or (self.obst is None and ahora - self.t_cerca < 3.0)
            return self.obst, ahora - self.t_obst, ciego

    def libres(self):
        with self.lock:
            return dict(self.libres_g)

    def pose(self):
        with self.lock:
            if self.odo and time.monotonic() - self.odo_ok_t < 1.0:
                return self.odo
            return None


class Piloto:
    def __init__(self, ojos, args):
        self.ojos, self.a = ojos, args
        self.ultima = None             # la orden que mandé ("FWD 30") o None si paré
        self.t_ultima = 0.0
        self.t0 = time.monotonic()
        self.fase = "inicio"
        self.yaw_ref = None            # yaw IMU cuando la odometría visual estaba en cero
        self.dist_est = 0.0            # distancia recorrida a la ida (sin odometría)
        self.v_est = 0.15              # m/s, se ajusta con la odometría visual
        self.tele = {}
        self.t_parar = 0.0
        self.pulso = GIRO_PULSO_S
        self.lat0 = 0.0                # la línea recta se corre aquí tras esquivar
        self.esquive = None            # (yaw del esquive, hasta cuándo)
        self.origen_vo = (0.0, 0.0)
        self.envio = threading.Lock()  # una orden a la vez (el reflejo frena desde otro hilo)
        self.t_reflejo = -1e9
        self.reaccion = None           # reacción en curso (detección → orden → ruedas quietas)
        self.reacciones = []
        self.resultado, self.motivo = None, None
        self.inicio_iso = time.strftime("%Y-%m-%dT%H:%M:%S")
        slug = "".join(c if c.isalnum() else "_" for c in args.nombre)[:30]
        self.dir = os.path.join(DIR_DATASET, time.strftime("%Y%m%d_%H%M%S_") + slug)
        os.makedirs(os.path.join(self.dir, "cuadros"), exist_ok=True)
        self.f_ev = open(os.path.join(self.dir, "eventos.jsonl"), "a")
        self.f_cu = open(os.path.join(self.dir, "cuadros.csv"), "w", newline="")
        self.w_cu = csv.writer(self.f_cu)
        self.w_cu.writerow(["idx", "t", "t_color", "t_prof", "desfase_ms", "fase", "orden", "yaw",
                            "frecIzq", "frecDer", "pwmIzq", "pwmDer", "obst_m", "vo_x", "vo_y",
                            "vo_yaw", "dist"])
        self.n_cuadros, self.fin_grabar = 0, False
        os.makedirs(DIR_METRICAS, exist_ok=True)
        self.ruta_csv = os.path.join(self.dir, "telemetria.csv")
        self.f = open(self.ruta_csv, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["t", "fase", "orden", "yaw", "yaw_obj", "err", "odoIzq", "odoDer",
                         "frecIzq", "frecDer", "pwmIzq", "pwmDer", "impIzq", "impDer",
                         "ultimo_ms", "p95_ms", "rssi", "enlace", "obst_m", "vo_x", "vo_y",
                         "dist", "nota"])

    # ---- motores ----
    def leer(self):
        d = get("/api/motores")
        tele = d.get("telemetria") or {}
        if "yawAct" not in tele or (d.get("enlace") or {}).get("estado") == "caido":
            # enlace con la ESP32 caído: frena (la ESP32 también frena sola) y espera que vuelva
            self.parar()
            self.evento("enlace_caido")
            print("enlace con la ESP32 caído: espero a que vuelva", flush=True)
            fin = time.monotonic() + ENLACE_ESPERA_S
            while True:
                if os.path.exists(ARCHIVO_PARAR):
                    raise Abortar("archivo ruta_parar")
                if time.monotonic() > fin:
                    raise Abortar(f"enlace con la ESP32 caído más de {ENLACE_ESPERA_S:.0f} s")
                time.sleep(0.3)
                try:
                    d = get("/api/motores")
                except Exception:
                    continue
                tele = d.get("telemetria") or {}
                if "yawAct" in tele and (d.get("enlace") or {}).get("estado") != "caido":
                    break
            print("enlace de vuelta, sigo", flush=True)
            self.evento("enlace_vuelve")
        self.tele = tele
        orden = d.get("orden", "")
        # ¿Alguien más mandó? (STOP de la consola / stop_now, o maneja a mano)
        mia = (self.ultima or "").split(" ")[0]
        if (self.ultima and time.monotonic() - self.t_ultima < 0.3 and orden.split(" ")[0] != mia
                and time.monotonic() - self.t_reflejo > 0.5):
            raise Abortar(f"una persona tomó el control (orden del puente: {orden})")
        if (self.ultima is None and orden not in ("STOP", "") and not orden.startswith("STOP")
                and time.monotonic() - self.t_parar > 0.8):   # recién frenado: el puente aún muestra lo anterior
            raise Abortar(f"una persona maneja (orden del puente: {orden})")
        if os.path.exists(ARCHIVO_PARAR):
            raise Abortar("archivo ruta_parar")
        if time.monotonic() - self.t0 > MAX_TOTAL_S:
            raise Abortar("se acabó el tiempo máximo")
        return d

    def mandar(self, direccion, vel=None, impulso=False):
        vel = min(100, vel or self.a.vel)
        if impulso:
            pass                          # impulso de emergencia: la velocidad tal cual (≤ 0.6 V)
        elif direccion in ("ROTL", "ROTR", "REV"):
            vel = min(vel, VEL_GIRO)
        elif direccion in ("LEFT", "RIGHT"):
            vel = min(vel, VEL_ARCO)      # corregir rumbo con margen: al tope no se puede
        espera = 0.25 - (time.monotonic() - self.t_parar)
        if espera > 0:                   # el puente ignora órdenes 0.2 s después de un STOP
            time.sleep(espera)
        adelante = direccion in ("FWD", "LEFT", "RIGHT")
        with self.envio:
            obst, _, ciego = self.ojos.camino()
            if adelante and (time.monotonic() - self.t_reflejo < 0.5 or ciego
                             or (obst is not None and obst < PARAR_M)):
                return False             # algo cerca: no avanza (lo atiende el ciclo)
            r = post("/api/manejar", {"dir": direccion, "vel": vel})
            if not r.get("ok"):
                self.ultima = None
                post("/api/parar", {})
                raise Abortar(f"orden rechazada: {r}")
            self.ultima, self.t_ultima = f"{direccion} {vel}", time.monotonic()
        return True

    def parar(self):
        with self.envio:
            self.t_parar = time.monotonic()   # antes del STOP: leer() no lo toma por una persona
            self.ultima = None
            for _ in range(3):
                try:
                    post("/api/parar", {})
                    break
                except Exception:
                    time.sleep(0.05)
            self.t_parar = time.monotonic()

    def al_ver_cerca(self, d):
        """Reflejo (hilo de ROS): algo a < PARAR_M y el robot va hacia adelante → STOP ya."""
        u = self.ultima
        if not u or not u.startswith(("FWD", "LEFT", "RIGHT")):
            return
        t_det = self.ojos.t_cerca_ini or time.monotonic()
        self.t_reflejo = time.monotonic()
        self.parar()
        self.reaccion = {"t_det": t_det, "t_orden": time.monotonic(), "obst_det": round(d, 3),
                         "orden": u, "por": "reflejo"}

    def evento(self, tipo, **datos):
        datos.update(t=round(time.monotonic() - self.t0, 3), tipo=tipo, fase=self.fase)
        self.f_ev.write(json.dumps(datos, ensure_ascii=False) + "\n")
        self.f_ev.flush()

    def grabar(self):
        """Hilo: guarda color + profundidad a --cuadros-hz con el estado del robot."""
        ult = None
        while not self.fin_grabar:
            time.sleep(max(0.0, 1.0 / self.a.cuadros_hz - (time.monotonic() - getattr(self, "_t_gr", 0))))
            self._t_gr = time.monotonic()
            with self.ojos.lock:
                c, pr = self.ojos.ult_color, self.ojos.ult_prof
            if not c or not pr or c[0] is ult:
                continue
            ult = c[0]
            try:
                mc, mp = c[0], pr[0]
                img = np.frombuffer(mc.data, np.uint8).reshape(mc.height, mc.width, 3)[:, :, ::-1]
                prof = np.frombuffer(mp.data, np.uint16).reshape(mp.height, mp.width)
                base = os.path.join(self.dir, "cuadros", f"{self.n_cuadros:06d}")
                cv2.imwrite(base + "_color.jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                cv2.imwrite(base + "_prof.png", prof, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                sc = mc.header.stamp.sec + mc.header.stamp.nanosec * 1e-9
                sp = mp.header.stamp.sec + mp.header.stamp.nanosec * 1e-9
                t, p = self.tele, self.ojos.pose()
                obst = self.ojos.camino()[0]
                self.w_cu.writerow([self.n_cuadros, f"{time.monotonic() - self.t0:.3f}", f"{sc:.3f}",
                                    f"{sp:.3f}", f"{abs(sc - sp) * 1000:.0f}", self.fase,
                                    self.ultima or "STOP", t.get("yawAct"), t.get("frecIzq"),
                                    t.get("frecDer"), t.get("pwmIzq"), t.get("pwmDer"),
                                    f"{obst:.3f}" if obst else "",
                                    f"{p[0]:.3f}" if p else "", f"{p[1]:.3f}" if p else "",
                                    f"{math.degrees(p[2]):.1f}" if p else "",
                                    f"{self.dist_actual():.2f}"])
                self.n_cuadros += 1
                if self.n_cuadros % 10 == 0:
                    self.f_cu.flush()
            except Exception as e:
                self.evento("error_grabar", error=repr(e))

    def registrar(self, d, yaw_obj, nota=""):
        t, e = self.tele, d.get("enlace") or {}
        obst, _, _ = self.ojos.camino()
        p = self.ojos.pose()
        yaw = t.get("yawAct")
        self.w.writerow([f"{time.monotonic() - self.t0:.2f}", self.fase, self.ultima or "STOP",
                         yaw, f"{yaw_obj:.1f}" if yaw_obj is not None else "",
                         f"{yaw - yaw_obj:.1f}" if yaw is not None and yaw_obj is not None else "",
                         t.get("odoIzq"), t.get("odoDer"), t.get("frecIzq"), t.get("frecDer"),
                         t.get("pwmIzq"), t.get("pwmDer"), t.get("impIzq"), t.get("impDer"),
                         e.get("ultimo_ms"), e.get("p95_ms"), e.get("rssi_dbm"), e.get("estado"),
                         f"{obst:.2f}" if obst else "", f"{p[0]:.2f}" if p else "",
                         f"{p[1]:.2f}" if p else "", f"{self.dist_actual():.2f}", nota])

    # ---- posición ----
    def dist_actual(self):
        p = self.ojos.pose()
        if p and self.yaw_ref is not None:
            th = math.radians(self.rumbo_ida - self.yaw_ref)
            x, y = p[0] - self.origen_vo[0], p[1] - self.origen_vo[1]
            return x * math.cos(th) + y * math.sin(th)
        return self.dist_est

    def esperar_libre(self, yaw_obj, max_s):
        """Pausa con algo en el camino. True si se despejó; False si pasó max_s."""
        self.parar()
        print(f"[{self.fase}] pausa: algo en el camino", flush=True)
        decir("Con permiso, voy a pasar.")
        t_ini, t_libre = time.monotonic(), None
        while time.monotonic() - t_ini < max_s:
            d = self.leer()
            self.registrar(d, yaw_obj, "pausa")
            r = self.reaccion
            odo = (self.tele.get("odoIzq"), self.tele.get("odoDer"))
            if r is not None and r.get("odo") != odo:          # el odómetro todavía cuenta
                r["odo"], r["t_odo"] = odo, time.monotonic()
            if r and time.monotonic() - r["t_odo"] > 0.3:      # 0.3 s sin pulsos: quieto desde t_odo
                ahora = r["t_odo"]
                rr = {"por": r["por"], "orden": r["orden"], "obst_det_m": r["obst_det"],
                      "det_a_orden_ms": round((r["t_orden"] - r["t_det"]) * 1000),
                      "orden_a_quieto_ms": round((ahora - r["t_orden"]) * 1000),
                      "total_ms": round((ahora - r["t_det"]) * 1000),
                      "obst_quieto_m": self.ojos.camino()[0]}
                self.reacciones.append(rr)
                self.evento("reaccion", **rr)
                print(f"[{self.fase}] reacción: {rr['total_ms']} ms ({rr['por']}), "
                      f"vio a {rr['obst_det_m']} m, quieto a {rr['obst_quieto_m']} m", flush=True)
                self.reaccion = None
            obst, edad, ciego = self.ojos.camino()
            libre = edad < 0.5 and not ciego and (obst is None or obst > SEGUIR_M)
            t_libre = (t_libre or time.monotonic()) if libre else None
            if t_libre and time.monotonic() - t_libre > LIBRE_S:
                print(f"[{self.fase}] despejado, sigo", flush=True)
                return True
            time.sleep(CICLO)
        return False

    def esquivar(self, yaw_obj):
        """Algo sigue en el camino: gira al rumbo libre más cercano al objetivo y deja un
        esquive en curso (avanzar ESQUIVE_M por ahí). False si no ve ningún rumbo libre."""
        for intento in range(3):
            self.leer()
            yaw = self.tele["yawAct"]
            rel = yaw_obj - yaw                  # + = el objetivo queda a la izquierda
            lib = self.ojos.libres()
            buenos = [g for g, m in lib.items() if m >= LIBRE_ESQUIVAR_M]
            if buenos:
                g = min(buenos, key=lambda g: abs(g - rel))
                print(f"[{self.fase}] esquivo: giro {g:+d}° (libre {lib[g]:.1f} m)", flush=True)
                self.girar_a(yaw + g)
                self.esquive = (yaw + g, time.monotonic() + min(8.0, ESQUIVE_M / max(0.08, self.v_est)))
                return True
            lado = 1 if rel >= 0 else -1         # nada libre al frente: mirar más hacia el objetivo
            print(f"[{self.fase}] nada libre al frente: giro {25 * lado:+d}° para mirar", flush=True)
            self.girar_a(yaw + 25 * lado)
            self.quieto(0.5, yaw_obj, "mirar")
        return False

    def quieto(self, seg, yaw_obj=None, nota="espera"):
        """Espera registrando la telemetría (sin huecos en el dataset)."""
        fin = time.monotonic() + seg
        while time.monotonic() < fin:
            self.registrar(self.leer(), yaw_obj, nota)
            time.sleep(min(CICLO, max(0.0, fin - time.monotonic())))

    def girar_en_k(self, yaw_obj):
        """Vuelta en K: arco hacia el lado del objetivo (1.3 s) y reversa corta (0.6 s), hasta ± 15°.
        Sirve donde el giro en el sitio no arranca (la rueda de afuera del arco sí tracciona)."""
        for _ in range(20):
            self.leer()
            err = self.tele["yawAct"] - yaw_obj
            if abs(err) < 15:
                break
            arco = "RIGHT" if err > 0 else "LEFT"
            t_fin, avanzo = time.monotonic() + 1.3, False
            while time.monotonic() < t_fin:
                d = self.leer()
                if abs(self.tele["yawAct"] - yaw_obj) < 15:
                    break
                avanzo = self.mandar(arco) or avanzo
                self.registrar(d, yaw_obj, "giro K arco")
                time.sleep(CICLO)
            self.parar()
            self.quieto(0.3, yaw_obj, "giro K")
            t_fin = time.monotonic() + (0.6 if avanzo else 1.0)   # sin espacio al frente: más reversa
            while time.monotonic() < t_fin:
                d = self.leer()
                self.mandar("REV")
                self.registrar(d, yaw_obj, "giro K reversa")
                time.sleep(CICLO)
            self.parar()
            self.quieto(0.3, yaw_obj, "giro K")
        self.leer()
        print(f"vuelta en K: quedó a {self.tele['yawAct'] - yaw_obj:+.1f}°", flush=True)
        return True

    def girar_a(self, yaw_obj):
        """Gira en el sitio hasta yaw_obj (± 6°) en pulsos: GIRO_PULSO_S girando y GIRO_QUIETO_S
        quieto, para que la odometría visual no se pierda (girando seguido se perdía)."""
        fin = time.monotonic() + 90
        trabado = movidas = 0
        while time.monotonic() < fin:
            d = self.leer()
            err = self.tele["yawAct"] - yaw_obj
            self.registrar(d, yaw_obj, "giro")
            if abs(err) < 6:
                return
            pulso = self.pulso if abs(err) > 20 else max(0.5, self.pulso * 0.6)
            if self.a.giro_continuo and abs(err) > 20:
                pulso = 30.0                 # seguido hasta acercarse (sale al llegar o si se traba)
            yaw_antes = self.tele["yawAct"]
            t_ini_p = y_ref = None
            y_ref, t_ref = yaw_antes, time.monotonic()
            t_fin = time.monotonic() + pulso
            while time.monotonic() < t_fin:
                dp = self.leer()
                if abs(self.tele["yawAct"] - yaw_obj) < (20 if pulso > 5 else 6):
                    break
                if abs(self.tele["yawAct"] - y_ref) >= 2:
                    y_ref, t_ref = self.tele["yawAct"], time.monotonic()
                elif pulso > 5 and time.monotonic() - t_ref > 1.2:
                    break                    # giro seguido que se trabó: lo atiende el destrabe
                self.mandar("ROTR" if err > 0 else "ROTL")
                self.registrar(dp, yaw_obj, "giro pulso")
                time.sleep(CICLO)
            self.parar()
            if abs(self.tele["yawAct"] - yaw_antes) < 2:      # no arrancó: pulso más largo
                if self.pulso >= GIRO_PULSO_MAX_S:
                    trabado += 1
                self.pulso = min(GIRO_PULSO_MAX_S, self.pulso + 0.2)
            else:
                trabado = 0
            if trabado >= 2:     # trabado (p. ej. sobre un umbral): no dejar los motores al tope
                trabado = 0
                movidas += 1
                if movidas > 2:
                    print("giro en el sitio trabado: sigo con vuelta en K (arcos + reversa)", flush=True)
                    self.evento("giro_en_k", yaw=self.tele["yawAct"], objetivo=yaw_obj)
                    return self.girar_en_k(yaw_obj)
                print("giro trabado: retrocedo un poco y vuelvo a intentar", flush=True)
                self.evento("giro_trabado", yaw=self.tele["yawAct"], objetivo=yaw_obj)
                self.quieto(0.3, yaw_obj, "destrabe")
                t_fin = time.monotonic() + 0.6
                while time.monotonic() < t_fin:
                    d = self.leer()
                    self.mandar("REV")
                    self.registrar(d, yaw_obj, "destrabe reversa")
                    time.sleep(CICLO)
                self.parar()
                self.pulso = GIRO_PULSO_S
            t_q = time.monotonic() + (0.15 if self.a.giro_continuo else GIRO_QUIETO_S)
            while time.monotonic() < t_q:
                self.registrar(self.leer(), yaw_obj, "giro quieto")
                time.sleep(CICLO)
        print(f"giro: quedó a {self.tele['yawAct'] - yaw_obj:+.1f}° del objetivo", flush=True)

    def tramo(self, vuelta):
        """Avanza con el rumbo fijo. A la ida hasta self.a.metros; a la vuelta hasta el origen."""
        t_ant = time.monotonic()
        self._odo_mov, self._t_odo_mov = None, t_ant
        d_ant, p_ant = None, None
        dist_o = 99.0
        while True:
            d = self.leer()
            yaw = self.tele["yawAct"]
            p = self.ojos.pose()
            ahora = time.monotonic()
            # distancia y velocidad
            if self.ultima and self.ultima.startswith(("FWD", "LEFT", "RIGHT")):
                self.dist_est += (-1 if vuelta else 1) * self.v_est * (ahora - t_ant)
            t_ant = ahora
            if p and p_ant and p[3] > p_ant[3] + 0.5:
                v = math.hypot(p[0] - p_ant[0], p[1] - p_ant[1]) / (p[3] - p_ant[3])
                if self.ultima and 0.03 < v < 0.6:
                    self.v_est = 0.8 * self.v_est + 0.2 * v
                p_ant = p
            elif p and not p_ant:
                p_ant = p
            if p and self.yaw_ref is not None:
                self.dist_est = self.dist_actual()
            # rumbo objetivo
            if not vuelta:
                yaw_obj = self.rumbo_ida
                if p and self.yaw_ref is not None:    # volver a la línea recta
                    th = math.radians(self.rumbo_ida - self.yaw_ref)
                    x, y = p[0] - self.origen_vo[0], p[1] - self.origen_vo[1]
                    lat = -x * math.sin(th) + y * math.cos(th)   # + = a la izquierda
                    if self.esquive is None:
                        yaw_obj -= max(-12, min(12, (lat - self.lat0) * 25))
                    elif ahora > self.esquive[1]:
                        self.lat0 = lat        # nueva línea, paralela, por donde quedó

                if self.dist_actual() >= self.a.metros:
                    self.parar()
                    print(f"llegué a {self.dist_actual():.1f} m", flush=True)
                    return "meta"
            else:
                if p and self.yaw_ref is not None:
                    th = math.radians(self.rumbo_ida - self.yaw_ref)
                    ox = self.origen_vo[0] - self.a.extra_vuelta * math.cos(th)
                    oy = self.origen_vo[1] - self.a.extra_vuelta * math.sin(th)
                    dx, dy = ox - p[0], oy - p[1]
                    dist_o = math.hypot(dx, dy)
                    yaw_obj = self.yaw_ref + math.degrees(math.atan2(dy, dx))
                    # mismo giro (sin saltar 360°)
                    while yaw_obj - yaw > 180:
                        yaw_obj -= 360
                    while yaw_obj - yaw < -180:
                        yaw_obj += 360
                    if dist_o < 0.4:
                        self.parar()
                        print(f"llegué al origen (a {dist_o:.2f} m)", flush=True)
                        return "origen"
                else:
                    yaw_obj = self.rumbo_vuelta
                    if self.dist_est <= 0.3 - self.a.extra_vuelta:
                        self.parar()
                        print("llegué al origen (estimado sin odometría visual)", flush=True)
                        return "origen"
            # centrarse entre las paredes: la más cercana empuja hacia el otro lado (+ = izquierda)
            if self.esquive is None:
                dl, dr, t_l = getattr(self.ojos, "lados", (None, None, 0))
                if ahora - t_l < 0.5:
                    if dl is not None and dr is not None and dl + dr < 2.5:
                        sesgo = 20 * (dl - dr)          # más cerca de la izquierda (dl chico) → negativo = derecha
                    elif dl is not None and dl < CENTRAR_M:
                        sesgo = -CENTRAR_MAX * (1 - dl / CENTRAR_M)
                    elif dr is not None and dr < CENTRAR_M:
                        sesgo = CENTRAR_MAX * (1 - dr / CENTRAR_M)
                    else:
                        sesgo = 0.0
                    yaw_obj += max(-CENTRAR_MAX, min(CENTRAR_MAX, sesgo))
            # esquive en curso: manda su rumbo hasta que se cumple el tiempo
            if self.esquive is not None:
                if ahora < self.esquive[1]:
                    yaw_obj = self.esquive[0]
                else:
                    self.esquive = None
                    print(f"[{self.fase}] esquive hecho, retomo el rumbo", flush=True)
            # obstáculos
            obst, edad, ciego = self.ojos.camino()
            if edad > 1.0:
                self.parar()
                print("sin profundidad: espero", flush=True)
                self.quieto(0.5, yaw_obj, "sin profundidad")
                continue
            if ciego or (obst is not None and obst < PARAR_M):
                self.registrar(d, yaw_obj, f"obstaculo {obst}")
                if not vuelta and self.a.meta_obstaculo:
                    persona = persona_al_frente()
                    if persona is not None:
                        self.parar()
                        self.evento("meta_persona", persona_m=persona, obst_m=obst, inmediata=True)
                        print(f"llegué a la meta: persona al frente a {persona} m, a {self.dist_actual():.1f} m",
                              flush=True)
                        return "meta"
                if self.reaccion is None and self.ultima:
                    self.reaccion = {"t_det": self.ojos.t_cerca_ini or ahora, "t_orden": time.monotonic(),
                                     "obst_det": obst, "orden": self.ultima, "por": "ciclo"}
                self.evento("obstaculo", obst_m=obst, ciego=ciego, dist=round(self.dist_actual(), 2))
                espera = ESPERA_PERSONA_S if persona_cerca() else ESPERA_QUIETO_S
                if self.esperar_libre(yaw_obj, espera):
                    continue
                if vuelta and p and self.yaw_ref is not None and dist_o < 1.2:
                    self.parar()
                    print(f"llegué al origen (a {dist_o:.2f} m, con algo al frente)", flush=True)
                    return "origen"
                persona = persona_al_frente() if not vuelta and self.a.meta_obstaculo else None
                if persona is not None:
                    self.evento("meta_persona", persona_m=persona, obst_m=obst)
                    print(f"llegué a la meta: persona al frente a {persona} m, a {self.dist_actual():.1f} m",
                          flush=True)
                    return "meta"
                if self.esquivar(yaw_obj):
                    continue
                if not self.esperar_libre(yaw_obj, MAX_BLOQUEO_VUELTA_S if vuelta else FIN_BLOQUEO_S):
                    if vuelta:
                        raise Abortar("camino de vuelta bloqueado")
                    print(f"camino bloqueado a {self.dist_actual():.1f} m: fin de la ida", flush=True)
                    return "bloqueado"
                continue
            # manejo
            err = yaw - yaw_obj
            if abs(err) > GIRO_EN_SITIO:
                cmd = "ROTR" if err > 0 else "ROTL"
            elif err > TOL_RUMBO:
                cmd = "RIGHT"
            elif err < -TOL_RUMBO:
                cmd = "LEFT"
            else:
                cmd = "FWD"
            lento = obst is not None and obst < LENTO_M
            self.mandar(cmd, min(self.a.vel, 35) if lento else None)
            self.registrar(d, yaw_obj)
            odo = (self.tele.get("odoIzq"), self.tele.get("odoDer"))
            if ahora - getattr(self, "_t_ult_mov", 0) > 0.5:
                # venía de una pausa, un esquive o un giro: los relojes de traba empiezan de cero
                self._imp_ref = None
                self._odo_mov, self._t_odo_mov = odo, ahora
            self._t_ult_mov = ahora
            # impulso de emergencia: una rueda 1 s sin avanzar (≥ 2 pulsos) → un toque a 0.5 V
            ref = getattr(self, "_imp_ref", None)
            if ref is None or ref[0] != cmd:
                self._imp_ref = ref = [cmd, list(odo), [ahora, ahora]]
            for i in (0, 1):
                if abs((odo[i] or 0) - (ref[1][i] or 0)) >= 2:
                    ref[1][i], ref[2][i] = odo[i], ahora
            if (cmd in ("FWD", "LEFT", "RIGHT") and ahora - min(ref[2]) > IMPULSO_TRAS_S
                    and ahora - getattr(self, "_t_impulso", 0) > 1.5):
                self._t_impulso = ahora
                rueda = "izquierda" if ref[2][0] < ref[2][1] else "derecha"
                print(f"impulso de emergencia ({rueda} trabada): {cmd} {VEL_IMPULSO} % por {IMPULSO_S} s",
                      flush=True)
                self.evento("impulso", rueda=rueda, orden=cmd, vel=VEL_IMPULSO, s=IMPULSO_S)
                t_f = time.monotonic() + IMPULSO_S
                while time.monotonic() < t_f:
                    if not self.mandar(cmd, VEL_IMPULSO, impulso=True):
                        break
                    self.registrar(self.leer(), yaw_obj, "impulso")
                    time.sleep(CICLO)
                ref[2] = [time.monotonic()] * 2
            ant = getattr(self, "_odo_mov", None) or odo
            # cada rueda por separado: una que tiembla no tapa a la otra que no gira
            if all(abs((o or 0) - (a or 0)) >= 3 for o, a in zip(odo, ant)):
                self._odo_mov, self._t_odo_mov = odo, ahora
            elif self._odo_mov is None:
                self._odo_mov = odo
            elif ahora - self._t_odo_mov > TRABADO_S:
                self.parar()
                self.evento("trabado", segundos=TRABADO_S, odo=odo)
                if not vuelta:
                    print(f"trabado a {self.dist_actual():.1f} m: termino la ida aquí y me devuelvo", flush=True)
                    return "trabado"
                raise Abortar(f"trabado: {TRABADO_S:.0f} s mandando moverse sin pulsos en los odómetros "
                              "(¿batería baja o motores calientes?)")
            if int(ahora * 10) % 20 == 0:
                print(f"[{self.fase}] {cmd} yaw {yaw:.0f} obj {yaw_obj:.0f} dist {self.dist_actual():.1f} m "
                      f"obst {obst if obst is None else round(obst, 2)} vo {'sí' if p else 'no'} "
                      f"Hall {self.tele.get('frecIzq')}/{self.tele.get('frecDer')}", flush=True)
            time.sleep(CICLO)

    def resumen(self):
        self.f.flush()
        filas = list(csv.DictReader(open(self.ruta_csv)))
        mov = [r for r in filas if r["orden"].startswith(("FWD", "LEFT", "RIGHT", "ROT"))]

        def n(r, k):
            try:
                return float(r[k])
            except (ValueError, TypeError):
                return None
        txt = [f"métricas: {self.ruta_csv}", f"ciclos {len(filas)}, moviendo {len(mov)}"]
        for lado in ("Izq", "Der"):
            con_pwm = [r for r in mov if (n(r, "pwm" + lado) or 0) > 0]
            sin_hall = [r for r in con_pwm if (n(r, "frec" + lado) or 0) == 0]
            frec = [n(r, "frec" + lado) for r in mov if r["orden"].startswith("FWD")]
            frec = [x for x in frec if x is not None]
            txt.append(f"rueda {lado}: PWM>0 sin pulsos Hall en {len(sin_hall)}/{len(con_pwm)} ciclos; "
                       f"frec media en FWD {np.mean(frec) if frec else 0:.1f} Hz")
        if filas:
            for k in ("impIzq", "impDer"):
                a, b = n(filas[0], k), n(filas[-1], k)
                if a is not None and b is not None:
                    txt.append(f"rescates {k[3:]}: {b - a:+.0f}")
        p95 = [n(r, "p95_ms") for r in filas if n(r, "p95_ms") is not None]
        if p95:
            txt.append(f"enlace p95 máx {max(p95):.0f} ms")
        return "\n".join(txt)

    def correr(self):
        d = self.leer()
        if not self.a.sin_mapeo:
            c = get("/api/consola")
            if not c.get("mapeando"):
                r = post("/api/mapeo", {"accion": "mapear", "tipo": "3d", "nombre": self.a.nombre})
                print("mapeo 3D pedido:", r, flush=True)
            print("espero la odometría visual…", flush=True)
            fin = time.monotonic() + 120
            while time.monotonic() < fin and self.ojos.pose() is None:
                self.leer()
                time.sleep(0.5)
            print("odometría visual:", "lista" if self.ojos.pose() else "no llegó (sigo con la IMU)",
                  flush=True)
        fin = time.monotonic() + 30
        while self.ojos.camino()[1] > 1.0 and time.monotonic() < fin:
            time.sleep(0.3)
        d = self.leer()
        yaw0 = self.tele["yawAct"]
        p = self.ojos.pose()
        # yaw de la IMU que corresponde al eje x de la odometría (yaw visual 0)
        self.yaw_ref = yaw0 - math.degrees(p[2]) if p else None
        self.rumbo_ida = self.a.rumbo if self.a.rumbo is not None else yaw0 + self.a.ajuste
        print(f"origen: yaw {yaw0:.1f}, rumbo de ida {self.rumbo_ida:.1f}, "
              f"VO {'(%.2f, %.2f)' % (p[0], p[1]) if p else 'no'}", flush=True)
        if p and self.yaw_ref is not None:
            self.origen_vo = (p[0], p[1])
        decir("Salgo. Voy derecho y vuelvo.")
        self.fase = "ida"
        if abs(self.rumbo_ida - yaw0) > 3:
            self.girar_a(self.rumbo_ida)
        self.evento("inicio", yaw0=yaw0, rumbo_ida=self.rumbo_ida, vo=bool(p))
        res = self.tramo(vuelta=False)
        llegue = self.dist_actual()
        self.evento("fin_ida", resultado=res, dist=round(llegue, 2))
        print(f"ida: {res}, {llegue:.1f} m", flush=True)
        if self.a.solo_ida:
            decir("Llegué.")
            return f"solo ida: {llegue:.1f} m ({res})"
        self.quieto(1.0, None, "fin ida")
        self.fase = "vuelta"
        self.rumbo_vuelta = self.rumbo_ida + 180
        decir("Doy la vuelta.")
        self.girar_a(self.rumbo_vuelta)
        res = self.tramo(vuelta=True)
        self.evento("fin_vuelta", resultado=res)
        self.girar_a(self.rumbo_ida)      # quedar mirando como empezó
        decir("Llegué al punto de partida.")
        return f"ida {llegue:.1f} m ({'meta' if llegue >= self.a.metros else 'hasta donde se pudo'}), vuelta: {res}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--metros", type=float, default=50)
    ap.add_argument("--vel", type=int, default=30)
    ap.add_argument("--rumbo", type=float, default=None,
                    help="yaw absoluto de la IMU para la ida (para seguir una ruta cortada)")
    ap.add_argument("--solo-ida", action="store_true", help="sin vuelta: termina al llegar")
    ap.add_argument("--meta-obstaculo", action="store_true",
                    help="a la ida, una persona quieta al frente (detector) es la meta; lo demás se esquiva")
    ap.add_argument("--extra-vuelta", type=float, default=0.0,
                    help="m que el origen real queda detrás del punto de partida (ruta cortada)")
    ap.add_argument("--ajuste", type=float, default=0.0,
                    help="grados a sumar al rumbo inicial (+ = izquierda)")
    ap.add_argument("--sin-mapeo", action="store_true")
    ap.add_argument("--nombre", default="ruta_claude")
    ap.add_argument("--volver-de", default=None,
                    help="carpeta de un dataset de ida: vuelve a su origen (rumbo + 180°, la misma distancia)")
    ap.add_argument("--giro-continuo", action="store_true", help="gira seguido, sin pausas entre pulsos")
    ap.add_argument("--ciclo", type=float, default=0.1, help="s entre órdenes (0.05–0.1)")
    ap.add_argument("--cuadros-hz", type=float, default=3.0, help="cuadros por segundo al dataset")
    ap.add_argument("--sin-reflejo", action="store_true")
    a = ap.parse_args()
    a.vel = max(15, min(100, a.vel))   # 100 % = PWM 744 (0.6 V), el tope del firmware
    if a.vel > 35:                      # más rápido frena más largo: se para antes
        extra = 0.6 * (a.vel - 35) / 65
        globals().update(PARAR_M=round(1.0 + extra, 2), SEGUIR_M=round(1.3 + extra, 2),
                         LIBRE_ESQUIVAR_M=round(1.6 + extra, 2))
        print(f"vel {a.vel} %: para a {PARAR_M} m, sigue con {SEGUIR_M} m libres", flush=True)
    a.ciclo = max(0.05, min(0.1, a.ciclo))
    if a.volver_de:
        carpeta = a.volver_de if os.path.isabs(a.volver_de) else os.path.join(DIR_DATASET, a.volver_de)
        ev = [json.loads(x) for x in open(os.path.join(carpeta, "eventos.jsonl"))]
        ini = next(e for e in ev if e["tipo"] == "inicio")
        fin = next(e for e in ev if e["tipo"] == "fin_ida")
        a.rumbo = ini["rumbo_ida"] + 180
        a.metros = fin["dist"]
        a.solo_ida = True
        print(f"vuelvo al origen de {os.path.basename(carpeta)}: rumbo {a.rumbo:.1f}, {a.metros:.2f} m",
              flush=True)
    globals()["CICLO"] = a.ciclo
    if os.path.exists(ARCHIVO_PARAR):
        os.remove(ARCHIVO_PARAR)

    rclpy.init()
    ojos = Ojos()
    ejecutor = rclpy.executors.SingleThreadedExecutor()
    ejecutor.add_node(ojos)
    hilo = threading.Thread(target=ejecutor.spin, daemon=True)
    hilo.start()
    piloto = Piloto(ojos, a)
    if not a.sin_reflejo:
        ojos.reflejo = piloto.al_ver_cerca
    grabador = threading.Thread(target=piloto.grabar, daemon=True)
    grabador.start()

    def senal(signum, _):
        raise Abortar(f"señal {signum}")
    signal.signal(signal.SIGTERM, senal)
    signal.signal(signal.SIGINT, senal)
    try:
        piloto.resultado = piloto.correr()
        print("RESULTADO:", piloto.resultado, flush=True)
    except Abortar as e:
        piloto.motivo = f"abortado: {e}"
        print("ABORTADO:", e, flush=True)
    except Exception as e:
        piloto.motivo = f"error: {e!r}"
        print("ERROR:", repr(e), flush=True)
    finally:
        ojos.reflejo = None
        piloto.parar()
        try:
            piloto.parar()
        except Exception:
            pass
        if not a.sin_mapeo:
            try:
                print("termino el mapeo (se guarda):", post("/api/mapeo", {"accion": "terminar"}),
                      flush=True)
            except Exception as e:
                print("no pude terminar el mapeo:", e, flush=True)
        try:
            print(piloto.resumen(), flush=True)
        except Exception as e:
            print("sin resumen:", e, flush=True)
        piloto.fin_grabar = True
        grabador.join(timeout=3)
        piloto.f.close()
        try:
            cerrar_dataset(piloto, ojos)
        except Exception as e:
            print("no pude cerrar el dataset:", repr(e), flush=True)
        ejecutor.shutdown()
        hilo.join(timeout=2)
        ojos.destroy_node()
        rclpy.try_shutdown()


def cerrar_dataset(piloto, ojos):
    """Manifiesto con parámetros, calibración y calidad; copia de la telemetría a esp32/metricas;
    fila en el índice de corridas."""
    piloto.f_cu.close()
    piloto.f_ev.close()

    def num(x):
        try:
            return float(x)
        except (TypeError, ValueError):
            return None
    tel = list(csv.DictReader(open(piloto.ruta_csv)))
    cua = list(csv.DictReader(open(os.path.join(piloto.dir, "cuadros.csv"))))
    ts = [num(r["t"]) for r in tel if num(r["t"]) is not None]
    gaps = np.diff(ts) if len(ts) > 1 else np.array([0.0])
    mov = [r for r in tel if r["orden"].startswith(("FWD", "LEFT", "RIGHT", "ROT"))]
    vo = sum(1 for r in mov if r["vo_x"]) / len(mov) if mov else 1.0
    desf = [num(r["desfase_ms"]) for r in cua if num(r["desfase_ms"]) is not None]
    reac = piloto.reacciones
    calidad = {
        "duracion_s": round(ts[-1] - ts[0], 1) if len(ts) > 1 else 0,
        "filas_telemetria": len(tel),
        "ciclo_pedido_s": piloto.a.ciclo,
        "ciclo_real_mediana_s": round(float(np.median(gaps)), 3),
        "hueco_max_s": round(float(gaps.max()), 3),
        "cuadros": len(cua),
        "cuadros_hz_real": round(len(cua) / max(1e-3, ts[-1] - ts[0]), 2) if len(ts) > 1 else 0,
        "desfase_color_prof_p95_ms": round(float(np.percentile(desf, 95)), 1) if desf else None,
        "odometria_visual_pct_moviendo": round(100 * vo, 1),
        "reacciones": len(reac),
        "reaccion_total_ms_media": round(float(np.mean([r["total_ms"] for r in reac])), 0) if reac else None,
        "reaccion_total_ms_max": max((r["total_ms"] for r in reac), default=None),
        "det_a_orden_ms_media": round(float(np.mean([r["det_a_orden_ms"] for r in reac])), 0) if reac else None,
    }
    problemas = []
    if calidad["hueco_max_s"] > 0.5:
        problemas.append(f"hueco de {calidad['hueco_max_s']} s en la telemetría")
    if calidad["cuadros"] == 0:
        problemas.append("sin cuadros de cámara")
    if desf and calidad["desfase_color_prof_p95_ms"] > 100:
        problemas.append("color y profundidad desfasados (p95 > 100 ms)")
    avisos = []
    if calidad["odometria_visual_pct_moviendo"] < 70:
        avisos.append("odometría visual perdida en más del 30 % del recorrido (posición estimada)")
    if piloto.motivo:
        problemas.append(piloto.motivo)
    calidad["confiable"] = not problemas
    calidad["problemas"] = problemas
    calidad["avisos"] = avisos
    codigo = open(os.path.abspath(__file__), "rb").read()
    man = {
        "nombre": piloto.a.nombre, "inicio": piloto.inicio_iso, "fin": time.strftime("%Y-%m-%dT%H:%M:%S"),
        "resultado": piloto.resultado, "motivo": piloto.motivo,
        "parametros": vars(piloto.a),
        "script": {"archivo": "navegacion/ruta_recta.py", "sha256": hashlib.sha256(codigo).hexdigest()[:16]},
        "constantes": {"PARAR_M": PARAR_M, "SEGUIR_M": SEGUIR_M, "MEDIO_ANCHO": MEDIO_ANCHO,
                       "TOL_RUMBO": TOL_RUMBO, "GIRO_EN_SITIO": GIRO_EN_SITIO},
        "camara": {"k": ojos.k, "altura_piso_m": ojos.h_piso, "prof_unidad": "mm (uint16)",
                   "color": "rgb8 guardado como JPG (BGR)"},
        "robot": {"ancho_m": 0.46, "largo_m": 0.34},
        "reacciones": piloto.reacciones,
        "calidad": calidad,
        "archivos": {"telemetria": "telemetria.csv (cada ciclo de control)",
                     "cuadros": "cuadros.csv + cuadros/NNNNNN_color.jpg y _prof.png",
                     "eventos": "eventos.jsonl"},
    }
    with open(os.path.join(piloto.dir, "manifiesto.json"), "w") as f:
        json.dump(man, f, ensure_ascii=False, indent=1, default=str)
    os.makedirs(DIR_METRICAS, exist_ok=True)
    shutil.copy(piloto.ruta_csv, os.path.join(DIR_METRICAS, "ruta_" + os.path.basename(piloto.dir) + ".csv"))
    indice = os.path.join(DIR_DATASET, "indice.csv")
    nuevo = not os.path.exists(indice)
    with open(indice, "a", newline="") as f:
        w = csv.writer(f)
        if nuevo:
            w.writerow(["carpeta", "inicio", "nombre", "vel", "ciclo_s", "resultado", "confiable",
                        "duracion_s", "cuadros", "vo_pct", "reacciones", "reaccion_ms_media",
                        "reaccion_ms_max", "problemas"])
        w.writerow([os.path.basename(piloto.dir), piloto.inicio_iso, piloto.a.nombre, piloto.a.vel,
                    piloto.a.ciclo, piloto.resultado or piloto.motivo, calidad["confiable"],
                    calidad["duracion_s"], calidad["cuadros"], calidad["odometria_visual_pct_moviendo"],
                    calidad["reacciones"], calidad["reaccion_total_ms_media"],
                    calidad["reaccion_total_ms_max"], "; ".join(problemas + avisos)])
    print(f"dataset: {piloto.dir}  confiable={calidad['confiable']}  "
          f"cuadros={calidad['cuadros']}  reacción media={calidad['reaccion_total_ms_media']} ms  "
          f"problemas={problemas}", flush=True)


if __name__ == "__main__":
    sys.exit(main())
