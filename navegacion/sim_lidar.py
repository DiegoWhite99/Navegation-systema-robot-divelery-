#!/usr/bin/env python3
"""LIDAR simulado (como el YDLIDAR X2) sobre un robot simulado: prueba el mapeo 2D y el agente
sin el robot. Publica /scan (frame `laser`) y la pose verdadera en /sim/pose_real (frame `mundo`).
NO publica odometría: la calcula el mapeo 2D (icp_odometry) igual que con el robot real.

  # mundo: casa (10 x 8 m), pasillo, o un mapa guardado (.yaml de map_saver)
  export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # nunca el dominio del robot
  python3 sim_lidar.py --mundo casa --ruta auto --salir          # recorre la casa y termina
  python3 sim_lidar.py --mundo casa --motor /dev/shm/.../motor.json   # lo mueve la ESP32 simulada
y en otra terminal el mapeo 2D sin el driver:
  ros2 launch slam_toolbox_bringup bringup_launch.py lidar:=false

--registro ARCHIVO guarda cada 0.5 s la pose verdadera y la que estiman odom y el mapa (TF), para
medir el error (lo usa probar_mapeo2d.py). Con --salir termina al acabar la ruta.
"""
import argparse
import json
import math
import os
import signal
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mundo import Mundo, Robot  # noqa: E402

# Recorrido de prueba por la casa: sala, puerta, pasillo, los dos cuartos y de vuelta a la sala
# (cierra el lazo para que slam_toolbox lo detecte).
RUTA_CASA = [(2.0, 2.0), (3.6, 2.2), (3.6, 3.5), (3.6, 4.6),                  # sala -> pasillo
             (1.4, 4.6), (1.4, 6.0), (3.0, 6.4), (4.2, 7.2), (3.0, 6.4), (1.4, 6.0),  # cuarto 1
             (1.4, 4.6), (4.5, 4.5), (5.7, 4.5), (5.8, 6.1), (8.8, 6.1), (8.8, 4.6),  # cuarto 2
             (8.8, 6.1), (5.8, 6.1), (5.7, 4.5), (4.5, 4.5), (3.6, 4.6), (3.6, 3.4),  # de vuelta
             (6.4, 3.2), (8.0, 3.2), (6.4, 1.0), (3.6, 0.6), (3.4, 2.0), (2.0, 2.0)]  # sala (lazo)
RUTA_PASILLO = [(0.6, 0.7), (11.2, 0.7), (0.6, 0.7)]


def pose_msg(stamp, frame, x, y, th):
    m = PoseStamped()
    m.header.stamp = stamp
    m.header.frame_id = frame
    m.pose.position.x, m.pose.position.y = float(x), float(y)
    m.pose.orientation.z, m.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
    return m


def yaw_de(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SimLidar(Node):
    def __init__(self, a, mundo, ruta):
        super().__init__("sim_lidar")
        self.a, self.mundo, self.ruta = a, mundo, list(ruta or [])
        x0, y0 = (a.x0, a.y0) if a.x0 is not None else (self.ruta[0] if self.ruta else (1.0, 1.0))
        self.robot = Robot(x0, y0, math.radians(a.th0), a.entre_ruedas, a.mps)
        self.angulos = np.linspace(-math.pi, math.pi, a.rayos, endpoint=False)
        self.azar = np.random.default_rng(a.semilla)
        self.t0 = time.monotonic()
        self.t_fis = self.t0
        self.choques = 0
        self.chocando = False
        self.terminado = False
        self.idx = 1 if self.ruta else 0
        self.registro = []
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)   # como el driver
        self.pub_scan = self.create_publisher(LaserScan, "/scan", qos)
        self.pub_pose = self.create_publisher(PoseStamped, "/sim/pose_real", 10)
        self.create_timer(0.02, self.fisica)
        self.create_timer(1.0 / a.hz, self.escanear)
        if self.ruta:
            self.create_timer(0.1, self.conducir)
        if a.registro:
            from tf2_ros import Buffer, TransformListener
            self.tf = Buffer()
            self.tf_oyente = TransformListener(self.tf, self)
            self.create_timer(0.5, self.anotar)
        self.get_logger().info(f"mundo {a.mundo}: {mundo.ancho * mundo.res:.1f} x {mundo.alto * mundo.res:.1f} m · "
                               f"robot en ({x0:.2f}, {y0:.2f}) · {len(self.ruta)} puntos de ruta")

    def t_sim(self):
        return time.monotonic() - self.t0

    # -------------------------------------------------------------- mundo
    def fisica(self):
        ahora = time.monotonic()
        dt, self.t_fis = min(ahora - self.t_fis, 0.1), ahora
        if self.a.motor:
            self._leer_motor()
        r = self.robot
        antes = (r.x, r.y, r.th)
        r.avanzar(dt)
        if self.mundo.choca(r.x, r.y, r.th, self.a.largo, self.a.ancho, self.t_sim()):
            r.x, r.y, r.th = antes
            if not self.chocando:
                self.choques += 1
                self.get_logger().warning(f"CHOQUE {self.choques} en ({r.x:.2f}, {r.y:.2f}) con {r.orden}")
            self.chocando = True
        else:
            self.chocando = False

    def _leer_motor(self):
        try:
            with open(self.a.motor, encoding="utf-8") as f:
                d = json.load(f)
            self.robot.mandar(str(d.get("modo", "STOP")), d.get("vel", 0))
        except (OSError, ValueError):
            pass

    def escanear(self):
        r = self.robot
        d = self.mundo.rayos(r.x, r.y, r.th, self.angulos, rmax=self.a.rmax, t=self.t_sim())
        d = d + self.azar.normal(0, 1, d.shape) * (self.a.ruido + 0.01 * np.nan_to_num(d, posinf=0))
        d[self.azar.random(d.shape) < self.a.perdidos] = np.inf
        d = np.where(np.isfinite(d) & (d >= 0.1), d, 0.0)        # el X2 da 0 cuando no mide
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "laser"
        msg.angle_min, msg.angle_max = -math.pi, math.pi - 2 * math.pi / self.a.rayos
        msg.angle_increment = 2 * math.pi / self.a.rayos
        msg.scan_time = 1.0 / self.a.hz
        msg.time_increment = msg.scan_time / self.a.rayos
        msg.range_min, msg.range_max = 0.1, float(self.a.rmax)
        msg.ranges = d.astype(np.float32).tolist()
        self.pub_scan.publish(msg)
        self.pub_pose.publish(pose_msg(msg.header.stamp, "mundo", r.x, r.y, r.th))

    # -------------------------------------------------------------- ruta de prueba
    def conducir(self):
        r = self.robot
        if self.idx >= len(self.ruta):
            if not self.terminado:
                r.mandar("STOP", 0)
                self.terminado = True
                self.t_fin = time.monotonic()
                self.get_logger().info(f"RUTA_TERMINADA recorrido={r.recorrido:.1f} m choques={self.choques}")
            elif self.a.salir and time.monotonic() - self.t_fin > 3.0:
                raise SystemExit
            return
        gx, gy = self.ruta[self.idx]
        dist = math.hypot(gx - r.x, gy - r.y)
        if dist < 0.2:
            self.idx += 1
            return
        err = math.atan2(math.sin(math.atan2(gy - r.y, gx - r.x) - r.th),
                         math.cos(math.atan2(gy - r.y, gx - r.x) - r.th))
        if abs(err) > math.radians(12 if self.a.giro_sitio else 20):
            if self.a.giro_sitio:
                r.mandar("ROTL" if err > 0 else "ROTR", self.a.vel)
            else:
                r.mandar("LEFT" if err > 0 else "RIGHT", self.a.vel)
        else:
            r.mandar("FWD", self.a.vel)

    # -------------------------------------------------------------- registro para medir el error
    def anotar(self):
        r = self.robot
        fila = {"t": round(self.t_sim(), 2), "real": [r.x, r.y, r.th]}
        for nombre, padre in (("odom", "odom"), ("mapa", "map")):
            try:
                tr = self.tf.lookup_transform(padre, "base_footprint", rclpy.time.Time())
                q = tr.transform.rotation
                fila[nombre] = [tr.transform.translation.x, tr.transform.translation.y, yaw_de(q)]
            except Exception:  # noqa: BLE001  (aún no hay TF)
                pass
        self.registro.append(fila)

    def guardar_registro(self):
        if not self.a.registro:
            return
        datos = {"registro": self.registro, "choques": self.choques, "recorrido_m": self.robot.recorrido,
                 "mundo": self.a.mundo, "terminado": self.terminado}
        with open(self.a.registro + ".tmp", "w", encoding="utf-8") as f:
            json.dump(datos, f)
        os.replace(self.a.registro + ".tmp", self.a.registro)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--mundo", default="casa", help="casa | pasillo | ruta a un .yaml de map_saver")
    p.add_argument("--ruta", default="", help='"auto" o "x,y;x,y;..." (sin ruta: quieto o --motor)')
    p.add_argument("--motor", default="", help="JSON con {modo, vel} que escribe la ESP32 simulada")
    p.add_argument("--x0", type=float, default=None)
    p.add_argument("--y0", type=float, default=None)
    p.add_argument("--th0", type=float, default=0.0, help="grados")
    p.add_argument("--hz", type=float, default=7.0, help="vueltas por segundo (X2: ~7)")
    p.add_argument("--rayos", type=int, default=300, help="puntos por vuelta (X2: ~300 a 7 Hz)")
    p.add_argument("--rmax", type=float, default=8.0, help="alcance (X2: 8 m)")
    p.add_argument("--ruido", type=float, default=0.01, help="ruido base en m (+1 %% de la distancia)")
    p.add_argument("--perdidos", type=float, default=0.03, help="fracción de puntos sin medida")
    p.add_argument("--vel", type=int, default=25, help="%% de velocidad en la ruta")
    p.add_argument("--mps", type=float, default=0.008, help="m/s por cada %% (sin medir aún)")
    p.add_argument("--entre-ruedas", type=float, default=0.40)
    p.add_argument("--largo", type=float, default=0.55)
    p.add_argument("--ancho", type=float, default=0.50)
    p.add_argument("--giro-sitio", action="store_true", help="girar en el sitio (firmware v2)")
    p.add_argument("--registro", default="")
    p.add_argument("--salir", action="store_true")
    p.add_argument("--semilla", type=int, default=1)
    a = p.parse_args()

    # El robot usa el dominio ROS por defecto (0). Un /scan simulado ahí lo leerían el mapeo y el
    # agente del robot de verdad como si fuera el LIDAR: el simulador se niega.
    if os.environ.get("ROS_DOMAIN_ID", "0").strip() in ("", "0"):
        sys.exit("sim_lidar: usa otro dominio ROS para no mezclarte con el robot, por ejemplo:\n"
                 "  ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 sim_lidar.py ...\n"
                 "(y el mismo ROS_DOMAIN_ID en las otras terminales de la prueba)")

    if a.mundo == "casa":
        mundo, ruta = Mundo.casa(), RUTA_CASA
    elif a.mundo == "pasillo":
        mundo, ruta = Mundo.pasillo(), RUTA_PASILLO
    else:
        mundo, ruta = Mundo.desde_yaml(a.mundo), []
    if a.ruta == "auto":
        a.ruta_puntos = ruta
    elif a.ruta:
        a.ruta_puntos = [tuple(float(v) for v in par.split(",")) for par in a.ruta.split(";")]
    else:
        a.ruta_puntos = []

    rclpy.init()
    nodo = SimLidar(a, mundo, a.ruta_puntos)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(SystemExit))
    try:
        rclpy.spin(nodo)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        nodo.guardar_registro()
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
