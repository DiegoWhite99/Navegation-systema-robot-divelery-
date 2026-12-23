#!/usr/bin/env python3
"""Odometría de las ruedas + IMU para RTAB-Map: publica la TF odom → camera_link y /odom.

Antes el mapa dependía de la odometría visual: frente a una pared lisa o al girar se perdía y el mapa quedaba de un
metro (2026-12-23, «salon robotica»). El rumbo sale de la IMU (yawAct) y la distancia de la rueda IZQUIERDA, porque el
Hall derecho cuenta de menos (medido en 19 tramos: izquierda 188 pulsos/m muy pareja; derecha 62):
    avance del centro = avance de la izquierda + giro · (distancia entre ruedas / 2)
El marco es el de la cámara (camera_link), el mismo de los mapas ya guardados. robot.conf: PULSOS_M_IZQ, CAMARA_X."""
import json
import math
import os
import time
import urllib.request

URL = os.environ.get("MOTORES_URL", "http://127.0.0.1:6395")
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")


def conf_num(clave, defecto):
    try:
        with open(CONF, encoding="utf-8") as f:
            for l in f:
                if l.strip().startswith(clave + "="):
                    return float(l.split("=", 1)[1].strip().strip("\"'"))
    except (OSError, ValueError):
        pass
    return defecto


class Ruedas:
    """Telemetría de la placa → pose del centro del robot (m, grados)."""

    def __init__(self):
        self.pulsos = max(1.0, conf_num("PULSOS_M_IZQ", 188.0))
        self.medio = conf_num("ROBOT_ENTRE_RUEDAS", 0.40) / 2
        self.x = self.y = self.yaw = 0.0
        self.ant = None

    def paso(self, tele):
        """Avance (m) desde la última lectura, o None si la telemetría no sirve."""
        y, o = tele.get("yawAct"), tele.get("odoIzq")
        if tele.get("imuOk") is False or not isinstance(y, (int, float)) or not isinstance(o, (int, float)):
            return None
        if self.ant is None:
            self.ant = (y, o)
            return 0.0
        dy, do = y - self.ant[0], o - self.ant[1]
        self.ant = (y, o)
        if abs(do) > 150 or abs(dy) > 120:           # se reinició la placa o pusieron la IMU en cero
            return 0.0
        av = do / self.pulsos + math.radians(dy) * self.medio if do or abs(dy) > 0.3 else 0.0
        if not do:                                   # la izquierda quieta: pivote o giro a mano, sin avance falso
            av = 0.0 if abs(dy) < 1 else av
        m = math.radians(self.yaw + dy / 2)
        self.x += av * math.cos(m)
        self.y += av * math.sin(m)
        self.yaw += dy
        return av


def main():
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import TransformBroadcaster
    rclpy.init()
    n = Node("odometria_ruedas")
    tf, pub, r = TransformBroadcaster(n), n.create_publisher(Odometry, "/odom", 10), Ruedas()
    cam_x = conf_num("CAMARA_X", 0.17)
    ult = {"t": 0.0, "sello": 0, "aviso": 0.0}
    n.get_logger().info(f"Odometría de ruedas + IMU: {r.pulsos:.0f} pulsos/m")

    def ciclo():
        try:
            with urllib.request.urlopen(URL + "/api/motores", timeout=0.4) as f:
                m = json.loads(f.read())
        except (OSError, ValueError):
            m = {}
        edad = m.get("telemetria_edad_s")
        ok = m.get("conectada") and r.paso(m.get("telemetria") or {}) is not None
        if not ok:
            if time.monotonic() - ult["aviso"] > 10:
                ult["aviso"] = time.monotonic()
                n.get_logger().warning("Sin ruedas o sin IMU: no publico la odometría")
            return
        sello = n.get_clock().now().nanoseconds - int(min(max(edad or 0.0, 0.0), 0.5) * 1e9)
        if sello <= ult["sello"]:
            return
        ult["sello"] = sello
        a = math.radians(r.yaw)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = Time(nanoseconds=sello).to_msg(), "odom", "camera_link"
        t.transform.translation.x = r.x + cam_x * (math.cos(a)) - cam_x
        t.transform.translation.y = r.y + cam_x * math.sin(a)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
        tf.sendTransform(t)
        o = Odometry()
        o.header, o.child_frame_id = t.header, "camera_link"
        o.pose.pose.position.x, o.pose.pose.position.y = t.transform.translation.x, t.transform.translation.y
        o.pose.pose.orientation = t.transform.rotation
        c = [0.0] * 36
        c[0] = c[7] = 0.002
        c[14] = c[21] = c[28] = 1e-4
        c[35] = 0.002
        o.pose.covariance = c
        pub.publish(o)
    n.create_timer(0.05, ciclo)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
