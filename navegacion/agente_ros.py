#!/usr/bin/env python3
"""El agente (agente.py) en el robot: lee el LIDAR (/scan) y maneja los motores por la API de
robot_web.py, igual que la página web: reenvía POST /api/manejar cada 100 ms mientras dure la
orden y POST /api/parar al frenar o al salir, con "origen": "agente". Lo lanza y lo detiene el
servicio de mapeo (robot_mapeo.py) cuando la web pide EXPLORAR; robot_web.py solo le obedece con
ese permiso, así que a mano no mueve nada (para probarlo: navegacion/probar_explorar.py, con
simuladores y una web de prueba).

Seguridad (además de las capas de siempre: hombre muerto del puente y watchdog de la ESP32):
  * solo arranca si la placa sabe girar en el sitio ("gira_en_sitio": firmware v2);
  * sin escaneo nuevo en 0.6 s, enlace caído o la API sin responder -> STOP;
  * permiso: cualquier orden de una persona (STOP, manejo, DETENER) se lo quita en robot_web.py;
    al saberlo (respuesta a una orden o /api/motores cada 0.5 s) frena y sale;
  * supervisión: la página que lo encendió toca LATIDO cada 0.5 s; sin latido 2 s -> STOP y sale
    (robot_web.py también le quita el permiso);
  * si al girar el LIDAR lo ve girar al otro lado (ROTL/ROTR al revés) -> STOP y sale;
  * al salir (SIGTERM, Ctrl+C o error) manda STOP.
Exploración por fronteras (fronteras.py): con el /map de slam_toolbox y la pose de la TF
(map -> base_footprint) escoge cada 2 s la zona sin explorar más conveniente y le pasa al agente el
rumbo hacia ella; sin mapa o sin TF, el agente explora solo con lo que ve. Cuando ya no quedan
fronteras se detiene y avisa que el mapa está completo (--sin-fronteras lo desactiva). La TF del
bringup pone el LIDAR en base_footprint: el centro del robot sale de LIDAR_X y LIDAR_GIRO_GRADOS.
El retardo que usa el agente para saber cuánto sigue girando el robot hasta que obedece una orden
es AGENTE_RETARDO_S (0.2 s por defecto: red local + firmware + inercia) más la mitad del p95 de la
ida y vuelta con la ESP32 que mide el puente.
Escribe su estado en /dev/shm/panel_slam/agente.json (lo muestra la web).
"""
import argparse
import http.client
import json
import math
import os
import signal
import sys
import threading
import time
from urllib.parse import urlparse

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from agente import Agente, Config  # noqa: E402
from fronteras import Cierre, Planificador, objetivo_relativo  # noqa: E402

DIR = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
ESTADO = os.path.join(DIR, "agente.json")
LATIDO = os.path.join(DIR, "agente_latido")
CONF = os.path.expanduser("~/.config/robot_delivery/robot.conf")
SIN_LATIDO_S = 2.0
VEL_MAX = 40                 # % tope del agente, diga lo que diga la configuración
PLAN_CADA_S = 2.0            # s entre planes de fronteras
PLAN_VIEJO_S = 6.0           # un plan más viejo que esto ya no guía al agente
FIN_PLANES = 3               # planes seguidos sin fronteras para dar el mapa por completo
FIN_PLANES_NADA = 15         # ...o con solo fronteras que no alcanza (~30 s: al andar se abre un paso)
FIN_MIN_S = 30.0             # ...y solo después de explorar al menos esto
FIN_MIN_M2 = 4.0             # ...con al menos esto de piso mapeado

# robot.conf (formato shell) -> Config. Medidas del robot y distancias en metros.
CLAVES = {"AGENTE_VEL": ("vel", int), "AGENTE_VEL_MIN": ("vel_min", int), "AGENTE_VEL_GIRO": ("vel_giro", int),
          "ROBOT_ANCHO": ("ancho", float), "ROBOT_LARGO": ("largo", float),
          "ROBOT_ENTRE_RUEDAS": ("entre_ruedas", float),
          "LIDAR_X": ("x_lidar", float), "LIDAR_GIRO_GRADOS": ("lidar_giro", float),
          "AGENTE_MARGEN": ("margen", float), "AGENTE_MARGEN_DURO": ("margen_duro", float),
          "AGENTE_D_PARAR": ("d_parar", float),
          "AGENTE_D_LENTO": ("d_lento", float), "AGENTE_D_LIBRE": ("d_libre", float),
          "AGENTE_ESPERA_S": ("t_espera", float), "AGENTE_RETARDO_S": ("retardo", float)}


def leer_conf():
    datos = {}
    try:
        with open(CONF, encoding="utf-8") as f:
            for linea in f:
                linea = linea.strip()
                if "=" in linea and not linea.startswith("#"):
                    k, v = linea.split("=", 1)
                    datos[k.strip()] = v.strip().strip('"').strip("'")
    except OSError:
        pass
    return datos


def config_robot():
    cfg, conf = Config(), leer_conf()
    for clave, (campo, tipo) in CLAVES.items():
        if conf.get(clave):
            try:
                setattr(cfg, campo, tipo(conf[clave]))
            except ValueError:
                pass
    cfg.vel, cfg.vel_giro = min(cfg.vel, VEL_MAX), min(cfg.vel_giro, VEL_MAX)
    cfg.vel_min = min(cfg.vel_min, cfg.vel)
    return cfg


def escribir(datos):
    os.makedirs(DIR, exist_ok=True)
    with open(ESTADO + ".tmp", "w", encoding="utf-8") as f:
        json.dump(datos, f, ensure_ascii=False)
    os.replace(ESTADO + ".tmp", ESTADO)


class Motores:
    """Cliente HTTP/1.1 persistente de robot_web.py (como la página)."""

    def __init__(self, url):
        u = urlparse(url)
        self.host, self.puerto = u.hostname or "127.0.0.1", u.port or 80
        self.c = None

    def pedir(self, metodo, ruta, datos=None):
        for intento in range(2):
            try:
                if self.c is None:
                    self.c = http.client.HTTPConnection(self.host, self.puerto, timeout=0.5)
                cuerpo = json.dumps(datos).encode() if datos is not None else None
                self.c.request(metodo, ruta, body=cuerpo,
                               headers={"Content-Type": "application/json"} if cuerpo else {})
                return json.loads(self.c.getresponse().read() or b"{}")
            except (OSError, http.client.HTTPException, ValueError):
                if self.c:
                    self.c.close()
                self.c = None
        return None

    def manejar(self, cmd, vel):
        return self.pedir("POST", "/api/manejar", {"dir": cmd, "vel": int(vel), "origen": "agente"})

    def parar(self):
        return self.pedir("POST", "/api/parar", {"origen": "agente"})

    def estado(self):
        return self.pedir("GET", "/api/motores")


class NodoAgente(Node):
    def __init__(self, a):
        super().__init__("agente")
        self.a = a
        self.cfg = config_robot()
        self.retardo_base = self.cfg.retardo
        self.agente = Agente(self.cfg)
        self.motores = Motores(a.url)
        self.scan = None
        self.t_scan = 0.0
        self.retraso_scan = 0.0          # s desde que el LIDAR midió hasta que llegó aquí
        self.aviso_reloj = False
        self.enlace = "caido"
        self.t_enlace = 0.0
        self.motores_ok = False
        self.gira = False
        self.sin_permiso = None          # robot_web.py le quitó el permiso: por qué
        self.ultimo_cmd = "STOP"
        self.t_inicio = time.monotonic()
        self.terminar = None             # motivo para salir
        # Fronteras: mapa de slam_toolbox + pose de la TF; el plan se calcula en otro hilo.
        self.fronteras = not a.sin_fronteras
        self.mapa = None                 # (grid, res, origen, t)
        self.plan = None                 # dict de Planificador.planificar, con "t"
        self.cierre = Cierre(FIN_PLANES, FIN_PLANES_NADA, FIN_MIN_S, FIN_MIN_M2)
        self.fin = None                  # texto de cierre (exploración terminada) que dio el plan
        self.fin_completo = False        # True si se apagó porque terminó de explorar
        self.planificador = Planificador(radio=self.cfg.ancho / 2 + 0.06)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        if self.fronteras:
            qos_mapa = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, "/map", self._cb_mapa, qos_mapa)
            threading.Thread(target=self._hilo_plan, daemon=True).start()
        self.create_subscription(LaserScan, "/scan", self._cb_scan, qos_profile_sensor_data)
        self.create_timer(0.1, self.ciclo)
        self._leer_motores()
        self.get_logger().info(f"Agente listo · {a.url} · robot {self.cfg.ancho}x{self.cfg.largo} m · "
                               f"vel {self.cfg.vel} % · para a {self.cfg.d_parar} m")

    def _cb_scan(self, msg):
        n = len(msg.ranges)
        self.angulos = msg.angle_min + np.arange(n) * msg.angle_increment
        r = np.asarray(msg.ranges, dtype=np.float64)
        r[(r < max(msg.range_min, 0.05)) | (r > msg.range_max)] = 0.0
        self.scan = r
        self.t_scan = time.monotonic()
        # Con la Orin cargada un escaneo puede llegar atrasado: su edad cuenta desde el sello del
        # driver. Si el sello no es creíble (otro reloj), se usa la hora de llegada.
        sello = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        retraso = self.get_clock().now().nanoseconds * 1e-9 - sello
        if sello > 0 and -0.5 < retraso < 5.0:
            self.retraso_scan = max(retraso, 0.0)
        else:
            self.retraso_scan = 0.0
            if not self.aviso_reloj:
                self.aviso_reloj = True
                self.get_logger().warning(f"El sello de /scan no cuadra con el reloj ({retraso:.1f} s): "
                                          "mido la edad del escaneo desde que llega")

    def _cb_mapa(self, msg):
        i = msg.info
        grid = np.frombuffer(bytes(msg.data), dtype=np.int8).reshape(i.height, i.width)
        self.mapa = (grid, i.resolution, (i.origin.position.x, i.origin.position.y), time.monotonic())

    def _pose(self):
        """(x, y, yaw) del centro del robot en el marco del mapa, o None si no hay TF todavía."""
        try:
            tr = self.tf.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return None
        q = tr.transform.rotation
        yaw_lidar = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        yaw = yaw_lidar - math.radians(self.cfg.lidar_giro)          # el frente del robot
        x = tr.transform.translation.x - self.cfg.x_lidar * math.cos(yaw)
        y = tr.transform.translation.y - self.cfg.x_lidar * math.sin(yaw)
        return x, y, yaw

    def _hilo_plan(self):
        while rclpy.ok() and not self.terminar:
            t0 = time.monotonic()
            mapa, pose = self.mapa, self._pose()
            if mapa is not None and pose is not None:
                try:
                    plan = self.planificador.planificar(mapa[0], mapa[1], mapa[2], pose, t0)
                    plan["t"] = time.monotonic()
                    area = float(((mapa[0] >= 0) & (mapa[0] < 35)).sum()) * mapa[1] ** 2   # como mapa_web.py
                    plan["area_m2"] = round(area, 1)
                    fin = self.cierre.ver(plan, t0 - self.t_inicio, area)
                    if plan.get("motivo"):
                        self.get_logger().info(f"Fronteras: dejo una meta ({plan['motivo']})")
                    self.plan = plan
                    if fin:
                        self.fin = fin
                except Exception as e:      # un plan que falla no debe tumbar al agente
                    self.get_logger().warning(f"Fronteras: no pude planear ({e})")
            time.sleep(max(0.2, PLAN_CADA_S - (time.monotonic() - t0)))

    def _objetivo(self, ahora):
        """Grados hacia la zona sin explorar (para el agente) o None."""
        plan = self.plan
        if not plan or plan["estado"] != "ok" or ahora - plan["t"] > PLAN_VIEJO_S:
            return None
        pose = self._pose()
        if pose is None:
            return None
        return objetivo_relativo(plan["camino"], *pose)

    def _leer_motores(self):
        m = self.motores.estado()
        self.t_enlace = time.monotonic()
        if not m:
            self.motores_ok, self.enlace = False, "caido"
            return
        e = m.get("enlace") or {}
        self.motores_ok = bool(m.get("conectada"))
        self.enlace = e.get("estado", "caido") if self.motores_ok else "caido"
        self.gira = bool(e.get("gira_en_sitio"))
        p95 = e.get("p95_ms")
        if isinstance(p95, (int, float)):   # la orden tarda en llegar lo que tarda la ida
            self.cfg.retardo = self.retardo_base + min(max(p95, 0.0), 500.0) / 2000.0
        permiso = m.get("agente")       # un robot_web.py viejo no lo manda
        if isinstance(permiso, dict) and not permiso.get("permitido", True):
            self.sin_permiso = permiso.get("motivo") or "Me quitaron el permiso para mover el robot."

    def _frenar(self):
        if self.ultimo_cmd != "STOP":
            self.motores.parar()
        self.ultimo_cmd = "STOP"

    def ciclo(self):
        ahora = time.monotonic()
        if ahora - self.t_enlace > 0.5:
            self._leer_motores()
        base = {"t": time.time(), "activo": True, "enlace": self.enlace, "gira_en_sitio": self.gira}
        if self.sin_permiso:            # STOP o manejo de una persona, DETENER o la página sin latido
            self._frenar()
            self.terminar = self.sin_permiso
            return
        # Supervisión: sin latido de la página que lo encendió, frena y se apaga.
        if not self.a.sin_supervision:
            try:
                edad = time.time() - os.path.getmtime(LATIDO)
            except OSError:
                edad = 1e9
            if edad > SIN_LATIDO_S and ahora - self.t_inicio > SIN_LATIDO_S:
                self._frenar()
                self._leer_motores()        # ¿fue otra cosa? (STOP, manejo de una persona, DETENER)
                self.terminar = self.sin_permiso or ("La página que me supervisaba se cerró o perdió "
                                                     "la conexión: me detengo")
                return
        if not self.motores_ok:
            self._frenar()
            escribir(dict(base, estado="SIN_MOTORES", texto="No me comunico con los motores (ESP32): quieto"))
            return
        if not self.gira and not self.a.permitir_arco:
            self._frenar()
            self.terminar = ("El agente necesita el firmware v2 (giro en el sitio). Cárgalo con las ruedas en "
                             "el aire: cd ~/Documents/ROS/esp32 && ./cargar_esp32.sh")
            return
        self.cfg.giro_sitio = self.gira
        if self.scan is None:
            self._frenar()
            escribir(dict(base, estado="SIN_LIDAR", texto="Esperando el LIDAR…"))
            return
        plan = self.plan
        if self.fin:                    # el plan dice que ya no queda adónde ir
            self._frenar()
            self.fin_completo = True
            self.terminar = self.fin + " Pulsa TERMINAR Y GUARDAR para guardar el mapa."
            return
        objetivo = self._objetivo(ahora) if self.fronteras else None
        o = self.agente.paso(self.angulos, self.scan, ahora, edad_scan=ahora - self.t_scan + self.retraso_scan,
                             enlace=self.enlace, objetivo=objetivo)
        if o.estado == "GIRO_INVERTIDO":    # no es seguro seguir: que lo revise una persona
            self._frenar()
            self.terminar = o.texto
            return
        if o.cmd == "STOP":
            self._frenar()
        else:
            r = self.motores.manejar(o.cmd, min(o.vel, VEL_MAX))
            if r and r.get("agente"):   # sin permiso: robot_web.py ya no le obedece
                self._frenar()
                self.terminar = r["agente"]
                return
            if r is None or r.get("ok") is False:
                self._frenar()       # la API no respondió o no aceptó: quieto
            else:
                self.ultimo_cmd = o.cmd
        pts = self.agente.puntos
        if len(pts) > 180:
            pts = pts[np.linspace(0, len(pts) - 1, 180).astype(int)]
        escribir(dict(base, estado=o.estado, texto=o.texto, cmd=o.cmd, vel=o.vel,
                      frente_m=o.datos.get("frente_m"), rumbo=o.datos.get("rumbo"),
                      robot={"ancho": self.cfg.ancho, "largo": self.cfg.largo, "d_parar": self.cfg.d_parar,
                             "d_lento": self.cfg.d_lento, "margen": self.cfg.margen,
                             "margen_duro": self.cfg.margen_duro},
                      objetivo=o.datos.get("objetivo"),
                      frontera=None if not plan else {
                          "estado": plan["estado"], "dist_m": plan.get("dist_m"),
                          "fronteras": plan.get("fronteras"), "vetadas": plan.get("vetadas"),
                          "area_m2": plan.get("area_m2"), "edad_s": round(ahora - plan["t"], 1)},
                      giro={"w_por_pct": round(self.agente.w_por_pct, 2),
                            "w_medida": None if self.agente.w_medida is None else round(self.agente.w_medida),
                            "girado": o.datos.get("girado"), "retardo_s": round(self.cfg.retardo, 3)},
                      puntos=[[round(float(x), 2), round(float(y), 2)] for x, y in pts]))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--url", default=os.environ.get("MOTORES_URL", "http://127.0.0.1:6395"))
    p.add_argument("--sin-supervision", action="store_true", help="no exige el latido de la web (pruebas)")
    p.add_argument("--permitir-arco", action="store_true",
                   help="dejarlo andar sin giro en el sitio (firmware v1): se atasca en pasillos angostos")
    p.add_argument("--duracion", type=float, default=0, help="segundos y se detiene (0 = sin límite)")
    p.add_argument("--sin-fronteras", action="store_true",
                   help="no usar el mapa para ir a lo que falta: solo esquivar y seguir adelante")
    a = p.parse_args()
    rclpy.init()
    nodo = NodoAgente(a)
    salir = {"motivo": None}

    def senal(*_):
        salir["motivo"] = "Detenido"
    signal.signal(signal.SIGTERM, senal)
    signal.signal(signal.SIGINT, senal)
    try:
        while rclpy.ok() and not salir["motivo"] and not nodo.terminar:
            rclpy.spin_once(nodo, timeout_sec=0.05)
            if a.duracion and time.monotonic() - nodo.t_inicio > a.duracion:
                salir["motivo"] = "Tiempo de prueba cumplido"
    finally:
        motivo = nodo.terminar or salir["motivo"] or "Detenido"
        for _ in range(3):              # que el STOP llegue sí o sí
            nodo.motores.parar()
            time.sleep(0.05)
        final = {"t": time.time(), "activo": False, "estado": "APAGADO", "texto": motivo}
        if nodo.fin_completo:
            final["fin"] = "completo"       # terminó de explorar: la web y la guía lo dan como logro
        escribir(final)
        nodo.get_logger().info(f"Agente apagado: {motivo}")
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
