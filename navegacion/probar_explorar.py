#!/usr/bin/env python3
"""Prueba de punta a punta del modo Explorar, sin el robot ni sus sensores.

Corre de verdad: el servicio de mapeo (comandos/robot_mapeo.py, con el LIDAR simulado), slam_toolbox
y la odometría láser, el plano en vivo, el agente (agente_ros.py) y un robot_web.py de prueba en el
puerto 6396. Simulados: la ESP32 (esp32/simulador_esp32.py) y el mundo (sim_lidar.py: la casa de
10 x 8 m, que mueve el robot según lo que recibe la ESP32 simulada y da el /scan).
Hace lo que haría la página y comprueba que cualquiera lo pueda frenar:
  1. EXPLORAR con latido durante un rato: avanza, no choca, el mapa crece;
  2. STOP de una persona -> el agente se apaga y los motores quedan quietos;
  3. EXPLORAR y la página deja de mandar el latido -> se apaga solo (~2 s);
  4. EXPLORAR y una persona maneja -> el agente suelta el control;
  5. EXPLORAR y DETENER -> se apaga;
  6. TERMINAR Y GUARDAR -> el mapa 2D queda guardado (en una carpeta temporal).
Con --cuarto, en vez de eso: dos cuartos de 3 x 3 m unidos por una puerta; EXPLORAR hasta que el
agente termina solo (no queda nada por ver), la guía lo da como logro y se guarda el mapa.
No toca el robot-web de verdad (6395), ni /dev/shm/panel_slam, ni mapas/: usa una carpeta propia en
/dev/shm, el dominio ROS 87 (solo esta máquina) y la voz apagada. No corre si hay un mapeo o un
agente de verdad andando (el servicio de prueba limpia por nombre los procesos del LIDAR 2D).

  python3 ~/Documents/ROS/navegacion/probar_explorar.py             # unos 3 min
  python3 ~/Documents/ROS/navegacion/probar_explorar.py --explorar 120
  python3 ~/Documents/ROS/navegacion/probar_explorar.py --cuarto    # unos 3 min
"""
import argparse
import http.client
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
WEB = os.path.join(RAIZ, "comandos", "robot_web.py")
SERVICIO = os.path.join(RAIZ, "comandos", "robot_mapeo.py")
SIM_ESP = os.path.join(RAIZ, "esp32", "simulador_esp32.py")
SIM_LIDAR = os.path.join(AQUI, "sim_lidar.py")
ROS = ("source /opt/ros/jazzy/setup.bash && source "
       f"{os.path.join(RAIZ, 'ros2_ws', 'install', 'setup.bash')}")
PUERTO = 6396
DOMINIO = "87"
# Procesos de un mapeo de verdad: el servicio de prueba los mataría al empezar su mapa 2D.
DE_VERDAD = ("ydlidar_ros2_driver_node", "async_slam_toolbox_node", "static_transform_publisher",
             "rplidar_composition", "agente_ros.py", "icp_odometry", "slam_control_panel.py")

resultados = []


def armar_cuarto(carpeta):
    """Dos cuartos de 3 x 3 m unidos por una puerta de ~0.95 m (arriba), con una caja en el de la
    derecha. Lo guarda como un mapa de map_saver (.pgm + .yaml) para sim_lidar.py --mundo."""
    import cv2
    import numpy as np
    from mundo import Mundo
    m = Mundo.vacio(6.0, 3.0).pared(3.0, 0.0, 3.0, 2.0).pared(4.6, 0.6, 5.2, 1.2)
    cv2.imwrite(os.path.join(carpeta, "cuarto.pgm"), np.where(m.ocupado[::-1], 0, 254).astype(np.uint8))
    ruta = os.path.join(carpeta, "cuarto.yaml")
    with open(ruta, "w", encoding="utf-8") as f:
        f.write(f"image: cuarto.pgm\nresolution: {m.res}\norigin: [{m.ox}, {m.oy}, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return ruta


def check(nombre, ok, detalle=""):
    resultados.append((nombre, bool(ok)))
    print(f"  {'✓' if ok else '✗'} {nombre}" + (f"  ({detalle})" if detalle else ""), flush=True)


def procesos_con(texto):
    """PIDs cuya línea de comandos contiene `texto` (sin este proceso)."""
    pids = []
    for n in os.listdir("/proc"):
        if n.isdigit() and int(n) != os.getpid():
            try:
                with open(f"/proc/{n}/cmdline", "rb") as f:
                    if texto.encode() in f.read():
                        pids.append(int(n))
            except OSError:
                pass
    return pids


def procesos_de_prueba(marca):
    """PIDs con PRUEBA_EXPLORAR=marca en su entorno: todo lo que lanzó esta prueba."""
    clave = f"PRUEBA_EXPLORAR={marca}".encode()
    pids = []
    for n in os.listdir("/proc"):
        if n.isdigit() and int(n) != os.getpid():
            try:
                with open(f"/proc/{n}/environ", "rb") as f:
                    if clave in f.read().split(b"\0"):
                        pids.append(int(n))
            except OSError:
                pass
    return pids


class Web:
    """Cliente de la web de prueba (como la página)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.c = None

    def pedir(self, metodo, ruta, datos=None):
        with self.lock:
            for _ in range(2):
                try:
                    if self.c is None:
                        self.c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=3)
                    cuerpo = json.dumps(datos).encode() if datos is not None else None
                    self.c.request(metodo, ruta, body=cuerpo,
                                   headers={"Content-Type": "application/json"} if cuerpo else {})
                    r = self.c.getresponse()
                    texto = r.read()
                    return json.loads(texto) if r.status == 200 or texto.startswith(b"{") else None
                except (OSError, http.client.HTTPException, ValueError):
                    if self.c:
                        self.c.close()
                    self.c = None
            return None


class Prueba:
    def __init__(self, a):
        self.a = a
        self.marca = f"{os.getpid()}_{int(time.time())}"
        self.shm = f"/dev/shm/prueba_explorar_{self.marca}"
        self.salida = tempfile.mkdtemp(prefix="prueba_explorar_")
        self.mapas = os.path.join(self.salida, "mapas2d")
        os.makedirs(os.path.join(self.shm, "pedidos"), exist_ok=True)
        os.makedirs(self.mapas, exist_ok=True)
        self.clave = os.urandom(32).hex()   # órdenes firmadas (firmware v3), nunca la del robot de verdad
        self.env = dict(os.environ, ROS_DOMAIN_ID=DOMINIO, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                        PANEL_SLAM_DIR=self.shm, PANEL_SLAM_CACHE=os.path.join(self.salida, "cache"),
                        MOTORES_URL=f"http://127.0.0.1:{PUERTO}", LIDAR_SIMULADO="1",
                        ROBOT_MAPAS_2D=self.mapas, VOZ_GUIA="no", PRUEBA_EXPLORAR=self.marca,
                        ROBOT_WEB_PUERTO=str(PUERTO), ESP_IP="127.0.0.1", ESP_TRANSPORTE="wifi",
                        ESP_CLAVE_ORDENES=self.clave, PYTHONUNBUFFERED="1")
        self.procs = {}
        self.motor = []           # (t, "FWD 25") de la ESP32 simulada
        self.web = Web()
        self.latiendo = threading.Event()
        self.agente = []          # (t, estado, cmd) visto por la "página"
        self.fronteras = []       # (t, estado del plan, objetivo en grados) de agente.json
        self.fin = threading.Event()

    # ------------------------------------------------------------ procesos
    def lanzar(self, nombre, cmd, log=True):
        archivo = open(os.path.join(self.salida, f"{nombre}.log"), "w")
        p = subprocess.Popen(cmd, env=self.env, stdout=subprocess.PIPE if nombre == "esp32" else archivo,
                             stderr=subprocess.STDOUT, text=True, start_new_session=True)
        self.procs[nombre] = (p, archivo)
        if nombre == "esp32":
            threading.Thread(target=self._leer_esp, args=(p, archivo), daemon=True).start()
        return p

    def _leer_esp(self, p, archivo):
        for linea in p.stdout:
            archivo.write(linea)
            if linea.startswith("MOTOR "):
                self.motor.append((time.monotonic(), linea[6:].strip()))

    def motor_ahora(self):
        return self.motor[-1][1] if self.motor else "STOP 0"

    def quieto_desde(self, t0):
        """Si la ESP32 simulada está en STOP: desde cuándo (t0 si ya lo estaba). Si no, None."""
        if not self.motor:
            return t0
        if not self.motor[-1][1].startswith("STOP"):
            return None
        t = self.motor[-1][0]
        for tt, m in reversed(self.motor):
            if not m.startswith("STOP"):
                break
            t = tt
        return max(t, t0)

    def cerrar(self, nombre, senal=signal.SIGTERM, espera=15):
        p, archivo = self.procs.get(nombre, (None, None))
        if p is None:
            return
        if p.poll() is None:
            try:
                os.killpg(p.pid, senal)
            except ProcessLookupError:
                pass
            try:
                p.wait(espera)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        archivo.close()

    def limpiar(self):
        self.fin.set()
        self.latiendo.clear()
        for nombre in ("servicio", "sim_lidar", "web", "esp32"):
            self.cerrar(nombre)
        for senal in (signal.SIGTERM, signal.SIGKILL):          # lo que haya quedado de la prueba
            restos = procesos_de_prueba(self.marca)
            for pid in restos:
                try:
                    os.kill(pid, senal)
                except ProcessLookupError:
                    pass
            if restos:
                time.sleep(2)
        shutil.rmtree(self.shm, ignore_errors=True)

    # ------------------------------------------------------------ "página"
    def _latir(self):
        while not self.fin.is_set():
            if self.latiendo.is_set():
                self.web.pedir("POST", "/api/agente/latido", {})
            time.sleep(0.5)

    def _mirar(self):
        while not self.fin.is_set():
            a = self.web.pedir("GET", "/api/agente")
            if a and a.get("vivo"):
                self.agente.append((time.monotonic(), a.get("estado"), a.get("cmd")))
                fr = a.get("frontera") or {}
                self.fronteras.append((time.monotonic(), fr.get("estado"), a.get("objetivo")))
            time.sleep(0.3)

    def estado(self):
        try:
            with open(os.path.join(self.shm, "estado.json"), encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def esperar(self, condicion, plazo, paso=0.1):
        limite = time.monotonic() + plazo
        while time.monotonic() < limite:
            r = condicion()
            if r:
                return r
            time.sleep(paso)
        return None

    def agente_vivo(self):
        a = self.web.pedir("GET", "/api/agente") or {}
        return a.get("vivo")

    def explorar(self, plazo=40):
        r = self.web.pedir("POST", "/api/agente", {"accion": "explorar", "nombre": "Prueba explorar"})
        if not r or not r.get("ok"):
            return False, (r or {}).get("error", "sin respuesta")
        self.latiendo.set()
        t0 = time.monotonic()
        if not self.esperar(self.agente_vivo, plazo, 0.3):
            return False, "el agente no arrancó"
        return True, f"vivo en {time.monotonic() - t0:.1f} s"

    def apagado(self, plazo=5):
        """Espera a que el agente se apague: (segundos, su última frase) o (None, …)."""
        t0 = time.monotonic()
        a = self.esperar(lambda: (lambda x: x if x and not x.get("vivo") and x.get("estado") == "APAGADO"
                                  else None)(self.web.pedir("GET", "/api/agente")), plazo)
        return (round(time.monotonic() - t0, 2) if a else None), (a or {}).get("texto", "")

    # ------------------------------------------------------------ prueba
    def correr(self):
        a = self.a
        print(f"Carpeta de la prueba: {self.salida}", flush=True)
        self.lanzar("esp32", [sys.executable, SIM_ESP, "--clave", self.clave,
                              "--estado", os.path.join(self.shm, "motor_sim.json")])
        self.lanzar("web", [sys.executable, WEB])
        mundo = f"{armar_cuarto(self.salida)} --x0 1.5 --y0 1.2" if a.cuarto else "casa --x0 2.0 --y0 2.0"
        self.lanzar("sim_lidar", ["bash", "-c", f"{ROS} && exec python3 {SIM_LIDAR} --mundo {mundo} "
                                  f"--th0 0 --motor {self.shm}/motor_sim.json "
                                  f"--registro {self.salida}/registro.json"])
        self.lanzar("servicio", [sys.executable, SERVICIO])
        threading.Thread(target=self._latir, daemon=True).start()
        threading.Thread(target=self._mirar, daemon=True).start()

        print("\n== Arranque", flush=True)
        m = self.esperar(lambda: (lambda x: x if x and x.get("conectada") and (x.get("enlace") or {}).get(
            "gira_en_sitio") else None)(self.web.pedir("GET", "/api/motores")), 15)
        check("la web de prueba ve la ESP32 simulada (con giro en el sitio)", m)
        e = self.esperar(lambda: (lambda x: x if x.get("dueno") == "servicio" and x.get("lidar_conectado")
                                  and time.time() - x.get("t", 0) < 3 else None)(self.estado()), 25)
        check("el servicio de mapeo atiende (LIDAR simulado)", e)
        if not (m and e):
            return
        if a.cuarto:
            self.hasta_terminar()
            self.guardar()
            return

        print(f"\n== 1. Explorar {a.explorar:.0f} s", flush=True)
        ok, detalle = self.explorar(60)
        check("EXPLORAR enciende el agente (y el mapa 2D)", ok, detalle)
        if not ok:
            return
        t_ini = time.monotonic()
        time.sleep(a.explorar)
        estados = {}
        for t, est, _ in self.agente:
            if t >= t_ini:
                estados[est] = estados.get(est, 0) + 1
        movio = any(t >= t_ini and not mm.startswith("STOP") for t, mm in self.motor)
        check("el agente manejó la ESP32 simulada", movio, f"estados vistos: {estados}")
        planes = {}
        for t, est, _ in self.fronteras:
            if t >= t_ini:
                planes[est] = planes.get(est, 0) + 1
        guiado = sum(1 for t, est, obj in self.fronteras if t >= t_ini and est == "ok" and obj is not None)
        check("usa el mapa para ir a lo que falta (fronteras)", guiado > 0,
              f"planes vistos: {planes} · {guiado} muestras con rumbo a una frontera")
        e = self.estado()
        check("el mapa 2D crece mientras explora", (e.get("area_m2") or 0) > 3,
              f"área {e.get('area_m2')} m², recorrido {e.get('recorrido_m')} m")
        check("sigue vivo tras explorar", self.agente_vivo())

        print("\n== 2. STOP de una persona", flush=True)
        t0 = time.monotonic()
        self.web.pedir("POST", "/api/parar", {})
        t_quieto = self.esperar(lambda: self.quieto_desde(t0), 2)
        segundos, texto = self.apagado()
        check("los motores quedan en STOP", t_quieto, f"{(t_quieto - t0) * 1000:.0f} ms" if t_quieto else "")
        check("el agente se apaga", segundos is not None, f"{segundos} s · «{texto}»")
        check("dice que lo detuvieron con STOP", "STOP" in texto)
        time.sleep(1.5)
        check("y no vuelve a arrancar los motores", self.motor_ahora().startswith("STOP"), self.motor_ahora())
        self.latiendo.clear()

        print("\n== 3. La página deja de mandar el latido", flush=True)
        ok, detalle = self.explorar()
        check("EXPLORAR otra vez", ok, detalle)
        if ok:
            time.sleep(3)
            self.latiendo.clear()
            t0 = time.monotonic()
            segundos, texto = self.apagado(6)
            check("sin latido se apaga solo", segundos is not None and segundos < 3.5,
                  f"{segundos} s · «{texto}»")
            t_quieto = self.esperar(lambda: self.quieto_desde(t0), 1)
            check("los motores quedan en STOP", t_quieto)

        print("\n== 4. Una persona maneja", flush=True)
        ok, detalle = self.explorar()
        check("EXPLORAR otra vez", ok, detalle)
        if ok:
            time.sleep(3)
            for _ in range(3):
                self.web.pedir("POST", "/api/manejar", {"dir": "FWD", "vel": 20})
                time.sleep(0.1)
            self.web.pedir("POST", "/api/parar", {})
            self.latiendo.clear()
            segundos, texto = self.apagado()
            check("el agente suelta el control", segundos is not None, f"{segundos} s · «{texto}»")
            check("dice que tomaron el control manual", "manual" in texto)

        print("\n== 5. DETENER", flush=True)
        ok, detalle = self.explorar()
        check("EXPLORAR otra vez", ok, detalle)
        if ok:
            time.sleep(3)
            t0 = time.monotonic()
            self.web.pedir("POST", "/api/agente", {"accion": "detener"})
            self.latiendo.clear()
            t_quieto = self.esperar(lambda: self.quieto_desde(t0), 2)
            segundos, texto = self.apagado()
            check("DETENER frena los motores", t_quieto, f"{(t_quieto - t0) * 1000:.0f} ms" if t_quieto else "")
            check("y apaga el agente", segundos is not None, f"{segundos} s")
            check("el mapa sigue abierto", self.estado().get("mapeando"))

        self.guardar()

    def hasta_terminar(self):
        """--cuarto: explora sin que nadie lo frene hasta que el agente termina solo."""
        print(f"\n== Explorar hasta terminar solo (plazo {self.a.plazo:.0f} s)", flush=True)
        ok, detalle = self.explorar(60)
        check("EXPLORAR enciende el agente (y el mapa 2D)", ok, detalle)
        if not ok:
            return
        t0 = time.monotonic()
        a = self.esperar(lambda: (lambda x: x if x and not x.get("vivo") and x.get("estado") == "APAGADO"
                                  else None)(self.web.pedir("GET", "/api/agente")), self.a.plazo, 0.5)
        self.latiendo.clear()
        texto = (a or {}).get("texto", "")
        check("termina solo cuando no queda nada por ver", a and a.get("fin") == "completo",
              f"{time.monotonic() - t0:.0f} s · «{texto}»" if a else "no terminó en el plazo")
        if not a:
            self.web.pedir("POST", "/api/agente", {"accion": "detener"})
            return
        t_quieto = self.esperar(lambda: self.quieto_desde(time.monotonic()), 2)
        check("los motores quedan en STOP", t_quieto, self.motor_ahora())
        dichas = []                          # lo que dice la guía en los 10 s siguientes
        limite = time.monotonic() + 10
        while time.monotonic() < limite:
            g = self.estado().get("guia") or {}
            if g.get("texto") and (not dichas or dichas[-1][0] != g["texto"]):
                dichas.append((g["texto"], g.get("nivel")))
            time.sleep(0.2)
        primera = next((d for d in dichas if d[0].startswith("Terminé")), None)
        check("la guía lo da como logro (verde), no como falla", primera and primera[1] == "ok",
              f"nivel {primera[1] if primera else None}")
        contra = [t for t, _ in dichas if "Sigue recorriendo" in t or "punto de partida" in t]
        check("y no pide seguir recorriendo", not contra, "; ".join(contra))
        e = self.estado()
        check("el mapa sigue abierto, con los dos cuartos", e.get("mapeando") and (e.get("area_m2") or 0) >= 12,
              f"área {e.get('area_m2')} m² (los dos cuartos: ~17 m²)")

    def guardar(self):
        print(f"\n== {'' if self.a.cuarto else '6. '}Terminar y guardar", flush=True)
        r = self.web.pedir("POST", "/api/mapeo", {"accion": "terminar"})
        check("TERMINAR aceptado", r and r.get("ok"))
        listo = self.esperar(lambda: (lambda x: x if x and not x.get("guardando") and not x.get("mapeando")
                                      and not x.get("preparando") else None)(self.estado()), 90, 0.5)
        resp = (self.estado().get("respuesta") or {}).get("texto", "")
        guardados = sorted(f for f in os.listdir(self.mapas) if f.endswith(".yaml"))
        check("el mapa 2D quedó guardado", listo and guardados, f"{guardados} · «{resp}»")

    def resumen(self):
        try:
            with open(os.path.join(self.salida, "registro.json"), encoding="utf-8") as f:
                reg = json.load(f)
        except (OSError, ValueError):
            reg = None
        if reg:
            check("sin choques en toda la prueba", reg.get("choques") == 0,
                  f"{reg.get('choques')} choques · recorrió {reg.get('recorrido_m', 0):.1f} m")
            if self.a.cuarto:
                xs = [f["real"][0] for f in reg.get("registro", []) if f.get("real")]
                check("pasó por la puerta al otro cuarto", xs and max(xs) > 3.4,
                      f"llegó hasta x = {max(xs):.2f} m (la pared está en x = 3)" if xs else "sin registro")
        malas = [n for n, ok in resultados if not ok]
        print(f"\n{len(resultados) - len(malas)}/{len(resultados)} bien · registros en {self.salida}")
        return 0 if not malas else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--explorar", type=float, default=60, help="segundos de la primera exploración")
    p.add_argument("--cuarto", action="store_true",
                   help="dos cuartos chicos: explora hasta que el agente termina solo y guarda el mapa")
    p.add_argument("--plazo", type=float, default=300, help="--cuarto: segundos para terminar solo")
    a = p.parse_args()
    andando = {t: procesos_con(t) for t in DE_VERDAD}
    andando = {t: pids for t, pids in andando.items() if pids}
    if andando:
        sys.exit(f"Hay procesos de un mapeo, un agente o el panel andando: {andando}. "
                 "Termina el mapeo (o cierra el panel) y vuelve a probar.")
    s = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=1)
    try:
        s.connect()
        sys.exit(f"El puerto {PUERTO} está ocupado (¿otra prueba andando?).")
    except OSError:
        pass
    finally:
        s.close()
    prueba = Prueba(a)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        prueba.correr()
    except KeyboardInterrupt:
        print("Interrumpida.")
    finally:
        prueba.limpiar()
    sys.exit(prueba.resumen())


if __name__ == "__main__":
    main()
