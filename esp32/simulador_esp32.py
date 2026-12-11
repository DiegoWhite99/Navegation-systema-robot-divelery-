#!/usr/bin/env python3
"""ESP32 simulada: habla el mismo protocolo UDP que robot_motores.ino, sin motores.

Sirve para probar el puente (comandos/esp32_puente.py) y la web sin la placa:
  python3 simulador_esp32.py                       # firmware v2 en 127.0.0.1:4210
  python3 simulador_esp32.py --v1                  # firmware anterior (no devuelve números)
  python3 simulador_esp32.py --retardo 120 --jitter 40 --perdida 0.1
y en otra terminal un robot_web.py de prueba que la use:
  ROBOT_WEB_PUERTO=6396 ESP_IP=127.0.0.1 python3 ../comandos/robot_web.py
Por cable (como el USB aislado del robot), en una pseudo-terminal en lugar de UDP:
  python3 simulador_esp32.py --serie /tmp/esp_sim     # crea el enlace /tmp/esp_sim -> /dev/pts/N
  ROBOT_WEB_PUERTO=6396 ESP_TRANSPORTE=cable ESP_PUERTO=/tmp/esp_sim python3 ../comandos/robot_web.py
Por cable todo es de confianza y nada va firmado (como el firmware con Serial/Serial0).

Imprime una línea "MOTOR <modo> <vel>" cada vez que cambia lo que harían los motores.
Igual que la placa: si se mueve y no recibe nada en 0.5 s, frena ("EV WATCHDOG").
Sin clave acepta órdenes de cualquier IP (la placa real solo de la Orin). Con --clave HEX es el
firmware v3: solo obedece órdenes firmadas con número nuevo (PING, STATUS y STOP sin firma se
contestan pero no cuentan para la parada de seguridad), firma sus respuestas, y con la señal
SIGUSR1 "arranca de nuevo" (sesión nueva, motores quietos), como la placa al reiniciarse.

Odometría por rueda con signo, como el firmware (cuenta + hacia adelante). Para probar el modo
calibración se pueden simular fallas de montaje:
  --motor-invertido izq|der   esa rueda gira al revés de lo mandado (y cuenta según gira)
  --hall-invertido izq|der    esa rueda gira bien pero su sensor cuenta al revés
  --hall-muerto izq|der       esa rueda gira pero su sensor no da pulsos
  --sin-imu                   no hay MPU6050 (imuOk false, "ERR IMU sin MPU6050")
  --en-aire                   ruedas en el aire: giran, pero el cuerpo no (la IMU no marca giro)
"""
import argparse
import hashlib
import hmac
import json
import os
import pty
import random
import re
import select
import signal
import socket
import threading
import time
import tty

SERIE = "serie"   # destino de las respuestas por cable

WATCHDOG_S = 0.5


class Simulador:
    def __init__(self, args):
        self.a = args
        for k in ("motor_invertido", "hall_invertido", "hall_muerto", "hall_fase_muerta"):  # "izq,der" -> {"izq", "der"}
            setattr(args, k, {x.strip() for x in getattr(args, k).split(",") if x.strip()})
        self.fd_serie = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if not args.serie:            # por cable no usa el puerto UDP
            self.sock.bind((args.host, args.puerto))
        self.lock = threading.RLock()   # RLock: SIGUSR1 (reiniciar) puede llegar con el lock tomado
        self.modo, self.vel = "STOP", 0
        self.t_linea = time.monotonic()
        self.dist_hasta = 0.0
        self.orin = None
        self.ultimo_move = ""
        self.yaw = 0.0
        self.odo_izq = self.odo_der = 0.0
        self.raw = {"izq": 3, "der": 5}
        self.clave = bytes.fromhex(args.clave) if args.clave else b""
        self.ses, self.ult, self.malas, self.t_rechazo = "", 0, 0, 0.0
        self._nueva_sesion()
        threading.Thread(target=self._vigilar, daemon=True).start()

    def _nueva_sesion(self):
        self.ses, self.ult = os.urandom(8).hex(), 0

    def reiniciar(self, *_):
        """Como la placa al reiniciarse: motores quietos y sesión nueva (lo firmado antes ya no sirve)."""
        with self.lock:
            self.dist_hasta = 0.0
            self._motor("STOP", 0)
            self._nueva_sesion()
            self.orin = None
        print("REINICIO", flush=True)

    def _firma(self, tipo, texto):
        return hmac.new(self.clave, f"{tipo} {self.ses} {texto}".encode(), hashlib.sha256).hexdigest()[:16]

    def _revisar(self, linea):
        """Como revisarFirma() del firmware: (1, sin firma) | (0, linea) | (-1, ..) mala | (-2, ..) número viejo."""
        m = re.match(r"^(.*) f([0-9a-f]{16})$", linea)
        if not m:
            return 0, linea
        cuerpo, firma = m.groups()
        if not hmac.compare_digest(self._firma("O", cuerpo), firma):
            return -1, linea
        partes = cuerpo.split()
        if len(partes) < 2 or not re.match(r"^s\d+$", partes[-1]):
            return -1, linea
        n = int(partes[-1][1:])
        if n <= self.ult:
            return -2, linea
        self.ult = n
        return 1, cuerpo

    # ------------------------------------------------------------ envío con retardo y pérdida
    def _mandar(self, texto, destino):
        if destino == SERIE:   # por cable: sin firma; el retardo es el del USB (casi nada)
            if random.random() < self.a.perdida:
                return
            try:
                os.write(self.fd_serie, (texto + "\r\n").encode())
            except OSError:
                pass
            return
        if self.clave:
            texto = f"{texto} f{self._firma('R', texto)}"
        if random.random() < self.a.perdida:
            return
        espera = max(0.0, random.gauss(self.a.retardo, self.a.jitter) / 1000.0)
        if espera <= 0:
            self.sock.sendto(texto.encode(), destino)
        else:
            threading.Timer(espera, self.sock.sendto, (texto.encode(), destino)).start()

    def _motor(self, modo, vel):
        if (modo, vel) != (self.modo, self.vel):
            print(f"MOTOR {modo} {vel}", flush=True)
            if self.a.estado:   # para navegacion/sim_lidar.py --motor: el robot simulado se mueve
                with open(self.a.estado + ".tmp", "w") as f:
                    json.dump({"modo": modo, "vel": vel, "t": time.time()}, f)
                os.replace(self.a.estado + ".tmp", self.a.estado)
        self.modo, self.vel = modo, vel

    def _vigilar(self):
        while True:
            time.sleep(0.02)
            with self.lock:
                ahora = time.monotonic()
                if self.dist_hasta and ahora > self.dist_hasta:
                    self.dist_hasta = 0.0
                    self._motor("STOP", 0)
                    if self.orin:
                        self._mandar("EV FIN_MOVE", self.orin)
                if self.modo != "STOP" and ahora - self.t_linea > WATCHDOG_S:
                    self.dist_hasta = 0.0
                    self._motor("STOP", 0)
                    if self.orin:
                        self._mandar("EV WATCHDOG", self.orin)
                if self.modo != "STOP":
                    # sentido de cada rueda (+ = adelante) en cada modo, como setMotoresDirecto
                    izq, der = {"FWD": (1, 1), "REV": (-1, -1), "LEFT": (1 / 3, 1), "RIGHT": (1, 1 / 3),
                                "ROTL": (-1, 1), "ROTR": (1, -1)}.get(self.modo, (0, 0))
                    paso = self.vel / 10.0                   # pulsos cada 20 ms (≈ 100 a 20 % en 1 s)
                    for lado, g in (("izq", izq), ("der", der)):
                        dp = self._pulsos(lado, g * paso)
                        setattr(self, f"odo_{lado}", getattr(self, f"odo_{lado}") + dp)
                        if dp:                       # gira: el Hall pasa por sus 6 estados
                            self.raw[lado] = self._crudo(lado, random.choice((1, 2, 3, 4, 5, 6)))
                    if not self.a.en_aire:
                        self.yaw += {"LEFT": 0.4, "RIGHT": -0.4, "ROTL": 1.2, "ROTR": -1.2}.get(self.modo, 0.0)

    def _crudo(self, lado, estado):
        """Estado Hall crudo (A<<2 | B<<1 | C); una fase muerta queda en 1 (el pull-up)."""
        for item in self.a.hall_fase_muerta:
            l, _, fase = item.partition(":")
            if l == lado and fase in ("A", "B", "C"):
                estado |= {"A": 4, "B": 2, "C": 1}[fase]
        return estado

    def _pulsos(self, lado, giro):
        """Lo que cuenta el sensor Hall de una rueda que el firmware manda a girar `giro`."""
        if lado in self.a.motor_invertido:
            giro = -giro                 # la rueda gira al revés (y el sensor lo cuenta así)
        if lado in self.a.hall_muerto:
            return 0.0
        return -giro if lado in self.a.hall_invertido else giro

    # ------------------------------------------------------------ protocolo
    def _json(self, numero):
        izq, der = int(self.odo_izq), int(self.odo_der)
        d = {"modo": self.modo, "distMode": bool(self.dist_hasta), "distRec": (izq + der) / 2 / 2.09,
             "distObj": 0.0, "frecIzq": 0.0, "frecDer": 0.0, "odoIzq": izq,
             "odoDer": der, "pwmIzq": self.vel * 6, "pwmDer": self.vel * 6, "dirIzq": 0,
             "dirDer": 0, "okIzq": "izq" not in self.a.hall_muerto, "okDer": "der" not in self.a.hall_muerto,
             "rawIzq": 0 if "izq" in self.a.hall_muerto else self.raw["izq"],
             "rawDer": 0 if "der" in self.a.hall_muerto else self.raw["der"],
             "imuOk": not self.a.sin_imu, "yawAct": round(self.yaw, 1), "yawObj": 0.0, "errYaw": 0.0,
             "syncOn": True, "invYaw": True, "syncEst": "simulada", "adjPwm": 0}
        if not self.a.v1:
            d.update({"fw": "v3-sim" if self.clave else "v2-sim", "rssi": -48, "canal": 1, "reconex": 0, "wdog": 0})
            if self.clave:
                d.update({"firma": 1, "ses": self.ses, "ult": self.ult, "malas": self.malas})
            if not self.a.sin_giro:
                d["rot"] = 1
            if numero:
                d = {"seq": numero, **d}
        return json.dumps(d, separators=(",", ":"))

    def procesar(self, linea, confiable=True):
        partes = linea.split()
        if not partes:
            return None
        numero = partes[-1] if len(partes) > 1 and partes[-1][:1] == "s" and partes[-1][1:].isdigit() else ""
        sufijo = f" {numero}" if numero and not self.a.v1 else ""
        cmd = partes[0].upper()
        if confiable:               # lo que no es de confianza no cuenta para la parada de seguridad
            self.t_linea = time.monotonic()
        if cmd == "PING":
            if self.a.v1:
                return "PONG"
            if self.clave:
                return f"PONG robot_motores v3-sim ses={self.ses} ult={self.ult}{sufijo}"
            return f"PONG robot_motores v2-sim{sufijo}"
        if cmd == "STATUS":
            return self._json(numero if not self.a.v1 else "")
        if cmd == "STOP":
            self.dist_hasta = 0.0
            self._motor("STOP", 0)
            return "OK STOP" + sufijo
        if cmd == "CTRL" and len(partes) >= 3:
            d, v = partes[1].upper(), max(0, min(100, int(partes[2]) if partes[2].isdigit() else 0))
            validas = ("FWD", "REV", "LEFT", "RIGHT", "STOP") + (() if self.a.v1 or self.a.sin_giro
                                                                 else ("ROTL", "ROTR"))
            if d not in validas:
                if self.a.v1 or self.a.sin_giro:
                    return "ERR CTRL direccion"      # como el firmware viejo: sin frenar
                self.dist_hasta = 0.0
                self._motor("STOP", 0)               # el v2 frena ante una dirección desconocida
                return "ERR CTRL direccion"
            self.dist_hasta = 0.0
            self._motor("STOP" if d == "STOP" else d, 0 if d == "STOP" else v)
            return f"OK CTRL {d} {v}{sufijo}"
        if cmd == "MOVE" and len(partes) >= 2:
            cm = float(partes[1])
            vel = int(partes[2]) if len(partes) > 2 else 45
            ident = partes[3] if len(partes) > 3 else ""
            if not ident or ident != self.ultimo_move:
                self.ultimo_move = ident
                self.dist_hasta = time.monotonic() + abs(cm) / 50.0
                self._motor("FWD" if cm > 0 else "REV", vel)
            return f"OK MOVE {cm:.1f} {vel}" + (f" {ident}" if ident else "")
        if cmd == "IMU":
            if self.a.sin_imu:
                return "ERR IMU sin MPU6050"
            self.yaw = 0.0
            return "OK IMU"
        if cmd == "RESET":
            self.odo_izq = self.odo_der = 0.0
            return "OK RESET"
        if cmd in ("SYNC", "INVYAW"):
            return f"OK {cmd}"
        return f"ERR orden desconocida: {cmd}"

    def correr_serie(self, enlace):
        """Como la placa por el cable USB: una pseudo-terminal; el puente abre `enlace`."""
        self.fd_serie, esclavo = pty.openpty()
        tty.setraw(esclavo)
        nombre = os.ttyname(esclavo)
        try:
            os.unlink(enlace)
        except FileNotFoundError:
            pass
        os.symlink(nombre, enlace)
        print(f"ESP32 simulada por cable en {enlace} -> {nombre} · pérdida {self.a.perdida:.0%}", flush=True)
        self._mandar("READY robot_motores (simulada)", SERIE)
        buf = b""
        try:
            while True:
                listos, _, _ = select.select([self.fd_serie], [], [], 0.5)
                if not listos:
                    continue
                try:
                    datos = os.read(self.fd_serie, 4096)
                except OSError:          # nadie tiene abierto el otro lado: esperar
                    time.sleep(0.05)
                    continue
                buf += datos
                while b"\n" in buf:
                    linea, buf = buf.split(b"\n", 1)
                    linea = linea.decode(errors="replace").strip()
                    if not linea or random.random() < self.a.perdida:
                        continue
                    with self.lock:
                        self.orin = SERIE
                        respuesta = self.procesar(linea, True)
                        if respuesta:
                            self._mandar(respuesta, SERIE)
        finally:
            try:
                os.unlink(enlace)
            except OSError:
                pass

    def correr(self):
        print(f"ESP32 simulada ({'v1' if self.a.v1 else 'v3 con firma' if self.clave else 'v2'}) en {self.a.host}:{self.a.puerto} · "
              f"retardo {self.a.retardo} ms ± {self.a.jitter} · pérdida {self.a.perdida:.0%}", flush=True)
        while True:
            datos, origen = self.sock.recvfrom(2048)
            if random.random() < self.a.perdida:
                continue
            with self.lock:
                for linea in datos.decode(errors="replace").splitlines():
                    linea = linea.strip()
                    if not linea:
                        continue
                    r, cuerpo = self._revisar(linea) if self.clave else (1, linea)
                    if r == 1:
                        self.orin = origen
                        respuesta = self.procesar(cuerpo, True)
                    elif r == 0 and linea.split()[0].upper() in ("PING", "STATUS", "STOP"):
                        respuesta = self.procesar(linea, False)
                    else:
                        self.malas += 1
                        if time.monotonic() - self.t_rechazo < 0.1:
                            continue
                        self.t_rechazo = time.monotonic()
                        respuesta = f"{'ERR NUMERO' if r == -2 else 'ERR FIRMA'} ses={self.ses} ult={self.ult}"
                    if respuesta:
                        self._mandar(respuesta, origen)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--puerto", type=int, default=4210)
    p.add_argument("--v1", action="store_true", help="firmware anterior: no devuelve números")
    p.add_argument("--sin-giro", action="store_true",
                   help="v2 sin giro en el sitio (no anuncia \"rot\" ni acepta ROTL/ROTR)")
    p.add_argument("--estado", default="", help="escribe aquí {modo, vel} al cambiar (sim_lidar --motor)")
    p.add_argument("--motor-invertido", default="", help="izq, der o izq,der: gira al revés de lo mandado")
    p.add_argument("--hall-invertido", default="", help="izq, der o izq,der: el sensor cuenta al revés")
    p.add_argument("--hall-muerto", default="", help="izq, der o izq,der: el sensor no da pulsos")
    p.add_argument("--hall-fase-muerta", default="", help="lado:fase (p. ej. der:B o izq:A,der:B): esa fase del Hall queda en 1")
    p.add_argument("--sin-imu", action="store_true", help="sin MPU6050")
    p.add_argument("--en-aire", action="store_true", help="ruedas en el aire: el cuerpo no gira")
    p.add_argument("--retardo", type=float, default=2.0, help="ms de retardo de cada respuesta")
    p.add_argument("--jitter", type=float, default=1.0, help="ms de variación del retardo")
    p.add_argument("--perdida", type=float, default=0.0, help="probabilidad de perder un paquete (cada sentido)")
    p.add_argument("--clave", default="", help="clave de órdenes en hex (firmware v3: órdenes firmadas)")
    p.add_argument("--serie", default="", metavar="ENLACE",
                   help="por cable: crea una pseudo-terminal y el enlace ENLACE a ella (en vez de UDP)")
    try:
        sim = Simulador(p.parse_args())
        signal.signal(signal.SIGUSR1, sim.reiniciar)
        signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
        if sim.a.serie:
            sim.correr_serie(sim.a.serie)
        else:
            sim.correr()
    except KeyboardInterrupt:
        pass
