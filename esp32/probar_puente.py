#!/usr/bin/env python3
"""Prueba el puente Orin <-> ESP32 con la ESP32 simulada (no mueve nada ni necesita la placa).

Levanta simulador_esp32.py en 127.0.0.1:4210 y un robot_web.py de prueba en el puerto 6396
(ESP_IP=127.0.0.1; el servicio robot-web de verdad no se toca) y comprueba con tiempos medidos:
  1. conexión y medición del enlace (firmware v2: cada orden numerada)
  2. manejo con conexión HTTP persistente y parada por hombre muerto
  3. STOP pedido por la web y orden atrasada que llega después
  4. enlace caído -> las órdenes se rechazan; y vuelve solo
  5. enlace lento -> velocidad limitada
  6. firmware anterior (v1, sin números)
  7. pérdida de paquetes -> el STOP se repite hasta que llega
  8. giro en el sitio (ROTL/ROTR) solo si la placa lo anuncia; si no, el puente frena
  9. órdenes firmadas (firmware v3, red compartida): un tercero no mueve el robot (sin firma, con
     firma inventada o reenviando una orden grabada), lo que no es de confianza no alimenta la
     parada de seguridad, un STOP de cualquiera frena, la placa que arranca de nuevo se sigue
     sola, y con otra clave (o un firmware viejo) no hay enlace y se dice por qué
 10. por cable (USB aislado, el enlace del robot desde el 2026-12-09): la ESP32 simulada en una
     pseudo-terminal; maneja sin firmar aunque haya clave, mide el enlace, frena por hombre muerto,
     detecta el cable suelto y se reconecta sola; "auto" nunca toma el puerto del LIDAR
Uso:  python3 probar_puente.py
"""
import hashlib
import hmac
import http.client
import json
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(AQUI, "simulador_esp32.py")
WEB = os.path.join(AQUI, "..", "comandos", "robot_web.py")
PUERTO_WEB = 6396
resultados = []


def check(nombre, ok, detalle=""):
    resultados.append(ok)
    print(f"  {'✓' if ok else '✗'} {nombre}" + (f"  ({detalle})" if detalle else ""), flush=True)


class Sim:
    def __init__(self, *args):
        self.motor = []   # (t, "FWD 50")
        self.p = subprocess.Popen([sys.executable, SIM, *args], stdout=subprocess.PIPE, text=True)
        threading.Thread(target=self._leer, daemon=True).start()
        time.sleep(0.3)

    def _leer(self):
        for linea in self.p.stdout:
            if linea.startswith("MOTOR "):
                self.motor.append((time.monotonic(), linea[6:].strip()))

    def ultimo(self):
        return self.motor[-1][1] if self.motor else "STOP 0"

    def cuando(self, texto, desde):
        for t, m in self.motor:
            if t >= desde and m == texto:
                return t
        return None

    def parar(self):
        self.p.terminate()
        self.p.wait()


class Web:
    def __init__(self, clave="", transporte="wifi", puerto=""):
        # ESP_CLAVE_ORDENES siempre fijada: nunca la del robot.conf de verdad
        env = dict(os.environ, ROBOT_WEB_PUERTO=str(PUERTO_WEB), ESP_IP="127.0.0.1",
                   ESP_TRANSPORTE=transporte, ESP_CLAVE_ORDENES=clave)
        if puerto:
            env["ESP_PUERTO"] = puerto
        self.p = subprocess.Popen([sys.executable, WEB], env=env)
        self.c = http.client.HTTPConnection("127.0.0.1", PUERTO_WEB, timeout=3)
        for _ in range(100):
            if self.p.poll() is not None:
                sys.exit(f"robot_web.py de prueba se cerró al arrancar (código {self.p.returncode})")
            try:
                self.c.connect()
                return
            except OSError:
                self.c.close()
                time.sleep(0.1)
        sys.exit(f"robot_web.py de prueba no abrió el puerto {PUERTO_WEB} en 10 s")

    def pedir(self, metodo, ruta, datos=None):
        cuerpo = json.dumps(datos).encode() if datos is not None else None
        t = time.monotonic()
        self.c.request(metodo, ruta, body=cuerpo,
                       headers={"Content-Type": "application/json"} if cuerpo else {})
        r = self.c.getresponse()
        texto = r.read()
        return json.loads(texto), time.monotonic() - t

    def get(self, ruta):
        return self.pedir("GET", ruta)[0]

    def post(self, ruta, datos=None):
        return self.pedir("POST", ruta, datos or {})

    def parar(self):
        self.p.terminate()
        self.p.wait()


def esperar(cond, plazo, paso=0.02):
    t0 = time.monotonic()
    while time.monotonic() - t0 < plazo:
        if cond():
            return time.monotonic() - t0
        time.sleep(paso)
    return None


def manejar_durante(web, segundos, direccion="FWD", vel=50):
    tiempos, respuestas = [], []
    fin = time.monotonic() + segundos
    while time.monotonic() < fin:
        r, dt = web.post("/api/manejar", {"dir": direccion, "vel": vel})
        tiempos.append(dt)
        respuestas.append(r)
        time.sleep(0.1)
    return tiempos, respuestas


def main():
    print("Prueba del puente con la ESP32 simulada")
    sim = Sim()
    web = Web()
    try:
        # 1. conexión y medición
        print("1. Conexión y medición (firmware v2)")
        t = esperar(lambda: web.get("/api/motores")["conectada"], 3)
        check("la Orin encuentra la ESP32", t is not None, f"{t:.2f} s" if t else "no conectó")
        time.sleep(1.5)
        e = web.get("/api/enlace")
        check("mide cada orden (números devueltos)", e["mide_cada_orden"], e["firmware"])
        check("enlace ok", e["estado"] == "ok", e["estado"])
        check("ida y vuelta medida", (e["p95_ms"] or 999) < 50,
              f"p50 {e['p50_ms']} ms · p95 {e['p95_ms']} ms · {e['respuestas']} respuestas")

        # 2. manejo + conexión persistente + hombre muerto
        print("2. Manejo con conexión persistente")
        sock0 = web.c.sock
        tiempos, resp = manejar_durante(web, 1.0, "FWD", 50)
        check("la ESP32 recibió FWD 50", sim.cuando("FWD 50", 0) is not None, sim.ultimo())
        check("todas las órdenes aceptadas", all(r["ok"] for r in resp), f"{len(resp)} órdenes")
        check("respuesta HTTP < 100 ms", max(tiempos) < 0.1,
              f"máx {max(tiempos) * 1000:.1f} ms · media {sum(tiempos) / len(tiempos) * 1000:.1f} ms")
        check("misma conexión TCP (keep-alive)", web.c.sock is sock0)
        t_suelta = time.monotonic()
        t = esperar(lambda: sim.cuando("STOP 0", t_suelta) is not None, 1.5)
        check("hombre muerto: frena solo al dejar de mandar", t is not None and t < 0.6,
              f"{t:.2f} s" if t else "no frenó")

        # 3. STOP de la web + orden atrasada
        print("3. STOP pedido por la web")
        manejar_durante(web, 0.3, "LEFT", 40)
        t0 = time.monotonic()
        web.post("/api/parar")
        t = esperar(lambda: sim.cuando("STOP 0", t0) is not None, 1.0, 0.005)
        check("STOP llega", t is not None and t < 0.1, f"{t * 1000:.0f} ms" if t else "no llegó")
        r, _ = web.post("/api/manejar", {"dir": "LEFT", "vel": 40})
        time.sleep(0.15)
        check("orden atrasada tras STOP no arranca", sim.ultimo() == "STOP 0", sim.ultimo())

        # 4. enlace caído y vuelta
        print("4. Enlace caído")
        sim.parar()
        t = esperar(lambda: web.get("/api/enlace")["estado"] == "caido", 2)
        check("se detecta el corte en < 1 s", t is not None and t < 1.0, f"{t:.2f} s" if t else "no")
        r, _ = web.post("/api/manejar", {"dir": "FWD", "vel": 50})
        check("con el enlace caído la orden se rechaza", r["ok"] is False and r["enlace"] == "caido", str(r))
        sim = Sim()
        t = esperar(lambda: web.get("/api/enlace")["estado"] == "ok", 5)
        check("el enlace vuelve solo", t is not None, f"{t:.2f} s" if t else "no volvió")

        # 5. enlace lento
        print("5. Enlace lento (200 ms de retardo)")
        sim.parar()
        sim = Sim("--retardo", "200", "--jitter", "20")
        web.post("/api/enlace/reiniciar")
        t = esperar(lambda: web.get("/api/enlace")["estado"] == "lento", 6)
        check("se marca como lento", t is not None, f"{t:.2f} s" if t else web.get("/api/enlace")["estado"])
        manejar_durante(web, 0.6, "FWD", 80)
        check("velocidad limitada a 30 %", sim.cuando("FWD 30", 0) is not None, sim.ultimo())
        e = web.get("/api/enlace")
        check("la medición ve el retardo", 180 <= (e["p50_ms"] or 0) <= 300, f"p50 {e['p50_ms']} ms")
        time.sleep(0.8)

        # 6. firmware anterior
        print("6. Firmware anterior (v1)")
        sim.parar()
        sim = Sim("--v1")
        t = esperar(lambda: web.get("/api/motores")["conectada"]
                    and not web.get("/api/enlace")["mide_cada_orden"], 4)
        check("nota el firmware v1 y mide de otra forma", t is not None, f"{t:.2f} s" if t else "no")
        web.post("/api/enlace/reiniciar")
        time.sleep(1.5)
        e = web.get("/api/enlace")
        check("mide con un STATUS a la vez", e["respuestas"] >= 5 and e["estado"] == "ok",
              f"{e['respuestas']} respuestas · p95 {e['p95_ms']} ms · {e['estado']}")
        manejar_durante(web, 0.4, "REV", 35)
        check("maneja con el firmware v1", sim.cuando("REV 35", 0) is not None, sim.ultimo())
        time.sleep(0.8)

        # 7. pérdida de paquetes
        print("7. Pérdida de paquetes (30 % en cada sentido)")
        sim.parar()
        sim = Sim("--perdida", "0.3")
        esperar(lambda: web.get("/api/motores")["conectada"], 3)
        web.post("/api/enlace/reiniciar")
        manejar_durante(web, 1.2, "FWD", 40)
        se_movio = any(m.startswith("FWD") for _, m in sim.motor)
        t0 = time.monotonic()
        web.post("/api/parar")
        t = esperar(lambda: sim.cuando("STOP 0", t0) is not None, 1.5, 0.005)
        check("el STOP llega pese a la pérdida", se_movio and t is not None and t < 0.6,
              (f"{t * 1000:.0f} ms" if t else "no llegó") if se_movio else "no llegó a moverse")
        e = web.get("/api/enlace")
        check("la pérdida se mide", (e["perdida_pct"] or 0) > 20, f"{e['perdida_pct']} %")
        check("con pérdida el enlace no figura ok", e["estado"] != "ok", e["estado"])
        time.sleep(0.8)

        # 8. giro en el sitio
        print("8. Giro en el sitio (ROTL/ROTR)")
        sim.parar()
        sim = Sim()
        t = esperar(lambda: web.get("/api/enlace").get("gira_en_sitio") is True, 4)
        check("la placa anuncia el giro en el sitio", t is not None, f"{t:.2f} s" if t else "no")
        tiempos, resp = manejar_durante(web, 0.4, "ROTL", 30)
        check("ROTL llega a la ESP32", sim.cuando("ROTL 30", 0) is not None and all(r["ok"] for r in resp),
              sim.ultimo())
        web.post("/api/parar")
        time.sleep(0.8)
        sim.parar()
        sim = Sim("--sin-giro")
        t = esperar(lambda: web.get("/api/enlace").get("gira_en_sitio") is False
                    and web.get("/api/enlace")["estado"] == "ok", 6)   # tras cambiar de placa
        manejar_durante(web, 0.4, "FWD", 40)
        se_movio = sim.cuando("FWD 40", 0) is not None
        t0 = time.monotonic()
        r, _ = web.post("/api/manejar", {"dir": "ROTL", "vel": 30})
        t = esperar(lambda: sim.cuando("STOP 0", t0) is not None, 1.0, 0.005)
        check("sin giro en el sitio: ROTL no se manda y el robot frena",
              se_movio and r["ok"] is False and t is not None and t < 0.2 and sim.cuando("ROTL 30", 0) is None,
              (f"frenó en {t * 1000:.0f} ms" if t else "no frenó") if se_movio else "no llegó a moverse")

        # 9. órdenes firmadas
        print("9. Órdenes firmadas (firmware v3, red compartida)")
        sim.parar()
        web.parar()
        clave = os.urandom(32).hex()
        sim = Sim("--clave", clave)
        web = Web(clave)
        t = esperar(lambda: web.get("/api/motores")["conectada"], 4)
        e = web.get("/api/enlace")
        check("con clave: la encuentra, firma y el enlace queda ok",
              t is not None and e["firma"] and e["firma_sesion"] and e["estado"] == "ok",
              f"{t:.2f} s · {e['firmware']} · {e['estado']}" if t else "no conectó")
        tiempos, resp = manejar_durante(web, 0.6, "FWD", 45)
        check("las órdenes firmadas mueven el robot", sim.cuando("FWD 45", 0) is not None
              and all(r["ok"] for r in resp), sim.ultimo())
        web.post("/api/parar")
        esperar(lambda: sim.ultimo() == "STOP 0", 1)

        intruso = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        intruso.settimeout(0.5)

        def intruso_manda(texto, espera_respuesta=True):
            time.sleep(0.15)    # la placa contesta los rechazos como mucho cada 100 ms
            intruso.setblocking(False)
            try:                # respuestas viejas en cola (p. ej. a los STATUS de antes)
                while True:
                    intruso.recvfrom(4096)
            except BlockingIOError:
                pass
            intruso.settimeout(0.5)
            intruso.sendto(texto.encode(), ("127.0.0.1", 4210))
            if not espera_respuesta:
                return ""
            try:
                return intruso.recvfrom(2048)[0].decode()
            except socket.timeout:
                return ""

        def firmada(orden, numero):
            pong = intruso_manda("PING")
            ses = re.search(r"ses=([0-9a-f]{16})", pong).group(1)
            ult = int(re.search(r"ult=(\d+)", pong).group(1))
            texto = f"{orden} s{numero(ult)}"
            return f"{texto} f" + hmac.new(bytes.fromhex(clave), f"O {ses} {texto}".encode(),
                                           hashlib.sha256).hexdigest()[:16]

        r = intruso_manda("CTRL FWD 80")
        time.sleep(0.2)
        check("una orden sin firma de otro equipo no mueve el robot (ERR FIRMA)",
              sim.cuando("FWD 80", 0) is None and r.startswith("ERR FIRMA"), r[:30])
        r = intruso_manda("CTRL FWD 80 s99999999 f0123456789abcdef")
        time.sleep(0.2)
        check("… ni con una firma inventada", sim.cuando("FWD 80", 0) is None and r.startswith("ERR FIRMA"), r[:30])
        r = intruso_manda(firmada("CTRL FWD 80", lambda ult: ult))
        time.sleep(0.2)
        check("una orden firmada de verdad pero repetida (grabada y reenviada) no se obedece (ERR NUMERO)",
              sim.cuando("FWD 80", 0) is None and r.startswith("ERR NUMERO"), r[:30])

        web.parar()        # solo habla el "intruso", que esta vez tiene la clave (hace de Orin)
        t0 = time.monotonic()
        intruso_manda(firmada("CTRL FWD 33", lambda ult: ult + 1000))
        for _ in range(12):
            intruso.sendto(b"STATUS", ("127.0.0.1", 4210))
            time.sleep(0.1)
        t_mov, t_stop = sim.cuando("FWD 33", t0), sim.cuando("STOP 0", t0)
        check("STATUS sin firma no mantiene vivo el movimiento: frena solo a los 0.5 s",
              t_mov is not None and t_stop is not None and 0.4 < t_stop - t_mov < 0.8,
              f"frenó a los {t_stop - t_mov:.2f} s" if t_mov and t_stop else sim.ultimo())
        t0 = time.monotonic()
        intruso_manda(firmada("CTRL REV 33", lambda ult: ult + 1), espera_respuesta=False)
        time.sleep(0.15)
        t1 = time.monotonic()
        intruso.sendto(b"STOP", ("127.0.0.1", 4210))
        t = esperar(lambda: sim.cuando("STOP 0", t1) is not None, 1.0, 0.005)
        check("un STOP sin firma (de cualquiera) frena: frenar nunca es peligroso",
              sim.cuando("REV 33", t0) is not None and t is not None and t < 0.1,
              f"{t * 1000:.0f} ms" if t else "no frenó")
        intruso.close()

        web = Web(clave)
        esperar(lambda: web.get("/api/enlace")["estado"] == "ok", 4)
        sim.p.send_signal(signal.SIGUSR1)       # la placa se reinicia: sesión nueva
        t0 = time.monotonic()
        t = esperar(lambda: web.post("/api/manejar", {"dir": "FWD", "vel": 25})[0]["ok"]
                    and sim.cuando("FWD 25", t0) is not None, 3, 0.1)
        check("la placa arranca de nuevo (sesión nueva): la Orin lo nota y sigue sola en < 1.5 s",
              t is not None and t < 1.5, f"{t:.2f} s" if t else "no siguió")
        web.post("/api/parar")
        time.sleep(0.5)

        web.parar()
        web = Web(os.urandom(32).hex())         # otra clave
        t = esperar(lambda: "clave" in web.get("/api/motores").get("error", ""), 4)
        t0 = time.monotonic()
        r, _ = web.post("/api/manejar", {"dir": "FWD", "vel": 50})
        time.sleep(0.3)
        check("con otra clave: no hay enlace, no se mueve y dice que la clave no coincide",
              t is not None and r["ok"] is False and sim.cuando("FWD 50", t0) is None,
              web.get("/api/motores").get("error", "")[:70])
        web.parar()
        sim.parar()
        sim = Sim()                             # firmware v2, sin firma
        web = Web(clave)
        t = esperar(lambda: "firmware viejo" in web.get("/api/motores").get("error", ""), 4)
        check("con un firmware sin firma (v2) y clave en la Orin: no hay enlace y lo dice",
              t is not None and not web.get("/api/motores")["conectada"], web.get("/api/motores").get("error", "")[:70])

        # 10. por cable
        print("10. Por cable (USB aislado, sin WiFi)")
        web.parar()
        sim.parar()
        enlace = f"/tmp/esp_sim_cable_{os.getpid()}"
        sim = Sim("--serie", enlace)
        web = Web(os.urandom(32).hex(), "cable", enlace)   # con clave: por cable igual no se firma
        t = esperar(lambda: web.get("/api/motores")["conectada"], 4)
        m = web.get("/api/motores")
        check("conecta por cable (sin firmar aunque haya clave)", t is not None and (m.get("puerto") or "").startswith("cable"),
              f"{t:.2f} s · {m.get('puerto')}" if t else m.get("error", ""))
        web.post("/api/enlace/reiniciar")
        time.sleep(1.5)
        e = web.get("/api/enlace")
        check("enlace ok y rápido por cable", e["estado"] == "ok" and (e["p95_ms"] or 999) < 20,
              f"p50 {e['p50_ms']} ms · p95 {e['p95_ms']} ms · {e['respuestas']} respuestas")
        tiempos, resp = manejar_durante(web, 0.8, "FWD", 50)
        check("maneja por cable", sim.cuando("FWD 50", 0) is not None and all(r["ok"] for r in resp), sim.ultimo())
        t_suelta = time.monotonic()
        t = esperar(lambda: sim.cuando("STOP 0", t_suelta) is not None, 1.5)
        check("hombre muerto por cable", t is not None and t < 0.6, f"{t:.2f} s" if t else "no frenó")
        manejar_durante(web, 0.3, "RIGHT", 40)
        t0 = time.monotonic()
        web.post("/api/parar")
        t = esperar(lambda: sim.cuando("STOP 0", t0) is not None, 1.0, 0.002)
        check("STOP por cable en < 50 ms", t is not None and t < 0.05, f"{t * 1000:.0f} ms" if t else "no llegó")
        sim.parar()                                         # se suelta el cable
        t = esperar(lambda: web.get("/api/enlace")["estado"] == "caido", 2)
        r, _ = web.post("/api/manejar", {"dir": "FWD", "vel": 50})
        check("cable suelto: se detecta en < 1 s y no deja mover", t is not None and t < 1.0 and r["ok"] is False,
              f"{t:.2f} s" if t else "no lo notó")
        sim = Sim("--serie", enlace)                        # se vuelve a conectar
        t = esperar(lambda: web.get("/api/enlace")["estado"] == "ok", 5)
        check("se reconecta sola al volver el cable", t is not None, f"{t:.2f} s" if t else "no volvió")

        sys.path.insert(0, os.path.join(AQUI, "..", "comandos"))
        import glob as glob_mod
        import esp32_puente
        falsos = ["/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
                  "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
                  "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AA:BB-if00",
                  "/dev/ttyACM0", "/dev/ttyUSB0"]
        original = glob_mod.glob
        try:
            esp32_puente.glob.glob = lambda patron: [f for f in falsos if f.startswith(patron.rstrip("*"))]
            elegidos = esp32_puente.puertos_esp32()
        finally:
            esp32_puente.glob.glob = original
        check("«auto» solo toma puertos by-id de la ESP32, nunca el LIDAR ni /dev/tty* a ciegas",
              elegidos == falsos[1:3], ", ".join(os.path.basename(x) for x in elegidos))
    finally:
        sim.parar()
        web.parar()
    bien = sum(resultados)
    print(f"\nResultado: {bien}/{len(resultados)} comprobaciones bien")
    return 0 if bien == len(resultados) else 1


if __name__ == "__main__":
    sys.exit(main())
