#!/usr/bin/env python3
"""Prueba el modo calibración (pestaña CALIBRAR de la web) sin el robot ni la placa.

Levanta esp32/simulador_esp32.py (con fallas de montaje simuladas) y un robot_web.py de prueba en
el puerto 6396 con su propio robot.conf (ROBOT_CONF) y su propia carpeta compartida
(PANEL_SLAM_DIR). El robot-web de verdad, ~/.config/robot_delivery/robot.conf y su
calibracion.json no se tocan.
  1. diagnóstico de ruedas y veredicto del enlace (sin red): cada falla da su arreglo
  2. medidas: se escriben bien en robot.conf; texto, fuera de rango o inyección: rechazados y el
     archivo queda igual
  3. ruedas en el simulador: normal, motor invertido, sensor invertido, sensor muerto y sin
     estar en el aire
  4. IMU con y sin MPU6050
  5. enlace: rápido (cumple), lento (justo) y muy lento (no cumple)
  6. seguridad: sin confirmar «en el aire» no mueve; STOP de una persona corta la prueba y el
     motor frena; no deja EXPLORAR ni otra prueba a la vez
Uso:  python3 comandos/probar_calibracion.py
"""
import http.client
import json
import os
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
import calibracion as cal  # noqa: E402

SIM = os.path.join(AQUI, "..", "esp32", "simulador_esp32.py")
WEB = os.path.join(AQUI, "robot_web.py")
PUERTO_WEB = 6396
CLAVE = os.urandom(32).hex()   # órdenes firmadas (firmware v3), nunca la del robot.conf de verdad
resultados = []
CONF_PRUEBA = """# robot.conf de prueba (probar_calibracion.py)
PUERTO_WEB=6396
IFACE_WIFI=wlan_prueba
AP_CON=Hotspot_prueba
AP_SSID=Prueba
ESP_TRANSPORTE=wifi
LIDAR_X=0.05
"""


def check(nombre, ok, detalle=""):
    resultados.append(bool(ok))
    print(f"  {'✓' if ok else '✗'} {nombre}" + (f"  ({detalle})" if detalle else ""), flush=True)


class Sim:
    def __init__(self, *args):
        self.motor = []   # (t, "FWD 20")
        self.p = subprocess.Popen([sys.executable, SIM, "--clave", CLAVE, *args], stdout=subprocess.PIPE, text=True)
        threading.Thread(target=self._leer, daemon=True).start()
        time.sleep(0.3)

    def _leer(self):
        for linea in self.p.stdout:
            if linea.startswith("MOTOR "):
                self.motor.append((time.monotonic(), linea[6:].strip()))

    def despues(self, t):
        return [m for tt, m in self.motor if tt >= t]

    def cuando(self, texto, desde):
        return next((t for t, m in self.motor if t >= desde and m.startswith(texto)), None)

    def parar(self):
        self.p.terminate()
        self.p.wait()


class Web:
    def __init__(self, carpeta):
        self.conf = os.path.join(carpeta, "robot.conf")
        env = dict(os.environ, ROBOT_WEB_PUERTO=str(PUERTO_WEB), ESP_IP="127.0.0.1", ESP_TRANSPORTE="wifi",
                   ROBOT_CONF=self.conf, PANEL_SLAM_DIR=os.path.join(carpeta, "shm"), ESP_CLAVE_ORDENES=CLAVE)
        self.p = subprocess.Popen([sys.executable, WEB], env=env)
        for _ in range(100):
            if self.p.poll() is not None:
                sys.exit(f"robot_web.py de prueba se cerró al arrancar (código {self.p.returncode})")
            try:
                http.client.HTTPConnection("127.0.0.1", PUERTO_WEB, timeout=2).connect()
                break
            except OSError:
                time.sleep(0.1)
        else:
            sys.exit(f"robot_web.py de prueba no abrió el puerto {PUERTO_WEB} en 10 s")
        # que el puente encuentre la ESP32 simulada y sepa si gira en el sitio
        esperar(lambda: self.get("/api/motores").get("conectada"), 5)
        time.sleep(0.3)

    def pedir(self, metodo, ruta, datos=None, plazo=30):
        c = http.client.HTTPConnection("127.0.0.1", PUERTO_WEB, timeout=plazo)
        cuerpo = json.dumps(datos).encode() if datos is not None else None
        c.request(metodo, ruta, body=cuerpo, headers={"Content-Type": "application/json"} if cuerpo else {})
        r = c.getresponse()
        texto = r.read()
        c.close()
        return r.status, (json.loads(texto) if texto[:1] in (b"{", b"[") else {})

    def get(self, ruta):
        return self.pedir("GET", ruta)[1]

    def post(self, ruta, datos=None):
        return self.pedir("POST", ruta, datos if datos is not None else {})[1]

    def parar(self):
        self.p.terminate()
        self.p.wait()


def esperar(cond, plazo, paso=0.05):
    t0 = time.monotonic()
    while time.monotonic() - t0 < plazo:
        if cond():
            return True
        time.sleep(paso)
    return False


class Escenario:
    """Simulador con unas fallas + web de prueba con su carpeta (robot.conf y calibracion.json)."""

    def __init__(self, *args_sim):
        self.carpeta = tempfile.mkdtemp(prefix="probar_calibracion_")
        with open(os.path.join(self.carpeta, "robot.conf"), "w") as f:
            f.write(CONF_PRUEBA)
        os.chmod(os.path.join(self.carpeta, "robot.conf"), 0o600)
        self.sim = Sim(*args_sim)
        self.web = Web(self.carpeta)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.web.parar()
        self.sim.parar()
        shutil.rmtree(self.carpeta, ignore_errors=True)


def medir_ruedas(web):
    return web.pedir("POST", "/api/calibracion/ruedas", {"fase": "medir", "en_el_aire": True}, plazo=30)[1]


# ---------------------------------------------------------------- 1. lógica sin red
def medida(fwd, rev=None, rotl=None, yaw=0.0):
    rev = rev or (-fwd[0], -fwd[1])
    pr = {"FWD": {"izq": fwd[0], "der": fwd[1]}, "REV": {"izq": rev[0], "der": rev[1]}}
    if rotl is not None:
        pr["ROTL"] = {"izq": rotl[0], "der": rotl[1]}
    return {"pruebas": pr, "yaw_cambio": yaw}


def prueba_logica():
    print("1. Diagnóstico de ruedas y veredicto del enlace (sin red)")
    fw = cal.constantes_firmware()
    check("lee DIR_*_AVANZAR e INVERTIR_HALL_* del firmware", len(fw) == 4, fw)
    const = {"DIR_IZQ_AVANZAR": "LOW", "DIR_DER_AVANZAR": "HIGH",
             "INVERTIR_HALL_IZQ": "true", "INVERTIR_HALL_DER": "false"}
    AD, AT, QU = "adelante", "atras", "quieta"
    casos = [
        ("todo bien", medida((150, 148), rotl=(-180, 175)), {"izq": AD, "der": AD}, "ok", []),
        ("motor izquierdo al revés", medida((-150, 148)), {"izq": AT, "der": AD}, "mal",
         ["DIR_IZQ_AVANZAR: LOW → HIGH"]),
        ("sensor derecho al revés", medida((150, -148)), {"izq": AD, "der": AD}, "mal",
         ["INVERTIR_HALL_DER: false → true"]),
        ("motor y sensor izquierdos al revés", medida((150, 148)), {"izq": AT, "der": AD}, "mal",
         ["DIR_IZQ_AVANZAR: LOW → HIGH", "INVERTIR_HALL_IZQ: true → false"]),
        ("sensor derecho muerto", medida((150, 0)), {"izq": AD, "der": AD}, "mal", []),
        ("rueda derecha quieta", medida((150, 0)), {"izq": AD, "der": QU}, "mal", []),
        ("una rueda cuenta mucho menos", medida((150, 60)), {"izq": AD, "der": AD}, "aviso", []),
        ("el cuerpo giró (no estaba en el aire)", medida((150, 148), yaw=40.0), {"izq": AD, "der": AD},
         "aviso", []),
        ("giro en el sitio al revés", medida((150, 148), rotl=(180, -175)), {"izq": AD, "der": AD}, "aviso", []),
    ]
    for nombre, m, vio, nivel, cambios in casos:
        d = cal.diagnosticar_ruedas(m, vio, const)
        check(f"ruedas: {nombre} → {nivel}" + (f" ({'; '.join(cambios)})" if cambios else ""),
              d["nivel"] == nivel and d["cambios"] == cambios,
              "" if d["nivel"] == nivel and d["cambios"] == cambios else f"{d['nivel']} {d['cambios']}: {d['texto']}")
    try:
        cal.diagnosticar_ruedas(medida((150, 148)), {"izq": "adelante"}, const)
        check("ruedas: sin decir cómo giró cada una → error", False)
    except ValueError:
        check("ruedas: sin decir cómo giró cada una → error", True)

    lim = {"lento_ms": 150, "caido_ms": 800, "perdida_pct": 5, "vel_max_lento": 30}
    base = {"respuestas": 300, "p50_ms": 8, "p95_ms": 20, "max_ms": 60, "perdida_pct": 0,
            "mayor_corte_ms": 0, "limites": lim}
    for nombre, cambio, peor, nivel in (
            ("rápido", {}, "ok", "ok"),
            ("p95 de 300 ms", {"p95_ms": 300, "max_ms": 600}, "lento", "aviso"),
            ("pérdida 8 %", {"perdida_pct": 8}, "ok", "aviso"),
            ("una respuesta de 1.2 s", {"max_ms": 1200}, "ok", "mal"),
            ("corte de 0.9 s", {"mayor_corte_ms": 900}, "ok", "mal"),
            ("se cayó un momento", {}, "caido", "mal"),
            ("sin respuestas", {"respuestas": 0, "p95_ms": None, "max_ms": None}, "caido", "mal")):
        n, texto = cal.veredicto_enlace(dict(base, **cambio), peor)
        check(f"enlace: {nombre} → {nivel}", n == nivel, texto[:70])


# ---------------------------------------------------------------- 2. medidas en robot.conf
def prueba_medidas():
    print("2. Medidas en robot.conf (solo números posibles)")
    carpeta = tempfile.mkdtemp(prefix="probar_medidas_")
    try:
        conf = os.path.join(carpeta, "robot.conf")
        with open(conf, "w") as f:
            f.write(CONF_PRUEBA)
        os.chmod(conf, 0o600)
        c = cal.Calibracion(puente=None, conf=conf)
        m = c.medidas()
        check("sin anotar: valores de fábrica; LIDAR_X anotado", not m["ROBOT_ANCHO"]["anotada"]
              and m["ROBOT_ANCHO"]["valor"] == 0.50 and m["LIDAR_X"]["anotada"] and m["LIDAR_X"]["valor"] == 0.05)
        c.guardar_medidas({"ROBOT_ANCHO": "0.48", "ROBOT_LARGO": 0.6, "ROBOT_ENTRE_RUEDAS": 0.42,
                           "LIDAR_X": -0.1, "LIDAR_GIRO_GRADOS": 180})
        texto = open(conf).read()
        conf_bash = subprocess.run(["bash", "-c", f"set -e; source '{conf}'; echo $ROBOT_ANCHO $LIDAR_X $AP_SSID"],
                                   capture_output=True, text=True)
        check("se escriben y bash las lee", conf_bash.stdout.split() == ["0.48", "-0.1", "Prueba"],
              conf_bash.stdout.strip() or conf_bash.stderr.strip())
        check("lo demás de robot.conf queda igual y LIDAR_X se cambia en su línea",
              all(l in texto for l in CONF_PRUEBA.splitlines() if not l.startswith("LIDAR_X"))
              and texto.count("LIDAR_X=") == 1)
        check("los permisos de robot.conf siguen en 600", stat.S_IMODE(os.stat(conf).st_mode) == 0o600,
              oct(stat.S_IMODE(os.stat(conf).st_mode)))
        antes = open(conf).read()
        malas = [({"ROBOT_ANCHO": "0.5; rm -rf ~"}, "texto con orden"), ({"ROBOT_ANCHO": "$(reboot)"}, "sustitución"),
                 ({"ROBOT_ANCHO": "1e400"}, "infinito"), ({"ROBOT_ANCHO": "nan"}, "nan"),
                 ({"ROBOT_ANCHO": True}, "booleano"), ({"ROBOT_ANCHO": [0.5]}, "lista"),
                 ({"ROBOT_ANCHO": 3.0}, "fuera de rango"), ({"PATH": "0.5"}, "clave desconocida"),
                 ({"ROBOT_ENTRE_RUEDAS": 0.9}, "entre ruedas > ancho"), ({}, "vacío"), (None, "nada")]
        for datos, nombre in malas:
            try:
                c.guardar_medidas(datos)
                check(f"rechaza {nombre}", False, "lo aceptó")
            except ValueError as e:
                check(f"rechaza {nombre}", open(conf).read() == antes, str(e))
    finally:
        shutil.rmtree(carpeta, ignore_errors=True)


# ---------------------------------------------------------------- 3 a 6. con el simulador y la web
def prueba_ruedas():
    print("3. Ruedas con la ESP32 simulada (ruedas en el aire)")
    AD = "adelante"
    escenarios = [
        ("todo bien", ["--en-aire"], {"izq": AD, "der": AD}, "ok", [], "A"),
        ("motor izquierdo al revés", ["--en-aire", "--motor-invertido", "izq"], {"izq": "atras", "der": AD},
         "mal", ["DIR_IZQ_AVANZAR"], "DF"),
        ("sensor derecho al revés", ["--en-aire", "--hall-invertido", "der"], {"izq": AD, "der": AD},
         "mal", ["INVERTIR_HALL_DER"], "DF"),
        ("sensor izquierdo muerto", ["--en-aire", "--hall-muerto", "izq"], {"izq": AD, "der": AD}, "mal", [], "F"),
        ("no estaba en el aire (la IMU marcó giro)", [], {"izq": AD, "der": AD}, "aviso", [], "A"),
        # la falla del 2026-12-11: una fase del Hall derecho fija en 1 (los pulsos del simulador no cambian)
        ("fase B del Hall derecho muerta", ["--en-aire", "--hall-fase-muerta", "der:B"], {"izq": AD, "der": AD},
         "ok", [], "F"),
    ]
    for nombre, args, vio, nivel, cambios, notas in escenarios:
        with Escenario(*args) as e:
            t0 = time.monotonic()
            r = medir_ruedas(e.web)
            dur = time.monotonic() - t0
            if not r.get("ok"):
                check(f"{nombre}: la prueba corre", False, r.get("error"))
                continue
            pr = r["medida"]["pruebas"]
            movs = [m.split()[0] for m in e.sim.despues(t0)]
            vel_max = max((int(m.split()[1]) for m in e.sim.despues(t0)), default=0)
            check(f"{nombre}: adelante, atrás y giro en el sitio, al {vel_max} %, en {dur:.1f} s",
                  movs[:6] == ["FWD", "STOP", "REV", "STOP", "ROTL", "STOP"] and vel_max <= 20
                  and e.sim.despues(t0)[-1] == "STOP 0", " ".join(movs))
            cal_ = r["medida"].get("calificacion") or {}
            fase_ok = "fase B" not in nombre or "fase B del Hall (IO12)" in cal_.get("texto", "")
            check(f"{nombre}: nota {cal_.get('nota')} (se espera {' o '.join(notas)})",
                  cal_.get("nota") in notas and fase_ok, cal_.get("texto", "")[:150])
            d = e.web.post("/api/calibracion/ruedas", {"fase": "veredicto", "vio": vio})
            ok = d.get("nivel") == nivel and all(any(c in x for x in d.get("cambios", [])) for c in cambios)
            check(f"{nombre}: diagnóstico {nivel}" + (f" ({', '.join(cambios)})" if cambios else ""), ok,
                  f"FWD {pr['FWD']} · " + d.get("texto", d.get("error", ""))[:150])
            guardado = json.load(open(os.path.join(e.carpeta, "calibracion.json")))
            check(f"{nombre}: queda en calibracion.json", guardado.get("ruedas", {}).get("nivel") == nivel)
            check(f"{nombre}: la nota queda en calibracion.json",
                  (guardado.get("ruedas_nota", {}).get("detalle") or {}).get("nota") == cal_.get("nota"))


def prueba_imu():
    print("4. IMU")
    for nombre, args, nivel in (("con MPU6050", ["--en-aire"], "ok"), ("sin MPU6050", ["--sin-imu"], "mal")):
        with Escenario(*args) as e:
            r = e.web.post("/api/calibracion/imu")
            res = r.get("resultado") or {}
            check(f"{nombre} → {nivel}", r.get("ok") and res.get("nivel") == nivel,
                  res.get("texto", r.get("error", ""))[:90])


def prueba_enlace():
    print("5. Enlace (medición de 6 s; la de la página dura 30 s)")
    for nombre, args, nivel in (("rápido (2 ms)", [], "ok"),
                                ("lento (220 ms ± 40)", ["--retardo", "220", "--jitter", "40"], "aviso"),
                                ("muy lento (1.3 s)", ["--retardo", "1300", "--jitter", "50"], "mal")):
        with Escenario(*args) as e:
            r = e.web.post("/api/calibracion/enlace", {"segundos": 6})
            otra = e.web.post("/api/calibracion/enlace", {"segundos": 6})
            vistos = []
            terminado = esperar(lambda: (vistos.append(e.web.get("/api/calibracion/enlace"))
                                         or not vistos[-1]["midiendo"]), 15, paso=0.5)
            res = (vistos[-1] if vistos else {}).get("resultado") or {}
            check(f"{nombre} → {nivel}", r.get("ok") and terminado and res.get("nivel") == nivel,
                  res.get("texto", "")[:110])
            if nivel == "ok":
                check("no deja medir dos veces a la vez", otra.get("ok") is False, otra.get("error"))
                check("la página ve el avance", any(v.get("midiendo") and v.get("transcurrido_s") for v in vistos))


def prueba_seguridad():
    print("6. Seguridad")
    with Escenario("--en-aire") as e:
        t0 = time.monotonic()
        r = e.web.post("/api/calibracion/ruedas", {"fase": "medir"})
        time.sleep(0.4)
        check("sin confirmar «ruedas en el aire» no mueve", r.get("ok") is False and not e.sim.despues(t0),
              r.get("error"))

        res = {}
        hilo = threading.Thread(target=lambda: res.update(medir_ruedas(e.web)))
        hilo.start()
        esperar(lambda: any(m.startswith("FWD") for m in e.sim.despues(t0)), 3)
        otra = e.web.post("/api/calibracion/imu")
        check("no deja otra prueba a la vez", otra.get("ok") is False, otra.get("error"))
        expl = e.web.post("/api/agente", {"accion": "explorar"})
        check("no deja EXPLORAR durante la prueba", expl.get("ok") is False, expl.get("error"))
        hilo.join(10)
        check("EXPLORAR (orden de una persona) cortó la prueba", res.get("ok") is False
              and "detenida" in res.get("error", ""), res.get("error"))

        time.sleep(0.5)
        res.clear()
        t1 = time.monotonic()
        hilo = threading.Thread(target=lambda: res.update(medir_ruedas(e.web)))
        hilo.start()
        esperar(lambda: any(m.startswith("REV") for m in e.sim.despues(t1)), 6)
        t_stop = time.monotonic()
        e.web.post("/api/parar")
        hilo.join(10)
        t_motor = e.sim.cuando("STOP", t_stop)
        despues = [m for m in e.sim.despues(t_stop) if not m.startswith("STOP")]
        check("STOP de una persona corta la prueba", res.get("ok") is False and "detenida" in res.get("error", ""),
              res.get("error"))
        check("el motor frena enseguida y no vuelve a arrancar",
              t_motor is not None and t_motor - t_stop < 0.3 and not despues,
              f"frenó a los {(t_motor - t_stop) * 1000:.0f} ms" if t_motor else "no frenó")

        res.clear()
        t2 = time.monotonic()
        hilo = threading.Thread(target=lambda: res.update(medir_ruedas(e.web)))
        hilo.start()
        esperar(lambda: any(m.startswith("FWD") for m in e.sim.despues(t2)), 3)
        t_tecla = time.monotonic()
        e.web.post("/api/manejar", {"dir": "LEFT", "vel": 30})   # una persona maneja: manda ella
        e.web.post("/api/parar")
        hilo.join(10)
        check("manejar a mano también corta la prueba", res.get("ok") is False, res.get("error"))
        check("después del corte la prueba no mueve más",
              not [m for m in e.sim.despues(t_tecla + 0.4) if not m.startswith("STOP")])

        mal = e.web.pedir("POST", "/api/calibracion/medidas", {"medidas": {"ROBOT_ANCHO": "0.5;reboot"}})
        check("una medida mala da su error (no «orden inválida»)", mal[0] == 200 and mal[1].get("ok") is False
              and "número" in mal[1].get("error", ""), mal[1].get("error"))
        bien = e.web.post("/api/calibracion/medidas", {"medidas": {"ROBOT_ANCHO": 0.52, "ROBOT_ENTRE_RUEDAS": 0.41}})
        check("guardar medidas por la web", bien.get("ok") and bien["medidas"]["ROBOT_ANCHO"]["valor"] == 0.52
              and "ROBOT_ANCHO=0.52" in open(e.web.conf).read())

        resumen = e.web.get("/api/calibracion")
        rev = resumen.get("revision") or []
        check("la revisión trae los puntos de `calibration`",
              len(rev) >= 8 and all(i["estado"] in ("ok", "ojo", "no") for i in rev)
              and any(i["nombre"] == "ESP32" and i["estado"] == "ok" for i in rev),
              f"{len(rev)} puntos; ESP32: {next((i['detalle'] for i in rev if i['nombre'] == 'ESP32'), '?')}")
        check("el resumen dice lo que falta", resumen.get("listo") is False and resumen.get("faltan"),
              " · ".join(resumen.get("faltan", [])))
        s404, _ = e.web.pedir("POST", "/api/calibracion/otra", {})
        check("una prueba desconocida da 404", s404 == 404)


def main():
    print("Prueba del modo calibración (ESP32 simulada, web de prueba en el 6396)")
    prueba_logica()
    prueba_medidas()
    prueba_ruedas()
    prueba_imu()
    prueba_enlace()
    prueba_seguridad()
    bien = sum(resultados)
    print(f"\n{bien}/{len(resultados)} pruebas bien")
    sys.exit(0 if bien == len(resultados) else 1)


if __name__ == "__main__":
    main()
