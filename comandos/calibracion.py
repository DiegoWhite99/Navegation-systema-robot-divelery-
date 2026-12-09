"""Modo calibración del Robot Delivery: la pestaña CALIBRAR de la web (la sirve robot_web.py).

Lo que mueve el robot lo hace con las ruedas en el aire, despacio (20 %) y poco rato (1.5 s por
movimiento), por el mismo puente que la web (esp32_puente.py): siguen todas las capas de seguridad
(cada orden vale 0.35 s en el puente y la ESP32 frena sola a los 0.5 s sin órdenes), y cualquier
orden de una persona (STOP, una tecla, cambiar de ventana) corta la prueba al instante (cortar()).

  revision()                  la misma revisión que el comando `calibration` (solo mira)
  medidas() / guardar_medidas()   medidas del robot en robot.conf (las usa el agente de Explorar)
  probar_ruedas()             adelante, atrás y giro en el sitio: cuánto contó el sensor de cada rueda
  veredicto_ruedas(vio)       con lo que la persona vio girar: qué está bien y qué cambiar en el firmware
  probar_imu()                la recalibra con el robot quieto y revisa que responda
  medir_enlace()              mide el enlace con la ESP32 (en un hilo) y da el veredicto (meta < 1 s)
Los resultados quedan en calibracion.json, junto a robot.conf.
"""
import json
import math
import os
import re
import subprocess
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
CALIBRATION = os.path.join(AQUI, "calibration")
FIRMWARE = os.path.join(os.path.dirname(AQUI), "esp32", "robot_motores", "robot_motores.ino")

# Medidas del robot en robot.conf: (por defecto, mínimo, máximo, nombre). Los valores por defecto
# son los que supone navegacion/agente.py si no están anotadas.
MEDIDAS = {
    "ROBOT_ANCHO": (0.50, 0.20, 1.50, "Ancho del robot (m)"),
    "ROBOT_LARGO": (0.55, 0.20, 1.50, "Largo del robot (m)"),
    "ROBOT_ENTRE_RUEDAS": (0.40, 0.10, 1.20, "Entre las ruedas (m)"),
    "LIDAR_X": (0.0, -0.80, 0.80, "LIDAR adelante del centro (m)"),
    "LIDAR_GIRO_GRADOS": (0.0, -180.0, 180.0, "Giro del LIDAR (grados)"),
}
VEL_PRUEBA = 20            # % en las pruebas con las ruedas en el aire (se acepta de 10 a 35)
T_MOVER_S = 1.5            # s de cada movimiento de la prueba de ruedas
T_GIRO_S = 1.2             # s del giro en el sitio
UMBRAL_PULSOS = 10         # menos que esto: la rueda no se movió o su sensor no contó
YAW_MAX_EN_AIRE = 10.0     # grados: con las ruedas en el aire el cuerpo no gira
ORDEN_ENLACE = {"ok": 0, "lento": 1, "caido": 2}
NIVELES = ("ok", "aviso", "mal")
LADOS = {"izq": ("izquierda", "IZQ", "IO8, IO9 e IO10"), "der": ("derecha", "DER", "IO11, IO12 e IO13")}
OPUESTO = {"LOW": "HIGH", "HIGH": "LOW", "true": "false", "false": "true"}
CARGAR = "cd ~/Documents/ROS/esp32 && ./cargar_esp32.sh wifi   (con el robot detenido)"


def leer_conf(ruta):
    datos = {}
    try:
        with open(ruta, encoding="utf-8") as f:
            for linea in f:
                linea = linea.strip()
                if "=" in linea and not linea.startswith("#"):
                    k, v = linea.split("=", 1)
                    datos[k.strip()] = v.strip().strip('"').strip("'")
    except OSError:
        pass
    return datos


def escribir_atomico(ruta, texto):
    """Escribe con .tmp + os.replace (otro proceso puede leerlo en cualquier momento) y conserva
    los permisos del archivo anterior (robot.conf tiene la clave del hotspot)."""
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    tmp = ruta + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(texto)
        f.flush()
        os.fsync(f.fileno())
    try:
        os.chmod(tmp, os.stat(ruta).st_mode & 0o7777)
    except OSError:
        os.chmod(tmp, 0o600)
    os.replace(tmp, ruta)


def peor(*niveles):
    return max(niveles, key=NIVELES.index)


def veredicto_enlace(e, peor_estado):
    """Las mismas reglas que comandos/prueba_enlace: (nivel, texto)."""
    lim = e.get("limites") or {}
    lento_ms, caido_ms = lim.get("lento_ms", 150), lim.get("caido_ms", 800)
    maxima, corte = e.get("max_ms") or 0, e.get("mayor_corte_ms") or 0
    if not e.get("respuestas") or maxima >= 1000 or corte >= caido_ms or peor_estado == "caido":
        return "mal", ("NO CUMPLE: hubo respuestas de 1 s o más, o el enlace se cayó. El robot igual queda "
                       "seguro (la ESP32 frena sola a los 0.5 s sin órdenes y la Orin no deja mover con el "
                       "enlace caído): revisa la señal y la red.")
    p95 = e.get("p95_ms") or 0
    perdida = e.get("perdida_pct") or 0
    if peor_estado == "lento" or p95 > lento_ms or perdida > lim.get("perdida_pct", 5):
        return "aviso", (f"CUMPLE JUSTO: todo llegó en menos de 1 s (la más lenta: {maxima:.0f} ms), pero hubo "
                         f"momentos lentos (p95 {p95:.0f} ms, pérdida {perdida:g} %): en ellos la velocidad se "
                         f"limita al {lim.get('vel_max_lento', 30)} %.")
    return "ok", (f"CUMPLE: toda respuesta llegó en menos de 1 s (la más lenta: {maxima:.0f} ms; el 95 % en "
                  f"{p95:.0f} ms o menos).")


def constantes_firmware(ruta=FIRMWARE):
    """Valores actuales de DIR_*_AVANZAR e INVERTIR_HALL_* en el firmware (para decir qué cambiar)."""
    try:
        with open(ruta, encoding="utf-8") as f:
            texto = f.read()
    except OSError:
        return {}
    return {m.group(1): m.group(2) for m in re.finditer(
        r"const\s+bool\s+(DIR_(?:IZQ|DER)_AVANZAR|INVERTIR_HALL_(?:IZQ|DER))\s*=\s*(LOW|HIGH|true|false)\s*;",
        texto)}


def _signo(pulsos):
    return 0 if abs(pulsos) < UMBRAL_PULSOS else (1 if pulsos > 0 else -1)


def _pulsos(n):
    return f"{n:+d} pulsos" if n else "0 pulsos"


def diagnosticar_ruedas(medida, vio, constantes=None):
    """medida: lo de probar_ruedas(); vio: {"izq"|"der": "adelante"|"atras"|"quieta"} = cómo vio la
    persona girar cada rueda con ADELANTE. El sensor Hall cuenta según gira de verdad (firmware:
    tabla de transiciones), así que con las dos cosas se sabe si está al revés el motor
    (DIR_*_AVANZAR), el sensor (INVERTIR_HALL_*) o los dos. Devuelve nivel, texto, ruedas y cambios."""
    if not isinstance(vio, dict) or any(vio.get(l) not in ("adelante", "atras", "quieta") for l in LADOS):
        raise ValueError("falta cómo giró cada rueda (adelante, atras o quieta)")
    constantes = constantes_firmware() if constantes is None else constantes
    pr = medida["pruebas"]
    ruedas, cambios, nivel = {}, [], "ok"
    for lado, (nombre, suf, pines) in LADOS.items():
        d = pr["FWD"][lado]
        s, v = _signo(d), vio[lado]
        if v == "quieta" and s == 0:
            r = ("mal", f"La rueda {nombre} no giró: revisa su driver ZS-X11H (que le llegue batería), los "
                        "cables del motor y que no esté frenada.")
        elif v == "quieta":
            r = ("aviso", f"El sensor de la rueda {nombre} contó {_pulsos(d)} aunque no la viste girar: repite "
                          "la prueba mirando esa rueda.")
        elif s == 0:
            r = ("mal", f"La rueda {nombre} giró pero su sensor Hall no contó ({_pulsos(d)}): revisa sus cables "
                        f"({pines}), que le lleguen 3.3 V y GND.")
        else:
            motor_bien = v == "adelante"
            sensor_bien = (s > 0) == motor_bien        # adelante cuenta +, atrás cuenta -
            arreglar = ([] if motor_bien else [f"DIR_{suf}_AVANZAR"]) + \
                       ([] if sensor_bien else [f"INVERTIR_HALL_{suf}"])
            if not arreglar:
                r = ("ok", f"La rueda {nombre} gira hacia adelante y su sensor cuenta bien ({_pulsos(d)}).")
            else:
                if not motor_bien and not sensor_bien:
                    que = f"La rueda {nombre} gira al revés de lo mandado y su sensor cuenta al revés"
                elif not motor_bien:
                    que = f"La rueda {nombre} gira al revés de lo mandado"
                else:
                    que = f"El sensor de la rueda {nombre} cuenta al revés"
                r = ("mal", f"{que} ({_pulsos(d)}): hay que cambiar {' y '.join(arreglar)} en el firmware.")
                for c in arreglar:
                    actual = constantes.get(c)
                    cambios.append(f"{c}: {actual} → {OPUESTO[actual]}" if actual in OPUESTO
                                   else f"{c}: al contrario de como está")
        ruedas[lado] = {"nivel": r[0], "texto": r[1], "pulsos": pr["FWD"][lado]}
        nivel = peor(nivel, r[0])

    avisos = []
    if nivel == "ok":                     # las dos bien hacia adelante: lo demás debe cuadrar
        for lado, (nombre, _, _) in LADOS.items():
            if _signo(pr["REV"][lado]) != -1:
                avisos.append(f"En reversa la rueda {nombre} contó {_pulsos(pr['REV'][lado])} (debería contar "
                              "negativo).")
        rot = pr.get("ROTL")
        if rot is not None and not (_signo(rot["izq"]) == -1 and _signo(rot["der"]) == 1):
            avisos.append(f"Girando en el sitio a la izquierda (ROTL) las ruedas contaron {rot['izq']:+d} y "
                          f"{rot['der']:+d}: la izquierda debería ir atrás y la derecha adelante.")
        a, b = abs(pr["FWD"]["izq"]), abs(pr["FWD"]["der"])
        if min(a, b) < 0.6 * max(a, b):
            lenta = "izquierda" if a < b else "derecha"
            avisos.append(f"La rueda {lenta} contó bastante menos ({a} y {b} pulsos): revisa si roza, la "
                          "llanta o su driver.")
    dyaw = medida.get("yaw_cambio")
    if isinstance(dyaw, (int, float)) and abs(dyaw) > YAW_MAX_EN_AIRE:
        avisos.append(f"La IMU marcó {dyaw:+.0f}° de giro durante la prueba: con las ruedas en el aire el "
                      "robot no gira. ¿Estaba de verdad en el aire? ¿La IMU está bien fija?")
    if avisos:
        nivel = peor(nivel, "aviso")

    if nivel == "ok":
        texto = ("Ruedas y sensores bien: adelante las dos cuentan positivo, atrás negativo"
                 + (" y el giro en el sitio mueve cada rueda a su lado." if pr.get("ROTL") else "."))
    else:
        partes = [r["texto"] for r in ruedas.values() if r["nivel"] != "ok"] + avisos
        texto = " ".join(partes)
        if cambios:
            texto += (" Cambia en esp32/robot_motores/robot_motores.ino: " + "; ".join(cambios)
                      + f". Luego carga el firmware: {CARGAR}. No cambies INVERTIR_ADELANTE en el puente.")
    return {"nivel": nivel, "texto": texto, "ruedas": ruedas, "cambios": cambios, "avisos": avisos}


class Calibracion:
    def __init__(self, puente, conf, puerto_web=None, antes_de_mover=None):
        self.puente = puente
        self.conf = conf
        self.archivo = os.path.join(os.path.dirname(conf), "calibracion.json")
        self.puerto_web = puerto_web
        self.antes_de_mover = antes_de_mover   # p. ej. quitarle el permiso al agente de Explorar
        self.lock = threading.Lock()           # una prueba a la vez
        self.lock_archivo = threading.Lock()
        self.lock_revision = threading.Lock()  # una revisión a la vez (la piden varias páginas)
        self.cortado = threading.Event()       # una persona mandó STOP o manejó
        self.probando = None                   # nombre de la prueba que está andando
        self.medida_ruedas = None
        self.enlace_en_curso = None
        self._revision = (0.0, None)

    # ------------------------------------------------------------ lo que solo mira
    def revision(self, max_edad=10.0):
        """La revisión de `calibration` como lista de dicts (estado ok|ojo|no, grupo, nombre…)."""
        with self.lock_revision:
            return self._revisar(max_edad)

    def _revisar(self, max_edad):
        t, items = self._revision
        if items is not None and time.monotonic() - t < max_edad:
            return items
        env = dict(os.environ, CALIBRATION_FORMATO="tsv")
        if self.puerto_web:
            env["ROBOT_WEB_PUERTO"] = str(self.puerto_web)
        try:
            r = subprocess.run([CALIBRATION], capture_output=True, text=True, timeout=25, env=env)
            items = []
            for linea in r.stdout.splitlines():
                partes = linea.split("\t")
                if len(partes) == 5 and partes[0] in ("ok", "ojo", "no"):
                    items.append(dict(zip(("estado", "grupo", "nombre", "detalle", "consejo"), partes)))
        except (OSError, subprocess.SubprocessError) as e:
            items = [{"estado": "no", "grupo": "REVISIÓN", "nombre": "calibration",
                      "detalle": f"no pude correr la revisión ({e})", "consejo": ""}]
        self._revision = (time.monotonic(), items)
        return items

    def medidas(self):
        conf = leer_conf(self.conf)
        out = {}
        for k, (defecto, lo, hi, nombre) in MEDIDAS.items():
            try:
                x = float(conf[k])
                x = x if math.isfinite(x) else None
            except (KeyError, ValueError):
                x = None
            out[k] = {"valor": defecto if x is None else x, "anotada": x is not None, "min": lo, "max": hi,
                      "nombre": nombre}
        return out

    def resultados(self):
        try:
            with open(self.archivo, encoding="utf-8") as f:
                datos = json.load(f)
            return datos if isinstance(datos, dict) else {}
        except (OSError, ValueError):
            return {}

    def resumen(self, revisar=False):
        rev, med, pr = self.revision(0.0 if revisar else 10.0), self.medidas(), self.resultados()
        faltan = []
        malas = [i["nombre"] for i in rev if i["estado"] == "no"]
        if malas:
            faltan.append("arreglar " + ", ".join(malas))
        for clave, nombre in (("enlace", "el enlace"), ("ruedas", "las ruedas"), ("imu", "la IMU")):
            r = pr.get(clave)
            if not r:
                faltan.append(f"probar {nombre}")
            elif r.get("nivel") == "mal":
                faltan.append(f"repetir {nombre} (no pasó)")
        sin = sum(not d["anotada"] for d in med.values())
        if sin:
            faltan.append(f"anotar {sin} medida{'s' if sin > 1 else ''}")
        return {"revision": rev, "medidas": med, "pruebas": pr, "listo": not faltan, "faltan": faltan,
                "probando": self.probando, "midiendo_enlace": bool(self.enlace_en_curso),
                "vel_prueba": VEL_PRUEBA, "t": time.time()}

    # ------------------------------------------------------------ medidas en robot.conf
    def guardar_medidas(self, nuevas):
        """Valida y escribe en robot.conf. Solo números dentro de su rango: robot.conf lo carga bash
        con `source`, así que nunca se escribe texto que venga de la web."""
        if not isinstance(nuevas, dict) or not nuevas:
            raise ValueError("No llegaron medidas.")
        limpias = {}
        for k, v in nuevas.items():
            if k not in MEDIDAS:
                raise ValueError(f"No conozco la medida «{str(k)[:30]}».")
            _, lo, hi, nombre = MEDIDAS[k]
            if isinstance(v, bool) or not isinstance(v, (int, float, str)):
                raise ValueError(f"{nombre}: no es un número.")
            try:
                x = float(v)
            except ValueError:
                raise ValueError(f"{nombre}: «{str(v)[:20]}» no es un número.") from None
            if not math.isfinite(x) or not lo <= x <= hi:
                raise ValueError(f"{nombre}: {x:g} está fuera de lo posible ({lo:g} a {hi:g}).")
            limpias[k] = round(x, 3)
        todas = {k: d["valor"] for k, d in self.medidas().items()}
        todas.update(limpias)
        if todas["ROBOT_ENTRE_RUEDAS"] > todas["ROBOT_ANCHO"]:
            raise ValueError("La distancia entre las ruedas no puede ser mayor que el ancho del robot.")
        with self.lock_archivo:
            try:
                with open(self.conf, encoding="utf-8") as f:
                    lineas = f.read().splitlines()
            except FileNotFoundError:
                lineas = []
            puestas = set()
            for i, linea in enumerate(lineas):
                k = linea.split("=", 1)[0].strip()
                if "=" in linea and not linea.lstrip().startswith("#") and k in limpias:
                    lineas[i] = f"{k}={limpias[k]}"
                    puestas.add(k)
            faltan = [f"{k}={x}" for k, x in limpias.items() if k not in puestas]
            if faltan:
                titulo = "# Medidas del robot (pestaña CALIBRAR de la web; las usa el agente de Explorar)"
                lineas += ([titulo] if titulo not in lineas else []) + faltan
            escribir_atomico(self.conf, "\n".join(lineas) + "\n")
        return self.medidas()

    def guardar_resultado(self, clave, nivel, texto, detalle=None):
        r = {"nivel": nivel, "texto": texto, "detalle": detalle or {}, "t": time.time(),
             "fecha": time.strftime("%Y-%m-%d %H:%M")}
        with self.lock_archivo:
            datos = self.resultados()
            datos[clave] = r
            escribir_atomico(self.archivo, json.dumps(datos, ensure_ascii=False, indent=1))
        return r

    # ------------------------------------------------------------ pruebas que mueven
    def cortar(self):
        """Una persona dio una orden (STOP, manejo, tecla): la prueba se corta ya."""
        self.cortado.set()

    def _telemetria(self, despues_de, plazo=1.5):
        """Telemetría recibida después de `despues_de` (monotonic), o None."""
        fin = time.monotonic() + plazo
        while time.monotonic() < fin:
            if self.puente.t_telemetria > despues_de and self.puente.telemetria:
                return dict(self.puente.telemetria)
            time.sleep(0.05)
        return None

    def _puede_mover(self):
        """None si se puede probar; si no, por qué no."""
        e = self.puente.estado()
        if not e.get("conectada"):
            return f"La ESP32 no está conectada ({e.get('error') or 'no responde'})."
        if (e.get("enlace") or {}).get("estado") == "caido":
            return "El enlace con la ESP32 está caído: no se puede mover."
        tel = e.get("telemetria") or {}
        if tel.get("modo") not in (None, "STOP"):
            return "El robot se está moviendo: detenlo primero."
        if "odoIzq" not in tel or "odoDer" not in tel:
            return "La ESP32 no informa la odometría de las ruedas."
        return None

    def _mover(self, direccion, segundos, vel):
        """Repite la orden cada 0.1 s, como la página (si deja de llegar, el puente frena). Devuelve
        None si terminó bien, o por qué se cortó."""
        fin = time.monotonic() + segundos
        try:
            while time.monotonic() < fin:
                if self.cortado.is_set():
                    return "Prueba detenida: una persona mandó STOP o manejó."
                if not self.puente.manejar(direccion, vel):
                    return "La ESP32 no aceptó la orden (¿enlace caído?). Prueba detenida."
                time.sleep(0.1)
            return None
        finally:
            self.puente.parar("calibración")

    def probar_ruedas(self, vel=VEL_PRUEBA):
        """Con las ruedas en el aire: adelante, atrás y (si el firmware sabe) giro en el sitio a la
        izquierda. Devuelve cuánto contó cada sensor en cada movimiento (y el cambio de la IMU)."""
        vel = int(max(10, min(35, int(vel))))
        if not self.lock.acquire(blocking=False):
            return {"ok": False, "error": f"Ya hay una prueba andando ({self.probando})."}
        try:
            error = self._puede_mover()
            if error:
                return {"ok": False, "error": error}
            self.probando, self.medida_ruedas = "ruedas", None
            if self.antes_de_mover:
                self.antes_de_mover()
            self.cortado.clear()
            time.sleep(0.3)                    # que pase la guarda del puente tras un STOP reciente
            gira = bool(self.puente.gira_en_sitio)
            secuencia = [("FWD", T_MOVER_S), ("REV", T_MOVER_S)] + ([("ROTL", T_GIRO_S)] if gira else [])
            inicio = self._telemetria(time.monotonic())
            if inicio is None:
                return {"ok": False, "error": "La ESP32 dejó de mandar su estado."}
            pruebas, antes = {}, inicio
            for direccion, segundos in secuencia:
                corte = self._mover(direccion, segundos, vel)
                if corte:
                    return {"ok": False, "error": corte}
                time.sleep(0.6)                # que las ruedas terminen de parar
                despues = self._telemetria(time.monotonic())
                if despues is None:
                    return {"ok": False, "error": "La ESP32 dejó de mandar su estado durante la prueba."}
                pruebas[direccion] = {"izq": int(despues["odoIzq"] - antes["odoIzq"]),
                                      "der": int(despues["odoDer"] - antes["odoDer"])}
                antes = despues
                if self.cortado.is_set():
                    return {"ok": False, "error": "Prueba detenida: una persona mandó STOP o manejó."}
            y0, y1 = inicio.get("yawAct"), antes.get("yawAct")
            self.medida_ruedas = {
                "t": time.time(), "vel": vel, "pruebas": pruebas, "gira_en_sitio": gira,
                "sensores_ok": {"izq": bool(antes.get("okIzq")), "der": bool(antes.get("okDer"))},
                "yaw_cambio": (round(float(y1) - float(y0), 1)
                               if isinstance(y0, (int, float)) and isinstance(y1, (int, float)) else None)}
            return {"ok": True, "medida": self.medida_ruedas}
        finally:
            self.puente.parar("calibración")
            self.probando = None
            self.lock.release()

    def veredicto_ruedas(self, vio):
        if not self.medida_ruedas:
            raise ValueError("Primero haz la prueba de las ruedas.")
        d = diagnosticar_ruedas(self.medida_ruedas, vio)
        detalle = {"medida": self.medida_ruedas, "vio": {l: vio[l] for l in LADOS}, "ruedas": d["ruedas"],
                   "cambios": d["cambios"], "avisos": d["avisos"]}
        return dict(d, guardado=self.guardar_resultado("ruedas", d["nivel"], d["texto"], detalle))

    def probar_imu(self):
        """Recalibra la IMU (el firmware lo hace solo con el robot en STOP: 300 lecturas del giróscopo)
        y revisa que responda."""
        if not self.lock.acquire(blocking=False):
            return {"ok": False, "error": f"Ya hay una prueba andando ({self.probando})."}
        try:
            e = self.puente.estado()
            if not e.get("conectada"):
                return {"ok": False, "error": f"La ESP32 no está conectada ({e.get('error') or 'no responde'})."}
            if (e.get("telemetria") or {}).get("modo") not in (None, "STOP"):
                return {"ok": False, "error": "El robot se está moviendo: detenlo primero."}
            self.probando = "imu"
            antes = list(self.puente.eventos)
            if not self.puente.accion("IMU"):
                return {"ok": False, "error": "No pude mandar la orden a la ESP32."}
            time.sleep(2.0)                    # 300 lecturas cada 2 ms + arranque del bus I2C
            error = next((x for x in self.puente.eventos if x not in antes and "ERR IMU" in x), None)
            tel = self._telemetria(time.monotonic()) or {}
            if error or not tel.get("imuOk"):
                nivel, texto = "mal", ("La IMU (MPU6050) no responde: revisa SDA→IO1, SCL→IO2, 3V3 y GND, y "
                                       "repite la prueba.")
            else:
                nivel, texto = "ok", ("IMU recalibrada con el robot quieto: responde y el rumbo quedó en 0°. "
                                      "Si el robot se movió durante la prueba, repítela.")
            r = self.guardar_resultado("imu", nivel, texto, {"error": error, "yaw": tel.get("yawAct")})
            return {"ok": True, "resultado": r}
        finally:
            self.probando = None
            self.lock.release()

    # ------------------------------------------------------------ enlace (solo mide)
    def medir_enlace(self, segundos=30.0):
        """Mide el enlace `segundos` en un hilo (no mueve nada) y guarda el veredicto al terminar."""
        with self.lock_archivo:
            if self.enlace_en_curso:
                return False
            self.puente.reiniciar_mediciones()
            self.enlace_en_curso = {"t0": time.monotonic(), "segundos": float(segundos), "peor": "ok"}
        threading.Thread(target=self._hilo_enlace, daemon=True).start()
        return True

    def _hilo_enlace(self):
        c = self.enlace_en_curso
        try:
            while time.monotonic() - c["t0"] < c["segundos"]:
                est = self.puente.estado_enlace()
                if ORDEN_ENLACE.get(est, 2) > ORDEN_ENLACE[c["peor"]]:
                    c["peor"] = est if est in ORDEN_ENLACE else "caido"
                time.sleep(0.25)
            e = self.puente.enlace()
            nivel, texto = veredicto_enlace(e, c["peor"])
            detalle = {k: e.get(k) for k in ("p50_ms", "p95_ms", "max_ms", "perdida_pct", "respuestas",
                                             "mayor_corte_ms", "rssi_dbm", "firmware", "ventana_s")}
            detalle["peor"] = c["peor"]
            self.guardar_resultado("enlace", nivel, texto, detalle)
        finally:
            self.enlace_en_curso = None

    def progreso_enlace(self):
        c = self.enlace_en_curso
        return {"midiendo": bool(c),
                "transcurrido_s": round(time.monotonic() - c["t0"], 1) if c else None,
                "segundos": c["segundos"] if c else None, "peor": c["peor"] if c else None,
                "enlace": self.puente.enlace(), "resultado": self.resultados().get("enlace")}
