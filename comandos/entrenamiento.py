"""Entrenamiento en el simulador (sin el robot) para la consola: lanza y corta
navegacion/entrenar_sim.py, lee su avance y su resultado, y APLICA lo aprendido al robot real
con revisión (lo pide una persona con un botón y confirma que la primera prueba va con las ruedas
en el aire). Sin HTTP: panel_url.py expone /sistema/entrenamiento*.

Aplicar = escribir en robot.conf (con respaldo robot.conf.bak-AAAA-MM-DD…, escritura atómica que
conserva permisos):
  - los ajustes del agente (AGENTE_*), solo números dentro de su rango (robot.conf lo carga bash);
  - el límite de velocidad para la ESP32: AGENTE_VEL_TOPE y AGENTE_VEL_GIRO_TOPE, que robot_web.py
    hace cumplir en el puente a toda orden del agente (el firmware no tiene orden de límite: su
    tope de PWM, 744, sigue igual, y el watchdog y el STOP no se tocan);
  - las rutas aprobadas en rutas_aprendidas.json junto a robot.conf.
Lo aplicado queda en entrenamiento_aplicado.json (con los valores de antes) para poder deshacerlo.

Entrenamientos guardados (la otra opción, en dos pasos): «Guardar» copia el resultado a
datasets/entrenamiento/guardados/<id>.json sin tocar el robot; «Aceptar y enlazar» lo manda al robot
físico solo si la ESP32 está en línea (robot_web /api/motores: conectada y enlace no caído) y después
revisa que robot.conf quedó con esos valores. Si el robot no está, queda «pendiente» y el vigilante
(un hilo de panel_url.py) lo enlaza solo cuando la ESP32 vuelve.
"""
import json
import os
import re
import shutil
import signal
import subprocess
import threading
import time
import urllib.request

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
ENTRENAR_PY = os.path.join(RAIZ, "navegacion", "entrenar_sim.py")       # mapas 2D: el agente del LIDAR
ENTRENAR_NAV = os.path.join(RAIZ, "navegacion", "entrenar_nav.py")      # mapas 3D: el navegador que maneja el robot
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
DIR_CONF = os.path.dirname(CONF)
APLICADO = os.path.join(DIR_CONF, "entrenamiento_aplicado.json")
RUTAS = os.path.join(DIR_CONF, "rutas_aprendidas.json")
SALIDA = os.environ.get("ROBOT_ENTRENAMIENTO", os.path.join(RAIZ, "datasets", "entrenamiento"))
DIR_SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
AVANCE = os.path.join(DIR_SHM, "entrenamiento.json")
REGISTRO = os.path.join(DIR_SHM, "entrenamiento.log")
ESTADO_MAPEO = os.path.join(DIR_SHM, "estado.json")
GUARDADOS = os.path.join(SALIDA, "guardados")
BASE_RE = re.compile(r"^mapa[23]d_\d{8}_\d{6}$")
ID_RE = re.compile(r"^\d{8}_\d{6}_mapa[23]d_\d{8}_\d{6}$")
RAM_MIN_GB = 1.0

NIVELES = {   # nombre: (argumentos, minutos aproximados en la Orin)
    "rapido": (["--variantes", "4", "--pruebas", "1", "--puntos", "4"], 1),
    "normal": (["--variantes", "12", "--pruebas", "2", "--puntos", "6"], 4),
    "completo": (["--variantes", "24", "--pruebas", "3", "--puntos", "8"], 20),
}
# lo único que se escribe en robot.conf: clave → (mínimo, máximo, entero, nombre)
RANGOS = {
    "AGENTE_VEL": (10, 40, True, "Velocidad al avanzar (%)"),
    "AGENTE_VEL_MIN": (5, 25, True, "Velocidad cerca de obstáculos (%)"),
    "AGENTE_VEL_GIRO": (10, 40, True, "Velocidad al girar (%)"),
    "AGENTE_MARGEN": (0.03, 0.20, False, "Margen a los costados (m)"),
    "AGENTE_MARGEN_DURO": (0.01, 0.10, False, "Margen que lo detiene (m)"),
    "AGENTE_D_PARAR": (0.20, 0.80, False, "Distancia de frenado (m)"),
    "AGENTE_D_LENTO": (0.40, 2.00, False, "Distancia para ir más lento (m)"),
    "AGENTE_D_LIBRE": (0.40, 2.00, False, "Espacio libre que pide un rumbo (m)"),
    "AGENTE_ESPERA_S": (0.5, 5.0, False, "Espera ante un obstáculo (s)"),
    "AGENTE_RETARDO_S": (0.05, 0.60, False, "Retardo de la red y motores (s)"),
    "AGENTE_VEL_TOPE": (10, 40, True, "Tope de velocidad en el puente con la ESP32 (%)"),
    "AGENTE_VEL_GIRO_TOPE": (10, 40, True, "Tope de velocidad de giro en el puente (%)"),
}

_lock = threading.Lock()
_proc = None
_t_lanzado = 0.0


def _leer_json(ruta):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def _escribir_atomico(ruta, texto, modo=0o600):
    tmp = ruta + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(texto)
        f.flush()
        os.fsync(f.fileno())
    try:
        os.chmod(tmp, os.stat(ruta).st_mode & 0o7777)
    except OSError:
        os.chmod(tmp, modo)
    os.replace(tmp, ruta)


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


def _ram_libre_gb():
    try:
        with open("/proc/meminfo") as f:
            for linea in f:
                if linea.startswith("MemAvailable:"):
                    return int(linea.split()[1]) / 1048576
    except OSError:
        pass
    return 99.0


def _mapeando():
    e = _leer_json(ESTADO_MAPEO) or {}
    try:
        fresco = time.time() - os.path.getmtime(ESTADO_MAPEO) < 3
    except OSError:
        fresco = False
    return fresco and bool(e.get("mapeando"))


def _vivo():
    global _proc
    if _proc is not None and _proc.poll() is None:
        return True
    _proc = None
    return False


def _resultado(base):
    if not base or not BASE_RE.match(base):
        return None
    return _leer_json(os.path.join(SALIDA, base, "ultimo.json"))


def _resumen(r):
    if not r:
        return None
    return {k: r.get(k) for k in ("mapa", "mapa_nombre", "fecha", "segundos", "recorridos", "actual",
                                  "aprendido", "mejora", "listo_para_aplicar", "limites_esp32", "rutas")}


def estado(base=None):
    """Avance del entrenamiento en curso (o el último) + el resultado del mapa pedido + lo aplicado."""
    with _lock:
        corriendo = _vivo()
    av = _leer_json(AVANCE) or {}
    if not corriendo and av.get("estado") in ("preparando", "entrenando"):
        av = dict(av, estado="cortado", texto="El entrenamiento se cortó antes de terminar.")
    if not corriendo and _t_lanzado and float(av.get("t") or 0) < _t_lanzado:
        # se lanzó pero no alcanzó a escribir avance: se cayó al arrancar → la última línea del registro
        try:
            with open(REGISTRO, encoding="utf-8", errors="replace") as f:
                lineas = [l.strip() for l in f if l.strip()]
        except OSError:
            lineas = []
        av = {"estado": "error", "t": _t_lanzado,
              "texto": "El entrenamiento falló al arrancar: " + (lineas[-1][:200] if lineas else "sin detalles")}
    base = base if base and BASE_RE.match(base) else av.get("mapa")
    return {"corriendo": corriendo, "avance": av, "mapa": base, "resultado": _resumen(_resultado(base)),
            "aplicado": _leer_json(APLICADO),
            "niveles": {k: {"minutos": m} for k, (_, m) in NIVELES.items()}}


def empezar(base, nivel="normal"):
    global _proc, _t_lanzado
    if not base or not BASE_RE.match(base):
        return "Escoge un mapa."
    if nivel not in NIVELES:
        return "Nivel de entrenamiento desconocido."
    with _lock:
        if _vivo():
            return "Ya hay un entrenamiento en curso."
        if _mapeando():
            return "El robot está mapeando: entrena cuando termine (el entrenamiento usa mucha CPU)."
        if _ram_libre_gb() < RAM_MIN_GB:
            return f"Hay menos de {RAM_MIN_GB:g} GB de memoria libre: apaga el asistente u otros procesos."
        os.makedirs(DIR_SHM, exist_ok=True)
        log = open(REGISTRO, "w", encoding="utf-8")
        try:
            orden = ([ENTRENAR_NAV, "--mapa", base, "-j", "3", "--nivel", nivel] if base.startswith("mapa3d_")
                     else [ENTRENAR_PY, "--mapa", base, "-j", "2", *NIVELES[nivel][0]])
            _proc = subprocess.Popen(["nice", "-n", "10", "python3", *orden], stdout=log, stderr=subprocess.STDOUT,
                                     cwd=os.path.dirname(ENTRENAR_PY), start_new_session=True,
                                     env=dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1"))
            _t_lanzado = time.time()
        finally:
            log.close()
    return None


def cancelar():
    with _lock:
        if not _vivo():
            return False
        try:
            os.killpg(_proc.pid, signal.SIGTERM)
        except OSError:
            pass
    av = _leer_json(AVANCE) or {}
    av.update(estado="cancelado", texto="Entrenamiento cancelado.", t=time.time())
    try:
        _escribir_atomico(AVANCE, json.dumps(av, ensure_ascii=False), 0o644)
    except OSError:
        pass
    return True


def _validar(valores):
    limpios = {}
    for k, v in valores.items():
        if k not in RANGOS:
            continue
        lo, hi, entero, nombre = RANGOS[k]
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError(f"{nombre}: no es un número.")
        if not lo <= float(v) <= hi:
            raise ValueError(f"{nombre}: {v} está fuera de rango ({lo} a {hi}).")
        limpios[k] = int(round(v)) if entero else round(float(v), 3)
    return limpios


def _respaldar_conf():
    if not os.path.exists(CONF):
        return None
    base = f"{CONF}.bak-{time.strftime('%Y-%m-%d')}"
    for suf in [""] + [chr(c) for c in range(ord("b"), ord("z") + 1)]:
        ruta = base + suf
        if not os.path.exists(ruta):
            shutil.copy2(CONF, ruta)
            return ruta
    return None


def _escribir_conf(valores, quitar=()):
    try:
        with open(CONF, encoding="utf-8") as f:
            lineas = f.read().splitlines()
    except FileNotFoundError:
        lineas = []
    puestas, salida = set(), []
    for linea in lineas:
        k = linea.split("=", 1)[0].strip()
        if "=" in linea and not linea.lstrip().startswith("#"):
            if k in quitar:
                continue
            if k in valores:
                linea = f"{k}={valores[k]}"
                puestas.add(k)
        salida.append(linea)
    faltan = [f"{k}={v}" for k, v in valores.items() if k not in puestas]
    if faltan:
        titulo = "# Aprendido en el simulador (consola → Simulador → Aplicar al robot)"
        salida += ([titulo] if titulo not in salida else []) + faltan
    _escribir_atomico(CONF, "\n".join(salida) + "\n")


def aplicar(base, ruedas_en_el_aire=False):
    """Escribe lo aprendido del último entrenamiento de `base` en robot.conf. Devuelve (ok, texto)."""
    if ruedas_en_el_aire is not True:
        return False, "Confirma que la primera prueba va con las ruedas en el aire."
    r = _resultado(base)
    if not r:
        return False, "Ese mapa no tiene entrenamiento."
    ok, texto, _ = _aplicar_datos(r, base)
    return ok, texto


def _aplicar_datos(r, base, guardado=None):
    """Lo común de «Aplicar» y «Aceptar y enlazar». Devuelve (ok, texto, valores escritos)."""
    if not r.get("listo_para_aplicar"):
        return False, "Este entrenamiento no quedó listo (chocó o llegó a menos del 90 %): entrena otra vez.", None
    with _lock:
        if _vivo():
            return False, "Espera a que termine el entrenamiento.", None
        nuevos = dict((r.get("aprendido") or {}).get("conf") or {})
        lim = r.get("limites_esp32") or {}
        nuevos["AGENTE_VEL_TOPE"] = lim.get("vel_max_pct")
        nuevos["AGENTE_VEL_GIRO_TOPE"] = lim.get("vel_giro_max_pct")
        try:
            nuevos = _validar({k: v for k, v in nuevos.items() if v is not None})
        except ValueError as e:
            return False, str(e), None
        if not nuevos:
            return False, "No hay ajustes para aplicar.", None
        antes_conf = leer_conf()
        antes = {k: antes_conf.get(k) for k in nuevos}          # None = no estaba (se quita al deshacer)
        respaldo = _respaldar_conf()
        _escribir_conf(nuevos)
        rutas = [x for x in r.get("rutas", []) if x.get("aprobada")]
        # cada mapa guarda sus rutas: aplicar uno no borra las del otro
        mapas = dict((_leer_json(RUTAS) or {}).get("mapas") or {})
        antes_rutas = mapas.get(base)
        mapas[base] = rutas
        _escribir_atomico(RUTAS, json.dumps({"mapa": base, "fecha": r.get("fecha"), "rutas": rutas, "mapas": mapas},
                                            ensure_ascii=False, indent=1))
        _escribir_atomico(APLICADO, json.dumps({
            "mapa": base, "mapa_nombre": r.get("mapa_nombre"), "entrenamiento": r.get("fecha"),
            "aplicado": time.strftime("%Y-%m-%d %H:%M:%S"), "antes": antes, "despues": nuevos,
            "respaldo": respaldo, "antes_rutas": antes_rutas, "rutas": len(rutas), "nota": (r.get("aprendido") or {}).get("nota"),
            "guardado": guardado}, ensure_ascii=False, indent=1))
    return True, (f"Aplicado: {len(nuevos)} ajustes en robot.conf y {len(rutas)} rutas. "
                  "El agente los usa la próxima vez que explore; robot-web aplica el tope de velocidad al momento."), nuevos


def deshacer():
    a = _leer_json(APLICADO)
    if not a or not isinstance(a.get("antes"), dict):
        return False, "No hay nada aplicado para deshacer."
    with _lock:
        volver = {}
        for k, v in a["antes"].items():
            if k in RANGOS and v is not None:
                try:
                    volver[k] = float(v) if not RANGOS[k][2] else int(float(v))
                except ValueError:
                    pass
        quitar = [k for k, v in a["antes"].items() if k in RANGOS and v is None]
        _respaldar_conf()
        _escribir_conf(volver, quitar=quitar)
        d = _leer_json(RUTAS) or {}
        if isinstance(d.get("mapas"), dict):
            d["mapas"].pop(a.get("mapa"), None)
            if a.get("antes_rutas"):
                d["mapas"][a["mapa"]] = a["antes_rutas"]
            _escribir_atomico(RUTAS, json.dumps(d, ensure_ascii=False, indent=1))
        os.replace(APLICADO, APLICADO + ".deshecho")
    return True, "Listo: robot.conf quedó como antes de aplicar."


# ---------------------------------------------------------------- entrenamientos guardados + «Aceptar y enlazar»
def _puerto_web():
    conf = leer_conf()
    try:
        return int(os.environ.get("ROBOT_WEB_PUERTO") or conf.get("PUERTO_WEB") or 6395)
    except ValueError:
        return 6395


def robot_en_linea():
    """(en_linea, texto): la ESP32 responde por el puente de robot_web."""
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{_puerto_web()}/api/motores", timeout=2) as resp:
            m = json.load(resp)
    except (OSError, ValueError):
        return False, "El servidor de motores (robot-web) no responde."
    if not m.get("conectada"):
        return False, m.get("error") or "La ESP32 no está conectada."
    estado_enlace = (m.get("enlace") or {}).get("estado")
    if estado_enlace == "caido":
        return False, "La ESP32 está conectada pero no responde (enlace caído)."
    return True, f"ESP32 en línea ({m.get('transporte', '?')}, enlace {estado_enlace or '?'})"


def _ruta_guardado(gid):
    return os.path.join(GUARDADOS, gid + ".json") if gid and ID_RE.match(gid) else None


def glob_json(carpeta):
    try:
        return [os.path.join(carpeta, n) for n in os.listdir(carpeta) if n.endswith(".json")]
    except OSError:
        return []


def guardar(base, nombre=""):
    """Copia el último entrenamiento de `base` como un entrenamiento guardado (no toca el robot)."""
    r = _resultado(base)
    if not r:
        return False, "Ese mapa no tiene entrenamiento para guardar.", None
    nombre = re.sub(r"\s+", " ", str(nombre or "")).strip()[:40] or f"Entrenamiento {str(r.get('fecha', ''))[:16]}"
    gid = time.strftime("%Y%m%d_%H%M%S") + "_" + base
    os.makedirs(GUARDADOS, exist_ok=True)
    datos = dict(r, guardado=dict(id=gid, nombre=nombre, creado=time.strftime("%Y-%m-%d %H:%M:%S"),
                                  estado="guardado", historial=[]))
    _escribir_atomico(_ruta_guardado(gid), json.dumps(datos, ensure_ascii=False, indent=1), 0o644)
    return True, f"Guardado «{nombre}». No se mandó nada al robot.", gid


def _marcar(gid, estado, texto):
    ruta = _ruta_guardado(gid)
    d = _leer_json(ruta) if ruta else None
    if not d:
        return None
    g = d.setdefault("guardado", {})
    g["estado"] = estado
    g["historial"] = (g.get("historial") or []) + [{"t": time.strftime("%Y-%m-%d %H:%M:%S"), "estado": estado, "texto": texto}]
    g["historial"] = g["historial"][-20:]
    if estado == "enlazado":
        g["enlazado"] = time.strftime("%Y-%m-%d %H:%M:%S")
    _escribir_atomico(ruta, json.dumps(d, ensure_ascii=False, indent=1), 0o644)
    return d


def _lista():
    out = []
    for ruta in sorted(glob_json(GUARDADOS), reverse=True):
        d = _leer_json(ruta)
        if not d or not isinstance(d.get("guardado"), dict):
            continue
        g, b = d["guardado"], d.get("aprendido") or {}
        out.append({"id": g.get("id"), "nombre": g.get("nombre"), "creado": g.get("creado"), "estado": g.get("estado"),
                    "enlazado": g.get("enlazado"), "ultimo": (g.get("historial") or [{}])[-1].get("texto"),
                    "mapa": d.get("mapa"), "mapa_nombre": d.get("mapa_nombre"), "fecha": d.get("fecha"),
                    "nota": b.get("nota"), "exito": b.get("exito"), "choques": b.get("choques"),
                    "nota_antes": (d.get("actual") or {}).get("nota"), "listo_para_aplicar": d.get("listo_para_aplicar"),
                    "conf": b.get("conf"), "conf_antes": (d.get("actual") or {}).get("conf"),
                    "limites_esp32": d.get("limites_esp32"),
                    "rutas": sum(1 for x in d.get("rutas", []) if x.get("aprobada")), "rutas_total": len(d.get("rutas", []))})
    return out


def guardados():
    en_linea, texto = robot_en_linea()
    return {"guardados": _lista(), "robot": {"en_linea": en_linea, "texto": texto}, "aplicado": _leer_json(APLICADO)}


def _verificar(valores):
    conf = leer_conf()
    malos = [k for k, v in valores.items() if str(conf.get(k)) != str(v)]
    return not malos, malos


def _enlazar_ahora(gid, d):
    ok, texto, valores = _aplicar_datos(d, d.get("mapa"), guardado=gid)
    if not ok:
        _marcar(gid, "error", texto)
        return False, texto
    bien, malos = _verificar(valores)
    if not bien:
        texto = "robot.conf no quedó con estos valores: " + ", ".join(malos)
        _marcar(gid, "error", texto)
        return False, texto
    texto = f"Enlazado con el robot: {len(valores)} ajustes verificados en robot.conf; el tope de velocidad ya lo aplica el puente."
    _marcar(gid, "enlazado", texto)
    for x in _lista():                       # el que estaba enlazado antes deja de estarlo
        if x["id"] != gid and x["estado"] in ("pendiente", "enlazado"):
            _marcar(x["id"], "guardado", "Se enlazó otro entrenamiento.")
    return True, texto


def enlazar(gid, ruedas_en_el_aire=False):
    """«Aceptar y enlazar»: con el robot en línea, aplica y verifica; si no, queda pendiente."""
    if ruedas_en_el_aire is not True:
        return False, "Confirma que la primera prueba va con las ruedas en el aire.", None
    ruta = _ruta_guardado(gid)
    d = _leer_json(ruta) if ruta else None
    if not d:
        return False, "Ese entrenamiento guardado no existe.", None
    if not d.get("listo_para_aplicar"):
        return False, "Este entrenamiento no quedó listo (chocó o llegó a menos del 90 %): no se puede enlazar.", None
    en_linea, texto = robot_en_linea()
    if not en_linea:
        for x in _lista():                   # solo uno pendiente a la vez
            if x["estado"] == "pendiente" and x["id"] != gid:
                _marcar(x["id"], "guardado", "Lo reemplazó otro pendiente.")
        _marcar(gid, "pendiente", f"Pendiente de enlazar: {texto}")
        return True, f"El robot no está en línea ({texto}). Quedó pendiente: se enlaza solo cuando la ESP32 vuelva.", "pendiente"
    ok, texto = _enlazar_ahora(gid, d)
    return ok, texto, "enlazado" if ok else "error"


def cancelar_envio(gid):
    d = _leer_json(_ruta_guardado(gid) or "")
    if not d or (d.get("guardado") or {}).get("estado") != "pendiente":
        return False, "Ese entrenamiento no está pendiente."
    _marcar(gid, "guardado", "Envío cancelado.")
    return True, "Envío cancelado: el entrenamiento sigue guardado."


_vigilante = None


def iniciar_vigilante(cada=3.0):
    """Hilo que enlaza el entrenamiento pendiente cuando la ESP32 vuelve a estar en línea."""
    global _vigilante
    if _vigilante is not None:
        return

    def bucle():
        while True:
            time.sleep(cada)
            try:
                pend = [x for x in _lista() if x["estado"] == "pendiente"]
                if not pend or not robot_en_linea()[0]:
                    continue
                time.sleep(2.0)                   # que el enlace se asiente (al abrir el puerto la placa se reinicia)
                if robot_en_linea()[0]:
                    d = _leer_json(_ruta_guardado(pend[0]["id"]))
                    if d:
                        _enlazar_ahora(pend[0]["id"], d)
            except Exception:                     # noqa: BLE001 — el vigilante no debe morir
                time.sleep(10)

    _vigilante = threading.Thread(target=bucle, name="vigilante-entrenamiento", daemon=True)
    _vigilante.start()



# ---------------------------------------------------------------- registro (botón «Registro» del simulador)
def registro(max_sesiones=50):
    """Sesiones de entrenamiento (datasets/entrenamiento/sesiones.jsonl, la más nueva primero) y, si hay
    una corriendo, la ruta con la que está alimentando el dataset y los últimos recorridos."""
    sesiones = {}
    try:
        with open(os.path.join(SALIDA, "sesiones.jsonl"), encoding="utf-8") as f:
            for linea in f:
                try:
                    d = json.loads(linea)
                except ValueError:
                    continue
                if isinstance(d, dict) and d.get("sesion"):
                    sesiones.setdefault(d["sesion"], {}).update(d)
    except OSError:
        pass
    with _lock:
        corriendo = _vivo()
    av = _leer_json(AVANCE) or {}
    lista = sorted(sesiones.values(), key=lambda x: x["sesion"], reverse=True)[:max_sesiones]
    for x in lista:
        if x.get("evento") == "termina":
            x["estado"] = "listo" if x.get("listo") else "revisar"
        elif corriendo and av.get("sesion") == x["sesion"]:
            x["estado"] = "entrenando"
        else:
            x["estado"] = "cortada"
    return {"corriendo": corriendo, "avance": av if corriendo or av.get("sesion") else av, "sesiones": lista}
