#!/usr/bin/env python3
"""Datos de la consola del Robot Delivery que no son de los motores ni del mapeo: salud de la Orin
(sistema, red, servicios, sensores), redes WiFi visibles, información y papelera de los mapas
guardados y ajustes de la consola (nombre y color). Lo usa panel_url.py (puerto 6080) en
/sistema/...; no necesita ROS ni sudo, y todo lo que tarda (ping, nvpmodel) queda en caché.

Probar a mano:  python3 consola_sistema.py   (imprime la salud en JSON)
"""
import glob
import json
import os
import re
import shutil
import subprocess
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
AJUSTES_JSON = os.path.join(os.path.dirname(CONF), "consola.json")
MAPAS_3D = os.path.join(RAIZ, "mapas", "3d")
MAPAS_2D = os.environ.get("ROBOT_MAPAS_2D") or os.path.join(RAIZ, "mapas", "2d")
BASE_RE = re.compile(r"^mapa[23]d_\d{8}_\d{6}$")
COLOR_RE = re.compile(r"#[0-9a-fA-F]{6}")   # se usa con fullmatch (el $ deja pasar un \n final)
NOMBRE_DEFECTO = "Robot Delivery"
ACENTO_DEFECTO = "#7c3aed"

_lock = threading.Lock()
_cache = {}          # clave -> (instante, valor)
_cpu_antes = None    # (total, ocioso) de /proc/stat


def leer_conf():
    conf = {}
    try:
        with open(CONF, encoding="utf-8") as f:
            for linea in f:
                m = re.match(r"\s*([A-Z][A-Z0-9_]*)=(.*)", linea)
                if m:
                    conf[m.group(1)] = m.group(2).strip().strip('"').strip("'")
    except OSError:
        pass
    return conf


def _sh(*cmd, timeout=4):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def _cacheado(clave, segundos, funcion):
    with _lock:
        hit = _cache.get(clave)
        if hit and time.monotonic() - hit[0] < segundos:
            return hit[1]
    valor = funcion()
    with _lock:
        _cache[clave] = (time.monotonic(), valor)
    return valor


def _leer(ruta, defecto=""):
    try:
        with open(ruta, "rb") as f:
            return f.read().decode(errors="replace").replace("\0", "").strip()
    except OSError:
        return defecto


# ------------------------------------------------------------------ sistema
def _cpu_pct():
    global _cpu_antes
    try:
        with open("/proc/stat") as f:
            v = [int(x) for x in f.readline().split()[1:]]
    except (OSError, ValueError):
        return None
    total, ocioso = sum(v), v[3] + (v[4] if len(v) > 4 else 0)
    with _lock:
        antes, _cpu_antes = _cpu_antes, (total, ocioso)
    if not antes or total <= antes[0]:
        return None
    return round(100 * (1 - (ocioso - antes[1]) / (total - antes[0])), 1)


def _memoria():
    mem = {}
    try:
        with open("/proc/meminfo") as f:
            for linea in f:
                k, v = linea.split(":", 1)
                mem[k] = int(v.split()[0])
    except (OSError, ValueError):
        return None, None
    return (round((mem["MemTotal"] - mem["MemAvailable"]) / 1048576, 2), round(mem["MemTotal"] / 1048576, 2))


def _gpu_pct():
    for ruta in glob.glob("/sys/devices/platform/bus@0/*.gpu/load") + glob.glob("/sys/devices/platform/*.gpu/load"):
        v = _leer(ruta)
        if v.isdigit():
            return round(int(v) / 10, 1)        # viene en décimas de %
    return None


def _temperaturas():
    salida = {}
    for zona in sorted(glob.glob("/sys/class/thermal/thermal_zone*")):
        tipo, t = _leer(zona + "/type"), _leer(zona + "/temp")
        if t.lstrip("-").isdigit() and int(t) > 0:
            salida[tipo.replace("-thermal", "")] = round(int(t) / 1000, 1)
    return salida


def _l4t():
    m = re.search(r"R(\d+)\s*\(release\),\s*REVISION:\s*([\d.]+)", _leer("/etc/nv_tegra_release"))
    return f"R{m.group(1)}.{m.group(2)}" if m else None


def _energia():
    m = re.search(r"NV Power Mode:\s*(\S+)", _sh("nvpmodel", "-q"))
    return m.group(1) if m else None


def sistema():
    usada, total = _memoria()
    disco = shutil.disk_usage(os.path.expanduser("~"))
    temps = _temperaturas()
    return {
        "modelo": _cacheado("modelo", 3600, lambda: _leer("/proc/device-tree/model") or "Jetson"),
        "l4t": _cacheado("l4t", 3600, _l4t),
        "energia": _cacheado("energia", 30, _energia),
        "encendido_s": int(float((_leer("/proc/uptime") or "0").split()[0])),
        "cpu_pct": _cpu_pct(), "nucleos": os.cpu_count(),
        "carga": [round(x, 2) for x in os.getloadavg()],
        "ram_usada_gb": usada, "ram_total_gb": total,
        "gpu_pct": _gpu_pct(),
        "temperaturas": temps, "temperatura_max": max(temps.values()) if temps else None,
        "disco_usado_gb": round(disco.used / 1e9, 1), "disco_total_gb": round(disco.total / 1e9, 1),
    }


# ------------------------------------------------------------------ red
def _ip(iface):
    m = re.search(r"inet (\d+\.\d+\.\d+\.\d+)", _sh("ip", "-4", "-o", "addr", "show", "dev", iface))
    return m.group(1) if m else None


def _wifi_activa(iface):
    """SSID, señal (%), frecuencia de la red WiFi a la que está unida la Orin."""
    for linea in _sh("nmcli", "-t", "-f", "ACTIVE,SSID,SIGNAL,FREQ,SECURITY", "dev", "wifi", "list",
                     "ifname", iface, "--rescan", "no").splitlines():
        campos = _partir_nmcli(linea)
        if len(campos) >= 5 and campos[0] == "yes":
            return {"ssid": campos[1], "senal_pct": _entero(campos[2]),
                    "frecuencia_mhz": _entero(campos[3].split()[0] if campos[3] else ""), "seguridad": campos[4]}
    con = _sh("nmcli", "-g", "GENERAL.CONNECTION", "dev", "show", iface)
    return {"ssid": None if con in ("", "--") else con}


def _partir_nmcli(linea):
    """nmcli -t separa con ':' y escapa los ':' del texto como '\\:'."""
    campos, actual, i = [], "", 0
    while i < len(linea):
        c = linea[i]
        if c == "\\" and i + 1 < len(linea):
            actual += linea[i + 1]
            i += 2
            continue
        if c == ":":
            campos.append(actual)
            actual = ""
        else:
            actual += c
        i += 1
    campos.append(actual)
    return campos


def _entero(texto):
    try:
        return int(texto)
    except (TypeError, ValueError):
        return None


def _latencia_puerta():
    """Ida y vuelta a la puerta de enlace por la WiFi (3 pings): media y máximo en ms."""
    conf = leer_conf()
    iface = conf.get("IFACE_WIFI", "wlP1p1s0")
    m = re.search(r"default via (\S+)", _sh("ip", "-4", "route", "show", "default", "dev", iface))
    if not m:
        return None
    salida = _sh("ping", "-n", "-q", "-c", "3", "-i", "0.2", "-W", "1", "-I", iface, m.group(1), timeout=5)
    r = re.search(r"= [\d.]+/([\d.]+)/([\d.]+)", salida)
    perdida = re.search(r"([\d.]+)% packet loss", salida)
    return {"puerta": m.group(1), "media_ms": float(r.group(1)) if r else None,
            "max_ms": float(r.group(2)) if r else None,
            "perdida_pct": float(perdida.group(1)) if perdida else None}


_ping = {"t": 0.0, "valor": None, "corriendo": False}


def _latencia_en_fondo():
    """El ping tarda ~0.5 s: se mide en un hilo cada 20 s como mucho y se da el último valor."""
    with _lock:
        if _ping["corriendo"] or time.monotonic() - _ping["t"] < 20:
            return _ping["valor"]
        _ping["corriendo"] = True

    def medir():
        valor = _latencia_puerta()
        with _lock:
            _ping.update(t=time.monotonic(), valor=valor, corriendo=False)
    threading.Thread(target=medir, daemon=True).start()
    return _ping["valor"]


def red():
    conf = leer_conf()
    iface = conf.get("IFACE_WIFI", "wlP1p1s0")
    wifi = _cacheado("wifi", 5, lambda: _wifi_activa(iface))
    return {"wifi": dict(wifi, iface=iface, ip=_ip(iface)),
            "cable": {"iface": "enP8p1s0", "ip": _ip("enP8p1s0")},
            "latencia": _latencia_en_fondo(),
            "arranque": conf.get("ARRANQUE_RED", "")}


def redes_wifi():
    """Redes visibles (sin volver a buscar: no corta nada). Una por nombre, la de mejor señal."""
    conf = leer_conf()
    iface = conf.get("IFACE_WIFI", "wlP1p1s0")
    activa = (_wifi_activa(iface) or {}).get("ssid")
    redes = {}
    for linea in _sh("nmcli", "-t", "-f", "SSID,SIGNAL,SECURITY,FREQ", "dev", "wifi", "list", "ifname", iface,
                     "--rescan", "no").splitlines():
        c = _partir_nmcli(linea)
        if len(c) < 4 or not c[0]:
            continue
        senal = _entero(c[1]) or 0
        mhz = _entero(c[3].split()[0] if c[3] else "")
        r = redes.setdefault(c[0], {"ssid": c[0], "senal_pct": senal, "seguridad": c[2] or "abierta",
                                    "bandas": set(), "activa": c[0] == activa})
        r["senal_pct"] = max(r["senal_pct"], senal)
        if mhz:
            r["bandas"].add("5 GHz" if mhz > 4000 else "2.4 GHz")
    guardadas = {l.split(":")[0] for l in _sh("nmcli", "-t", "-f", "NAME,TYPE", "con", "show").splitlines()
                 if l.endswith(":802-11-wireless")}
    salida = []
    for r in sorted(redes.values(), key=lambda r: (not r["activa"], -r["senal_pct"])):
        r["bandas"] = sorted(r["bandas"])
        r["guardada"] = r["ssid"] in guardadas
        salida.append(r)
    return {"iface": iface, "activa": activa, "redes": salida}


# ------------------------------------------------------------------ servicios y sensores
SERVICIOS = [("robot-web", "sistema", "Motores (API y puente con la ESP32)"),
             ("robot-mapeo", "usuario", "Mapeo 2D y Explorar"),
             ("robot-panel-url", "usuario", "Consola (esta página)"),
             ("cosmos-vision", "sistema", "Asistente Cosmos (se enciende a pedido)")]


def servicios():
    salida = []
    for nombre, donde, que in SERVICIOS:
        base = ["systemctl"] + (["--user"] if donde == "usuario" else [])
        activo = _sh(*base, "is-active", nombre) or "desconocido"
        habilitado = _sh(*base, "is-enabled", nombre) or "no instalado"
        if habilitado in ("not-found", ""):
            habilitado = "no instalado"
        salida.append({"nombre": nombre, "que": que, "donde": donde, "activo": activo, "habilitado": habilitado})
    return salida


def sensores():
    usb = _cacheado("lsusb", 5, lambda: _sh("lsusb"))
    por_id = glob.glob("/dev/serial/by-id/*")
    lidar = [p for p in por_id if re.search(r"silicon_labs|cp210", p, re.I)]
    return {"camara": bool(re.search(r"\b2bc5:", usb)),
            "lidar": bool(lidar), "lidar_puerto": lidar[0] if lidar else None,
            "cable_esp32": any(re.search(r"1a86", p) for p in por_id)}


def salud():
    return {"t": time.time(), "sistema": sistema(), "red": red(), "servicios": servicios(),
            "sensores": sensores()}


# ------------------------------------------------------------------ mapas
def carpeta_mapa(base):
    return MAPAS_2D if base.startswith("mapa2d_") else MAPAS_3D


def info_mapa(base):
    """Lo que dice <base>_info.json (nombre, calidad, lugares…) y qué archivos tiene."""
    if not BASE_RE.match(base or ""):
        return None
    carpeta = carpeta_mapa(base)
    try:
        with open(os.path.join(carpeta, base + "_info.json"), encoding="utf-8") as f:
            info = json.load(f)
    except (OSError, ValueError):
        return None
    archivos = sorted(os.path.basename(p) for p in glob.glob(os.path.join(carpeta, base + "*")))
    tam = sum(os.path.getsize(os.path.join(carpeta, a)) for a in archivos if os.path.isfile(os.path.join(carpeta, a)))
    return {"base": base, "tipo": "2d" if base.startswith("mapa2d_") else "3d", "info": info,
            "archivos": archivos, "tam_mb": round(tam / 1e6, 2)}


def borrar_mapa(base, ocupados=()):
    """Mueve los archivos del mapa a <carpeta>/papelera/ (no se borra nada de verdad)."""
    if not BASE_RE.match(base or ""):
        return False, "Ese mapa no existe."
    if base in ocupados:
        return False, "Ese mapa se está usando ahora."
    carpeta = carpeta_mapa(base)
    archivos = [p for p in glob.glob(os.path.join(carpeta, base + "*")) if os.path.isfile(p)]
    if not archivos:
        return False, "Ese mapa no existe."
    papelera = os.path.join(carpeta, "papelera")
    os.makedirs(papelera, exist_ok=True)
    for p in archivos:
        destino = os.path.join(papelera, os.path.basename(p))
        if os.path.exists(destino):
            destino += time.strftime(".%Y%m%d_%H%M%S")
        shutil.move(p, destino)
    return True, f"Mapa movido a la papelera ({len(archivos)} archivos)."


MEDIR_PY = os.path.join(AQUI, "medir_mapa.py")
GRILLA_MAX_CELDAS = 420          # lado máximo de la grilla que se manda al simulador
_lock_medir = threading.Lock()


def medir_mapa(base):
    """Mide el área y califica el mapa (medir_mapa.py, proceso aparte con nice; 2–30 s)."""
    if not BASE_RE.match(base or ""):
        return {"ok": False, "error": "Ese mapa no existe."}
    if not _lock_medir.acquire(blocking=False):
        return {"ok": False, "error": "Ya se está midiendo un mapa: espera unos segundos."}
    try:
        r = subprocess.run(["nice", "-n", "10", "python3", MEDIR_PY, base], capture_output=True,
                           text=True, timeout=240)
        lineas = [l for l in r.stdout.splitlines() if l.startswith("{")]
        if not lineas:
            return {"ok": False, "error": "No se pudo medir: " + ((r.stderr or "").strip().splitlines() or ["sin salida"])[-1][:200]}
        return json.loads(lineas[-1])
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "La medición tardó demasiado."}
    except (OSError, ValueError) as e:
        return {"ok": False, "error": str(e)[:200]}
    finally:
        _lock_medir.release()


def _yaml_grilla(base):
    carpeta = carpeta_mapa(base)
    if base.startswith("mapa2d_"):
        return os.path.join(carpeta, base + ".yaml")
    return os.path.join(carpeta, base + "_ruta.yaml")


def _medidas_robot():
    d = {"ancho": 0.46, "largo": 0.34}
    conf = leer_conf()
    for k in ("ancho", "largo"):
        try:
            v = float(conf.get("ROBOT_" + k.upper(), d[k]))
            if 0.1 <= v <= 1.5:
                d[k] = v
        except (TypeError, ValueError):
            pass
    return d


def grilla_mapa(base):
    """Grilla de ocupación de un mapa para el simulador de la consola: celdas 0 = libre, 1 = ocupado,
    2 = sin ver, fila 0 en la y mínima, en base64. Con más de GRILLA_MAX_CELDAS por lado se junta
    (una celda ocupada gana). Los 3D usan el plano de navegación (_ruta.yaml); si no lo tienen, se
    hace con «Medir» (medir_mapa.py)."""
    if not BASE_RE.match(base or ""):
        return None
    yaml = _yaml_grilla(base)
    if not os.path.exists(yaml):
        return {"ok": False, "falta": True,
                "error": "Este mapa todavía no tiene plano de navegación: usa «Medir y calificar» en Mapas."}
    import base64
    import numpy as np
    try:
        with open(yaml, encoding="utf-8") as f:
            texto = f.read()
        nombre = re.search(r"^image:\s*(.+)$", texto, re.M).group(1).strip()
        res = float(re.search(r"^resolution:\s*([\d.eE+-]+)", texto, re.M).group(1))
        org = [float(v) for v in re.search(r"^origin:\s*\[([^\]]+)\]", texto, re.M).group(1).split(",")[:2]]
        with open(os.path.join(os.path.dirname(yaml), os.path.basename(nombre)), "rb") as f:
            crudo = f.read()
        # PGM binario (P5): cabecera de texto con comentarios opcionales
        campos, i = [], 0
        while len(campos) < 4:
            while crudo[i:i + 1].isspace():
                i += 1
            if crudo[i:i + 1] == b"#":
                i = crudo.index(b"\n", i) + 1
                continue
            j = i
            while not crudo[j:j + 1].isspace():
                j += 1
            campos.append(crudo[i:j])
            i = j
        if campos[0] != b"P5":
            raise ValueError("formato de imagen no soportado")
        w, h, maxv = int(campos[1]), int(campos[2]), int(campos[3])
        img = np.frombuffer(crudo, np.uint8, w * h, i + 1).reshape(h, w)[::-1]   # fila 0 = y mínima
        p = (255.0 - img.astype(np.float32)) * (255.0 / max(maxv, 1)) / 255.0
        g = np.full((h, w), 2, np.uint8)
        g[p < 0.196 - 1e-6] = 0
        g[p > 0.65] = 1
    except (OSError, ValueError, AttributeError, IndexError) as e:
        return {"ok": False, "error": f"No pude leer el plano del mapa: {e}"}
    paso = max(1, -(-max(w, h) // GRILLA_MAX_CELDAS))
    if paso > 1:
        H, W = -(-h // paso) * paso, -(-w // paso) * paso
        gg = np.full((H, W), 2, np.uint8)
        gg[:h, :w] = g
        b = gg.reshape(H // paso, paso, W // paso, paso)
        ocup = (b == 1).any(axis=(1, 3))
        libre = (b == 0).sum(axis=(1, 3)) * 2 >= paso * paso
        g = np.where(ocup, 1, np.where(libre, 0, 2)).astype(np.uint8)
        h, w, res = g.shape[0], g.shape[1], res * paso
    info = (info_mapa(base) or {}).get("info", {})
    return {"ok": True, "base": base, "nombre": info.get("nombre", base), "res": res, "origen": org,
            "w": int(w), "h": int(h), "celdas": base64.b64encode(np.ascontiguousarray(g).tobytes()).decode(),
            "lugares": [{"nombre": str(l.get("nombre", "")), "x": float(l["x"]), "y": float(l["y"])}
                        for l in info.get("lugares", []) if isinstance(l, dict) and "x" in l and "y" in l],
            "robot": _medidas_robot(), "medicion": info.get("medicion"),
            "calificacion": info.get("calificacion")}


# ------------------------------------------------------------------ ajustes de la consola
def ajustes():
    try:
        with open(AJUSTES_JSON, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    nombre = d.get("nombre") if isinstance(d.get("nombre"), str) and d.get("nombre").strip() else NOMBRE_DEFECTO
    acento = d.get("acento") if isinstance(d.get("acento"), str) and COLOR_RE.fullmatch(d.get("acento")) else ACENTO_DEFECTO
    return {"nombre": nombre, "acento": acento.lower()}


def guardar_ajustes(datos):
    if not isinstance(datos, dict):
        raise ValueError("Datos inválidos.")
    actual = ajustes()
    if "nombre" in datos:
        nombre = re.sub(r"[\x00-\x1f\x7f<>]", "", str(datos["nombre"])).strip()
        if not 1 <= len(nombre) <= 32:
            raise ValueError("El nombre debe tener entre 1 y 32 caracteres.")
        actual["nombre"] = nombre
    if "acento" in datos:
        if not COLOR_RE.fullmatch(str(datos["acento"])):
            raise ValueError("El color debe ser #RRGGBB.")
        actual["acento"] = str(datos["acento"]).lower()
    os.makedirs(os.path.dirname(AJUSTES_JSON), exist_ok=True)
    tmp = AJUSTES_JSON + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(actual, f, ensure_ascii=False)
    os.replace(tmp, AJUSTES_JSON)
    return actual


if __name__ == "__main__":
    _cpu_pct()
    time.sleep(0.5)
    print(json.dumps(salud(), ensure_ascii=False, indent=1))
    print(json.dumps(redes_wifi(), ensure_ascii=False, indent=1)[:800])
