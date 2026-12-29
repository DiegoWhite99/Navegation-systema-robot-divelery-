"""Cosmos al volante (consola: Asistente, Simulador y Mapas; /sistema/cosmos/...).

La persona escribe, Cosmos (local, sin internet) lo convierte en UNA orden de una lista cerrada (JSON con esquema) y
esta máquina la ejecuta: ir a un lugar, hacer una ruta del mapa N veces, explorar, entrenar, mirar… El que mueve el
robot es navegacion/mision.py con la cámara de profundidad; Cosmos no decide si hay paso (medido: no lo distingue).
«Para» no espera a Cosmos: se cumple al instante. Moverse exige el permiso del botón (robot_web /api/mision)."""
import json
import os
import re
import threading
import time
import urllib.error
import unicodedata
import urllib.request

import asistente
import consola_sistema as cs
import entrenamiento
import rutas_mapa as rm

MAX_MENSAJES = 80
MISION_JSON = os.path.join(os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam"), "mision.json")
MAPA_ACTIVO = os.path.expanduser("~/.config/robot_delivery/mapa_activo")
ALTO = re.compile(r"^\W*(para|pare|párate|parate|paren|stop|alto|deten|detén|detente|deténgase|detengase|frena|frene|quieto|quieta|"
                  r"cancela|cancelar)\b(\W*(ya|ahora|mismo|todo|la|misión|mision|ruta|por|favor|robot|cosmos|ahí|ahi|quieto|stop|para))*\W*$", re.I)
ACCIONES = {"ir": "ir a un lugar", "ruta": "recorrer una ruta guardada", "explorar": "conocer un sitio nuevo y hacer un mapa",
            "entrenar": "practicar en el simulador", "parar": "detenerse", "mirar": "pregunta por lo que ve la cámara",
            "donde": "pregunta en qué lugar está el robot", "conversar": "saludo o cualquier otra cosa"}

_lock = threading.RLock()
_msgs, _n, _turno, _ocupado, _hist = [], 0, 0, "", []


def _decir(de, texto):
    global _n
    with _lock:
        _n += 1
        _msgs.append({"n": _n, "de": de, "texto": str(texto)[:2000]})
        del _msgs[:-MAX_MENSAJES]


def _json(ruta):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def api(ruta, datos=None):
    base = os.environ.get("MOTORES_URL") or f"http://127.0.0.1:{cs.leer_conf().get('PUERTO_WEB', '6395')}"
    cuerpo = None if datos is None else json.dumps(datos).encode()
    try:
        with urllib.request.urlopen(urllib.request.Request(base + ruta, cuerpo, {"Content-Type": "application/json"}), timeout=6) as r:
            return json.loads(r.read() or b"{}")
    except (OSError, ValueError):
        return {"ok": False, "error": "El servidor del robot no responde."}


def mision():
    m = _json(MISION_JSON)
    m["activa"] = bool(m.get("activa")) and time.time() - m.get("t", 0) < 3
    return m


def estado():
    with _lock:
        return {"ok": True, "mensajes": list(_msgs), "ocupado": bool(_ocupado), "que": _ocupado, "mapa": mapa_activo()}


# ------------------------------------------------------------------ mapa con el que se trabaja
def mapa_activo(nuevo=None):
    if nuevo:
        rm.leer(nuevo)                                     # valida
        os.makedirs(os.path.dirname(MAPA_ACTIVO), exist_ok=True)
        with open(MAPA_ACTIVO, "w") as f:
            f.write(nuevo)
        return nuevo
    try:
        with open(MAPA_ACTIVO) as f:
            b = f.read().strip()
        if rm.leer(b)["listo"]:
            return b
    except (OSError, rm.Error):
        pass
    for m in sorted((n[:-len("_info.json")] for n in os.listdir(cs.carpeta_mapa("mapa3d_20260101_000000")) if n.endswith("_info.json")), reverse=True):
        try:
            d = rm.leer(m)
        except rm.Error:
            continue
        if d["listo"] and d["rutas"]:
            return m
    return None


# ------------------------------------------------------------------ mover (lo usan el chat y los botones)
def lanzar(base, destino, veces=1, ida_vuelta=False, pose=None, origen="persona"):
    """(ok, texto)"""
    try:
        p = rm.plan(base, destino, veces, ida_vuelta, pose)
    except (rm.Error, ValueError, KeyError, TypeError) as e:
        return False, str(e) if isinstance(e, rm.Error) else "Datos inválidos."
    r = api("/api/mision", {"accion": "empezar", "plan": p, "origen": origen})
    if not r.get("ok"):
        return False, r.get("error") or "No se pudo empezar."
    mapa_activo(base)
    return True, f"Hago {rm.en_palabras(p)} en «{p['mapa']}». Primero me ubico en el mapa."


# ------------------------------------------------------------------ Cosmos
def _entender(texto, d):
    nombres = [l["nombre"] for l in d["lugares"]] + [r["nombre"] for r in d["rutas"]]
    esquema = {"type": "object", "properties": {
        "accion": {"type": "string", "enum": list(ACCIONES)}, "destino": {"type": "string", "enum": nombres + ["ninguno"]},
        "veces": {"type": "integer", "minimum": 1, "maximum": 20}, "ida_vuelta": {"type": "boolean"}},
        "required": ["accion", "destino", "veces", "ida_vuelta"]}
    l0 = d["lugares"][0]["nombre"] if d["lugares"] else "Inicio"
    r0 = d["rutas"][0]["nombre"] if d["rutas"] else "ninguno"
    sistema = ("Traduces lo que dice la persona a una orden para un robot de reparto.\nLugares: "
               + (", ".join(l["nombre"] for l in d["lugares"]) or "ninguno") + ".\nRutas: "
               + (", ".join(r["nombre"] for r in d["rutas"]) or "ninguna") + ".\nAcciones: "
               + "; ".join(f"{k} = {v}" for k, v in ACCIONES.items())
               + f'.\nSi no nombra un lugar o ruta que exista, destino es ninguno.\nEjemplos: "ve a {l0}" -> ir, {l0}, 1, false. '
                 f'"haz el recorrido ida y vuelta 3 veces" -> ruta, {r0}, 3, true. "ejecuta esta ruta" -> ruta, {r0}, 1, false. '
                 '"qué hay al frente" -> mirar, ninguno, 1, false. "dónde estás" -> donde, ninguno, 1, false. '
                 '"en qué parte vas" -> donde, ninguno, 1, false. "entrena esta ruta" -> entrenar, ninguno, 1, false.')
    cuerpo = {"messages": [{"role": "system", "content": sistema}, {"role": "user", "content": texto}], "temperature": 0,
              "max_tokens": 120, "response_format": {"type": "json_schema", "json_schema": {"name": "orden", "strict": True, "schema": esquema}}}
    with urllib.request.urlopen(urllib.request.Request(asistente.COSMOS_URL + "/v1/chat/completions", json.dumps(cuerpo).encode(),
                                                       {"Content-Type": "application/json"}), timeout=60) as r:
        o = json.loads(json.loads(r.read())["choices"][0]["message"]["content"])
    asistente.usar()
    return o


def _llano(s):
    return "".join(c for c in unicodedata.normalize("NFD", str(s).lower()) if unicodedata.category(c) != "Mn")


def _corregir(texto, accion, destino, d):
    """Cosmos confunde «sigue la ruta pasillo 4» con ir al Inicio: manda el nombre que la persona sí escribió y, si pidió una
    ruta sin nombrar un lugar, es la ruta del mapa."""
    t, rutas = _llano(texto), [r["nombre"] for r in d["rutas"]]
    if accion not in ("ir", "ruta"):
        return destino
    for n in sorted(rutas + [x["nombre"] for x in d["lugares"]], key=len, reverse=True):
        if _llano(n) in t:
            return n
    pide_ruta = accion == "ruta" or re.search(r"\b(ruta|recorrido|recorre\w*|circuito|pasillo|mapa)\b", t)
    return rutas[0] if pide_ruta and rutas and destino not in rutas else destino


def _encender(turno):
    if asistente._listo():
        return True
    ok, texto = asistente.encender()
    if not ok:
        _decir("sistema", f"No pude encender a Cosmos: {texto} Los botones «Ir» de Mapas funcionan sin él.")
        return False
    fin = time.monotonic() + 120
    while time.monotonic() < fin and turno == _turno:
        if asistente._listo():
            return True
        time.sleep(1)
    if turno == _turno:
        _decir("sistema", asistente.estado()["error"] or "Cosmos no terminó de encender. Inténtalo otra vez.")
    return False


def _donde():
    u, m = api("/api/ubicacion"), mision()
    if m["activa"]:
        queda = f", me faltan {m['queda_m']} m" if m.get("queda_m") else ""
        return f"Voy a {m.get('destino')}{queda} (parada {m.get('parada')} de {m.get('paradas')}). {m.get('texto', '')}"
    p = u.get("pose") or {}
    if u.get("vivo") and u.get("estado") == "ubicado" and "x" in p:
        lug = rm.leer(u["base"])["lugares"]
        if lug:
            c = min(lug, key=lambda l: (l["x"] - p["x"]) ** 2 + (l["y"] - p["y"]) ** 2)
            return f"Estoy a {((c['x'] - p['x']) ** 2 + (c['y'] - p['y']) ** 2) ** .5:.1f} m de «{c['nombre']}»."
    return "Todavía no sé dónde estoy: me ubico en el mapa cuando empiezo una ruta, o con «Ubicarme aquí» en Mapas."


def _entrenar(base, turno):
    asistente.apagar()                                      # el entrenamiento necesita la memoria
    fin = time.monotonic() + 25
    while asistente._activo() and time.monotonic() < fin:
        time.sleep(0.5)
    error = entrenamiento.empezar(base, "normal")
    if error:
        return _decir("cosmos", error)
    _decir("cosmos", "Empiezo a practicar las rutas de este mapa en el simulador. El robot no se mueve; te aviso al terminar.")

    def esperar():
        while entrenamiento.estado(base)["corriendo"]:
            time.sleep(3)
        r = entrenamiento.estado(base)
        res = r.get("resultado") or {}
        rutas = res.get("rutas") or []
        _decir("cosmos", (r["avance"].get("texto") or "Terminé de practicar.") + (
            f" Rutas aprobadas: {sum(x['aprobada'] for x in rutas)} de {len(rutas)}. Revísalas en el Simulador y pulsa «Aplicar» para usarlas."
            if rutas and r["avance"].get("estado") == "listo" else ""))
    threading.Thread(target=esperar, daemon=True).start()


def _turno_de(texto, base, turno):
    global _ocupado, _hist
    try:
        if mision()["activa"]:
            return _decir("cosmos", _donde() + " Para darme otra orden, primero escribe «para».")
        d = rm.leer(base) if base else {"lugares": [], "rutas": [], "mapa": "ninguno"}
        if not _encender(turno):
            return
        _ocupado = "Cosmos está pensando…"
        o = _entender(texto, d)
        if turno != _turno:
            return
        a, destino = o["accion"], o["destino"]
        destino = _corregir(texto, a, destino, d)
        if a == "parar":
            return detener()
        if a in ("ir", "ruta"):
            if not base:
                return _decir("cosmos", "Todavía no hay un mapa con rutas: haz uno con «Empezar un mapa nuevo» o con «Explorar solo».")
            if destino == "ninguno":
                return _decir("cosmos", "No encontré ese lugar. En «" + d["mapa"] + "» conozco: "
                              + ", ".join(x["nombre"] for x in d["lugares"] + d["rutas"]) + ".")
            ok, t = lanzar(base, destino, o["veces"], o["ida_vuelta"], origen="cosmos")
            return _decir("cosmos", t)
        if a == "explorar":
            r = api("/api/mision", {"accion": "explorar", "origen": "cosmos"})
            return _decir("cosmos", "Voy a explorar y hacer un mapa nuevo. Me apago mientras tanto para dejarle la memoria al mapa."
                          if r.get("ok") else r.get("error") or "No pude empezar a explorar.")
        if a == "entrenar":
            return _entrenar(base, turno) if base else _decir("cosmos", "Primero necesito un mapa.")
        if a == "donde":
            return _decir("cosmos", _donde())
        _ocupado = "Cosmos está mirando…"
        r = "".join(asistente.preguntar(texto, _hist)).strip()
        if turno == _turno:
            _decir("cosmos", r or "No supe qué responder.")
            _hist = (_hist + [{"role": "user", "content": texto}, {"role": "assistant", "content": r}])[-4:]
    except (OSError, ValueError, KeyError, rm.Error) as e:
        if turno == _turno:
            _decir("sistema", f"No pude hablar con Cosmos: {e}")
    finally:
        if turno == _turno:
            _ocupado = ""


def detener():
    r = api("/api/mision", {"accion": "detener"})
    _decir("cosmos", "Me detuve." if r.get("ok") else "No pude confirmar la parada: usa el botón STOP.")


def enviar(texto, base=None):
    global _turno, _ocupado
    texto = " ".join(str(texto or "").split())[:500]
    if not texto:
        return "Escribe algo."
    if ALTO.match(texto):
        with _lock:
            _turno, _ocupado = _turno + 1, ""
        _decir("yo", texto)
        detener()
        return None
    try:
        base = mapa_activo(base or None)
    except rm.Error as e:
        return str(e)
    with _lock:
        if _ocupado:
            return "Espera: Cosmos está con la orden anterior."
        _turno, _ocupado = _turno + 1, "Cosmos está pensando…" if asistente._listo() else "Encendiendo a Cosmos (unos 45 s)…"
        t = _turno
    _decir("yo", texto)
    threading.Thread(target=_turno_de, args=(texto, base, t), daemon=True).start()
    return None


def cortar():
    global _turno, _ocupado
    with _lock:
        habia = bool(_ocupado)
        _turno, _ocupado = _turno + 1, ""
    return habia
