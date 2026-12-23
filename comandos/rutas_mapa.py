"""Lugares y rutas de un mapa guardado, y el plan de una misión (navegacion/mision.py los recorre).

Los lugares están en <mapa>_info.json ("lugares", los mismos de siempre) y las rutas en "rutas": [{nombre, paradas:[nombre…]}].
Todo mapa 3D trae además, sin guardarlos: «Inicio», «Punto más lejano» y la ruta «Recorrido del mapa» (por donde ya pasó)."""
import json
import math
import os
import threading

import consola_sistema as cs

INICIO, LEJOS, RECORRIDO, AQUI = "Inicio", "Punto más lejano", "Recorrido del mapa", "Donde empecé"
_lock = threading.Lock()


class Error(ValueError):
    pass


def _ruta(base, fin):
    if not cs.BASE_RE.match(base or "") or not base.startswith("mapa3d_"):
        raise Error("Escoge un mapa 3D.")
    return os.path.join(cs.carpeta_mapa(base), base + fin)


def _json(ruta):
    try:
        with open(ruta, encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def leer(base):
    info = _json(_ruta(base, "_info.json"))
    cam = [tuple(map(float, p[:2])) for p in _json(_ruta(base, "_plano.json")).get("camino") or []]
    lug = [{"nombre": str(l["nombre"]), "x": float(l["x"]), "y": float(l["y"])}
           for l in info.get("lugares") or [] if isinstance(l, dict) and l.get("nombre") and "x" in l and "y" in l]
    suyos = {l["nombre"].lower() for l in lug}
    rutas = []
    if len(cam) > 3:
        lejos = max(cam, key=lambda p: math.dist(p, cam[0]))
        for nombre, p in ((INICIO, cam[0]), (LEJOS, lejos)):
            if nombre.lower() not in suyos:
                lug.append({"nombre": nombre, "x": round(p[0], 2), "y": round(p[1], 2), "auto": True})
        pasos, andado = [cam[0]], 0.0
        for a, b in zip(cam, cam[1:]):
            andado += math.dist(a, b)
            if andado >= 2.5 and min(math.dist(b, q) for q in pasos) >= 1.5:
                pasos.append(b)
                andado = 0.0
        if len(pasos) == 1 and math.dist(lejos, cam[0]) > 0.8:
            pasos.append(lejos)
        if len(pasos) > 1:
            rutas.append({"nombre": RECORRIDO, "auto": True, "paradas": [
                {"nombre": INICIO if k == 0 else f"Paso {k}", "x": round(p[0], 2), "y": round(p[1], 2)} for k, p in enumerate(pasos)]})
    por = {l["nombre"]: l for l in lug}
    for r in info.get("rutas") or []:
        p = [por[n] for n in r.get("paradas", []) if n in por]
        if len(p) == len(r.get("paradas", [])) and p:
            rutas.append({"nombre": r["nombre"], "paradas": [{k: q[k] for k in ("nombre", "x", "y")} for q in p]})
    return {"base": base, "mapa": info.get("nombre") or base, "lugares": lug, "rutas": rutas,
            "listo": os.path.exists(_ruta(base, "_ruta.yaml")) and os.path.exists(_ruta(base, ".db"))}


def _guardar(base, cambiar):
    with _lock:
        ruta = _ruta(base, "_info.json")
        info = _json(ruta)
        if not info and os.path.exists(ruta):
            raise Error("No pude leer los datos de ese mapa: no lo toco.")
        cambiar(info)
        with open(ruta + ".tmp", "w", encoding="utf-8") as f:
            json.dump(info, f, ensure_ascii=False, indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(ruta + ".tmp", ruta)


def _nombre(n):
    n = " ".join(str(n or "").split())[:40]
    if not n:
        raise Error("Falta el nombre.")
    return n


def _cabe(base, x, y):
    """¿Hay piso conocido ahí y espacio para el robot?"""
    import base64

    import numpy as np
    g = cs.grilla_mapa(base) or {}
    if not g.get("ok"):
        raise Error(g.get("error") or "Ese mapa no tiene plano de navegación.")
    a = np.frombuffer(base64.b64decode(g["celdas"]), np.uint8).reshape(g["h"], g["w"])
    j, i = np.mgrid[0:g["h"], 0:g["w"]]
    d = np.hypot(g["origen"][0] + (i + .5) * g["res"] - x, g["origen"][1] + (j + .5) * g["res"] - y)
    cam = _json(_ruta(base, "_plano.json")).get("camino") or []
    if any(math.dist(p[:2], (x, y)) < 0.3 for p in cam):
        return
    if (a[d < 0.24] == 1).any():
        raise Error("Ahí no cabe el robot: hay algo muy cerca. Marca un punto con más espacio.")
    if not (d < 0.24).any() or (a[d < 0.24] == 0).mean() < 0.6:
        raise Error("Ese punto no es piso conocido del mapa.")


def poner_lugar(base, nombre, x, y):
    nombre, x, y = _nombre(nombre), float(x), float(y)
    if not (math.isfinite(x) and math.isfinite(y)):
        raise Error("Punto inválido.")
    if nombre.lower() == AQUI.lower():
        raise Error("Ese nombre lo usa el robot: escoge otro.")
    _cabe(base, x, y)

    def cambiar(info):
        otros = [l for l in info.get("lugares") or [] if str(l.get("nombre", "")).lower() != nombre.lower()]
        info["lugares"] = otros + [{"nombre": nombre, "x": round(x, 3), "y": round(y, 3), "z": 0.0}]
    _guardar(base, cambiar)
    return f"Lugar «{nombre}» guardado."


def quitar_lugar(base, nombre):
    usa = [r["nombre"] for r in _json(_ruta(base, "_info.json")).get("rutas") or [] if nombre in r.get("paradas", [])]
    if usa:
        raise Error(f"La ruta «{usa[0]}» pasa por ahí: quita primero la ruta.")
    _guardar(base, lambda i: i.update(lugares=[l for l in i.get("lugares") or [] if l.get("nombre") != nombre]))
    return f"Quité «{nombre}»."


def poner_ruta(base, nombre, paradas):
    nombre, hay = _nombre(nombre), {l["nombre"] for l in leer(base)["lugares"]}
    paradas = [str(p) for p in paradas or []][:30]
    if nombre.lower() == RECORRIDO.lower():
        raise Error("Ese nombre ya lo usa la ruta automática.")
    if len(paradas) < 2 or not set(paradas) <= hay:
        raise Error("Una ruta necesita al menos dos lugares del mapa.")
    if any(a == b for a, b in zip(paradas, paradas[1:])):
        raise Error("Hay un lugar repetido dos veces seguidas.")

    def cambiar(info):
        info["rutas"] = [r for r in info.get("rutas") or [] if r.get("nombre", "").lower() != nombre.lower()] \
            + [{"nombre": nombre, "paradas": paradas}]
    _guardar(base, cambiar)
    return f"Ruta «{nombre}» guardada."


def quitar_ruta(base, nombre):
    _guardar(base, lambda i: i.update(rutas=[r for r in i.get("rutas") or [] if r.get("nombre") != nombre]))
    return f"Quité la ruta «{nombre}»."


def plan(base, destino, veces=1, ida_vuelta=False, pose=None):
    """Plan para mision.py: `destino` es el nombre de una ruta o de un lugar."""
    d = leer(base)
    if not d["listo"]:
        raise Error("A ese mapa le falta el plano de navegación: usa «Medir y calificar» en Mapas.")
    n = str(destino or "").strip().lower()
    veces = max(1, min(20, int(veces or 1)))
    ruta = next((r for r in d["rutas"] if r["nombre"].lower() == n), None)
    lugar = next((l for l in d["lugares"] if l["nombre"].lower() == n), None)
    if ruta:
        paradas, nombre = ruta["paradas"], ruta["nombre"]
    elif lugar:
        paradas, nombre = [{k: lugar[k] for k in ("nombre", "x", "y")}], lugar["nombre"]
        if ida_vuelta or veces > 1:                      # ir y volver a donde estaba
            paradas, ida_vuelta = [{"nombre": AQUI, "aqui": True}] + paradas, True
    else:
        raise Error(f"En el mapa «{d['mapa']}» no hay ningún lugar ni ruta que se llame «{destino}».")
    p = {"base": base, "mapa": d["mapa"], "nombre": nombre, "paradas": paradas, "veces": veces, "ida_vuelta": bool(ida_vuelta)}
    if pose:
        p["pose"] = {k: float(pose[k]) for k in ("x", "y", "yaw")}
    return p


def en_palabras(p):
    como = " ida y vuelta" if p["ida_vuelta"] else ""
    return f"«{p['nombre']}»{como}" + (f", {p['veces']} veces" if p["veces"] > 1 else "")
