#!/usr/bin/env python3
"""Entrenamiento de las rutas de un mapa con el MISMO programa que maneja el robot (navegador.py), sin el robot.

Toma los lugares y las rutas del mapa (comandos/rutas_mapa.py), y recorre cada tramo de ida y de vuelta en el simulador
con cámara simulada, ruedas disparejas, ubicación con error, cajas que no están en el mapa y personas que se cruzan.
De ahí sale, por tramo, la velocidad más alta con la que siempre llegó sin tocar nada: mision.py la usa cuando la persona
la aplica (rutas_aprendidas.json); un tramo sin entrenar va a 20 %. Lo lanza comandos/entrenamiento.py; el resultado tiene
la misma forma que el de entrenar_sim.py (el del LIDAR), así la consola lo muestra igual."""
import argparse
import math
import os
import sys
import time
from dataclasses import replace
from multiprocessing import Pool

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(AQUI, "..", "comandos")]
import entrenar_sim as E  # noqa: E402
import probar_navegador as P  # noqa: E402
import rutas_mapa as rm  # noqa: E402
from navegador import OCUPADO, Plano  # noqa: E402

VELS = {"rapido": (20, 28), "normal": (16, 20, 25, 30), "completo": (14, 17, 20, 23, 26, 30)}
CASOS = [(0, False), (1, False), (0, True), (1, True)]     # (cajas nuevas, persona que se cruza)
VEL_MAX = 30                                                # la cámara no ve a menos de 0.6 m
_plano = {}


def plano_de(base, radio):
    if base not in _plano:
        a, res, org, cam = P.cargar(base)
        _plano[base] = Plano(a, res, org, cam, radio)
    return _plano[base]


def tramo(a):
    base, cfg, desde, hasta, vel, cajas, persona, semilla = a
    plano = plano_de(base, cfg.ancho / 2 + 0.05)
    plano.nuevo[:] = -1e9                                   # cada recorrido empieza sin memoria de cajas
    plano.desde[:] = 1e9
    c = replace(cfg, vel=vel, vel_min=min(cfg.vel_min, vel))
    reg = []
    r = P.simular(plano, plano.g == OCUPADO, [desde, hasta], c, np.random.default_rng(semilla), cajas, persona, 240, registro=reg)
    r["traza"] = [[round(k * 0.5, 1), x, y, round(math.radians(g), 3)] for k, (x, y, g, _) in enumerate(reg)]
    return r


def calificar(rs):
    rs = [r for r in rs if r["fin"] != "la persona lo tocó de lado"]     # lo tocaron desde donde no ve: no es del robot
    n = max(1, len(rs))
    ok = [r for r in rs if r["fin"] == "ok"]
    ch = sum(r["fin"] in ("choque", "toco a la persona") for r in rs)
    spm = sum(r["t"] for r in ok) / max(0.3, sum(r["dist"] for r in ok)) if ok else 30.0
    exito = len(ok) / n
    return dict(nota=round(100 * exito - 100 * ch / n - 0.8 * min(spm, 30), 1), exito=round(exito, 3), choques=ch,
                roces_s=0, s_por_m=round(spm, 2), pruebas=len(rs))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--mapa", required=True)
    ap.add_argument("--nivel", default="normal", choices=list(VELS))
    ap.add_argument("-j", type=int, default=3)
    a = ap.parse_args()
    t0, base = time.time(), a.mapa
    E.avance(estado="preparando", mapa=base, texto="Cargando el mapa y sus rutas…", avance=0.0)
    d, cfg = rm.leer(base), E.config_robot()
    cfg.vel, cfg.vel_giro = min(cfg.vel, VEL_MAX), min(cfg.vel_giro, VEL_MAX)
    plano = plano_de(base, cfg.ancho / 2 + 0.05)
    tramos, sin_paso = {}, []
    cadenas = [r["paradas"] for r in d["rutas"]] + [[d["lugares"][0], l] for l in d["lugares"][1:] if not l.get("auto")]
    for ps in cadenas:
        for p, q in zip(ps, ps[1:]):
            for x, y in ((p, q), (q, p)):
                k = (x["nombre"], y["nombre"])
                if k in tramos or k in sin_paso:
                    continue
                cam = plano.planear((x["x"], x["y"]), (y["x"], y["y"]), 0.0)
                if cam and math.dist((x["x"], x["y"]), (y["x"], y["y"])) > 0.6:
                    tramos[k] = ((x["x"], x["y"]), (y["x"], y["y"]), cam)
                elif not cam:
                    sin_paso.append(k)
    if not tramos:
        texto = "Este mapa no tiene rutas por donde quepa el robot: marca lugares en Mapas o recórrelo mejor."
        E.avance(estado="error", mapa=base, texto=texto)
        sys.exit(texto)
    nombres = list(tramos)[:{"rapido": 4, "normal": 10, "completo": 20}[a.nivel]]
    vels, casos = VELS[a.nivel], CASOS * {"rapido": 2, "normal": 4, "completo": 6}[a.nivel]
    trabajos = [(k, v, (base, cfg, tramos[k][0], tramos[k][1], v, c, p, 7919 * i + 13 * n))   # misma semilla en cada velocidad
                for v in vels for i, k in enumerate(nombres) for n, (c, p) in enumerate(casos)]
    sesion, total, res, recientes = time.strftime("%Y%m%d_%H%M%S"), len(trabajos), {}, []
    print(f"Mapa {base}: {len(nombres)} tramos × {len(vels)} velocidades × {len(casos)} casos = {total} recorridos", flush=True)
    E.registrar_sesion(sesion=sesion, evento="empieza", inicio=time.strftime("%Y-%m-%d %H:%M:%S"), mapa=base, mapa_nombre=d["mapa"],
                       variantes=len(vels), pruebas=len(casos), rutas=len(nombres), total=total, dataset=None)
    with Pool(max(1, a.j), initializer=E._init) as pool:
        for n, r in enumerate(pool.imap(tramo, [t[2] for t in trabajos]), 1):
            k, v, _ = trabajos[n - 1]
            res.setdefault((k, v), []).append(r)
            ruta, choco = f"{k[0]} → {k[1]}", r["fin"] in ("choque", "toco a la persona")
            nombre = f"v{v}_{n:03d}"
            recientes = ([dict(hora=time.strftime("%H:%M:%S"), archivo=nombre, ruta=ruta, variante=vels.index(v) + 1,
                               llego=r["fin"] == "ok", choques=int(choco), t=r["t"])] + recientes)[:25]
            E.avance(estado="entrenando", mapa=base, sesion=sesion, avance=round(n / total, 3), hechos=n, total=total, en_curso=[],
                     recientes=recientes, segundos=round(time.time() - t0), texto=f"Recorrido {n} de {total} · {ruta} a {v} %",
                     ultima=dict(archivo=nombre, ruta=ruta, variante=vels.index(v) + 1, vel=v, llego=r["fin"] == "ok", choques=int(choco),
                                 camino=[[round(x, 2), round(y, 2)] for x, y in tramos[k][2][::3]], traza=r.pop("traza")))
    por_vel = {v: calificar([r for (k, w), rs in res.items() if w == v for r in rs]) for v in vels}
    rutas, mejores = [], []
    for k in nombres:
        # segura = ni un toque a esa velocidad ni a las más lentas, y llegó en 9 de cada 10 (si no, esperó o se rindió)
        segura = None
        for v in vels:
            q = calificar(res[(k, v)])
            if q["choques"]:
                break
            segura = v if q["exito"] >= 0.9 else segura
        cam = tramos[k][2]
        hol = min(float(plano.d_mapa[plano.celda(x, y)[1], plano.celda(x, y)[0]]) for x, y in cam) - cfg.ancho / 2
        rutas.append(dict(desde=k[0], hasta=k[1], puntos=[[round(x, 3), round(y, 3)] for x, y in cam[::2] + cam[-1:]],
                          largo_m=round(sum(math.dist(p, q) for p, q in zip(cam, cam[1:])), 2), holgura_min_m=round(hol, 3),
                          vel_segura=segura, aprobada=segura is not None))
        mejores += res[(k, segura)] if segura else res[(k, vels[0])]
    ref = min(vels, key=lambda v: abs(v - cfg.vel))
    seguras = [r["vel_segura"] for r in rutas if r["vel_segura"]]
    q, vel = calificar(mejores), max(seguras) if seguras else vels[0]
    conf0 = dict(AGENTE_VEL=cfg.vel, AGENTE_VEL_MIN=cfg.vel_min, AGENTE_VEL_GIRO=cfg.vel_giro)
    out = dict(version=2, motor="navegador", mapa=base, mapa_nombre=d["mapa"], fecha=time.strftime("%Y-%m-%d %H:%M:%S"),
               segundos=round(time.time() - t0), recorridos=total, actual=dict(conf=conf0, **por_vel[ref]),
               aprendido=dict(conf={}, **q),
               mejora=round(q["nota"] - por_vel[ref]["nota"], 1),
               # se pueden usar las rutas aprobadas; las demás siguen a la velocidad de «sin entrenar»
               listo_para_aplicar=bool(seguras) and q["choques"] == 0,
               limites_esp32=dict(vel_max_pct=int(vel), vel_giro_max_pct=int(cfg.vel_giro)), rutas=rutas,
               por_velocidad={str(v): c for v, c in por_vel.items()}, sin_paso=[f"{x} → {y}" for x, y in sin_paso],
               fallas=[dict(ruta=f"{k[0]} → {k[1]}", vel=v, fin=r["fin"], lugar=r["lugar"]) for (k, v), rs in res.items() for r in rs if r["fin"] != "ok"][:60])
    carpeta = os.path.join(E.SALIDA, base)
    E.escribir_json(os.path.join(carpeta, sesion + ".json"), out)
    E.escribir_json(os.path.join(carpeta, "ultimo.json"), out)
    E.registrar_sesion(sesion=sesion, evento="termina", fin=time.strftime("%Y-%m-%d %H:%M:%S"), mapa=base, recorridos=total, nota=q["nota"],
                       nota_antes=por_vel[ref]["nota"], exito=q["exito"], choques=q["choques"], listo=out["listo_para_aplicar"],
                       segundos=out["segundos"], dataset=None, mb=0)
    E.avance(estado="listo", mapa=base, sesion=sesion, avance=1.0, recientes=recientes, segundos=out["segundos"],
             texto=f"Terminé de practicar: {len(seguras)} de {len(rutas)} tramos aprobados, {total} recorridos.",
             mejor=dict(variante=0, **q))
    print("por velocidad:", {v: (c["exito"], c["choques"]) for v, c in por_vel.items()})
    print("tramos:", {f"{r['desde']}→{r['hasta']}": r["vel_segura"] for r in rutas}, "sin paso:", sin_paso)


if __name__ == "__main__":
    main()
