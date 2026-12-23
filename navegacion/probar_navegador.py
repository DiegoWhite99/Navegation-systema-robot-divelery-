#!/usr/bin/env python3
"""Prueba navegador.py en mapas REALES guardados y en una oficina: ida y vuelta entre lugares, con la cámara simulada,
ubicación con error y saltos, ruedas disparejas, cajas que no están en el mapa y una persona que se cruza.
Uso: probar_navegador.py [semillas] [mapa ...]   (sin mapa: oficina y el mejor mapa guardado)"""
import base64
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(AQUI, "..", "comandos")]
from agente import Config
from agente_camara import SECTOR, VISTA, sin_fondo
from navegador import OCUPADO, Navegador, Plano
import probar_camara as pc


def cargar(base):
    import consola_sistema as cs
    g = cs.grilla_mapa(base)
    a = np.frombuffer(base64.b64decode(g["celdas"]), np.uint8).reshape(g["h"], g["w"])
    try:
        with open(os.path.join(cs.carpeta_mapa(base), base + "_plano.json")) as f:
            cam = json.load(f).get("camino") or []
    except OSError:
        cam = []
    return a, g["res"], g["origen"], cam


def simular(plano, real, paradas, cfg, rng, cajas=0, persona=False, tope=600, deriva=0.03, registro=None):
    """Un recorrido por `paradas`. real = ocupación verdadera (bool). Devuelve un dict con lo que pasó."""
    R, ox, oy = plano.res, plano.ox, plano.oy
    real = real.copy()
    H, W = real.shape
    x, y = paradas[0]
    caj = 0
    for _ in range(200):                              # cajas en medio de la ruta, donde aún se puede rodear
        if caj >= cajas:
            break
        cam = plano.planear(paradas[0], paradas[1], 0.0)
        if not cam or len(cam) < 25:
            break
        px, py = cam[rng.integers(12, len(cam) - 10)]
        i, j = plano.celda(px + rng.uniform(-.3, .3), py + rng.uniform(-.3, .3))
        k = max(2, int(.12 / R))
        prueba = real.copy()
        prueba[max(0, j - k):j + k, max(0, i - k):i + k] = True
        if prueba[plano.celda(x, y)[1], plano.celda(x, y)[0]] or math.hypot(px - x, py - y) < 1.2:
            continue
        g2 = np.where(prueba, OCUPADO, plano.g)
        q = Plano(g2, R, (ox, oy), (), plano.radio)
        if all(q.planear(a, b, 0.0) for a, b in zip(paradas, paradas[1:])):
            real, caj = prueba, caj + 1
        else:
            break
    cam = plano.planear(paradas[0], paradas[1], 0.0) or [paradas[1]]
    q = cam[min(6, len(cam) - 1)]
    th = math.atan2(q[1] - y, q[0] - x) + rng.uniform(-1, 1)
    nav = Navegador(cfg, plano)
    n = 1
    nav.ir(paradas[1], 0.0)
    v = w = dist = 0.0
    dt, cola = 0.1, []
    fw, fg = rng.uniform(.8, 1.2), rng.uniform(.7, 1.3)
    ex, ey, ea = rng.normal(0, deriva, 3) * [1, 1, 25]
    ry = pc.RAYOS
    esq = np.array([[a, b] for a in np.linspace(-cfg.largo / 2, cfg.largo / 2, 5) for b in np.linspace(-cfg.ancho / 2, cfg.ancho / 2, 6)])
    centro = cam[len(cam) // 2]
    t = 0.0
    fin = "tiempo"
    toques, fase, per_ant = 0, 0.0, None
    for i in range(int(tope / dt)):
        t = i * dt
        per = None
        if persona and t % 60 < 25:                   # camina a 0.24 m/s y se detiene si tiene el robot encima: así, si se
            f = fase + dt / 5                         # tocan, es porque el robot se le fue encima
            sig = np.array([centro[0] + 1.2 * math.sin(f), centro[1] + 1.2 * math.cos(f)])
            if math.hypot(sig[0] - x, sig[1] - y) > 0.60 or per_ant is None:
                fase = f
            per = np.array([centro[0] + 1.2 * math.sin(fase), centro[1] + 1.2 * math.cos(fase)])
            if per_ant is None and math.hypot(per[0] - x, per[1] - y) < 0.8:
                per = None                            # no aparece de la nada encima del robot
        per_ant = per
        cx, cy = x + .17 * math.cos(th), y + .17 * math.sin(th)
        r = np.arange(0.0, 5.0, 0.04)
        X, Y = cx + np.outer(np.cos(th + ry), r), cy + np.outer(np.sin(th + ry), r)
        I, J = ((X - ox) / R).astype(int), ((Y - oy) / R).astype(int)
        den = (I >= 0) & (J >= 0) & (I < W) & (J < H)
        o = np.ones(X.shape, bool)
        o[den] = real[J[den], I[den]]
        if per is not None:
            o |= np.hypot(X - per[0], Y - per[1]) < .22
        k, ve = np.where(o.any(1), o.argmax(1), len(r) - 1), o.any(1)
        d = r[k] * (1 + rng.normal(0, .012, len(k)))
        z = d * np.cos(ry)
        sin = (z < .6) | ~ve | (rng.random(len(z)) < .1)      # más lejos de 5 m tampoco mide
        m = ~sin & (z < 4)
        g = np.degrees(ry)
        junto = np.convolve(sin, np.ones(5), 'same') >= 4      # hueco de verdad, no lecturas sueltas perdidas
        tapa = sin & ~(junto & ~sin_fondo(g, junto, np.where(sin, 0, z)))
        vista = (np.column_stack([z[m] + .17, (d * np.sin(ry))[m]]),
                 {s: bool(tapa[np.abs(g - s) < SECTOR].mean() > .85) for s in range(-VISTA, VISTA + 1, SECTOR)})
        if i % 150 == 0:                              # RTAB-Map reconoce el lugar: el error salta
            ex, ey, ea = rng.normal(0, deriva, 3) * [1, 1, 25]
        ord_ = nav.paso_nav(vista, math.degrees(th), v * dt * rng.uniform(.95, 1.05),
                            (x + ex, y + ey, math.degrees(th) + ea), t)
        if registro is not None and i % 5 == 0:
            registro.append((round(x, 2), round(y, 2), round(math.degrees(th) % 360), nav.estado))
        if nav.llego is not None:
            err = math.dist((x, y), paradas[n])
            if not nav.llego:
                fin = nav.rendido
                break
            n += 1
            if n >= len(paradas):
                fin = "ok"
                break
            nav.ir(paradas[n], t)
        cola.append(ord_)
        ord_ = cola.pop(0) if len(cola) > 2 else cola[0]
        V, Wg = ord_.vel / 100 * .9 * fw, ord_.vel * 1.4 * fg
        vo, wo = {"FWD": (V, rng.normal(3, 2)), "LEFT": (V * .7, 25), "RIGHT": (V * .7, -25), "ROTL": (0, Wg),
                  "ROTR": (0, -Wg), "REV": (-V, 0), "STOP": (0, 0)}[ord_.cmd]
        v += (vo - v) * .45
        w += (wo - w) * .45
        x += v * math.cos(th) * dt; y += v * math.sin(th) * dt; th += math.radians(w) * dt
        dist += abs(v) * dt
        e = esq @ np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]]) + [x, y]
        I, J = ((e[:, 0] - ox) / R).astype(int), ((e[:, 1] - oy) / R).astype(int)
        den = (I >= 0) & (J >= 0) & (I < W) & (J < H)
        if real[J[den], I[den]].any():
            fin = "choque"
            break
        if per is not None and np.hypot(*(e - per).T).min() < .22 and v > .06:
            a = math.degrees(math.atan2(per[1] - y, per[0] - x) - th)
            if abs((a + 180) % 360 - 180) > 50:       # llegó por un lado o por detrás: la cámara no la ve
                fin = "la persona lo tocó de lado"
                break
            fin = "toco a la persona"
            break
    return {"fin": fin, "paradas": n - 1, "de": len(paradas) - 1, "dist": round(dist, 1), "t": round(t), "cajas": caj,
            "lugar": (round(x, 2), round(y, 2)), "estado": nav.estado}


def caso(a):
    donde, sem, cajas, persona = a
    rng = np.random.default_rng(sem)
    cfg = Config(ancho=0.46, largo=0.34)
    if donde == "oficina":
        g = pc.mundo("oficina", rng).astype(np.uint8)
        plano = Plano(g, pc.R, (0.0, 0.0))
        A, B = (1.4, 5.0), (12.5, 2.0 if sem % 2 else 5.2)
        if not plano.planear(A, B, 0.0):
            B = (3.6, 1.5)
        real = g == 1
    else:
        g, res, org, cam = cargar(donde)
        plano = Plano(g, res, org, cam)
        real = plano.g == OCUPADO
        A = tuple(cam[0][:2])
        B = tuple(max(cam, key=lambda p: math.dist(p[:2], A) + rng.uniform(0, 2))[:2])
    r = simular(plano, real, [A, B, A], cfg, rng, cajas, persona)
    return a, r


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 4
    tipos = [k for k in sys.argv[2:] if k in ("libre", "caja", "persona")] or ["libre", "caja", "persona"]
    tipos = [{"libre": (0, False), "caja": (1, False), "persona": (0, True)}[k] for k in tipos]
    lug = [k for k in sys.argv[2:] if k not in ("libre", "caja", "persona")] or ["oficina", "mapa3d_20261211_145326"]
    casos = [(l, s, c, p) for l in lug for (c, p) in tipos for s in range(n)]
    mal = 0
    with ProcessPoolExecutor(4) as ex:
        res = list(ex.map(caso, casos))
    for l in lug:
        for c, p, nom in ((0, False, "libre"), (1, False, "con caja nueva"), (0, True, "con persona")):
            if (c, p) not in tipos:
                continue
            r = [b for a, b in res if a[0] == l and a[2] == c and a[3] == p]
            ok = sum(b["fin"] == "ok" for b in r)
            ch = sum(b["fin"] in ("choque", "toco a la persona") for b in r)
            mal += ch
            otros = [f"[{b['fin']} en {b['lugar']} {b['paradas']}/{b['de']}]" for b in r if b["fin"] != "ok"]
            print(f"{l[-22:]:22s} {nom:15s} ida y vuelta {ok}/{len(r)} · choques {ch} · {np.mean([b['dist'] for b in r]):.0f} m en {np.mean([b['t'] for b in r]):.0f} s {' '.join(otros)[:230]}")
    sys.exit(1 if mal else 0)
