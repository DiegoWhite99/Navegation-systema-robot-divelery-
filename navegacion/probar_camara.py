#!/usr/bin/env python3
"""Prueba agente_camara.py en un mundo 2D: cámara de 58° que no mide a menos de 0.6 m, con ruido, retardo de
motores, ruedas disparejas y personas. Uso: python3 probar_camara.py [semillas] — falla si choca o casi no recorre."""
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from agente import Config
from agente_camara import SECTOR, VISTA, AgenteCamara

R = 0.05
RAYOS = np.radians(np.arange(-29, 29.1, 0.5))


def mundo(cual, rng):
    m = np.zeros((200, 280), bool)                        # 14 x 10 m
    m[:3] = m[-3:] = True
    m[:, :3] = m[:, -3:] = True
    if cual == "oficina":
        m[90:93, :] = True; m[90:93, 60:84] = False; m[90:93, 190:212] = False
        m[93:, 140:143] = True; m[130:154, 140:143] = False
        for _ in range(9):
            a, b = rng.integers(8, 180), rng.integers(50, 262)
            m[a:a + rng.integers(6, 16), b:b + rng.integers(6, 16)] = True
    elif cual == "pasillo":
        m[:, :] = True; m[80:112, 4:276] = False; m[20:112, 230:262] = False; m[20:50, 60:262] = False
    elif cual == "patas":
        for _ in range(30):
            a, b = rng.integers(8, 190), rng.integers(50, 270)
            m[a:a + 2, b:b + 2] = True
    if cual != "pasillo":
        m[80:120, 8:50] = False
    return m


def correr(arg):
    cual, sem = arg
    rng = np.random.default_rng(sem)
    m = mundo(cual, rng)
    cfg = Config(ancho=0.46, largo=0.34)
    ag = AgenteCamara(cfg)
    x, y, th = 1.4, (96 if cual == "pasillo" else 100) * R, rng.uniform(-3, 3)
    v = w = 0.0
    dt, cola, dist, vistas, golpes, persona_g = 0.1, [], 0.0, set(), 0, 0
    perso = np.array([7.0, 4.8])
    esq = np.array([[a, b] for a in np.linspace(-.17, .17, 5) for b in np.linspace(-.23, .23, 6)])
    fw, fg = rng.uniform(.8, 1.2), rng.uniform(.7, 1.3)
    vista = None
    for i in range(int(420 / dt)):
        t = i * dt
        if cual == "personas":
            perso = np.array([7 + 5 * math.sin(t / 9), 5 + 3 * math.sin(t / 7)])
        if i % 1 == 0:                                    # rayos de la cámara (en la nariz)
            cx, cy = x + .17 * math.cos(th), y + .17 * math.sin(th)
            r = np.arange(0.0, 6.0, 0.04)
            X, Y = cx + np.outer(np.cos(th + RAYOS), r), cy + np.outer(np.sin(th + RAYOS), r)
            o = m[np.clip((Y / R).astype(int), 0, 199), np.clip((X / R).astype(int), 0, 279)]
            if cual == "personas":
                o = o | (np.hypot(X - perso[0], Y - perso[1]) < .25)
            k = np.where(o.any(1), o.argmax(1), len(r) - 1)
            d = r[k] * (1 + rng.normal(0, .012, len(k)))
            z = d * np.cos(RAYOS)
            sin = (z < .6) | (rng.random(len(z)) < .1)
            q = ~sin & (z < 4)
            pts = np.column_stack([z[q] + .17, (d * np.sin(RAYOS))[q]])
            g = np.degrees(RAYOS)
            vista = (pts, {s: bool(sin[np.abs(g - s) < SECTOR].mean() > .85) for s in range(-VISTA, VISTA + 1, SECTOR)})
        o = ag.paso(vista, math.degrees(th), v * dt * rng.uniform(.93, 1.07), t)
        cola.append(o)
        o = cola.pop(0) if len(cola) > 2 else cola[0]     # 0.2 s de retardo
        V, Wg = o.vel / 100 * .9 * fw, o.vel * 1.4 * fg
        vo, wo = {"FWD": (V, rng.normal(3, 2)), "LEFT": (V * .7, 25), "RIGHT": (V * .7, -25), "ROTL": (0, Wg),
                  "ROTR": (0, -Wg), "STOP": (0, 0)}[o.cmd]
        v += (vo - v) * .45
        w += (wo - w) * .45
        x += v * math.cos(th) * dt; y += v * math.sin(th) * dt; th += math.radians(w) * dt
        dist += v * dt
        vistas.add((int(x), int(y)))
        e = esq @ np.array([[math.cos(th), math.sin(th)], [-math.sin(th), math.cos(th)]]) + [x, y]
        if m[(e[:, 1] / R).astype(int), (e[:, 0] / R).astype(int)].any():
            golpes += 1
            break
        if cual == "personas" and np.hypot(*(e - perso).T).min() < .25 and v > .05:
            persona_g += 1
            break
    return cual, sem, golpes, persona_g, round(dist, 1), len(vistas), round(t), ag.estado


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 6
    lugares = sys.argv[2].split(",") if len(sys.argv) > 2 else ["oficina", "pasillo", "patas", "personas"]
    casos = [(c, s) for c in lugares for s in range(n)]
    with ProcessPoolExecutor(4) as ex:
        res = list(ex.map(correr, casos))
    mal = 0
    for c in lugares:
        r = [a for a in res if a[0] == c]
        ch, pe = sum(a[2] for a in r), sum(a[3] for a in r)
        mal += ch + (min(a[4] for a in r) < 4)
        print(f"{c:9s} choques {ch}/{n} · persona que se le echa encima {pe}/{n} · recorrido {min(a[4] for a in r)}–{max(a[4] for a in r)} m"
              f" · m² pisados {np.mean([a[5] for a in r]):.0f}" + "".join(f" [semilla {a[1]} a los {a[6]} s]" for a in r if a[2] or a[3]))
    sys.exit(1 if mal else 0)
