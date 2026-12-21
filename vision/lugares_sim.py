#!/usr/bin/env python3
"""Fase 2 · Datos simulados para reconocer lugares: vistas de cámara generadas desde la nube de un
mapa, con la pose exacta, en lugares y ángulos por donde el robot real nunca pasó.

Dos clases de conjunto (datasets/lugares/<base>/sim_<tipo>_<AAAAMMDD_HHMMSS>/, formato en
lugares_comun.py):
  rejilla  vistas limpias cada --paso m (0.3) y cada --giro grados (10) sobre el piso navegable:
           la «memoria» del mapa con la que se compara lo que ve el robot (índice de lugares_red.py)
  azar     -n vistas al azar con randomización para entrenar (ruido de profundidad que crece con la
           distancia, huecos, personas y cajas que tapan, luz y color distintos, altura y cabeceo
           de la cámara movidos un poco): lo que separa la simulación del campo real
El piso navegable sale del plano _ruta.yaml del mapa (celdas libres a más de medio robot + 6 cm de
lo ocupado); sin él, alrededor de las poses reales. Altura y cabeceo de la cámara: los de los
cuadros reales del mapa (la cámara va fija al robot).

Uso (Python de vision/.venv, sin ROS):
  .venv/bin/python lugares_sim.py <base> rejilla [--paso 0.3] [--giro 10]   (~4 min, ~6000 vistas)
  .venv/bin/python lugares_sim.py <base> azar [-n 2000] [--semilla 1]
"""
import argparse
import math
import os
import sys
import time
from datetime import datetime

import cv2
import numpy as np

import lugares_comun as L
from vista_camara import Nube


def camara_tipica(base):
    """(z, cabeceo) medianos de los cuadros reales; sin ellos, la cámara al nivel del origen."""
    c = os.path.join(L.carpeta_mapa(base), "real")
    if os.path.exists(os.path.join(c, "datos.npz")):
        d, _ = L.cargar_conjunto(c)
        if len(d["pose"]):
            return float(np.median(d["pose"][:, 2])), float(np.median(d["pose"][:, 4])), d["pose"]
    return 0.0, 0.0, np.zeros((0, 5), np.float32)


def puntos_libres(base, poses_reales):
    """Centros posibles del robot (Nx2, en m) y de dónde salen."""
    ruta = os.path.join(L.MAPAS_3D, base + "_ruta.yaml")
    if os.path.exists(ruta):
        grid, res, ox, oy = L.cargar_grilla(ruta)
        conf = L.leer_conf()
        radio = L.num_conf(conf, "ROBOT_ANCHO", 0.46, 0.1, 2.0) / 2 + 0.06
        libre = (grid == 0).astype(np.uint8)
        no_ocupado = (grid != 100).astype(np.uint8)
        dist = cv2.distanceTransform(no_ocupado, cv2.DIST_L2, 5) * res
        ok = (libre > 0) & (dist > radio)
        filas, cols = np.nonzero(ok)
        if len(filas) >= 20:
            return np.stack([ox + (cols + 0.5) * res, oy + (filas + 0.5) * res], axis=1), "ruta"
    if len(poses_reales):
        rng = np.random.default_rng(0)
        p = np.repeat(poses_reales[:, :2], 50, axis=0) + rng.normal(0, 0.3, (len(poses_reales) * 50, 2))
        return p, "poses_reales"
    raise RuntimeError("sin _ruta.yaml ni cuadros reales: no sé dónde está el piso")


def rejilla(pts, paso, giro):
    """Un punto por celda de `paso` m (el más cercano al centro de la celda) x cada `giro` grados."""
    celda = np.floor(pts / paso).astype(np.int64)
    centro = (celda + 0.5) * paso
    d = np.linalg.norm(pts - centro, axis=1)
    orden = np.lexsort((d, celda[:, 1], celda[:, 0]))
    _, primero = np.unique(celda[orden], axis=0, return_index=True)
    elegidos = pts[orden[primero]]
    yaws = np.arange(0, 360, giro, dtype=np.float32) - 180.0
    return [(x, y, a) for x, y in elegidos for a in yaws]


# ------------------------------------------------------------------ randomización (azar)
def ensuciar(mm, color, rng):
    """Aproxima lo que la simulación no tiene: ruido, huecos, gente, luz. Devuelve lo que hizo."""
    hecho = {}
    p = mm.astype(np.float32) / 1000.0
    ok = p > 0
    # Astra: el error crece con el cuadrado de la distancia (~3 mm a 1 m, ~3 cm a 3 m)
    sigma = 0.0025 * p ** 2 * rng.uniform(0.5, 2.0)
    p[ok] += rng.normal(0, 1, ok.sum()) * sigma[ok]
    # huecos: superficies que la cámara no lee (vidrio, negro, sol)
    n_huecos = rng.integers(0, 6)
    for _ in range(n_huecos):
        cx, cy = rng.integers(0, L.W), rng.integers(0, L.H)
        rx, ry = rng.integers(4, 30), rng.integers(4, 25)
        cv2.ellipse(p, (int(cx), int(cy)), (int(rx), int(ry)), float(rng.uniform(0, 180)), 0, 360, 0.0, -1)
    hecho["huecos"] = int(n_huecos)
    # personas y cajas que tapan (no están en el mapa)
    n_obj = rng.choice([0, 0, 1, 1, 2, 3])
    for _ in range(n_obj):
        dist = rng.uniform(1.0, 4.0)
        ancho_m, alto_m = (rng.uniform(0.35, 0.6), rng.uniform(1.0, 1.8)) if rng.random() < 0.6 else \
                          (rng.uniform(0.3, 0.8), rng.uniform(0.3, 0.9))
        w = int(L.FX * ancho_m / dist)
        h = int(L.FX * alto_m / dist)
        x0 = int(rng.integers(-w // 2, L.W - w // 2))
        y_piso = int(L.CY + L.FX * 0.25 / dist)              # pie del objeto en el piso (cámara ~25 cm)
        y0 = max(0, y_piso - h)
        x1, y1 = max(0, x0), min(L.H, y_piso)
        x2 = min(L.W, x0 + w)
        if x2 > x1 and y1 > y0:
            delante = (p[y0:y1, x1:x2] == 0) | (p[y0:y1, x1:x2] > dist)
            p[y0:y1, x1:x2][delante] = dist + rng.normal(0, 0.02)
            tono = rng.integers(20, 230, 3).astype(np.uint8)
            color[y0:y1, x1:x2][delante] = tono
    hecho["objetos"] = int(n_obj)
    p[(p < L.PROF_MIN) | (p > L.PROF_MAX)] = 0
    # luz y color
    g = rng.uniform(0.6, 1.4)
    b = rng.uniform(-30, 30)
    c = color.astype(np.float32) * g + b
    c *= rng.uniform(0.9, 1.1, 3)
    c += rng.normal(0, rng.uniform(0, 6), c.shape)
    hecho["luz"] = round(float(g), 2)
    return np.round(p * 1000).astype(np.uint16), np.clip(c, 0, 255).astype(np.uint8), hecho


def generar(base, tipo, n=2000, paso=0.3, giro=10, semilla=1, avance=None):
    rng = np.random.default_rng(semilla)
    z0, cab0, poses_reales = camara_tipica(base)
    pts, fuente = puntos_libres(base, poses_reales)
    nube = Nube.de_mapa(base)
    if tipo == "rejilla":
        poses = [(x, y, z0, a, cab0) for x, y, a in rejilla(pts, paso, giro)]
    else:
        i = rng.integers(0, len(pts), n)
        jit = rng.uniform(-0.02, 0.02, (n, 2))
        poses = [(pts[k, 0] + jit[j, 0], pts[k, 1] + jit[j, 1], z0 + rng.normal(0, 0.02),
                  rng.uniform(-180, 180), cab0 + rng.normal(0, 2.0)) for j, k in enumerate(i)]
    prof = np.zeros((len(poses), L.H, L.W), np.uint16)
    color = np.zeros((len(poses), L.H, L.W, 3), np.uint8)
    ok = np.zeros(len(poses), bool)
    t0 = time.time()
    for j, pose in enumerate(poses):
        mm, col = nube.vista(*pose)
        if (mm > 0).mean() < 0.08:          # mirando a la nada (fuera del mapa): no sirve
            continue
        if tipo == "azar":
            mm, col, _ = ensuciar(mm, col, rng)
        prof[j], color[j], ok[j] = mm, col, True
        if avance and (j % 50 == 0 or j == len(poses) - 1):
            avance(j + 1, len(poses), time.time() - t0)
    sello = datetime.now().strftime("%Y%m%d_%H%M%S")
    carpeta = os.path.join(L.carpeta_mapa(base), f"sim_{tipo}_{sello}")
    pose = np.array(poses, np.float32)[ok]
    man = {"origen": "sim", "tipo": tipo, "mapa": base, "creado": datetime.now().isoformat(timespec="seconds"),
           "piso_de": fuente, "camara_z": round(z0, 3), "camara_cabeceo": round(cab0, 2),
           "semilla": semilla, "descartados": int((~ok).sum()), "segundos": round(time.time() - t0, 1)}
    if tipo == "rejilla":
        man.update(paso_m=paso, giro_grados=giro)
    else:
        man["azar"] = {"ruido_prof": "0.0025·d²·U(0.5,2) m", "huecos": "0-5 elipses",
                       "objetos": "0-3 personas/cajas a 1-4 m", "luz": "x U(0.6,1.4) ± 30",
                       "altura": "± 2 cm", "cabeceo": "± 2°", "yaw": "uniforme"}
    L.guardar_conjunto(carpeta, prof[ok], color[ok], pose, np.arange(len(pose)), man)
    return carpeta, man


def main():
    ap = argparse.ArgumentParser(description="Vistas de cámara simuladas de un mapa")
    ap.add_argument("base")
    ap.add_argument("tipo", choices=("rejilla", "azar"))
    ap.add_argument("-n", type=int, default=2000)
    ap.add_argument("--paso", type=float, default=0.3)
    ap.add_argument("--giro", type=float, default=10)
    ap.add_argument("--semilla", type=int, default=1)
    a = ap.parse_args()
    if not os.path.exists(os.path.join(L.MAPAS_3D, a.base + "_cloud.ply")):
        print(f"✗ {a.base} no tiene nube (_cloud.ply)")
        return 1

    def avance(j, total, s):
        print(f"\r  {j}/{total} vistas · {s:.0f} s", end="", flush=True)
    carpeta, man = generar(a.base, a.tipo, a.n, a.paso, a.giro, a.semilla, avance)
    print(f"\n{carpeta}: {L.leer_json(os.path.join(carpeta, 'manifiesto.json'))['cuadros']} vistas "
          f"(piso de {man['piso_de']}, {man['segundos']} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
