#!/usr/bin/env python3
"""Entrenamiento en el simulador, SIN el robot: el agente de verdad (agente.py, el mismo que corre
agente_ros.py en el robot) recorre solo el mapa unido más nuevo (la casa real) y aprende.

Qué aprende (fase 1):
  - Rutas de la casa: caminos entre el origen del mapa, los lugares marcados y puntos repartidos
    por el piso, con la velocidad segura de cada ruta (la más alta que pasó en todas las pruebas
    sin choques ni roces).
  - Forma de manejar: prueba variantes de los ajustes del agente (velocidades, márgenes, distancia
    de frenado, retardo) y escoge la que llega más veces, sin chocar y en menos tiempo.
  - Límites seguros para la ESP32: velocidad máxima y de giro (nunca más de 40 %, el tope del
    agente; el PWM sigue con su tope de 744 en el firmware).
Cada prueba cambia lo que el simulador no conoce bien (randomización): velocidad real de las
ruedas, una rueda más lenta que la otra (como el Hall derecho), retardo de la red, ruido y huecos
del LIDAR y a veces una persona que se cruza. Lo que no ha visto (gris) cuenta como pared.

No toca robot.conf ni la ESP32: deja el resultado en datasets/entrenamiento/<mapa>/ (y ultimo.json),
y se aplica después, con revisión, desde la consola. El avance va a /dev/shm/panel_slam/entrenamiento.json.

  python3 entrenar_sim.py                     # mapa unido más nuevo, 12 variantes, 2 procesos
  python3 entrenar_sim.py --mapa mapa3d_...   # otro mapa
  python3 entrenar_sim.py --variantes 24 --pruebas 3 --puntos 8 -j 3
  python3 entrenar_sim.py --rapido            # prueba corta (2 variantes, 1 prueba, 3 puntos)
"""
import argparse
import glob
import json
import math
import os
import random
import sys
import time
from dataclasses import asdict, replace
from multiprocessing import Pool

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from agente import Agente, Config  # noqa: E402
from agente_ros import CLAVES, VEL_MAX, config_robot  # noqa: E402
from fronteras import objetivo_relativo  # noqa: E402
from mundo import RUEDAS, Mundo, Robot  # noqa: E402

RAIZ = os.path.dirname(AQUI)
MAPAS_3D = os.environ.get("ROBOT_MAPAS_3D", os.path.join(RAIZ, "mapas", "3d"))
MAPAS_2D = os.environ.get("ROBOT_MAPAS_2D", os.path.join(RAIZ, "mapas", "2d"))
SALIDA = os.environ.get("ROBOT_ENTRENAMIENTO", os.path.join(RAIZ, "datasets", "entrenamiento"))
DIR_SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
AVANCE = os.path.join(DIR_SHM, "entrenamiento.json")

LIBRE_MAX, OCUP_MIN = 0.196, 0.65         # como consola_sistema.grilla_mapa
RES_PLAN = 0.08                           # m por celda del planeador
LLEGADA = 0.35                            # m: llegó
# rangos de lo que el simulador no conoce bien (cada prueba saca valores al azar de aquí)
AZAR = dict(mps_por_pct=(0.005, 0.012), rueda=(0.85, 1.0), retardo=(0.15, 0.45),
            ruido=(0.01, 0.03), huecos=(0.02, 0.08), persona=0.3)
# ajustes que se prueban (los mismos de robot.conf, ver agente_ros.CLAVES)
BUSCAR = dict(vel=(15, VEL_MAX, int), vel_min=(10, 20, int), vel_giro=(15, 35, int),
              margen=(0.05, 0.14, float), margen_duro=(0.02, 0.06, float), d_parar=(0.25, 0.50, float),
              d_lento=(0.6, 1.4, float), d_libre=(0.6, 1.2, float), retardo=(0.15, 0.40, float))


def escribir_json(ruta, datos):
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta + ".tmp", "w", encoding="utf-8") as f:
        json.dump(datos, f, ensure_ascii=False, indent=1)
    os.replace(ruta + ".tmp", ruta)


def avance(**d):
    d["t"] = time.time()
    try:
        escribir_json(AVANCE, d)
    except OSError:
        pass


# ---------------------------------------------------------------- mapa
def mapa_por_defecto():
    """El mapa unido más nuevo con plano de navegación (la casa real); si no hay, el 3D más nuevo."""
    unidos, otros = [], []
    for info in sorted(glob.glob(os.path.join(MAPAS_3D, "mapa3d_*_info.json")), reverse=True):
        base = os.path.basename(info)[:-len("_info.json")]
        if not os.path.exists(os.path.join(MAPAS_3D, base + "_ruta.yaml")):
            continue
        try:
            with open(info, encoding="utf-8") as f:
                tipo = json.load(f).get("tipo")
        except (OSError, ValueError):
            tipo = None
        (unidos if tipo == "unido" else otros).append(base)
    return (unidos or otros or [None])[0]


def cargar(base):
    """Grilla del mapa → (Mundo con lo ocupado + lo no visto como pared, libre, res, ox, oy, info)."""
    yaml = os.path.join(MAPAS_3D, base + "_ruta.yaml") if base.startswith("mapa3d_") else os.path.join(MAPAS_2D, base + ".yaml")
    datos = {}
    with open(yaml, encoding="utf-8") as f:
        for linea in f:
            if ":" in linea:
                k, v = linea.split(":", 1)
                datos[k.strip()] = v.strip()
    img = cv2.imread(os.path.join(os.path.dirname(yaml), os.path.basename(datos["image"])), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(datos["image"])
    p = (255.0 - img.astype(np.float32)) / 255.0
    libre = (p < LIBRE_MAX)[::-1]                 # fila 0 = y mínima
    res = float(datos["resolution"])
    ox, oy = [float(v) for v in datos["origin"].strip("[] ").split(",")[:2]]
    info = {}
    try:
        carpeta = MAPAS_3D if base.startswith("mapa3d_") else MAPAS_2D
        with open(os.path.join(carpeta, base + "_info.json"), encoding="utf-8") as f:
            info = json.load(f)
    except (OSError, ValueError):
        pass
    return Mundo(~libre, res, ox, oy), libre, res, ox, oy, info


class Planeador:
    """Caminos sobre la grilla inflada por el radio del robot, con castigo cerca de las paredes."""

    def __init__(self, libre, res, ox, oy, radio):
        f = max(1, int(round(RES_PLAN / res)))
        h, w = libre.shape[0] // f * f, libre.shape[1] // f * f
        lib = libre[:h, :w].reshape(h // f, f, w // f, f).all(axis=(1, 3))   # una celda no libre gana
        self.res, self.ox, self.oy = res * f, ox, oy
        self.dist = cv2.distanceTransform(lib.astype(np.uint8), cv2.DIST_L2, 5) * self.res   # m a lo no libre
        self.pasa = self.dist > radio
        n_zonas, zonas = cv2.connectedComponents(self.pasa.astype(np.uint8), connectivity=8)
        self.zonas, self.h, self.w = zonas, *self.pasa.shape
        idx = np.full(self.pasa.shape, -1, np.int64)
        celdas = np.argwhere(self.pasa)
        idx[self.pasa] = np.arange(len(celdas))
        self.idx, self.celdas = idx, celdas
        filas, cols, pesos = [], [], []
        costo = 1.0 + 0.6 / np.maximum(self.dist, 0.05)          # va por el medio de los pasos
        for df, dc, L in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.414), (1, -1, 1.414)):
            a = self.pasa.copy()
            b = np.zeros_like(a)
            f0, f1 = (0, self.h - df)
            c0, c1 = (max(0, -dc), self.w - max(0, dc))
            b[f0:f1, c0:c1] = self.pasa[f0 + df:f1 + df, c0 + dc:c1 + dc]
            ok = a & b
            ff, cc = np.nonzero(ok)
            filas.append(idx[ff, cc]); cols.append(idx[ff + df, cc + dc])
            pesos.append(L * self.res * (costo[ff, cc] + costo[ff + df, cc + dc]) / 2)
        n = len(celdas)
        self.grafo = csr_matrix((np.concatenate(pesos), (np.concatenate(filas), np.concatenate(cols))), shape=(n, n))

    def celda(self, x, y):
        return int((y - self.oy) / self.res), int((x - self.ox) / self.res)

    def centro(self, f, c):
        return self.ox + (c + 0.5) * self.res, self.oy + (f + 0.5) * self.res

    def zona_mayor(self):
        n = np.bincount(self.zonas[self.pasa])
        return int(np.argmax(n)) if len(n) else 0

    def mas_cercana(self, x, y, max_m=3.0, zona=None):
        f, c = self.celda(x, y)
        if 0 <= f < self.h and 0 <= c < self.w and self.pasa[f, c] and (zona is None or self.zonas[f, c] == zona):
            return f, c
        celdas = self.celdas if zona is None else self.celdas[self.zonas[self.celdas[:, 0], self.celdas[:, 1]] == zona]
        d = np.hypot(celdas[:, 0] - f, celdas[:, 1] - c)
        if not len(d) or d.min() * self.res > max_m:
            return None
        return tuple(celdas[int(np.argmin(d))])

    def camino(self, a, b):
        """Lista de (x, y) de la celda a a la b; None si no se alcanza."""
        ia, ib = self.idx[a], self.idx[b]
        dist, prev = dijkstra(self.grafo, directed=False, indices=ia, return_predecessors=True)
        if not np.isfinite(dist[ib]):
            return None
        out, k = [], ib
        while k != ia and k >= 0:
            out.append(k)
            k = prev[k]
        out.append(ia)
        return [self.centro(*self.celdas[k]) for k in reversed(out)]

    def puntos(self, n, desde, extra=()):
        """n metas repartidas por la zona donde está `desde` (la más lejana de las ya escogidas)."""
        zona = self.zonas[desde]
        cand = np.argwhere((self.zonas == zona) & (self.dist > self.dist[self.pasa].mean() * 0.8))
        if not len(cand):
            cand = np.argwhere(self.zonas == zona)
        escogidas = [np.array(desde)] + [np.array(e) for e in extra]
        out = []
        for _ in range(n):
            d = np.min([np.hypot(*(cand - e).T) for e in escogidas], axis=0)
            k = int(np.argmax(d))
            if d[k] * self.res < 1.0:
                break
            escogidas.append(cand[k]); out.append(tuple(cand[k]))
        return out


def simplificar(camino, tol=0.05):
    if not camino or len(camino) < 3:
        return camino
    P = np.asarray(camino, np.float32).reshape(-1, 1, 2)
    return [tuple(map(float, p)) for p in cv2.approxPolyDP(P, tol, False).reshape(-1, 2)]


# ---------------------------------------------------------------- una prueba
class RobotAzar(Robot):
    """Como mundo.Robot, pero con una rueda más lenta que la otra (deriva como en el robot real)."""

    def __init__(self, *a, gi=1.0, gd=1.0, **k):
        super().__init__(*a, **k)
        self.gi, self.gd = gi, gd

    def velocidades(self):
        fi, fd = RUEDAS[self.orden]
        s = self.vel * self.k
        vi, vd = fi * s * self.gi, fd * s * self.gd
        return (vi + vd) / 2, (vd - vi) / self.B


def prueba(trabajo):
    """Un recorrido del agente por una ruta con una semilla. Devuelve las cuentas."""
    (base, cfg_d, ruta, semilla, robot_m) = trabajo
    mundo = MUNDO_CACHE.get(base)
    if mundo is None:
        mundo = MUNDO_CACHE[base] = cargar(base)[0]
    m = Mundo(mundo.ocupado.copy(), mundo.res, mundo.ox, mundo.oy)
    cfg = Config(**cfg_d)
    rng = np.random.default_rng(semilla)
    u = lambda a, b: float(rng.uniform(a, b))  # noqa: E731
    lenta = u(*AZAR["rueda"])
    gi, gd = (lenta, 1.0) if rng.random() < 0.5 else (1.0, lenta)
    retardo_real = u(*AZAR["retardo"])
    camino = ruta["camino"]
    x0, y0 = camino[0]
    th0 = math.atan2(camino[min(3, len(camino) - 1)][1] - y0, camino[min(3, len(camino) - 1)][0] - x0) + u(-0.6, 0.6)
    robot = RobotAzar(x0, y0, th0, entre_ruedas=robot_m["entre_ruedas"], mps_por_pct=u(*AZAR["mps_por_pct"]), gi=gi, gd=gd)
    if rng.random() < AZAR["persona"] and len(camino) > 6:       # alguien cruza a mitad de camino
        mx, my = camino[len(camino) // 2]
        a = math.atan2(camino[-1][1] - y0, camino[-1][0] - x0) + math.pi / 2
        v = u(0.3, 0.8)
        m.persona(mx - 2 * math.cos(a), my - 2 * math.sin(a), vx=v * math.cos(a), vy=v * math.sin(a),
                  desde=u(1, 6), hasta=30)
    ruido, huecos = u(*AZAR["ruido"]), u(*AZAR["huecos"])
    agente = Agente(cfg)
    angulos = np.linspace(-math.pi, math.pi, 300, endpoint=False)
    largo_m = sum(math.dist(camino[i], camino[i + 1]) for i in range(len(camino) - 1))
    dur = 25.0 + largo_m / max(0.05, cfg.vel * robot.k * 0.5)
    dt, t, t_scan, scan, t_dec = 0.02, 0.0, -1.0, None, 0.0
    pendientes, choques, chocando, cerca, llego, t_llego = [], 0, False, 0, False, None
    estados = {}
    while t < dur:
        if t - t_scan >= 1 / 7:
            d = m.rayos(robot.x, robot.y, robot.th, angulos, rmax=8.0, t=t)
            d = d + rng.normal(0, 1, d.shape) * (ruido + 0.01 * np.nan_to_num(d, posinf=0))
            d[rng.random(d.shape) < huecos] = np.inf
            scan, t_scan = np.where(np.isfinite(d) & (d >= 0.1), d, 0.0), t
        if math.hypot(robot.x - camino[-1][0], robot.y - camino[-1][1]) < LLEGADA:
            llego, t_llego = True, t
            break
        if t >= t_dec:
            t_dec = t + cfg.ciclo
            obj = objetivo_relativo(camino, robot.x, robot.y, robot.th)
            o = agente.paso(angulos, scan, t, edad_scan=t - t_scan, objetivo=obj)
            pendientes.append((t + retardo_real, o.cmd, o.vel))
            estados[o.estado] = estados.get(o.estado, 0) + 1
            if o.estado in ("ATASCADO", "GIRO_INVERTIDO"):
                break
        while pendientes and pendientes[0][0] <= t:
            _, cmd, vel = pendientes.pop(0)
            robot.mandar(cmd, vel)
        antes = (robot.x, robot.y, robot.th)
        robot.avanzar(dt)
        if m.choca(robot.x, robot.y, robot.th, robot_m["largo"], robot_m["ancho"], t):
            robot.x, robot.y, robot.th = antes
            choques += 0 if chocando else 1
            chocando = True
        else:
            chocando = False
            if m.choca(robot.x, robot.y, robot.th, robot_m["largo"] + 0.04, robot_m["ancho"] + 0.04, t):
                cerca += 1
        t += dt
    return dict(ruta=ruta["id"], llego=llego, t=round(t_llego if llego else t, 1), choques=choques,
                roces_s=round(cerca * dt, 2), recorrido=round(robot.recorrido, 2), largo=round(largo_m, 2),
                atascado=estados.get("ATASCADO", 0) > 0)


MUNDO_CACHE = {}


def _init():
    try:
        os.nice(10)              # no le quita CPU a la consola ni al robot
    except OSError:
        pass


# ---------------------------------------------------------------- búsqueda
def variantes(base_cfg, n, rng):
    """La configuración actual del robot + n-1 al azar alrededor (más cerca al principio)."""
    out = [base_cfg]
    for i in range(1, n):
        c, escala = dict(base_cfg), 0.35 + 0.65 * i / max(1, n - 1)
        for campo, (lo, hi, tipo) in BUSCAR.items():
            v = base_cfg[campo] + rng.normal(0, 1) * (hi - lo) * 0.5 * escala
            v = min(hi, max(lo, v))
            c[campo] = int(round(v)) if tipo is int else round(float(v), 3)
        c["vel_min"] = min(c["vel_min"], c["vel"])
        c["margen_duro"] = min(c["margen_duro"], c["margen"])
        c["d_lento"] = max(c["d_lento"], c["d_parar"] + 0.2)
        out.append(c)
    return out


def calificar(res):
    n = len(res)
    exito = sum(r["llego"] and not r["choques"] for r in res) / n
    choques = sum(r["choques"] for r in res)
    roces = sum(r["roces_s"] for r in res) / n
    t_ok = [r["t"] / max(r["largo"], 0.3) for r in res if r["llego"]]
    s_por_m = sum(t_ok) / len(t_ok) if t_ok else 99.0
    nota = 100 * exito - 25 * choques / n - 4 * roces - 0.8 * min(s_por_m, 30)
    return dict(nota=round(nota, 1), exito=round(exito, 3), choques=choques, roces_s=round(roces, 2),
                s_por_m=round(s_por_m, 2), pruebas=n)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--mapa", default=None, help="nombre base (por defecto, el unido más nuevo)")
    ap.add_argument("--variantes", type=int, default=12)
    ap.add_argument("--pruebas", type=int, default=2, help="pruebas al azar por ruta y variante")
    ap.add_argument("--puntos", type=int, default=6, help="metas repartidas por el piso, además de los lugares")
    ap.add_argument("-j", type=int, default=2, help="procesos a la vez")
    ap.add_argument("--semilla", type=int, default=7)
    ap.add_argument("--rapido", action="store_true")
    a = ap.parse_args()
    if a.rapido:
        a.variantes, a.pruebas, a.puntos = 2, 1, 3
    base = a.mapa or mapa_por_defecto()
    if not base:
        sys.exit("No hay mapas con plano de navegación: en la consola, Mapas → «Medir y calificar».")
    t0 = time.time()
    avance(estado="preparando", mapa=base, texto="Cargando el mapa…", avance=0.0)
    mundo, libre, res, ox, oy, info = cargar(base)
    cfg0 = config_robot()
    robot_m = dict(ancho=cfg0.ancho, largo=cfg0.largo, entre_ruedas=cfg0.entre_ruedas)
    radio = max(cfg0.ancho, cfg0.largo) / 2 + 0.06
    pl = Planeador(libre, res, ox, oy, radio)
    inicio = pl.mas_cercana(0.0, 0.0, max_m=50.0, zona=pl.zona_mayor())   # donde empezó el mapa, en la zona más grande
    if inicio is None:
        avance(estado="error", mapa=base, texto="El robot no cabe cerca del inicio del mapa.")
        sys.exit("El robot no cabe cerca del inicio del mapa (0, 0).")
    # metas: origen, lugares del mapa y puntos repartidos; las rutas las recorren en cadena (ida y vuelta)
    metas = [dict(nombre="Inicio", celda=inicio)]
    for lug in info.get("lugares", []) or []:
        c = pl.mas_cercana(float(lug.get("x", 0)), float(lug.get("y", 0)), 1.0, zona=pl.zonas[inicio])
        if c is not None and pl.zonas[c] == pl.zonas[inicio]:
            metas.append(dict(nombre=str(lug.get("nombre", "Lugar")), celda=c))
    for k, c in enumerate(pl.puntos(a.puntos, inicio, [m["celda"] for m in metas[1:]])):
        metas.append(dict(nombre=f"Punto {k + 1}", celda=c))
    orden = list(range(len(metas))) + [0]
    rutas = []
    for i, j in zip(orden, orden[1:]):
        cam = pl.camino(metas[i]["celda"], metas[j]["celda"])
        if cam and len(cam) > 2:
            holg = [float(pl.dist[pl.celda(x, y)]) for x, y in cam]
            rutas.append(dict(id=len(rutas), desde=metas[i]["nombre"], hasta=metas[j]["nombre"], camino=cam,
                              holgura_min_m=round(min(holg) - radio, 3)))
    if not rutas:
        avance(estado="error", mapa=base, texto="No hay rutas: el mapa es muy chico para el robot.")
        sys.exit("No encontré rutas en el mapa.")
    rng = np.random.default_rng(a.semilla)
    base_cfg = {k: getattr(cfg0, k) for k in BUSCAR}
    lista = variantes(base_cfg, a.variantes, rng)
    trabajos, total = [], len(lista) * len(rutas) * a.pruebas
    print(f"Mapa {base}: {len(metas)} metas, {len(rutas)} rutas, {len(lista)} variantes × {a.pruebas} pruebas = {total} recorridos")
    resultados = {i: [] for i in range(len(lista))}
    for vi, c in enumerate(lista):
        cfg_d = asdict(replace(cfg0, **c))
        for r in rutas:
            for p in range(a.pruebas):
                trabajos.append((vi, (base, cfg_d, r, int(a.semilla * 100003 + r["id"] * 1009 + p * 7), robot_m)))  # misma semilla para todas las variantes: comparación justa
    hechos, mejor = 0, None
    with Pool(max(1, a.j), initializer=_init) as pool:
        for vi, res_p in zip([t[0] for t in trabajos], pool.imap(prueba, [t[1] for t in trabajos], chunksize=1)):
            resultados[vi].append(res_p)
            hechos += 1
            if len(resultados[vi]) == len(rutas) * a.pruebas:
                q = calificar(resultados[vi])
                if mejor is None or (q["choques"] == 0 and (mejor[1]["choques"] > 0 or q["nota"] > mejor[1]["nota"])):
                    mejor = (vi, q)
                print(f"  variante {vi + 1:2d}/{len(lista)}: nota {q['nota']:6.1f} · llega {q['exito'] * 100:3.0f} % · choques {q['choques']} · roces {q['roces_s']} s · vel {lista[vi]['vel']} %", flush=True)
            if hechos % 3 == 0 or hechos == total:
                avance(estado="entrenando", mapa=base, avance=round(hechos / total, 3), hechos=hechos, total=total,
                       mejor=mejor and dict(variante=mejor[0], **mejor[1]),
                       texto=f"Recorrido {hechos} de {total}", segundos=round(time.time() - t0))
    notas = {vi: calificar(rs) for vi, rs in resultados.items()}
    vi_mejor = mejor[0]
    # velocidad segura por ruta: la más alta entre las variantes que la hicieron siempre sin chocar ni rozar
    rutas_out = []
    for r in rutas:
        ok = [lista[vi]["vel"] for vi, rs in resultados.items()
              if all(x["llego"] and not x["choques"] and x["roces_s"] < 0.5 for x in rs if x["ruta"] == r["id"])]
        rutas_out.append(dict(desde=r["desde"], hasta=r["hasta"], puntos=[[round(x, 3), round(y, 3)] for x, y in simplificar(r["camino"])],
                              largo_m=round(sum(math.dist(r["camino"][i], r["camino"][i + 1]) for i in range(len(r["camino"]) - 1)), 2),
                              holgura_min_m=r["holgura_min_m"], vel_segura=max(ok) if ok else None,
                              aprobada=bool(ok)))
    mejor_cfg = lista[vi_mejor]
    conf = {}
    for clave, (campo, _) in CLAVES.items():
        if campo in mejor_cfg:
            conf[clave] = mejor_cfg[campo]
    q = notas[vi_mejor]
    seguras = [r["vel_segura"] for r in rutas_out if r["vel_segura"]]
    resultado = dict(
        version=1, mapa=base, mapa_nombre=info.get("nombre", base), fecha=time.strftime("%Y-%m-%d %H:%M:%S"),
        segundos=round(time.time() - t0), robot=robot_m, azar=AZAR, recorridos=total,
        actual=dict(conf={k: base_cfg[c] for k, (c, _) in CLAVES.items() if c in base_cfg}, **notas[0]),
        aprendido=dict(conf=conf, **q),
        mejora=round(q["nota"] - notas[0]["nota"], 1),
        listo_para_aplicar=q["choques"] == 0 and q["exito"] >= 0.9,
        limites_esp32=dict(vel_max_pct=int(min(VEL_MAX, mejor_cfg["vel"], max(seguras) if seguras else mejor_cfg["vel"])),
                           vel_giro_max_pct=int(min(VEL_MAX, mejor_cfg["vel_giro"])),
                           nota="Solo velocidades; el tope de PWM (744) y el watchdog del firmware no cambian."),
        rutas=rutas_out,
        variantes=[dict(n=vi + 1, conf=lista[vi], **notas[vi]) for vi in range(len(lista))])
    carpeta = os.path.join(SALIDA, base)
    nombre = time.strftime("%Y%m%d_%H%M%S") + ".json"
    escribir_json(os.path.join(carpeta, nombre), resultado)
    escribir_json(os.path.join(carpeta, "ultimo.json"), resultado)
    avance(estado="listo", mapa=base, avance=1.0, archivo=os.path.join(carpeta, nombre),
           texto=f"Listo: nota {q['nota']} (antes {notas[0]['nota']}), llega {round(q['exito'] * 100)} %, {q['choques']} choques",
           segundos=round(time.time() - t0), mejor=dict(variante=vi_mejor, **q))
    print(f"\nMejor: variante {vi_mejor + 1} · nota {q['nota']} (la actual del robot: {notas[0]['nota']}) · llega {q['exito'] * 100:.0f} % · choques {q['choques']}")
    print("Ajustes aprendidos:", " ".join(f"{k}={v}" for k, v in conf.items()))
    print(f"Rutas aprobadas: {sum(r['aprobada'] for r in rutas_out)} de {len(rutas_out)}")
    print("Resultado:", os.path.join(carpeta, nombre), "(no se aplicó nada al robot)")


if __name__ == "__main__":
    main()
