#!/usr/bin/env python3
"""Prueba el agente (agente.py) en el simulador, sin el robot ni ROS: escenarios con paredes,
personas que se cruzan, pasos angostos y callejones. Cuenta choques y deja una imagen por escenario.

  python3 probar_agente.py                  # todos los escenarios, giro en el sitio y en arco
  python3 probar_agente.py --solo casa      # uno (o varios separados por comas)
  python3 probar_agente.py --salida DIR     # carpeta para las imágenes (por defecto, una temporal)
  python3 probar_agente.py -j 4             # 4 escenarios a la vez (por defecto, uno: no carga la Orin)

Simula lo que hace lento al robot de verdad: el LIDAR a 7 Hz con ruido, 0.15 s entre la decisión y
las ruedas (red + ESP32) y robots más rápidos de lo esperado (la velocidad real aún no se midió).
"""
import argparse
import math
import os
import sys
import tempfile

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from agente import Agente, Config  # noqa: E402
from fronteras import Cierre, Planificador, objetivo_relativo  # noqa: E402
from mundo import Mundo, Robot  # noqa: E402

LARGO, ANCHO = 0.55, 0.50


class MapaSim:
    """Mapa de ocupación que arma el simulador con la pose verdadera (lo que haría slam_toolbox sin
    errores): cada rayo marca libre hasta donde pegó y ocupado donde pegó. Formato OccupancyGrid."""

    def __init__(self, mundo):
        self.res, self.ox, self.oy = mundo.res, mundo.ox, mundo.oy
        self.h, self.w = mundo.alto, mundo.ancho
        self.golpes = np.zeros(self.h * self.w, np.int64)
        self.pasos = np.zeros(self.h * self.w, np.int64)

    def integrar(self, x, y, th, angulos, rangos):
        ok = rangos > 0
        a, r = th + angulos[ok], rangos[ok]
        if not len(r):
            return
        paso = self.res / 2
        d = (np.arange(int(r.max() / paso) + 1) + 0.5) * paso
        px = x + np.cos(a)[:, None] * d[None, :]
        py = y + np.sin(a)[:, None] * d[None, :]
        c = np.floor((px - self.ox) / self.res).astype(np.int64)
        f = np.floor((py - self.oy) / self.res).astype(np.int64)
        v = (d[None, :] < r[:, None] - self.res) & (c >= 0) & (c < self.w) & (f >= 0) & (f < self.h)
        self.pasos += np.bincount((f * self.w + c)[v], minlength=self.h * self.w)
        c = np.floor((x + np.cos(a) * r - self.ox) / self.res).astype(np.int64)
        f = np.floor((y + np.sin(a) * r - self.oy) / self.res).astype(np.int64)
        v = (c >= 0) & (c < self.w) & (f >= 0) & (f < self.h)
        self.golpes += np.bincount((f * self.w + c)[v], minlength=self.h * self.w)

    def grilla(self):
        g = np.full(self.h * self.w, -1, np.int8)
        total = self.golpes + self.pasos
        g[total > 0] = 0
        g[(self.golpes >= 2) & (self.golpes * 4 >= total)] = 100
        return g.reshape(self.h, self.w)


def cobertura(mundo, mapa, pose):
    """Parte de lo libre de la casa (lo que se alcanza desde el inicio) que el mapa ya conoce."""
    libre = (~mundo.ocupado).astype(np.uint8)
    c, f = mundo.celda(pose[0], pose[1])
    relleno = np.zeros((mundo.alto + 2, mundo.ancho + 2), np.uint8)
    cv2.floodFill(libre.copy(), relleno, (c, f), 2, flags=4 | (1 << 8))
    alcanzable = relleno[1:-1, 1:-1] > 0
    conocido = mapa.grilla() >= 0
    return float((conocido & alcanzable).sum()) / max(int(alcanzable.sum()), 1)


def escenarios():
    e = []
    m = Mundo.pasillo(12.0, 1.2)
    e.append(dict(nombre="pasillo", mundo=m, pose=(0.6, 0.7, 0.0), dur=150,
                  pide=dict(recorrido_min=14.0)))
    m = Mundo.vacio(6, 4)
    m.persona(3.0, 2.0, desde=2.0, hasta=3.2)                     # se cruza y se va
    e.append(dict(nombre="persona_pasa", mundo=m, pose=(0.8, 2.0, 0.0), dur=25,
                  pide=dict(se_detiene=True, sin_giro_antes=4.0)))
    m = Mundo.vacio(6, 4)
    m.persona(3.0, 2.0, desde=2.0)                                 # se queda: hay que rodearla
    e.append(dict(nombre="persona_quieta", mundo=m, pose=(0.8, 2.0, 0.0), dur=40,
                  pide=dict(se_detiene=True, pasa_x=3.8)))
    m = Mundo.vacio(6, 3).pared(0, 1.0, 4.5, 1.0).pared(0, 2.0, 4.5, 2.0)   # callejón de 0.9 m libres
    e.append(dict(nombre="callejon", mundo=m, pose=(3.6, 1.5, math.pi), dur=120,  # mirando al fondo
                  pide=dict(llega_x=1.2, sale_x=4.6)))
    m = Mundo.vacio(5, 4).pared(2.5, 0, 2.5, 1.8).pared(2.5, 2.2, 2.5, 4.0)   # hueco de 0.40 m
    e.append(dict(nombre="hueco_angosto", mundo=m, pose=(1.0, 2.0, 0.0), dur=40,
                  pide=dict(no_cruza_x=2.5)))
    e.append(dict(nombre="casa", mundo=Mundo.casa(), pose=(2.0, 2.0, 0.0), dur=400,
                  pide=dict(recorrido_min=25.0)))
    # Explorar por fronteras: con el mapa que va armando debe conocer casi toda la casa (los cuartos
    # de arriba se ven solo entrando por las puertas de 0.8 m) y terminar solo (suele tardar 8-10 min
    # simulados; la corrida se corta al terminar). Sin fronteras, para comparar.
    e.append(dict(nombre="casa_fronteras", mundo=Mundo.casa(), pose=(2.0, 2.0, 0.0), dur=900,
                  fronteras=True, solo_sitio=True, pide=dict(cobertura_min=0.90, termina_solo=True)))
    e.append(dict(nombre="casa_sin_fronteras", mundo=Mundo.casa(), pose=(2.0, 2.0, 0.0), dur=600,
                  fronteras=False, solo_sitio=True, pide=dict()))
    # Arranca con el sofá a 15 cm del costado (su borde queda en el margen del pasillo): debe
    # arrancar rápido, no quedarse «atascado».
    e.append(dict(nombre="junto_al_sofa", mundo=Mundo.casa(), pose=(2.0, 2.0, 0.0), dur=30,
                  pide=dict(recorrido_min=2.5)))
    # Pared a 6 cm del costado derecho (entre el margen duro y el normal): va despacio, sin parar.
    # En la grilla de 5 cm la pared queda de y=0.90 a y=1.10.
    m = Mundo.vacio(9, 3).pared(0, 1.0, 9, 1.0)
    e.append(dict(nombre="pared_al_lado", mundo=m, pose=(0.6, 1.10 + ANCHO / 2 + 0.06, 0.0), dur=40,
                  pide=dict(recorrido_min=4.0)))
    # Va pegado a una pared (15 cm: no alcanza a girar 90° en el sitio) hasta un muro de frente: debe
    # retroceder un poco y salir en diagonal, no retroceder metros buscando un giro que no cabe.
    m = Mundo.vacio(8, 4).pared(6.0, 0.0, 6.0, 1.6)
    e.append(dict(nombre="rincon_pegado", mundo=m, pose=(2.0, 0.05 + 0.15 + ANCHO / 2, 0.0), dur=60,
                  pide=dict(recorrido_min=6.0, retrocede_max_s=12.0)))
    # ROTL y ROTR cambiados (firmware o motores al revés): el agente lo nota con el LIDAR y se queda
    # quieto. Sala grande: girar al lado equivocado no toca nada.
    e.append(dict(nombre="giro_al_reves", mundo=Mundo.vacio(5, 5), pose=(1.0, 2.5, 0.0), dur=30,
                  giro_al_reves=True, solo_sitio=True, pide=dict(termina="GIRO_INVERTIDO")))
    return e


def correr(esc, cfg, mps, retardo=0.15, semilla=1, imagen=None):
    m = esc["mundo"]
    robot = Robot(*esc["pose"], entre_ruedas=0.40, mps_por_pct=mps)
    if esc.get("giro_al_reves"):
        cambio, mandar = {"ROTL": "ROTR", "ROTR": "ROTL"}, robot.mandar
        robot.mandar = lambda cmd, vel: mandar(cambio.get(cmd, cmd), vel)
    agente = Agente(cfg)
    azar = np.random.default_rng(semilla)
    angulos = np.linspace(-math.pi, math.pi, 300, endpoint=False)
    dt, t = 0.02, 0.0
    t_scan, scan = -1.0, None
    t_decision = 0.0
    pendientes = []                     # (t_aplica, cmd, vel): la orden tarda en llegar
    choques, chocando, cerca = 0, False, 0
    camino, estados = [], {}
    ordenes = []
    mapa = MapaSim(m) if "fronteras" in esc else None
    plan_f = Planificador(radio=ANCHO / 2 + 0.06) if esc.get("fronteras") else None
    plan, t_plan, metas = None, -1.0, set()
    cierre, fin, t_fin = (Cierre() if plan_f is not None else None), None, None
    while t < esc["dur"]:
        if t - t_scan >= 1 / 7:
            d = m.rayos(robot.x, robot.y, robot.th, angulos, rmax=8.0, t=t)
            d = d + azar.normal(0, 1, d.shape) * (0.01 + 0.01 * np.nan_to_num(d, posinf=0))
            d[azar.random(d.shape) < 0.03] = np.inf
            scan, t_scan = np.where(np.isfinite(d) & (d >= 0.1), d, 0.0), t
            if mapa is not None:
                mapa.integrar(robot.x, robot.y, robot.th, angulos, scan)
        if plan_f is not None and t - t_plan >= 2.0:
            t_plan = t
            g = mapa.grilla()
            plan = plan_f.planificar(g, mapa.res, (mapa.ox, mapa.oy), (robot.x, robot.y, robot.th), t)
            if plan["meta"]:
                metas.add((round(plan["meta"][0], 1), round(plan["meta"][1], 1)))
            fin = cierre.ver(plan, t, float(((g >= 0) & (g < 35)).sum()) * mapa.res ** 2)
            if fin:                     # como agente_ros.py: frena y se apaga
                t_fin = t
                break
        if t >= t_decision:
            t_decision = t + 0.1
            objetivo = (objetivo_relativo(plan["camino"], robot.x, robot.y, robot.th)
                        if plan and plan["estado"] == "ok" else None)
            o = agente.paso(angulos, scan, t, edad_scan=t - t_scan, objetivo=objetivo)
            pendientes.append((t + retardo, o.cmd, o.vel))
            estados[o.estado] = estados.get(o.estado, 0) + 0.1
            ordenes.append((t, o.estado, o.cmd))
        while pendientes and pendientes[0][0] <= t:
            _, cmd, vel = pendientes.pop(0)
            robot.mandar(cmd, vel)
        antes = (robot.x, robot.y, robot.th)
        robot.avanzar(dt)
        if m.choca(robot.x, robot.y, robot.th, LARGO, ANCHO, t):
            robot.x, robot.y, robot.th = antes
            if not chocando:
                choques += 1
            chocando = True
        else:
            chocando = False
            if m.choca(robot.x, robot.y, robot.th, LARGO + 0.04, ANCHO + 0.04, t):
                cerca += 1
        camino.append((t, robot.x, robot.y, robot.th))
        t += dt
    r = dict(choques=choques, roces_s=round(cerca * dt, 1), recorrido=round(robot.recorrido, 1),
             estados={k: round(v, 1) for k, v in sorted(estados.items())}, camino=camino, ordenes=ordenes)
    if mapa is not None:
        r["cobertura"] = round(cobertura(m, mapa, esc["pose"]), 3)
        r["fin_plan"] = plan["estado"] if plan else None
        r["metas"] = len(metas)
        r["fin"], r["t_fin"] = fin, t_fin
    if imagen:
        dibujar(m, camino, imagen, esc)
    return r


def revisar(esc, r):
    """Lo que el escenario pide además de no chocar. Devuelve la lista de fallas."""
    p, fallas = esc["pide"], []
    if r["choques"]:
        fallas.append(f"{r['choques']} choques")
    if "recorrido_min" in p and r["recorrido"] < p["recorrido_min"]:
        fallas.append(f"recorrió {r['recorrido']} m < {p['recorrido_min']}")
    if p.get("se_detiene") and "OBSTACULO" not in r["estados"]:
        fallas.append("no se detuvo ante la persona")
    if "sin_giro_antes" in p:
        if any(e in ("GIRA", "RETROCEDE") for t, e, _ in r["ordenes"] if t < p["sin_giro_antes"]):
            fallas.append("giró aunque la persona se iba a quitar")
        if not any(x > 3.6 for _, x, _, _ in r["camino"]):
            fallas.append("no siguió adelante cuando la persona se fue")
    if "pasa_x" in p and not any(x > p["pasa_x"] for _, x, _, _ in r["camino"]):
        fallas.append(f"no rodeó a la persona (nunca pasó x={p['pasa_x']})")
    if "llega_x" in p:
        i = next((i for i, (_, x, _, _) in enumerate(r["camino"]) if x < p["llega_x"]), None)
        if i is None:
            fallas.append("no llegó al fondo del callejón")
        elif not any(x > p["sale_x"] for _, x, _, _ in r["camino"][i:]):
            fallas.append("no salió del callejón")
    if "no_cruza_x" in p and any(x > p["no_cruza_x"] for _, x, _, _ in r["camino"]):
        fallas.append("se metió por el hueco angosto")
    if "termina" in p and (not r["ordenes"] or r["ordenes"][-1][1] != p["termina"]):
        fallas.append(f"terminó en {r['ordenes'][-1][1] if r['ordenes'] else '—'}, no en {p['termina']}")
    if "cobertura_min" in p and r.get("cobertura", 0) < p["cobertura_min"]:
        fallas.append(f"conoce el {r.get('cobertura', 0):.0%} de la casa < {p['cobertura_min']:.0%}")
    if p.get("termina_solo") and not r.get("fin"):
        fallas.append("no dio la exploración por terminada")
    if "retrocede_max_s" in p and r["estados"].get("RETROCEDE", 0) > p["retrocede_max_s"]:
        fallas.append(f"retrocedió {r['estados']['RETROCEDE']} s > {p['retrocede_max_s']}")
    return fallas


def dibujar(m, camino, ruta, esc, escala=6):
    g = m.ocupado
    img = np.full((g.shape[0] * escala, g.shape[1] * escala, 3), 255, np.uint8)
    img[np.repeat(np.repeat(g[::-1], escala, 0), escala, 1)] = (110, 110, 110)   # fila 0 = arriba

    def px(x, y):
        return (int((x - m.ox) / m.res * escala), int((g.shape[0] - (y - m.oy) / m.res) * escala))

    for c in m.circulos:
        cv2.circle(img, px(c["x"], c["y"]), int(c["r"] / m.res * escala), (60, 140, 230), 2)
    pts = np.array([px(x, y) for _, x, y, _ in camino[::5]], np.int32)
    if len(pts) > 1:
        cv2.polylines(img, [pts], False, (40, 150, 40), 2)
    for _, x, y, th in camino[::250]:      # la huella del robot cada 5 s
        c, s = math.cos(th), math.sin(th)
        esq = [(x + c * u - s * v, y + s * u + c * v) for u, v in
               ((LARGO / 2, ANCHO / 2), (LARGO / 2, -ANCHO / 2), (-LARGO / 2, -ANCHO / 2), (-LARGO / 2, ANCHO / 2))]
        cv2.polylines(img, [np.array([px(*e) for e in esq], np.int32)], True, (200, 90, 40), 1)
    cv2.putText(img, esc["nombre"], (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
    cv2.imwrite(ruta, img)


VARIANTES = [("giro en el sitio", True, 0.008), ("giro en el sitio, robot rápido", True, 0.012),
             ("giro en arco (firmware v1)", False, 0.008)]


def un_caso(trabajo):
    """Corre un escenario en una variante (en otro proceso con -j) y devuelve la línea del informe."""
    i_var, nombre, salida = trabajo
    _, sitio, mps = VARIANTES[i_var]
    esc = next(e for e in escenarios() if e["nombre"] == nombre)
    img = os.path.join(salida, f"{nombre}_{'sitio' if sitio else 'arco'}_{mps}.png")
    r = correr(esc, Config(giro_sitio=sitio), mps, imagen=img)
    fallas = revisar(esc, r)
    extra = (f"cobertura {r['cobertura']:.0%} · metas {r['metas']} · plan {r['fin_plan']} · "
             + (f"terminó a los {r['t_fin']:.0f} s · " if r.get("fin") else "")
             if "cobertura" in r else "")
    return bool(fallas), (f"  {'✓' if not fallas else '✗'} {nombre:<15} recorrido {r['recorrido']:5.1f} m · "
                          f"roces {r['roces_s']:4.1f} s · {extra}{r['estados']}"
                          + (f"  ← {'; '.join(fallas)}" if fallas else ""))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--solo", default="")
    p.add_argument("--salida", default="")
    p.add_argument("-j", type=int, default=1, help="escenarios a la vez (procesos)")
    a = p.parse_args()
    salida = a.salida or tempfile.mkdtemp(prefix="prueba_agente_")
    os.makedirs(salida, exist_ok=True)
    trabajos = [(i, esc["nombre"], salida) for i, (_, sitio, _) in enumerate(VARIANTES) for esc in escenarios()
                if (not a.solo or esc["nombre"] in a.solo.split(",")) and (sitio or not esc.get("solo_sitio"))]
    if a.j > 1:
        from multiprocessing import Pool
        with Pool(a.j) as pool:
            resultados = pool.map(un_caso, trabajos, chunksize=1)
    else:
        resultados = [un_caso(tr) for tr in trabajos]
    total, malas, var_antes = 0, 0, None
    for (i_var, _, _), (mala, linea) in zip(trabajos, resultados):
        if i_var != var_antes:
            nombre_var, _, mps = VARIANTES[i_var]
            print(f"\n== {nombre_var} (≈{mps * 25:.2f} m/s al 25 %)")
            var_antes = i_var
        print(linea)
        total += 1
        malas += mala
    print(f"\n{total - malas}/{total} bien · imágenes en {salida}")
    sys.exit(1 if malas else 0)


if __name__ == "__main__":
    main()
