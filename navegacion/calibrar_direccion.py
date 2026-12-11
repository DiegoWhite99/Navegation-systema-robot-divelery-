#!/usr/bin/env python3
"""Calibración de la dirección con los datasets de ruta_recta.py (solo lee archivos: no mueve nada).

De cada telemetría (datasets/ruta/*/telemetria.csv y las ruta_*.csv sueltas de esp32/metricas)
saca, por orden y velocidad:
  - giros en el sitio (ROTL/ROTR) y en arco (LEFT/RIGHT): retardo hasta que el rumbo se mueve,
    grados por segundo ya girando, y cuánto sigue girando después del STOP (inercia + enlace);
    también cuántas veces no arrancó;
  - derecho (FWD/REV): desvío del rumbo por metro, relación de pulsos izquierda/derecha y PWM
    medio de cada rueda (cuál rueda pide más fuerza), y cm por pulso contra la odometría visual.

Con eso escribe ~/.config/robot_delivery/calibracion_direccion.json (junto a robot.conf) con una
recomendación para el giro en el sitio: cuántos grados antes del objetivo mandar STOP (lo que sigue
girando solo) y el pulso mínimo que alcanza a moverlo. Todavía no lo lee ruta_recta.py.

    python3 navegacion/calibrar_direccion.py              # analiza todo y guarda
    python3 navegacion/calibrar_direccion.py --sin-guardar --detalle
"""
import argparse
import csv
import glob
import json
import os
import statistics as st
import sys
import time

RAIZ = os.path.expanduser("~/Documents/ROS")
DIR_DATASET = os.path.join(RAIZ, "datasets/ruta")
DIR_METRICAS = os.path.join(RAIZ, "esp32/metricas")
CONF = os.environ.get("ROBOT_CONF", os.path.expanduser("~/.config/robot_delivery/robot.conf"))
SALIDA = os.path.join(os.path.dirname(CONF), "calibracion_direccion.json")
PULSOS_POR_CM = 2.09          # el del firmware (robot_motores.ino)
ARRANCA_GRADOS = 1.5          # el rumbo se movió al menos esto: arrancó
GIROS = ("ROTL", "ROTR", "LEFT", "RIGHT")
RECTOS = ("FWD", "REV")


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def archivos():
    vistos, lista = set(), []
    for c in sorted(glob.glob(os.path.join(DIR_DATASET, "2*/telemetria.csv"))):
        carpeta = os.path.basename(os.path.dirname(c))
        vistos.add(carpeta[:15])
        lista.append((carpeta, c))
    for c in sorted(glob.glob(os.path.join(DIR_METRICAS, "ruta_*.csv"))):
        sello = os.path.basename(c)[5:20]
        if sello not in vistos:          # las que no tienen dataset (las primeras corridas)
            lista.append((os.path.basename(c)[:-4], c))
    return lista


def leer(ruta):
    filas = []
    with open(ruta, newline="") as fh:
        for r in csv.DictReader(fh):
            t, yaw = _f(r.get("t")), _f(r.get("yaw"))
            if t is None or yaw is None:
                continue
            partes = (r.get("orden") or "STOP").split()
            filas.append({
                "t": t, "dir": partes[0] if partes else "STOP",
                "vel": int(partes[1]) if len(partes) > 1 and partes[1].isdigit() else None,
                "yaw": yaw, "oi": _f(r.get("odoIzq")), "od": _f(r.get("odoDer")),
                "pi": _f(r.get("pwmIzq")), "pd": _f(r.get("pwmDer")),
                "vx": _f(r.get("vo_x")), "vy": _f(r.get("vo_y")),
            })
    return filas


def tramos(filas):
    """Filas seguidas con la misma dirección (y velocidad)."""
    out, ini = [], 0
    for i in range(1, len(filas) + 1):
        if i == len(filas) or (filas[i]["dir"], filas[i]["vel"]) != (filas[ini]["dir"], filas[ini]["vel"]):
            out.append(filas[ini:i])
            ini = i
    return out


def pendiente(xs, ys):
    if len(xs) < 3:
        return None
    mx, my = st.fmean(xs), st.fmean(ys)
    den = sum((x - mx) ** 2 for x in xs)
    return None if den == 0 else sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / den


def muestras_distintas(seg):
    """Quita las filas repetidas (la telemetría se registra más seguido que llegan los STATUS)."""
    out = [seg[0]]
    for f in seg[1:]:
        if (f["yaw"], f["oi"], f["od"]) != (out[-1]["yaw"], out[-1]["oi"], out[-1]["od"]):
            out.append(f)
    return out


def analizar_giro(seg, siguiente, origen):
    d = seg[0]["dir"]
    signo = 1 if d in ("ROTL", "LEFT") else -1           # izquierda = rumbo sube
    y0, t0 = seg[0]["yaw"], seg[0]["t"]
    dur = seg[-1]["t"] - t0
    m = muestras_distintas(seg)
    giro = [(f["t"], signo * (f["yaw"] - y0)) for f in m]
    t_arr = next((t for t, g in giro if g >= ARRANCA_GRADOS), None)
    r = {"origen": origen, "dir": d, "vel": seg[0]["vel"], "dur_s": round(dur, 2),
         "grados": round(signo * (seg[-1]["yaw"] - y0), 1), "arranco": t_arr is not None,
         "retardo_s": None, "gps": None, "inercia_g": None, "inercia_s": None}
    if t_arr is not None:
        r["retardo_s"] = round(t_arr - t0, 2)
        mov = [(t, g) for t, g in giro if t >= t_arr]
        if mov[-1][0] - mov[0][0] >= 0.4:
            p = pendiente([t for t, _ in mov], [g for _, g in mov])
            r["gps"] = None if p is None else round(p, 1)
    # inercia: lo que sigue girando tras el STOP (hasta 1.2 s o hasta otra orden)
    if siguiente and siguiente[0]["dir"] == "STOP" and r["arranco"]:
        ts = siguiente[0]["t"]
        ventana = [f for f in siguiente if f["t"] - ts <= 1.2]
        if ventana and ventana[-1]["t"] - ts >= 0.6:
            y_stop = seg[-1]["yaw"]
            g = [signo * (f["yaw"] - y_stop) for f in ventana]
            r["inercia_g"] = round(g[-1], 1)
            quieto = next((f["t"] for f in ventana if abs(signo * (f["yaw"] - y_stop) - g[-1]) < 0.3), ts)
            r["inercia_s"] = round(quieto - ts, 2)
    return r


def analizar_recto(seg, origen):
    m = muestras_distintas(seg)
    if len(m) < 4 or seg[-1]["t"] - seg[0]["t"] < 1.5 or None in (m[0]["oi"], m[-1]["oi"]):
        return None
    signo = 1 if seg[0]["dir"] == "FWD" else -1
    di, dd = signo * (m[-1]["oi"] - m[0]["oi"]), signo * (m[-1]["od"] - m[0]["od"])
    dist_m = (di + dd) / 2 / PULSOS_POR_CM / 100
    if dist_m < 0.3:
        return None
    pwm = [(f["pi"], f["pd"]) for f in m if f["pi"] and f["pd"]]
    r = {"origen": origen, "dir": seg[0]["dir"], "vel": seg[0]["vel"], "dist_m": round(dist_m, 2),
         "desvio_g_por_m": round((m[-1]["yaw"] - m[0]["yaw"]) / dist_m, 2),
         "rel_pulsos_izq_der": round(di / dd, 3) if dd > 0 else None,
         "pwm_izq": round(st.fmean(p[0] for p in pwm)) if pwm else None,
         "pwm_der": round(st.fmean(p[1] for p in pwm)) if pwm else None, "cm_por_pulso_vo": None}
    vo = [f for f in m if f["vx"] is not None and f["vy"] is not None]
    if len(vo) >= 2:
        dvo = ((vo[-1]["vx"] - vo[0]["vx"]) ** 2 + (vo[-1]["vy"] - vo[0]["vy"]) ** 2) ** 0.5
        if dvo > 0.3 and len(vo) >= 0.8 * len(m):          # solo con la odometría visual casi entera
            r["cm_por_pulso_vo"] = round(dvo * 100 / ((di + dd) / 2), 3)
    return r


def resumen(valores):
    v = sorted(x for x in valores if x is not None)
    if not v:
        return None
    q = lambda p: v[min(len(v) - 1, int(round(p * (len(v) - 1))))]
    return {"n": len(v), "mediana": round(st.median(v), 2), "p25": round(q(0.25), 2), "p75": round(q(0.75), 2)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sin-guardar", action="store_true", help="solo muestra, no escribe el JSON")
    ap.add_argument("--detalle", action="store_true", help="muestra cada tramo")
    a = ap.parse_args()

    giros, rectos, n_arch = [], [], 0
    for origen, ruta in archivos():
        filas = leer(ruta)
        if len(filas) < 5:
            continue
        n_arch += 1
        ts = tramos(filas)
        for i, seg in enumerate(ts):
            d = seg[0]["dir"]
            if d in GIROS and seg[-1]["t"] - seg[0]["t"] >= 0.2:
                giros.append(analizar_giro(seg, ts[i + 1] if i + 1 < len(ts) else None, origen))
            elif d in RECTOS:
                r = analizar_recto(seg, origen)
                if r:
                    rectos.append(r)
    if a.detalle:
        for r in giros + rectos:
            print(json.dumps(r, ensure_ascii=False))

    cal = {"fecha": time.strftime("%Y-%m-%dT%H:%M:%S"), "archivos": n_arch,
           "tramos_giro": len(giros), "tramos_rectos": len(rectos), "giros": {}, "rectos": {}}
    print(f"{n_arch} telemetrías, {len(giros)} tramos de giro, {len(rectos)} tramos derechos\n")
    print(f"{'orden':<11}{'n':>4}{'no arrancó':>12}{'retardo s':>11}{'°/s':>8}{'inercia °':>11}{'inercia s':>11}")
    for d in GIROS:
        for vel in sorted({g["vel"] for g in giros if g["dir"] == d and g["vel"]}):
            gs = [g for g in giros if g["dir"] == d and g["vel"] == vel]
            # pulsos de al menos 0.6 s: los más cortos se cortan antes de arrancar y no dicen nada
            largos = [g for g in gs if g["dur_s"] >= 0.6]
            fallos = sum(not g["arranco"] for g in largos)
            k = f"{d} {vel}"
            cal["giros"][k] = {
                "tramos": len(gs), "largos": len(largos),
                "no_arranco_pct": round(100 * fallos / len(largos)) if largos else None,
                "retardo_s": resumen(g["retardo_s"] for g in gs),
                "grados_por_s": resumen(g["gps"] for g in gs),
                "inercia_grados": resumen(g["inercia_g"] for g in gs),
                "inercia_s": resumen(g["inercia_s"] for g in gs)}
            c = cal["giros"][k]
            m = lambda x: "-" if not x else f"{x['mediana']:.2f}"
            print(f"{k:<11}{len(gs):>4}{('-' if c['no_arranco_pct'] is None else str(c['no_arranco_pct']) + ' %'):>12}"
                  f"{m(c['retardo_s']):>11}{m(c['grados_por_s']):>8}{m(c['inercia_grados']):>11}{m(c['inercia_s']):>11}")
    print(f"\n{'derecho':<11}{'n':>4}{'metros':>8}{'desvío °/m':>12}{'izq/der':>9}{'PWM izq':>9}{'PWM der':>9}{'cm/pulso VO':>13}")
    for d in RECTOS:
        for vel in sorted({r["vel"] for r in rectos if r["dir"] == d and r["vel"]}):
            rs = [r for r in rectos if r["dir"] == d and r["vel"] == vel]
            k = f"{d} {vel}"
            cal["rectos"][k] = {
                "tramos": len(rs), "metros": round(sum(r["dist_m"] for r in rs), 1),
                "desvio_g_por_m": resumen(r["desvio_g_por_m"] for r in rs),
                "rel_pulsos_izq_der": resumen(r["rel_pulsos_izq_der"] for r in rs),
                "pwm_izq": resumen(r["pwm_izq"] for r in rs), "pwm_der": resumen(r["pwm_der"] for r in rs),
                "cm_por_pulso_vo": resumen(r["cm_por_pulso_vo"] for r in rs)}
            c = cal["rectos"][k]
            m = lambda x, f="{:.2f}": "-" if not x else f.format(x["mediana"])
            print(f"{k:<11}{len(rs):>4}{c['metros']:>8}{m(c['desvio_g_por_m']):>12}{m(c['rel_pulsos_izq_der'], '{:.3f}'):>9}"
                  f"{m(c['pwm_izq'], '{:.0f}'):>9}{m(c['pwm_der'], '{:.0f}'):>9}{m(c['cm_por_pulso_vo'], '{:.3f}'):>13}")

    # Recomendación para el giro en el sitio de ruta_recta.py (ROTL/ROTR juntos, todas las velocidades)
    rot = [g for g in giros if g["dir"] in ("ROTL", "ROTR")]
    rec = {}
    inercia = resumen(g["inercia_g"] for g in rot)
    retardo = resumen(g["retardo_s"] for g in rot)
    gps = resumen(g["gps"] for g in rot)
    if inercia and inercia["n"] >= 5:
        # se manda STOP cuando faltan estos grados: lo que sigue girando solo (mediana, sin pasarse de 15)
        rec["frenar_antes_grados"] = round(min(15.0, max(0.0, inercia["mediana"])), 1)
    if retardo and retardo["n"] >= 5:
        # un pulso más corto que el retardo (p75) + 0.3 s girando no alcanza a mover el robot
        rec["pulso_min_s"] = round(min(1.5, retardo["p75"] + 0.3), 2)
    if gps and gps["n"] >= 5:
        rec["grados_por_s"] = gps["mediana"]
    for lado in ("ROTL", "ROTR"):
        i = resumen(g["inercia_g"] for g in rot if g["dir"] == lado)
        if i and i["n"] >= 3:
            rec[f"frenar_antes_{lado}"] = round(min(15.0, max(0.0, i["mediana"])), 1)
    cal["recomendado"] = rec
    print("\nrecomendado para ruta_recta.py:", json.dumps(rec, ensure_ascii=False))

    if not a.sin_guardar:
        tmp = SALIDA + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(cal, fh, ensure_ascii=False, indent=1)
        os.replace(tmp, SALIDA)
        print(f"guardado en {SALIDA}")


if __name__ == "__main__":
    sys.exit(main())
