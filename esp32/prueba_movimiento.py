#!/usr/bin/env python3
"""Prueba de movimiento a fondo, con las ruedas EN EL AIRE: cada dirección (FWD, REV, ROTL, ROTR, LEFT,
RIGHT) a varias velocidades, por la API de robot_web (/api/manejar cada 0.1 s, como la consola; pasa
por todas las capas de seguridad) y /api/parar al final de cada tramo y siempre al salir.
Por tramo: pulsos de cada rueda, si el sentido es el esperado, retardo hasta el primer pulso,
frecuencia y PWM medios, rescates del firmware, estados Hall crudos y fases que no cambian.
Guarda la telemetría en esp32/metricas/movimiento_<fecha>.csv y el resumen en .json.

    python3 esp32/prueba_movimiento.py [--vel 20,35,50] [--seg 3]
"""
import argparse, csv, json, os, signal, sys, time, urllib.request

URL = os.environ.get("MOTORES_URL", "http://127.0.0.1:6395")
# sentido esperado de cada rueda (+ adelante) y cuánto debería girar la de adentro en los arcos
ESPERADO = {"FWD": (1, 1), "REV": (-1, -1), "ROTL": (-1, 1), "ROTR": (1, -1), "LEFT": (1, 1), "RIGHT": (1, 1)}


def api(ruta, datos=None):
    req = urllib.request.Request(URL + ruta, data=None if datos is None else json.dumps(datos).encode(),
                                 headers={"Content-Type": "application/json"}, method="GET" if datos is None else "POST")
    with urllib.request.urlopen(req, timeout=2) as r:
        return json.loads(r.read() or b"{}")


def parar():
    for _ in range(3):
        try:
            api("/api/parar", {})
            return
        except Exception:
            time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vel", default="20,35,50")
    ap.add_argument("--seg", type=float, default=3.0)
    ap.add_argument("--dirs", default="FWD,REV,ROTL,ROTR,LEFT,RIGHT")
    a = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: (parar(), sys.exit(1)))
    m = api("/api/motores")
    if not m.get("conectada") or (m.get("enlace") or {}).get("estado") == "caido":
        sys.exit(f"ESP32 sin conexión: {m.get('error')}")
    sello = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.expanduser(f"~/Documents/ROS/esp32/metricas/movimiento_{sello}")
    filas, tramos = [], []
    t0 = time.monotonic()
    try:
        for vel in [int(v) for v in a.vel.split(",")]:
            for d in a.dirs.split(","):
                tel0 = api("/api/motores")["telemetria"]
                ini, primero, crudos, muestras, t_vista = time.monotonic(), {"izq": None, "der": None}, {"izq": [], "der": []}, [], None
                while time.monotonic() - ini < a.seg:
                    r = api("/api/manejar", {"dir": d, "vel": vel})
                    if r.get("ok") is False:
                        raise RuntimeError(f"orden rechazada: {r}")
                    m = api("/api/motores")
                    t = m.get("telemetria") or {}
                    ahora = time.monotonic() - ini
                    for lado, k in (("izq", "odoIzq"), ("der", "odoDer")):
                        if primero[lado] is None and abs(t.get(k, 0) - tel0.get(k, 0)) >= 2:
                            primero[lado] = round(ahora, 2)
                    if m.get("telemetria") != t_vista:
                        t_vista = m.get("telemetria")
                        crudos["izq"].append(t.get("rawIzq")); crudos["der"].append(t.get("rawDer"))
                        muestras.append(t)
                        filas.append({"t": round(time.monotonic() - t0, 2), "orden": f"{d} {vel}", **{k: t.get(k) for k in (
                            "odoIzq", "odoDer", "frecIzq", "frecDer", "pwmIzq", "pwmDer", "rawIzq", "rawDer",
                            "impIzq", "impDer", "yawAct", "modo")}, "p95_ms": (m.get("enlace") or {}).get("p95_ms")})
                    time.sleep(0.1)
                parar()
                time.sleep(1.5)
                tel1 = api("/api/motores")["telemetria"]
                di, dd = tel1["odoIzq"] - tel0["odoIzq"], tel1["odoDer"] - tel0["odoDer"]
                mov = [s for s in muestras[len(muestras) // 3:]]     # ya en marcha
                media = lambda k: round(sum(abs(s.get(k) or 0) for s in mov) / len(mov), 1) if mov else None
                fases = {}
                for lado in ("izq", "der"):
                    v = [x for x in crudos[lado] if isinstance(x, int)]
                    fases[lado] = "".join(f if len({(x >> b) & 1 for x in v}) == 2 else f.lower()
                                          for f, b in (("A", 2), ("B", 1), ("C", 0))) if len(v) >= 8 else "?"
                ei, ed = ESPERADO[d]
                sentido = lambda n, e: "ok" if abs(n) >= 5 and (n > 0) == (e > 0) else ("quieta" if abs(n) < 5 else "AL REVÉS")
                tr = {"orden": d, "vel": vel, "pulsos_izq": di, "pulsos_der": dd,
                      "sentido_izq": sentido(di, ei), "sentido_der": sentido(dd, ed),
                      "arranque_izq_s": primero["izq"], "arranque_der_s": primero["der"],
                      "frec_izq": media("frecIzq"), "frec_der": media("frecDer"),
                      "pwm_izq": media("pwmIzq"), "pwm_der": media("pwmDer"),
                      "rescates_izq": tel1.get("impIzq", 0) - tel0.get("impIzq", 0),
                      "rescates_der": tel1.get("impDer", 0) - tel0.get("impDer", 0),
                      "fases_izq": fases["izq"], "fases_der": fases["der"],
                      "imposibles_der_pct": round(100 * sum(x in (0, 7) for x in crudos["der"]) / max(1, len(crudos["der"])))}
                tramos.append(tr)
                print(f"{d:5} {vel:3}%  izq {di:+5} ({tr['sentido_izq']:8}) der {dd:+5} ({tr['sentido_der']:8})  "
                      f"arranque {primero['izq']}/{primero['der']} s  PWM {tr['pwm_izq']}/{tr['pwm_der']}  "
                      f"rescates {tr['rescates_izq']}/{tr['rescates_der']}  fases {fases['izq']}/{fases['der']}", flush=True)
    finally:
        parar()
        if filas:
            with open(base + ".csv", "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(filas[0])); w.writeheader(); w.writerows(filas)
        with open(base + ".json", "w") as f:
            json.dump({"fecha": sello, "tramos": tramos}, f, ensure_ascii=False, indent=1)
        print("guardado en", base + ".csv / .json")


if __name__ == "__main__":
    main()
