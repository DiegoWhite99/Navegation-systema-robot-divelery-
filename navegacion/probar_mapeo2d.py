#!/usr/bin/env python3
"""Prueba el mapeo 2D sin el robot: LIDAR simulado recorriendo la casa de prueba + el mapeo 2D
de verdad (slam_toolbox_bringup sin driver) y mide qué tan bien queda el mapa y cuánto consume.

  python3 probar_mapeo2d.py                     # odometría con el LIDAR (lo nuevo)
  python3 probar_mapeo2d.py --odometria fija    # la TF quieta de antes, para comparar
  python3 probar_mapeo2d.py --con-plano         # suma mapa_web.py (como en un mapeo real)

Todo corre en ROS_DOMAIN_ID 77 y solo en esta máquina: el /scan simulado nunca se mezcla con el
del robot. No toca el hardware ni /dev/shm/panel_slam. Deja en la carpeta de salida el mapa
(.pgm/.yaml), registro.json, resultado.json y comparacion.png (paredes reales en gris, mapa
obtenido en rojo, recorrido real en verde y el estimado en azul).
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

import cv2
import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
from medir_recursos import Medidor  # noqa: E402
from mundo import Mundo  # noqa: E402

ROS = ("source /opt/ros/jazzy/setup.bash && "
       "source ~/Documents/ROS/ros2_ws/install/setup.bash && ")
VENV_PY = os.path.expanduser("~/Documents/ROS/vision/.venv/bin/python")
MAPA_WEB = os.path.expanduser("~/Documents/ROS/vision/mapa_web.py")
DOMINIO = "77"


def lanzar(cmd, log, env):
    return subprocess.Popen(["bash", "-c", cmd], stdout=open(log, "w"), stderr=subprocess.STDOUT,
                            env=env, start_new_session=True)


def detener(proc, espera=15):
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(espera)
    except (subprocess.TimeoutExpired, ProcessLookupError):
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def a_mundo(p, p0):
    """Pose en el marco del mapa (empieza donde arrancó el robot) -> marco del mundo simulado."""
    x0, y0, t0 = p0
    c, s = math.cos(t0), math.sin(t0)
    return x0 + c * p[0] - s * p[1], y0 + s * p[0] + c * p[1], p[2] + t0


def evaluar(registro, mapa_yaml, mundo, salida_png):
    filas = registro["registro"]
    p0 = filas[0]["real"]
    res = {}
    for clave in ("odom", "mapa"):
        errores = []
        for f in filas:
            if clave in f:
                x, y, _ = a_mundo(f[clave], p0)
                errores.append(math.hypot(x - f["real"][0], y - f["real"][1]))
        if errores:
            res[f"error_{clave}_m"] = {"rms": round(float(np.sqrt(np.mean(np.square(errores)))), 3),
                                       "max": round(max(errores), 3), "final": round(errores[-1], 3)}
    # Paredes del mapa obtenido contra las reales
    escala = 4
    gt = mundo.ocupado
    dist_gt = cv2.distanceTransform((~gt).astype(np.uint8), cv2.DIST_L2, 5) * mundo.res
    img = np.full((gt.shape[0] * escala, gt.shape[1] * escala, 3), 255, np.uint8)
    img[np.repeat(np.repeat(gt[::-1], escala, 0), escala, 1)] = (150, 150, 150)   # fila 0 = arriba

    def px(x, y):
        return (int((x - mundo.ox) / mundo.res * escala),
                int((gt.shape[0] - (y - mundo.oy) / mundo.res) * escala))

    if mapa_yaml and os.path.exists(mapa_yaml):
        m = Mundo.desde_yaml(mapa_yaml)
        f_, c_ = np.nonzero(m.ocupado)
        mx = m.ox + (c_ + 0.5) * m.res
        my = m.oy + (f_ + 0.5) * m.res
        c0, s0 = math.cos(p0[2]), math.sin(p0[2])
        wx = p0[0] + c0 * mx - s0 * my
        wy = p0[1] + s0 * mx + c0 * my
        ci = np.clip(((wx - mundo.ox) / mundo.res).astype(int), 0, gt.shape[1] - 1)
        fi = np.clip(((wy - mundo.oy) / mundo.res).astype(int), 0, gt.shape[0] - 1)
        d = dist_gt[fi, ci]
        if len(d):
            res["paredes"] = {"celdas": int(len(d)), "error_mediana_m": round(float(np.median(d)), 3),
                              "error_p90_m": round(float(np.percentile(d, 90)), 3),
                              "a_menos_de_10cm_pct": round(float((d <= 0.10).mean() * 100), 1),
                              # paredes que no existen (mapa corrido o borroso): lejos de toda pared real
                              "falsas_pct": round(float((d > 0.15).mean() * 100), 1)}
        for x, y in zip(wx, wy):
            cv2.circle(img, px(x, y), 2, (40, 40, 220), -1)
    real = [px(f["real"][0], f["real"][1]) for f in filas]
    est = [px(*a_mundo(f["mapa"], p0)[:2]) for f in filas if "mapa" in f]
    for camino, color in ((real, (40, 170, 40)), (est, (220, 120, 30))):
        if len(camino) > 1:
            cv2.polylines(img, [np.array(camino, np.int32)], False, color, 2)
    cv2.imwrite(salida_png, img)
    return res


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--odometria", choices=("laser", "fija"), default="laser")
    p.add_argument("--mundo", default="casa")
    p.add_argument("--con-plano", action="store_true", help="incluye mapa_web.py en la medición")
    p.add_argument("--sim-args", default="--giro-sitio", help="argumentos extra para sim_lidar.py")
    p.add_argument("--salida", default=os.path.expanduser(
        f"~/.cache/robot_delivery/pruebas/mapeo2d_{time.strftime('%Y%m%d_%H%M%S')}"))
    p.add_argument("--limite", type=float, default=900, help="segundos máximos de recorrido")
    p.add_argument("--dominio", default=DOMINIO, help="ROS_DOMAIN_ID de la prueba (nunca 0)")
    p.add_argument("--params", default="", help="otro .yaml de slam_toolbox (para comparar ajustes)")
    a = p.parse_args()

    os.makedirs(os.path.join(a.salida, "shm"), exist_ok=True)
    os.makedirs(os.path.join(a.salida, "cache"), exist_ok=True)
    if a.dominio.strip() in ("", "0"):
        sys.exit("el dominio 0 es el del robot: usa otro")
    env = dict(os.environ, ROS_DOMAIN_ID=a.dominio, ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               PANEL_SLAM_DIR=os.path.join(a.salida, "shm"),
               PANEL_SLAM_CACHE=os.path.join(a.salida, "cache"), PYTHONUNBUFFERED="1")
    registro = os.path.join(a.salida, "registro.json")
    procesos = []
    print(f"Prueba de mapeo 2D · odometría {a.odometria} · salida {a.salida}", flush=True)
    try:
        extra = f" params_file:={a.params}" if a.params else ""
        procesos.append(lanzar(ROS + f"ros2 launch slam_toolbox_bringup bringup_launch.py lidar:=false "
                               f"odometria:={a.odometria}{extra}", os.path.join(a.salida, "mapeo.log"), env))
        if a.con_plano:
            procesos.append(lanzar(ROS + f"{VENV_PY} {MAPA_WEB}", os.path.join(a.salida, "plano.log"), env))
        time.sleep(4)
        sim = lanzar(ROS + f"python3 {AQUI}/sim_lidar.py --mundo {a.mundo} --ruta auto --salir "
                     f"--registro {registro} {a.sim_args}", os.path.join(a.salida, "sim.log"), env)
        procesos.append(sim)
        med = Medidor({"slam_toolbox": "async_slam_toolbox_node", "icp_odometry": "icp_odometry",
                       "tf_estaticas": "static_transform_publisher", "mapa_web": "mapa_web.py",
                       "sim_lidar(no cuenta)": "sim_lidar.py"},
                      sesiones={proc.pid for proc in procesos})   # solo lo de esta prueba
        t0 = time.monotonic()
        while sim.poll() is None and time.monotonic() - t0 < a.limite:
            med.muestra()
            time.sleep(2)
        duracion = time.monotonic() - t0
        recursos = med.resumen()
        sim_cpu = recursos.pop("sim_lidar(no cuenta)", None)
        if sim_cpu:   # el simulador no es parte del robot: se resta del total
            recursos["total"]["cpu_media"] = round(recursos["total"]["cpu_media"] - sim_cpu["cpu_media"], 1)
            recursos["total"]["ram_mb"] = round(recursos["total"]["ram_mb"] - sim_cpu["ram_mb"], 0)
        mapa = os.path.join(a.salida, "mapa")
        guardar = subprocess.run(["bash", "-c", ROS + f"ros2 run nav2_map_server map_saver_cli -f {mapa} "
                                  "--ros-args -p save_map_timeout:=10.0"], env=env,
                                 capture_output=True, text=True, timeout=60)
        if guardar.returncode != 0:
            print("map_saver falló:", guardar.stdout[-400:], guardar.stderr[-400:])
    finally:
        for proc in reversed(procesos):
            detener(proc)

    with open(registro, encoding="utf-8") as f:
        reg = json.load(f)
    mundo = Mundo.casa() if a.mundo == "casa" else (Mundo.pasillo() if a.mundo == "pasillo"
                                                     else Mundo.desde_yaml(a.mundo))
    resultado = {"odometria": a.odometria, "mundo": a.mundo, "duracion_s": round(duracion),
                 "recorrido_m": round(reg["recorrido_m"], 1), "choques": reg["choques"],
                 "ruta_completa": reg["terminado"], "recursos": recursos}
    resultado.update(evaluar(reg, mapa + ".yaml", mundo, os.path.join(a.salida, "comparacion.png")))
    with open(os.path.join(a.salida, "resultado.json"), "w", encoding="utf-8") as f:
        json.dump(resultado, f, indent=1, ensure_ascii=False)
    print(json.dumps(resultado, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
