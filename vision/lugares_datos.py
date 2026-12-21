#!/usr/bin/env python3
"""Fase 1 · Datos reales para reconocer lugares: saca de la .db de RTAB-Map cada cuadro guardado
(color + profundidad) con su pose ya optimizada y lo deja en datasets/lugares/<base>/real/.

La .db no se toca (rtabmap-export solo lee) y los originales a 640x480 siguen en ella: aquí van
a 160x120, que es lo que usan la red y el simulador. «Apto» = mapa con semáforo verde o amarillo
(un mapa en rojo tiene poses dudosas y enseñaría lugares equivocados).

Uso (Python de vision/.venv; necesita ROS para rtabmap-export):
  .venv/bin/python lugares_datos.py <base> [--semaforo=verde]   un mapa (mapa3d_AAAAMMDD_HHMMSS)
  .venv/bin/python lugares_datos.py --todos         los que falten (--rehacer: todos)
Lo llama también robot_mapeo.py al guardar un mapa 3D.
"""
import glob
import os
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime

import cv2
import numpy as np

import lugares_comun as L

SOURCE = "source /opt/ros/jazzy/setup.bash"
APTOS = ("verde", "amarillo")


def semaforo(base):
    info = L.leer_json(os.path.join(L.MAPAS_3D, base + "_info.json"), {})
    cal = info.get("calificacion") or {}
    return (cal.get("semaforo") or "").lower() or None, cal.get("nota"), info


def exportar(db, carpeta):
    cmd = (f"{SOURCE} && rtabmap-export --images_id --poses_camera --opt 2 "
           f"--output_dir '{carpeta}' --output c '{db}'")
    r = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=600)
    if r.returncode:
        raise RuntimeError("rtabmap-export falló: " + (r.stderr or r.stdout).strip()[-300:])


def leer_poses(ruta):
    """#timestamp x y z qx qy qz qw id -> {id: (t, [x, y, z, yaw, cabeceo])}."""
    poses = {}
    with open(ruta, encoding="utf-8") as f:
        for linea in f:
            if linea.startswith("#") or not linea.strip():
                continue
            v = linea.split()
            t, x, y, z, qx, qy, qz, qw = map(float, v[:8])
            poses[int(v[8])] = (t, L.pose_optica(x, y, z, qx, qy, qz, qw))
    return poses


def extraer(base, rehacer=False, semaforo_dado=None):
    db = os.path.join(L.MAPAS_3D, base + ".db")
    if not os.path.exists(db):
        raise FileNotFoundError(db)
    destino = os.path.join(L.carpeta_mapa(base), "real")
    if os.path.exists(os.path.join(destino, "datos.npz")) and not rehacer:
        return L.leer_json(os.path.join(destino, "manifiesto.json"), {})
    tmp = tempfile.mkdtemp(prefix="lugares_")
    try:
        exportar(db, tmp)
        ruta_poses = os.path.join(tmp, "c_camera_poses.txt")
        poses = leer_poses(ruta_poses) if os.path.exists(ruta_poses) else {}
        prof, color, pose, t = [], [], [], []
        for nid in sorted(poses):
            rgb = cv2.imread(os.path.join(tmp, "c_rgb", f"{nid}.jpg"))
            if rgb is None:
                rgb = cv2.imread(os.path.join(tmp, "c_rgb", f"{nid}.png"))
            dep = cv2.imread(os.path.join(tmp, "c_depth", f"{nid}.png"), cv2.IMREAD_UNCHANGED)
            if rgb is None or dep is None or dep.dtype != np.uint16:
                continue
            if rgb.shape[:2] != (480, 640):     # otra resolución: la geometría no calza con L.FX
                continue
            prof.append(L.reducir_prof(dep))
            color.append(L.reducir_color(rgb))
            pose.append(poses[nid][1])
            t.append(poses[nid][0])
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    sem, nota, info = semaforo(base)
    sem = sem or semaforo_dado      # recién guardado aún no tiene calificación: la del panel
    man = {"origen": "real", "mapa": base, "nombre": info.get("nombre"), "tipo": info.get("tipo"),
           "sensores": info.get("sensores", "camara"), "semaforo": sem, "nota": nota,
           "apto": sem in APTOS and len(pose) >= 10,
           "creado": datetime.now().isoformat(timespec="seconds"),
           "fuente": "rtabmap-export --images_id --poses_camera --opt 2 (poses optimizadas)"}
    if not pose:
        man["apto"] = False
        os.makedirs(destino, exist_ok=True)
        L.escribir_json(os.path.join(destino, "manifiesto.json"), dict(man, cuadros=0))
        return dict(man, cuadros=0)
    L.guardar_conjunto(destino, np.stack(prof), np.stack(color), np.array(pose), np.array(t), man)
    return L.leer_json(os.path.join(destino, "manifiesto.json"), {})


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    rehacer = "--rehacer" in sys.argv
    sem = next((a.split("=", 1)[1].lower() for a in sys.argv if a.startswith("--semaforo=")), None)
    if "--todos" in sys.argv:
        bases = sorted(os.path.basename(p)[:-3] for p in glob.glob(os.path.join(L.MAPAS_3D, "mapa3d_*.db")))
    elif args:
        bases = args
    else:
        print(__doc__)
        return 2
    malos = 0
    for base in bases:
        try:
            m = extraer(base, rehacer, sem)
            print(f"{base}: {m.get('cuadros', 0)} cuadros · semáforo {m.get('semaforo') or 'sin medir'}"
                  f" · {'apto' if m.get('apto') else 'no apto'}")
        except Exception as e:  # noqa: BLE001  (uno malo no frena a los demás)
            malos += 1
            print(f"{base}: ✗ {e}")
    return 1 if malos and len(bases) == 1 else 0


if __name__ == "__main__":
    sys.exit(main())
