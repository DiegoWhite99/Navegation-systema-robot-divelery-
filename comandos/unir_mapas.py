#!/usr/bin/env python3
"""Une varios mapas 3D del mismo lugar en uno solo, para que el robot planee rutas sobre él.

Lo lanza robot_web.py (POST /api/mapas/unir) como proceso aparte; también sirve a mano:
    python3 comandos/unir_mapas.py --nombre "Piso 4 completo" mapa3d_20261210_143123 mapa3d_20261210_144245 ...

Pasos (el avance va a <PANEL_SLAM_DIR>/union.json, que lee la consola):
 1. rtabmap-reprocess en multisesión: RTAB-Map reconoce los mismos sitios en los distintos recorridos
    (cierres de lazo entre sesiones) y los deja en un solo marco, aunque cada uno empezara en otro lado.
 2. rtabmap-export --opt 2: nube de puntos (_cloud.ply) y recorrido del grafo unido (el que dejó el
    paso 1; sin --opt 2 se exportaba solo el pedazo del último recorrido si ese quedó suelto).
 3. Plano (_plano.png/.json, igual que un mapa grabado) y PLANO DE NAVEGACIÓN (_ruta.pgm/.yaml, formato
    de map_saver: 0 = ocupado, 254 = libre, 205 = sin ver) con el análisis de calor de vista_mapa.py:
    obstáculos de 8 cm a 1.5 m sobre el piso y zona transitable = área mapeada + piso visto + recorrido.
 4. Medidas y semáforo con medir_mapa.py: áreas (libre, navegable para el robot, total), largo × ancho,
    y por cada mapa de origen si quedó conectado, con cuántos enlaces y cuánto piso aporta él solo.
 5. _info.json con de qué mapas salió, union.detalle (cada recorrido), medicion y calificacion.
El resultado es un mapa 3D más (mapa3d_<fecha>), con todo lo de un mapa normal en la página MAPAS.
Los mapas de origen no se tocan.
"""
import argparse
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time

RAIZ = os.path.expanduser("~/Documents/ROS")
sys.path[:0] = [RAIZ, os.path.join(RAIZ, "vision")]
os.environ.setdefault("VISTA_SIN_GPU", "1")      # en la CPU: no compite por la GPU con el mapeo ni Cosmos

import cv2                                         # noqa: E402
import numpy as np                                 # noqa: E402
import slam_control_panel as P                     # noqa: E402  (comandos de RTAB-Map y medir_calidad)
import vista_mapa as vm                            # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import medir_mapa as M                             # noqa: E402  (plano de navegación, áreas y semáforo)

SHM = os.environ.get("PANEL_SLAM_DIR", "/dev/shm/panel_slam")
ESTADO = os.path.join(SHM, "union.json")
BASE_RE = re.compile(r"^mapa3d_\d{8}_\d{6}$")
PLANO_W, PLANO_H = 1400, 1050                     # como mapa_web.py
MAX_MAPAS = 12
# rtabmap-export con --opt 2: usa el grafo que dejó rtabmap-reprocess (el de los recorridos unidos).
# Sin eso vuelve a optimizar desde el último nodo y, si ese recorrido quedó suelto, exporta solo ese
# pedazo (pasó el 2026-12-11: 7 poses y 21 mil puntos en vez de 49 poses y 274 mil).
EXPORT_NUBE = "rtabmap-export --opt 2 --cloud --output_dir {out} {db}"
EXPORT_POSES = "rtabmap-export --opt 2 --poses --output_dir {out} {db}"

hijo = None


def escribir(ruta, texto):
    with open(ruta + ".tmp", "w", encoding="utf-8") as f:
        f.write(texto)
    os.replace(ruta + ".tmp", ruta)


class Avance:
    def __init__(self, bases, nombre):
        self.d = {"estado": "uniendo", "pid": os.getpid(), "bases": bases, "nombre": nombre,
                  "t_inicio": time.time(), "paso": "", "pct": 0, "texto": "", "resultado": None}

    def __call__(self, paso, pct, texto, **extra):
        self.d.update(paso=paso, pct=int(pct), texto=texto, t=time.time(), **extra)
        os.makedirs(SHM, exist_ok=True)
        escribir(ESTADO, json.dumps(self.d, ensure_ascii=False))


def correr(cmd, avance=None, total=None):
    """Corre un comando con el entorno de ROS; con `avance`, sigue «Processed n/m nodes»."""
    global hijo
    hijo = P.run_shell(cmd, new_group=True)
    salida = []
    for linea in hijo.stdout:
        salida.append(linea)
        m = re.search(r"Processed (\d+)/(\d+) nodes", linea)
        if m and avance:
            n, tot = int(m.group(1)), int(m.group(2))
            avance("uniendo", 5 + 60 * n / max(1, tot),
                   f"RTAB-Map busca los mismos sitios en los recorridos: foto clave {n} de {tot}")
    hijo.wait()
    codigo, hijo = hijo.returncode, None
    return codigo, "".join(salida)


def main():
    ap = argparse.ArgumentParser(description="Une mapas 3D del mismo lugar (RTAB-Map multisesión).")
    ap.add_argument("bases", nargs="+", help="mapas a unir: mapa3d_AAAAMMDD_HHMMSS (2 a 12)")
    ap.add_argument("--nombre", default="")
    ap.add_argument("--carpeta", default=P.MAPS_3D_DIR)
    a = ap.parse_args()

    bases = sorted(dict.fromkeys(a.bases))
    nombre = (a.nombre or "").strip()[:60] or "Mapa unido"
    avance = Avance(bases, nombre)
    if not 2 <= len(bases) <= MAX_MAPAS:
        avance("error", 0, f"Escoge de 2 a {MAX_MAPAS} mapas.", estado="error")
        return 2
    for b in bases:
        if not BASE_RE.match(b) or not os.path.exists(os.path.join(a.carpeta, b + ".db")):
            avance("error", 0, f"No encuentro el mapa 3D {b}.", estado="error")
            return 2

    sello = time.strftime("%Y%m%d_%H%M%S")
    base = f"mapa3d_{sello}"
    tmp = os.path.join(a.carpeta, f".union_{sello}")
    os.makedirs(tmp, exist_ok=True)

    def cortar(*_):
        if hijo and hijo.poll() is None:
            try:
                os.killpg(hijo.pid, signal.SIGKILL)
            except OSError:
                pass
        shutil.rmtree(tmp, ignore_errors=True)
        avance("cancelado", 0, "Unión cancelada: no se guardó nada.", estado="cancelado")
        os._exit(1)
    signal.signal(signal.SIGTERM, cortar)
    signal.signal(signal.SIGINT, cortar)

    try:
        t0 = time.time()
        db = os.path.join(tmp, base + ".db")
        entrada = ";".join(os.path.join(a.carpeta, b + ".db") for b in bases)
        avance("uniendo", 3, f"Uniendo {len(bases)} mapas con RTAB-Map (multisesión)…")
        codigo, log = correr(f'rtabmap-reprocess "{entrada}" "{db}"', avance)
        if codigo != 0 or not os.path.exists(db):
            raise RuntimeError("RTAB-Map no pudo unir los mapas: " + (log.strip().splitlines() or ["sin salida"])[-1][:200])
        m = re.findall(r"Sessions linked to the last pose: (\d+)/(\d+)", log)
        unidas, sesiones_rtab = (int(m[-1][0]), int(m[-1][1])) if m else (None, len(bases))
        m = re.findall(r"Total loop closures = \d+ .*?Inter=(\d+)", log)
        entre = int(m[-1]) if m else None

        avance("exportando", 68, "Sacando la nube 3D y el recorrido del mapa unido…")
        for cmd in (EXPORT_NUBE.format(out=tmp, db=db), EXPORT_POSES.format(out=tmp, db=db)):
            codigo, log = correr(cmd)
            if codigo != 0:
                raise RuntimeError("No pude exportar el mapa unido: " + (log.strip().splitlines() or [""])[-1][:200])
        ply = os.path.join(tmp, base + "_cloud.ply")
        if not os.path.exists(ply):
            raise RuntimeError("El mapa unido quedó sin nube 3D (¿los mapas tenían fotos clave?).")
        poses = os.path.join(tmp, base + "_poses.txt")
        camino, rumbos = M.leer_poses(poses) if os.path.exists(poses) else ([], [])

        # qué recorrido salió de cada mapa y si quedó dentro del mapa unido
        fuentes = [(b, os.path.join(a.carpeta, b + ".db"), P.leer_info(os.path.join(a.carpeta, b + ".db")).get("nombre", b))
                   for b in bases]
        sesiones, _ = M.sesiones_union(db, fuentes, [p[3] for p in camino])
        nodos_mapa = M.sesion_de_nodos(db)
        conectados = sum(1 for x in sesiones if x["conectado"])

        avance("plano", 80, "Dibujando el plano y el plano de navegación…")
        xyz, rgb = vm.cargar_ply(ply)
        escena = vm.Escena(xyz, rgb, separacion=0.05, camino=[p[:3] for p in camino], limpiar_ruido=False)
        img, mt = vm.render(escena, 90.0, 90.0, PLANO_W, PLANO_H, usar_gpu=False)
        ok, png = cv2.imencode(".png", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        if not ok:
            raise RuntimeError("No pude guardar el plano.")
        with open(os.path.join(tmp, base + "_plano.png"), "wb") as f:
            f.write(png.tobytes())
        res = 1.0 / mt["s"]
        recorrido = M.largo_camino(camino, nodos_mapa)
        cal = escena.calor()
        c, x0, y0, obst = cal["celda"], cal["x0"], cal["y0"], cal["obst"]
        libre = (cal["libre"] | M.rayos_vistos(obst, c, x0, y0, camino, rumbos)) & ~obst
        avance("plano", 86, "Midiendo el área y lo que aporta cada recorrido…")
        med = M.medir_grilla(libre, obst, c)
        med["recorrido_m"] = recorrido
        M.aporte_sesiones(sesiones, camino, rumbos, nodos_mapa, obst, libre, c, x0, y0)
        area = med["area_libre_m2"]
        escribir(os.path.join(tmp, base + "_plano.json"), json.dumps({
            "res": res, "w": PLANO_W, "h": PLANO_H,
            "origen": [mt["centro"][0] + mt["u0"] - PLANO_W / 2 * res, mt["centro"][1] + mt["v0"] - PLANO_H / 2 * res],
            "t_mapa": time.time(), "gpu": False, "puntos": int(len(xyz)), "tipo": "3d", "area_m2": area,
            "recorrido_m": recorrido,
            "camino": [[round(v, 3) for v in p[:2]] for p in camino[::max(1, len(camino) // 400)]]}))
        M.guardar_plano_navegacion(tmp, base, libre, obst, c, x0, y0)

        avance("guardando", 92, "Guardando el mapa unido…")
        for f in os.listdir(tmp):
            if f.startswith(base) and not f.endswith("_poses.txt"):
                shutil.move(os.path.join(tmp, f), os.path.join(a.carpeta, f))
        shutil.rmtree(tmp, ignore_errors=True)
        db_final = os.path.join(a.carpeta, base + ".db")
        calidad = P.medir_calidad(db_final)
        todos = conectados == len(bases)
        union = {"recorridos": len(bases), "conectados": conectados, "todos_conectados": todos,
                 "sesiones_rtabmap": sesiones_rtab, "unidas_al_final": unidas,
                 "cierres_entre_recorridos": entre, "segundos": round(time.time() - t0, 1),
                 "detalle": sesiones}
        med["t"], med["version"] = time.time(), M.VERSION
        calif = M.calificar(med, "unido", calidad=calidad, union=union, puntos=int(len(xyz)), recorrido_m=recorrido)
        info = {
            "nombre": nombre, "estado": "prueba", "creado": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "sensores": "camara", "tipo": "unido", "lugares": [], "checklist": {}, "calidad": calidad,
            "unido_de": [{"base": x["base"], "nombre": x["nombre"]} for x in sesiones],
            "union": union, "medicion": med, "calificacion": calif,
            "ruta": {"yaml": base + "_ruta.yaml", "celda_m": c, "area_libre_m2": area,
                     "recorrido_m": recorrido},
        }
        P.escribir_json(os.path.join(a.carpeta, base + "_info.json"), info)
        sueltos = [x["nombre"] for x in sesiones if not x["conectado"]]
        nota = f"Calidad {calif['texto'].lower()} ({calif['nota']}/100)"
        if todos:
            texto = (f"Listo: los {len(bases)} recorridos quedaron en un solo mapa ({entre} sitios reconocidos "
                     f"entre ellos). {area} m² de piso libre, {med['area_navegable_m2']} m² navegables. {nota}.")
        else:
            texto = (f"Mapa unido con {conectados} de {len(bases)} recorridos. Quedaron fuera: "
                     f"{', '.join(sueltos[:4])}{'…' if len(sueltos) > 4 else ''} (no tienen vistas en común "
                     f"con el resto; para sumarlos, mapea de nuevo pasando por la zona que comparten). "
                     f"{area} m² de piso libre. {nota}.")
        nivel = {"verde": "ok", "amarillo": "aviso", "rojo": "mal"}[calif["semaforo"]] if todos else "aviso"
        avance("listo", 100, texto, estado="listo", nivel=nivel, resultado=base)
        return 0
    except Exception as e:  # noqa: BLE001
        shutil.rmtree(tmp, ignore_errors=True)
        avance("error", 0, str(e)[:300], estado="error")
        return 1


if __name__ == "__main__":
    sys.exit(main())
