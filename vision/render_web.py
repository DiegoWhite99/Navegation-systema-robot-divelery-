#!/usr/bin/env python3
"""Dibuja vistas de los mapas guardados para la página web (mapa de calor, 2D y 2.5D en la GPU).

Lo lanza comandos/robot_web.py con el Python del venv (vision/.venv) y le habla por la entrada y
la salida estándar, una línea JSON por pedido y por respuesta:
  pedido:    {"base": "mapa3d_AAAAMMDD_HHMMSS" (o mapa2d_… del LIDAR), "yaw": 90, "pitch": 90, "zoom": 1.0,
              "modo": "calor" | "real", "W": 1100, "H": 760, "salida": "/dev/shm/.../x.png"}
  respuesta: {"ok": true, "ms": 160, "gpu": true, "puntos": 451465}
             {"ok": false, "error": "..."}
Guarda en memoria el último mapa abierto. Se cierra solo tras INACTIVO_S sin pedidos (así la GPU
y unos 0.8 GB de RAM quedan libres) o cuando robot_web.py cierra la tubería.
Prueba a mano:  echo '{"base":"mapa3d_20261202_104559","modo":"calor","salida":"/tmp/x.png"}' |
                .venv/bin/python render_web.py
"""
import json
import os

import numpy as np
import re
import select
import sys
import time

INACTIVO_S = 120
MAPAS_3D = os.environ.get("ROBOT_MAPAS_3D", os.path.expanduser("~/Documents/ROS/mapas/3d"))  # otra solo en pruebas
MAPAS_2D = os.path.expanduser("~/Documents/ROS/mapas/2d")
BASE_RE = re.compile(r"^mapa[23]d_\d{8}_\d{6}$")

# Las respuestas van por una copia de la salida estándar; lo que impriman las bibliotecas
# (CuPy, avisos de vista_mapa) se desvía a stderr para no mezclarse con el protocolo.
_respuestas = os.fdopen(os.dup(sys.stdout.fileno()), "w", buffering=1)
sys.stdout = sys.stderr


def responder(datos):
    _respuestas.write(json.dumps(datos) + "\n")
    _respuestas.flush()


def leer_json(ruta, defecto):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


def numero(valor, defecto, minimo, maximo):
    try:
        v = float(valor)
    except (TypeError, ValueError):
        return defecto
    return defecto if v != v else min(max(v, minimo), maximo)   # v != v: NaN


class Dibujante:
    def __init__(self):
        import vista_mapa as vm   # tarda unos segundos: CuPy y CUDA
        self.vm = vm
        self.base = None
        self.escena = None

    def _abrir(self, base):
        if base == self.base:
            return
        vm = self.vm
        if base.startswith("mapa2d_"):                # mapa del LIDAR: grilla de ocupación
            ruta = os.path.join(MAPAS_2D, base)
            if not os.path.exists(ruta + ".yaml"):
                raise FileNotFoundError("este mapa 2D no tiene su grilla guardada (.yaml/.pgm)")
            self.escena, self.base = None, None
            grid = vm.cargar_mapa_2d(ruta + ".yaml")
            escena = vm.Escena(np.zeros((0, 3), np.float32), np.zeros((0, 3), np.uint8),
                               grid=grid, lugares=leer_json(ruta + "_info.json", {}).get("lugares", []),
                               limpiar_ruido=False)
            escena.camino = [tuple(p) for p in leer_json(ruta + "_plano.json", {}).get("camino", [])]
            self.escena, self.base = escena, base
            return
        ruta = os.path.join(MAPAS_3D, base)
        ply = ruta + "_cloud.ply"
        if not os.path.exists(ply):
            raise FileNotFoundError("este mapa no tiene la nube 3D guardada (_cloud.ply)")
        self.escena, self.base = None, None          # suelta el mapa anterior antes de cargar
        xyz, rgb = vm.cargar_ply(ply)
        objetos = [o for o in leer_json(ruta + "_objetos.json", {}).get("objetos", [])
                   if o.get("veces_visto", 99) >= 5]
        lugares = leer_json(ruta + "_info.json", {}).get("lugares", [])
        escena = vm.Escena(xyz, rgb, objetos=objetos, lugares=lugares)
        escena.camino = [tuple(p) for p in leer_json(ruta + "_plano.json", {}).get("camino", [])]
        self.escena, self.base = escena, base

    def atender(self, pedido):
        import cv2
        base = str(pedido.get("base", ""))
        salida = str(pedido.get("salida", ""))
        if not BASE_RE.match(base):
            raise ValueError("nombre de mapa inválido")
        if not salida.startswith("/dev/shm/") and not salida.startswith("/tmp/"):
            raise ValueError("ruta de salida inválida")
        t = time.time()
        self._abrir(base)
        modo = "calor" if pedido.get("modo") == "calor" else "real"
        W = int(numero(pedido.get("W"), 1100, 320, 1920))
        H = int(numero(pedido.get("H"), 760, 240, 1200))
        img, meta = self.vm.render(self.escena, numero(pedido.get("yaw"), 90.0, -720, 720),
                                   numero(pedido.get("pitch"), 90.0, 5, 90), W, H,
                                   zoom=numero(pedido.get("zoom"), 1.0, 0.2, 8.0), modo=modo)
        ok, png = cv2.imencode(".png", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        if not ok:
            raise RuntimeError("no pude codificar la imagen")
        with open(salida + ".tmp", "wb") as f:
            f.write(png.tobytes())
        os.replace(salida + ".tmp", salida)
        return {"ok": True, "ms": round((time.time() - t) * 1000), "gpu": bool(meta.get("gpu")),
                "puntos": len(self.escena.xyz)}


def main():
    dibujante = None
    while True:
        listo, _, _ = select.select([sys.stdin], [], [], INACTIVO_S)
        if not listo:
            return                      # sin pedidos: se cierra y libera la GPU
        linea = sys.stdin.readline()
        if not linea:
            return                      # robot_web.py cerró la tubería
        try:
            pedido = json.loads(linea)
            if not isinstance(pedido, dict):
                raise ValueError("pedido inválido")
            if dibujante is None:
                dibujante = Dibujante()
            responder(dibujante.atender(pedido))
        except Exception as e:  # noqa: BLE001  (cualquier falla vuelve como respuesta)
            responder({"ok": False, "error": str(e) or e.__class__.__name__})


if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.abspath(__file__)))
    sys.path.insert(0, os.getcwd())
    main()
