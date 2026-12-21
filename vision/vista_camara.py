"""Fase 2 · Vista de cámara simulada: lo que vería la Astra Pro desde una pose, dibujado desde la
nube de puntos de un mapa (mapas/3d/<base>_cloud.ply). Profundidad (mm) y color a 160x120 con la
misma cámara que los datos reales (lugares_comun.FX/CX/CY), para que la red vea lo mismo en la
simulación que en el campo.

Proyección de cámara estenopeica (pinhole) con z-buffer en numpy (~300 mil puntos: ~20-40 ms en la
Orin, sin GPU) y relleno de huecos: la nube de RTAB-Map es rala y sin rellenar se vería la pared
de atrás por los agujeros de la de adelante.

Uso de prueba:  .venv/bin/python vista_camara.py <base> x y z yaw cabeceo salida.png
"""
import os
import sys

import cv2
import numpy as np

import lugares_comun as L


class Nube:
    """Nube de un mapa lista para dibujar vistas de cámara."""

    def __init__(self, xyz, rgb):
        self.xyz = np.ascontiguousarray(xyz, np.float32)
        self.bgr = np.ascontiguousarray(rgb[:, ::-1], np.uint8)

    @classmethod
    def de_mapa(cls, base):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        os.environ.setdefault("VISTA_SIN_GPU", "1")     # solo se usa su lector de PLY
        from vista_mapa import cargar_ply
        xyz, rgb = cargar_ply(os.path.join(L.MAPAS_3D, base + "_cloud.ply"))
        return cls(xyz, rgb)

    def vista(self, x, y, z, yaw, cabeceo, rellenar=3):
        """-> (prof uint16 HxW en mm, color uint8 HxWx3 BGR)."""
        R = L.base_camara(yaw, cabeceo)
        c = (self.xyz - np.array([x, y, z], np.float32)) @ R.astype(np.float32)
        d = c[:, 0]
        ok = (d > L.PROF_MIN) & (d < L.PROF_MAX)
        c, d, col = c[ok], d[ok], self.bgr[ok]
        u = np.round(L.CX - L.FX * c[:, 1] / d).astype(np.int32)
        v = np.round(L.CY - L.FX * c[:, 2] / d).astype(np.int32)
        ok = (u >= 0) & (u < L.W) & (v >= 0) & (v < L.H)
        u, v, d, col = u[ok], v[ok], d[ok], col[ok]
        prof = np.full(L.H * L.W, np.inf, np.float32)
        color = np.zeros((L.H * L.W, 3), np.uint8)
        if len(d):
            idx = v * L.W + u
            orden = np.argsort(-d)              # de lejos a cerca: el último escrito (el más cercano) gana
            idx, d, col = idx[orden], d[orden], col[orden]
            prof[idx] = d
            color[idx] = col
        prof = prof.reshape(L.H, L.W)
        color = color.reshape(L.H, L.W, 3)
        for _ in range(rellenar):
            prof, color = _rellenar(prof, color)
        mm = np.where(np.isfinite(prof), np.round(prof * 1000.0), 0).astype(np.uint16)
        color[mm == 0] = 0
        return mm, color


def _rellenar(prof, color):
    """Un hueco (o un punto de la pared de atrás que se coló entre los de adelante) toma el valor
    del vecino más cercano en profundidad si tiene al menos 3 vecinos válidos."""
    k = np.ones((3, 3), np.uint8)
    p = np.where(np.isfinite(prof), prof, 1e6).astype(np.float32)
    minimo = cv2.erode(p, k)
    validos = cv2.filter2D(np.isfinite(prof).astype(np.float32), -1, k.astype(np.float32),
                           borderType=cv2.BORDER_CONSTANT)
    hueco = ~np.isfinite(prof) | (prof > minimo * 1.15 + 0.10)   # vacío o «se ve a través»
    poner = hueco & (validos >= 3) & (minimo < 1e5)
    if not poner.any():
        return prof, color
    # color del vecino que dio el mínimo: el de la menor profundidad en el bloque 3x3
    pad = np.pad(p, 1, constant_values=1e6)
    cpad = np.pad(color, ((1, 1), (1, 1), (0, 0)))
    pilas = np.stack([pad[i:i + L.H, j:j + L.W] for i in range(3) for j in range(3)])
    cpilas = np.stack([cpad[i:i + L.H, j:j + L.W] for i in range(3) for j in range(3)])
    cual = pilas.argmin(axis=0)
    elegido = np.take_along_axis(cpilas, cual[None, :, :, None], axis=0)[0]
    prof = prof.copy()
    color = color.copy()
    prof[poner] = minimo[poner]
    color[poner] = elegido[poner]
    return prof, color


def colorear_prof(mm):
    """Profundidad en mm -> imagen TURBO (gris sin lectura) para mirarla."""
    p = np.clip(mm.astype(np.float32) / (L.PROF_MAX * 1000.0), 0, 1)
    img = cv2.applyColorMap((p * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    img[mm == 0] = (60, 60, 60)
    return img


if __name__ == "__main__":
    if len(sys.argv) != 8:
        print(__doc__)
        sys.exit(2)
    base, salida = sys.argv[1], sys.argv[7]
    x, y, z, yaw, cab = map(float, sys.argv[2:7])
    nube = Nube.de_mapa(base)
    mm, color = nube.vista(x, y, z, yaw, cab)
    cv2.imwrite(salida, np.hstack([color, colorear_prof(mm)]))
    print(f"{salida}: {(mm > 0).mean() * 100:.0f} % con profundidad")
