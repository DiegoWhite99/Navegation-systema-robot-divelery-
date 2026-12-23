"""Plano limpio para la consola: de la grilla de ocupación, piso y paredes con bordes suaves, sin puntos
sueltos y recortado a lo conocido (lo desconocido queda transparente). Solo es para mirar: no cambia el
mapa ni lo que usa el robot para moverse."""
import cv2
import numpy as np

RES_IMG = 0.02            # m por píxel (si el mapa es muy grande, menos detalle)
MAX_LADO = 1800
MARGEN = 0.4              # m alrededor
PISO, PARED = (74, 58, 50), (255, 240, 236)      # BGR
MIN_PARED = 3             # celdas: menos es ruido de la cámara
MIN_PISO_M2 = 0.15


def _sin_manchas(m, minimo):
    n, etiq, stats, _ = cv2.connectedComponentsWithStats(m, connectivity=8)
    vale = stats[:, cv2.CC_STAT_AREA] >= minimo
    vale[0] = False
    return vale[etiq].astype(np.uint8)


def dibujar(grid, camino=()):
    """(png RGBA en bytes, {res, w, h, origen}) o (None, None) si aún no hay nada que mostrar."""
    g, res, x0, y0 = grid
    pared = _sin_manchas((g >= 60).astype(np.uint8), MIN_PARED)
    piso = ((g >= 0) & (g < 40)).astype(np.uint8)
    piso = cv2.morphologyEx(piso, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    piso = _sin_manchas(piso, max(1, int(MIN_PISO_M2 / res / res)))
    ys, xs = np.nonzero(pared | piso)
    if len(xs) < 5:
        return None, None
    H, W = g.shape
    cx = [int((p[0] - x0) / res) for p in camino] or [int(xs.min())]
    cy = [int((p[1] - y0) / res) for p in camino] or [int(ys.min())]
    m = int(np.ceil(MARGEN / res))
    a0, a1 = min(int(xs.min()), *cx, W) - m, max(int(xs.max()), *cx) + m + 1
    b0, b1 = min(int(ys.min()), *cy, H) - m, max(int(ys.max()), *cy) + m + 1

    def recorte(c):
        s = np.zeros((b1 - b0, a1 - a0), np.float32)
        i0, i1, j0, j1 = max(b0, 0), min(b1, H), max(a0, 0), min(a1, W)
        s[i0 - b0:i1 - b0, j0 - a0:j1 - a0] = c[i0:i1, j0:j1]
        return s

    k = min(max(1.0, res / RES_IMG), MAX_LADO / max(a1 - a0, b1 - b0))
    w, h = max(1, round((a1 - a0) * k)), max(1, round((b1 - b0) * k))

    def suave(c, sigma, corte):       # borde curvo y con antialias, en vez de cuadritos
        c = cv2.resize(cv2.GaussianBlur(recorte(c), (0, 0), sigma), (w, h), interpolation=cv2.INTER_LINEAR)
        return np.clip((c - corte) * 5 + 0.5, 0, 1)

    muro = suave(pared, 0.6, 0.30)
    suelo = suave(piso | pared, 0.9, 0.5)
    alfa = np.maximum(muro, suelo)
    img = np.array(PISO, np.float32) * (1 - muro[..., None]) + np.array(PARED, np.float32) * muro[..., None]
    salida = np.flipud(np.dstack([img, alfa * 255]).astype(np.uint8))      # y hacia arriba
    ok, png = cv2.imencode(".png", salida, [cv2.IMWRITE_PNG_COMPRESSION, 3])
    if not ok:
        return None, None
    return png.tobytes(), {"res": (a1 - a0) * res / w, "w": w, "h": h,
                           "origen": [round(x0 + a0 * res, 4), round(y0 + b0 * res, 4)]}
