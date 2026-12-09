#!/usr/bin/env python3
"""Mundo 2D para simular el robot: paredes en una grilla, LIDAR por rayos y ruedas.

Lo usan el simulador del LIDAR (sim_lidar.py, nodo ROS 2) y las pruebas del agente
(probar_agente.py, sin ROS). Solo necesita numpy y, para leer mapas guardados, cv2.

Convenciones (las de ROS): x adelante, y a la izquierda, ángulos en radianes en sentido
antihorario, ángulo 0 = adelante del robot. La grilla `ocupado` tiene la fila 0 abajo (y mínima).
"""
import math
import os

import numpy as np

# Cómo se mueve el robot con cada orden del firmware (robot_motores.ino, CTRL <dir> <vel>):
# fracción de la velocidad de cada rueda (izquierda, derecha). LEFT/RIGHT NO giran en el sitio:
# las dos ruedas avanzan y una va a un tercio (arco de radio igual a la distancia entre ruedas).
# ROTL/ROTR (giro en el sitio, una rueda atrás y otra adelante) son del firmware v2.
RUEDAS = {
    "STOP": (0.0, 0.0),
    "FWD": (1.0, 1.0),
    "REV": (-1.0, -1.0),
    "LEFT": (1 / 3, 1.0),
    "RIGHT": (1.0, 1 / 3),
    "ROTL": (-1.0, 1.0),
    "ROTR": (1.0, -1.0),
}


class Mundo:
    """Paredes (grilla booleana) + obstáculos redondos que pueden moverse (personas, patas)."""

    def __init__(self, ocupado, res, ox=0.0, oy=0.0):
        self.ocupado = np.ascontiguousarray(ocupado, dtype=bool)
        self.res = float(res)
        self.ox, self.oy = float(ox), float(oy)
        self.alto, self.ancho = self.ocupado.shape
        self.circulos = []   # dicts: x, y, r, vx, vy, desde, hasta (segundos de simulación)

    # ------------------------------------------------------------------ construcción
    @classmethod
    def vacio(cls, ancho_m, alto_m, res=0.05, borde=True):
        h, w = int(round(alto_m / res)), int(round(ancho_m / res))
        g = np.zeros((h, w), bool)
        if borde:
            g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = True
        return cls(g, res)

    def pared(self, x0, y0, x1, y1, grosor=0.10):
        """Rectángulo ocupado entre dos esquinas (en metros); grosor mínimo si es una línea."""
        if abs(x1 - x0) < grosor:
            x0, x1 = (x0 + x1) / 2 - grosor / 2, (x0 + x1) / 2 + grosor / 2
        if abs(y1 - y0) < grosor:
            y0, y1 = (y0 + y1) / 2 - grosor / 2, (y0 + y1) / 2 + grosor / 2
        c0, f0 = self.celda(min(x0, x1), min(y0, y1))
        c1, f1 = self.celda(max(x0, x1), max(y0, y1))
        self.ocupado[max(f0, 0):min(f1 + 1, self.alto), max(c0, 0):min(c1 + 1, self.ancho)] = True
        return self

    def poste(self, x, y, r):
        """Obstáculo redondo fijo dibujado en la grilla (pata de mesa, columna, caneca)."""
        f, c = np.mgrid[0:self.alto, 0:self.ancho]
        cx, cy = self.ox + (c + 0.5) * self.res, self.oy + (f + 0.5) * self.res
        self.ocupado |= (cx - x) ** 2 + (cy - y) ** 2 <= r * r
        return self

    def persona(self, x, y, r=0.22, vx=0.0, vy=0.0, desde=0.0, hasta=1e9):
        """Obstáculo redondo que aparece en `desde` y se va en `hasta` (puede caminar)."""
        self.circulos.append(dict(x=x, y=y, r=r, vx=vx, vy=vy, desde=desde, hasta=hasta))
        return self

    @classmethod
    def desde_yaml(cls, ruta_yaml):
        """Mapa guardado por map_saver (.yaml + .pgm): lo ocupado se vuelve pared."""
        import cv2
        datos = {}
        with open(ruta_yaml, encoding="utf-8") as f:
            for linea in f:
                if ":" in linea:
                    k, v = linea.split(":", 1)
                    datos[k.strip()] = v.strip()
        imagen = datos["image"]
        if not os.path.isabs(imagen):
            imagen = os.path.join(os.path.dirname(ruta_yaml), imagen)
        g = cv2.imread(imagen, cv2.IMREAD_GRAYSCALE)
        if g is None:
            raise FileNotFoundError(imagen)
        p = g.astype(np.float32) / 255.0
        if datos.get("negate", "0").strip() not in ("1", "true"):
            p = 1.0 - p
        ocupado = (p > float(datos.get("occupied_thresh", 0.65)))[::-1]
        origen = [float(v) for v in datos["origin"].strip("[] ").split(",")[:2]]
        return cls(ocupado, float(datos["resolution"]), origen[0], origen[1])

    @classmethod
    def casa(cls):
        """Casa de prueba de 10 x 8 m: sala, pasillo de 1.2 m, dos cuartos con puertas de 0.8 m,
        muebles, patas de mesa y un paso angosto de 0.40 m (el robot de 0.50 m no cabe)."""
        m = cls.vacio(10.0, 8.0)
        m.pared(0, 4.0, 3.2, 4.0).pared(4.0, 4.0, 10, 4.0)           # sala | cuartos (puerta 3.2–4.0)
        m.pared(5.0, 5.0, 5.0, 8.0)                                     # cuarto 1 | cuarto 2 (puerta 4.0–5.0)
        m.pared(0, 5.2, 1.0, 5.2).pared(1.8, 5.2, 5.0, 5.2)           # pasillo arriba (puerta 1.0–1.8)
        m.pared(6.5, 4.0, 6.5, 5.6)                                     # tabique en el cuarto 2
        m.pared(1.0, 0.8, 2.6, 1.6)                                     # sofá
        m.pared(7.4, 0.0, 7.4, 1.6).pared(7.8, 0.0, 7.8, 1.6)          # hueco de 0.40 m (no cabe)
        m.pared(8.6, 2.4, 10, 2.4)                                      # mesón
        for x, y in ((4.6, 1.8), (5.6, 1.8), (4.6, 2.6), (5.6, 2.6)):  # mesa de 1 x 0.8 m (4 patas)
            m.poste(x, y, 0.04)
        m.poste(3.0, 3.0, 0.15)                                         # caneca
        m.pared(6.2, 6.6, 7.4, 7.9)                                     # cama (cuarto 2)
        m.pared(0.1, 6.8, 1.2, 7.9)                                     # armario (cuarto 1)
        return m

    @classmethod
    def pasillo(cls, largo=12.0, ancho=1.2):
        """Pasillo recto y largo: lo peor para la odometría del LIDAR (todo se ve igual)."""
        m = cls.vacio(largo, ancho + 0.2)
        for x in np.arange(1.5, largo - 1.0, 2.5):   # marcos de puerta cada 2.5 m (lo que se ve)
            m.pared(x, 0.05, x + 0.08, 0.15)
            m.pared(x, ancho + 0.05, x + 0.08, ancho + 0.15)
        return m

    # ------------------------------------------------------------------ consultas
    def celda(self, x, y):
        return int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))

    def _circulos_en(self, t):
        return [(c["x"] + c["vx"] * (t - c["desde"]), c["y"] + c["vy"] * (t - c["desde"]), c["r"])
                for c in self.circulos if c["desde"] <= t < c["hasta"]]

    def rayos(self, x, y, th, angulos, rmax=12.0, t=0.0, paso=None):
        """Distancia a lo primero que toca cada rayo (inf si nada antes de rmax)."""
        paso = paso or self.res / 2
        a = th + np.asarray(angulos, dtype=np.float64)
        d = np.arange(paso, rmax + paso, paso)
        px = x + np.cos(a)[:, None] * d[None, :]
        py = y + np.sin(a)[:, None] * d[None, :]
        c = np.floor((px - self.ox) / self.res).astype(np.int64)
        f = np.floor((py - self.oy) / self.res).astype(np.int64)
        fuera = (c < 0) | (c >= self.ancho) | (f < 0) | (f >= self.alto)
        golpe = fuera.copy()
        dentro = ~fuera
        golpe[dentro] = self.ocupado[f[dentro], c[dentro]]
        hay = golpe.any(axis=1)
        primero = golpe.argmax(axis=1)
        r = np.where(hay, d[primero] - paso / 2, np.inf)
        for cx, cy, cr in self._circulos_en(t):     # intersección exacta rayo-círculo
            dx, dy = np.cos(a), np.sin(a)
            ex, ey = x - cx, y - cy
            b = ex * dx + ey * dy
            disc = b * b - (ex * ex + ey * ey - cr * cr)
            ok = disc >= 0
            s = np.where(ok, -b - np.sqrt(np.where(ok, disc, 0)), np.inf)
            s = np.where(s > 0, s, np.inf)
            r = np.minimum(r, s)
        return np.where(r <= rmax, r, np.inf)

    def choca(self, x, y, th, largo, ancho, t=0.0, x_lidar=0.0):
        """¿La huella rectangular del robot toca algo? (x, y, th) es la pose del LIDAR."""
        cx, cy = x - x_lidar * math.cos(th), y - x_lidar * math.sin(th)    # centro del robot
        us = np.arange(-largo / 2, largo / 2 + 1e-9, self.res / 2)
        vs = np.arange(-ancho / 2, ancho / 2 + 1e-9, self.res / 2)
        U, V = np.meshgrid(us, vs)
        px = cx + U * math.cos(th) - V * math.sin(th)
        py = cy + U * math.sin(th) + V * math.cos(th)
        c = np.floor((px - self.ox) / self.res).astype(int)
        f = np.floor((py - self.oy) / self.res).astype(int)
        if (c < 0).any() or (c >= self.ancho).any() or (f < 0).any() or (f >= self.alto).any():
            return True
        if self.ocupado[f, c].any():
            return True
        for ox, oy, r in self._circulos_en(t):
            if ((px - ox) ** 2 + (py - oy) ** 2 <= r * r).any():
                return True
        return False

    def libre_en(self, x, y):
        c, f = self.celda(x, y)
        return 0 <= c < self.ancho and 0 <= f < self.alto and not self.ocupado[f, c]


class Robot:
    """Ruedas diferenciales que obedecen las órdenes del firmware (CTRL <dir> <vel%>)."""

    def __init__(self, x, y, th, entre_ruedas=0.40, mps_por_pct=0.008):
        self.x, self.y, self.th = float(x), float(y), float(th)
        self.B = entre_ruedas
        self.k = mps_por_pct          # m/s de cada rueda por cada % de velocidad (a medir)
        self.orden, self.vel = "STOP", 0
        self.recorrido = 0.0

    def mandar(self, orden, vel):
        self.orden = orden if orden in RUEDAS else "STOP"
        self.vel = max(0, min(100, int(vel)))

    def velocidades(self):
        fi, fd = RUEDAS[self.orden]
        s = self.vel * self.k
        vi, vd = fi * s, fd * s
        return (vi + vd) / 2, (vd - vi) / self.B

    def avanzar(self, dt):
        v, w = self.velocidades()
        if abs(w) < 1e-9:
            self.x += v * dt * math.cos(self.th)
            self.y += v * dt * math.sin(self.th)
        else:   # arco exacto
            th2 = self.th + w * dt
            self.x += v / w * (math.sin(th2) - math.sin(self.th))
            self.y -= v / w * (math.cos(th2) - math.cos(self.th))
            self.th = th2
        self.th = math.atan2(math.sin(self.th), math.cos(self.th))
        self.recorrido += abs(v) * dt
