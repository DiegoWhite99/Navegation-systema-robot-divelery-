#!/usr/bin/env python3
"""Exploración por fronteras: a dónde ir para ver lo que falta del mapa. Sin ROS (numpy, OpenCV
y scipy), para usarlo igual en el robot (agente_ros.py, con el /map de slam_toolbox) y en el
simulador (probar_agente.py).

Frontera = celda libre junto a una desconocida: el borde de lo ya visto. Cada vez que se le pasa
el mapa y la pose del robot:
  1. Junta las celdas de frontera en grupos y descarta los muy chicos (ruido).
  2. Busca el camino más barato (Dijkstra) por lo libre, lejos de lo ocupado al menos el radio del
     robot (así no planea por donde no cabe). Pasar cerca de lo ocupado cuesta más: el camino va
     por el medio de pasillos y puertas y llega a las puertas de frente, como el robot cabe mejor.
  3. La meta de cada grupo es una celda alcanzable a menos de `alcance` de él, la que mejor
     junta poco camino y cercanía al centro del grupo: una frontera que se ve de lado por una
     puerta tiene el centro al otro lado, y así el robot cruza la puerta en vez de quedarse
     mirándola de lado desde la orilla.
     Escoge la frontera más barata: distancia del camino menos un premio por su tamaño, y se
     queda con la que ya iba si sigue valiendo (para no cambiar de idea a cada rato).
  4. Si no se acerca a una frontera en un rato, o llega y la frontera no se borra (vidrio,
     espejo, algo que el LIDAR no ve), la veta y escoge otra. Si solo quedan vetadas, les da
     una segunda oportunidad (una vez): pudo ser una persona en la puerta.
  5. Cierre decide cuándo terminó: sin fronteras, o con solo fronteras que no alcanza (tras pasos
     más angostos que el robot o vetadas) durante ~30 s.
El agente no sigue el camino al pie de la letra: recibe el rumbo hacia un punto del camino
~1 m adelante (objetivo_relativo) y lo usa para escoger hacia dónde girar; frenar y esquivar
siguen siendo suyos.
"""
import math

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

LIBRE_MAX = 25        # ocupación de slam_toolbox (0-100): hasta esto es libre (como map_saver)
OCUPADO_MIN = 65      # desde esto, ocupado; -1 = desconocido


def reducir(grid, factor):
    """Grilla `factor` veces más gruesa: ocupada si alguna celda fina lo está, libre si al menos
    la mitad son libres; si no, desconocida."""
    if factor <= 1:
        return grid
    H, W = grid.shape
    h, w = H // factor, W // factor
    g = grid[:h * factor, :w * factor].reshape(h, factor, w, factor)
    ocupada = (g >= OCUPADO_MIN).any(axis=(1, 3))
    libres = ((g >= 0) & (g <= LIBRE_MAX)).sum(axis=(1, 3))
    out = np.full((h, w), -1, np.int8)
    out[libres * 2 >= factor * factor] = 0
    out[ocupada] = 100
    return out


def _pares(mask, df, dc):
    """Índices (planos) de las celdas vecinas (df, dc) que están las dos en `mask`."""
    h, w = mask.shape
    c0, c1 = max(0, -dc), w - max(0, dc)
    a = mask[0:h - df, c0:c1]
    b = mask[df:h, c0 + dc:c1 + dc]
    ff, cc = np.nonzero(a & b)
    return ff * w + cc + c0, (ff + df) * w + cc + c0 + dc


def _dif(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


class Planificador:
    def __init__(self, radio=0.31, res_plan=0.10, tam_min=0.30, alcance=0.45, peso_tam=0.5, peso_centro=4.0,
                 t_sin_avance=30.0, t_en_meta=8.0, comodo=0.70, castigo=3.0):
        self.radio = radio            # m: el centro del robot no pasa más cerca que esto de lo ocupado
        self.res_plan = res_plan      # m por celda para planear (el mapa de 5 cm se junta de a 2)
        self.tam_min = tam_min        # m: fronteras más chicas no cuentan
        self.alcance = alcance        # m: llegar a esta distancia de la frontera basta para verla
        self.peso_tam = peso_tam      # m de camino que vale 1 m de frontera (hasta 3 m)
        self.peso_centro = peso_centro  # costo de camino (con castigo) que vale acercarse 1 m al centro
        self.t_sin_avance = t_sin_avance   # s sin acercarse a la meta -> vetarla
        self.t_en_meta = t_en_meta    # s en la meta sin que la frontera se borre -> vetarla
        self.comodo = comodo          # m de lo ocupado desde donde pasar ya no cuesta de más
        self.castigo = castigo        # pegado al radio, cada metro cuesta 1 + castigo
        self.vetadas = []             # (x, y) de metas que no sirvieron
        self.segunda = False          # ya se les dio la segunda oportunidad a las vetadas
        self.meta = None              # (x, y) de la meta actual
        self.mejor_dist = math.inf    # lo más barato que ha estado llegar a la meta
        self.t_mejor = 0.0
        self.t_llego = None

    def _vetada(self, x, y):
        return any(math.hypot(x - vx, y - vy) < 0.6 for vx, vy in self.vetadas)

    def _vetar(self, motivo):
        if self.meta is not None:
            self.vetadas.append(self.meta)
        self.meta, self.mejor_dist, self.t_llego = None, math.inf, None
        return motivo

    def planificar(self, grid, res, origen, pose, t):
        """grid: int8 (filas = y) como OccupancyGrid; res en m; origen = (x, y) de la celda (0, 0);
        pose = (x, y, yaw) del robot en el mismo marco; t en s. Devuelve un dict con
        estado ("ok" | "sin_fronteras" | "inalcanzable" | "fuera"), meta, camino [(x, y)…] y
        dist_m (largo del camino), fronteras (cuántas cuentan) y vetadas."""
        f = max(1, int(round(self.res_plan / res)))
        g = reducir(np.asarray(grid, np.int8), f)
        r = res * f
        h, w = g.shape
        libre = (g >= 0) & (g <= LIBRE_MAX)
        ocupado = g >= OCUPADO_MIN
        desconocido = g < 0
        dist = cv2.distanceTransform((~ocupado).astype(np.uint8), cv2.DIST_L2, 5) * r
        transitable = libre & (dist >= self.radio)

        # Fronteras: celdas libres con un vecino desconocido.
        borde = np.zeros_like(desconocido)
        borde[1:, :] |= desconocido[:-1, :]
        borde[:-1, :] |= desconocido[1:, :]
        borde[:, 1:] |= desconocido[:, :-1]
        borde[:, :-1] |= desconocido[:, 1:]
        n, etiquetas, stats, centros = cv2.connectedComponentsWithStats((libre & borde).astype(np.uint8),
                                                                        connectivity=8)
        grupos = [k for k in range(1, n) if stats[k, cv2.CC_STAT_AREA] * r >= self.tam_min]
        base = dict(fronteras=len(grupos), vetadas=len(self.vetadas), meta=None, camino=[], dist_m=None)
        if not grupos:
            self.meta = None
            return dict(base, estado="sin_fronteras")

        # Desde dónde parte: la celda transitable más cercana al robot (a menos de 0.6 m).
        cx, cy = (pose[0] - origen[0]) / r, (pose[1] - origen[1]) / r
        ys, xs = np.nonzero(transitable)
        if len(xs) == 0:
            return dict(base, estado="fuera")
        d2 = (xs + 0.5 - cx) ** 2 + (ys + 0.5 - cy) ** 2
        i = int(np.argmin(d2))
        if d2[i] * r * r > 0.6 ** 2:
            return dict(base, estado="fuera")
        inicio = ys[i] * w + xs[i]

        # Dijkstra por lo transitable (8 vecinos); cerca de lo ocupado cada paso cuesta más.
        extra = 1.0 + self.castigo * np.clip((self.comodo - dist) / max(self.comodo - self.radio, 1e-3), 0.0, 1.0)
        extra = extra.ravel()
        src, dst, peso = [], [], []
        for df, dc, p in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2))):
            a, b = _pares(transitable, df, dc)
            src.append(a)
            dst.append(b)
            peso.append(p * r * 0.5 * (extra[a] + extra[b]))
        grafo = csr_matrix((np.concatenate(peso), (np.concatenate(src), np.concatenate(dst))), shape=(h * w, h * w))
        dist_c, previo = dijkstra(grafo, directed=False, indices=inicio, return_predecessors=True)
        dist_c = dist_c.reshape(h, w)

        # Costo de cada frontera: lo que cuesta llegar a una celda desde donde se ve.
        k_alc = max(1, int(round(self.alcance / r)))
        nucleo = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k_alc + 1, 2 * k_alc + 1))
        alcanzable = transitable & np.isfinite(dist_c)
        for ronda in range(2):
            candidatos, saltadas = [], 0
            for k in grupos:
                x0, y0, ww, hh = (stats[k, cv2.CC_STAT_LEFT], stats[k, cv2.CC_STAT_TOP],
                                  stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT])
                fa, fb = max(0, y0 - k_alc), min(h, y0 + hh + k_alc)     # solo la ventana del grupo
                ca, cb = max(0, x0 - k_alc), min(w, x0 + ww + k_alc)
                cerca = cv2.dilate((etiquetas[fa:fb, ca:cb] == k).astype(np.uint8), nucleo).astype(bool)
                cerca &= alcanzable[fa:fb, ca:cb]
                if not cerca.any():
                    continue
                # Poco camino y cerca del centro del grupo (en metros los dos).
                ff, cc = np.mgrid[fa:fb, ca:cb]
                d_centro = np.hypot(cc - centros[k][0], ff - centros[k][1]) * r
                dd = np.where(cerca, dist_c[fa:fb, ca:cb] + self.peso_centro * d_centro, np.inf)
                j = int(np.argmin(dd))
                fy, fx = divmod(j, cb - ca)
                fy, fx = fy + fa, fx + ca
                mx, my = origen[0] + (fx + 0.5) * r, origen[1] + (fy + 0.5) * r
                if self._vetada(mx, my):
                    saltadas += 1
                    continue
                tam = stats[k, cv2.CC_STAT_AREA] * r
                costo = float(dist_c[fy, fx]) - self.peso_tam * min(tam, 3.0)
                if self.meta is not None and math.hypot(mx - self.meta[0], my - self.meta[1]) < 0.6:
                    costo -= 1.5                                    # la que ya iba: no cambiar por poco
                candidatos.append((costo, mx, my, fy * w + fx, float(dist_c[fy, fx])))
            if candidatos or not saltadas or self.segunda:
                break
            self.segunda = True             # solo quedan vetadas: otra oportunidad, una vez
            self.vetadas = []
        if not candidatos:
            self.meta = None
            return dict(base, estado="inalcanzable", vetadas=len(self.vetadas))
        _, mx, my, nodo, costo_meta = min(candidatos)

        # Seguimiento de la meta: si no se acerca o si llegó y la frontera no se borra, la veta.
        cerca_meta = math.hypot(mx - pose[0], my - pose[1]) < 0.40
        if self.meta is None or math.hypot(mx - self.meta[0], my - self.meta[1]) >= 0.6:
            self.meta, self.mejor_dist, self.t_mejor, self.t_llego = (mx, my), costo_meta, t, None
        else:
            self.meta = (mx, my)
            if costo_meta < self.mejor_dist - 0.3:
                self.mejor_dist, self.t_mejor = costo_meta, t
            if cerca_meta:
                self.t_llego = self.t_llego if self.t_llego is not None else t
            else:
                self.t_llego = None
        if t - self.t_mejor > self.t_sin_avance:
            return dict(base, estado="inalcanzable", motivo=self._vetar("no logro acercarme"))
        if self.t_llego is not None and t - self.t_llego > self.t_en_meta:
            return dict(base, estado="inalcanzable", motivo=self._vetar("llegué y no se ve más"))

        camino = []
        while nodo >= 0 and nodo != inicio and len(camino) < 10000:
            fy, fx = divmod(int(nodo), w)
            camino.append((origen[0] + (fx + 0.5) * r, origen[1] + (fy + 0.5) * r))
            nodo = previo[nodo]
        camino.append((origen[0] + (xs[i] + 0.5) * r, origen[1] + (ys[i] + 0.5) * r))
        camino.reverse()
        largo = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(camino, camino[1:]))
        return dict(base, estado="ok", meta=(mx, my), camino=camino, dist_m=round(largo, 2),
                    vetadas=len(self.vetadas))



class Cierre:
    """Cuándo dar la exploración por terminada, contando los planes seguidos que dicen que no queda
    adónde ir: sin fronteras (`planes_sin` planes) o con solo fronteras que no se alcanzan
    (`planes_nada` planes: con un plan cada 2 s, ~30 s, porque al andar se puede abrir un paso).
    Nunca antes de `min_s` explorando ni con menos de `min_m2` de piso mapeado. Los planes que
    vetan una meta y los "fuera" (el robot quedó donde el plano no tiene paso) no cuentan ni
    reinician la cuenta."""

    def __init__(self, planes_sin=3, planes_nada=15, min_s=30.0, min_m2=4.0):
        self.planes_sin, self.planes_nada = planes_sin, planes_nada
        self.min_s, self.min_m2 = min_s, min_m2
        self.sin = self.nada = 0

    def ver(self, plan, t_explorando, area_m2):
        """Cuenta un plan nuevo; area_m2 = piso libre del mapa, como lo cuenta mapa_web.py (celdas de 0
        a 34). Devuelve el texto de cierre si ya terminó, o None."""
        e = plan["estado"]
        if e == "sin_fronteras":
            self.sin, self.nada = self.sin + 1, self.nada + 1
        elif e == "inalcanzable" and not plan.get("motivo"):
            self.sin, self.nada = 0, self.nada + 1
        elif e == "ok":
            self.sin = self.nada = 0
        if t_explorando < self.min_s or area_m2 < self.min_m2:
            return None
        m2 = f"llevo {area_m2:.0f} metros cuadrados mapeados"
        if self.sin >= self.planes_sin:
            return f"Terminé de explorar: {m2} y no quedan zonas sin ver."
        if self.nada >= self.planes_nada:
            v = plan.get("vetadas") or 0
            donde = f" o en {v} lugar{'es' if v != 1 else ''} adonde no pude llegar" if v else ""
            return (f"Terminé de explorar lo que alcanzo: {m2}; lo que falta queda tras pasos más "
                    f"angostos que el robot{donde}.")
        return None


def objetivo_relativo(camino, x, y, yaw, adelante=1.0, llegada=0.35):
    """Grados (+ = izquierda) desde el frente del robot hasta un punto del camino ~`adelante` m
    más allá del punto más cercano; None si no hay camino o ya llegó."""
    if not camino:
        return None
    P = np.asarray(camino, np.float64)
    if math.hypot(P[-1, 0] - x, P[-1, 1] - y) < llegada:
        return None
    i = int(np.argmin(np.hypot(P[:, 0] - x, P[:, 1] - y)))
    acum, j = 0.0, i
    while j < len(P) - 1 and acum < adelante:
        acum += math.hypot(P[j + 1, 0] - P[j, 0], P[j + 1, 1] - P[j, 1])
        j += 1
    px, py = P[j]
    if math.hypot(px - x, py - y) < 0.05:
        return None
    return _dif(math.degrees(math.atan2(py - y, px - x)), math.degrees(yaw))
