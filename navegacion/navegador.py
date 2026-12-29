"""Recorrer un mapa guardado: planear por donde se puede, seguir la ruta y rodear lo que aparezca. Sin ROS ni red:
se prueba en probar_navegador.py y en el robot lo usa mision.py.

El piso bueno es lo que la cámara vio libre MÁS por donde el robot ya pasó al hacer el mapa (eso seguro se puede, y
sale más barato: la ruta tiende a repetir el recorrido enseñado). Lo que no se conoce solo se usa si no hay otra y
pegado a lo conocido. Lo que se ve ahora y no está en el mapa entra en una capa que se borra sola.
Moverse, frenar, memoria de la zona ciega y giros por pasos son los de agente_camara.py."""
import math

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from agente import _dif
from agente_camara import VISTA, AgenteCamara

LIBRE, OCUPADO, SIN_VER = 0, 1, 2


class Plano:
    """Grilla del mapa (0 libre, 1 ocupado, 2 sin ver; fila 0 = y mínima) lista para planear a 8 cm."""
    OLVIDA_S = 90.0

    def __init__(self, g, res, origen, camino=(), radio=0.28):
        # el plano guardado se recorta a lo visto, y la cámara no ve donde arrancó: se amplía hasta cubrir el recorrido
        g = np.array(g, np.uint8)
        xs, ys = [c[0] for c in camino] or [origen[0]], [c[1] for c in camino] or [origen[1]]
        izq = max(0, math.ceil((origen[0] - min(xs) + 1.0) / res)) if camino else 0
        aba = max(0, math.ceil((origen[1] - min(ys) + 1.0) / res)) if camino else 0
        der = max(0, math.ceil((max(xs) + 1.0 - origen[0]) / res) - g.shape[1]) if camino else 0
        arr = max(0, math.ceil((max(ys) + 1.0 - origen[1]) / res) - g.shape[0]) if camino else 0
        self.g = np.pad(g, ((aba, arr), (izq, der)), constant_values=SIN_VER)
        self.res, self.ox, self.oy = res, origen[0] - izq * res, origen[1] - aba * res
        self.h, self.w = self.g.shape
        self.radio = radio
        self.pasado = np.zeros_like(self.g)
        p = [self.celda(*c[:2]) for c in camino]
        for a, b in zip(p, p[1:]):
            if math.dist(a, b) * res < 1.2:           # un salto largo es un cierre de RTAB-Map, no un recorrido
                cv2.line(self.pasado, a, b, 1, 1)
        for a in p:
            if 0 <= a[0] < self.w and 0 <= a[1] < self.h:
                self.pasado[a[1], a[0]] = 1
        huella = cv2.dilate(self.pasado, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * int(0.24 / res) + 1,) * 2))
        # por donde el robot pasó no puede haber una pared: es ruido de la nube
        self.g[huella > 0] = LIBRE
        n, et, st, _ = cv2.connectedComponentsWithStats((self.g == OCUPADO).astype(np.uint8), connectivity=8)
        chicos = np.isin(et, [i for i in range(1, n) if st[i, cv2.CC_STAT_AREA] * res * res < 0.004])
        self.g[chicos] = LIBRE
        self.nuevo = np.full(self.g.shape, -1e9)      # cuándo se vio ahí algo que no está en el mapa
        self.desde = np.full(self.g.shape, 1e9)       # desde cuándo está ahí sin moverse
        self.d_mapa = cv2.distanceTransform((self.g != OCUPADO).astype(np.uint8), cv2.DIST_L2, 5) * res
        self.d_pasado = cv2.distanceTransform((self.pasado == 0).astype(np.uint8), cv2.DIST_L2, 5) * res
        self.d_libre = cv2.distanceTransform((self.g != LIBRE).astype(np.uint8), cv2.DIST_L2, 5) * res

    def celda(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def dentro(self, x, y):
        i, j = self.celda(x, y)
        return 0 <= i < self.w and 0 <= j < self.h

    def en_mapa(self, x, y, tol=0.18):
        """¿Ese obstáculo ya estaba en el mapa?"""
        i, j = self.celda(x, y)
        return 0 <= i < self.w and 0 <= j < self.h and self.d_mapa[j, i] <= tol

    def anotar(self, pts, t, cam=None):
        """Obstáculos vistos ahora (Nx2 en el marco del mapa). Con `cam` (x, y de la cámara) marca también lo que queda
        tapado detrás (30 cm): de una caja solo se ve la cara de adelante y no se sabe qué tan honda es."""
        if not len(pts):
            return
        if cam is not None:
            d = pts - cam
            u = d / np.maximum(np.hypot(*d.T)[:, None], 1e-6)
            i, j = ((pts - [self.ox, self.oy]) / self.res).astype(int).T
            q = (i >= 0) & (j >= 0) & (i < self.w) & (j < self.h)
            q[q] = self.d_mapa[j[q], i[q]] > 0.12
            pts = np.vstack([pts[q]] + [pts[q] + u[q] * k for k in (0.06, 0.12, 0.18, 0.24, 0.30)])
        i, j = ((pts - [self.ox, self.oy]) / self.res).astype(int).T
        q = (i >= 0) & (j >= 0) & (i < self.w) & (j < self.h)
        i, j = i[q], j[q]
        n = self.d_mapa[j, i] > 0.12
        i, j = i[n], j[n]
        v = self.nuevo[j, i]
        self.desde[j, i] = np.where(t - v < self.OLVIDA_S, np.minimum(self.desde[j, i], t), t)
        self.nuevo[j, i] = t

    def ver_libre(self, x, y):
        """Puntos (mapa) que la cámara ve libres ahora: lo que se había anotado ahí ya no está."""
        i, j = ((x - self.ox) / self.res).astype(int), ((y - self.oy) / self.res).astype(int)
        q = (i >= 0) & (j >= 0) & (i < self.w) & (j < self.h)
        self.nuevo[j[q], i[q]] = -1e9

    def nuevos_cerca(self, pose, t, radio=0.4, paredes=False):
        """Celdas con un objeto nuevo (o su sombra) cerca del robot, en su marco; con `paredes`, también las del mapa."""
        i, j = self.celda(pose[0], pose[1])
        k = int(radio / self.res)
        j0, i0 = max(0, j - k), max(0, i - k)
        m = t - self.nuevo[j0:j + k + 1, i0:i + k + 1] < self.OLVIDA_S
        if paredes:
            m = m | (self.g[j0:j + k + 1, i0:i + k + 1] == OCUPADO)
        jj, ii = np.nonzero(m)
        x = self.ox + (ii + i0 + .5) * self.res - pose[0]
        y = self.oy + (jj + j0 + .5) * self.res - pose[1]
        a = math.radians(pose[2])
        return np.column_stack([x * math.cos(a) + y * math.sin(a), -x * math.sin(a) + y * math.cos(a)])

    def quieto(self, x, y, antes):
        """¿Ese objeto nuevo ya estaba ahí cuando se planeó la ruta (hora `antes`)?"""
        i, j = self.celda(x, y)
        k = max(1, int(0.12 / self.res))
        z = self.desde[max(0, j - k):j + k + 1, max(0, i - k):i + k + 1]
        return z.size > 0 and float(z.min()) < antes - 1.0

    def limpiar(self, x, y, r=0.30):
        """Donde está el robot no hay nada."""
        i, j = self.celda(x, y)
        cv2.circle(self.nuevo, (i, j), int(r / self.res), -1e9, -1)

    def planear(self, desde, hasta, t, arriesgar=False):
        """Camino [(x, y)…] o None. arriesgar: puede cruzar lo que no se conoce."""
        return self._planear(desde, hasta, t, arriesgar, 0.06) or self._planear(desde, hasta, t, arriesgar, 0.0)

    def _planear(self, desde, hasta, t, arriesgar, fondo):
        f = max(1, int(round(0.08 / self.res)))
        nuevo = t - self.nuevo < self.OLVIDA_S
        if fondo and nuevo.any():
            nuevo = cv2.dilate(nuevo.astype(np.uint8), np.ones((2 * int(fondo / self.res) + 1,) * 2, np.uint8)) > 0
        ocu = (self.g == OCUPADO) | nuevo
        dist = cv2.distanceTransform((~ocu).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        H, W = (self.h // f) * f, (self.w // f) * f
        b = lambda m, fn: fn(m[:H, :W].reshape(H // f, f, W // f, f), axis=(1, 3))
        d, pas, lib = b(dist, np.mean), b(self.d_pasado, np.min), b(self.d_libre, np.min)
        r = self.res * f
        cabe = (d >= self.radio) | ((pas < 0.10) & (d >= self.radio - 0.06))
        costo = 1.0 + 3.0 * np.clip((self.radio + 0.30 - d) / 0.30, 0, 1)
        costo = costo * np.where(pas < 0.25, 0.75, 1.0)
        raro = lib > 0.05
        costo = np.where(raro, costo * 5.0, costo)
        ok = cabe & (~raro | (lib < (3.0 if arriesgar else 0.35)))
        h, w = ok.shape
        ys, xs = np.nonzero(ok)
        if not len(xs):
            return None
        cx, cy = self.ox + (xs + .5) * r, self.oy + (ys + .5) * r

        def cerca(p, tope):
            k = np.hypot(cx - p[0], cy - p[1])
            return int(k.argmin()) if k.min() < tope else None
        a, z = cerca(desde, 0.7), cerca(hasta, 0.6)
        if a is None or z is None:
            return None
        idx = np.full((h, w), -1)
        idx[ys, xs] = np.arange(len(xs))
        F, C, V = [], [], []
        for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
            y2, x2 = ys + dy, xs + dx
            q = (y2 < h) & (x2 >= 0) & (x2 < w)
            k = idx[y2[q], x2[q]]
            m = k >= 0
            i = np.nonzero(q)[0][m]
            j = k[m]
            F.append(i); C.append(j)
            V.append(math.hypot(dy, dx) * r * (costo[ys[i], xs[i]] + costo[ys[j], xs[j]]) / 2)
        G = csr_matrix((np.concatenate(V), (np.concatenate(F), np.concatenate(C))), (len(xs), len(xs)))
        dd, prev = dijkstra(G, directed=False, indices=a, return_predecessors=True)
        if not np.isfinite(dd[z]):
            return None
        cam = [z]
        while cam[-1] != a:
            cam.append(int(prev[cam[-1]]))
        p = np.column_stack([cx[cam[::-1]], cy[cam[::-1]]])
        if len(p) > 5:                                # sin los dientes de la grilla
            k = np.ones(5) / 5
            s = p.copy()
            for e in (0, 1):
                s[2:-2, e] = np.convolve(p[:, e], k, "valid")
            p = s
        return [(float(x), float(y)) for x, y in p]


class Navegador(AgenteCamara):
    """Lleva el robot por un camino del Plano. paso_nav() con la pose en el mapa → Orden."""
    ADELANTE, LLEGA, CERCA = 0.75, 0.30, 0.90

    def __init__(self, cfg, plano):
        super().__init__(cfg)
        self.plano = plano
        self.meta = self.pose = None
        self.camino, self.i = [], 0
        self.estado = "PLANEA"
        self.intentos = 0
        self.llego = self.rendido = None
        self.vel_tope = None
        self.t_plan = -1e9
        self.giros, self.n_paso = [], 0

    def ir(self, meta, t):
        self.meta, self.llego, self.rendido, self.intentos = meta, None, None, 0
        self._cambiar("PLANEA", t)

    def paso_nav(self, vista, yaw, avance, pose, t, edad=0.0, enlace="ok"):
        """pose = (x, y, yaw en grados) del centro del robot en el mapa."""
        self.pose = pose
        self.t = t
        self.n_paso += 1
        o = self.paso(vista, yaw, avance, t, edad=edad, enlace=enlace)
        if self.vel_tope and o.cmd in ("FWD", "LEFT", "RIGHT"):
            o.vel = min(o.vel, self.vel_tope)
        return o

    # ---- utilidades
    def _al_mapa(self, p):
        a = math.radians(self.pose[2])
        c, s = math.cos(a), math.sin(a)
        return np.column_stack([self.pose[0] + p[:, 0] * c - p[:, 1] * s, self.pose[1] + p[:, 0] * s + p[:, 1] * c])

    def _anotar(self):
        a = math.radians(self.pose[2])
        cam = np.array([self.pose[0] + .17 * math.cos(a), self.pose[1] + .17 * math.sin(a)])
        # primero borra lo que ahora ve libre (hasta 15 cm antes de lo que tapa cada rayo)
        rumbos = np.arange(-26, 27, 2)
        lejos = np.full(len(rumbos), 2.6)
        v = self.vistos
        if len(v):
            k = np.round((np.degrees(np.arctan2(v[:, 1], v[:, 0] - .17)) + 26) / 2).astype(int)
            q = (k >= 0) & (k < len(lejos))
            np.minimum.at(lejos, k[q], np.hypot(v[q, 0] - .17, v[q, 1]))
        for m, g in enumerate(rumbos):
            if self.tapado.get(int(round(max(-VISTA, min(VISTA, g)) / 5) * 5), True):
                lejos[m] = 0.0
        vecino = np.minimum(np.minimum(lejos, np.r_[lejos[1:], 9]), np.r_[9, lejos[:-1]])
        r, b = np.meshgrid(np.arange(0.62, 2.6, self.plano.res * 0.9), np.radians(rumbos), indexing="ij")
        q = r < vecino[None, :] - 0.15
        r, b = r[q], b[q]
        self.plano.ver_libre(cam[0] + r * np.cos(a + b), cam[1] + r * np.sin(a + b))
        if len(v):
            v = v[np.hypot(*v.T) < 3.0]
        if len(v):
            self.plano.anotar(self._al_mapa(v), self.t, cam)
        m = self.mem.p
        if len(m):
            self.plano.anotar(self._al_mapa(m), self.t)
        self.plano.limpiar(self.pose[0], self.pose[1], 0.27)

    def dist_meta(self):
        return math.dist(self.pose[:2], self.meta) if self.meta and self.pose else math.inf

    def queda(self):
        c = self.camino[self.i:]
        return self.dist_meta() if len(c) < 2 else math.dist(self.pose[:2], c[0]) + sum(math.dist(a, b) for a, b in zip(c, c[1:]))

    def _mira(self):
        """Rumbo relativo al punto del camino ~0.75 m adelante."""
        c = self.camino
        ventana = c[self.i:self.i + 25]
        if ventana:
            self.i += min(range(len(ventana)), key=lambda k: math.dist(ventana[k], self.pose[:2]))
        j = self.i
        cerca = float(np.hypot(*self.puntos.T).min()) if len(self.puntos) else 9.0
        adelante = self.ADELANTE if cerca > 0.8 else 0.45        # junto a algo no corta la curva
        while j < len(c) - 1 and math.dist(c[j], self.pose[:2]) < adelante:
            j += 1
        x, y = c[j]
        return _dif(math.degrees(math.atan2(y - self.pose[1], x - self.pose[0])), self.pose[2])

    def _freno(self, g):
        """m libres hacia g y m que pide para seguir: lo que ya está en el mapa deja acercarse más; lo nuevo, no."""
        d = self.libre(g)
        if d >= self.LENTO:
            return d, 0.0
        a = math.radians(g)
        p = self.puntos
        lat = np.abs(-p[:, 0] * math.sin(a) + p[:, 1] * math.cos(a)) if len(p) else np.zeros(0)
        lar = p[:, 0] * math.cos(a) + p[:, 1] * math.sin(a) if len(p) else np.zeros(0)
        m = (lar > 0) & (lat < self.cfg.ancho / 2 + self.MARGEN) & (lar < d + self.cfg.largo / 2 + 0.15)
        if not m.any():
            return d, self.PARAR                       # sin lecturas: como si fuera algo pegado
        q = self._al_mapa(p[m])
        conocido = all(self.plano.en_mapa(x, y) or self.plano.quieto(x, y, self.t_plan) for x, y in q[:40])
        return d, 0.40 if conocido else self.PARAR

    # ---- estados
    def _planea(self, t):
        if t - self.t_mov < self.QUIETO_S:
            return self._orden("STOP", 0, "Calculo la ruta", t)
        self._anotar()
        if self.dist_meta() < self.LLEGA:
            return self._fin(True, t)
        cam = self.plano.planear(self.pose[:2], self.meta, t) or self.plano.planear(self.pose[:2], self.meta, t, True)
        self.t_plan = t
        if not cam:
            self.intentos += 1
            if self.dist_meta() < self.CERCA:
                return self._fin(True, t)
            if self.intentos >= 4:
                return self._fin(False, t, "No encuentro un camino hasta allá")
            self._cambiar("ESPERA", t)
            return self._orden("STOP", 0, "El camino está tapado: espero a que se libere", t)
        self.camino, self.i = cam + [tuple(self.meta)], 0
        self._cambiar("AVANZA", t)
        return self._orden("STOP", 0, "Ruta lista", t)

    def _espera(self, t):
        if t - self.t_estado > 8.0:
            self._cambiar("PLANEA", t)
        return self._orden("STOP", 0, "El camino está tapado: espero a que se libere", t)

    def _fin(self, bien, t, texto=None):
        self.llego, self.rendido = bien, None if bien else texto
        self._cambiar("QUIETO", t)
        return self._orden("STOP", 0, "Llegué" if bien else texto, t)

    def _quieto(self, t):
        return self._orden("STOP", 0, "Quieto", t)

    def _avanza(self, t):
        c = self.cfg
        if self.dist_meta() < self.LLEGA:
            return self._fin(True, t)
        if self.n_paso % 5 == 0:
            self._anotar()
        rel = self._mira()
        if t - self.cruza < 1.2:
            self.t_avance = t
            return self._orden("STOP", 0, "Alguien se cruza: le doy paso", t)
        if self.avance > 0.03:
            self.avance, self.t_avance, self.trabas = 0.0, t, 0
        elif t - self.t_avance > 2.5:
            self.trabas += 1
            if self.trabas >= 4:
                return self._fin(False, t, "Las ruedas no avanzan: estoy trabado")
            self._cambiar("PLANEA", t)
            return self._orden("STOP", 0, "Las ruedas no avanzan: lo intento otra vez", t)
        if abs(rel) > 28:
            return self._apuntar(rel, t)
        # el rumbo más parecido al de la ruta por el que cabe
        cerca = float(np.hypot(*self.puntos.T).min()) if len(self.puntos) else 9.0
        mejor, girar = None, None
        pared = self._alrededor()
        recto = self._derecho(pared)
        for g in range(-25, 26, 5):
            d, pide = self._freno(g)
            if d >= pide and not self._roza(pared, g):
                nota = abs(_dif(g, rel)) - 6.0 * min(d, 1.5)
                if mejor is None or nota < mejor[0]:
                    mejor = (nota, g, d)
                if abs(g) >= 10 and (girar is None or nota < girar[0]):
                    girar = (nota, g)
        d0, pide0 = self._freno(0)
        if mejor is None or abs(_dif(mejor[1], rel)) > 20:
            if self.dist_meta() < self.CERCA and self.dist_meta() < d0 + 0.6:
                return self._fin(True, t)
            self._cambiar("OBSTACULO", t)
            return self._orden("STOP", 0, "Hay algo en la ruta: me detengo", t)
        g, d = mejor[1], mejor[2]
        # de frente no cabe, o está junto a algo: primero gira en el sitio y luego avanza derecho
        if d0 < pide0 or (cerca < 0.60 and abs(g) >= 15) or (g and not recto):
            # un giro de 5° no lo afina y se quedaría pidiéndolo siempre: gira a uno de 10° o más por el que quepa
            return self._apuntar(g if abs(g) >= 10 or not girar else girar[1], t)
        lento = min(d, d0) < self.LENTO or abs(rel) > 15 or cerca < 0.5 or self.queda() < 0.8 \
            or self.zonas.sin_ver(self.x, self.y, self.yaw) > 0.3
        vel = c.vel_min if lento else c.vel
        if abs(g) >= 10 and self._curva(pared, g):
            return self._orden("LEFT" if g > 0 else "RIGHT", vel, "Sigo la ruta", t)
        return self._orden("FWD", vel, "Sigo la ruta", t)

    MARGEN_M = 0.05           # m por lado: al corregir la ubicación, lo anotado se corre hasta 4–5 cm

    def _cabe(self, p, poses):
        """¿El robot pasa por esas poses (x, y, grados; relativas a la de ahora) sin acercarse a menos de MARGEN_M de los puntos p?
        A lo que ya está más cerca que eso no se le puede acercar más. Lo que cae muy adentro del robot es error de ubicación."""
        if not len(p):
            return True
        L, A = self.cfg.largo / 2, self.cfg.ancho / 2
        c0 = np.maximum(np.abs(p[:, 0]) - L, np.abs(p[:, 1]) - A)
        p, c0 = p[c0 > -0.04], c0[c0 > -0.04]
        tope = np.minimum(self.MARGEN_M, c0 - 0.008)
        q = np.asarray(poses, float)
        x, y, co, se = p[:, 0] - q[:, :1], p[:, 1] - q[:, 1:2], np.cos(np.radians(q[:, 2:])), np.sin(np.radians(q[:, 2:]))
        return not ((np.maximum(np.abs(x * co + y * se) - L, np.abs(y * co - x * se) - A)) < tope).any()

    def _alrededor(self):
        """Lo que recuerda, lo nuevo anotado en el mapa y las paredes del mapa, a menos de 0.8 m."""
        p = np.vstack([self.puntos.reshape(-1, 2), self.plano.nuevos_cerca(self.pose, self.t, 0.8, True)])
        p = p[np.hypot(*p.T) < 0.75]
        return p[np.unique(np.round(p / 0.02).astype(int), axis=0, return_index=True)[1]] if len(p) else p      # uno cada 2 cm

    def puede_girar(self, g=None):
        """Girar en el sitio g grados, contando lo que se puede pasar por el tirón del arranque."""
        g = _dif(self.rumbo, self.yaw) if g is None else g
        return self._cabe(self._alrededor(), [(0, 0, math.copysign(k, g)) for k in np.arange(4, abs(g) + self.SOBRA, 4)])

    def _derecho(self, p, largo=0.30, g=0.0):
        """Avanzar derecho hacia g (desviándose hasta 4° a cada lado, como de verdad)."""
        a = math.radians(g)
        return self._cabe(p, [(d * math.cos(a), d * math.sin(a), g + e * d / largo) for d in np.arange(0.06, largo + .01, 0.08) for e in (-4, 4)])

    def _curva(self, p, g):
        """LEFT/RIGHT: la rueda de adentro queda casi quieta y el robot gira alrededor de ella; luego sigue derecho."""
        s, h = math.copysign(0.20, g), []
        for k in np.arange(3, abs(g) + 12, 3):
            a = math.radians(math.copysign(k, g))
            h.append((s * math.sin(a), s * (1 - math.cos(a)), math.degrees(a)))
        x, y, q = h[-1]
        a = math.radians(q)
        return self._cabe(p, h + [(x + d * math.cos(a), y + d * math.sin(a), q) for d in (0.08, 0.16, 0.24)])

    def _roza(self, p, g):
        """¿Seguir hacia g roza algo que está en el mapa o anotado, aunque la cámara ya no lo vea?"""
        return not self._derecho(p, g=g)

    def _apuntar(self, g, t):
        """Girar en el sitio hacia g; si no cabe girando, primero retrocede."""
        if not self.puede_girar(g):                   # con algo al lado no cabe girando: si adelante está libre, avanza un poco primero
            d, pide = self._freno(0)
            if d > pide + 0.15 and self._derecho(self._alrededor(), 0.15):
                return self._orden("FWD", self.cfg.vel_min, "Avanzo un poco para poder girar", t)
        self.giros = [x for x in self.giros if t - x < 20] + [t]
        if len(self.giros) > 6 or not self.puede_girar(g):      # girando y girando sin avanzar: salir de ahí
            self.giros = []
            if self._atras_libre():
                self._cambiar("RETROCEDE", t)
                return self._orden("STOP", 0, "Retrocedo un poco para acomodarme", t)
            if not self.puede_girar(g):
                self._cambiar("ATASCADO", t)
                return self._orden("STOP", 0, "Tengo algo pegado: no puedo girar sin tocarlo", t)
        self._girar_a(self.yaw + g, t)
        return self._orden("STOP", 0, "Giro hacia la ruta", t)

    def _obstaculo(self, t):
        self._anotar()
        d, pide = self._freno(0)
        if d > pide + 0.25 and t - self.t_estado > 0.6:
            self._cambiar("AVANZA", t)
            return self._orden("STOP", 0, "Se despejó: sigo", t)
        if t - self.t_estado > 2.5:                   # no se quitó: es un objeto, lo rodea
            self.intentos += 1
            if self.intentos > 25:
                return self._fin(False, t, "No logro pasar: el camino está tapado")
            if d < 0.60 and self._atras_libre():
                self._cambiar("RETROCEDE", t)
                return self._orden("STOP", 0, "Retrocedo un poco para rodearlo", t)
            self._cambiar("PLANEA", t)
        return self._orden("STOP", 0, "Hay algo en la ruta: espero a que se quite", t)

    def _retrocede(self, t):
        if t - self.t_estado > 1.6 or not self._atras_libre():
            self._cambiar("PLANEA", t)
            return self._orden("STOP", 0, "Calculo la ruta", t)
        return self._orden("REV", self.cfg.vel_min, "Retrocedo un poco para rodearlo", t)

    def _busca(self, t):                              # al terminar un giro sigue la ruta
        self._cambiar("AVANZA", t)
        return self._orden("STOP", 0, "Sigo la ruta", t)

    def _atascado(self, t):
        self.intentos += 1
        if self.intentos > 12:
            return self._fin(False, t, "No logro girar ni avanzar: ayúdame moviéndome un poco")
        if t - self.t_estado > 4.0:
            self._cambiar("PLANEA", t)
        else:
            self.intentos -= 1
        return self._orden("STOP", 0, "No logro moverme aquí: vuelvo a intentar", t)
