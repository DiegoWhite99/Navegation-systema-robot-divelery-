"""Explorar solo con la cámara de profundidad (sin LIDAR): la lógica, sin ROS ni red (se prueba en
probar_camara.py; en el robot la usa explorar_camara.py).

La Astra ve ~58° al frente, de 0.6 a 4 m. Por eso, distinto del agente del LIDAR (agente.py):
  * solo avanza por donde está viendo; para escoger camino gira por pasos, se queda quieto y mira;
  * recuerda unos segundos los obstáculos que salen de la vista (Memoria), movidos con las ruedas y la IMU;
  * un sector sin lecturas (pared pegada, vidrio, superficie negra) cuenta como tapado, no como libre;
  * recuerda qué zonas ya vio (Vistas): a menos de 0.6 m la cámara no mide, así que al girar prefiere los
    rumbos cuyo comienzo ya vio de lejos, y si no lo vio sale a velocidad mínima;
  * nunca va en reversa: no ve atrás.
Límite: el piso brillante casi no da lectura, así que NO detecta escaleras hacia abajo ni vidrios limpios.
Ángulos en grados, + = izquierda. Marco del robot: x al frente, y a la izquierda, 0 en el centro."""
import math

import numpy as np

from agente import Orden, _dif

VISTA = 25               # grados a cada lado en que la cámara ve el pasillo del robot
SECTOR = 5               # grados por sector al revisar si hay lecturas
ALCANCE = 4.0            # m


def sin_fondo(ang, nada, z):
    """Quita de `nada` (columnas sin lectura) las que no miden por estar demasiado LEJOS, como el fondo de un pasillo.
    Es lejos si el hueco es angosto (hasta 26°) y a los dos lados se ve algo a más de 2.5 m. Algo pegado a la cámara
    tapa mucho más ancho; lo angosto y quieto ya se vio al acercarse y está en la memoria."""
    nada = nada.copy()
    i = np.flatnonzero(np.diff(np.r_[False, nada, False].astype(int)))
    for a, b in zip(i[::2], i[1::2]):
        lados = z[max(0, a - 4):a], z[b:b + 4]
        if abs(ang[a] - ang[b - 1]) <= 26 and all(len(q) and np.nanmin(np.where(q > 0, q, np.nan)) > 2.5
                                                  if np.any(q > 0) else False for q in lados):
            nada[a:b] = False
    return nada


def percibir(z, k, h_piso=0.29, cam_x=0.17, paso=4):
    """Imagen de profundidad (m) → (puntos Nx2 en el marco del robot, {sector: tapado}).
    Obstáculo: entre 7 cm y 1 m sobre el piso, o claramente por debajo de él (un hueco)."""
    fx, cx, fy, cy = k
    H, W = z.shape
    v, u = np.mgrid[0:H:paso, 0:W:paso]
    z = z[::paso, ::paso]
    y = (v - cy) * z / fy                               # hacia abajo desde la cámara
    ok = (z > 0.3) & (z < ALCANCE)
    alto = ok & (y < h_piso - 0.07) & (y > h_piso - 1.0)
    hueco = ok & (z < 2.5) & (y > h_piso + 0.25)
    m = alto | hueco
    lado, frente = -(u[m] - cx) * z[m] / fx, z[m] + cam_x
    # celdas de 5 cm con varias lecturas: un píxel suelto es ruido
    c = np.round(np.column_stack([frente, lado]) / 0.05).astype(int)
    pts = np.zeros((0, 2))
    if len(c):
        cel, n = np.unique(c, axis=0, return_counts=True)
        pts = cel[n >= 3] * 0.05
    ang = np.degrees(np.arctan2(-(u[0] - cx), fx))
    zona = z[(v[:, 0] < cy + 40)]                       # del horizonte para arriba siempre debería haber algo
    hay = zona > 0
    nada = hay.mean(0) < 0.15
    col = np.where(hay, zona, 0).sum(0) / np.maximum(hay.sum(0), 1)
    lejos = nada & ~sin_fondo(ang, nada, col)
    tapado = {}
    for g in range(-VISTA, VISTA + 1, SECTOR):
        s = np.abs(ang - g) < SECTOR
        tapado[g] = bool(not s.any() or np.where(lejos[s], 0.0, (~hay[:, s]).mean(0)).mean() > 0.85)
    return pts, tapado


class Memoria:
    """Obstáculos de los últimos segundos alrededor del robot, aunque ya no se vean."""
    DURA_S, RADIO = 25.0, 2.0
    CERCA, CERCA_S = 1.1, 120.0       # lo pegado no se puede volver a mirar: no se olvida solo por esperar quieto

    def __init__(self):
        self.p, self.t = np.zeros((0, 2)), np.zeros(0)

    def mover(self, avance, giro):
        if len(self.p) and (avance or giro):
            a = math.radians(-giro)
            c, s = math.cos(a), math.sin(a)
            q = self.p - [avance, 0.0]
            self.p = q @ np.array([[c, s], [-s, c]])

    def ver(self, puntos, t):
        if len(self.p):
            d, a = np.hypot(*self.p.T), np.degrees(np.arctan2(self.p[:, 1], self.p[:, 0]))
            a_la_vista = (np.abs(a) < 24) & (self.p[:, 0] > 0.85)     # ahí manda lo que ve ahora
            dura = np.where(d < self.CERCA, self.CERCA_S, self.DURA_S)
            q = ~a_la_vista & (t - self.t < dura) & (d < self.RADIO)
            self.p, self.t = self.p[q], self.t[q]
        cerca = puntos[np.hypot(*puntos.T) < self.RADIO] if len(puntos) else puntos
        if len(cerca):
            self.p = np.vstack([self.p, cerca])
            self.t = np.concatenate([self.t, np.full(len(cerca), t)])
            _, i = np.unique(np.round(self.p[::-1] / 0.05).astype(int), axis=0, return_index=True)
            i = len(self.p) - 1 - i                                    # de cada celda, la más nueva
            self.p, self.t = self.p[i], self.t[i]


class Vistas:
    """Celdas de 10 cm que la cámara ya vio alrededor del robot (posición de ruedas + IMU)."""
    N, RES = 600, 0.10

    def __init__(self):
        self.m = np.zeros((self.N, self.N), bool)
        self.t = np.full((self.N, self.N), -1e9)      # última vez que se vio libre de verdad
        self.vio = np.zeros((self.N, self.N), np.int32)
        a, r = np.meshgrid(np.radians(np.arange(-26, 27, 2)), np.arange(0.6, 2.6, 0.07))
        self.a, self.fx, self.fy = np.degrees(a), 0.17 + r * np.cos(a), r * np.sin(a)
        self.d = np.hypot(self.fx, self.fy)

    def _celdas(self, x, y, yaw, fx, fy):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        i = ((x + fx * c - fy * s) / self.RES).astype(int) % self.N
        j = ((y + fx * s + fy * c) / self.RES).astype(int) % self.N
        return i, j

    def ver(self, x, y, yaw, puntos, tapado, t=0.0):
        lejos = np.full(self.a.shape[1], 9.0)          # hasta dónde se ve en cada rayo
        if len(puntos):
            ap = np.degrees(np.arctan2(puntos[:, 1], puntos[:, 0] - 0.17))
            dp = np.hypot(*puntos.T)
            k = np.round((ap + 26) / 2).astype(int)
            q = (k >= 0) & (k < len(lejos))
            np.minimum.at(lejos, k[q], dp[q])
        libre = np.array([not tapado.get(int(round(max(-VISTA, min(VISTA, g)) / SECTOR) * SECTOR), True) for g in self.a[0]])
        q = (self.d < lejos) & libre
        self.m[self._celdas(x, y, yaw, self.fx[q], self.fy[q])] = True
        # «libre de verdad» para notar lo que se mueve: lejos del borde de cualquier cosa vista ahora
        borde = np.minimum(np.minimum(lejos, np.r_[lejos[1:], 9.0]), np.r_[9.0, lejos[:-1]])
        borde = np.minimum(np.minimum(borde, np.r_[borde[1:], 9.0]), np.r_[9.0, borde[:-1]])
        q = (self.d < borde - 0.30) & libre
        self.t[self._celdas(x, y, yaw, self.fx[q], self.fy[q])] = t
        if len(puntos):                                # donde hay algo quieto deja de contar como libre
            c = self._celdas(x, y, yaw, puntos[:, 0], puntos[:, 1])
            self.vio[c] += 1
            self.t[c] = np.where(self.vio[c] > 25, -1e9, self.t[c])

    def aparecido(self, x, y, yaw, puntos, t):
        """Puntos que están donde hace poco (0.3–8 s) se vio libre, con sus vecinas: algo que se mueve."""
        p = puntos[(puntos[:, 0] < 2.0) & (np.abs(puntos[:, 1]) < 0.9)] if len(puntos) else puntos
        if len(p) < 3:
            return p[:0]
        i, j = self._celdas(x, y, yaw, p[:, 0], p[:, 1])
        bien = np.ones(len(p), bool)
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                bien &= t - self.t[(i + a) % self.N, (j + b) % self.N] < 8.0
        return p[bien]

    def sin_ver(self, x, y, yaw):
        """Fracción del comienzo del camino (0.25–0.85 m) hacia yaw que nunca vio."""
        fx, fy = np.meshgrid(np.arange(0.25, 0.86, 0.1), np.arange(-0.25, 0.26, 0.1))
        return 1.0 - float(self.m[self._celdas(x, y, yaw, fx.ravel(), fy.ravel())].mean())

    def piso(self, x, y, yaw):
        """El robot cabe donde está: eso cuenta como visto."""
        fx, fy = np.meshgrid(np.arange(-0.25, 0.26, 0.09), np.arange(-0.25, 0.26, 0.09))
        self.m[self._celdas(x, y, yaw, fx.ravel(), fy.ravel())] = True


def giro_de(hist, yaw, t):
    """°/s medidos en los últimos 0.3 s."""
    return _dif(yaw, hist[0][1]) / (t - hist[0][0]) if hist and t - hist[0][0] > 0.08 else 0.0


class AgenteCamara:
    PARAR, SEGUIR, LENTO, ESCOGER = 0.85, 1.10, 1.70, 1.40     # m libres desde la nariz
    SOBRA = 28.0              # grados de más que revisa antes de girar
    QUIETO_S = 0.6            # quieto antes de mirar: imagen firme y RTAB-Map no se pierde
    PULSO_S, PASO_G = 0.9, 35.0
    MARGEN = 0.07

    def __init__(self, cfg):
        self.cfg = cfg
        self.estado, self.t_estado = "BUSCA", 0.0
        self.zonas = Vistas()
        self.n_movil, self.t_movil, self.cruza, self.t_cruce = 0, -1e9, -1e9, -1e9
        self.mem, self.puntos, self.tapado = Memoria(), np.zeros((0, 2)), {}
        self.yaw = None
        self.rumbo = 0.0                 # yaw (absoluto) al que va
        self.x = self.y = 0.0
        self.huella = []                 # por dónde pasó: (x, y, t)
        self.t_mov = -1e9                # última orden de movimiento
        self.vuelta = None               # BUSCA: {"girado", "lado", "mejor"}
        self.pulso = None                # GIRA: {"t", "yaw", "lado"}
        self.fallos = self.trabas = 0
        self.avance, self.t_avance, self.desde_giro = 0.0, 0.0, 0.0
        self.w_por_pct = cfg.giro_w_por_pct        # los muestra la consola, como el otro agente
        self.cortos = 0                  # intentos de giro corto hacia el mismo rumbo
        self.solto, self.giros_t, self.inercia = None, [], 0.35      # s que sigue girando después de soltar
        self.w_medida = None
        self.perdido_t, self.yaw_bien, self.no_volver = None, None, -1e9

    # ---- espacio
    def _todos(self):
        return np.vstack([self.vistos, self.mem.p]) if len(self.mem.p) else self.vistos

    def libre(self, g):
        """m libres desde la nariz hacia g (relativo), en el ancho del robot + margen."""
        s = int(round(max(-VISTA, min(VISTA, g)) / SECTOR) * SECTOR)
        if self.tapado.get(s, True):
            return 0.0
        p = self.puntos
        if not len(p):
            return ALCANCE
        a = math.radians(g)
        largo = p[:, 0] * math.cos(a) + p[:, 1] * math.sin(a)
        lat = -p[:, 0] * math.sin(a) + p[:, 1] * math.cos(a)
        m = (largo > 0) & (np.abs(lat) < self.cfg.ancho / 2 + self.MARGEN)
        return max(0.0, min(ALCANCE, float(largo[m].min()) - self.cfg.largo / 2)) if m.any() else ALCANCE

    def puede_girar(self):
        r = math.hypot(self.cfg.ancho, self.cfg.largo) / 2 + 0.035      # lo que recuerda tiene 2–3 cm de error
        return not len(self.puntos) or float(np.hypot(*self.puntos.T).min()) > r

    def _atras_libre(self):
        """No ve atrás: solo retrocede por donde acaba de pasar y si no recuerda nada ahí."""
        a = math.radians(self.yaw)
        x, y = self.x - 0.40 * math.cos(a), self.y - 0.40 * math.sin(a)
        if not any(self.t - th < 90 and math.hypot(x - hx, y - hy) < 0.20 for hx, hy, th in self.huella):
            return False
        p = self.puntos
        return not len(p) or not ((p[:, 0] < 0) & (p[:, 0] > -0.70) & (np.abs(p[:, 1]) < 0.30)).any()

    def _repetido(self, yaw, t):
        """¿Por ahí ya pasó? (huella de hace más de 8 s a 1.2 m en ese rumbo)"""
        a = math.radians(yaw)
        x, y = self.x + 1.2 * math.cos(a), self.y + 1.2 * math.sin(a)
        return any(t - th > 8 and math.hypot(x - hx, y - hy) < 0.6 for hx, hy, th in self.huella)

    # ---- decisión
    def _cambiar(self, e, t):
        self.estado, self.t_estado = e, t
        if e in ("AVANZA", "ATASCADO"):
            self.vuelta = None                     # la próxima búsqueda empieza de cero
        if e == "AVANZA":
            self.t_avance, self.avance = t, 0.0

    def _orden(self, cmd, vel, texto, t):
        if cmd != "STOP":
            self.t_mov = t
        f = self.libre(0)
        d = {"frente_m": None if f >= ALCANCE else round(f, 2), "girado": None,
             "rumbo": round(_dif(self.rumbo, self.yaw or 0.0), 1),
             "objetivo": None if self.objetivo is None else round(self.objetivo)}
        return Orden(cmd, int(vel), self.estado, texto, d)

    def _girar_a(self, yaw, t):
        self.rumbo, self.pulso, self.solto, self.cortos = yaw, None, None, 0
        self._cambiar("GIRA", t)

    def paso(self, vista, yaw, avance, t, edad=0.0, enlace="ok", objetivo=None, ubicado=True):
        """vista = percibir(...); yaw de la IMU; avance = m desde el paso anterior (ruedas)."""
        c = self.cfg
        self.objetivo = objetivo
        self.t = t
        giro = 0.0 if self.yaw is None else _dif(yaw, self.yaw)
        self.yaw = yaw
        self.x += avance * math.cos(math.radians(yaw))
        self.y += avance * math.sin(math.radians(yaw))
        if not self.huella or math.hypot(self.x - self.huella[-1][0], self.y - self.huella[-1][1]) > 0.25:
            self.huella = (self.huella + [(self.x, self.y, t)])[-800:]
        self.mem.mover(avance, giro)
        self.vistos, self.tapado = vista
        self.mem.ver(self.vistos, t)
        self.puntos = self._todos()
        self.zonas.piso(self.x, self.y, yaw)
        self.movil = np.zeros((0, 2))
        if edad < 0.3:
            if abs(giro) < 2.0:                        # girando, la imagen y el rumbo no van a la par
                self.movil = self.zonas.aparecido(self.x, self.y, yaw, self.vistos, t)
            self.zonas.ver(self.x, self.y, yaw, self.vistos, self.tapado, t)
        if len(self.movil) >= 3:
            self.n_movil, self.t_movil = self.n_movil + 1, t
            if self.n_movil == 2:
                self.t_cruce = t
            if self.n_movil >= 2 and t - self.t_cruce < 5.0:
                self.cruza = t                         # imágenes seguidas: alguien se cruza (si se queda, es un obstáculo)
        elif t - self.t_movil > 1.5:
            self.n_movil = 0
        self.avance += avance
        self.desde_giro += avance
        if enlace == "caido":
            return self._orden("STOP", 0, "El enlace con los motores está caído: quieto", t)
        if edad > c.t_scan_max:
            return self._orden("STOP", 0, "No llega la imagen de profundidad: quieto", t)
        # RTAB-Map perdido: volver a mirar hacia donde se ubicaba; si no se recupera, sigue
        if ubicado:
            self.perdido_t, self.yaw_bien = None, yaw
        elif self.perdido_t is None:
            self.perdido_t = t
        elif 1.5 < t - self.perdido_t < 14 and t > self.no_volver and self.yaw_bien is not None:
            if self.estado != "GIRA" and abs(_dif(self.yaw_bien, yaw)) > 12:
                self._girar_a(self.yaw_bien, t)
            elif self.estado != "GIRA":
                return self._orden("STOP", 0, "El mapa perdió la ubicación: me quedo quieto mientras se recupera", t)
        elif t - self.perdido_t >= 14:
            self.no_volver, self.perdido_t = t + 60, t
        return getattr(self, "_" + self.estado.lower())(t)

    def _avanza(self, t):
        c, d0 = self.cfg, self.libre(0)
        rel = _dif(self.rumbo, self.yaw)
        if t - self.cruza < 1.2:
            self.t_avance = t
            return self._orden("STOP", 0, "Alguien se cruza: le doy paso", t)
        if d0 < self.PARAR:
            self._cambiar("OBSTACULO", t)
            return self._orden("STOP", 0, "Hay algo adelante: me detengo", t)
        if self.avance > 0.03:
            self.avance, self.t_avance, self.trabas = 0.0, t, 0
        elif t - self.t_avance > 2.5:                      # manda avanzar y las ruedas no cuentan
            self.trabas += 1
            self._cambiar("ATASCADO" if self.trabas >= 3 else "BUSCA", t)
            return self._orden("STOP", 0, "Las ruedas no avanzan: busco otro camino", t)
        if self.objetivo is not None and abs(self.objetivo) > 50 and self.desde_giro > 1.2:
            self._cambiar("BUSCA", t)
            return self._orden("STOP", 0, "Lo que falta por explorar queda a un lado: miro hacia allá", t)
        # corrige suave hacia el rumbo más despejado (o hacia el objetivo)
        meta = rel if abs(rel) < 20 else 0.0
        if self.objetivo is not None and abs(self.objetivo) <= 20:
            meta = self.objetivo
        g = max(range(-20, 21, 5), key=lambda g: min(self.libre(g), 2.5) * 20 - abs(g - meta) * 0.8 - abs(g) * 0.2)
        if min(self.libre(meta), 2.5) < min(self.libre(g), 2.5) - 0.3:
            meta = g
        self.rumbo = self.yaw + meta
        lento = d0 < self.LENTO or self.zonas.sin_ver(self.x, self.y, self.yaw) > 0.15
        vel = c.vel_min if lento else c.vel
        if abs(meta) > 7 and self.libre(meta) > self.PARAR:
            return self._orden("LEFT" if meta > 0 else "RIGHT", vel, "Avanzo corrigiendo el rumbo", t)
        return self._orden("FWD", vel, "Avanzo por donde veo libre", t)

    def _obstaculo(self, t):
        if self.libre(0) > self.SEGUIR and t - self.t_estado > 0.5:
            self._cambiar("AVANZA", t)
            return self._orden("STOP", 0, "Se despejó: sigo", t)
        if t - self.t_estado > self.cfg.t_espera:
            self._cambiar("BUSCA", t)
        return self._orden("STOP", 0, "Hay algo adelante: espero a que se quite", t)

    def _busca(self, t):
        if t - max(self.t_mov, self.t_estado) < self.QUIETO_S:
            return self._orden("STOP", 0, "Miro por dónde seguir", t)
        if self.vuelta is None:
            o = self.objetivo
            izq, der = (sum(min(self.libre(s * g), 3) for g in (10, 15, 20, 25)) for s in (1, -1))
            self.vuelta = {"girado": 0.0, "lado": (1 if o > 0 else -1) if o is not None and abs(o) > 15
                           else 1 if izq >= der else -1, "mejor": None, "malos": [], "intento": None}
        w = self.vuelta
        for g in range(-20, 21, 5):
            d = self.libre(g)
            if d < self.ESCOGER:
                continue
            yaw = self.yaw + g
            if any(abs(_dif(yaw, b)) < 9 for b in w["malos"]):
                continue
            nota = min(d, 3.0) * 12 - abs(g) * 0.2 - 45 * self.zonas.sin_ver(self.x, self.y, yaw)
            if self.objetivo is not None:
                nota -= abs(_dif(self.objetivo, g)) * 0.5
            if self._repetido(yaw, t):
                nota -= 40
            if w["mejor"] is None or nota > w["mejor"][0]:
                w["mejor"] = (nota, yaw)
        if w["mejor"] and (w["mejor"][0] > 5 or w["girado"] >= 325):
            yaw = w["mejor"][1]
            if abs(_dif(yaw, self.yaw)) <= 6 and self.libre(0) >= self.SEGUIR + 0.1:
                self.desde_giro, self.rumbo = 0.0, yaw
                self._cambiar("AVANZA", t)
                return self._orden("STOP", 0, "Encontré camino", t)
            w["mejor"] = None
            a = w["intento"]                       # (rumbo, veces): si no logra quedar apuntando, lo descarta
            a = w["intento"] = (yaw, a[1] + 1) if a and abs(_dif(a[0], yaw)) < 12 else (yaw, 1)
            if a[1] <= 4:
                self._girar_a(yaw, t)
                return self._orden("STOP", 0, "Encontré camino: giro hacia él", t)
            w["malos"].append(yaw)
        if w["girado"] >= 325:
            self._cambiar("ATASCADO", t)
            return self._orden("STOP", 0, "Di la vuelta y no encuentro por dónde seguir", t)
        self._girar_a(self.yaw + self.PASO_G * w["lado"], t)
        w["girado"] += self.PASO_G
        return self._orden("STOP", 0, "Giro un poco para mirar", t)

    def _gira(self, t):
        falta = _dif(self.rumbo, self.yaw)
        if self.pulso is None:
            if t - self.t_mov < self.QUIETO_S:      # primero termina de frenar: viene girando por la inercia
                return self._orden("STOP", 0, "Giro por pasos", t)
            if self.solto:                          # cuánto siguió girando después de soltar: aprende a soltar antes
                y0, w0, lado = self.solto
                self.solto = None
                if w0 > 5:
                    self.inercia += 0.5 * (max(0.1, min(0.7, _dif(self.yaw, y0) * lado / w0)) - self.inercia)
            # al despegar da un tirón y se puede pasar: tras cada intento corto acepta un poco más de error y corrige avanzando
            if abs(falta) <= min(20.0, 5.0 + 5.0 * max(0, self.cortos - 1)):
                self.fallos = 0
                self._cambiar("BUSCA", t)           # la búsqueda sigue donde iba
                return self._orden("STOP", 0, "Miro por dónde seguir", t)
            if not self.puede_girar():
                if self._atras_libre():
                    self._cambiar("RETROCEDE", t)
                    return self._orden("STOP", 0, "Tengo algo pegado: retrocedo un poco para poder girar", t)
                self._cambiar("ATASCADO", t)
                return self._orden("STOP", 0, "Tengo algo pegado: no puedo girar sin tocarlo", t)
            self.pulso = {"t": t, "yaw": self.yaw, "lado": 1 if falta > 0 else -1}
            self.giros_t = []
            self.cortos += abs(falta) < 35
        p = self.pulso
        hecho = _dif(self.yaw, p["yaw"]) * p["lado"]
        if hecho < -15:
            self.estado = "GIRO_INVERTIDO"
            return self._orden("STOP", 0, "Mandé girar a un lado y la IMU marca el otro: me detengo. Revisa los motores.", t)
        dur = t - p["t"]
        if dur > 0.3 and hecho > 3:
            self.w_medida = hecho / dur
        w = abs(giro_de(self.giros_t, self.yaw, t))
        frenado = w * self.inercia                  # lo que sigue girando mientras frena
        self.giros_t = [q for q in self.giros_t if t - q[0] < 0.35] + [(t, self.yaw)]
        if (dur > 0.15 and falta * p["lado"] - frenado <= 2) or dur > (self.PULSO_S if hecho > 3 else 1.6):
            self.fallos = self.fallos + 1 if hecho < 3 and dur > 1.2 else 0
            self.pulso, self.solto = None, (self.yaw, w, p["lado"])
            if self.fallos >= 3:
                self.fallos = 0
                self._cambiar("ATASCADO", t)
                return self._orden("STOP", 0, "No logro girar aquí. Ayúdame moviéndome un poco.", t)
            return self._orden("STOP", 0, "Giro por pasos", t)
        return self._orden("ROTL" if p["lado"] > 0 else "ROTR", self.cfg.vel_giro, "Giro para mirar", t)

    def _retrocede(self, t):
        if t - self.t_estado > 2.0 or not self._atras_libre():
            self._cambiar("BUSCA", t)
            return self._orden("STOP", 0, "Miro por dónde seguir", t)
        return self._orden("REV", self.cfg.vel_min, "Retrocedo un poco para poder girar", t)

    def _atascado(self, t):
        if t - self.t_estado > 6.0:
            self.trabas = 0
            self._cambiar("BUSCA", t)
        return self._orden("STOP", 0, "Estoy atascado: no encuentro por dónde seguir. Vuelvo a mirar en un momento.", t)

    def _giro_invertido(self, t):
        return self._orden("STOP", 0, "Giro al revés: quieto", t)
