#!/usr/bin/env python3
"""Agente que mueve el robot con el LIDAR: si hay un objeto adelante se detiene y busca por dónde
seguir; si no, sigue adelante. Es solo la lógica (sin ROS ni red), para poder probarla en el
simulador (probar_agente.py) y usarla igual en el robot (agente_ros.py).

Cada ~0.1 s se le pasa el último escaneo y devuelve una Orden: lo que hay que mandar a los
motores (las mismas órdenes del firmware: FWD, REV, LEFT, RIGHT, ROTL, ROTR, STOP y la
velocidad en %), el estado y una frase para la pantalla.

Cómo decide (medidas en metros, robot de ANCHO x LARGO):
  * «Pasillo» de un rumbo = franja del ancho del robot + MARGEN a cada lado en esa dirección.
    Lo libre de un rumbo = distancia desde la nariz del robot al primer punto dentro de esa franja
    (igual que el mapa de calor: si un paso es más angosto que el robot, ese rumbo está ocupado).
    Dos márgenes: lo que entra en el pasillo justo (MARGEN_DURO) lo detiene; lo que solo está en
    la franja de MARGEN lo hace ir despacio (así puede pasar junto a una pared o un mueble).
  * AVANZA: adelante mientras lo libre al frente > D_PARAR, más despacio desde D_LENTO.
  * OBSTÁCULO: algo entró al pasillo de adelante -> STOP y espera T_ESPERA (si es una persona,
    se quita y sigue).
  * BUSCA: prueba rumbos cada 10° y elige el libre más cercano a seguir derecho (y con más espacio);
    si con MARGEN no hay ninguno, prueba con MARGEN_DURO.
  * GIRA: en el sitio (ROTL/ROTR, firmware v2) hasta el rumbo escogido, midiendo con el LIDAR
    cuánto lleva girado (cada escaneo nuevo se compara con el anterior: al girar en el sitio el
    perfil de distancias solo se corre). Antes de cada orden de giro revisa que la huella no toque
    nada en los grados que el robot alcanza a girar hasta que obedece la orden siguiente (edad del
    escaneo + ciclo + RETARDO, con la velocidad de giro medida); con poco espacio gira más despacio.
    Si no se puede, RETROCEDE un poco o gira en arco (LEFT/RIGHT avanzan mientras giran).
  * ATASCADO: ningún rumbo libre -> se queda quieto, avisa y vuelve a mirar cada pocos segundos.
  * GIRO_INVERTIDO: mandó girar a un lado y el LIDAR lo vio girar al otro (ROTL/ROTR cambiados en
    el firmware o los motores) -> STOP para siempre: no es seguro seguir.
  * Sin LIDAR (escaneo viejo) o enlace caído -> STOP.
  * Objetivo (opcional): rumbo hacia la zona sin explorar que escogió fronteras.py. Avanzando, si
    queda a más de DESVIO_MAX y hay por dónde, gira hacia él; en BUSCA prefiere los rumbos que más
    se le acercan. Frenar ante objetos y esquivar no cambian: el objetivo solo escoge hacia dónde.
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Config:
    ancho: float = 0.50          # m (igual que ANCHO_ROBOT del mapa de calor)
    largo: float = 0.55          # m
    entre_ruedas: float = 0.40   # m entre las ruedas (para predecir el giro en arco)
    x_lidar: float = 0.0         # m: el LIDAR adelante (+) o atrás (-) del centro del robot
    lidar_giro: float = 0.0      # grados: hacia dónde queda el 0° del LIDAR respecto al frente
    margen: float = 0.08         # m libres a cada lado del pasillo: más cerca, va despacio
    margen_duro: float = 0.04    # m: algo a menos de esto del costado (adelante) lo detiene
    d_parar: float = 0.35        # m desde la nariz: más cerca que esto, se detiene
    d_lento: float = 1.00        # m: desde aquí va bajando la velocidad
    d_libre: float = 0.80        # m libres que pide un rumbo para escogerlo
    d_atras: float = 0.25        # m libres atrás para retroceder
    vel: int = 25                # % de velocidad al avanzar
    vel_min: int = 15            # % cerca de obstáculos y al retroceder
    vel_giro: int = 25           # % al girar
    giro_sitio: bool = True      # el firmware sabe girar en el sitio (ROTL/ROTR, v2)
    t_espera: float = 1.5        # s quieto ante un obstáculo antes de buscar otro camino
    t_retro: float = 0.8         # s de cada retroceso corto (maniobra en arco)
    t_retro_max: float = 20.0    # s máximos retrocediendo para salir de un lugar donde no puede girar
    t_giro_max: float = 15.0     # s girando sin encontrar salida -> atascado
    t_reintento: float = 3.0     # s entre intentos cuando está atascado
    max_retrocesos: int = 3      # seguidos sin avanzar (en arco se usan más: cada vuelta gira algo)
    t_scan_max: float = 0.6      # s: un escaneo más viejo que esto = sin LIDAR -> STOP
    paso_rumbo: float = 10.0     # grados entre rumbos candidatos
    preferir_espacio: float = 8.0  # grados que vale 1 m más de espacio al escoger rumbo
    desvio_max: float = 35.0     # grados: si el objetivo queda más desviado que esto, gira hacia él
    t_entre_giros: float = 3.0   # s avanzando antes de volver a girar hacia el objetivo
    evitar_grados: float = 30.0  # tras salir de reversa de un lugar cerrado, no escoge rumbos más
                                 # derechos que esto (volvería a entrar); GIRA llega al rumbo medido
    ciclo: float = 0.10          # s entre decisiones
    retardo: float = 0.20        # s desde que decide hasta que los motores obedecen (red + firmware)
    giro_w_por_pct: float = 3.0  # °/s que gira en el sitio por cada % (hasta medirlo con el LIDAR)


@dataclass
class Orden:
    cmd: str                     # FWD REV LEFT RIGHT ROTL ROTR STOP
    vel: int
    estado: str
    texto: str
    datos: dict = field(default_factory=dict)


def _dif(a, b):
    """a - b en grados, entre -180 y 180."""
    return (a - b + 180.0) % 360.0 - 180.0


class Agente:
    def __init__(self, cfg=None):
        self.cfg = cfg or Config()
        self.estado = "AVANZA"
        self.t_estado = 0.0
        self.rumbo = 0.0            # rumbo escogido en BUSCA (grados, + = izquierda)
        self.sentido = 0            # último sentido de giro (+1 izq, -1 der)
        self.retrocesos = 0
        self.evitar_frente = False  # tras retroceder de un lugar cerrado: no volver a entrar
        self.margen_giro = None     # margen con el que BUSCA escogió el rumbo (None = el normal)
        self.puntos = np.zeros((0, 2))
        self.ultimo = None
        self.edad = 0.0             # s: edad del escaneo de este paso
        # Giro medido con el LIDAR
        self.perfil, self.t_perfil = None, None   # perfil del último escaneo y cuándo se midió
        self.girado = 0.0           # grados girados en este GIRA (+ = izquierda)
        self.vel_rot = self.cfg.vel_giro   # % de giro en este GIRA
        self.t_pausa = 0.0          # GIRA: quieto hasta aquí (bajando la velocidad de giro)
        self.rot = None             # (cmd, vel, desde): la orden de giro en el sitio vigente
        self.w_por_pct = self.cfg.giro_w_por_pct  # °/s por % al girar en el sitio (se va midiendo)
        self.w_medida = None        # última velocidad de giro medida (°/s)
        self.objetivo = None        # grados hacia la zona por explorar (None = sin objetivo)
        self.giro_objetivo = False  # el GIRA actual es para apuntar al objetivo

    # ---------------------------------------------------------------- geometría
    def _puntos(self, angulos, rangos):
        c = self.cfg
        a = np.asarray(angulos, dtype=np.float64) + math.radians(c.lidar_giro)
        r = np.asarray(rangos, dtype=np.float64)
        ok = np.isfinite(r) & (r > 0.05)
        x = r[ok] * np.cos(a[ok]) + c.x_lidar
        y = r[ok] * np.sin(a[ok])
        propio = (np.abs(x) <= c.largo / 2 + 0.02) & (np.abs(y) <= c.ancho / 2 + 0.02)
        return np.column_stack([x[~propio], y[~propio]])

    def libre(self, rumbo_grados, ancho_extra=None):
        """m libres desde la nariz en ese rumbo, en un pasillo del ancho del robot + margen.
        Lo que cae en el ancho del robot cuenta siempre. Lo que cae en el margen cuenta si la
        superficie de ahí está en el margen: una recta ajustada a los puntos del mismo lado a ±6 cm
        a lo largo (el ruido del LIDAR, 1-2 cm, se promedia). Así una pared a pocos cm del costado
        no lo frena, y una esquina o una pata que de verdad se meten en el margen sí. Un punto con
        menos de 3 vecinos cuenta siempre."""
        c = self.cfg
        if len(self.puntos) == 0:
            return math.inf
        t = math.radians(rumbo_grados)
        u = self.puntos[:, 0] * math.cos(t) + self.puntos[:, 1] * math.sin(t)
        v = -self.puntos[:, 0] * math.sin(t) + self.puntos[:, 1] * math.cos(t)
        medio = c.ancho / 2 + (c.margen if ancho_extra is None else ancho_extra)
        av = np.abs(v)
        delante = u > 0
        cuenta = delante & (av <= c.ancho / 2)
        franja = delante & (av > c.ancho / 2) & (av <= medio)
        if franja.any():
            cerca = delante & (av > c.ancho / 2) & (av <= medio + 0.03)
            uc, vc, ac = u[cerca], v[cerca], av[cerca]
            uf, vf = u[franja], v[franja]
            vec = (np.abs(uf[:, None] - uc[None, :]) <= 0.06) & ((vf[:, None] > 0) == (vc[None, :] > 0))
            n = vec.sum(axis=1)
            du = np.where(vec, uc[None, :] - uf[:, None], 0.0)
            dv = np.where(vec, ac[None, :], 0.0)
            su, sv, suu, suv = du.sum(axis=1), dv.sum(axis=1), (du * du).sum(axis=1), (du * dv).sum(axis=1)
            det = n * suu - su * su
            with np.errstate(divide="ignore", invalid="ignore"):
                aqui = np.where(det > 1e-9, (suu * sv - su * suv) / det, sv / np.maximum(n, 1))
            confirmado = (n < 3) | (aqui <= medio)                 # la superficie de ahí cae en el margen
            cuenta[np.flatnonzero(franja)[confirmado]] = True
        if not cuenta.any():
            return math.inf
        return float(max(u[cuenta].min() - c.largo / 2, 0.0))

    def radio_giro(self):
        return math.hypot(self.cfg.largo / 2, self.cfg.ancho / 2) + 0.03

    def giro_seguro(self):
        """¿Nada dentro del círculo que barren las esquinas al girar en el sitio? (cualquier giro)"""
        if len(self.puntos) == 0:
            return True
        return int((np.hypot(self.puntos[:, 0], self.puntos[:, 1]) <= self.radio_giro()).sum()) < 2

    def giro_libre(self, sentido, hasta, inflar=0.03):
        """Grados que puede girar en el sitio hacia ese lado (+1 izq, -1 der) sin que ningún punto
        entre en la huella (agrandada `inflar` m); se prueba de 5 en 5 grados hasta `hasta`."""
        c = self.cfg
        if len(self.puntos) == 0:
            return hasta
        px, py = self.puntos[:, 0], self.puntos[:, 1]
        cerca = np.hypot(px, py) <= self.radio_giro() + inflar
        if int(cerca.sum()) < 2:
            return hasta
        px, py = px[cerca], py[cerca]
        a = 0.0
        while a < hasta:
            a2 = min(a + 5.0, hasta)
            t = math.radians(a2) * sentido
            u = px * math.cos(t) + py * math.sin(t)
            v = -px * math.sin(t) + py * math.cos(t)
            if int(((np.abs(u) <= c.largo / 2 + inflar) & (np.abs(v) <= c.ancho / 2 + inflar)).sum()) >= 2:
                return a
            a = a2
        return hasta

    def mira_giro(self, vel):
        """Grados que tienen que estar libres para girar en el sitio a `vel` %: lo que alcanza a
        girar el robot desde que se midió el escaneo hasta que obedece la orden siguiente."""
        c = self.cfg
        w = self.w_por_pct * max(vel, 1)                       # °/s
        return float(min(max(w * (self.edad + c.ciclo + c.retardo) + 2.0, 10.0), 90.0))

    def arco_libre(self, sentido, vel, inflar=0.03):
        """¿Puede girar en arco (LEFT/RIGHT: avanza con la rueda de adentro a 1/3) lo que alcanza a
        moverse hasta que obedece la orden siguiente sin que la huella toque nada? Velocidad de las
        ruedas sacada de la de giro en el sitio (medida o supuesta)."""
        c = self.cfg
        if len(self.puntos) == 0:
            return True
        horizonte = self.edad + c.ciclo + c.retardo
        v_ext = math.radians(self.w_por_pct * vel) * c.entre_ruedas / 2   # m/s de la rueda de afuera
        v = v_ext * 2.0 / 3.0                                           # avance del centro
        w = sentido * (v_ext * 2.0 / 3.0) / c.entre_ruedas              # rad/s del arco
        px, py = self.puntos[:, 0], self.puntos[:, 1]
        cerca = np.hypot(px, py) <= self.radio_giro() + v * horizonte + inflar + 0.05
        if int(cerca.sum()) < 2:
            return True
        px, py = px[cerca], py[cerca]
        for k in range(1, 6):
            s = horizonte * k / 5
            th = w * s
            x, y = ((v / w * math.sin(th), v / w * (1 - math.cos(th))) if abs(w) > 1e-9 else (v * s, 0.0))
            dx, dy = px - x, py - y
            u = dx * math.cos(th) + dy * math.sin(th)
            vv = -dx * math.sin(th) + dy * math.cos(th)
            if int(((np.abs(u) <= c.largo / 2 + inflar) & (np.abs(vv) <= c.ancho / 2 + inflar)).sum()) >= 2:
                return False
        return True

    # ---------------------------------------------------------------- giro medido con el LIDAR
    SECTORES = 180              # perfil de 2° por sector

    def _perfil(self):
        """Distancia al punto más cercano en cada sector de 2° alrededor del centro del robot (nan =
        sin datos). Al girar en el sitio el mundo no cambia: el perfil solo se corre."""
        n = self.SECTORES
        perfil = np.full(n, np.inf)
        p = self.puntos
        if len(p):
            k = np.floor((np.arctan2(p[:, 1], p[:, 0]) + math.pi) * n / (2 * math.pi)).astype(int) % n
            np.minimum.at(perfil, k, np.hypot(p[:, 0], p[:, 1]))
        perfil[~np.isfinite(perfil)] = np.nan
        return perfil

    @staticmethod
    def _giro_entre(antes, ahora, max_grados=45.0):
        """Grados (+ = izquierda) que giró el robot entre dos perfiles: el corrimiento con el que
        mejor coinciden. None si no se puede saber (pocos datos o ninguna coincidencia clara).
        En el simulador, con ruido: error medio 0.14°, máximo 0.5°."""
        n = len(antes)
        paso = 360.0 / n
        kmax = int(max_grados / paso)
        s = np.arange(-kmax, kmax + 1)
        idx = (np.arange(n)[None, :] - s[:, None]) % n        # girar θ a la izquierda: ahora[k - θ] = antes[k]
        b = ahora[idx]
        ok = np.isfinite(b) & np.isfinite(antes)[None, :]
        cuantos = ok.sum(axis=1)
        dif = np.where(ok, np.minimum(np.abs(np.nan_to_num(b) - np.nan_to_num(antes)[None, :]), 0.3), 0.0)
        costo = np.where(cuantos >= 30, dif.sum(axis=1) / np.maximum(cuantos, 1), np.inf)
        i = int(np.argmin(costo))
        c0 = costo[i]
        if not np.isfinite(c0) or c0 > 0.10 or i in (0, len(s) - 1):
            return None
        lejos = costo[np.abs(s - s[i]) > 5]
        lejos = lejos[np.isfinite(lejos)]
        if len(lejos) and np.median(lejos) - c0 < 0.04:
            return None                                         # todo se parece: no hay giro claro
        a, c = costo[i - 1], costo[i + 1]
        fino = 0.0
        if np.isfinite(a) and np.isfinite(c) and a + c - 2 * c0 > 1e-9:
            fino = min(max(0.5 * (a - c) / (a + c - 2 * c0), -0.5), 0.5)
        return float((s[i] + fino) * paso)

    def _medir_giro(self, t_medida):
        """Con cada escaneo nuevo, mientras está en GIRA: suma lo que giró desde el anterior y, si
        giraba con la misma orden todo ese rato, mide la velocidad de giro (°/s por %)."""
        c = self.cfg
        if self.t_perfil is not None and abs(t_medida - self.t_perfil) <= 0.02:
            return                                              # es el mismo escaneo de antes
        perfil = self._perfil()
        if self.perfil is not None and self.estado == "GIRA":
            dt = t_medida - self.t_perfil
            g = self._giro_entre(self.perfil, perfil) if 0.0 < dt < 1.0 else None
            rot = self.rot
            if g is None:            # sin medida: lo que debió girar con la orden de ese rato
                g = ((1 if rot[0] == "ROTL" else -1) * self.w_por_pct * rot[1] * min(max(dt, 0.0), 1.0)
                     if rot else 0.0)
            elif rot and rot[2] <= self.t_perfil - c.retardo - 0.1 and dt > 0.05:
                self.w_medida = abs(g) / dt
                por_pct = self.w_medida / rot[1]
                if 0.5 < por_pct < 10.0:   # sube enseguida, baja de a poco (lo seguro es suponer rápido)
                    self.w_por_pct = max(por_pct, 0.8 * self.w_por_pct + 0.2 * por_pct)
            self.girado += g
        self.perfil, self.t_perfil = perfil, t_medida

    def mejor_rumbo(self, margen=None):
        """El rumbo libre más cercano a seguir derecho; entre parecidos, el de más espacio."""
        c = self.cfg
        mejor, puntaje_mejor = None, math.inf
        n = int(round(180 / c.paso_rumbo))
        mira = self.mira_giro(min(c.vel_min, c.vel_giro))   # lo mínimo que GIRA pide libre por delante
        alcance = {}               # grados que puede girar a cada lado (se calcula una vez por lado)
        for i in range(-n + 1, n + 1):
            rumbo = i * c.paso_rumbo
            libre = self.libre(rumbo, margen)
            if libre < c.d_libre:
                continue
            if c.giro_sitio and abs(rumbo) > c.paso_rumbo / 2:
                lado = 1 if rumbo > 0 else -1
                if lado not in alcance:
                    alcance[lado] = self.giro_libre(lado, 180.0)
                if alcance[lado] < max(abs(rumbo), mira):
                    continue       # no hay cómo girar hasta allá sin tocar algo
            if self.evitar_frente and abs(rumbo) < c.evitar_grados:
                continue           # salió de reversa de ahí: el frente es el lugar cerrado
            if self.objetivo is None:
                base = abs(rumbo)
            else:      # cerca del objetivo, sin girar de más
                base = 0.7 * abs(_dif(rumbo, self.objetivo)) + 0.3 * abs(rumbo)
            puntaje = base - c.preferir_espacio * min(libre, 3.0)
            if self.sentido and rumbo * self.sentido < 0:
                # no cambiar de idea a cada rato; en plena maniobra (retrocediendo), casi nunca
                puntaje += 90 if self.retrocesos else 25
            if puntaje < puntaje_mejor:
                mejor, puntaje_mejor = rumbo, puntaje
        return mejor

    # ---------------------------------------------------------------- decisión
    def _cambiar(self, estado, t):
        if estado != self.estado:
            self.estado, self.t_estado = estado, t

    def paso(self, angulos, rangos, t, edad_scan=0.0, enlace="ok", objetivo=None):
        """Decide la orden para este instante. t en segundos (reloj monótono); objetivo: grados
        (+ = izquierda) hacia la zona por explorar, o None."""
        c = self.cfg
        self.objetivo = objetivo
        if edad_scan > c.t_scan_max:
            return self._fin(Orden("STOP", 0, "SIN_LIDAR", "Sin datos del LIDAR: me detengo"), t)
        if enlace == "caido":
            return self._fin(Orden("STOP", 0, "SIN_ENLACE", "Sin enlace con los motores: me detengo"), t)
        self.puntos = self._puntos(angulos, rangos)
        self.edad = max(edad_scan, 0.0)
        self._medir_giro(t - edad_scan)
        if self.estado == "GIRO_INVERTIDO":
            return self._fin(Orden("STOP", 0, "GIRO_INVERTIDO",
                                   "Giro al revés: mandé girar a un lado y el LIDAR me vio girar al otro. "
                                   "Revisa ROTL/ROTR en el firmware antes de seguir"), t)
        frente = self.libre(0.0, c.margen_duro)      # lo que lo detiene
        cerca = self.libre(0.0)                       # con el margen completo: va más despacio
        datos = {"frente_m": None if math.isinf(frente) else round(frente, 2),
                 "objetivo": None if objetivo is None else round(objetivo)}
        en = t - self.t_estado

        if self.estado == "AVANZA":
            if frente <= c.d_parar:
                self._cambiar("OBSTACULO", t)
                return self._fin(Orden("STOP", 0, "OBSTACULO",
                                       f"Objeto a {frente:.2f} m adelante: me detengo", datos), t)
            if (objetivo is not None and abs(objetivo) > c.desvio_max and c.giro_sitio
                    and en > c.t_entre_giros):
                rumbo = self.mejor_rumbo()
                if (rumbo is not None and abs(rumbo) > c.paso_rumbo / 2
                        and abs(_dif(rumbo, objetivo)) <= abs(objetivo) - 15.0):
                    self.margen_giro = None
                    self._empezar_giro(rumbo, t, por_objetivo=True)
                    return self.paso(angulos, rangos, t, edad_scan, enlace, objetivo)
            f = min(max((cerca - c.d_parar) / max(c.d_lento - c.d_parar, 0.01), 0.0), 1.0)
            vel = int(round(c.vel_min + (c.vel - c.vel_min) * f))
            if en > 2.0:       # ya avanzó un rato: la maniobra terminó
                self.retrocesos = 0
                self.evitar_frente = False
            texto = (("Voy hacia lo que falta por explorar" if objetivo is not None else
                      "Camino libre: sigo adelante") if f >= 1 else
                     f"Algo a {frente:.1f} m: voy despacio" if frente < c.d_lento else
                     "Paso cerca de algo: voy despacio")
            return self._fin(Orden("FWD", vel, "AVANZA", texto, datos), t)

        if self.estado == "OBSTACULO":
            if frente > c.d_parar + 0.15:
                self._cambiar("AVANZA", t)
                return self.paso(angulos, rangos, t, edad_scan, enlace, objetivo)
            if en < c.t_espera:
                return self._fin(Orden("STOP", 0, "OBSTACULO",
                                       f"Objeto a {frente:.2f} m: espero a ver si se quita", datos), t)
            self._cambiar("BUSCA", t)

        if self.estado in ("BUSCA", "ATASCADO"):
            if self.estado == "ATASCADO" and en < c.t_reintento:
                return self._fin(Orden("STOP", 0, "ATASCADO",
                                       "No encuentro por dónde seguir: necesito ayuda", datos), t)
            rumbo, self.margen_giro = self.mejor_rumbo(), None
            if rumbo is None:
                rumbo, self.margen_giro = self.mejor_rumbo(c.margen_duro), c.margen_duro
            if rumbo is None:
                if self.libre(180.0, 0.02) > c.d_atras and self.retrocesos < self._max_retro():
                    self.retrocesos += 1
                    self.evitar_frente = c.giro_sitio   # en arco no hay cómo dar la vuelta
                    self._cambiar("RETROCEDE", t)
                    return self._fin(Orden("REV", c.vel_min, "RETROCEDE",
                                           "Todo cerrado: retrocedo un poco para mirar mejor", datos), t)
                self._cambiar("ATASCADO", t)
                return self._fin(Orden("STOP", 0, "ATASCADO",
                                       "No encuentro por dónde seguir: necesito ayuda", datos), t)
            if abs(rumbo) < c.paso_rumbo / 2:
                self._cambiar("AVANZA", t)
                return self.paso(angulos, rangos, t, edad_scan, enlace, objetivo)
            self._empezar_giro(rumbo, t)
            en = 0.0

        if self.estado == "GIRA":
            datos["rumbo"] = self.rumbo
            datos["girado"] = round(self.girado)
            avance = self.girado * self.sentido          # grados girados hacia el lado pedido
            if avance < -25.0:
                self._cambiar("GIRO_INVERTIDO", t)
                return self.paso(angulos, rangos, t, edad_scan, enlace, objetivo)
            if self.libre(0.0, self.margen_giro) >= c.d_libre:
                # Frente libre: sigue cuando ya giró (más o menos) hasta el rumbo escogido; lo que
                # falta lo gira mientras llega la orden. Así no vuelve a donde estaba (evitar_frente).
                anticipo = self.w_por_pct * self.rot[1] * (self.edad + c.retardo) if self.rot else 0.0
                if avance + anticipo >= abs(self.rumbo) - 8.0 or en > c.t_giro_max / 2:
                    self._cambiar("AVANZA", t)
                    return self.paso(angulos, rangos, t, edad_scan, enlace, objetivo)
            if en > c.t_giro_max:
                self._cambiar("ATASCADO", t)
                return self._fin(Orden("STOP", 0, "ATASCADO",
                                       "Giré y no encontré salida: necesito ayuda", datos), t)
            lado = "izquierda" if self.sentido > 0 else "derecha"
            if t < self.t_pausa:
                return self._fin(Orden("STOP", 0, "GIRA", f"Poco espacio: giro más despacio a la {lado}",
                                       datos), t)
            if c.giro_sitio:
                mira = self.mira_giro(self.vel_rot)
                if self.giro_libre(self.sentido, mira) >= mira:
                    return self._fin(Orden("ROTL" if self.sentido > 0 else "ROTR", self.vel_rot, "GIRA",
                                           (f"Giro a la {lado}, hacia lo que falta por explorar ({self.rumbo:+.0f}°)" if self.giro_objetivo
                                            else f"Busco salida: giro a la {lado} ({self.rumbo:+.0f}°)"), datos), t)
                lento = min(c.vel_min, c.vel_giro)
                mira = self.mira_giro(lento)
                if self.vel_rot > lento and self.giro_libre(self.sentido, mira) >= mira:
                    # Poco espacio: frena y sigue más despacio (gira menos mientras llega cada orden).
                    self.vel_rot, self.t_pausa = lento, t + c.retardo + c.ciclo
                    return self._fin(Orden("STOP", 0, "GIRA", f"Poco espacio: giro más despacio a la {lado}",
                                           datos), t)
            # Giro en arco: avanza mientras gira; necesita espacio adelante y del lado del giro.
            arco = self.libre(25.0 * self.sentido, 0.02)
            if min(frente, arco) > c.d_parar * 0.6 and self.arco_libre(self.sentido, c.vel_giro):
                return self._fin(Orden("LEFT" if self.sentido > 0 else "RIGHT", c.vel_giro, "GIRA",
                                       f"Busco salida: giro en arco a la {lado}", datos), t)
            if self.libre(180.0, 0.02) > c.d_atras and self.retrocesos < self._max_retro():
                self.retrocesos += 1
                self._cambiar("RETROCEDE", t)
                return self._fin(Orden("REV", c.vel_min, "RETROCEDE",
                                       "Sin espacio para girar: retrocedo un poco", datos), t)
            self._cambiar("ATASCADO", t)
            return self._fin(Orden("STOP", 0, "ATASCADO", "Sin espacio para girar: necesito ayuda",
                                   datos), t)

        if self.estado == "RETROCEDE":
            # Con giro en el sitio retrocede hasta que encuentra un rumbo al que sí puede girar
            # (callejón angosto: sale de reversa); en arco, retrocesos cortos entre arcos.
            atras = self.libre(180.0, 0.02)
            if c.giro_sitio:
                listo = en >= c.t_retro_max or (en > 0.4 and (
                    self.mejor_rumbo() is not None or self.mejor_rumbo(c.margen_duro) is not None))
            else:
                listo = en >= c.t_retro
            if listo or atras <= c.d_atras:
                self._cambiar("BUSCA", t)
                return self._fin(Orden("STOP", 0, "BUSCA", "Miro por dónde seguir", datos), t)
            return self._fin(Orden("REV", c.vel_min, "RETROCEDE", "Retrocedo un poco", datos), t)

        self._cambiar("AVANZA", t)
        return self._fin(Orden("STOP", 0, "AVANZA", "Empiezo", datos), t)

    def _empezar_giro(self, rumbo, t, por_objetivo=False):
        """Pasa a GIRA hacia `rumbo`: velocidad de giro según el espacio que hay para girar."""
        c = self.cfg
        self.rumbo = rumbo
        self.sentido = 1 if rumbo > 0 else -1
        if abs(rumbo) >= c.evitar_grados:
            self.evitar_frente = False   # el giro ya lo saca de ahí
        self.girado, self.t_pausa = 0.0, 0.0
        self.giro_objetivo = por_objetivo
        rapido = self.mira_giro(c.vel_giro)
        self.vel_rot = (c.vel_giro if self.giro_libre(self.sentido, rapido) >= rapido
                        else min(c.vel_min, c.vel_giro))
        self._cambiar("GIRA", t)

    def _max_retro(self):
        return self.cfg.max_retrocesos if self.cfg.giro_sitio else 3 * self.cfg.max_retrocesos

    def _fin(self, orden, t):
        if orden.cmd in ("ROTL", "ROTR"):
            if self.rot is None or self.rot[:2] != (orden.cmd, orden.vel):
                self.rot = (orden.cmd, orden.vel, t)     # desde cuándo gira con esta orden
        else:
            self.rot = None
        self.ultimo = orden
        return orden

    def reiniciar(self, t=0.0):
        self.estado, self.t_estado = "AVANZA", t
        self.evitar_frente = False
        self.sentido = 0
        self.retrocesos = 0
        self.girado, self.t_pausa, self.rot = 0.0, 0.0, None
