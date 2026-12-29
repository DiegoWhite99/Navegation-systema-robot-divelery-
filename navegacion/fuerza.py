"""La fuerza que de verdad mueve las ruedas. La placa recibe un % de voltaje, no una velocidad: en el piso, con peso, 15–25 %
no alcanza para arrancar (pasó el 2026-12-23: la misión mandaba 15 % y el robot no se movía). Aquí el % que pide el agente se
toma como VELOCIDAD; con los pulsos de la rueda izquierda y la IMU se sube la fuerza hasta que arranca y se baja si va más
rápido de lo pedido. Nunca pasa de TECHO (el mismo tope de robot_web para el agente)."""
import math
from collections import deque

TECHO = 40.0          # %: tope de robot_web para las órdenes del agente
PISO = 12.0
MPS, GPS = 0.009, 1.4          # lo que significa 1 %: m/s al ir derecho y °/s al girar (igual que en el simulador)
TIPO = {"FWD": "recto", "REV": "recto", "LEFT": "arco", "RIGHT": "arco", "ROTL": "giro", "ROTR": "giro"}


def _dif(a, b):
    return (a - b + 180) % 360 - 180


class Fuerza:
    def __init__(self, pulsos_m=188.0):
        self.pulsos_m = pulsos_m
        # % con el que despega y % con el que sigue andando a la velocidad pedida; los aprende en cada arrancada
        self.arranque = {"recto": 26.0, "arco": 26.0, "giro": 26.0}
        self.sigue = {"recto": 21.0, "arco": 22.0, "giro": 24.0}
        self.hist, self.cmd, self.n, self.t, self.movio, self.ref = deque(), None, 0.0, -1e9, False, None
        self.medida = 0.0

    def paso(self, cmd, vel, tele, t):
        """% que hay que mandar para que `cmd` vaya a la velocidad que significa `vel`."""
        tipo, o, y = TIPO.get(cmd), tele.get("odoIzq"), tele.get("yawAct")
        if tipo is None or not vel or tele.get("imuOk") is False or not all(isinstance(q, (int, float)) for q in (o, y)):
            self.cmd = None
            return int(vel)
        dt = t - self.t
        if cmd != self.cmd or dt > 0.35:                       # arranca desde quieto o cambia de movimiento
            anda = self.cmd is not None and dt <= 0.35 and self.movio and tipo != "giro" and TIPO[self.cmd] != "giro"
            self.cmd, self.movio, self.ref, dt = cmd, anda, (t, o, y), 0.0
            self.n = self.sigue[tipo] if anda else self.arranque[tipo] - 4
            self.hist.clear()
        self.t = t
        self.hist.append((t, o, y))
        while len(self.hist) > 2 and t - self.hist[1][0] >= 0.28:
            self.hist.popleft()
        if not self.movio:                                     # despegando: sube hasta que algo se mueve y ahí afloja de una vez
            if abs(o - self.ref[1]) >= 3 or abs(_dif(y, self.ref[2])) >= 1.0:
                self.movio = True
                self.arranque[tipo] += 0.5 * (max(16.0, self.n - 4) - self.arranque[tipo])    # lo que mandó hace ~0.2 s
                self.n = min(self.n, self.sigue[tipo])
                self.hist.clear()
                self.hist.append((t, o, y))
            else:
                self.n += 28 * dt
            self.n = max(PISO, min(TECHO, self.n))
            return int(round(self.n))
        t1, o1, y1 = self.hist[0]
        lapso = t - t1
        if lapso >= 0.18:
            if tipo == "recto":
                pide, self.medida = vel * MPS, abs(o - o1) / self.pulsos_m / lapso
            else:
                pide, self.medida = (vel * GPS if tipo == "giro" else max(12.0, min(25.0, vel))), abs(_dif(y, y1)) / lapso
            e = (pide - self.medida) / pide
            if self.medida < 0.12 * pide and lapso > 0.25:     # se volvió a trabar
                self.movio, self.ref = False, (t, o, y)
                self.sigue[tipo] = min(TECHO - 4, self.sigue[tipo] + 2.5)
            else:
                self.n += 22 * dt * max(-2.0, min(1.0, e))
                if abs(e) < 0.35:
                    self.sigue[tipo] += 0.05 * (self.n - self.sigue[tipo])
        self.n = max(PISO, min(TECHO, self.n))
        return int(round(self.n))


class RuedasPiso:
    """Ruedas simuladas como las de verdad: no arrancan con poca fuerza, ya andando cuesta menos, y la rueda de adentro del arco
    (1/3 de la fuerza) se queda quieta. mover(cmd, pct, dt) → (m/s, °/s) y va sumando la telemetría."""

    def __init__(self, rng):
        self.rng = rng
        self.fe, self.fc = rng.uniform(24, 36), rng.uniform(12, 18)          # % para arrancar y % que se come el roce
        self.k = rng.uniform(.015, .023)                                     # m/s por cada % de más (35 % ≈ 0.4 m/s, medido)
        self.v = self.w = self.odo = 0.0
        self.yaw = rng.uniform(-180, 180)
        self.lado = rng.normal(0, 3)

    def tele(self):
        return {"odoIzq": int(self.odo), "yawAct": round(self.yaw, 1), "imuOk": True}

    def mover(self, cmd, pct, dt):
        mas = 3 if cmd in ("ROTL", "ROTR") else 0                            # girar en el sitio arrastra las ruedas locas
        quieto = abs(self.v) < .02 and abs(self.w) < 3
        r = 0.0 if cmd == "STOP" or (quieto and pct < self.fe + mas) else max(0.0, (pct - self.fc - mas) * self.k)
        g = math.degrees(r / 0.40)
        vo, wo = {"FWD": (r, self.lado if r else 0), "REV": (-r, 0), "LEFT": (r / 2, g), "RIGHT": (r / 2, -g),
                  "ROTL": (0, 2 * g), "ROTR": (0, -2 * g), "STOP": (0, 0)}[cmd]
        a = 1 - .55 ** (dt / .1)
        self.v += (vo - self.v) * a
        self.w += (wo - self.w) * a
        self.yaw += self.w * dt
        self.odo += (self.v - math.radians(self.w) * .20) * dt * 188
        return self.v, self.w
