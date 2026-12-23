#!/usr/bin/env python3
"""Misión: el robot recorre solo un mapa guardado (ir a un lugar, una ruta, ida y vuelta N veces).

1. UBICARSE: RTAB-Map en modo localización (robot_mapeo.py lo lanza con las ruedas + IMU como odometría). Si no
   reconoce el lugar, el robot gira por pasos para mirar; si la persona marcó dónde está, parte de ahí.
2. RUTA: navegador.py planea por el piso conocido y por donde ya pasó, sigue el camino y rodea lo nuevo.
3. Si anda mucho sin reconocer el lugar va más lento, y si se pasa, para y vuelve a ubicarse.
Hereda de explorar_camara.py la cámara, el permiso, el latido de la página, el STOP y el tope de velocidad.
Cosmos (comandos/cosmos_piloto.py) entiende la orden y arma el plan, pero NO decide si hay paso: medido el 2026-12-23
con fotos reales dijo «libre» en 6 de 6 con algo a menos de 1 m. Quien frena es la cámara de profundidad.
Estado para la consola: /dev/shm/panel_slam/mision.json. Uso: mision.py --plan /ruta/mision_plan.json"""
import base64
import json
import math
import os
import sys
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [AQUI, os.path.join(AQUI, "..", "comandos")]
import agente_ros as A  # noqa: E402
import consola_sistema as cs  # noqa: E402
import explorar_camara as X  # noqa: E402
import rutas_mapa as rm  # noqa: E402
from agente import Orden  # noqa: E402
from agente_camara import AgenteCamara  # noqa: E402
from navegador import Navegador, Plano  # noqa: E402

UBICACION = os.path.join(A.DIR, "ubicacion.json")
MISION = os.path.join(A.DIR, "mision.json")
VEL_SIN_ENTRENAR = 20          # %: tope en un tramo que no ha pasado el entrenamiento
SIN_RECONOCER_LENTO_M, SIN_RECONOCER_PARA_M = 8.0, 20.0


def leer(ruta):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def cargar_plano(base, radio):
    g = cs.grilla_mapa(base) or {}
    if not g.get("ok"):
        raise SystemExit(g.get("error") or "Ese mapa no tiene plano de navegación.")
    a = np.frombuffer(base64.b64decode(g["celdas"]), np.uint8).reshape(g["h"], g["w"])
    cam = leer(os.path.join(cs.carpeta_mapa(base), base + "_plano.json")).get("camino") or []
    return Plano(a, g["res"], g["origen"], cam, radio)


class Fotos:
    """Una foto cada 2 s con lo que midió la profundidad al frente: material para afinar a Cosmos en otra máquina."""
    MAX = 1500

    def __init__(self, base):
        self.dir = os.path.join(os.path.dirname(AQUI), "datasets", "cosmos", time.strftime("%Y%m%d_%H%M%S") + "_" + base)
        self.n = 0

    def guardar(self, puntos, pose, o):
        foto = os.path.join(A.DIR, "vista.jpg")
        try:
            if self.n >= self.MAX or time.time() - os.path.getmtime(foto) > 0.5:
                return
            os.makedirs(self.dir, exist_ok=True)
            frente = puntos[np.abs(puntos[:, 1]) < 0.28] if len(puntos) else puntos
            fila = {"foto": f"{self.n:05d}.jpg", "libre_m": round(float(frente[:, 0].min()), 2) if len(frente) else None,
                    "pose": pose and [round(v, 2) for v in pose], "orden": o.cmd, "estado": o.estado}
            with open(foto, "rb") as f, open(os.path.join(self.dir, fila["foto"]), "wb") as g:
                g.write(f.read())
            with open(os.path.join(self.dir, "etiquetas.jsonl"), "a", encoding="utf-8") as f:
                f.write(json.dumps(fila, ensure_ascii=False) + "\n")
            self.n += 1
        except OSError:
            self.n = self.MAX                            # sin disco: la misión sigue


class Giro(AgenteCamara):
    """Solo girar por pasos en el sitio para mirar alrededor."""

    def _busca(self, t):
        return self._orden("STOP", 0, "Miro alrededor", t)

    def girar(self, g, t):
        self._girar_a(self.yaw + g, t)


class Mision:
    """Se pone en el lugar del agente dentro de NodoAgente."""

    def __init__(self, nodo, cfg, plan):
        self.n, self.cfg, self.plan = nodo, cfg, plan
        self.base = plan["base"]
        self.plano = cargar_plano(self.base, cfg.ancho / 2 + 0.05)
        self.nav, self.giro = Navegador(cfg, self.plano), Giro(cfg)     # comparten cfg
        e = leer(os.path.join(os.path.dirname(A.CONF), "rutas_aprendidas.json"))   # lo que aprobó el entrenamiento
        self.vel_ruta = {(r["desde"], r["hasta"]): r["vel_segura"] for r in (e.get("mapas") or {}).get(self.base, []) if r.get("vel_segura")}
        cfg.vel = X.VEL_TOPE                             # quien limita es la velocidad de cada tramo
        self.fotos, self.t_foto = Fotos(self.base), 0.0
        self.a = self.giro
        p = [dict(q) for q in plan["paradas"]]
        self.paradas, veces = [], max(1, min(50, int(plan.get("veces", 1))))
        for v in range(veces):
            ida = p if v == 0 or not plan.get("ida_vuelta") else p[1:]
            self.paradas += [dict(q, vuelta=v + 1) for q in ida]
            if plan.get("ida_vuelta"):
                self.paradas += [dict(q, vuelta=v + 1) for q in p[-2::-1]]
        self.veces, self.i, self.fase = veces, 0, "UBICAR"
        self.t_fase = self.t_giro = None
        self.girado, self.n_loc, self.sin_ver_m, self.listo_t = 0.0, None, 0.0, None
        self.fallos, self.voz_n, self.voz, self.resumen = 0, 0, "", []
        self.t_ini, self.recorrido = time.time(), 0.0
        self.pose = None
        self.decir(f"Voy a ubicarme en {plan.get('mapa', 'el mapa')}.")

    def __getattr__(self, k):
        return getattr(self.a, k)

    def decir(self, texto):
        self.voz_n, self.voz = self.voz_n + 1, texto

    def _pose(self):
        p = self.n._pose()
        return (p[0], p[1], math.degrees(p[2])) if p else None

    def _estado(self, o, t):
        d = self.paradas[self.i] if self.i < len(self.paradas) else None
        nav = self.nav if self.fase == "RUTA" else None
        cam = nav.camino[nav.i::3] + nav.camino[-1:] if nav and nav.camino else []
        A_ = {"t": time.time(), "activa": True, "base": self.base, "mapa": self.plan.get("mapa"),
              "nombre": self.plan.get("nombre"), "fase": self.fase, "texto": o.texto, "estado": o.estado,
              "destino": d and d.get("nombre"), "meta": [d["x"], d["y"]] if d and "x" in d else None,
              "parada": self.i + 1, "paradas": len(self.paradas), "vuelta": d and d["vuelta"], "veces": self.veces,
              "queda_m": round(nav.queda(), 1) if nav and nav.meta else None, "recorrido_m": round(self.recorrido, 1),
              "pose": self.pose and [round(v, 2) for v in self.pose], "camino": [[round(x, 2), round(y, 2)] for x, y in cam],
              "voz": {"n": self.voz_n, "texto": self.voz}, "sin_reconocer_m": round(self.sin_ver_m, 1),
              "resumen": self.resumen[-12:]}
        tmp = MISION + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(A_, f, ensure_ascii=False)
        os.replace(tmp, MISION)

    def terminar(self, texto, bien):
        self.n.terminar, self.n.fin_completo = texto, bien
        self.decir(texto)
        self.fase = "FIN"

    def paso(self, _a, vista, t, edad_scan=0.0, enlace="ok", objetivo=None):
        yaw, avance = self.n.leer_ruedas()
        if yaw is None:
            o = Orden("STOP", 0, "SIN_IMU", "No recibo la IMU de los motores: quieto", {})
            self._estado(o, t)
            return o
        vista = self.n.al_presente(vista, yaw)
        self.recorrido += abs(avance)
        self.sin_ver_m += abs(avance)
        self.pose = self._pose()
        u = leer(UBICACION)
        if u.get("base") != self.base or time.time() - u.get("t", 0) > 3:
            u = {}
        n = (u.get("rtabmap") or {}).get("reconocimientos") or 0
        if self.n_loc is None and u:
            self.n_loc = 0
        if u and n > (self.n_loc or 0):
            self.n_loc, self.sin_ver_m = n, 0.0
        o = getattr(self, "_" + self.fase.lower())(vista, yaw, avance, t, edad_scan, enlace, u)
        self._estado(o, t)
        if o.cmd in ("FWD", "LEFT", "RIGHT") and t - self.t_foto > 2.0 and vista is not None:
            self.t_foto = t
            self.fotos.guardar(vista[0], self.pose, o)
        return o

    # ---- 1. ubicarse
    def _ubicar(self, vista, yaw, avance, t, edad, enlace, u):
        self.a = self.giro
        self.t_fase = self.t_fase or t
        reconoce = u.get("estado") == "ubicado" and u.get("fuente") == "rtabmap" and self.pose
        marcada = self.plan.get("pose") and u and self.pose and t - self.t_fase > 6     # la persona dijo dónde está
        o = self.giro.paso(vista, yaw, avance, t, edad=edad, enlace=enlace)
        if (reconoce and self.sin_ver_m < 1.0) or marcada:
            self.listo_t = self.listo_t or t
            if t - self.listo_t > 1.0 and o.cmd == "STOP":
                self.fase, self.sin_ver_m = "RUTA", 0.0
                for q in self.paradas:                   # «volver a donde empecé»
                    if q.get("aqui"):
                        q.update(x=self.pose[0], y=self.pose[1], aqui=None)
                        self.i = max(self.i, 1)
                self.nav.pose = self.pose
                self.decir(f"Ya sé dónde estoy. Voy a {self.paradas[self.i]['nombre']}.")
                self.nav.ir((self.paradas[self.i]["x"], self.paradas[self.i]["y"]), t)
            return Orden("STOP", 0, "BUSCA", "Ya me ubiqué", o.datos)
        self.listo_t = None
        if self.giro.estado == "BUSCA" and u:
            self.t_giro = self.t_giro or t
            if t - self.t_giro > 3.5:                    # quieto un rato: RTAB-Map necesita imágenes firmes
                if self.girado >= 400:
                    self.terminar("No reconozco dónde estoy. Ponme en un sitio del mapa o márcame con «Estoy aquí».", False)
                else:
                    self.giro.girar(28, t)
                    self.girado, self.t_giro = self.girado + 28, None
        elif not u and t - self.t_fase > 90:
            self.terminar("No arrancó la ubicación en el mapa: mira la guía.", False)
        if o.cmd == "STOP":
            o.texto = "Busco dónde estoy en el mapa: miro alrededor" if u else "Cargando el mapa…"
        return o

    # ---- 2. recorrer
    def _ruta(self, vista, yaw, avance, t, edad, enlace, u):
        self.a = self.nav
        d = self.paradas[self.i]
        if self.pose is None:
            return Orden("STOP", 0, "SIN_UBICACION", "Perdí la posición en el mapa: quieto", {})
        if self.sin_ver_m > SIN_RECONOCER_PARA_M:
            self.fase, self.girado, self.t_fase, self.t_giro, self.listo_t = "UBICAR", 0.0, t, None, None
            self.plan["pose"] = None
            self.sin_ver_m = 5.0
            self.decir("Hace rato no reconozco el lugar. Paro a ubicarme.")
            return Orden("STOP", 0, "BUSCA", "Hace rato no reconozco el lugar: paro a ubicarme", {})
        antes = self.paradas[self.i - 1]["nombre"] if self.i else rm.INICIO
        tope = self.vel_ruta.get((antes, d["nombre"])) or VEL_SIN_ENTRENAR
        self.nav.vel_tope = self.cfg.vel_min if self.sin_ver_m > SIN_RECONOCER_LENTO_M else tope
        o = self.nav.paso_nav(vista, yaw, avance, self.pose, t, edad=edad, enlace=enlace)
        if self.nav.llego:
            self.resumen.append({"parada": d["nombre"], "vuelta": d["vuelta"], "ok": True, "s": round(time.time() - self.t_ini)})
            self.fallos = 0
            self.i += 1
            if self.i >= len(self.paradas):
                self.terminar(f"Terminé: {self.plan.get('nombre') or d['nombre']}. Recorrí {self.recorrido:.0f} metros.", True)
                return o
            self.decir(f"Llegué a {d['nombre']}. Sigo a {self.paradas[self.i]['nombre']}.")
            self.fase, self.t_fase = "PAUSA", t
        elif self.nav.llego is False:
            self.fallos += 1
            if self.fallos >= 3:
                self.resumen.append({"parada": d["nombre"], "vuelta": d["vuelta"], "ok": False, "porque": self.nav.rendido})
                self.terminar(f"No pude llegar a {d['nombre']}. {self.nav.rendido}.", False)
                return o
            self.decir(f"{self.nav.rendido}. Lo intento otra vez en un momento.")
            self.fase, self.t_fase = "PAUSA", t - float(self.plan.get("espera_s", 3)) + 15
        return o

    def _pausa(self, vista, yaw, avance, t, edad, enlace, u):
        self.giro.paso(vista, yaw, avance, t, edad=edad, enlace=enlace)
        if t - self.t_fase > float(self.plan.get("espera_s", 3)):
            self.fase = "RUTA"
            self.nav.ir((self.paradas[self.i]["x"], self.paradas[self.i]["y"]), t)
        return Orden("STOP", 0, "PAUSA", f"Pausa antes de seguir a {self.paradas[self.i]['nombre']}", {})

    def _fin(self, vista, yaw, avance, t, edad, enlace, u):
        return Orden("STOP", 0, "QUIETO", self.voz, {})


class NodoMision(X.NodoCamara):
    def __init__(self, a):
        a.sin_fronteras = True
        super().__init__(a)
        self.agente = Mision(self, self.cfg, PLAN)
        self.arranco = True

    def destroy_node(self):
        m = leer(MISION)
        m.update(t=time.time(), activa=False, texto=self.terminar or "Misión detenida.", bien=self.fin_completo)
        with open(MISION + ".tmp", "w", encoding="utf-8") as f:
            json.dump(m, f, ensure_ascii=False)
        os.replace(MISION + ".tmp", MISION)
        super().destroy_node()


if __name__ == "__main__":
    k = sys.argv.index("--plan")
    PLAN = leer(sys.argv[k + 1])
    del sys.argv[k:k + 2]
    if not PLAN.get("paradas"):
        raise SystemExit("Misión sin paradas.")
    A.NodoAgente = NodoMision
    A.main()
