#!/usr/bin/env python3
"""Fase 3 · Red de lugares: cada vista de la cámara -> una «huella» (vector); el índice de un mapa
guarda las huellas de sus vistas con su pose, y para ubicarse se busca la más parecida.

Modelos de huella:
  geom-v1   sin entrenar, solo geometría de la profundidad (grilla de distancias + perfil por
            columnas). Sirve desde ya y es la línea base contra la que se mide la red entrenada.
  onnx      la red entrenada en la Thor con TensorFlow (navegacion/entrenar_lugares_tf.py), exportada
            a vision/modelos/lugares.onnx: entrada «prof» float32 (N, 120, 160, 1) en m / 6 (0 = sin
            lectura), salida float32 (N, D) normalizada. Corre con onnxruntime (GPU si hay), sin
            cargar TensorFlow en la Orin. Si el archivo existe, se usa ese.

El índice (datasets/lugares/<base>/indice_<modelo>.npz) junta por defecto la rejilla simulada y los
cuadros reales del mapa: lo simulado cubre los lugares por donde no pasó el robot y lo real ancla
cómo se ve de verdad (el sistema híbrido de datos).

Uso (Python de vision/.venv, sin ROS):
  .venv/bin/python lugares_red.py indexar <base> [--solo-sim]
  .venv/bin/python lugares_red.py evaluar <base>     cuadros reales contra la rejilla simulada
                                                     (simulación -> campo real) y contra sim + real
"""
import argparse
import math
import os
import sys
import time

import numpy as np

import lugares_comun as L

ONNX = os.path.join(L.MODELOS, "lugares.onnx")
RADIO_MISMO_M = 1.0          # dos poses a menos de esto y de ANGULO_MISMO son «el mismo lugar»
ANGULO_MISMO = 45.0


class Huella:
    """Convierte profundidades (N, 120, 160) uint16 mm en huellas (N, D) de norma 1."""

    def __init__(self, modelo=None):
        self.sesion = None
        if modelo in (None, "onnx") and os.path.exists(ONNX):
            import onnxruntime as ort
            prov = [p for p in ("CUDAExecutionProvider", "CPUExecutionProvider")
                    if p in ort.get_available_providers()]
            self.sesion = ort.InferenceSession(ONNX, providers=prov)
            self.entrada = self.sesion.get_inputs()[0].name
            self.nombre = "onnx"
        elif modelo == "onnx":
            raise FileNotFoundError(ONNX)
        else:
            self.nombre = "geom-v1"

    def __call__(self, prof):
        prof = np.asarray(prof)
        if prof.ndim == 2:
            prof = prof[None]
        if self.sesion is not None:
            x = (prof.astype(np.float32) / 1000.0 / L.PROF_MAX)[..., None]
            salida = []
            for i in range(0, len(x), 64):
                salida.append(self.sesion.run(None, {self.entrada: x[i:i + 64]})[0])
            h = np.concatenate(salida).astype(np.float32)
        else:
            h = geom_v1(prof)
        n = np.linalg.norm(h, axis=1, keepdims=True)
        return h / np.maximum(n, 1e-6)


def geom_v1(prof):
    """Huella sin entrenar: log-distancia media en una grilla 16x12 (bloques de 10x10) + perfil de
    la distancia mínima por columna (32) en la franja del medio, centrados. Lo que no tiene lectura
    queda en 0 (no empuja hacia ningún lado)."""
    p = prof.astype(np.float32) / 1000.0
    v = p > 0
    lp = np.where(v, np.log(np.clip(p, L.PROF_MIN, L.PROF_MAX)), 0.0)
    n = len(p)
    b = lp.reshape(n, 12, 10, 16, 10)
    bv = v.reshape(n, 12, 10, 16, 10)
    cuenta = bv.sum(axis=(2, 4))
    grilla = np.where(cuenta > 10, b.sum(axis=(2, 4)) / np.maximum(cuenta, 1), np.nan)
    franja = np.where(v[:, 30:90], p[:, 30:90], np.inf).reshape(n, 60, 32, 5).min(axis=(1, 3))
    perfil = np.where(np.isfinite(franja), np.log(np.clip(franja, L.PROF_MIN, L.PROF_MAX)), np.nan)
    h = np.concatenate([grilla.reshape(n, -1), 1.5 * perfil], axis=1)
    media = np.nanmean(np.where(np.isnan(h), np.nan, h), axis=1, keepdims=True)
    media = np.where(np.isnan(media), 0, media)
    h = np.where(np.isnan(h), 0.0, h - media)
    return h.astype(np.float32)


class Indice:
    def __init__(self, huellas, poses, origen, modelo):
        self.h = huellas.astype(np.float32)
        self.pose = poses.astype(np.float32)
        self.origen = origen
        self.modelo = modelo

    @staticmethod
    def ruta(base, modelo):
        return os.path.join(L.carpeta_mapa(base), f"indice_{modelo}.npz")

    @classmethod
    def construir(cls, base, huella, origenes=("sim_rejilla", "real", "grabado")):
        hs, ps, os_ = [], [], []
        for c in L.conjuntos(base):
            man = L.leer_json(os.path.join(c, "manifiesto.json"), {})
            clase = "sim_" + man.get("tipo", "") if man.get("origen") == "sim" else man.get("origen")
            if clase not in origenes:
                continue
            d, _ = L.cargar_conjunto(c)
            if not len(d["pose"]):
                continue
            hs.append(huella(d["prof"]))
            ps.append(d["pose"])
            os_ += [clase] * len(d["pose"])
        if not hs:
            raise RuntimeError(f"{base}: sin conjuntos para indexar (corre lugares_datos.py y "
                               f"lugares_sim.py {base} rejilla)")
        return cls(np.concatenate(hs), np.concatenate(ps), np.array(os_), huella.nombre)

    def guardar(self, base):
        ruta = self.ruta(base, self.modelo)
        tmp = ruta[:-4] + ".tmp.npz"
        np.savez_compressed(tmp, h=self.h, pose=self.pose, origen=self.origen)
        os.replace(tmp, ruta)
        return ruta

    @classmethod
    def cargar(cls, base, modelo):
        d = np.load(cls.ruta(base, modelo))
        return cls(d["h"], d["pose"], d["origen"], modelo)

    def consultar(self, h, k=8, excluir=None):
        """h: huella (D,). -> {x, y, yaw, sim, conf, top}. conf = cuánto gana el mejor lugar al mejor
        de otro lugar (0 = empate, ambiguo; > ~0.05 = claro con geom-v1)."""
        s = self.h @ h
        if excluir is not None:
            s = np.where(excluir, -2.0, s)
        orden = np.argsort(-s)[: max(k, 64)]
        mejor = orden[0]
        pm = self.pose[mejor]
        otro = next((i for i in orden[1:] if not self._mismo(self.pose[i], pm)), None)
        conf = float(s[mejor] - s[otro]) if otro is not None else float(s[mejor])
        # pose: promedio pesado de los parecidos que están en el mismo lugar que el mejor
        cerca = [i for i in orden[:k] if self._mismo(self.pose[i], pm)]
        w = np.exp((s[cerca] - s[mejor]) / 0.02)
        x = float(np.average(self.pose[cerca, 0], weights=w))
        y = float(np.average(self.pose[cerca, 1], weights=w))
        a = np.radians(self.pose[cerca, 3])
        yaw = math.degrees(math.atan2(np.average(np.sin(a), weights=w), np.average(np.cos(a), weights=w)))
        return {"x": x, "y": y, "yaw": yaw, "sim": float(s[mejor]), "conf": conf,
                "top": [{"x": float(self.pose[i, 0]), "y": float(self.pose[i, 1]),
                         "yaw": float(self.pose[i, 3]), "sim": float(s[i]), "origen": str(self.origen[i])}
                        for i in orden[:3]]}

    @staticmethod
    def _mismo(a, b):
        return (math.hypot(a[0] - b[0], a[1] - b[1]) < RADIO_MISMO_M
                and L.dif_angulo(a[3], b[3]) < ANGULO_MISMO)


def evaluar(base, huella):
    """Cuadros reales como consultas. Acierto = a menos de 1 m y 45° de la pose real."""
    real_c = os.path.join(L.carpeta_mapa(base), "real")
    d, _ = L.cargar_conjunto(real_c)
    hq = huella(d["prof"])
    resultados = {}
    for nombre, origenes in (("sim → real", ("sim_rejilla",)), ("sim + real", ("sim_rejilla", "real"))):
        try:
            ind = Indice.construir(base, huella, origenes)
        except RuntimeError as e:
            resultados[nombre] = {"error": str(e)}
            continue
        es_real = ind.origen == "real"
        dist, ang, conf, t = [], [], [], []
        for i in range(len(hq)):
            excluir = None
            if es_real.any():        # no vale encontrarse a sí mismo ni a los cuadros vecinos
                excluir = es_real & (np.linalg.norm(ind.pose[:, :2] - d["pose"][i, :2], axis=1) < 0.5) \
                          & (np.abs((ind.pose[:, 3] - d["pose"][i, 3] + 180) % 360 - 180) < 30)
            t0 = time.perf_counter()
            r = ind.consultar(hq[i], excluir=excluir)
            t.append(time.perf_counter() - t0)
            dist.append(math.hypot(r["x"] - d["pose"][i, 0], r["y"] - d["pose"][i, 1]))
            ang.append(L.dif_angulo(r["yaw"], d["pose"][i, 3]))
            conf.append(r["conf"])
        dist, ang, conf = np.array(dist), np.array(ang), np.array(conf)
        ok = (dist < RADIO_MISMO_M) & (ang < ANGULO_MISMO)
        alto = conf >= np.median(conf)
        resultados[nombre] = {
            "consultas": len(dist), "indice": len(ind.h), "aciertos_%": round(ok.mean() * 100, 1),
            "aciertos_conf_alta_%": round(ok[alto].mean() * 100, 1) if alto.any() else None,
            "dist_mediana_m": round(float(np.median(dist)), 2),
            "ang_mediano": round(float(np.median(ang)), 1),
            "ms_consulta": round(float(np.median(t)) * 1000, 2)}
    return resultados


def main():
    ap = argparse.ArgumentParser(description="Huellas de lugares e índice por mapa")
    ap.add_argument("accion", choices=("indexar", "evaluar"))
    ap.add_argument("base")
    ap.add_argument("--modelo", choices=("geom-v1", "onnx"), default=None)
    ap.add_argument("--solo-sim", action="store_true")
    a = ap.parse_args()
    huella = Huella(a.modelo)
    if a.accion == "indexar":
        ind = Indice.construir(a.base, huella, ("sim_rejilla",) if a.solo_sim else
                               ("sim_rejilla", "real", "grabado"))
        ruta = ind.guardar(a.base)
        cuenta = {o: int((ind.origen == o).sum()) for o in np.unique(ind.origen)}
        print(f"{ruta}: {len(ind.h)} vistas {cuenta} · modelo {huella.nombre}")
    else:
        for nombre, r in evaluar(a.base, huella).items():
            print(f"{nombre:11s} {r}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
