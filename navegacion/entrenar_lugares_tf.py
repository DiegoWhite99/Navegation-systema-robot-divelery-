#!/usr/bin/env python3
"""Fase 3 (implementación nueva, para la Jetson Thor) · Entrena la red de lugares con TensorFlow.

NO corre en la Orin (no tiene TensorFlow y la RAM no alcanza): se copia datasets/lugares/ a la Thor
(o a un PC con GPU), se entrena ahí y el resultado vuelve como vision/modelos/lugares.onnx, que la
Orin ejecuta con onnxruntime (lugares_red.Huella lo usa solo si el archivo existe).

Qué aprende: una huella por vista de profundidad tal que dos vistas del mismo lugar (a menos de
--pos-m y --ang grados) queden cerca y las de lugares distintos lejos (pérdida triplete con el
negativo más difícil del lote, «batch-hard»). Mezcla datos de los dos mundos:
  sim_azar     vistas simuladas con randomización (lugares_sim.py azar): la mayor parte
  sim_rejilla  vistas simuladas limpias
  real/grabado cuadros reales del robot (lugares_datos.py, grabador_lugares.py): pocos, pero son
               los que enseñan cómo se ve de verdad; también se ensucian un poco al entrenar
Validación = lo mismo que `lugares_red.py evaluar`: los cuadros reales de cada mapa contra su
rejilla simulada (acierto a < 1 m y < 45°). Si no mejora a geom-v1, no conviene instalar el modelo.

Contrato del ONNX (no cambiarlo sin cambiar lugares_red.Huella): entrada «prof» float32
(N, 120, 160, 1) = profundidad en m / 6 (0 = sin lectura); salida float32 (N, D) de norma 1.

Uso (en la Thor, con tensorflow y tf2onnx):
  python3 entrenar_lugares_tf.py --datos datasets/lugares [--mapas mapa3d_A,mapa3d_B] [--epocas 30]
          [--salida modelos_lugares/]   -> lugares.onnx + lugares.keras + informe.json
"""
import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np

H, W, PROF_MAX = 120, 160, 6.0


def cargar(datos, mapas):
    """-> dict por mapa: {origen: (prof float32 N×H×W×1, pose N×5)}."""
    salida = {}
    for carpeta in sorted(glob.glob(os.path.join(datos, "mapa3d_*"))):
        base = os.path.basename(carpeta)
        if mapas and base not in mapas:
            continue
        for c in sorted(glob.glob(os.path.join(carpeta, "*", "datos.npz"))):
            man = json.load(open(os.path.join(os.path.dirname(c), "manifiesto.json"), encoding="utf-8"))
            origen = "sim_" + man.get("tipo", "") if man.get("origen") == "sim" else man.get("origen")
            if origen == "real" and not man.get("apto", True):
                continue
            d = np.load(c)
            prof = (d["prof"].astype(np.float32) / 1000.0 / PROF_MAX)[..., None]
            salida.setdefault(base, {}).setdefault(origen, []).append((prof, d["pose"].astype(np.float32)))
    for base in salida:
        for origen, partes in salida[base].items():
            salida[base][origen] = (np.concatenate([p for p, _ in partes]), np.concatenate([q for _, q in partes]))
    return salida


def etiquetas_lugar(pose, pos_m, ang):
    """Lugar discreto de cada vista: celda de pos_m x sector de ang grados (para formar lotes)."""
    cx = np.floor(pose[:, 0] / pos_m).astype(np.int64)
    cy = np.floor(pose[:, 1] / pos_m).astype(np.int64)
    sec = np.floor(((pose[:, 3] + 180.0) % 360.0) / ang).astype(np.int64)
    return (cx * 100003 + cy) * 37 + sec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--datos", default="datasets/lugares")
    ap.add_argument("--mapas", default="")
    ap.add_argument("--epocas", type=int, default=30)
    ap.add_argument("--lote", type=int, default=128)
    ap.add_argument("--dim", type=int, default=256)
    ap.add_argument("--pos-m", type=float, default=0.5)
    ap.add_argument("--ang", type=float, default=20.0)
    ap.add_argument("--margen", type=float, default=0.3)
    ap.add_argument("--salida", default="modelos_lugares")
    a = ap.parse_args()

    import tensorflow as tf          # aquí y no arriba: el archivo se puede revisar sin TensorFlow
    datos = cargar(a.datos, set(filter(None, a.mapas.split(","))))
    if not datos:
        print("✗ sin datos: copia datasets/lugares/ del robot")
        return 1

    # ---------------- entrenamiento: todo lo de todos los mapas, la etiqueta incluye el mapa
    X, P, Y = [], [], []
    for i, (base, por_origen) in enumerate(sorted(datos.items())):
        for origen in ("sim_azar", "sim_rejilla", "real", "grabado"):
            if origen in por_origen:
                x, p = por_origen[origen]
                X.append(x)
                P.append(p)
                Y.append(etiquetas_lugar(p, a.pos_m, a.ang) * 1009 + i)
    X, P, Y = np.concatenate(X), np.concatenate(P), np.concatenate(Y)
    _, Y = np.unique(Y, return_inverse=True)
    print(f"{len(X)} vistas de {len(datos)} mapas · {Y.max() + 1} lugares")

    def ensuciar(x):
        ruido = tf.random.normal(tf.shape(x)) * 0.004 * tf.square(x * PROF_MAX) / PROF_MAX
        huecos = tf.cast(tf.random.uniform(tf.shape(x)) > tf.random.uniform([], 0.0, 0.08), x.dtype)
        x = tf.where(x > 0, x + ruido, x) * huecos
        return tf.clip_by_value(x, 0.0, 1.0)

    def lotes():
        """Lotes con 4 vistas de cada lugar (el triplete necesita positivos en el lote)."""
        por_lugar = {}
        for i, y in enumerate(Y):
            por_lugar.setdefault(int(y), []).append(i)
        lugares = [l for l, v in por_lugar.items() if len(v) >= 2]
        rng = np.random.default_rng(0)
        while True:
            elegidos = rng.choice(lugares, a.lote // 4, replace=False)
            idx = np.concatenate([rng.choice(por_lugar[l], 4, replace=True) for l in elegidos])
            yield X[idx], Y[idx].astype(np.int32)

    entrada = tf.keras.Input((H, W, 1), name="prof")
    x = entrada
    for f in (32, 64, 96, 128, 192):
        x = tf.keras.layers.Conv2D(f, 3, padding="same", use_bias=False)(x)
        x = tf.keras.layers.BatchNormalization()(x)
        x = tf.keras.layers.ReLU()(x)
        x = tf.keras.layers.Conv2D(f, 3, strides=2, padding="same", use_bias=False)(x)
        x = tf.keras.layers.BatchNormalization()(x)
        x = tf.keras.layers.ReLU()(x)
    x = tf.keras.layers.GlobalAveragePooling2D()(x)
    x = tf.keras.layers.Dense(a.dim)(x)
    salida = tf.keras.layers.UnitNormalization(name="huella")(x)
    modelo = tf.keras.Model(entrada, salida)
    opt = tf.keras.optimizers.Adam(1e-3)

    @tf.function
    def paso(xb, yb):
        xb = ensuciar(xb)
        with tf.GradientTape() as cinta:
            h = modelo(xb, training=True)
            d = 2.0 - 2.0 * tf.matmul(h, h, transpose_b=True)          # distancia² (norma 1)
            mismo = tf.equal(yb[:, None], yb[None, :])
            diag = tf.eye(tf.shape(yb)[0], dtype=tf.bool)
            pos = tf.reduce_max(tf.where(mismo & ~diag, d, -1.0), axis=1)
            neg = tf.reduce_min(tf.where(mismo, 1e9, d), axis=1)
            perdida = tf.reduce_mean(tf.nn.relu(pos - neg + a.margen))
        g = cinta.gradient(perdida, modelo.trainable_variables)
        opt.apply_gradients(zip(g, modelo.trainable_variables))
        return perdida

    def validar():
        """Cuadros reales contra la rejilla simulada de su mapa (como lugares_red.py evaluar)."""
        aciertos, total = 0, 0
        for base, por_origen in datos.items():
            if "real" not in por_origen or "sim_rejilla" not in por_origen:
                continue
            xr, pr = por_origen["real"]
            xs, ps = por_origen["sim_rejilla"]
            hs = modelo.predict(xs, batch_size=256, verbose=0)
            hr = modelo.predict(xr, batch_size=256, verbose=0)
            mejor = np.argmax(hr @ hs.T, axis=1)
            d = np.hypot(ps[mejor, 0] - pr[:, 0], ps[mejor, 1] - pr[:, 1])
            ang = np.abs((ps[mejor, 3] - pr[:, 3] + 180) % 360 - 180)
            aciertos += int(((d < 1.0) & (ang < 45)).sum())
            total += len(pr)
        return aciertos / total * 100 if total else None

    gen = lotes()
    pasos = max(50, len(X) // a.lote)
    historia = []
    os.makedirs(a.salida, exist_ok=True)
    mejor_val = -1.0
    for ep in range(a.epocas):
        t0 = time.time()
        perdidas = [float(paso(*map(tf.constant, next(gen)))) for _ in range(pasos)]
        val = validar()
        historia.append({"epoca": ep + 1, "perdida": float(np.mean(perdidas)), "sim_a_real_%": val,
                         "s": round(time.time() - t0, 1)})
        print(historia[-1])
        if val is None or val > mejor_val:
            mejor_val = -1.0 if val is None else val
            modelo.save(os.path.join(a.salida, "lugares.keras"))

    modelo = tf.keras.models.load_model(os.path.join(a.salida, "lugares.keras"))
    import tf2onnx
    firma = (tf.TensorSpec((None, H, W, 1), tf.float32, name="prof"),)
    tf2onnx.convert.from_keras(modelo, input_signature=firma, opset=17,
                               output_path=os.path.join(a.salida, "lugares.onnx"))
    with open(os.path.join(a.salida, "informe.json"), "w", encoding="utf-8") as f:
        json.dump({"mapas": sorted(datos), "vistas": int(len(X)), "lugares": int(Y.max() + 1),
                   "mejor_sim_a_real_%": mejor_val, "historia": historia, "args": vars(a),
                   "contrato": "entrada prof (N,120,160,1) m/6; salida (N,D) norma 1"}, f, indent=2)
    print(f"Listo: {a.salida}/lugares.onnx (mejor validación sim → real: {mejor_val:.1f} %). "
          "Cópialo a vision/modelos/lugares.onnx en la Orin y reconstruye los índices "
          "(lugares_red.py indexar <base>).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
