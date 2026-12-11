#!/usr/bin/env python3
"""Mide y califica un mapa guardado: 2D del LIDAR, 3D de la cámara o unido.

    python3 comandos/medir_mapa.py mapa3d_20261211_141003      # uno (imprime el resultado en JSON)
    python3 comandos/medir_mapa.py --todos                     # todos los que no tengan medición
    python3 comandos/medir_mapa.py --todos --rehacer           # todos, aunque ya estén medidos

Medidas (en metros y m²; se guardan en <base>_info.json → "medicion"):
  area_libre_m2      piso que se sabe libre (lo vio el sensor o lo pisó el robot)
  area_obstaculos_m2 paredes, muebles y objetos de 8 cm a 1.5 m de alto (3D) o celdas ocupadas (2D)
  area_total_m2      huella del lugar: lo libre + lo ocupado, con los huecos chicos rellenos
  area_navegable_m2  lo que el robot alcanza a barrer desde la zona más grande donde cabe
                     (su centro a más de ancho/2 + 6 cm de todo obstáculo, como fronteras.py)
  largo_m, ancho_m   rectángulo girado más chico que contiene el lugar
  zonas              zonas libres separadas donde el robot cabe (> 1: hay pasos donde no cabe)
  cobertura          area_libre / area_total (cuánto del lugar se conoce de verdad)

Calificación (→ "calificacion"): nota 0–100 y semáforo (verde ≥ 70 Buena, amarillo ≥ 45 Regular,
rojo Mala; cada punto con su color) con los puntos que la explican y un consejo
para cada punto flojo. Los puntos que no aplican (p. ej. «recorridos conectados» en un mapa que no es
unido) no cuentan.

A un mapa 3D sin plano de navegación (_ruta.pgm/.yaml) se lo hace aquí, igual que unir_mapas.py: así
también se puede abrir en el simulador de la consola. Para eso necesita la nube (_cloud.ply).
No necesita ROS salvo para sacar el recorrido del .db (rtabmap-export, solo lee).
"""
import argparse
import glob
import json
import math
import os
import re
import sqlite3
import sys
import tempfile
import time

RAIZ = os.path.expanduser("~/Documents/ROS")
sys.path[:0] = [RAIZ, os.path.join(RAIZ, "vision")]
os.environ.setdefault("VISTA_SIN_GPU", "1")       # en la CPU: no compite con el mapeo ni con Cosmos

import cv2                                          # noqa: E402
import numpy as np                                  # noqa: E402

MAPAS_3D = os.environ.get("ROBOT_MAPAS_3D") or os.path.join(RAIZ, "mapas", "3d")
MAPAS_2D = os.environ.get("ROBOT_MAPAS_2D") or os.path.join(RAIZ, "mapas", "2d")
CONF = os.environ.get("ROBOT_CONF") or os.path.expanduser("~/.config/robot_delivery/robot.conf")
BASE_RE = re.compile(r"^mapa[23]d_\d{8}_\d{6}$")
CAMARA_ALCANCE_M = 3.5                             # la Astra mide bien hasta ~4 m
CAMARA_CAMPO_GRADOS = 58
MARGEN_ROBOT_M = 0.06                              # como fronteras.py
ZONA_MIN_M2 = 0.25
VERSION = 1


# ------------------------------------------------------------------ utilidades
def leer_conf_robot():
    """Ancho y largo del robot de robot.conf (m)."""
    d = {"ancho": 0.46, "largo": 0.34}
    try:
        with open(CONF, encoding="utf-8") as f:
            for linea in f:
                m = re.match(r"\s*ROBOT_(ANCHO|LARGO)\s*=\s*\"?([\d.]+)", linea)
                if m:
                    d[m.group(1).lower()] = float(m.group(2))
    except (OSError, ValueError):
        pass
    return d


def radio_robot():
    return leer_conf_robot()["ancho"] / 2 + MARGEN_ROBOT_M


def leer_json(ruta, defecto=None):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


def escribir_json(ruta, datos):
    tmp = ruta + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(datos, f, ensure_ascii=False, indent=2)
    os.replace(tmp, ruta)


def carpeta_de(base):
    return MAPAS_2D if base.startswith("mapa2d_") else MAPAS_3D


def puntos_ply(ruta):
    try:
        with open(ruta, "rb") as f:
            m = re.search(r"element vertex (\d+)", f.read(600).decode("ascii", "ignore"))
        return int(m.group(1)) if m else 0
    except OSError:
        return 0


# ------------------------------------------------------------------ grillas
def cargar_yaml_grilla(yaml):
    """Grilla de map_saver → (libre, obst) con la fila 0 en la y mínima, celda (m) y origen (x0, y0)."""
    with open(yaml, encoding="utf-8") as f:
        texto = f.read()
    img_nombre = re.search(r"^image:\s*(.+)$", texto, re.M).group(1).strip()
    res = float(re.search(r"^resolution:\s*([\d.eE+-]+)", texto, re.M).group(1))
    org = [float(v) for v in re.search(r"^origin:\s*\[([^\]]+)\]", texto, re.M).group(1).split(",")[:2]]
    negar = re.search(r"^negate:\s*1", texto, re.M) is not None
    m_libre = re.search(r"^free_thresh:\s*([\d.]+)", texto, re.M)
    m_ocup = re.search(r"^occupied_thresh:\s*([\d.]+)", texto, re.M)
    u_libre = min(float(m_libre.group(1)), 0.196) if m_libre else 0.196   # 205 (sin ver) = 0.196: nunca libre
    u_ocup = float(m_ocup.group(1)) if m_ocup else 0.65
    ruta_img = img_nombre if os.path.isabs(img_nombre) else os.path.join(os.path.dirname(yaml), img_nombre)
    img = cv2.imread(ruta_img, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise RuntimeError(f"No pude leer {os.path.basename(ruta_img)}.")
    p = img.astype(np.float32) / 255.0 if negar else (255.0 - img.astype(np.float32)) / 255.0
    p = np.flipud(p)
    return p < u_libre - 1e-6, p > u_ocup, res, org[0], org[1]


def plano_navegacion(libre, obst):
    """Grilla de ocupación en formato map_saver (0 = ocupado, 254 = libre, 205 = sin ver)."""
    img = np.full(obst.shape, 205, np.uint8)
    img[libre] = 254
    img[obst] = 0
    return np.flipud(img)                            # la fila 0 de la imagen es la de y máxima


def guardar_plano_navegacion(carpeta, base, libre, obst, c, x0, y0):
    cv2.imwrite(os.path.join(carpeta, base + "_ruta.pgm"), plano_navegacion(libre, obst))
    yaml = os.path.join(carpeta, base + "_ruta.yaml")
    with open(yaml + ".tmp", "w", encoding="utf-8") as f:
        f.write(f"image: {base}_ruta.pgm\nmode: trinary\nresolution: {c}\n"
                f"origin: [{x0:.4f}, {y0:.4f}, 0.0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    os.replace(yaml + ".tmp", yaml)


def rayos_vistos(obst, c, x0, y0, camino, rumbos, alcance=CAMARA_ALCANCE_M,
                 medio_campo=math.radians(CAMARA_CAMPO_GRADOS / 2)):
    """Piso visto libre desde las poses: rayos en el campo de la cámara hasta el primer obstáculo.

    La cámara casi no ve el piso, pero si mira 3 m por un pasillo sin chocar con nada de 8 cm a
    1.5 m de alto, ese tramo está libre (como Grid/RayTracing de RTAB-Map)."""
    h, w = obst.shape
    visto = np.zeros_like(obst)
    pasos = np.arange(0.0, alcance, c * 0.7)
    angs = np.linspace(-medio_campo, medio_campo, int(math.degrees(2 * medio_campo)) + 1)
    for (x, y, *_), r in zip(camino, rumbos):
        a = r + angs[:, None]                                       # rayos × pasos
        ix = np.floor((x + pasos * np.cos(a) - x0) / c).astype(np.int64)
        iy = np.floor((y + pasos * np.sin(a) - y0) / c).astype(np.int64)
        dentro = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        choca = np.zeros(ix.shape, bool)
        choca[dentro] = obst[iy[dentro], ix[dentro]]
        choca |= ~dentro
        antes = np.cumsum(choca, axis=1) == 0                      # hasta el primer obstáculo
        visto[iy[antes], ix[antes]] = True
    visto = cv2.morphologyEx(visto.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)).astype(bool)
    return visto & ~obst


def medir_grilla(libre, obst, c, radio=None):
    """Áreas, tamaño y zonas navegables de una grilla (libre/obst bool, celda c en m)."""
    radio = radio_robot() if radio is None else radio
    libre = libre & ~obst
    a = lambda m: round(float(np.count_nonzero(m)) * c * c, 2)  # noqa: E731
    conocido = (libre | obst).astype(np.uint8)
    k = max(3, int(round(0.30 / c)) | 1)                          # cierra rendijas de hasta ~30 cm
    huella = cv2.morphologyEx(conocido, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    contornos, _ = cv2.findContours(huella, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    relleno = np.zeros_like(huella)
    if contornos:
        cv2.drawContours(relleno, contornos, -1, 1, -1)
    huella = (relleno > 0) | (conocido > 0)
    largo = ancho = 0.0
    pts = cv2.findNonZero(huella.astype(np.uint8))
    if pts is not None and len(pts) >= 3:
        (_, _), (w_, h_), _ = cv2.minAreaRect(pts)
        largo, ancho = (max(w_, h_) + 1) * c, (min(w_, h_) + 1) * c
    # dónde cabe el centro del robot: libre y a más de `radio` de todo obstáculo
    dist = cv2.distanceTransform((~obst).astype(np.uint8), cv2.DIST_L2, 5) * c
    centro = (libre & (dist > radio)).astype(np.uint8)
    n, etiquetas, stats, _ = cv2.connectedComponentsWithStats(centro, connectivity=8)
    barridos = [(_barre(etiquetas == i, radio, c, libre), i) for i in range(1, n)
                if stats[i, cv2.CC_STAT_AREA] >= 4]          # motas de 1–3 celdas: ruido
    zonas = sum(1 for b, _ in barridos if b >= ZONA_MIN_M2)
    navegable = max((b for b, _ in barridos), default=0.0)
    area_libre, area_total = a(libre), a(huella)
    return {
        "celda_m": c, "radio_robot_m": round(radio, 3),
        "area_libre_m2": area_libre, "area_obstaculos_m2": a(obst), "area_total_m2": area_total,
        "area_navegable_m2": round(navegable, 2), "largo_m": round(largo, 2), "ancho_m": round(ancho, 2),
        "zonas": int(zonas), "cobertura": round(area_libre / area_total, 3) if area_total else 0.0,
    }


def _barre(mascara_centro, radio, c, libre):
    """Área (m²) que barre el robot moviendo su centro por la máscara."""
    k = max(1, int(round(radio / c)))
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
    barrido = cv2.dilate(mascara_centro.astype(np.uint8), ker) > 0
    return float(np.count_nonzero(barrido & libre)) * c * c


# ------------------------------------------------------------------ calificación
def _lineal(v, malo, bueno):
    """0 en `malo`, 1 en `bueno` (sirve en los dos sentidos)."""
    if v is None:
        return None
    t = (v - malo) / (bueno - malo)
    return max(0.0, min(1.0, t))


SEMAFORO_VERDE, SEMAFORO_AMARILLO = 70, 45        # nota mínima de cada color (como el semáforo del panel)
TEXTO_SEMAFORO = {"verde": "Buena", "amarillo": "Regular", "rojo": "Mala"}


def semaforo(valor, verde=SEMAFORO_VERDE / 100, amarillo=SEMAFORO_AMARILLO / 100):
    """Color del semáforo de un puntaje 0–1."""
    return "verde" if valor >= verde else "amarillo" if valor >= amarillo else "rojo"


def calificar(med, tipo, calidad=None, union=None, puntos=None, recorrido_m=None):
    """Nota 0–100 y semáforo a partir de las medidas. `tipo` = 2d, 3d o unido."""
    calidad = calidad or {}
    items = []

    def punto(clave, nombre, valor, peso, texto, consejo):
        if valor is None:
            return
        items.append({"clave": clave, "nombre": nombre, "puntaje": round(valor, 3), "peso": peso,
                      "valor": texto, "semaforo": semaforo(valor), "consejo": consejo if valor < 0.7 else ""})

    if tipo == "unido" and union:
        tot, con = union.get("recorridos") or 0, union.get("conectados") or 0
        punto("conexion", "Recorridos conectados", con / tot if tot else 0.0, 25, f"{con} de {tot}",
              "Hay recorridos sueltos: mapea de nuevo pasando por la zona que comparten, mirando "
              "paredes y muebles con detalle (no paredes lisas).")
        entre = union.get("cierres_entre_recorridos")
        if entre is not None and con >= 2:
            punto("entre", "Sitios reconocidos entre recorridos", _lineal(entre, 0, 3 * (con - 1)), 10,
                  f"{entre}", "Pocos sitios en común entre recorridos: la unión puede quedar torcida.")
    if tipo in ("3d", "unido"):
        cierres, err = calidad.get("cierres"), calidad.get("error_cierre_max_m")
        if cierres:
            punto("error", "Error al cerrar ciclos", _lineal(err, 0.60, 0.10), 15, f"{err:.2f} m máx.",
                  "Al volver a un sitio ya visto, el mapa se corrió mucho: paredes dobles o torcidas. "
                  "Maneja más despacio y gira con calma.")
        elif cierres is not None:
            punto("error", "Error al cerrar ciclos", 0.5, 15, "sin comprobar",
                  "No volvió a ningún sitio ya visto: no se puede comprobar que el mapa no se torció. "
                  "Termina el recorrido donde empezó.")
        if puntos is not None and med.get("area_total_m2"):
            dens = puntos / max(med["area_total_m2"], 0.5)
            punto("densidad", "Detalle de la nube 3D", _lineal(dens, 1000, 8000), 10, f"{dens:,.0f} puntos/m²".replace(",", "."),
                  "Nube pobre: recorre más lento y con buena luz, mirando a 1–3 m de las cosas.")
    punto("cobertura", "Piso conocido", _lineal(med.get("cobertura"), 0.15, 0.60), 20,
          f"{round(100 * med.get('cobertura', 0))} % del lugar",
          "Mucho del lugar está sin ver: recorre las zonas grises del plano, con la cámara hacia el piso libre.")
    libre = med.get("area_libre_m2") or 0
    nav = med.get("area_navegable_m2") or 0
    v = _lineal(nav / libre if libre else 0, 0.20, 0.70)
    if v is not None and med.get("zonas", 0) > 1:
        v *= 0.85
    punto("navegable", "Navegable para el robot", v, 20,
          f"{nav:.1f} m² de {libre:.1f} m²" + (f" · {med['zonas']} zonas" if med.get("zonas", 0) > 1 else ""),
          "El robot no cabe en buena parte del piso libre, o quedó partido en zonas sueltas: "
          "revisa los pasos angostos en el mapa de calor.")
    punto("tamano", "Área útil", _lineal(libre, 1.0, 10.0), 5, f"{libre:.1f} m²",
          "Mapa muy chico para repartir: recorre más del lugar.")
    if recorrido_m is not None:
        punto("recorrido", "Recorrido", _lineal(recorrido_m, 1.0, 8.0), 5, f"{recorrido_m:.1f} m",
              "Recorrido muy corto.")
    peso = sum(i["peso"] for i in items)
    nota = round(100 * sum(i["puntaje"] * i["peso"] for i in items) / peso) if peso else 0
    # como el semáforo de siempre: verde solo si no hay nada grave (un punto importante en rojo o un
    # mapa unido con recorridos sueltos lo deja, como mucho, en amarillo)
    graves = [i["nombre"] for i in items if i["peso"] >= 15 and i["semaforo"] == "rojo"]
    if any(i["clave"] == "error" and i["valor"] == "sin comprobar" for i in items):
        graves.append("Sin ciclos cerrados")        # como antes: sin cierre de ciclo no hay verde
    if tipo == "unido" and union and (union.get("conectados") or 0) < (union.get("recorridos") or 0):
        graves.append("Recorridos conectados")
    if graves and nota >= SEMAFORO_VERDE:
        nota = SEMAFORO_VERDE - 1
    color = semaforo(nota / 100)
    return {"nota": nota, "semaforo": color, "texto": TEXTO_SEMAFORO[color], "puntos": items, "graves": graves,
            "t": time.time(), "version": VERSION}


# ------------------------------------------------------------------ recorrido y sesiones de un .db
def leer_poses(ruta):
    """Poses de rtabmap-export (timestamp x y z qx qy qz qw id) → [(x, y, z, id)], [rumbo rad]."""
    camino, rumbos = [], []
    with open(ruta, encoding="utf-8") as f:
        for linea in f:
            p = linea.split()
            if len(p) >= 8 and not linea.startswith("#"):
                nid = int(float(p[8])) if len(p) >= 9 else -1
                camino.append((float(p[1]), float(p[2]), float(p[3]), nid))
                qx, qy, qz, qw = (float(v) for v in p[4:8])
                rumbos.append(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    return camino, rumbos


def exportar_poses(db):
    """Recorrido optimizado del .db con rtabmap-export (--opt 2: el grafo que guardó RTAB-Map; si no
    hay, lo optimiza). Solo lee el .db."""
    import slam_control_panel as P
    with tempfile.TemporaryDirectory(prefix="medir_") as tmp:
        proc = P.run_shell(f'rtabmap-export --opt 2 --poses --output_dir "{tmp}" --output poses "{db}"', new_group=False)
        proc.communicate(timeout=120)
        ruta = os.path.join(tmp, "poses_poses.txt")
        if not os.path.exists(ruta):
            cands = glob.glob(os.path.join(tmp, "*poses*.txt"))
            ruta = cands[0] if cands else None
        return leer_poses(ruta) if ruta else ([], [])


def largo_camino(camino, sesion_de_nodo=None):
    """Largo del recorrido; con `sesion_de_nodo` ({id: map_id}) no suma el salto entre recorridos."""
    s = sesion_de_nodo or {}
    return round(sum(math.dist(p[:2], q[:2]) for p, q in zip(camino, camino[1:])
                     if s.get(p[3]) == s.get(q[3])), 2)


def sesion_de_nodos(db):
    """{id de nodo: map_id} de un .db de RTAB-Map (cada map_id es un recorrido)."""
    try:
        con = _db_ro(db)
        d = dict(con.execute("SELECT id, map_id FROM Node"))
        con.close()
        return d
    except sqlite3.Error:
        return {}


def _db_ro(ruta):
    return sqlite3.connect(f"file:{ruta}?mode=ro", uri=True)


def sesiones_union(db, fuentes, ids_mapa):
    """Qué recorrido (sesión de RTAB-Map) salió de cada mapa de origen y si quedó en el mapa unido.

    fuentes = [(base, ruta .db, nombre)]; ids_mapa = ids de los nodos del grafo exportado (el mapa
    unido de verdad). Devuelve (lista por fuente, enlaces entre sesiones {(a, b): n})."""
    con = _db_ro(db)
    nodos = {i: (m, s) for i, m, s in con.execute("SELECT id, map_id, stamp FROM Node")}
    enlaces = list(con.execute("SELECT from_id, to_id, type FROM Link"))
    con.close()
    # rango de tiempos de cada mapa de origen → a qué map_id corresponde
    rangos = []
    for base, ruta, nombre in fuentes:
        try:
            c = _db_ro(ruta)
            s0, s1, n = c.execute("SELECT MIN(stamp), MAX(stamp), COUNT(*) FROM Node").fetchone()
            c.close()
        except sqlite3.Error:
            s0 = s1 = None
            n = 0
        rangos.append((base, nombre, s0, s1, n))
    por_mapa = {}
    for i, (m, s) in nodos.items():
        por_mapa.setdefault(m, []).append(s)
    sesion_de = {}
    for m, stamps in por_mapa.items():
        med = sorted(stamps)[len(stamps) // 2]
        for base, _, s0, s1, _ in rangos:
            if s0 is not None and s0 - 0.5 <= med <= s1 + 0.5:
                sesion_de[base] = m
                break
    entre = {}
    for a, b, _ in enlaces:
        if a in nodos and b in nodos and nodos[a][0] != nodos[b][0]:
            k = tuple(sorted((nodos[a][0], nodos[b][0])))
            entre[k] = entre.get(k, 0) + 1
    en_mapa = {}
    for i in ids_mapa:
        if i in nodos:
            en_mapa[nodos[i][0]] = en_mapa.get(nodos[i][0], 0) + 1
    salida = []
    for base, nombre, _, _, n_origen in rangos:
        m = sesion_de.get(base)
        salida.append({
            "base": base, "nombre": nombre, "sesion": m,
            "nodos": len(por_mapa.get(m, [])) if m is not None else 0,
            "nodos_en_mapa": en_mapa.get(m, 0) if m is not None else 0,
            "conectado": m is not None and en_mapa.get(m, 0) > 0,
            "enlaces": sum(v for k, v in entre.items() if m in k) if m is not None else 0,
            "motivo": "" if m is not None else ("sin fotos clave" if not n_origen else "RTAB-Map no lo usó"),
        })
    return salida, entre


def aporte_sesiones(sesiones, camino, rumbos, nodos_mapa, obst, libre, c, x0, y0):
    """Por recorrido conectado: piso que vio (m²), piso que solo vio él y % que comparte con los demás."""
    vistos = {}
    for s in sesiones:
        if not s["conectado"]:
            continue
        idx = [k for k, p in enumerate(camino) if nodos_mapa.get(p[3]) == s["sesion"]]
        if idx:
            vistos[s["base"]] = rayos_vistos(obst, c, x0, y0, [camino[k] for k in idx], [rumbos[k] for k in idx]) & libre
    for s in sesiones:
        v = vistos.get(s["base"])
        if v is None:
            continue
        otros = np.zeros_like(v)
        for b, w in vistos.items():
            if b != s["base"]:
                otros |= w
        n = int(np.count_nonzero(v))
        s["visto_m2"] = round(n * c * c, 2)
        s["solo_el_m2"] = round(int(np.count_nonzero(v & ~otros)) * c * c, 2)
        s["comparte_pct"] = round(100 * int(np.count_nonzero(v & otros)) / n) if n else 0
        s["recorrido_m"] = largo_camino([p for p in camino if nodos_mapa.get(p[3]) == s["sesion"]])


# ------------------------------------------------------------------ medir un mapa guardado
def grilla_3d(carpeta, base, camino, rumbos, rehacer=False):
    """(libre, obst, c, x0, y0) de un mapa 3D: del _ruta.yaml si está; si no, de la nube (y lo guarda)."""
    yaml = os.path.join(carpeta, base + "_ruta.yaml")
    if os.path.exists(yaml) and not rehacer:
        return cargar_yaml_grilla(yaml)
    ply = os.path.join(carpeta, base + "_cloud.ply")
    if not os.path.exists(ply):
        raise RuntimeError("Este mapa 3D no tiene nube guardada (_cloud.ply): no se puede medir el piso.")
    import vista_mapa as vm
    xyz, rgb = vm.cargar_ply(ply)
    escena = vm.Escena(xyz, rgb, separacion=0.05, camino=[p[:3] for p in camino], limpiar_ruido=False)
    cal = escena.calor()
    c, x0, y0, obst = cal["celda"], cal["x0"], cal["y0"], cal["obst"]
    libre = (cal["libre"] | rayos_vistos(obst, c, x0, y0, camino, rumbos)) & ~obst
    guardar_plano_navegacion(carpeta, base, libre, obst, c, x0, y0)
    return libre, obst, c, x0, y0


def medir(base, rehacer=False, escribir=True):
    if not BASE_RE.match(base or ""):
        raise RuntimeError("Nombre de mapa inválido.")
    carpeta = carpeta_de(base)
    ruta_info = os.path.join(carpeta, base + "_info.json")
    info = leer_json(ruta_info, None)
    if info is None:
        raise RuntimeError("Ese mapa no existe.")
    if base.startswith("mapa2d_"):
        yaml = os.path.join(carpeta, base + ".yaml")
        if not os.path.exists(yaml):
            raise RuntimeError("Falta la grilla del mapa 2D (.yaml).")
        libre, obst, c, _, _ = cargar_yaml_grilla(yaml)
        med = medir_grilla(libre, obst, c)
        c2 = info.get("calidad2d") or {}
        cal = calificar(med, "2d", recorrido_m=c2.get("recorrido_m"))
        med["recorrido_m"] = c2.get("recorrido_m")
    else:
        db = os.path.join(carpeta, base + ".db")
        if not os.path.exists(db):
            raise RuntimeError("Falta la base de datos del mapa 3D (.db).")
        camino, rumbos = exportar_poses(db)
        libre, obst, c, x0, y0 = grilla_3d(carpeta, base, camino, rumbos, rehacer)
        med = medir_grilla(libre, obst, c)
        med["recorrido_m"] = largo_camino(camino, sesion_de_nodos(db))
        tipo = "unido" if info.get("tipo") == "unido" else "3d"
        cal = calificar(med, tipo, calidad=info.get("calidad"), union=info.get("union"),
                        puntos=puntos_ply(os.path.join(carpeta, base + "_cloud.ply")),
                        recorrido_m=med["recorrido_m"])
        info.setdefault("ruta", {})
        info["ruta"].update({"yaml": base + "_ruta.yaml", "celda_m": c, "area_libre_m2": med["area_libre_m2"],
                             "recorrido_m": med["recorrido_m"]})
    med["t"] = time.time()
    med["version"] = VERSION
    if escribir:
        info = leer_json(ruta_info, info) | {k: info[k] for k in ("ruta",) if k in info}
        info["medicion"], info["calificacion"] = med, cal
        escribir_json(ruta_info, info)
    return {"base": base, "medicion": med, "calificacion": cal}


def todos():
    rutas = (glob.glob(os.path.join(MAPAS_3D, "mapa3d_*_info.json"))
             + glob.glob(os.path.join(MAPAS_2D, "mapa2d_*_info.json")))
    return sorted(os.path.basename(r)[:-len("_info.json")] for r in rutas)


def main():
    ap = argparse.ArgumentParser(description="Mide el área y califica mapas guardados.")
    ap.add_argument("bases", nargs="*")
    ap.add_argument("--todos", action="store_true", help="todos los mapas (los ya medidos, solo con --rehacer)")
    ap.add_argument("--rehacer", action="store_true", help="vuelve a medir y rehace el plano de navegación 3D")
    a = ap.parse_args()
    bases = todos() if a.todos else a.bases
    if not bases:
        ap.error("di qué mapa medir o usa --todos")
    codigo = 0
    for b in bases:
        if a.todos and not a.rehacer:
            i = leer_json(os.path.join(carpeta_de(b), b + "_info.json"), {}) or {}
            if (i.get("medicion") or {}).get("version") == VERSION:
                continue
        try:
            r = medir(b, rehacer=a.rehacer)
            if a.todos:
                m, q = r["medicion"], r["calificacion"]
                print(f"{b}: {q['semaforo'].upper()} {q['nota']}/100 · libre {m['area_libre_m2']} m² · "
                      f"navegable {m['area_navegable_m2']} m² · total {m['area_total_m2']} m²", flush=True)
            else:
                print(json.dumps(dict(r, ok=True), ensure_ascii=False))
        except Exception as e:  # noqa: BLE001
            codigo = 1
            if a.todos:
                print(f"{b}: no se pudo medir: {e}", flush=True)
            else:
                print(json.dumps({"ok": False, "base": b, "error": str(e)[:300]}, ensure_ascii=False))
    return codigo


if __name__ == "__main__":
    sys.exit(main())
