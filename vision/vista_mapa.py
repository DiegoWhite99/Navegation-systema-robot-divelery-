#!/usr/bin/env python3
"""Renderizador de mapas 3D a imagen (2D detallado y 2.5D desde cualquier ángulo).

Dibuja la nube de puntos de RTAB-Map con sus colores reales, sin OpenGL (numpy + OpenCV),
para que se vea igual de bien en la Orin y en un PC conectado por "ssh -Y" (solo viaja una
imagen, no gráficos 3D).

Vista = (yaw, pitch):
  yaw    hacia dónde se MIRA, en grados, en el marco del mapa (0 = hacia adelante, como el
         robot al empezar; 90 = hacia su izquierda; -90 = derecha; 180 = atrás).
  pitch  inclinación hacia abajo: 90 = desde arriba (plano 2D), 35 = 2.5D, 15 = casi de frente.
La vista desde arriba con yaw=90 deja x a la derecha e y hacia arriba (la del plano clásico).

Detalle y nitidez:
  - z-buffer por punto + relleno que respeta la oclusión (lo de atrás no se cuela por los huecos)
  - sombreado tipo "eye-dome lighting": bordes y escalones de altura marcados
  - en vistas inclinadas las paredes se recortan a CORTE_ALTURA (vista de "casa de muñecas")
  - cuadrícula en metros, regla de escala, recorrido, lugares marcados y objetos detectados

Uso como programa (prueba):  python3 vista_mapa.py mapa_cloud.ply salida_prefijo
"""
import math
import os
import sys

import cv2
import numpy as np

# GPU (CUDA con CuPy). Los encabezados de CUDA vienen del paquete pip nvidia-cuda-runtime.
_CU13 = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     ".venv/lib/python3.12/site-packages/nvidia/cu13")
if os.path.isdir(_CU13):
    os.environ.setdefault("CUDA_PATH", _CU13)
try:
    if os.environ.get("VISTA_SIN_GPU") == "1":   # a pedido (p. ej. el plano en vivo 2D): sin CuPy
        raise ImportError("VISTA_SIN_GPU=1")       # ni contexto CUDA, unos cientos de MB menos
    import cupy as cp
    cp.zeros(1).sum()                  # que de verdad funcione (compila un kernel)
    GPU = True
except Exception:  # noqa: BLE001  (sin CuPy o sin GPU: se dibuja en la CPU)
    cp = None
    GPU = False

FUENTE = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FUENTE_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONDO = (12, 16, 22)            # RGB
LIBRE = (40, 58, 78)            # piso libre del mapa de ocupación
REJILLA = (52, 66, 84)
REJILLA_M = (78, 96, 120)
CAMINO = (46, 230, 197)
LUGAR = (242, 162, 41)
TEXTO = (221, 227, 234)
TENUE = (139, 151, 166)
CORTE_ALTURA = 1.35             # m sobre el piso: en vistas inclinadas, más arriba no se dibuja
TECHO_ARRIBA = 1.9              # m sobre el piso: en la vista de arriba se quita el techo
COLOR_OBJETO = {"persona": (229, 83, 75), "silla": (97, 153, 209), "mesa comedor": (168, 199, 97),
                "sofá": (168, 199, 97), "monitor": (66, 189, 194), "tv": (66, 189, 194),
                "portátil": (66, 189, 194), "botella": (242, 143, 41)}

# Mapa de calor de distancias (para navegar sin chocar)
ANCHO_ROBOT = 0.50              # m (ajustar con la medida real del robot)
MARGEN_SEGURO = 0.15            # m extra a cada lado para pasar tranquilo
OBST_MIN, OBST_MAX = 0.08, 1.50 # m sobre el piso: lo que está en ese rango estorba al robot
CELDA_CALOR = 0.04              # m por celda del análisis
PASO_ANGOSTO = 1.10             # m: pasos más angostos que esto se miden y se rotulan
# Mapas solo del LIDAR (2D): las celdas ocupadas se dibujan como paredes bajas de este color
COLOR_OBST_2D = (232, 236, 244)
LIBRE_2D = (44, 74, 104)         # piso libre del mapa del LIDAR visto desde arriba (_grilla_arriba)
ALTURAS_PARED_2D = tuple(0.02 + 0.04 * i for i in range(8))   # m: capas de 2 a 30 cm

VISTAS = {   # nombre -> (yaw, pitch)
    "ARRIBA": (90.0, 90.0), "FRENTE": (0.0, 18.0), "DERECHA": (-90.0, 18.0),
    "ATRÁS": (180.0, 18.0), "IZQUIERDA": (90.0, 18.0), "2.5D": (45.0, 38.0),
}

_fuentes = {}


def fuente(tam, negrita=False):
    from PIL import ImageFont
    clave = (tam, negrita)
    if clave not in _fuentes:
        try:
            _fuentes[clave] = ImageFont.truetype(FUENTE_B if negrita else FUENTE, tam)
        except OSError:
            _fuentes[clave] = ImageFont.load_default()
    return _fuentes[clave]


# ------------------------------------------------------------------ datos
def cargar_ply(ruta):
    """PLY binario (el que exporta rtabmap-export) -> (xyz float32 Nx3, rgb uint8 Nx3)."""
    tipos = {"float": "<f4", "float32": "<f4", "double": "<f8", "uchar": "u1", "uint8": "u1",
             "char": "i1", "int": "<i4", "uint": "<u4", "short": "<i2", "ushort": "<u2"}
    with open(ruta, "rb") as f:
        if f.readline().strip() != b"ply":
            raise ValueError("no es un PLY")
        props, n, en_vertices, formato = [], 0, False, ""
        while True:
            linea = f.readline().decode("ascii", "replace").strip()
            if linea.startswith("format"):
                formato = linea.split()[1]
            elif linea.startswith("element"):
                _, nombre, cant = linea.split()
                en_vertices = nombre == "vertex"
                if en_vertices:
                    n = int(cant)
            elif linea.startswith("property") and en_vertices:
                partes = linea.split()
                if partes[1] == "list":
                    raise ValueError("PLY con listas en los vértices")
                props.append((partes[2], tipos[partes[1]]))
            elif linea == "end_header":
                break
        if formato != "binary_little_endian":
            raise ValueError(f"formato PLY no soportado: {formato}")
        datos = np.fromfile(f, dtype=np.dtype(props), count=n)
    xyz = np.stack([datos["x"], datos["y"], datos["z"]], axis=1).astype(np.float32)
    nombres = datos.dtype.names
    if all(c in nombres for c in ("red", "green", "blue")):
        rgb = np.stack([datos["red"], datos["green"], datos["blue"]], axis=1).astype(np.uint8)
    else:
        rgb = np.full((n, 3), 180, np.uint8)
    ok = np.isfinite(xyz).all(axis=1)
    return xyz[ok], rgb[ok]


def limpiar(xyz, rgb, voxel=0.05, minimo=4):
    """Quita puntos sueltos (ruido que flota): se quedan los voxeles de 5 cm con >= 4 puntos."""
    if len(xyz) < 1000:
        return xyz, rgb
    k = np.floor(xyz / voxel).astype(np.int64)
    k -= k.min(axis=0)
    dims = k.max(axis=0) + 1
    clave = (k[:, 0] * dims[1] + k[:, 1]) * dims[2] + k[:, 2]
    _, inv, cuenta = np.unique(clave, return_inverse=True, return_counts=True)
    ok = cuenta[inv] >= minimo
    return xyz[ok], rgb[ok]


def cargar_mapa_2d(ruta_yaml):
    """Mapa 2D de map_saver (.yaml + .pgm) -> grid (array int16 HxW, res, ox, oy) con la
    convención de ROS: 100 ocupado, 0 libre, -1 desconocido; la fila 0 es la de abajo."""
    conf = {}
    with open(ruta_yaml, encoding="utf-8") as f:
        for linea in f:
            if ":" in linea:
                k, v = linea.split(":", 1)
                conf[k.strip()] = v.strip()
    ruta_img = conf.get("image", "")
    if not os.path.isabs(ruta_img):
        ruta_img = os.path.join(os.path.dirname(os.path.abspath(ruta_yaml)), ruta_img)
    img = cv2.imread(ruta_img, cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise FileNotFoundError(f"no pude leer la imagen del mapa 2D ({ruta_img})")
    res = float(conf.get("resolution", 0.05))
    origen = [float(t) for t in conf.get("origin", "[0, 0, 0]").strip("[]").split(",")]
    p = (255.0 - img.astype(np.float32)) / 255.0
    if conf.get("negate", "0").lower() not in ("0", "false"):
        p = 1.0 - p
    g = np.full(img.shape, -1, np.int16)
    g[p > float(conf.get("occupied_thresh", 0.65))] = 100
    g[p < float(conf.get("free_thresh", 0.196))] = 0
    return np.ascontiguousarray(g[::-1]), res, origen[0], origen[1]


def _rampa(valores, paradas):
    """Interpola colores: paradas = [(valor, (r, g, b)), ...] ordenadas."""
    v = np.asarray(valores, np.float32)
    xs = np.array([p[0] for p in paradas], np.float32)
    out = np.empty((v.size, 3), np.float32)
    for i in range(3):
        out[:, i] = np.interp(v, xs, np.array([p[1][i] for p in paradas], np.float32))
    return out.astype(np.uint8)


def paradas_distancia():
    r = ANCHO_ROBOT / 2
    return [(0.0, (190, 30, 45)), (r, (229, 83, 75)), (r + 0.001, (242, 143, 41)),
            (r + MARGEN_SEGURO, (240, 200, 60)), (r + MARGEN_SEGURO + 0.25, (120, 200, 90)),
            (r + 1.2, (40, 150, 120))]


def color_distancia(d):
    """Piso: rojo = el robot no cabe/choca · naranja/amarillo = justo · verde = libre."""
    return _rampa(d, paradas_distancia())


PARADAS_ALTURA = [(0.0, (70, 110, 210)), (0.4, (120, 90, 220)), (0.9, (200, 90, 210)),
                  (1.5, (245, 235, 250))]


def color_altura(z):
    """Obstáculos: azul = bajo · violeta = medio (mesas) · blanco = alto (paredes)."""
    return _rampa(z, PARADAS_ALTURA)


class Escena:
    """Nube + datos del mapa, lista para dibujar desde cualquier ángulo."""

    def __init__(self, xyz, rgb, separacion=0.02, grid=None, camino=None, lugares=None,
                 objetos=None, pose=None, limpiar_ruido=True):
        xyz, rgb = np.asarray(xyz, np.float32), np.asarray(rgb, np.uint8)
        self.xyz, self.rgb = limpiar(xyz, rgb) if limpiar_ruido else (xyz, rgb)
        self.separacion = separacion           # m entre puntos de la nube (para el relleno)
        self.grid = grid                       # (array int, res, ox, oy) o None
        self.camino = camino or []             # [(x, y, z)]
        self.lugares = lugares or []           # [{"nombre", "x", "y"}]
        self.objetos = objetos or []           # [{"clase", "x", "y", "z"}]
        self.pose = pose                       # {"x","y","yaw"} o None
        z = self.xyz[:, 2] if len(self.xyz) else np.zeros(1, np.float32)
        self.z_piso = float(np.percentile(z, 1.5)) if len(self.xyz) else 0.0
        if len(self.xyz):
            self.min = self.xyz.min(axis=0)
            self.max = self.xyz.max(axis=0)
        else:
            self.min = self.max = np.zeros(3, np.float32)
        # Solo el mapa del LIDAR (sin nube): el encuadre sale de las celdas conocidas
        self.es_2d = len(self.xyz) == 0 and grid is not None
        if self.es_2d:
            g, r, gx, gy = grid
            fl, co = np.nonzero(g >= 0)
            if fl.size:
                self.min = np.array([gx + co.min() * r, gy + fl.min() * r, 0.0], np.float32)
                self.max = np.array([gx + (co.max() + 1) * r, gy + (fl.max() + 1) * r,
                                     ALTURAS_PARED_2D[-1]], np.float32)
            self.separacion = max(self.separacion, r / 2)
        self._piso_libre = None

    def calor(self):
        """Análisis de distancias en el piso (una vez por escena).
        Devuelve dict: celda, x0, y0, obst (bool HxW), libre (bool), dist (m al obstáculo
        más cercano), pasos [(x, y, ancho_m)], y los índices de puntos que son obstáculo."""
        if getattr(self, "_calor", None) is not None:
            return self._calor
        c, x0, y0, obst, piso, huella, es_obst = (self._base_calor_2d() if self.es_2d
                                                  else self._base_calor_3d())
        # por donde pasó el robot también es transitable
        for xa, ya in [(p_[0], p_[1]) for p_ in self.camino]:
            cv2.circle(piso, (int((xa - x0) / c), int((ya - y0) / c)),
                       max(1, int(ANCHO_ROBOT / 2 / c)), 1, -1)
        libre = ((piso > 0) | (huella > 0)) & ~obst
        return self._calor_distancias(c, x0, y0, obst, libre, es_obst)

    def _base_calor_2d(self):
        """Mapa del LIDAR: obstáculo = celda ocupada; transitable = celda vista libre."""
        g, r, gx, gy = self.grid
        fl, co = np.nonzero(g >= 0)
        m = 10                                               # celdas de margen
        if fl.size:
            f0, f1 = max(int(fl.min()) - m, 0), min(int(fl.max()) + m + 1, g.shape[0])
            c0, c1 = max(int(co.min()) - m, 0), min(int(co.max()) + m + 1, g.shape[1])
        else:
            f0, f1, c0, c1 = 0, g.shape[0], 0, g.shape[1]
        sub = g[f0:f1, c0:c1]
        obst = sub >= 65
        piso = ((sub >= 0) & (sub < 35)).astype(np.uint8)
        piso = cv2.morphologyEx(piso, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))  # motas
        return r, gx + c0 * r, gy + f0 * r, obst, piso, np.zeros_like(piso), None

    def _base_calor_3d(self):
        """Nube 3D: obstáculo = puntos entre OBST_MIN y OBST_MAX sobre el piso."""
        c = CELDA_CALOR
        x0, y0 = float(self.min[0]) - 0.5, float(self.min[1]) - 0.5
        w = int(math.ceil((float(self.max[0]) + 0.5 - x0) / c)) + 1
        h = int(math.ceil((float(self.max[1]) + 0.5 - y0) / c)) + 1
        z = self.xyz[:, 2] - self.z_piso
        ix = ((self.xyz[:, 0] - x0) / c).astype(np.int64).clip(0, w - 1)
        iy = ((self.xyz[:, 1] - y0) / c).astype(np.int64).clip(0, h - 1)
        es_obst = (z > OBST_MIN) & (z < OBST_MAX)
        cuenta = np.zeros((h, w), np.int32)
        np.add.at(cuenta, (iy[es_obst], ix[es_obst]), 1)
        obst = cuenta >= 2                                   # >= 2 puntos: no es ruido
        obst = cv2.morphologyEx(obst.astype(np.uint8), cv2.MORPH_CLOSE,
                                np.ones((3, 3), np.uint8)).astype(bool)
        piso = np.zeros((h, w), np.uint8)
        en_piso = np.abs(z) < 0.07
        piso[iy[en_piso], ix[en_piso]] = 1
        if self.grid is not None:                            # libre según RTAB-Map
            g, r, gx, gy = self.grid
            fl, co = np.nonzero((g >= 0) & (g < 35))
            if fl.size:
                px = ((gx + (co + 0.5) * r - x0) / c).astype(np.int64)
                py = ((gy + (fl + 0.5) * r - y0) / c).astype(np.int64)
                ok = (px >= 0) & (px < w) & (py >= 0) & (py < h)
                piso[py[ok], px[ok]] = 1
        piso = cv2.morphologyEx(piso, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        # Zona transitable = interior del área mapeada (la cámara casi nunca mira el piso):
        # todo lo que tiene puntos a cualquier altura, cerrado ~60 cm y con los huecos rellenos.
        alg = np.zeros((h, w), np.uint8)
        en_zona = (z > -0.3) & (z < 2.3)
        alg[iy[en_zona], ix[en_zona]] = 1
        lado = max(3, int(round(0.6 / c)) | 1)
        huella = cv2.morphologyEx(alg, cv2.MORPH_CLOSE, np.ones((lado, lado), np.uint8))
        relleno = huella.copy()
        mascara = np.zeros((h + 2, w + 2), np.uint8)
        cv2.floodFill(relleno, mascara, (0, 0), 1)          # lo de afuera
        huella = huella | (1 - relleno)                     # + huecos interiores
        return c, x0, y0, obst, piso, huella, es_obst

    def _calor_distancias(self, c, x0, y0, obst, libre, es_obst):
        """Distancia al obstáculo más cercano y pasos angostos (común a 2D y 3D)."""
        dist = cv2.distanceTransform((~obst).astype(np.uint8), cv2.DIST_L2, 5) * c
        # Pasos angostos = cuellos de botella de la distancia: el punto más estrecho entre dos
        # zonas más anchas. Ahí la distancia es máxima ATRAVESANDO el paso (centro, entre los
        # dos obstáculos) y mínima A LO LARGO del paso (se ensancha antes y después).
        D = np.where(libre, dist, -1).astype(np.float32)
        k = max(2, int(round(0.12 / c)))                   # se compara a ~12 cm
        # A lo largo, en 2D se mira más lejos y se pide más ensanche: el LIDAR deja puntos
        # sueltos (patas de sillas, ruido) que si no parecen pasos angostos por todos lados.
        k_largo, ensanche = (max(3, int(round(0.30 / c))), 0.06) if self.es_2d else (k, 0.03)
        cuello = np.zeros_like(libre)

        def mover(a, dy, dx, kk):
            return np.roll(np.roll(a, dy * kk, 0), dx * kk, 1)
        for (uy, ux), (vy, vx) in (((0, 1), (1, 0)), ((1, 0), (0, 1)),
                                   ((1, 1), (1, -1)), ((1, -1), (1, 1))):
            a, b = mover(D, uy, ux, k), mover(D, -uy, -ux, k)                  # atravesando
            e, f = mover(D, vy, vx, k_largo), mover(D, -vy, -vx, k_largo)      # a lo largo
            cuello |= ((D >= a) & (D >= b) & (a >= 0) & (b >= 0)
                       & (e > D + ensanche) & (f > D + ensanche))
        # en 2D, lo de menos de 40 cm entre patas de sillas ya se ve rojo: no se rotula
        ancho_min = 0.40 if self.es_2d else 0.30
        cuello &= libre & (2 * dist >= ancho_min) & (2 * dist < PASO_ANGOSTO)
        pasos = []
        n, etq = cv2.connectedComponents(cuello.astype(np.uint8), connectivity=8)
        for kk in range(1, n):
            fl, co = np.nonzero(etq == kk)
            i_ = int(np.argmin(dist[fl, co]))
            pasos.append((x0 + (co[i_] + 0.5) * c, y0 + (fl[i_] + 0.5) * c,
                          float(2 * dist[fl[i_], co[i_]])))
        # primero los que el robot puede usar (el más justo antes), después los que casi
        # caben: en un sitio con muchos muebles los más angostos no dicen nada nuevo
        pasos.sort(key=lambda p: (0, p[2]) if p[2] >= ANCHO_ROBOT else (1, -p[2]))
        # no rotular dos pasos casi en el mismo sitio
        elegidos = []
        for p in pasos:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.6 for q in elegidos):
                elegidos.append(p)
            if len(elegidos) >= 10:
                break
        self._calor = {"celda": c, "x0": x0, "y0": y0, "obst": obst, "libre": libre,
                       "dist": dist, "pasos": elegidos, "es_obst": es_obst}
        return self._calor

    def puntos_calor(self):
        """Nube para el modo calor: piso coloreado por distancia + obstáculos por altura."""
        if getattr(self, "_pts_calor", None) is not None:
            return self._pts_calor
        k = self.calor()
        c = k["celda"]
        fl, co = np.nonzero(k["libre"])
        d = k["dist"][fl, co]
        # 4x4 muestras por celda (cada 1 cm): piso continuo, sin puntitos
        g = (np.arange(4, dtype=np.float32) + 0.5) / 4
        sub = np.stack(np.meshgrid(g, g), -1).reshape(-1, 2)
        x = (k["x0"] + (co[:, None] + sub[None, :, 0]) * c).ravel()
        y = (k["y0"] + (fl[:, None] + sub[None, :, 1]) * c).ravel()
        piso = np.stack([x, y, np.full(x.size, self.z_piso, np.float32)], 1).astype(np.float32)
        col_piso = np.repeat(color_distancia(d), len(sub), axis=0)
        if self.es_2d:
            obst = self.obst_2d()
            col_obst = np.tile(np.array(COLOR_OBST_2D, np.uint8), (len(obst), 1))
        else:
            obst = self.xyz[k["es_obst"]]
            col_obst = color_altura(obst[:, 2] - self.z_piso)
        self._pts_calor = (np.concatenate([obst, piso]), np.concatenate([col_obst, col_piso]))
        return self._pts_calor

    def obst_2d(self):
        """Celdas ocupadas del mapa del LIDAR como paredes bajas (capas de 2 a 30 cm)."""
        if getattr(self, "_obst2d", None) is None:
            pts = np.zeros((0, 3), np.float32)
            if self.grid is not None:
                g, r, gx, gy = self.grid
                fl, co = np.nonzero(g >= 65)
                if fl.size:
                    m = (np.arange(2, dtype=np.float32) + 0.5) / 2        # 2x2 por celda
                    sub = np.stack(np.meshgrid(m, m), -1).reshape(-1, 2)
                    x = (gx + (co[:, None] + sub[None, :, 0]) * r).ravel()
                    y = (gy + (fl[:, None] + sub[None, :, 1]) * r).ravel()
                    pts = np.concatenate([np.stack([x, y, np.full(x.size, z, np.float32)], 1)
                                          for z in ALTURAS_PARED_2D]).astype(np.float32)
            self._obst2d = pts
        return self._obst2d

    def obstaculo_cercano(self, x, y):
        """(distancia m, x, y) del obstáculo más cercano a (x, y), o None."""
        k = self.calor()
        oy, ox = np.nonzero(k["obst"])
        if ox.size == 0:
            return None
        px = k["x0"] + (ox + 0.5) * k["celda"]
        py = k["y0"] + (oy + 0.5) * k["celda"]
        d2 = (px - x) ** 2 + (py - y) ** 2
        i = int(np.argmin(d2))
        return math.sqrt(float(d2[i])), float(px[i]), float(py[i])

    def piso_libre(self):
        """Celdas libres del mapa de ocupación como puntos a la altura del piso."""
        if self._piso_libre is None:
            pts = np.zeros((0, 3), np.float32)
            if self.grid is not None:
                g, r, ox, oy = self.grid
                filas, cols = np.nonzero((g >= 0) & (g < 35))
                if filas.size:
                    paso = max(2 if self.es_2d else 1, int(round(0.04 / r)))  # cada ~4 cm
                    sub = []
                    for dy in np.arange(0, 1, 1 / paso):
                        for dx in np.arange(0, 1, 1 / paso):
                            sub.append((dx + 0.5 / paso, dy + 0.5 / paso))
                    sub = np.array(sub, np.float32)
                    x = ox + (cols[:, None] + sub[None, :, 0]) * r
                    y = oy + (filas[:, None] + sub[None, :, 1]) * r
                    pts = np.stack([x.ravel(), y.ravel(),
                                    np.full(x.size, self.z_piso - 0.01, np.float32)], 1)
            self._piso_libre = pts.astype(np.float32)
        return self._piso_libre


# ------------------------------------------------------------------ cámara
def base_camara(yaw, pitch):
    """Vectores (derecha, arriba, adelante) de una cámara ortográfica."""
    y, p = math.radians(yaw), math.radians(pitch)
    adelante = np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])
    derecha = np.array([math.sin(y), -math.cos(y), 0.0])
    arriba = np.cross(derecha, adelante)
    return derecha, arriba, adelante


def proyectar(meta, x, y, z):
    """Metros -> píxeles (col, fila) con la vista guardada en meta."""
    der, arr, _ = base_camara(meta["yaw"], meta["pitch"])
    p = np.stack([np.asarray(x, float), np.asarray(y, float), np.asarray(z, float)], -1)
    p = p - np.asarray(meta["centro"])
    u, v = p @ der, p @ arr
    return meta["W"] / 2 + (u - meta["u0"]) * meta["s"], meta["H"] / 2 - (v - meta["v0"]) * meta["s"]


# ------------------------------------------------------------------ dibujo
def _xp(a):
    return cp.get_array_module(a) if GPU else np


def _desplazar(a, dy, dx, relleno):
    """a desplazado (dy, dx) píxeles, rellenando el borde."""
    h, w = a.shape[:2]
    out = _xp(a).full_like(a, relleno)
    ys = slice(max(dy, 0), h + min(dy, 0))
    yd = slice(max(-dy, 0), h + min(-dy, 0))
    xs = slice(max(dx, 0), w + min(dx, 0))
    xd = slice(max(-dx, 0), w + min(-dx, 0))
    out[ys, xs] = a[yd, xd]
    return out


_KERNEL_ZBUF = r"""
extern "C" __global__ void zbuf(const float* u, const float* v, const float* d, int n,
                                float u0, float v0, float s, int W, int H, float d_off,
                                unsigned long long* z) {
    int i = blockDim.x * blockIdx.x + threadIdx.x;
    if (i >= n) return;
    int cx = __float2int_rn(W * 0.5f + (u[i] - u0) * s);
    int cy = __float2int_rn(H * 0.5f - (v[i] - v0) * s);
    if (cx < 0 || cx >= W || cy < 0 || cy >= H) return;
    float dd = d[i] + d_off;                       // siempre positivo: los bits ordenan igual
    unsigned long long clave = ((unsigned long long)__float_as_uint(dd) << 32) | (unsigned)i;
    atomicMin(&z[cy * W + cx], clave);
}
"""
_KERNEL_RELLENO = r"""
extern "C" __global__ void rellenar(const float* D, const unsigned char* C, float* D2,
                                    unsigned char* C2, int W, int H, float tol) {
    int i = blockDim.x * blockIdx.x + threadIdx.x;
    if (i >= W * H) return;
    int x = i % W, y = i / W;
    float d = D[i], mejor = __int_as_float(0x7f800000);
    int bi = -1, cuenta = 0;
    for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
        if (!dx && !dy) continue;
        int xx = x + dx, yy = y + dy;
        if (xx < 0 || xx >= W || yy < 0 || yy >= H) continue;
        int j = yy * W + xx;
        float dn = D[j];
        if (isfinite(dn)) { cuenta++; if (dn < mejor) { mejor = dn; bi = j; } }
    }
    bool cambiar = bi >= 0 && cuenta >= 3 && (!isfinite(d) || d > mejor + tol);
    int f = cambiar ? bi : i;
    D2[i] = cambiar ? mejor : d;
    C2[3 * i] = C[3 * f]; C2[3 * i + 1] = C[3 * f + 1]; C2[3 * i + 2] = C[3 * f + 2];
}
"""
_KERNEL_LUZ = r"""
extern "C" __global__ void luz(const float* D, float* L, int W, int H, float fuerza) {
    int i = blockDim.x * blockIdx.x + threadIdx.x;
    if (i >= W * H) return;
    int x = i % W, y = i / W;
    float d = D[i];
    if (!isfinite(d)) { L[i] = 1.f; return; }
    float acum = 0.f, borde = 0.f;
    for (int r = 1; r <= 2; r++) {
        float peso = r == 1 ? 1.f : 0.6f;
        for (int dy = -1; dy <= 1; dy++) for (int dx = -1; dx <= 1; dx++) {
            if (!dx && !dy) continue;
            int xx = x + dx * r, yy = y + dy * r;
            float dn = (xx < 0 || xx >= W || yy < 0 || yy >= H) ? __int_as_float(0x7f800000)
                                                                : D[yy * W + xx];
            if (isfinite(dn)) acum += peso * fminf(fmaxf(d - dn, 0.f), 0.6f);
            else borde += peso;
        }
    }
    float l = __expf(-fuerza * 3.5f * acum) * (1.f - 0.06f * fminf(borde, 6.f));
    L[i] = fminf(fmaxf(l, 0.35f), 1.f);
}
"""
_kernel = None
_k_relleno = None
_k_luz = None


def _rellenar_gpu(D, C, iteraciones, tolerancia):
    global _k_relleno
    if _k_relleno is None:
        _k_relleno = cp.RawKernel(_KERNEL_RELLENO, "rellenar")
    H, W = D.shape
    D, C = cp.ascontiguousarray(D), cp.ascontiguousarray(C)
    D2, C2 = cp.empty_like(D), cp.empty_like(C)
    bloques = ((W * H + 255) // 256,)
    for _ in range(iteraciones):
        _k_relleno(bloques, (256,), (D, C, D2, C2, np.int32(W), np.int32(H),
                                     np.float32(tolerancia)))
        D, D2, C, C2 = D2, D, C2, C
    return D, C


def _sombreado_gpu(D, fuerza):
    global _k_luz
    if _k_luz is None:
        _k_luz = cp.RawKernel(_KERNEL_LUZ, "luz")
    H, W = D.shape
    L = cp.empty_like(D)
    _k_luz(((W * H + 255) // 256,), (256,), (cp.ascontiguousarray(D), L, np.int32(W),
                                             np.int32(H), np.float32(fuerza)))
    return L


def _zbuffer_gpu(u, v, d, rgb, u0, v0, s, W, H):
    """Proyección de todos los puntos a la vez en la GPU: el más cercano gana cada píxel."""
    global _kernel
    if _kernel is None:
        _kernel = cp.RawKernel(_KERNEL_ZBUF, "zbuf")
    n = int(u.size)
    d_off = float(-d.min()) + 1.0
    z = cp.full(H * W, np.uint64(0xFFFFFFFFFFFFFFFF), dtype=cp.uint64)
    if n:
        hilos = 256
        _kernel(((n + hilos - 1) // hilos,), (hilos,),
                (u, v, d, np.int32(n), np.float32(u0), np.float32(v0), np.float32(s),
                 np.int32(W), np.int32(H), np.float32(d_off), z))
    lleno = z != np.uint64(0xFFFFFFFFFFFFFFFF)
    idx = (z & np.uint64(0xFFFFFFFF)).astype(cp.int64)
    D = cp.full(H * W, cp.inf, dtype=cp.float32)
    D[lleno] = (z[lleno] >> np.uint64(32)).astype(cp.uint32).view(cp.float32) - d_off
    C = cp.zeros((H * W, 3), dtype=cp.uint8)
    C[lleno] = rgb[idx[lleno]]
    return D.reshape(H, W), C.reshape(H, W, 3)


VECINOS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


def _rellenar(D, C, iteraciones, tolerancia):
    """Splatting en pantalla: cada píxel vacío o tapado toma el vecino más cercano a la cámara."""
    xp = _xp(D)
    for _ in range(iteraciones):
        Dm, Cm = D.copy(), C.copy()
        vecinos = xp.zeros(D.shape, xp.uint8)
        for dy, dx in VECINOS:
            Dn = _desplazar(D, dy, dx, np.inf)
            vecinos += xp.isfinite(Dn)
            mejor = Dn < Dm
            Dm = xp.where(mejor, Dn, Dm)
            Cm = xp.where(mejor[..., None], _desplazar(C, dy, dx, 0), Cm)
        # hueco rodeado de puntos -> se tapa; punto visto "a través" de una superficie -> se oculta
        cambiar = (xp.isfinite(Dm) & (vecinos >= 3)
                   & (~xp.isfinite(D) | (D > Dm + tolerancia)))
        D[cambiar] = Dm[cambiar]
        C[cambiar] = Cm[cambiar]
    return D, C


def _sombreado(D, s, fuerza=1.0):
    """Eye-dome lighting: oscurece donde un vecino está más cerca (bordes y escalones)."""
    xp = _xp(D)
    lleno = xp.isfinite(D)
    Df = xp.where(lleno, D, 0).astype(xp.float32)
    acum = xp.zeros_like(Df)
    borde = xp.zeros_like(Df)
    for radio, peso in ((1, 1.0), (2, 0.6)):
        for dy, dx in VECINOS:
            Dn = _desplazar(Df, dy * radio, dx * radio, 0)
            Ln = _desplazar(lleno, dy * radio, dx * radio, False)
            dif = xp.where(Ln, Df - Dn, 0)            # >0: el vecino está más cerca
            acum += peso * xp.clip(dif, 0, 0.6)
            borde += peso * (~Ln)
    luz = xp.exp(-fuerza * 3.5 * acum) * (1 - 0.06 * xp.clip(borde, 0, 6))
    return xp.clip(luz, 0.35, 1.0)


def _realzar(rgb):
    """Un poco más de contraste y color (las cámaras RGB-D dan colores apagados)."""
    xp = _xp(rgb)
    c = rgb.astype(xp.float32)
    lum = (c @ xp.asarray([0.299, 0.587, 0.114], dtype=xp.float32))[..., None]
    c = lum + (c - lum) * 1.25                     # más saturación
    c = (c - 128) * 1.12 + 136                     # más contraste
    return xp.clip(c, 0, 255)


def render(escena, yaw, pitch, W, H, zoom=1.0, centro_uv=None, decorar=True, usar_gpu=True,
           modo="real", escala=None, centro_xyz=None):
    """Dibuja la escena. Devuelve (imagen RGB uint8 HxW, meta para proyectar overlays).
    Usa la GPU (CUDA) si está disponible; si algo falla en la GPU, repite en la CPU.
    Encuadre fijo (el mapa en vivo no se encoge cuando crece o aparece un punto lejano):
    `escala` = píxeles por metro (en vez de ajustar todo el mapa al cuadro) y `centro_xyz` = punto
    del mundo que queda en el centro de la imagen (p. ej. el robot)."""
    if GPU and usar_gpu:
        try:
            return _render(escena, yaw, pitch, W, H, zoom, centro_uv, decorar, cp, modo, escala, centro_xyz)
        except Exception as e:  # noqa: BLE001
            print(f"[vista_mapa] GPU falló ({e}); dibujo en CPU", file=sys.stderr)
    return _render(escena, yaw, pitch, W, H, zoom, centro_uv, decorar, np, modo, escala, centro_xyz)


def _datos(escena, xp, arriba_puro, modo="real"):
    """Puntos a dibujar (nube recortada + piso libre), en la GPU o la CPU, con caché."""
    clave = (xp.__name__, arriba_puro, id(escena.xyz), len(escena.xyz), modo)
    cache = getattr(escena, "_cache", None)
    if cache and cache[0] == clave:
        return cache[1], cache[2]
    if modo == "calor":
        xyz, rgb = escena.puntos_calor()
        xyz, rgb = xp.asarray(xyz, dtype=xp.float32), xp.asarray(rgb, dtype=xp.uint8)
        escena._cache = (clave, xyz, rgb)
        return xyz, rgb
    xyz, rgb = escena.xyz, escena.rgb
    if len(xyz):
        tope = escena.z_piso + (TECHO_ARRIBA if arriba_puro else CORTE_ALTURA)
        m = xyz[:, 2] < tope
        xyz, rgb = xyz[m], rgb[m]
    libre = escena.piso_libre()
    if len(libre):
        xyz = np.concatenate([xyz, libre])
        rgb = np.concatenate([rgb, np.tile(np.array(LIBRE, np.uint8), (len(libre), 1))])
    if escena.es_2d:
        paredes = escena.obst_2d()
        if len(paredes):
            xyz = np.concatenate([xyz, paredes])
            rgb = np.concatenate([rgb, np.tile(np.array(COLOR_OBST_2D, np.uint8),
                                               (len(paredes), 1))])
    xyz, rgb = xp.asarray(xyz, dtype=xp.float32), xp.asarray(rgb, dtype=xp.uint8)
    escena._cache = (clave, xyz, rgb)
    return xyz, rgb


def _render(escena, yaw, pitch, W, H, zoom, centro_uv, decorar, xp, modo="real", escala=None, centro_xyz=None):
    W, H = int(W), int(H)
    arriba_puro = pitch >= 89.5
    der, arr, ade = base_camara(yaw, pitch)
    xyz, rgb = _datos(escena, xp, arriba_puro, modo)

    centro = ((escena.min + escena.max) / 2).astype(np.float64)
    p = xyz - xp.asarray(centro, dtype=xp.float32)
    u = p @ xp.asarray(der, dtype=xp.float32)
    v = p @ xp.asarray(arr, dtype=xp.float32)
    d = p @ xp.asarray(ade, dtype=xp.float32)
    # encuadre: todo el mapa con margen (se ignoran puntos sueltos muy lejanos)
    if u.size:
        u_min, u_max = (float(t) for t in xp.percentile(u, xp.asarray([0.2, 99.8])))
        v_min, v_max = (float(t) for t in xp.percentile(v, xp.asarray([0.2, 99.8])))
    else:
        u_min = v_min = -1.0
        u_max = v_max = 1.0
    if escena.camino:                                     # el recorrido siempre entra en el cuadro
        pc = np.asarray([q[:3] if len(q) >= 3 else (q[0], q[1], escena.z_piso) for q in escena.camino],
                        np.float64) - centro
        uc, vc = pc @ np.asarray(der, np.float64), pc @ np.asarray(arr, np.float64)
        if u.size:
            u_min, u_max = min(u_min, float(uc.min())), max(u_max, float(uc.max()))
            v_min, v_max = min(v_min, float(vc.min())), max(v_max, float(vc.max()))
    ancho_m = max(u_max - u_min, 0.5)
    alto_m = max(v_max - v_min, 0.5)
    s = min(W * 0.9 / ancho_m, H * 0.86 / alto_m) * zoom          # píxeles por metro
    if escala and math.isfinite(float(escala)) and float(escala) > 0:
        s = min(max(float(escala), 2.0), 2000.0)                  # encuadre fijo: no depende del mapa
    u0, v0 = centro_uv if centro_uv else ((u_min + u_max) / 2, (v_min + v_max) / 2)
    if centro_xyz is not None:
        pc = np.asarray(centro_xyz, dtype=np.float64) - centro
        u0, v0 = float(pc @ np.asarray(der, np.float64)), float(pc @ np.asarray(arr, np.float64))
    meta = {"yaw": float(yaw), "pitch": float(pitch), "s": float(s), "W": W, "H": H,
            "centro": [float(c) for c in centro], "u0": float(u0), "v0": float(v0),
            "z_piso": escena.z_piso, "gpu": xp is not np, "modo": modo}

    if xp is np:
        D = np.full((H, W), np.inf, np.float32)
        C = np.zeros((H, W, 3), np.uint8)
        if u.size:
            cx = np.round(W / 2 + (u - u0) * s).astype(np.int64)
            cy = np.round(H / 2 - (v - v0) * s).astype(np.int64)
            ok = (cx >= 0) & (cx < W) & (cy >= 0) & (cy < H)
            cx, cy, dd, col = cx[ok], cy[ok], d[ok], rgb[ok]
            lin = cy * W + cx
            orden = np.lexsort((dd, lin))                # por píxel, el más cercano primero
            lin, dd, col = lin[orden], dd[orden], col[orden]
            primero = np.ones(len(lin), bool)
            primero[1:] = lin[1:] != lin[:-1]
            D.ravel()[lin[primero]] = dd[primero]
            C.reshape(-1, 3)[lin[primero]] = col[primero]
    else:
        D, C = _zbuffer_gpu(u, v, d, rgb, u0, v0, s, W, H)
    if u.size:
        huecos = int(np.clip(math.ceil(escena.separacion * s * 0.8), 1, 6))
        tol = max(0.08, 3 / s)
        D, C = (_rellenar(D, C, huecos, tol) if xp is np else _rellenar_gpu(D, C, huecos, tol))

    lleno = xp.isfinite(D)
    fuerza = 1.0 if not arriba_puro else 1.3
    luz = _sombreado(D, s, fuerza) if xp is np else _sombreado_gpu(D, fuerza)
    color = (_realzar(C) if modo != "calor" else C.astype(xp.float32)) * luz[..., None]
    img = xp.empty((H, W, 3), xp.float32)
    img[:] = xp.asarray(FONDO, dtype=xp.float32)
    if decorar:
        img = _rejilla(img, meta, escena)
    img = xp.where(lleno[..., None], color, img)
    img = xp.clip(img, 0, 255).astype(xp.uint8)
    if xp is not np:
        img = cp.asnumpy(img)
        lleno = cp.asnumpy(lleno)
    if escena.grid is not None and arriba_puro and modo != "calor":
        # 2D: la grilla es todo el mapa. 3D con grilla (Cámara + LIDAR): va debajo de la nube.
        img = _grilla_arriba(img, meta, escena, None if escena.es_2d else ~lleno)
    if decorar:
        img = _decorar(img, meta, escena)
    return img, meta


def _grilla_arriba(img, meta, escena, donde=None):
    """Mapa del LIDAR visto desde arriba: la grilla de ocupación pintada celda a celda (piso libre,
    obstáculos y lo desconocido sin tocar). Con puntos, cada celda de 5 cm quedaba como puntos
    sueltos que el relleno no unía y el plano en vivo casi no se veía."""
    g, r, ox, oy = escena.grid
    H, W = img.shape[:2]
    der, arr, _ = base_camara(meta["yaw"], meta["pitch"])
    s, (cx, cy) = meta["s"], meta["centro"][:2]
    u = meta["u0"] + (np.arange(W, dtype=np.float32) - W / 2) / s
    v = meta["v0"] - (np.arange(H, dtype=np.float32) - H / 2) / s
    x = cx + der[0] * u[None, :] + arr[0] * v[:, None]
    y = cy + der[1] * u[None, :] + arr[1] * v[:, None]
    col = np.floor((x - ox) / r).astype(np.int32)
    fil = np.floor((y - oy) / r).astype(np.int32)
    dentro = (col >= 0) & (col < g.shape[1]) & (fil >= 0) & (fil < g.shape[0])
    celda = np.full((H, W), -1, np.int16)
    celda[dentro] = g[fil[dentro], col[dentro]]
    libre = (celda >= 0) & (celda < 35)
    ocup = celda >= 65
    if donde is not None:                  # solo donde no hay nube (3D): la nube queda encima
        libre &= donde
        ocup &= donde
    img = img.copy()
    img[libre] = LIBRE_2D
    # obstáculos con un borde oscuro fino para que se lean sobre el piso
    borde = cv2.dilate(ocup.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & ~ocup
    img[borde & libre] = (img[borde & libre] * 0.55).astype(np.uint8)
    img[ocup] = COLOR_OBST_2D
    return img


def _rejilla(img, meta, escena):
    """Cuadrícula de 1 m (y 50 cm suave) sobre el piso."""
    extra = max(meta["W"], meta["H"]) / meta["s"]          # lo que cabe en pantalla
    x0, y0 = math.floor(escena.min[0] - extra), math.floor(escena.min[1] - extra)
    x1, y1 = math.ceil(escena.max[0] + extra), math.ceil(escena.max[1] + extra)
    z = escena.z_piso - 0.02
    capa = np.zeros(img.shape[:2], np.uint8)
    capa_m = np.zeros(img.shape[:2], np.uint8)
    for paso, destino in ((0.5, capa), (1.0, capa_m)):
        for x in np.arange(x0, x1 + 1e-6, paso):
            a = proyectar(meta, [x, x], [y0, y1], [z, z])
            cv2.line(destino, (int(a[0][0]), int(a[1][0])), (int(a[0][1]), int(a[1][1])), 255, 1,
                     cv2.LINE_AA)
        for y in np.arange(y0, y1 + 1e-6, paso):
            a = proyectar(meta, [x0, x1], [y, y], [z, z])
            cv2.line(destino, (int(a[0][0]), int(a[1][0])), (int(a[0][1]), int(a[1][1])), 255, 1,
                     cv2.LINE_AA)
    xp = _xp(img)
    for capa_i, col, alfa in ((capa, REJILLA, 0.55), (capa_m, REJILLA_M, 0.8)):
        a = xp.asarray(capa_i.astype(np.float32) / 255 * alfa)[..., None]
        img = img * (1 - a) + xp.asarray(col, dtype=xp.float32) * a
    return img


def _decorar(img, meta, escena):
    """Recorrido, lugares, objetos, regla de escala y orientación."""
    from PIL import Image, ImageDraw
    W, H, s = meta["W"], meta["H"], meta["s"]
    # recorrido (línea con halo oscuro para que resalte sobre cualquier color)
    if len(escena.camino) > 1:
        cam = np.array(escena.camino, float)
        cx, cy = proyectar(meta, cam[:, 0], cam[:, 1], np.full(len(cam), escena.z_piso))
        pts = np.stack([cx, cy], 1).astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], False, (10, 14, 19), 5, cv2.LINE_AA)
        cv2.polylines(img, [pts], False, CAMINO, 2, cv2.LINE_AA)
        cv2.circle(img, tuple(pts[0, 0]), 5, CAMINO, -1, cv2.LINE_AA)
    im = Image.fromarray(img)
    dib = ImageDraw.Draw(im, "RGBA")
    if meta.get("modo") == "calor":
        _decorar_calor(dib, meta, escena)
    # objetos detectados (punto de color + nombre)
    vistos = 0
    for o in escena.objetos:
        if vistos >= 45:
            break
        try:
            x, y = proyectar(meta, o["x"], o["y"], o.get("z", escena.z_piso))
        except (KeyError, TypeError):
            continue
        x, y = float(x), float(y)
        if not (0 <= x < W and 0 <= y < H):
            continue
        vistos += 1
        col = COLOR_OBJETO.get(o.get("clase", ""), (200, 200, 210))
        dib.ellipse((x - 5, y - 5, x + 5, y + 5), fill=col + (255,), outline=(10, 14, 19, 255),
                    width=2)
        t = str(o.get("clase", "objeto"))
        f = fuente(12)
        tw = dib.textlength(t, font=f)
        dib.rounded_rectangle((x + 8, y - 9, x + 14 + tw, y + 8), 4, fill=(10, 14, 19, 190))
        dib.text((x + 11, y - 8), t, font=f, fill=col + (255,))
    # lugares marcados (círculo ámbar numerado + nombre)
    for i, l in enumerate(escena.lugares):
        x, y = proyectar(meta, l["x"], l["y"], escena.z_piso)
        x, y = float(x), float(y)
        dib.ellipse((x - 11, y - 11, x + 11, y + 11), fill=LUGAR + (255,), outline=(10, 14, 19, 255),
                    width=2)
        n = str(i + 1)
        f = fuente(13, True)
        dib.text((x - dib.textlength(n, font=f) / 2, y - 8), n, font=f, fill=(15, 18, 22, 255))
        f = fuente(14, True)
        t = l.get("nombre", "")
        tw = dib.textlength(t, font=f)
        dib.rounded_rectangle((x - tw / 2 - 6, y - 36, x + tw / 2 + 6, y - 15), 5,
                              fill=(10, 14, 19, 210))
        dib.text((x - tw / 2, y - 34), t, font=f, fill=(255, 216, 154, 255))
    # robot (si se conoce la pose)
    if escena.pose:
        x, y = proyectar(meta, escena.pose["x"], escena.pose["y"], escena.z_piso)
        x, y = float(x), float(y)
        ya = escena.pose.get("yaw", 0.0)
        pts = []
        for ang, r in ((0, 16), (2.5, 11), (math.pi, 5), (-2.5, 11)):
            px, py = proyectar(meta, escena.pose["x"] + r / s * math.cos(ya + ang),
                               escena.pose["y"] + r / s * math.sin(ya + ang), escena.z_piso)
            pts.append((float(px), float(py)))
        dib.ellipse((x - 19, y - 19, x + 19, y + 19), outline=(66, 189, 194, 255), width=2)
        dib.polygon(pts, fill=(66, 189, 194, 255), outline=(10, 14, 19, 255))
    # regla de escala (abajo a la izquierda): 0.5, 1, 2 o 5 m según el zoom
    largo_m = next((m for m in (0.5, 1, 2, 5, 10) if m * s >= 70), 10)
    lpx = largo_m * s
    x0, y0 = 18, H - 22
    dib.rounded_rectangle((x0 - 8, y0 - 26, x0 + lpx + 52, y0 + 10), 6, fill=(10, 14, 19, 200))
    dib.line((x0, y0, x0 + lpx, y0), fill=TEXTO + (255,), width=3)
    for xx in (x0, x0 + lpx / 2, x0 + lpx):
        dib.line((xx, y0 - 6, xx, y0 + 4), fill=TEXTO + (255,), width=2)
    etq = f"{largo_m:g} m"
    dib.text((x0 + lpx + 8, y0 - 9), etq, font=fuente(14, True), fill=TEXTO + (255,))
    dib.text((x0, y0 - 25), "escala", font=fuente(11), fill=TENUE + (255,))
    # flecha "adelante" (dirección en que miraba el robot al empezar) en la esquina
    cxp, cyp = W - 40, H - 42
    a0 = proyectar(meta, 0, 0, escena.z_piso)
    a1 = proyectar(meta, 1, 0, escena.z_piso)
    dx, dy = float(a1[0] - a0[0]), float(a1[1] - a0[1])
    n = math.hypot(dx, dy)
    if n > 1e-3:
        dx, dy = dx / n, dy / n
        dib.ellipse((cxp - 26, cyp - 26, cxp + 26, cyp + 26), fill=(10, 14, 19, 200),
                    outline=(78, 96, 120, 255))
        punta = (cxp + dx * 18, cyp + dy * 18)
        izq = (cxp - dx * 10 - dy * 8, cyp - dy * 10 + dx * 8)
        der_ = (cxp - dx * 10 + dy * 8, cyp - dy * 10 - dx * 8)
        dib.polygon([punta, izq, der_], fill=(168, 199, 97, 255))
        dib.text((cxp - 22, cyp + 28), "adelante", font=fuente(10), fill=TENUE + (255,))
    return np.asarray(im)


def _etiqueta(dib, x, y, texto, color, tam=13, fondo=(10, 14, 19, 215)):
    f = fuente(tam, True)
    tw = dib.textlength(texto, font=f)
    dib.rounded_rectangle((x - tw / 2 - 6, y - tam / 2 - 5, x + tw / 2 + 6, y + tam / 2 + 5), 5,
                          fill=fondo, outline=color + (255,), width=1)
    dib.text((x - tw / 2, y - tam / 2 - 2), texto, font=f, fill=color + (255,))


def _decorar_calor(dib, meta, escena):
    """Pasos angostos medidos, distancia del robot al obstáculo más cercano y leyenda."""
    W, H = meta["W"], meta["H"]
    z = escena.z_piso
    k = escena.calor()
    minimo = ANCHO_ROBOT + 2 * MARGEN_SEGURO
    puestos = []                     # rótulos ya dibujados (en píxeles): no se enciman
    for x, y, ancho in k["pasos"]:
        px, py = (float(v) for v in proyectar(meta, x, y, z))
        if not (0 <= px < W and 0 <= py < H):
            continue
        if any(abs(px - qx) < 82 and abs(py - qy) < 24 for qx, qy in puestos):
            continue
        puestos.append((px, py))
        cm = round(ancho * 100)                    # el símbolo se decide con lo que se muestra
        if cm < round(ANCHO_ROBOT * 100):
            col, txt = (255, 110, 100), f"✕ {cm} cm"
        elif cm < round(minimo * 100):
            col, txt = (255, 200, 90), f"⚠ {cm} cm"
        else:
            col, txt = (150, 230, 120), f"↔ {cm} cm"
        dib.ellipse((px - 4, py - 4, px + 4, py + 4), fill=col + (255,))
        _etiqueta(dib, px, py - 16, txt, col, 12)
    # robot -> obstáculo más cercano
    if escena.pose:
        oc = escena.obstaculo_cercano(escena.pose["x"], escena.pose["y"])
        if oc:
            d, ox, oy = oc
            a = [float(v) for v in proyectar(meta, escena.pose["x"], escena.pose["y"], z)]
            b = [float(v) for v in proyectar(meta, ox, oy, z)]
            libre = d - ANCHO_ROBOT / 2
            col = (255, 110, 100) if libre < MARGEN_SEGURO else (150, 230, 120)
            dib.line((a[0], a[1], b[0], b[1]), fill=col + (255,), width=3)
            dib.ellipse((b[0] - 5, b[1] - 5, b[0] + 5, b[1] + 5), fill=col + (255,))
            _etiqueta(dib, a[0], a[1] + 34, f"obstáculo a {d * 100:.0f} cm", col, 13)
    # leyenda (arriba a la izquierda)
    x0, y0, ancho_b = 14, 14, 210
    dib.rounded_rectangle((x0 - 6, y0 - 6, x0 + ancho_b + 6, y0 + 118), 8, fill=(10, 14, 19, 220),
                          outline=(78, 96, 120, 255))
    dib.text((x0, y0), "DISTANCIA AL OBSTÁCULO", font=fuente(11, True), fill=TEXTO + (255,))
    par = paradas_distancia()
    tope = par[-1][0]
    for i in range(ancho_b):
        col = tuple(int(v) for v in _rampa([tope * i / (ancho_b - 1)], par)[0])
        dib.line((x0 + i, y0 + 18, x0 + i, y0 + 32), fill=col + (255,))
    r = ANCHO_ROBOT / 2
    for v, t in ((0, "0"), (r, f"{r * 100:.0f}"), (r + MARGEN_SEGURO + 0.25,
                                                     f"{(r + MARGEN_SEGURO + 0.25) * 100:.0f}"),
                 (tope, f"{tope * 100:.0f} cm")):
        xx = x0 + v / tope * (ancho_b - 1)
        dib.line((xx, y0 + 32, xx, y0 + 37), fill=TEXTO + (255,))
        dib.text((min(xx - 4, x0 + ancho_b - 40), y0 + 38), t, font=fuente(9), fill=TENUE + (255,))
    dib.text((x0, y0 + 52), f"rojo: no cabe (robot {ANCHO_ROBOT * 100:.0f} cm)", font=fuente(10),
             fill=(255, 140, 130, 255))
    if escena.es_2d:
        dib.text((x0, y0 + 66), "OBSTÁCULOS (LIDAR)", font=fuente(11, True), fill=TEXTO + (255,))
        dib.rectangle((x0, y0 + 84, x0 + 30, y0 + 96), fill=COLOR_OBST_2D + (255,))
        dib.text((x0 + 38, y0 + 84), "lo que ve el LIDAR a su altura", font=fuente(10),
                 fill=TENUE + (255,))
        return
    dib.text((x0, y0 + 66), "OBSTÁCULOS POR ALTURA", font=fuente(11, True), fill=TEXTO + (255,))
    for i in range(ancho_b):
        col = tuple(int(v) for v in color_altura([1.5 * i / (ancho_b - 1)])[0])
        dib.line((x0 + i, y0 + 84, x0 + i, y0 + 96), fill=col + (255,))
    dib.text((x0, y0 + 98), "bajo", font=fuente(9), fill=TENUE + (255,))
    dib.text((x0 + ancho_b / 2 - 16, y0 + 98), "0.8 m", font=fuente(9), fill=TENUE + (255,))
    dib.text((x0 + ancho_b - 30, y0 + 98), "1.5 m", font=fuente(9), fill=TENUE + (255,))


# ------------------------------------------------------------------ prueba
if __name__ == "__main__":
    import json
    import time
    from PIL import Image
    ply, salida = sys.argv[1], sys.argv[2]
    t = time.time()
    xyz, rgb = cargar_ply(ply)
    base = ply[:-len("_cloud.ply")] if ply.endswith("_cloud.ply") else ply[:-4]
    objetos = []
    if os.path.exists(base + "_objetos.json"):
        objetos = json.load(open(base + "_objetos.json")).get("objetos", [])
    esc = Escena(xyz, rgb, objetos=objetos)
    print(f"cargado {len(xyz)} puntos en {time.time() - t:.2f} s, piso z={esc.z_piso:.2f}")
    for nombre, (yaw, pitch) in VISTAS.items():
        t = time.time()
        img, meta = render(esc, yaw, pitch, 1280, 860)
        Image.fromarray(img).save(f"{salida}_{nombre}.png")
        print(f"{nombre:10s} {time.time() - t:.2f} s  {'GPU' if meta['gpu'] else 'CPU'}")
