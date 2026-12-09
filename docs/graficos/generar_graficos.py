#!/usr/bin/env python3
"""Genera las gráficas del README (versión clara y oscura) con los datos medidos.

Uso:  python3 docs/graficos/generar_graficos.py   ->  docs/img/<nombre>_{claro,oscuro}.png

Los números salen de ROBOT_DELIVERY.md (mediciones del 4-dic-2026 y pruebas en simulación).
Si se vuelve a medir, se cambian aquí y se corre de nuevo.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402

AQUI = os.path.dirname(os.path.abspath(__file__))
SALIDA = os.path.join(AQUI, "..", "img")

# Paleta de referencia (ranuras 1 y 2, validadas en claro y en oscuro) y superficies.
TEMAS = {
    "claro": dict(fondo="#ffffff", texto="#191919", texto2="#666666", rejilla="#e6e6e6",
                  s1="#257de0", s2="#f47230", meta="#dc3c3d"),
    "oscuro": dict(fondo="#0d1117", texto="#efefef", texto2="#9c9c9c", rejilla="#30363d",
                   s1="#338ced", s2="#e76624", meta="#dc3c3d"),
}

plt.rcParams["font.family"] = ["Ubuntu Sans", "DejaVu Sans"]


def ejes(ax, t, rejilla="x"):
    ax.set_facecolor(t["fondo"])
    for lado in ("top", "right", "left"):
        ax.spines[lado].set_visible(False)
    ax.spines["bottom"].set_color(t["rejilla"])
    ax.tick_params(colors=t["texto2"], length=0, labelsize=10)
    ax.grid(axis=rejilla, color=t["rejilla"], linewidth=0.8)
    ax.set_axisbelow(True)


def barra(ax, x, y, ancho, alto, color, horizontal=True):
    """Barra con el extremo de datos redondeado (4 px) y anclada a la base."""
    r = 0.04 * alto if horizontal else 0.04 * ancho
    if horizontal:
        ax.add_patch(FancyBboxPatch((x, y), ancho, alto, boxstyle=f"round,pad=0,rounding_size={r}",
                                    linewidth=0, facecolor=color, mutation_aspect=1))
        ax.add_patch(plt.Rectangle((x, y), min(ancho, ancho * 0.5), alto, linewidth=0, facecolor=color))
    else:
        ax.add_patch(plt.Rectangle((x, y), ancho, alto, linewidth=0, facecolor=color))


def titulo(fig, t, texto, sub):
    fig.text(0.02, 0.95, texto, color=t["texto"], fontsize=14, fontweight="bold", va="top")
    fig.text(0.02, 0.87, sub, color=t["texto2"], fontsize=10, va="top")


def leyenda(fig, t, items, y=0.80):
    x = 0.02
    for nombre, color in items:
        fig.patches.append(plt.Rectangle((x, y - 0.012), 0.014, 0.028, transform=fig.transFigure,
                                         facecolor=color, linewidth=0))
        fig.text(x + 0.02, y, nombre, color=t["texto"], fontsize=10, va="center")
        x += 0.03 + 0.0105 * len(nombre)


def guardar(fig, nombre, tema):
    os.makedirs(SALIDA, exist_ok=True)
    ruta = os.path.join(SALIDA, f"{nombre}_{tema}.png")
    fig.savefig(ruta, dpi=150, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(ruta)


# ---------------------------------------------------------------- 1. Recursos 2D vs 3D
def recursos(tema):
    t = TEMAS[tema]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9, 3.4), facecolor=t["fondo"])
    fig.subplots_adjust(left=0.13, right=0.97, top=0.66, bottom=0.14, wspace=0.35)
    titulo(fig, t, "Costo de un mapeo en la Orin: 2D (LIDAR) vs 3D (cámara)",
           "Medido el 4-dic-2026 con los comandos del servicio, sin el driver de cada sensor")
    leyenda(fig, t, [("2D · LIDAR", t["s1"]), ("3D · cámara", t["s2"])], y=0.76)
    paneles = [(a1, "RAM que pierde el sistema (GB)", [0.49, 1.31], 1.6, "{:.2f} GB"),
               (a2, "CPU (% de un núcleo; hay 6)", [52, 151], 185, "{:.0f} %")]
    for ax, nombre, vals, tope, fmt in paneles:
        ejes(ax, t)
        for i, (v, c) in enumerate(zip(vals, (t["s1"], t["s2"]))):
            barra(ax, 0, 1 - i - 0.32, v, 0.64, c)
            ax.text(v + tope * 0.02, 1 - i, fmt.format(v), color=t["texto"], va="center", fontsize=11)
        ax.set_xlim(0, tope)
        ax.set_ylim(-0.6, 1.6)
        ax.set_yticks([1, 0], ["2D", "3D"])
        ax.set_title(nombre, color=t["texto"], fontsize=11, loc="left")
    guardar(fig, "recursos_2d_3d", tema)


# ---------------------------------------------------------------- 2. Enlace con la ESP32
def enlace(tema):
    t = TEMAS[tema]
    fig, ax = plt.subplots(figsize=(9, 3.8), facecolor=t["fondo"])
    fig.subplots_adjust(left=0.08, right=0.97, top=0.68, bottom=0.15)
    titulo(fig, t, "Enlace Orin ↔ ESP32 por WiFi: ida y vuelta de cada orden (ms)",
           "prueba_enlace 30 · antes y después de corregir la búsqueda de la IMU en el firmware (4-dic-2026)")
    leyenda(fig, t, [("Antes · pérdida 6.6 %", t["s2"]), ("Después · pérdida 0 %", t["s1"])], y=0.76)
    ejes(ax, t, rejilla="y")
    grupos = ["Mediana", "p95", "Máximo", "Mayor corte"]
    antes = [76, 752, 989, 1160]
    despues = [35, 149, 278, 329]
    w = 0.34
    for i, (a, d) in enumerate(zip(antes, despues)):
        for dx, v, c in ((-w / 2 - 0.01, a, t["s2"]), (w / 2 + 0.01, d, t["s1"])):
            barra(ax, i + dx - w / 2, 0, w, v, c, horizontal=False)
            ax.text(i + dx, v + 25, f"{v}", color=t["texto"], ha="center", fontsize=10)
    ax.axhline(1000, color=t["meta"], linewidth=1.5, linestyle=(0, (4, 3)))
    ax.text(3.62, 1020, "meta < 1 s", color=t["texto"], ha="right", va="bottom", fontsize=10)
    ax.axhline(150, color=t["texto2"], linewidth=1, linestyle=(0, (2, 3)))
    fig.text(0.97, 0.025, "Línea punteada gris: p95 > 150 ms = enlace lento (velocidad tope 30 %)",
             color=t["texto2"], ha="right", fontsize=9)
    ax.set_xticks(range(4), grupos)
    ax.set_xlim(-0.6, 3.65)
    ax.set_ylim(0, 1250)
    guardar(fig, "enlace_esp32", tema)


# ---------------------------------------------------------------- 3. Mejoras medidas
def mejoras(tema):
    t = TEMAS[tema]
    fig, axs = plt.subplots(1, 3, figsize=(9, 3.4), facecolor=t["fondo"])
    fig.subplots_adjust(left=0.07, right=0.98, top=0.62, bottom=0.14, wspace=0.55)
    titulo(fig, t, "Lo que cambió con cada mejora", "Simulación y mediciones en la Orin · error y tiempo: menor es mejor · piso explorado: mayor es mejor")
    leyenda(fig, t, [("Antes", t["s2"]), ("Ahora", t["s1"])], y=0.76)
    paneles = [
        ("Error del mapa 2D\nal moverse (cm)", ["Fija", "icp_odometry"], [50, 9], "{:.0f}"),
        ("Dibujar una vista\n(s, plano 21 × 20 m)", ["CPU", "GPU (CuPy)"], [1.0, 0.1], "{:.1f}"),
    ]
    for ax, (nombre, etiquetas, vals, fmt) in zip(axs, paneles):
        ejes(ax, t, rejilla="y")
        tope = max(vals) * 1.25
        for i, (v, c) in enumerate(zip(vals, (t["s2"], t["s1"]))):
            barra(ax, i - 0.3, 0, 0.6, v, c, horizontal=False)
            ax.text(i, v + tope * 0.03, fmt.format(v), color=t["texto"], ha="center", fontsize=11)
        ax.set_xticks([0, 1], etiquetas)
        ax.set_xlim(-0.6, 1.6)
        ax.set_ylim(0, tope)
        ax.set_title(nombre, color=t["texto"], fontsize=10.5, loc="left")
    # Cobertura del piso explorando: rangos medidos (no hay un solo número).
    ax = axs[2]
    ejes(ax, t, rejilla="y")
    for i, (lo, hi, c) in enumerate(((65, 94, t["s2"]), (95, 100, t["s1"]))):
        ax.plot([i, i], [lo, hi], color=c, linewidth=6, solid_capstyle="round")
        ax.text(i + 0.22, (lo + hi) / 2, f"{lo}–{hi} %", color=t["texto"], va="center", fontsize=10)
    ax.set_xticks([0, 1], ["Sin fronteras", "Fronteras"])
    ax.set_xlim(-0.5, 1.9)
    ax.set_ylim(50, 105)
    ax.set_title("Piso explorado, casa\nsimulada 10 × 8 m (%)", color=t["texto"], fontsize=10.5, loc="left")
    guardar(fig, "mejoras", tema)


# ---------------------------------------------------------------- 4. Pruebas automáticas
def pruebas(tema):
    t = TEMAS[tema]
    datos = [("Firma HMAC C = Python", 199), ("Calibración (ESP32 simulada)", 68),
             ("Consola web (gateway)", 41),
             ("Puente Orin ↔ ESP32", 36), ("Mapeo 3D / Cámara + LIDAR", 28),
             ("Explorar de punta a punta", 24), ("Agente: escenarios simulados", 24),
             ("Consola en Chromium real", 21)]
    fig, ax = plt.subplots(figsize=(9, 4.2), facecolor=t["fondo"])
    fig.subplots_adjust(left=0.30, right=0.95, top=0.80, bottom=0.06)
    titulo(fig, t, "Pruebas que pasan sin el robot", "Casos superados por cada banco de pruebas (todos al 100 %)")
    ejes(ax, t)
    for i, (n, v) in enumerate(datos):
        y = len(datos) - 1 - i
        barra(ax, 0, y - 0.32, v, 0.64, t["s1"])
        ax.text(v + 3, y, str(v), color=t["texto"], va="center", fontsize=10)
    ax.set_yticks(range(len(datos)), [n for n, _ in reversed(datos)], color=t["texto"])
    ax.set_xlim(0, 225)
    ax.set_ylim(-0.6, len(datos) - 0.4)
    guardar(fig, "pruebas", tema)


if __name__ == "__main__":
    for tema in TEMAS:
        recursos(tema)
        enlace(tema)
        mejoras(tema)
        pruebas(tema)
