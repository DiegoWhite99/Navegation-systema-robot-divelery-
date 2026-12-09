"""Cubo de vistas (Tk): FRENTE, DERECHA, ATRÁS, IZQUIERDA, ARRIBA y esquinas 2.5D.

- Clic en una cara: mira el mapa desde esa cara.
- Clic en una esquina de arriba (punto): vista en diagonal 2.5D desde esa esquina.
- Botones: girar 45°, inclinar, ARRIBA y 2.5D.
Solo usa tkinter y math (sirve con el Python del sistema y con el del venv).
yaw = hacia dónde se mira (0 = adelante del robot al empezar), pitch = inclinación (90 = arriba).
"""
import math
import tkinter as tk

PITCH_CARA = 18.0
PITCH_25D = 38.0
VISTA_INICIAL = (90.0, 90.0)          # desde arriba, x a la derecha (como el plano clásico)

# caras: normal hacia afuera -> (nombre, yaw al mirarla)
CARAS = [((-1, 0, 0), "FRENTE", 0.0), ((1, 0, 0), "ATRÁS", 180.0),
         ((0, 1, 0), "DER", -90.0), ((0, -1, 0), "IZQ", 90.0), ((0, 0, 1), "ARRIBA", None)]


def base_camara(yaw, pitch):
    y, p = math.radians(yaw), math.radians(pitch)
    ade = (math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p))
    der = (math.sin(y), -math.cos(y), 0.0)
    arr = (der[1] * ade[2] - der[2] * ade[1], der[2] * ade[0] - der[0] * ade[2],
           der[0] * ade[1] - der[1] * ade[0])
    return der, arr, ade


def _punto(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def nombre_vista(yaw, pitch):
    if pitch >= 89.5:
        return "ARRIBA"
    yaw = (yaw + 180) % 360 - 180
    nombres = {0: "FRENTE", 90: "IZQUIERDA", -90: "DERECHA", 180: "ATRÁS", -180: "ATRÁS"}
    for a, n in nombres.items():
        if abs(yaw - a) < 1 and abs(pitch - PITCH_CARA) < 1:
            return n
    return f"2.5D · giro {yaw:+.0f}° · inclinación {pitch:.0f}°"


class CuboVistas(tk.Frame):
    """Widget: cubo clicable + fila de botones. al_cambiar(yaw, pitch) se llama en cada cambio."""

    def __init__(self, padre, al_cambiar, bg="#1c222a", fg="#dde3ea", acento="#42bdc2",
                 boton_bg="#262e38", tam=118, fuente=("DejaVu Sans", 9, "bold")):
        super().__init__(padre, bg=bg)
        self.al_cambiar = al_cambiar
        self.yaw, self.pitch = VISTA_INICIAL
        self.fg, self.acento, self.bg = fg, acento, bg
        self.fuente = fuente
        self.tam = tam
        self.cv = tk.Canvas(self, width=tam, height=tam, bg=bg, highlightthickness=0,
                            cursor="hand2")
        self.cv.pack(side="top")
        fila = tk.Frame(self, bg=bg)
        fila.pack(side="top", pady=(2, 0))
        for texto, accion in (("◀", lambda: self.girar(-45)), ("▲", lambda: self.inclinar(15)),
                              ("▼", lambda: self.inclinar(-15)), ("▶", lambda: self.girar(45))):
            tk.Button(fila, text=texto, command=accion, bg=boton_bg, fg=fg, relief="flat",
                      activebackground=acento, activeforeground="#0f1216", bd=0, width=2,
                      font=fuente, cursor="hand2").pack(side="left", padx=1)
        fila2 = tk.Frame(self, bg=bg)
        fila2.pack(side="top", pady=(2, 0))
        for texto, accion in (("ARRIBA", lambda: self.poner(VISTA_INICIAL[0], 90.0)),
                              ("2.5D", lambda: self.poner(45.0, PITCH_25D))):
            tk.Button(fila2, text=texto, command=accion, bg=boton_bg, fg=fg, relief="flat",
                      activebackground=acento, activeforeground="#0f1216", bd=0,
                      font=fuente, cursor="hand2", padx=6).pack(side="left", padx=1)
        self.dibujar()

    # ---------------------------------------------------------- acciones
    def poner(self, yaw, pitch, avisar=True):
        self.yaw = (yaw + 180) % 360 - 180
        self.pitch = max(5.0, min(90.0, pitch))
        self.dibujar()
        if avisar:
            self.al_cambiar(self.yaw, self.pitch)

    def girar(self, grados):
        self.poner(self.yaw + grados, self.pitch if self.pitch < 89.5 else PITCH_25D)

    def inclinar(self, grados):
        self.poner(self.yaw, self.pitch + grados)

    # ---------------------------------------------------------- dibujo
    def dibujar(self):
        c = self.cv
        c.delete("all")
        # el cubo se dibuja algo inclinado aunque la vista sea desde arriba,
        # para que siempre se vean (y se puedan pulsar) las caras de los lados
        yaw_d = self.yaw if self.pitch < 89.5 else VISTA_INICIAL[0]
        der, arr, ade = base_camara(yaw_d, min(self.pitch, 55.0))
        t = self.tam
        esc = t * 0.26

        def pantalla(p):
            return t / 2 + _punto(p, der) * esc, t / 2 - _punto(p, arr) * esc

        caras = []
        for n, nombre, yaw_cara in CARAS:
            if _punto(n, ade) >= -1e-6:          # mirando hacia atrás: no se ve
                continue
            # 4 esquinas de la cara
            eje = [i for i in range(3) if n[i] == 0]
            esquinas = []
            for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                p = list(n)
                p[eje[0]], p[eje[1]] = a, b
                esquinas.append(pantalla(p))
            profundidad = _punto(n, ade)
            caras.append((profundidad, n, nombre, yaw_cara, esquinas))
        caras.sort(key=lambda c_: -c_[0])
        actual = nombre_vista(self.yaw, self.pitch)
        for prof, n, nombre, yaw_cara, esquinas in caras:
            luz = min(1.0, 0.45 + 0.55 * (-prof))
            activa = actual.startswith(nombre) or (nombre == "DER" and actual == "DERECHA") or \
                (nombre == "IZQ" and actual == "IZQUIERDA")
            base = (66, 189, 194) if activa else (70, 86, 106)
            color = "#%02x%02x%02x" % tuple(int(v * luz) for v in base)
            pts = [v for e in esquinas for v in e]
            item = c.create_polygon(pts, fill=color, outline="#0f1216", width=2)
            cx = sum(e[0] for e in esquinas) / 4
            cy = sum(e[1] for e in esquinas) / 4
            txt = c.create_text(cx, cy, text=nombre, fill=self.fg if not activa else "#0f1216",
                                font=self.fuente)
            if -prof < 0.25:                  # cara muy de canto: sin texto
                c.itemconfigure(txt, state="hidden")
            vista = (0.0 if yaw_cara is None else yaw_cara,
                     90.0 if yaw_cara is None else PITCH_CARA)
            if yaw_cara is None:
                vista = (self.yaw if self.pitch < 89.5 else VISTA_INICIAL[0], 90.0)
            for it in (item, txt):
                c.tag_bind(it, "<Button-1>", lambda _e, v=vista: self.poner(*v))
        # esquinas de arriba: vistas 2.5D en diagonal
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            p = (sx, sy, 1)
            if _punto((sx, sy, 0), ade) > 0.3:
                continue                       # esquina de atrás (tapada)
            x, y = pantalla(p)
            yaw_e = math.degrees(math.atan2(-sy, -sx))
            r = 5
            it = c.create_oval(x - r, y - r, x + r, y + r, fill=self.acento, outline="#0f1216",
                               width=2)
            c.tag_bind(it, "<Button-1>", lambda _e, v=(yaw_e, PITCH_25D): self.poner(*v))
