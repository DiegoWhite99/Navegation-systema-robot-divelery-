#!/usr/bin/env python3
"""Visor de mapas guardados en 2D / 2.5D, dibujado en la GPU de la Orin (CUDA).

Sirve igual en la pantalla de la Orin y en un PC por "ssh -Y": la GPU de la Orin dibuja
y solo viaja la imagen terminada (nada de OpenGL por la red, no se cuelga).

  ratón izquierdo + arrastrar   girar (izq/der) e inclinar (arriba/abajo)
  ratón derecho + arrastrar     mover el mapa
  rueda                         acercar / alejar
  cubo (arriba a la derecha)    FRENTE · DER · ATRÁS · IZQ · ARRIBA · esquinas 2.5D
  flechas  girar/inclinar · + / - zoom · r volver a arriba · q o Esc cerrar

Uso: visor_mapa.py <mapa.db | mapa_cloud.ply> [nombre]
"""
import json
import os
import queue
import sys
import threading
import time
import tkinter as tk

from PIL import Image, ImageTk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cubo_vistas  # noqa: E402

BG, PANEL, TEXTO, TENUE, CIAN, AMBAR = "#14181e", "#1c222a", "#dde3ea", "#8b97a6", "#42bdc2", "#f28f29"


def leer_json(ruta, defecto):
    try:
        with open(ruta, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return defecto


class Visor(tk.Tk):
    def __init__(self, ruta, nombre=None):
        super().__init__(className="robot_visor_mapa")
        if ruta.endswith(".db"):
            self.base = ruta[:-3]
        elif ruta.endswith("_cloud.ply"):
            self.base = ruta[:-len("_cloud.ply")]
        else:
            self.base = os.path.splitext(ruta)[0]
        self.ply = self.base + "_cloud.ply"
        info = leer_json(self.base + "_info.json", {})
        self.nombre = nombre or info.get("nombre") or os.path.basename(self.base)
        self.title(f"Mapa 3D · {self.nombre}")
        self.configure(bg=BG)
        self.geometry("1180x800")
        self.minsize(640, 460)

        self.yaw, self.pitch = cubo_vistas.VISTA_INICIAL
        self.zoom, self.centro_uv = 1.0, None
        self.escena = None
        self._img = None
        self._pedidos = queue.Queue()
        self._resultados = queue.Queue()
        self._ultimo_pedido = None
        self._arrastre = None

        # --- cabecera
        cab = tk.Frame(self, bg=PANEL)
        cab.pack(fill="x")
        tk.Label(cab, text=f"🧊  {self.nombre}", bg=PANEL, fg=TEXTO,
                 font=("DejaVu Sans", 14, "bold")).pack(side="left", padx=14, pady=8)
        self.lbl_vista = tk.Label(cab, text="", bg=PANEL, fg=CIAN, font=("DejaVu Sans", 11, "bold"))
        self.lbl_vista.pack(side="left", padx=10)
        tk.Button(cab, text="✕  CERRAR", command=self.destroy, bg="#323d4b", fg=TEXTO, relief="flat",
                  bd=0, padx=10, font=("DejaVu Sans", 10, "bold")).pack(side="right", padx=10)
        self.modo = "real"
        self.btn_calor = tk.Button(cab, text="🔥 CALOR", command=self._alternar_calor,
                                   bg="#323d4b", fg=TEXTO, relief="flat", bd=0, padx=10,
                                   activebackground=AMBAR, font=("DejaVu Sans", 10, "bold"))
        self.btn_calor.pack(side="right", padx=(0, 4))
        self.lbl_estado = tk.Label(cab, text="", bg=PANEL, fg=TENUE, font=("DejaVu Sans", 9))
        self.lbl_estado.pack(side="right", padx=10)

        # --- imagen + cubo encima
        self.cv = tk.Canvas(self, bg="#0c1016", highlightthickness=0, cursor="fleur")
        self.cv.pack(fill="both", expand=True)
        self.cubo = cubo_vistas.CuboVistas(self.cv, self._vista_cubo, bg="#0c1016")
        self.cubo.place(relx=1.0, x=-12, y=12, anchor="ne")
        ayuda = ("arrastrar: girar · clic derecho + arrastrar: mover · rueda: zoom · "
                 "r: arriba · q: cerrar")
        tk.Label(self, text=ayuda, bg=BG, fg=TENUE, font=("DejaVu Sans", 9)).pack(fill="x", pady=3)

        self.cv.bind("<Configure>", lambda _e: self.pedir())
        self.cv.bind("<ButtonPress-1>", self._ini_girar)
        self.cv.bind("<B1-Motion>", self._girar)
        self.cv.bind("<ButtonRelease-1>", lambda _e: self._fin())
        self.cv.bind("<ButtonPress-3>", self._ini_mover)
        self.cv.bind("<B3-Motion>", self._mover)
        self.cv.bind("<ButtonRelease-3>", lambda _e: self._fin())
        self.cv.bind("<Button-4>", lambda _e: self._zoom(1.15))
        self.cv.bind("<Button-5>", lambda _e: self._zoom(1 / 1.15))
        self.cv.bind("<MouseWheel>", lambda e: self._zoom(1.15 if e.delta > 0 else 1 / 1.15))
        for tecla, f in (("<Left>", lambda: self._rot(-15, 0)), ("<Right>", lambda: self._rot(15, 0)),
                         ("<Up>", lambda: self._rot(0, 10)), ("<Down>", lambda: self._rot(0, -10)),
                         ("<plus>", lambda: self._zoom(1.2)), ("<KP_Add>", lambda: self._zoom(1.2)),
                         ("<minus>", lambda: self._zoom(1 / 1.2)),
                         ("<KP_Subtract>", lambda: self._zoom(1 / 1.2)),
                         ("r", lambda: self._poner(*cubo_vistas.VISTA_INICIAL, reiniciar=True)),
                         ("q", self.destroy), ("<Escape>", self.destroy)):
            self.bind(tecla, lambda _e, f=f: f())

        self._mensaje("Cargando el mapa y preparando la GPU…")
        threading.Thread(target=self._trabajador, daemon=True).start()
        self.after(40, self._revisar)

    # ---------------------------------------------------------- GPU (un solo hilo)
    def _trabajador(self):
        try:
            import vista_mapa as vm
            self.vm = vm
            t = time.time()
            xyz, rgb = vm.cargar_ply(self.ply)
            objetos = [o for o in leer_json(self.base + "_objetos.json", {}).get("objetos", [])
                       if o.get("veces_visto", 99) >= 5]
            lugares = leer_json(self.base + "_info.json", {}).get("lugares", [])
            self.escena = vm.Escena(xyz, rgb, objetos=objetos, lugares=lugares)
            self.escena.camino = [tuple(p) for p in
                                  leer_json(self.base + "_plano.json", {}).get("camino", [])]
            vm.render(self.escena, 45, 38, 320, 240)            # calienta la GPU (kernels)
            self._resultados.put(("listo", f"{len(self.escena.xyz):,} puntos · "
                                           f"{'GPU CUDA' if vm.GPU else 'CPU'} · "
                                           f"cargado en {time.time() - t:.1f} s"))
        except Exception as e:  # noqa: BLE001
            self._resultados.put(("error", f"No pude abrir el mapa: {e}"))
            return
        while True:
            pedido = self._pedidos.get()
            while not self._pedidos.empty():                  # solo el más reciente
                pedido = self._pedidos.get()
            if pedido is None:
                return
            yaw, pitch, W, H, zoom, centro, rapido, modo = pedido
            try:
                t = time.time()
                f = 0.5 if rapido else 1.0
                img, meta = vm.render(self.escena, yaw, pitch, max(64, int(W * f)),
                                      max(48, int(H * f)), zoom=zoom, centro_uv=centro,
                                      modo=modo)
                self._resultados.put(("imagen", (img, meta, rapido, time.time() - t)))
            except Exception as e:  # noqa: BLE001
                self._resultados.put(("error", f"Error al dibujar: {e}"))

    def pedir(self, rapido=False):
        if self.escena is None:
            return
        W, H = self.cv.winfo_width(), self.cv.winfo_height()
        if W < 20 or H < 20:
            return
        pedido = (self.yaw, self.pitch, W, H, self.zoom, self.centro_uv, rapido, self.modo)
        if pedido != self._ultimo_pedido:
            self._ultimo_pedido = pedido
            self._pedidos.put(pedido)
        self.lbl_vista.configure(text=cubo_vistas.nombre_vista(self.yaw, self.pitch))

    def _revisar(self):
        try:
            while True:
                tipo, dato = self._resultados.get_nowait()
                if tipo == "listo":
                    self.lbl_estado.configure(text=dato)
                    self.pedir()
                elif tipo == "error":
                    self._mensaje(dato)
                    self.lbl_estado.configure(text="")
                else:
                    img, meta, rapido, dt = dato
                    self.meta = meta
                    im = Image.fromarray(img)
                    W, H = self.cv.winfo_width(), self.cv.winfo_height()
                    if rapido:
                        im = im.resize((W, H), Image.BILINEAR)
                    self._img = ImageTk.PhotoImage(im)
                    self.cv.delete("img")
                    self.cv.delete("msg")
                    self.cv.create_image(0, 0, image=self._img, anchor="nw", tags="img")
                    self.cv.tag_lower("img")
                    if not rapido:
                        txt = self.lbl_estado.cget("text").split(" · dibujo")[0]
                        self.lbl_estado.configure(text=f"{txt} · dibujo {dt * 1000:.0f} ms")
        except queue.Empty:
            pass
        except tk.TclError:
            return
        self.after(30, self._revisar)

    def _mensaje(self, texto):
        self.cv.delete("msg")
        self.cv.create_text(590, 380, text=texto, fill=TENUE, font=("DejaVu Sans", 14),
                            tags="msg", justify="center")

    # ---------------------------------------------------------- vistas
    def _poner(self, yaw, pitch, reiniciar=False):
        self.yaw, self.pitch = (yaw + 180) % 360 - 180, max(5.0, min(90.0, pitch))
        if reiniciar:
            self.zoom, self.centro_uv = 1.0, None
        self.cubo.poner(self.yaw, self.pitch, avisar=False)
        self.pedir()

    def _alternar_calor(self):
        self.modo = "real" if self.modo == "calor" else "calor"
        on = self.modo == "calor"
        self.btn_calor.configure(bg=AMBAR if on else "#323d4b", fg="#0f1216" if on else TEXTO,
                                 text="🔥 CALOR ✓" if on else "🔥 CALOR")
        self.pedir()

    def _vista_cubo(self, yaw, pitch):
        self.centro_uv = None             # vista nueva: encuadrar todo el mapa
        self.yaw, self.pitch = yaw, pitch
        self.pedir()

    def _rot(self, dyaw, dpitch):
        self._poner(self.yaw + dyaw, self.pitch + dpitch)

    def _zoom(self, f):
        self.zoom = max(0.3, min(12.0, self.zoom * f))
        self.pedir()

    def _ini_girar(self, e):
        self._arrastre = ("girar", e.x, e.y, self.yaw, self.pitch)
        self.cv.focus_set()

    def _girar(self, e):
        if not self._arrastre or self._arrastre[0] != "girar":
            return
        _, x0, y0, yaw0, pitch0 = self._arrastre
        self.yaw = (yaw0 - (e.x - x0) * 0.4 + 180) % 360 - 180
        self.pitch = max(5.0, min(90.0, pitch0 + (e.y - y0) * 0.3))
        self.centro_uv = None
        self.cubo.poner(self.yaw, self.pitch, avisar=False)
        self.pedir(rapido=True)

    def _ini_mover(self, e):
        if not hasattr(self, "meta"):
            return
        self._arrastre = ("mover", e.x, e.y, self.meta["u0"], self.meta["v0"], self.meta["s"])

    def _mover(self, e):
        if not self._arrastre or self._arrastre[0] != "mover":
            return
        _, x0, y0, u0, v0, s = self._arrastre
        self.centro_uv = (u0 - (e.x - x0) / s, v0 + (e.y - y0) / s)
        self.pedir(rapido=True)

    def _fin(self):
        self._arrastre = None
        self._ultimo_pedido = None
        self.pedir()

    def destroy(self):
        self._pedidos.put(None)
        super().destroy()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    Visor(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None).mainloop()
