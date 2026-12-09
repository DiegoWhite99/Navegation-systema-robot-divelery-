#!/usr/bin/env python3
"""Genera el informe de arquitectura del Robot Delivery (HTML con diagramas SVG -> PDF).

Uso:  python3 generar.py          -> arquitectura.html y Arquitectura_Robot_Delivery.pdf
El PDF lo imprime Chromium sin pantalla (snap: el archivo tiene que quedar bajo $HOME).
"""
import html
import os
import shutil
import subprocess
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
FECHA = "9 de diciembre de 2026"

# Paleta por capa: (relleno, borde, texto)
P = {
    "usr": ("#f1f5f9", "#64748b", "#1e293b"),
    "web": ("#dbeafe", "#2563eb", "#1e3a8a"),
    "orq": ("#ede9fe", "#7c3aed", "#4c1d95"),
    "ros": ("#dcfce7", "#16a34a", "#14532d"),
    "mot": ("#ffedd5", "#ea580c", "#7c2d12"),
    "dat": ("#fef3c7", "#d97706", "#78350f"),
    "gpu": ("#fce7f3", "#db2777", "#831843"),
    "seg": ("#fee2e2", "#dc2626", "#7f1d1d"),
    "gris": ("#f8fafc", "#94a3b8", "#334155"),
}


def e(s):
    return html.escape(str(s), quote=True)


def defs():
    m = "".join(
        f'<marker id="m-{k}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
        f'markerHeight="7" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{v[1]}"/></marker>'
        for k, v in P.items())
    return f"<defs>{m}</defs>"


def texto(x, y, s, tam=11, color="#334155", peso=400, anc="middle", mono=False, fondo=False):
    fam = ' font-family="DejaVu Sans Mono, monospace"' if mono else ""
    halo = ' stroke="#ffffff" stroke-width="4" paint-order="stroke" stroke-linejoin="round"' if fondo else ""
    return (f'<text x="{x}" y="{y}" font-size="{tam}" fill="{color}" font-weight="{peso}" '
            f'text-anchor="{anc}"{fam}{halo}>{e(s)}</text>')


def caja(x, y, w, h, titulo, lineas=(), c="web", tam=13.5, sub=10.5, grueso=1.6, punteado=False, rx=9):
    """Caja con título en negrita y líneas debajo. Una línea que empieza con '`' va en monoespaciada."""
    f, b, t = P[c]
    d = ' stroke-dasharray="6 4"' if punteado else ""
    out = [f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{f}" stroke="{b}" stroke-width="{grueso}"{d}/>']
    paso = sub + 3.5
    total = tam + len(lineas) * paso
    y0 = y + h / 2 - total / 2 + tam * 0.82
    cx = x + w / 2
    out.append(texto(cx, y0, titulo, tam, t, 700))
    for i, l in enumerate(lineas):
        mono = l.startswith("`")
        out.append(texto(cx, y0 + 4 + (i + 1) * paso, l.lstrip("`"), sub - (0.6 if mono else 0), t, 400, mono=mono))
    return "".join(out)


def rombo(cx, cy, w, h, titulo, lineas=(), c="dat"):
    f, b, t = P[c]
    pts = f"{cx},{cy - h / 2} {cx + w / 2},{cy} {cx},{cy + h / 2} {cx - w / 2},{cy}"
    out = [f'<polygon points="{pts}" fill="{f}" stroke="{b}" stroke-width="1.6"/>']
    out.append(texto(cx, cy - 2 if lineas else cy + 4, titulo, 12.5, t, 700))
    for i, l in enumerate(lineas):
        out.append(texto(cx, cy + 13 + i * 13, l, 10, t))
    return "".join(out)


def zona(x, y, w, h, etiqueta, c="ros"):
    f, b, t = P[c]
    return (f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{f}" fill-opacity="0.35" '
            f'stroke="{b}" stroke-width="1.3" stroke-dasharray="7 5"/>'
            + texto(x + 12, y + 17, etiqueta, 11.5, t, 700, anc="start"))


def flecha(pts, c="gris", etq=None, lx=None, ly=None, punteado=False, doble=False, ancho=1.8,
           anc="middle", tam=10.5, color_etq=None):
    b = P[c][1]
    d = ' stroke-dasharray="5 4"' if punteado else ""
    ini = f' marker-start="url(#m-{c})"' if doble else ""
    p = " ".join(f"{x},{y}" for x, y in pts)
    out = f'<polyline points="{p}" fill="none" stroke="{b}" stroke-width="{ancho}"{d}{ini} marker-end="url(#m-{c})" stroke-linejoin="round"/>'
    if etq:
        if lx is None:
            (x1, y1), (x2, y2) = pts[0], pts[-1]
            lx, ly = (x1 + x2) / 2, (y1 + y2) / 2 - 6
        for i, linea in enumerate(etq.split("\n")):
            out += texto(lx, ly + i * (tam + 3), linea, tam, color_etq or P[c][2], 500, anc=anc, fondo=True)
    return out


def svg(w, h, cuerpo):
    return (f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" '
            f'font-family="Ubuntu Sans, DejaVu Sans, sans-serif">{defs()}{cuerpo}</svg>')


# ---------------------------------------------------------------- diagramas

def d_vista_general():
    s = []
    # Fila de arriba: usuario -> consola -> robot_web -> ESP32
    s.append(caja(20, 40, 170, 80, "Navegador", ["PC o celular", "`http://IP:6080"], "usr"))
    s.append(caja(250, 30, 220, 110, "Consola web", ["panel_url.py · :6080", "clave, sesión, CSP", "proxy /api · /sistema"], "web"))
    s.append(caja(530, 30, 250, 110, "robot_web.py · :6395", ["API: motores, mapeo, agente,", "calibración, vistas de mapas", "esp32_puente.py (UDP firmado)"], "web"))
    s.append(caja(880, 30, 200, 110, "ESP32-S3 · firmware v3", ["PID · watchdog 0.5 s", "órdenes firmadas (HMAC)", "WiFi 2.4 GHz"], "mot"))
    s.append(caja(880, 185, 200, 85, "Tracción", ["2 × ZS-X11H + motores BLDC", "Hall (≤ 3.3 V) · IMU"], "mot"))
    s.append(flecha([(190, 80), (250, 80)], "usr", "HTTP", 220, 72))
    s.append(flecha([(470, 85), (530, 85)], "web", "/api", 500, 77))
    s.append(flecha([(780, 85), (880, 85)], "mot", "UDP 4210", 830, 77))
    s.append(texto(830, 104, "WiFi del lugar", 9.5, P["mot"][2], fondo=True))
    s.append(flecha([(980, 140), (980, 185)], "mot", "PWM · dirección", 1000, 167, anc="start"))
    s.append(flecha([(1040, 185), (1040, 140)], "mot"))
    # Bus de archivos
    s.append(caja(250, 185, 530, 60, "/dev/shm/panel_slam/ — bus de archivos", [
        "estado.json · pedidos/ · plano.png · lidar.json · agente.json · profundidad.jpg"], "dat"))
    s.append(flecha([(360, 140), (360, 185)], "dat", "lee lidar,\nprofundidad", 368, 158, anc="start", tam=9.5))
    s.append(flecha([(655, 140), (655, 185)], "dat", "pedidos ↓\n↑ estado", 663, 158, anc="start", doble=True, tam=9.5))
    # Orquestadores
    s.append(caja(250, 290, 170, 90, "Panel Tk", ["slam_control_panel.py", "ssh -Y · solo 3D"], "orq"))
    s.append(caja(430, 290, 170, 90, "robot-mapeo", ["servicio de usuario", "orquestador sin ventana", "2D · 3D · Cámara+LIDAR"], "orq"))
    s.append(caja(610, 290, 170, 90, "agente_ros.py", ["Explorar solo", "LIDAR + fronteras"], "orq"))
    for x in (335, 515, 695):
        s.append(flecha([(x, 290), (x, 245)], "orq", doble=True))
    s.append(flecha([(780, 335), (825, 335), (825, 120), (780, 120)], "mot", "/api/manejar\norigen: agente", 832, 220,
                    punteado=True, anc="start", tam=9.5))
    s.append(caja(20, 300, 170, 70, "PC Linux", ["`ssh -Y robotic delivery"], "usr"))
    s.append(flecha([(190, 335), (250, 335)], "usr", "X11", 220, 327))
    # ROS 2
    s.append(zona(20, 420, 760, 135, "ROS 2 Jazzy — nodos que lanza y mata el orquestador", "ros"))
    nodos = [("astra_camera", "RGB + prof."), ("ydlidar", "/scan"), ("icp_odometry", "/odom"),
             ("slam_toolbox", "/map 2D"), ("RTAB-Map", "SLAM 3D"), ("detector", "YOLO · GPU"), ("mapa_web.py", "plano, lidar")]
    x = 33
    for n, sub in nodos:
        s.append(caja(x, 448, 98, 56, n, [sub], "ros", tam=11.5, sub=9.5))
        x += 106
    s.append(texto(400, 538, "temas: /scan · /odom · /map · /rtabmap/cloud_map · /rtabmap/mapPath · /deteccion/* · TF", 10.5, P["ros"][2]))
    s.append(flecha([(515, 380), (515, 420)], "ros", "lanza / mata", 523, 404, anc="start", tam=9.5))
    s.append(flecha([(335, 380), (335, 420)], "ros"))
    # Columna derecha
    s.append(caja(880, 300, 200, 80, "Cosmos Reason 2 (2B)", ["cosmos-vision · :8090", "bajo demanda · ~2.7 GB"], "gpu"))
    s.append(caja(880, 420, 200, 58, "Disco: mapas/", ["2d · 3d · proyecto · papelera"], "dat"))
    s.append(caja(880, 495, 200, 60, "Sensores USB", ["Astra Pro · YDLIDAR X2"], "ros"))
    s.append(flecha([(780, 449), (880, 449)], "dat", "guarda", 830, 441))
    s.append(flecha([(880, 525), (780, 525)], "ros", "datos", 830, 517))
    return svg(1100, 560, "".join(s))


def d_red():
    s = []
    s.append(caja(420, 25, 260, 75, "WiFi WIFICUN_ADMIN", ["router del lugar · 10.3.8.0/24", "2.4 GHz (canales 1, 6, 11) y 5 GHz"], "gris", grueso=2))
    s.append(caja(60, 25, 250, 75, "PC del usuario", ["navegador → consola :6080", "ssh -Y (panel Tk)"], "usr"))
    s.append(flecha([(310, 62), (420, 62)], "usr", doble=True))
    s.append(caja(40, 170, 360, 190, "Jetson Orin Nano Super 8 GB", [
        "Ubuntu 24.04 · JetPack 7.2 · ROS 2 Jazzy · Python 3.12",
        "modo de energía 15 W",
        "IP fija 10.3.8.245 · WiFi 5 GHz (wlP1p1s0)",
        "cable de respaldo enP8p1s0",
        "puertos: 6080 consola · 6395 motores (solo local)",
        "8090 Cosmos (local)"], "web", tam=15, sub=11))
    s.append(caja(700, 170, 340, 140, "ESP32-S3", [
        "WiFi 2.4 GHz · órdenes por UDP 4210",
        "carga por WiFi (OTA 3232), solo en STOP",
        "firmware v3: HMAC-SHA256 + sesión",
        "watchdog 0.5 s · frena si pierde WiFi"], "mot", tam=15, sub=11))
    s.append(flecha([(470, 100), (330, 170)], "web", "5 GHz · −67 dBm", 350, 128, doble=True))
    s.append(flecha([(630, 100), (790, 170)], "mot", "2.4 GHz · −61 dBm", 760, 128, doble=True))
    s.append(flecha([(400, 255), (700, 255)], "mot", "UDP firmado: «CTRL FWD 40 s812 f…»", 550, 246, punteado=True))
    s.append(texto(550, 274, "(viaja por el router; respuestas también firmadas)", 9.5, P["mot"][2], fondo=True))
    # USB de la Orin
    s.append(caja(40, 430, 165, 80, "Orbbec Astra Pro", ["cámara RGB-D · USB", "mapeo 3D, profundidad"], "ros"))
    s.append(caja(225, 430, 175, 80, "YDLIDAR X2 / X2L", ["USB CP2102 (by-id)", "/scan 2D · ~7–12 Hz"], "ros"))
    s.append(caja(420, 340, 170, 60, "Bafle Bluetooth", ["voz Piper (guía)"], "gris"))
    s.append(flecha([(122, 360), (122, 430)], "ros", "USB", 130, 398, anc="start"))
    s.append(flecha([(312, 360), (312, 430)], "ros", "USB", 320, 398, anc="start"))
    s.append(flecha([(400, 345), (420, 360)], "gris"))
    # Motores
    s.append(caja(720, 370, 150, 65, "2 × ZS-X11H", ["controladores BLDC"], "mot"))
    s.append(caja(890, 370, 150, 65, "Motores BLDC", ["rueda izq. / der."], "mot"))
    s.append(caja(720, 465, 150, 55, "IMU", ["I²C"], "mot"))
    s.append(caja(890, 465, 150, 55, "Sensores Hall", ["≤ 3.3 V · IO8-13"], "mot"))
    s.append(flecha([(795, 310), (795, 370)], "mot"))
    s.append(flecha([(870, 402), (890, 402)], "mot"))
    s.append(flecha([(965, 435), (965, 465)], "mot"))
    s.append(flecha([(720, 492), (695, 492), (695, 290), (700, 290)], "mot"))
    s.append(flecha([(1040, 492), (1065, 492), (1065, 290), (1040, 290)], "mot"))
    s.append(texto(870, 545, "El cable USB de la ESP32 (CH341) solo se usa para la primera carga.", 10, P["seg"][2], 500))
    s.append(texto(225, 545, "El LIDAR se abre por /dev/serial/by-id, nunca por /dev/ttyUSB0.", 10, P["seg"][2], 500))
    return svg(1100, 555, "".join(s))


def d_secuencia():
    s = []
    carriles = [("Navegador", "nucleo.js", "usr"), ("Consola :6080", "panel_url.py", "web"),
                ("robot_web :6395", "ControlAgente", "web"), ("esp32_puente", "enlace + firma", "web"),
                ("ESP32-S3", "firmware v3", "mot"), ("Motores", "ZS-X11H + BLDC", "mot")]
    xs = [90, 270, 450, 630, 810, 990]
    for (t, sub, c), x in zip(carriles, xs):
        s.append(f'<line x1="{x}" y1="62" x2="{x}" y2="470" stroke="#cbd5e1" stroke-width="1.5" stroke-dasharray="4 4"/>')
        s.append(caja(x - 80, 8, 160, 54, t, [sub], c, tam=12.5, sub=10))

    def msg(i, a, b, y, etq, c="web", punteado=False):
        x1, x2 = xs[a], xs[b]
        dx = -4 if x2 > x1 else 4
        s.append(f'<circle cx="{x1}" cy="{y}" r="3.5" fill="{P[c][1]}"/>')
        s.append(flecha([(x1, y), (x2 + dx, y)], c, punteado=punteado))
        lineas = etq.split("\n")
        for k, l in enumerate(lineas):
            s.append(texto((x1 + x2) / 2, y - 7 - (len(lineas) - 1 - k) * 13, l, 10.5, P[c][2], 500, fondo=True))
        s.append(numero(18, y, i))

    def nota(i, k, y, linea, c="gris", w=300):
        s.append(caja(xs[k] - w / 2, y - 15, w, 30, "", [], c, rx=6))
        s.append(texto(xs[k], y + 4, linea, 10.5, P[c][2], 500))
        s.append(numero(18, y, i))

    def numero(x, y, i):
        return (f'<circle cx="{x}" cy="{y}" r="9" fill="#0f172a"/>'
                + texto(x, y + 3.8, i, 10, "#ffffff", 700))

    msg(1, 0, 1, 100, "tecla W → POST /api/manejar\n{FWD, 40 %} · cada 100 ms", "usr")
    msg(2, 1, 2, 135, "proxy (revisa Origin)", "web")
    nota(3, 2, 172, "orden de persona → quita el permiso al agente", "seg")
    msg(4, 2, 3, 212, "manejar(FWD, 40)", "web")
    nota(5, 3, 250, "enlace ok · lento → tope 30 % · caído → rechaza", "dat")
    msg(6, 3, 4, 292, "UDP «CTRL FWD 40 s812 f…» · CS6", "mot")
    nota(7, 4, 330, "firma válida, sesión, no repetida → PID", "mot", 270)
    msg(8, 4, 5, 370, "PWM + dirección", "mot")
    msg(9, 4, 3, 412, "respuesta firmada seq=812\n→ mide ida y vuelta (p95)", "mot", punteado=True)
    msg(10, 0, 4, 452, "soltar tecla / perder foco → /api/parar → STOP cada 50 ms hasta «OK STOP»", "seg")
    return svg(1100, 475, "".join(s))


def d_mapeo():
    s = []
    s.append(caja(20, 30, 190, 75, "Consola · Cockpit", ["botón Mapear:", "2D · 3D · Cámara + LIDAR"], "usr"))
    s.append(caja(250, 30, 190, 75, "POST /api/mapeo", ["robot_web valida:", "MAPEO_3D, quién es el dueño"], "web"))
    s.append(caja(480, 30, 150, 75, "pedidos/*.json", ["en /dev/shm"], "dat"))
    s.append(rombo(760, 67, 190, 80, "¿Panel Tk", ["abierto?"], "gris"))
    s.append(caja(900, 30, 180, 75, "Panel Tk atiende", ["mismo flujo 3D", "(el servicio queda pasivo)"], "orq"))
    s.append(flecha([(210, 67), (250, 67)], "usr"))
    s.append(flecha([(440, 67), (480, 67)], "web"))
    s.append(flecha([(630, 67), (665, 67)], "dat"))
    s.append(flecha([(855, 67), (900, 67)], "orq", "sí", 877, 59))
    s.append(caja(660, 160, 200, 70, "robot-mapeo atiende", ["escribe estado.json", "dueño: servicio"], "orq"))
    s.append(flecha([(760, 107), (760, 160)], "orq", "no", 770, 138, anc="start"))
    # Tres caminos
    s.append(caja(470, 290, 185, 82, "2D · LIDAR", ["bringup_launch.py", "icp_odometry + slam_toolbox"], "ros"))
    s.append(caja(672, 290, 185, 82, "3D · Cámara", ["Astra + RTAB-Map", "odometría visual · YOLO"], "ros"))
    s.append(caja(874, 290, 206, 82, "Cámara + LIDAR", ["odometría del LIDAR", "RTAB-Map con subscribe_scan"], "ros"))
    s.append(flecha([(720, 230), (562, 290)], "ros", "tipo 2d", 610, 262))
    s.append(flecha([(764, 230), (764, 290)], "ros", "3d", 776, 268, anc="start"))
    s.append(flecha([(810, 230), (977, 290)], "ros", "fusion", 925, 262))
    s.append(flecha([(990, 105), (990, 150), (880, 150), (800, 290)], "orq", punteado=True))
    # En vivo
    s.append(caja(20, 160, 400, 95, "Mientras mapea (en vivo)", [
        "estado.json cada ~300 ms · guía en texto y por voz",
        "plano.png + lidar.json → Cockpit (plano y radar)",
        "profundidad.jpg → vista de profundidad"], "dat"))
    s.append(flecha([(660, 195), (420, 195)], "dat", "estado, guía", 540, 187))
    s.append(flecha([(220, 160), (220, 105)], "usr", "la consola lo muestra", 228, 138, anc="start", tam=9.5))
    # Guardar
    s.append(caja(470, 420, 420, 85, "TERMINAR → guardar", [
        "2D: map_saver_cli → .pgm / .yaml + calidad2d (área, recorrido)",
        "3D: .db, objetos, nube .ply, plano y calidad",
        "si el LIDAR, la cámara o RTAB-Map mueren: guarda lo que haya"], "orq"))
    for x0, x1 in ((562, 562), (764, 700), (977, 860)):
        s.append(flecha([(x0, 372), (x1, 420)], "orq"))
    s.append(caja(915, 420, 165, 85, "mapas/", ["2d/mapa2d_AAAAMMDD…", "3d/mapa3d_AAAAMMDD…"], "dat"))
    s.append(flecha([(890, 462), (915, 462)], "dat"))
    s.append(caja(20, 300, 400, 95, "Pestaña Mapas", [
        "render_web.py (GPU, proceso aparte) → vista.png",
        "modos real y calor · ángulos con el cubo",
        "borrar → papelera/"], "web"))
    s.append(flecha([(997, 505), (997, 530), (220, 530), (220, 395)], "dat", "lista y dibuja los mapas guardados", 600, 524))
    return svg(1100, 540, "".join(s))


def d_pipelines():
    s = []
    cols = [
        ("Mapeo 2D · LIDAR", 20, [
            ("YDLIDAR X2", ["USB CP2102 · by-id"], "mot", "/scan · 7–12 Hz"),
            ("ydlidar_ros2_driver", ["driver del LIDAR"], "ros", "/scan"),
            ("icp_odometry", ["rtabmap_odom", "odom → base_footprint"], "ros", "/scan + TF"),
            ("slam_toolbox (async)", ["cierres de lazo · error ~8–10 cm (sim.)"], "ros", "/map"),
            ("mapa_web.py", ["plano.png · lidar.json"], "dat", "al terminar"),
            ("map_saver_cli", ["mapa2d_*.pgm / .yaml"], "dat", None)]),
        ("Mapeo 3D · Cámara", 385, [
            ("Orbbec Astra Pro", ["USB · RGB-D"], "mot", "RGB + profundidad"),
            ("astra_camera", ["parcheado para Jazzy"], "ros", "imágenes"),
            ("rgbd_odometry", ["odometría visual (RTAB-Map)"], "ros", "/odom"),
            ("rtabmap (SLAM)", ["cloud_map · map · mapPath"], "ros", "nube + recorrido"),
            ("mapa_web.py + detector YOLO", ["plano en vivo · objetos ubicados"], "gpu", "al terminar"),
            ("rtabmap-export", [".db · objetos · nube .ply · calidad"], "dat", None)]),
        ("Cámara + LIDAR (fusión)", 750, [
            ("YDLIDAR + Astra Pro", ["los dos sensores"], "mot", "/scan + imágenes"),
            ("bringup slam:=false camara:=true", ["TF base_footprint → camera_link", "(CAMARA_X/Y/Z, cabeceo)"], "ros", "/scan"),
            ("icp_odometry", ["la odometría la da el LIDAR"], "ros", "/odom"),
            ("rtabmap sin odom. visual", ["subscribe_scan · Grid/Sensor 2", "Grid/RayTracing true"], "ros", "nube + grilla"),
            ("mapa_web.py", ["plano en vivo"], "dat", "al terminar"),
            ("mapa3d_*", ["sensores: camara+lidar"], "dat", None)]),
    ]
    W, H, G = 330, 58, 25
    for titulo, x, cajas in cols:
        s.append(texto(x + W / 2, 18, titulo, 14, "#0f172a", 700))
        y = 34
        for t, lineas, c, etq in cajas:
            s.append(caja(x, y, W, H, t, lineas, c, tam=12.5, sub=10))
            if etq:
                s.append(flecha([(x + W / 2, y + H), (x + W / 2, y + H + G)], c if c != "mot" else "ros"))
                s.append(texto(x + W / 2 + 10, y + H + 16, etq, 10, "#475569", 500, anc="start", mono=True, fondo=True))
            y += H + G
    return svg(1100, 530, "".join(s))


def d_agente():
    s = []
    s.append(caja(30, 30, 220, 55, "/scan del LIDAR", ["puntos frescos · si no, STOP"], "ros"))
    s.append(caja(30, 130, 220, 90, "agente.py · paso()", ["pasillo = ancho del robot + margen", "margen duro 4 cm (frena)", "margen 8 cm (va despacio)"], "orq"))
    s.append(caja(30, 265, 220, 75, "POST /api/manejar", ["origen: agente · cada 0.1 s", "tope 40 %"], "web"))
    s.append(caja(30, 385, 220, 100, "ControlAgente (robot_web)", ["permiso: botón EXPLORAR", "lo quita: orden de persona,", "DETENER o 2 s sin latido", "→ el agente se apaga"], "seg"))
    s.append(caja(290, 30, 220, 55, "/map + TF", ["slam_toolbox · map → base_footprint"], "ros"))
    s.append(caja(290, 130, 220, 90, "fronteras.py · cada 2 s", ["grilla 10 cm · Dijkstra", "va por el medio de pasillos", "veta metas que no se borran"], "orq"))
    s.append(caja(290, 265, 220, 75, "Cierre", ["sin fronteras 3 planes seguidos", "→ fin: completo"], "orq"))
    s.append(caja(290, 385, 220, 100, "agente.json", ["estado · cmd · frente_m", "objetivo · frontera", "hasta 180 puntos del LIDAR", "→ radar del Cockpit"], "dat"))
    s.append(flecha([(140, 85), (140, 130)], "ros"))
    s.append(flecha([(140, 220), (140, 265)], "orq", "Orden", 150, 247, anc="start"))
    s.append(flecha([(140, 340), (140, 385)], "web"))
    s.append(flecha([(400, 85), (400, 130)], "ros"))
    s.append(flecha([(290, 175), (250, 175)], "orq", "rumbo", 270, 167))
    s.append(flecha([(400, 220), (400, 265)], "orq"))
    s.append(flecha([(400, 340), (400, 385)], "dat", "escribe", 410, 367, anc="start"))
    # Máquina de estados
    s.append(zona(555, 10, 530, 510, "Máquina de estados del agente", "orq"))
    st = {
        "AVANZA": (600, 55, 160, 46, "orq"), "OBSTACULO": (890, 55, 170, 46, "dat"),
        "BUSCA": (890, 215, 170, 46, "orq"), "GIRA": (600, 215, 160, 46, "orq"),
        "RETROCEDE": (600, 355, 160, 46, "orq"), "ATASCADO": (890, 355, 170, 46, "seg"),
        "GIRO_INVERTIDO": (725, 445, 210, 52, "seg"),
    }
    for n, (x, y, w, h, c) in st.items():
        lin = ["STOP · agente_ros sale"] if n == "GIRO_INVERTIDO" else []
        s.append(caja(x, y, w, h, n, lin, c, tam=12.5, sub=9.5, rx=23))
    s.append(flecha([(760, 70), (890, 70)], "dat", "algo en el pasillo", 825, 62))
    s.append(flecha([(890, 88), (760, 88)], "orq", "se quitó", 825, 104))
    s.append(flecha([(975, 101), (975, 215)], "dat", "sigue ahí", 985, 155, anc="start"))
    s.append(texto(985, 168, "tras t_espera", 10.5, P["dat"][2], 500, anc="start", fondo=True))
    s.append(flecha([(890, 238), (760, 238)], "orq", "rumbo libre", 825, 230))
    s.append(texto(825, 254, "(cada 10°, hacia la frontera)", 9.5, P["orq"][2], fondo=True))
    s.append(flecha([(680, 215), (680, 101)], "orq", "frente libre y", 670, 150, anc="end"))
    s.append(texto(670, 163, "giró lo pedido", 10.5, P["orq"][2], 500, anc="end", fondo=True))
    s.append(flecha([(680, 261), (680, 355)], "orq", "sin espacio", 670, 305, anc="end"))
    s.append(texto(670, 318, "para girar", 10.5, P["orq"][2], 500, anc="end", fondo=True))
    s.append(flecha([(760, 360), (900, 261)], "orq", "salió", 810, 300))
    s.append(texto(820, 313, "(evita ±30°)", 9.5, P["orq"][2], fondo=True))
    s.append(flecha([(1030, 261), (1030, 355)], "seg", "nada libre", 1022, 315, anc="end"))
    s.append(flecha([(600, 238), (580, 238), (580, 471), (725, 471)], "seg", "gira al revés", 588, 420, anc="start"))
    s.append(texto(588, 433, "> 25°", 10.5, P["seg"][2], 500, anc="start", fondo=True))
    return svg(1100, 525, "".join(s))


def d_bus():
    """Quién escribe y quién lee en /dev/shm/panel_slam (radial: escritores -> bus -> lectores)."""
    s = []
    escr = [("Panel Tk / robot-mapeo", "estado.json", "orq"), ("robot_web", "pedidos/ · latido", "web"),
            ("mapa_web.py", "plano · lidar.json", "ros"), ("detector_objetos.py", "vista.ppm · profundidad", "gpu"),
            ("agente_ros.py", "agente.json", "orq")]
    lect = [("Consola web", "estado · plano · radar · video", "web"), ("robot_web", "estado · agente.json", "web"),
            ("Panel Tk / robot-mapeo", "pedidos/ · pedido_ojos", "orq"), ("agente_ros.py", "agente_latido", "orq"),
            ("mapa_web.py", "vista_pedida.json", "ros")]
    s.append(caja(420, 60, 260, 130, "/dev/shm/panel_slam/", ["memoria (tmpfs): rápido,", "sin desgaste del disco", "", "escritura .tmp + os.replace"], "dat", tam=15, sub=11))
    s.append(texto(130, 14, "ESCRIBEN", 11, "#64748b", 700))
    s.append(texto(970, 14, "LEEN", 11, "#64748b", 700))
    for i, (n, sub, c) in enumerate(escr):
        y = 24 + i * 42
        s.append(caja(20, y, 220, 36, n, [sub], c, tam=11, sub=9))
        s.append(flecha([(240, y + 18), (420, 125)], c, ancho=1.3))
    for i, (n, sub, c) in enumerate(lect):
        y = 24 + i * 42
        s.append(caja(860, y, 220, 36, n, [sub], c, tam=11, sub=9))
        s.append(flecha([(680, 125), (860, y + 18)], c, ancho=1.3))
    return svg(1100, 240, "".join(s))


def d_render():
    """Flujo de una vista de mapa guardado en la web."""
    s = []
    s.append(caja(10, 30, 175, 70, "Pestaña Mapas", ["GET /api/mapa/<base>/", "vista.png?modo=calor…"], "usr", tam=12, sub=9.5))
    s.append(caja(225, 30, 175, 70, "robot_web · Dibujante", ["un proceso aparte,", "reusado entre pedidos"], "web", tam=12, sub=9.5))
    s.append(rombo(505, 65, 150, 74, "¿RAM libre", ["≥ 1.2 GB?"], "gris"))
    s.append(caja(615, 30, 175, 70, "render_web.py", ["Python del venv", "1 línea JSON por pedido"], "gpu", tam=12, sub=9.5))
    s.append(caja(830, 15, 210, 45, "vista_mapa.py en GPU", ["CuPy · kernels CUDA"], "gpu", tam=11.5, sub=9))
    s.append(caja(830, 72, 210, 45, "respaldo en CPU", ["numpy si la GPU falla"], "gris", tam=11.5, sub=9))
    s.append(flecha([(185, 65), (225, 65)], "usr"))
    s.append(flecha([(400, 65), (430, 65)], "web"))
    s.append(flecha([(580, 65), (615, 65)], "gpu", "sí", 597, 57))
    s.append(flecha([(790, 55), (830, 40)], "gpu"))
    s.append(flecha([(790, 75), (830, 92)], "gris"))
    s.append(flecha([(505, 102), (505, 128)], "seg"))
    s.append(texto(505, 142, "no: error claro, no se arriesga la RAM", 10, P["seg"][2], 500))
    s.append(flecha([(935, 117), (935, 165), (100, 165), (100, 100)], "gpu", "PNG + cabeceras X-Vista-*  ·  se cierra solo tras 120 s sin pedidos", 700, 169, tam=9.5))
    return svg(1050, 178, "".join(s))


def d_ram():
    """Barras horizontales de RAM (una sola serie: un solo tono, etiquetas directas)."""
    datos = [("Cosmos Reason 2 (bajo demanda)", 2.7), ("Mapeo 3D (cámara)", 1.31),
             ("Vista de mapa en GPU", 0.53), ("Mapeo 2D (LIDAR)", 0.49), ("Vista de mapa en CPU", 0.175)]
    W, x0, maxv = 560, 230, 3.0
    s = [texto(0, 14, "RAM que usa cada parte (GB) · total de la Orin: 8 GB", 12.5, "#0f172a", 700, anc="start")]
    for g in (0, 1, 2, 3):
        x = x0 + g / maxv * (W - x0 - 60)
        s.append(f'<line x1="{x}" y1="28" x2="{x}" y2="{30 + len(datos) * 34}" stroke="#e2e8f0"/>')
        s.append(texto(x, 44 + len(datos) * 34, f"{g} GB", 10, "#64748b"))
    for i, (n, v) in enumerate(datos):
        y = 34 + i * 34
        w = v / maxv * (W - x0 - 60)
        s.append(texto(x0 - 10, y + 15, n, 11, "#334155", anc="end"))
        s.append(f'<path d="M{x0},{y + 3} h{w - 4} a4,4 0 0 1 4,4 v12 a4,4 0 0 1 -4,4 h{-(w - 4)} z" fill="#2563eb"/>')
        s.append(texto(x0 + w + 6, y + 15, f"{v:g} GB".replace(".", ","), 11, "#0f172a", 600, anc="start"))
    return svg(W, 60 + len(datos) * 34, "".join(s))


# ---------------------------------------------------------------- páginas

def pagina(num, titulo, bajada, cuerpo, clase=""):
    return f"""
<section class="pagina {clase}">
  <header><span class="num">{num:02d}</span><div><h2>{e(titulo)}</h2><p class="bajada">{bajada}</p></div></header>
  <div class="cuerpo">{cuerpo}</div>
  <footer><span>Robot Delivery · Arquitectura del sistema</span><span>{FECHA}</span><span>{num}</span></footer>
</section>"""


LEYENDA = "".join(
    f'<span class="chip"><i style="background:{P[k][0]};border-color:{P[k][1]}"></i>{t}</span>'
    for k, t in [("usr", "Personas y equipos"), ("web", "Web y API"), ("orq", "Orquestación / agente"),
                 ("ros", "ROS 2 y sensores"), ("mot", "ESP32 y motores"), ("dat", "Archivos y mapas"),
                 ("gpu", "GPU / IA"), ("seg", "Seguridad")])


TIRA = "".join(
    f'<div class="paso"><small>{a}</small><b>{b}</b><span>{c}</span></div>' + ('<i>→</i>' if k < 4 else "")
    for k, (a, b, c) in enumerate([
        ("1 · Persona", "Navegador", "consola :6080"),
        ("2 · Consola", "panel_url.py", "clave + proxy"),
        ("3 · API", "robot_web.py", "motores · mapeo · agente"),
        ("4 · Enlace", "UDP firmado", "WiFi del lugar"),
        ("5 · Placa", "ESP32-S3", "PID → ruedas")]))


def portada():
    tarjetas = [
        ("Cerebro", "Jetson Orin Nano Super 8 GB", "Ubuntu 24.04 · ROS 2 Jazzy · 15 W"),
        ("Ojos 3D", "Orbbec Astra Pro", "RTAB-Map · YOLO11n en GPU"),
        ("Ojos 2D", "YDLIDAR X2 / X2L", "slam_toolbox · odometría ICP"),
        ("Músculos", "ESP32-S3 por WiFi", "PID · órdenes firmadas · BLDC"),
    ]
    t = "".join(f'<div class="tarjeta"><small>{a}</small><b>{b}</b><span>{c}</span></div>' for a, b, c in tarjetas)
    indice = [
        "Vista general del sistema", "Hardware y red", "Flujo de una orden de manejo y capas de seguridad",
        "Flujo de un mapeo desde la consola", "Tuberías de ROS 2: 2D, 3D y Cámara + LIDAR",
        "Agente «Explorar solo»", "Bus de archivos /dev/shm/panel_slam", "Visión, GPU y memoria",
        "Estado de las fases y próximos pasos"]
    li = "".join(f"<li><span>{i + 2:02d}</span>{e(x)}</li>" for i, x in enumerate(indice))
    return f"""
<section class="pagina portada">
  <div class="izq">
    <p class="sobre">Informe técnico</p>
    <h1>Robot Delivery</h1>
    <p class="sub">Arquitectura del sistema: procesos, flujos de datos y seguridad</p>
    <p class="fecha">{FECHA} · basado en el código y la documentación del proyecto</p>
    <div class="tarjetas">{t}</div>
    <p class="etq-flujo">Recorrido de una orden de manejo</p>
    <div class="flujo">{TIRA}</div>
    <p class="resumen">El robot no tiene monitor: se maneja desde una <b>consola web</b> en el puerto 6080.
    La Orin orquesta los sensores con ROS 2, guarda mapas 2D y 3D, y manda las órdenes de manejo
    por WiFi a una ESP32 que controla los motores. Los procesos se hablan por <b>archivos en memoria</b>
    (<code>/dev/shm/panel_slam/</code>), no por ROS, y la seguridad está repartida en capas
    desde el navegador hasta el firmware.</p>
  </div>
  <div class="der"><h3>Contenido</h3><ol>{li}</ol></div>
</section>"""


def p_seguridad():
    capas = [
        ("1", "Navegador", "Reenvía la orden cada 100 ms; frena al soltar la tecla, al perder el foco y con Espacio."),
        ("2", "Consola", "Revisa el origen de cada POST (Origin ajeno o null → 403)."),
        ("3", "robot_web", "Una orden de persona le quita el permiso al agente; DETENER o 2 s sin latido también."),
        ("4", "Puente", "Hombre muerto de 0.35 s · enlace lento → tope 30 % · caído (0.8 s) → no mueve."),
        ("5", "Firma", "HMAC-SHA256 con sesión: la ESP32 ignora órdenes sin firma, malas o repetidas."),
        ("6", "ESP32", "Watchdog de 0.5 s sin órdenes → frena; si pierde la WiFi, frena al instante."),
    ]
    c = "".join(f'<div class="capa"><b><span>{n}</span>{t}</b><p>{d}</p></div>' for n, t, d in capas)
    return (f'<div class="diagrama alto-sec">{d_secuencia()}</div>'
            f'<div class="titulo-capas">Capas de seguridad — cada una frena sola aunque las demás fallen</div><div class="capas">{c}</div>')


def p_contrato():
    filas = [
        ("estado.json", "Panel Tk o robot-mapeo", "robot_web → consola", "~300 ms; con más de 3 s nadie mapea"),
        ("pedidos/*.json", "robot_web", "Panel Tk o robot-mapeo", "se borran al atenderlos"),
        ("pedido_ojos", "robot_web", "Panel Tk o robot-mapeo", "pide encender la cámara"),
        ("vista.ppm", "detector_objetos.py", "panel y web (video)", "cada cuadro"),
        ("plano.png + plano.json", "mapa_web.py", "panel y web", "en vivo; tipo y area_m2"),
        ("vista_pedida.json", "web o panel", "mapa_web.py → plano_vista.png", "vale 3 s"),
        ("lidar.json", "mapa_web.py", "consola (/sistema/lidar)", "cada 0.2 s · ≤ 360 puntos"),
        ("profundidad.jpg", "detector_objetos.py", "consola (profundidad.mjpg)", "colores TURBO hasta 6 m"),
        ("agente.json", "agente_ros.py", "robot_web y radar de la consola", "cada 0.1 s"),
        ("agente_latido", "robot_web", "agente_ros.py", "con cada latido de la página (0.5 s)"),
        ("render_web.log", "render_web.py", "quien revisa errores", "solo errores"),
    ]
    tr = "".join(f"<tr><td><code>{e(a)}</code></td><td>{e(b)}</td><td>{e(c)}</td><td>{e(d)}</td></tr>" for a, b, c, d in filas)
    return f"""
<div class="contrato">
  <div class="regla"><b>Regla de oro:</b> todo se escribe como <code>archivo.tmp</code> y luego <code>os.replace</code>
  (atómico), porque otro proceso lo puede leer en cualquier momento. Para pruebas, <code>PANEL_SLAM_DIR</code>
  apunta a otra carpeta y nada toca lo de verdad.</div>
  <div class="bus">{d_bus()}</div>
  <table><thead><tr><th>Archivo</th><th>Lo escribe</th><th>Lo lee</th><th>Frecuencia / nota</th></tr></thead><tbody>{tr}</tbody></table>
  <p class="nota">¿Por qué archivos y no ROS? La web (robot_web, panel_url) corre con el Python del sistema y sin ROS;
  así los servicios web no dependen de que ROS esté andando, y un proceso que muere no tumba a los demás.</p>
</div>"""


def p_gpu():
    tarjetas = [
        ("gpu", "Detector de objetos", "detector_objetos.py", "YOLO11n ONNX en onnxruntime-gpu (CUDA): ~23 ms por imagen, con respaldo en CPU. Con la profundidad ubica cada objeto en el mapa; escribe vista.ppm y profundidad.jpg."),
        ("gpu", "Vistas de mapa", "vista_mapa.py · CuPy", "Kernels CUDA (z-buffer, relleno, sombreado) con respaldo en numpy. Plano 2D de 21 × 20 m: GPU ≈ 0.1 s y 530 MB; CPU ≈ 1 s y 175 MB. Modo calor: grilla de 4 cm y pasos angostos medidos."),
        ("gpu", "Asistente", "Cosmos Reason 2 (2B, GGUF)", "llama-server en la GPU (:8090). Ocupa ~2.7 GB: se enciende solo al entrar a ASISTENTE y se apaga al mapear. Así la RAM libre pasó de 0.1 a 1.7 GB."),
        ("usr", "Voz", "voz_robot.py · Piper", "Lee en voz alta la guía del mapeo por el bafle Bluetooth (VOZ_GUIA=no la calla)."),
    ]
    t = "".join(f'<div class="tg" style="border-color:{P[c][1]};background:{P[c][0]}"><small>{s}</small><b>{a}</b><p>{d}</p></div>' for c, a, s, d in tarjetas)
    return f"""
<div class="dos gpu">
  <div class="tgs">{t}</div>
  <div class="lado">
    <div class="grafico">{d_ram()}</div>
    <div class="cifras">
      <div><b>151 %</b><span>CPU del mapeo 3D</span></div>
      <div><b>52 %</b><span>CPU del mapeo 2D</span></div>
      <div><b>1.2 GB</b><span>libres mínimos para render_web</span></div>
      <div><b>1.5 GB</b><span>libres para el plano en GPU</span></div>
    </div>
    <p class="nota">La RAM es el recurso escaso. Mediciones del 4-dic sin sensores conectados; CPU en % de un núcleo.
    Con poca memoria libre las vistas se dibujan en la CPU y se redibujan más espaciado.</p>
  </div>
</div>
<div class="subt">Flujo de una vista de mapa guardado (pestaña Mapas)</div>
<div class="render">{d_render()}</div>"""


def p_fases():
    fases = [
        ("ok", "Red, delivery, calibration", "Terminado y probado"),
        ("ok", "Memoria: Cosmos bajo demanda", "0.1 → 1.7 GB libres"),
        ("ok", "Consola en el panel Tk", "Probada en pantalla"),
        ("med", "0. Motores (firmware WiFi)", "READY, PING, STATUS ✓ · faltan los Hall y probar con ruedas en el aire"),
        ("med", "Enlace con la ESP32 + firmware v3 firmado", "✓ < 1 s: mediana 35 ms, p95 149 ms, 0 % pérdida"),
        ("med", "Consola web :6080", "Instalada y en uso · mapeo 3D real, profundidad, calor en GPU"),
        ("med", "Servicio robot-mapeo + mapeo 2D", "Probado con servidor de prueba · falta un mapeo real medido"),
        ("med", "Mapeo 2D en movimiento (ICP)", "Simulación: error ~8–10 cm · falta con el LIDAR real"),
        ("med", "Agente «Explorar solo»", "Simulación: 24/24 sin choques · cobertura 95–100 %"),
        ("med", "Modo calibración", "68/68 con la ESP32 simulada · falta con el robot"),
        ("no", "1. Odometría por ruedas", "Necesita los Hall y las medidas de las ruedas"),
        ("no", "3. Ubicarse en un mapa guardado", "Pendiente"),
        ("no", "4. Ir solo a un punto (Nav2)", "Pendiente"),
        ("no", "5. Órdenes a Cosmos («ve a Marca 1»)", "Pendiente"),
    ]
    et = {"ok": "Hecho", "med": "Hecho, falta en el robot", "no": "Pendiente"}
    filas = "".join(f'<tr><td><span class="pill {c}">{et[c]}</span></td><td><b>{e(a)}</b></td><td>{e(b)}</td></tr>' for c, a, b in fases)
    pasos = [
        "Revisar los sensores Hall: batería de motores, cables a IO8-13, GND común y voltaje ≤ 3.3 V.",
        "Medir el robot (ROBOT_ANCHO, ROBOT_LARGO, ROBOT_ENTRE_RUEDAS, LIDAR_X) y ponerlo en robot.conf.",
        "Probar motores y calibración con las ruedas en el aire; luego Explorar en el piso.",
        "Con el LIDAR conectado: un mapeo 2D real y medir_mapeo.py 60 para confirmar el consumo.",
        "Si la señal de 2.4 GHz baja de −70 dBm: router dedicado (ver el informe de red).",
    ]
    pl = "".join(f"<li>{e(x)}</li>" for x in pasos)
    return f"""
<div class="dos fases">
  <table class="tfases"><thead><tr><th>Estado</th><th>Fase</th><th>Dónde está</th></tr></thead><tbody>{filas}</tbody></table>
  <div class="lado"><h3>Próximos pasos</h3><ol class="pasos">{pl}</ol>
  <div class="hoja">Hoja de ruta</div>
  <div class="camino"><span>Hoy</span><i></i><span>Odometría<br>de ruedas</span><i></i><span>Ubicarse<br>en el mapa</span><i></i><span>Ir solo<br>(Nav2)</span><i></i><span>Órdenes<br>a Cosmos</span></div>
  </div>
</div>"""


CSS = """
@page { size: A4 landscape; margin: 0; }
* { box-sizing: border-box; }
html, body { margin: 0; padding: 0; }
body { font-family: 'Ubuntu Sans', 'DejaVu Sans', sans-serif; color: #1e293b; -webkit-print-color-adjust: exact; print-color-adjust: exact; }
code { font-family: 'DejaVu Sans Mono', monospace; font-size: .86em; background: #f1f5f9; padding: 0 3px; border-radius: 3px; }
.pagina { width: 297mm; height: 210mm; padding: 11mm 14mm 8mm; display: flex; flex-direction: column; page-break-after: always; overflow: hidden; position: relative; }
.pagina:last-child { page-break-after: auto; }
header { display: flex; gap: 14px; align-items: flex-start; border-bottom: 2px solid #0f172a; padding-bottom: 6px; margin-bottom: 8px; }
header .num { font-size: 30px; font-weight: 800; color: #2563eb; line-height: 1; }
header h2 { margin: 0; font-size: 21px; }
header .bajada { margin: 2px 0 0; font-size: 11.5px; color: #475569; }
.cuerpo { flex: 1; min-height: 0; display: flex; flex-direction: column; }
footer { display: flex; justify-content: space-between; font-size: 9px; color: #94a3b8; border-top: 1px solid #e2e8f0; padding-top: 4px; margin-top: 6px; }
.diagrama { flex: 1; min-height: 0; }
.diagrama svg { width: 100%; height: 100%; }
.leyenda { display: flex; flex-wrap: wrap; gap: 6px 14px; font-size: 10px; color: #475569; margin-top: 4px; }
.chip { display: inline-flex; align-items: center; gap: 5px; }
.chip i { width: 14px; height: 10px; border: 1.5px solid; border-radius: 3px; display: inline-block; }
/* Portada */
.portada { flex-direction: row; gap: 12mm; padding: 16mm 16mm; background: linear-gradient(135deg, #0f172a 0%, #1e3a8a 100%); color: #e2e8f0; }
.portada .izq { flex: 1.6; display: flex; flex-direction: column; }
.portada .sobre { text-transform: uppercase; letter-spacing: .2em; font-size: 11px; color: #93c5fd; margin: 0; }
.portada h1 { font-size: 54px; margin: 6px 0 2px; color: #fff; }
.portada .sub { font-size: 19px; margin: 0; color: #bfdbfe; }
.portada .fecha { font-size: 11px; color: #94a3b8; margin: 8px 0 18px; }
.tarjetas { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
.tarjeta { background: rgba(255,255,255,.08); border: 1px solid rgba(255,255,255,.18); border-radius: 10px; padding: 10px; display: flex; flex-direction: column; gap: 3px; }
.tarjeta small { color: #fdba74; text-transform: uppercase; font-size: 9.5px; letter-spacing: .1em; }
.tarjeta b { color: #fff; font-size: 13px; }
.tarjeta span { font-size: 10.5px; color: #cbd5e1; }
.portada .resumen { font-size: 12.5px; line-height: 1.55; margin-top: 9mm; color: #e2e8f0; }
.flujo { display: flex; align-items: stretch; gap: 4px; }
.etq-flujo { margin-top: auto; font-size: 11px; text-transform: uppercase; letter-spacing: .14em; color: #93c5fd; margin-bottom: 6px; }
.flujo .paso { flex: 1; background: #fff; color: #0f172a; border-radius: 10px; padding: 8px 9px; display: flex; flex-direction: column; gap: 2px; border-top: 4px solid #f97316; }
.flujo .paso small { font-size: 9px; color: #64748b; text-transform: uppercase; letter-spacing: .06em; }
.flujo .paso b { font-size: 13px; }
.flujo .paso span { font-size: 10px; color: #475569; }
.flujo i { color: #fdba74; font-style: normal; font-size: 22px; align-self: center; font-weight: 800; }
.bus svg { width: 100%; height: 62mm; margin-bottom: 6px; }
.subt { font-size: 12.5px; font-weight: 700; margin: 10px 0 4px; border-top: 1px solid #e2e8f0; padding-top: 8px; }
.render svg { width: 100%; height: 44mm; }
.dos.gpu { flex: 0 0 auto; }
.portada .resumen code { background: rgba(255,255,255,.12); color: #fff; }
.portada .der { flex: 1; background: rgba(255,255,255,.06); border-radius: 14px; padding: 14px 18px; }
.portada .der h3 { margin: 0 0 8px; color: #fff; }
.portada ol { list-style: none; padding: 0; margin: 0; }
.portada li { display: flex; gap: 10px; padding: 7px 0; border-bottom: 1px solid rgba(255,255,255,.1); font-size: 12.5px; }
.portada li span { color: #60a5fa; font-weight: 800; }
/* Seguridad */
.alto-sec { flex: 1; }
.capas { display: grid; grid-template-columns: repeat(6, 1fr); gap: 6px; margin-top: 6px; }
.capa { border: 1.5px solid #dc2626; background: #fef2f2; border-radius: 8px; padding: 6px 7px; }
.capa b { font-size: 11px; color: #7f1d1d; display: flex; gap: 5px; align-items: center; }
.capa b span { background: #dc2626; color: #fff; border-radius: 50%; width: 16px; height: 16px; display: inline-flex; align-items: center; justify-content: center; font-size: 9.5px; }
.capa p { font-size: 9.5px; margin: 3px 0 0; line-height: 1.3; color: #450a0a; }
.titulo-capas { font-size: 12px; font-weight: 700; margin-top: 4px; }
/* Contrato */
.contrato .regla { background: #fef3c7; border-left: 4px solid #d97706; padding: 7px 10px; font-size: 11.5px; border-radius: 4px; margin-bottom: 8px; }
table { border-collapse: collapse; width: 100%; font-size: 11px; }
th { text-align: left; background: #0f172a; color: #fff; padding: 5px 8px; font-weight: 600; }
td { padding: 4.5px 8px; border-bottom: 1px solid #e2e8f0; vertical-align: top; }
tbody tr:nth-child(even) td { background: #f8fafc; }
.nota { font-size: 10.5px; color: #475569; margin: 8px 0 0; line-height: 1.4; }
/* GPU */
.dos { display: flex; gap: 10mm; flex: 1; }
.tgs { flex: 1.05; display: grid; grid-template-columns: 1fr 1fr; gap: 8px; align-content: start; }
.tg { border: 1.5px solid; border-radius: 10px; padding: 10px 12px; }
.tg small { font-family: 'DejaVu Sans Mono', monospace; font-size: 9.5px; color: #475569; }
.tg b { display: block; font-size: 14px; margin: 2px 0 4px; }
.tg p { font-size: 10.8px; line-height: 1.42; margin: 0; }
.lado { flex: 1; display: flex; flex-direction: column; }
.grafico svg { width: 100%; }
.cifras { display: grid; grid-template-columns: repeat(4, 1fr); gap: 6px; margin-top: 8px; }
.cifras div { background: #f1f5f9; border-radius: 8px; padding: 6px 8px; }
.cifras b { display: block; font-size: 18px; color: #0f172a; }
.cifras span { font-size: 9.5px; color: #475569; }
/* Fases */
.tfases { flex: 1.35; font-size: 10.5px; align-self: flex-start; }
.tfases td { padding: 3.6px 7px; }
.pill { display: inline-block; border-radius: 10px; padding: 1px 8px; font-size: 9.5px; font-weight: 700; white-space: nowrap; }
.pill.ok { background: #dcfce7; color: #14532d; }
.pill.ok::before { content: '✓ '; }
.pill.med { background: #fef3c7; color: #78350f; }
.pill.med::before { content: '◐ '; }
.pill.no { background: #f1f5f9; color: #475569; }
.pill.no::before { content: '○ '; }
.fases .lado h3 { margin: 0 0 4px; font-size: 15px; }
.pasos { font-size: 11px; line-height: 1.45; padding-left: 18px; margin: 0; }
.pasos li { margin-bottom: 4px; }
.camino { display: flex; align-items: center; margin-top: 18px; padding: 4px 0; }
.hoja { font-size: 12px; font-weight: 700; margin-top: 22px; }
.camino span { font-size: 9.5px; text-align: center; background: #ede9fe; border: 1.5px solid #7c3aed; color: #4c1d95; border-radius: 8px; padding: 5px 6px; font-weight: 600; }
.camino span:first-child { background: #7c3aed; color: #fff; }
.camino i { flex: 1; height: 2px; background: #7c3aed; min-width: 8px; }
"""


def construir():
    paginas = [portada()]
    paginas.append(pagina(2, "Vista general del sistema",
        "Quién habla con quién: la consola web en el centro, la Orin como orquestador y la ESP32 en los motores.",
        f'<div class="diagrama">{d_vista_general()}</div><div class="leyenda">{LEYENDA}</div>'))
    paginas.append(pagina(3, "Hardware y red",
        "Todo va por la WiFi del lugar: la Orin por 5 GHz y la ESP32 por 2.4 GHz. Los sensores van por USB a la Orin.",
        f'<div class="diagrama">{d_red()}</div><div class="leyenda">{LEYENDA}</div>'))
    paginas.append(pagina(4, "Flujo de una orden de manejo",
        "Desde que se pulsa W en la consola hasta que gira la rueda, y cómo se frena. Abajo, las seis capas de seguridad (ninguna se debilita).",
        p_seguridad()))
    paginas.append(pagina(5, "Flujo de un mapeo desde la consola",
        "La web no mapea: deja un pedido y lo atiende el servicio robot-mapeo (o el panel Tk si está abierto).",
        f'<div class="diagrama">{d_mapeo()}</div><div class="leyenda">{LEYENDA}</div>'))
    paginas.append(pagina(6, "Tuberías de ROS 2",
        "Los tres tipos de mapeo: qué nodos se lanzan y qué temas pasan entre ellos.",
        f'<div class="diagrama">{d_pipelines()}</div><div class="leyenda">{LEYENDA}</div>'))
    paginas.append(pagina(7, "Agente «Explorar solo»",
        "Con el LIDAR decide cada 0.1 s; con el mapa busca lo que falta por explorar. Solo mueve con permiso y se detiene solo al terminar.",
        f'<div class="diagrama">{d_agente()}</div>'
        '<div class="leyenda"><b>Simulación:</b>&nbsp;24 de 24 escenarios sin choques · casa de 10 × 8 m: '
        'conoce el 95–100 % del piso y termina solo en 8–9 min · de punta a punta con ROS, el servicio y la web: 24 de 24</div>'))
    paginas.append(pagina(8, "Bus de archivos /dev/shm/panel_slam",
        "El contrato entre procesos: quién escribe y quién lee cada archivo en memoria.", p_contrato()))
    paginas.append(pagina(9, "Visión, GPU y memoria",
        "Lo que corre en la GPU y cuánta memoria cuesta. El presupuesto es el modo 15 W y 8 GB de RAM compartida con la GPU.", p_gpu()))
    paginas.append(pagina(10, "Estado de las fases y próximos pasos",
        "Según ROBOT_DELIVERY.md. Casi todo está hecho y probado en simulación; lo que falta es probarlo con el robot.", p_fases()))
    return f"""<!DOCTYPE html><html lang="es"><head><meta charset="utf-8">
<title>Robot Delivery — Arquitectura del sistema</title><style>{CSS}</style></head>
<body>{''.join(paginas)}</body></html>"""


def main():
    ruta_html = os.path.join(AQUI, "arquitectura.html")
    ruta_pdf = os.path.join(AQUI, "Arquitectura_Robot_Delivery.pdf")
    with open(ruta_html, "w", encoding="utf-8") as f:
        f.write(construir())
    chromium = shutil.which("chromium") or shutil.which("chromium-browser") or "/snap/bin/chromium"
    r = subprocess.run([chromium, "--headless", "--disable-gpu", "--no-pdf-header-footer",
                        f"--print-to-pdf={ruta_pdf}", f"file://{ruta_html}"],
                       capture_output=True, text=True, timeout=120)
    if not os.path.exists(ruta_pdf):
        print(r.stderr, file=sys.stderr)
        sys.exit(1)
    print(ruta_pdf)


if __name__ == "__main__":
    main()
