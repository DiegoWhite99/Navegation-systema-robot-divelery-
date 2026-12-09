#!/usr/bin/env python3
"""Pruebas de la consola por URL (panel_url.py), ~5 s: clave, sesión, bloqueo por IP, el paso de
/api/* a una API de motores falsa, /sistema/*, el chequeo de origen, el video de profundidad y la
papelera de mapas 2D (en una carpeta temporal), y que el Panel clásico (noVNC) ya no exista. No usa
el 6080 ni el 6395: todo eso se reemplaza.
    python3 comandos/probar_panel_url.py
"""
import http.client
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
TMP = tempfile.mkdtemp(prefix="probar_panel_url_")
os.environ["ROBOT_CONF"] = os.path.join(TMP, "robot.conf")
os.environ["PANEL_SLAM_DIR"] = os.path.join(TMP, "shm")
os.environ["ROBOT_MAPAS_2D"] = os.path.join(TMP, "mapas2d")
os.makedirs(os.environ["PANEL_SLAM_DIR"])
os.makedirs(os.environ["ROBOT_MAPAS_2D"])
open(os.environ["ROBOT_CONF"], "w").close()


def puerto_libre():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


PUERTO_API = puerto_libre()
os.environ["ROBOT_WEB_PUERTO"] = str(PUERTO_API)
sys.path.insert(0, AQUI)
import panel_url as pu  # noqa: E402

assert pu.CLAVE_JSON.startswith(TMP), "la clave de prueba tiene que ir a la carpeta temporal"
assert pu.PROFUNDIDAD.startswith(TMP) and pu.consola_sistema.MAPAS_2D.startswith(TMP)
pu.ESPERA_FALLO_S = 0.01

PUERTO = puerto_libre()
servidor = pu.Servidor(("127.0.0.1", PUERTO), pu.Manejador)
threading.Thread(target=servidor.serve_forever, daemon=True).start()
time.sleep(0.2)

ok_total = []


def check(nombre, cond, detalle=""):
    ok_total.append(bool(cond))
    print(("  ✓ " if cond else "  ✗ ") + nombre + ("" if cond or not detalle else f"  → {detalle}"))


def pedir(metodo, ruta, cuerpo=None, cookie=None, ip="127.0.0.1", cabeceras=None):
    c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=10, source_address=(ip, 0))
    h = dict(cabeceras or {})
    if cookie:
        h["Cookie"] = cookie
    if cuerpo is not None:
        h["Content-Type"] = "application/x-www-form-urlencoded"
    c.request(metodo, ruta, body=cuerpo, headers=h)
    r = c.getresponse()
    datos = r.read()
    c.close()
    return r.status, dict(r.getheaders()), datos


print("Consola por URL (panel_url.py)")
# ---------------------------------------------------------------- sin clave guardada
st, h, d = pedir("GET", "/")
check("sin clave guardada: la página de entrada avisa cómo crearla", st == 200 and "panel_url clave" in d.decode())
check("la página de entrada no deja que la metan en un marco (X-Frame-Options)", h.get("X-Frame-Options") == "DENY")
st, h, d = pedir("POST", "/entrar", "clave=lo-que-sea")
check("sin clave guardada no entra nadie", st == 200 and "Set-Cookie" not in h)

# ---------------------------------------------------------------- con clave
c = pu.clave_nueva()
check("clave nueva fácil de dictar (xxxx-xxxx-xxxx, sin 0/O/1/l)",
      len(c) == 14 and c.count("-") == 2 and not set(c) & set("0O1lI"), c)
pu.guardar_clave("prueba-larga-1")
modo = oct(os.stat(pu.CLAVE_JSON).st_mode & 0o777)
check("la clave se guarda como hash (PBKDF2) y solo la lee el usuario (0600)",
      "prueba-larga-1" not in open(pu.CLAVE_JSON).read() and modo == "0o600", modo)
check("clave_correcta distingue la buena de la mala",
      pu.clave_correcta("prueba-larga-1") and not pu.clave_correcta("prueba-larga-2"))

st, h, d = pedir("GET", "/sistema/estado")
check("sin sesión: /sistema/estado responde 401", st == 401)
st, h, d = pedir("GET", "/api/motores")
check("sin sesión: /api/* responde 401", st == 401)

st, h, d = pedir("POST", "/entrar", "clave=otra-cosa-99")
check("clave equivocada: vuelve a la entrada con «Clave incorrecta» y sin sesión",
      st == 200 and "Clave incorrecta" in d.decode() and "Set-Cookie" not in h)
st, h, d = pedir("POST", "/entrar", "clave=prueba-larga-1")
galleta = h.get("Set-Cookie", "")
check("clave buena: entra (303 a /) con galleta HttpOnly y SameSite=Strict",
      st == 303 and h.get("Location") == "/" and "rd_sesion=" in galleta and "HttpOnly" in galleta
      and "SameSite=Strict" in galleta, galleta)
cookie = galleta.split(";")[0]

st, h, d = pedir("GET", "/", cookie=cookie)
check("con sesión: / es la consola, con su política de contenido (CSP)",
      st == 200 and b"/consola/nucleo.js" in d and "default-src 'self'" in h.get("Content-Security-Policy", ""))
quitadas = [r for r in ("/clasico", "/vnc", "/novnc/core/rfb.js", "/estado")
            if pedir("GET", r, cookie=cookie)[0] != 404]
quitadas += [r for r in ("/abrir",) if pedir("POST", r, "", cookie=cookie)[0] != 404]
check("el Panel clásico ya no existe: /clasico, /vnc, /novnc, /estado y /abrir dan 404", not quitadas, quitadas)
st, h, d = pedir("GET", "/no-existe", cookie=cookie)
check("ruta desconocida: 404", st == 404)
c2 =http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c2.putrequest("POST", "/entrar")
c2.putheader("Content-Length", "100000")
c2.endheaders()
r2 = c2.getresponse()
check("un pedido demasiado grande se rechaza (413) sin leerlo", r2.status == 413, r2.status)
c2.close()

# ---------------------------------------------------------------- sin bloqueo y sin clave
for _ in range(10):
    pedir("POST", "/entrar", "clave=no-es", ip="127.0.0.2")
st, h, d = pedir("POST", "/entrar", "clave=prueba-larga-1", ip="127.0.0.2")
check("sin bloqueo: tras 10 claves equivocadas, la buena entra igual",
      st == 303 and "rd_sesion=" in h.get("Set-Cookie", ""))
with open(os.environ["ROBOT_CONF"], "w") as f:
    f.write("PANEL_URL_CLAVE=no\n")
st, h, d = pedir("GET", "/")
check("PANEL_URL_CLAVE=no: / es la consola sin galleta", st == 200 and b"/consola/nucleo.js" in d)
st, h, d = pedir("GET", "/sistema/estado")
check("PANEL_URL_CLAVE=no: /sistema responde sin galleta", st == 200)
open(os.environ["ROBOT_CONF"], "w").close()
st, h, d = pedir("GET", "/")
check("sin PANEL_URL_CLAVE: vuelve a pedir la clave", st == 200 and b"/consola/nucleo.js" not in d)


# --- consola: la API de motores (robot_web) pasa por el gateway; aquí es una falsa
import http.server  # noqa: E402
recibidos = []


class ApiFalsa(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, datos, codigo=200, extra=None):
        b = json.dumps(datos).encode()
        self.send_response(codigo)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        recibidos.append(("GET", self.path, None))
        if self.path == "/api/camara.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            for i in range(3):
                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: 4\r\n\r\nJPG" + str(i).encode() + b"\r\n")
                self.wfile.flush()
            return
        if self.path.startswith("/api/mapa/"):
            return self._json({"ok": True}, extra={"X-Vista-Ms": "120", "X-Vista-Gpu": "1"})
        self._json({"ok": True, "conectada": True, "ruta": self.path})

    def do_POST(self):
        cuerpo = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        recibidos.append(("POST", self.path, cuerpo))
        self._json({"ok": True, "recibido": json.loads(cuerpo or b"null")})


api = http.server.ThreadingHTTPServer(("127.0.0.1", PUERTO_API), ApiFalsa)
threading.Thread(target=api.serve_forever, daemon=True).start()
JSON_H = {"Content-Type": "application/json"}

st, _, d = pedir("GET", "/api/motores")
check("sin sesión: /api/* da 401 y no llega a los motores", st == 401 and not recibidos, (st, recibidos))
st, _, _ = pedir("GET", "/sistema/salud")
check("sin sesión: /sistema/* da 401", st == 401, st)
st, _, d = pedir("GET", "/api/motores", cookie=cookie)
check("con sesión: GET /api/motores llega a la API y vuelve igual",
      st == 200 and json.loads(d).get("ruta") == "/api/motores" and recibidos[-1][:2] == ("GET", "/api/motores"))
orden = json.dumps({"dir": "FWD", "vel": 20})
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", "/api/manejar", body=orden, headers=dict(JSON_H, Cookie=cookie))
r = c.getresponse(); d = r.read(); c.close()
check("POST /api/manejar pasa el cuerpo JSON tal cual",
      r.status == 200 and recibidos[-1] == ("POST", "/api/manejar", orden.encode()), recibidos[-1])
n = len(recibidos)
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", "/api/manejar", body=orden, headers=dict(JSON_H, Cookie=cookie, Origin="http://otra-pagina.example"))
r = c.getresponse(); r.read(); c.close()
check("una orden desde otra página (Origin ajeno) se rechaza (403) y no llega a los motores",
      r.status == 403 and len(recibidos) == n, r.status)
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", "/api/parar", body="{}", headers=dict(JSON_H, Cookie=cookie, Origin="null"))
r = c.getresponse(); r.read(); c.close()
check("Origin «null» (archivo local, marco aislado) también se rechaza", r.status == 403, r.status)
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", "/api/parar", body="{}", headers=dict(JSON_H, Cookie=cookie, Origin=f"http://127.0.0.1:{PUERTO}"))
r = c.getresponse(); r.read(); c.close()
check("con Origin de la misma consola pasa", r.status == 200 and recibidos[-1][1] == "/api/parar", r.status)
st, h, d = pedir("GET", "/api/mapa/mapa3d_20261204_101500/vista.png?modo=calor", cookie=cookie)
check("las cabeceras X-Vista-* (tiempo y GPU del dibujo) pasan", h.get("X-Vista-Ms") == "120" and h.get("X-Vista-Gpu") == "1", h)
st, h, d = pedir("GET", "/api/camara.mjpg", cookie=cookie)
check("el video MJPEG pasa cuadro a cuadro (multipart)",
      st == 200 and h.get("Content-Type", "").startswith("multipart/") and d.count(b"--f") == 3, (st, len(d)))
api.shutdown(); api.server_close()
st, _, d = pedir("GET", "/api/motores", cookie=cookie)
check("con la API caída: 502 con un mensaje claro", st == 502 and "robot-web" in json.loads(d).get("error", ""), (st, d[:80]))

st, _, d = pedir("GET", "/sistema/estado", cookie=cookie)
e = json.loads(d) if st == 200 else {}
check("/sistema/estado da nombre, acento y operadores conectados",
      st == 200 and e.get("nombre") and e.get("acento", "").startswith("#") and e.get("operadores", 0) >= 1, e)
st, _, d = pedir("GET", "/sistema/salud", cookie=cookie)
e = json.loads(d) if st == 200 else {}
check("/sistema/salud da sistema, red, servicios y sensores", st == 200 and {"sistema", "red", "servicios", "sensores"} <= set(e), list(e))
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", "/sistema/ajustes", body=json.dumps({"nombre": "Repartidor 2", "acento": "#0ea5e9"}), headers=dict(JSON_H, Cookie=cookie))
r = c.getresponse(); r.read(); c.close()
e = json.loads(pedir("GET", "/sistema/estado", cookie=cookie)[2])
check("guardar nombre y color de acento", r.status == 200 and e.get("nombre") == "Repartidor 2" and e.get("acento") == "#0ea5e9", e)
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
malos = []
for malo in ("red;}body{x", "#0ea5e9\n", "#0ea5e", "0ea5e9aa"):
    c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
    c.request("POST", "/sistema/ajustes", body=json.dumps({"acento": malo}), headers=dict(JSON_H, Cookie=cookie))
    r = c.getresponse(); d = json.loads(r.read()); c.close()
    if d.get("ok") is not False:
        malos.append(malo)
e = json.loads(pedir("GET", "/sistema/estado", cookie=cookie)[2])
check("un acento que no es #rrggbb se rechaza y no cambia nada", not malos and e.get("acento") == "#0ea5e9", (malos, e.get("acento")))
st, _, d = pedir("GET", "/", cookie=None)
check("la entrada usa el nombre guardado", "Repartidor 2" in d.decode())

# profundidad: sin cuadros no manda nada; con un cuadro nuevo lo manda
prof = os.path.join(os.environ["PANEL_SLAM_DIR"], "profundidad.jpg")
open(prof, "wb").write(b"\xff\xd8PROF\xff\xd9")
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("GET", "/sistema/profundidad.mjpg", headers={"Cookie": cookie})
r = c.getresponse()
primero = r.read1(4096) if r.status == 200 else b""
c.close()
check("/sistema/profundidad.mjpg manda la imagen de profundidad como MJPEG",
      r.status == 200 and r.getheader("Content-Type", "").startswith("multipart/") and b"PROF" in primero, (r.status, primero[:60]))

# puntos del LIDAR en vivo (los escribe mapa_web.py)
lid = os.path.join(os.environ["PANEL_SLAM_DIR"], "lidar.json")
st, _, d = pedir("GET", "/sistema/lidar", cookie=cookie)
check("/sistema/lidar sin LIDAR encendido: vivo false y sin puntos",
      st == 200 and json.loads(d) == {"vivo": False, "puntos": []}, d[:80])
open(lid, "w").write(json.dumps({"t": time.time(), "hz": 7.0, "rayos": 270, "validos": 2, "puntos": [[1.0, 0.5], [0.3, -0.2]]}))
e = json.loads(pedir("GET", "/sistema/lidar", cookie=cookie)[2])
check("/sistema/lidar da los puntos recientes (vivo, edad)", e.get("vivo") is True and len(e.get("puntos", [])) == 2 and e.get("edad_s", 9) < 2, e)
open(lid, "w").write(json.dumps({"t": time.time() - 10, "puntos": [[1.0, 0.5]]}))
e = json.loads(pedir("GET", "/sistema/lidar", cookie=cookie)[2])
check("/sistema/lidar viejo (10 s): vivo false", e.get("vivo") is False, e)

# papelera de mapas 2D (carpeta temporal)
m2d = os.environ["ROBOT_MAPAS_2D"]
base2d = "mapa2d_20261204_101500"
for ext in (".pgm", ".yaml", "_info.json"):
    open(os.path.join(m2d, base2d + ext), "w").write("{}")
st, _, d = pedir("GET", f"/sistema/mapa/{base2d}", cookie=cookie)
check("/sistema/mapa/<base> da los detalles del mapa", st == 200 and len(json.loads(d).get("archivos", [])) == 3, d[:120])
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", "/sistema/mapa/..%2F..%2Fetc/borrar", body="{}", headers=dict(JSON_H, Cookie=cookie))
r = c.getresponse(); r.read(); c.close()
check("un nombre de mapa raro no se acepta (sin salirse de la carpeta)", r.status in (400, 404), r.status)
c = http.client.HTTPConnection("127.0.0.1", PUERTO, timeout=5)
c.request("POST", f"/sistema/mapa/{base2d}/borrar", body="{}", headers=dict(JSON_H, Cookie=cookie))
r = c.getresponse(); r.read(); c.close()
quedan = [x for x in os.listdir(m2d) if x.startswith(base2d)]
papelera = os.listdir(os.path.join(m2d, "papelera")) if os.path.isdir(os.path.join(m2d, "papelera")) else []
check("borrar un mapa lo mueve a la papelera (no lo borra)", r.status == 200 and not quedan and len(papelera) == 3, (r.status, quedan, papelera))

st, h, d = pedir("GET", "/salir", cookie=cookie)
check("SALIR borra la galleta", st == 303 and "Max-Age=0" in h.get("Set-Cookie", ""))
st, _, _ = pedir("GET", "/sistema/estado", cookie=cookie)
check("… y esa sesión ya no sirve", st == 401, st)
st, h, d = pedir("POST", "/entrar", "clave=prueba-larga-1")
cookie = h["Set-Cookie"].split(";")[0]
with pu.lock_sesiones:
    for k in pu.sesiones:
        pu.sesiones[k] = time.monotonic() - 1
st, _, _ = pedir("GET", "/sistema/estado", cookie=cookie)
check("una sesión vencida (12 h) ya no sirve", st == 401, st)

servidor.shutdown()
shutil.rmtree(TMP, ignore_errors=True)
print(f"\n{sum(ok_total)}/{len(ok_total)} pruebas bien")
sys.exit(0 if all(ok_total) else 1)
