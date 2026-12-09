#!/usr/bin/env python3
"""Prueba el mapeo 3D apagado (MAPEO_3D en robot.conf) en robot_web.py y robot_mapeo.py, sin el robot.

Web de prueba en el 6396 con su robot.conf y su carpeta compartida (como probar_calibracion.py,
con la ESP32 simulada); estado.json falso (dueño servicio o panel Tk). Luego el servicio:
atender_pedidos con un self falso (no lanza nada). El robot-web de verdad y robot.conf no se tocan.
  1. 3D apagado: la web rechaza el 3D (y «mapear» con el panel de dueño), pide 2D por defecto y
     TERMINAR siempre pasa
  2. MAPEO_3D=si (con o sin comillas, sí/1/SI): vuelve el 3D
  3. el servicio también lo revisa
Uso:  python3 comandos/probar_mapeo3d.py
"""
import json
import os
import shutil
import sys
import tempfile
import time
import types

COM = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, COM)
import probar_calibracion as pc  # noqa: E402

carpeta = tempfile.mkdtemp(prefix="probar_3d_")
conf = os.path.join(carpeta, "robot.conf")
shm = os.path.join(carpeta, "shm")
os.makedirs(os.path.join(shm, "pedidos"))
with open(conf, "w") as f:
    f.write(pc.CONF_PRUEBA)
check = pc.check


def estado(dueno):
    e = {"t": time.time(), "mapeando": False, "preparando": False, "guardando": False}
    if dueno:
        e["dueno"] = dueno
    with open(os.path.join(shm, "estado.json.tmp"), "w") as f:
        json.dump(e, f)
    os.replace(os.path.join(shm, "estado.json.tmp"), os.path.join(shm, "estado.json"))


def pedidos():
    d = os.path.join(shm, "pedidos")
    salida = []
    for n in sorted(os.listdir(d)):
        salida.append(json.load(open(os.path.join(d, n))))
        os.remove(os.path.join(d, n))
    return salida


def poner_conf(linea):
    with open(conf, "w") as f:
        f.write(pc.CONF_PRUEBA + (linea + "\n" if linea else ""))


sim = pc.Sim()
web = pc.Web(carpeta)
try:
    print("1. robot_web.py (3D apagado: robot.conf sin MAPEO_3D)")
    estado("servicio")
    check("consola dice mapeo_3d = false", web.get("/api/consola").get("mapeo_3d") is False)
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "3d", "nombre": "x"})
    check("pedir 3D al servicio → rechazado con el cómo encenderlo",
          not r.get("ok") and "MAPEO_3D=si" in r.get("error", ""), r)
    check("… y no deja pedido", pedidos() == [])
    estado("servicio")
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "fusion", "nombre": "x"})
    check("pedir Cámara + LIDAR con el 3D apagado → rechazado", not r.get("ok") and "MAPEO_3D=si" in r.get("error", "") and pedidos() == [], r)
    estado("servicio")
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "2d", "nombre": "x"})
    p = pedidos()
    check("pedir 2D al servicio → pasa con tipo 2d", r.get("ok") and len(p) == 1 and p[0].get("tipo") == "2d", (r, p))
    estado("servicio")
    r = web.post("/api/mapeo", {"accion": "mapear", "nombre": "x"})
    p = pedidos()
    check("sin tipo → 2D", r.get("ok") and len(p) == 1 and p[0].get("tipo") == "2d", (r, p))
    estado(None)
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "2d", "nombre": "x"})
    check("con el panel Tk de dueño (solo 3D) → rechazado y explica cómo mapear en 2D",
          not r.get("ok") and "instalar_mapeo_web.sh" in r.get("error", ""), r)
    check("… y no deja pedido", pedidos() == [])
    estado(None)
    r = web.post("/api/mapeo", {"accion": "terminar"})
    p = pedidos()
    check("TERMINAR siempre pasa (un 3D empezado en el panel se puede guardar)",
          r.get("ok") and len(p) == 1 and p[0].get("accion") == "terminar", (r, p))

    print("2. robot_web.py con MAPEO_3D=si")
    poner_conf("MAPEO_3D=si")
    estado("servicio")
    check("consola dice mapeo_3d = true", web.get("/api/consola").get("mapeo_3d") is True)
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "3d", "nombre": "x"})
    p = pedidos()
    check("pedir 3D al servicio → pasa con tipo 3d", r.get("ok") and len(p) == 1 and p[0].get("tipo") == "3d", (r, p))
    estado("servicio")
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "fusion", "nombre": "x"})
    p = pedidos()
    check("pedir Cámara + LIDAR al servicio → pasa con tipo fusion", r.get("ok") and len(p) == 1 and p[0].get("tipo") == "fusion", (r, p))
    estado(None)
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "fusion", "nombre": "x"})
    p = pedidos()
    check("Cámara + LIDAR con el panel Tk de dueño → va como 3D (el panel no hace fusion)",
          r.get("ok") and len(p) == 1 and p[0].get("tipo") == "3d", (r, p))
    estado(None)
    r = web.post("/api/mapeo", {"accion": "mapear", "tipo": "2d", "nombre": "x"})
    p = pedidos()
    check("con el panel de dueño → pasa (y va como 3D, lo único que hace el panel)",
          r.get("ok") and len(p) == 1 and p[0].get("tipo") == "3d", (r, p))
    for valor, esperado in (('"sí"', True), ("'si'", True), ("1", True), ("no", False), ("", False), ("SI", True)):
        poner_conf(f"MAPEO_3D={valor}")
        estado("servicio")
        check(f"MAPEO_3D={valor} → {esperado}", web.get("/api/consola").get("mapeo_3d") is esperado)
finally:
    web.parar()
    sim.parar()

print("3. robot_mapeo.py (el servicio también lo revisa)")
os.environ["ROBOT_CONF"] = conf
os.environ["PANEL_SLAM_DIR"] = shm
os.environ["PANEL_SLAM_CACHE"] = os.path.join(carpeta, "cache")
import robot_mapeo as rm  # noqa: E402

check("el servicio lee el robot.conf de ROBOT_CONF", rm.CONF == conf, rm.CONF)


def servicio(pedido):
    llamadas, respuestas = [], []
    falso = types.SimpleNamespace(
        empezar=lambda tipo, nombre, intro=None: (llamadas.append(tipo), (True, f"empiezo {tipo}"))[1],
        responder=lambda texto, ok: respuestas.append((texto, ok)),
        vivo=lambda clave: True)
    ruta = os.path.join(rm.P.PEDIDOS_DIR, "1.json")
    os.makedirs(rm.P.PEDIDOS_DIR, exist_ok=True)
    with open(ruta, "w") as f:
        json.dump(pedido, f)
    rm.Mapeo.atender_pedidos(falso)
    return llamadas, respuestas


check("PEDIDOS_DIR del servicio = carpeta de prueba", rm.P.PEDIDOS_DIR.startswith(shm), rm.P.PEDIDOS_DIR)
poner_conf("")
ll, rr = servicio({"accion": "mapear", "tipo": "3d", "nombre": "x"})
check("3D apagado: el servicio no empieza y responde por qué",
      ll == [] and rr and rr[0][1] is False and "MAPEO_3D=si" in rr[0][0], (ll, rr))
ll, rr = servicio({"accion": "mapear", "nombre": "x"})
check("sin tipo: el servicio empieza 2D", ll == ["2d"], (ll, rr))
ll, rr = servicio({"accion": "mapear", "tipo": "2d", "nombre": "x"})
check("2D: el servicio empieza 2D", ll == ["2d"], (ll, rr))
poner_conf("MAPEO_3D=si")
ll, rr = servicio({"accion": "mapear", "tipo": "3d", "nombre": "x"})
check("MAPEO_3D=si: el servicio empieza 3D", ll == ["3d"], (ll, rr))
ll, rr = servicio({"accion": "mapear", "tipo": "fusion", "nombre": "x"})
check("Cámara + LIDAR (fusion): el servicio lo empieza como fusion", ll == ["fusion"], (ll, rr))
poner_conf("")
ll, rr = servicio({"accion": "mapear", "tipo": "fusion", "nombre": "x"})
check("Cámara + LIDAR con el 3D apagado: no empieza y dice por qué",
      ll == [] and rr and rr[0][1] is False and "MAPEO_3D=si" in rr[0][0], (ll, rr))

shutil.rmtree(carpeta, ignore_errors=True)
n, ok = len(pc.resultados), sum(pc.resultados)
print(f"\n{ok}/{n} pruebas bien")
sys.exit(0 if ok == n else 1)
