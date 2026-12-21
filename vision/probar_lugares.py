#!/usr/bin/env python3
"""Pruebas del reconocimiento de lugares sin el robot (~1-2 min). No toca mapas ni datasets reales:
todo lo que escribe va a una carpeta temporal (ROBOT_DATASETS_LUGARES, PANEL_SLAM_DIR) y ROS corre en
otro dominio (ROS_DOMAIN_ID=77, solo localhost).

  1  lugares_datos: cuadros reales de un mapa con su pose (rtabmap-export, solo lee la .db)
  2  vista_camara: la vista simulada en la pose de cada cuadro real se parece a la real
  3  lugares_sim: rejilla y azar
  4  lugares_red: índice y evaluación (simulación -> real)
  5  grabador_lugares: cuadros + TF + orden.json falsos -> datos.npz y recorrido.csv
  6  ubicacion: con la profundidad de cuadros reales publicada, la red los ubica; con
     /rtabmap/localization_pose + TF, «ubicado (rtabmap)»; sin nada, «buscando»

Uso:  cd vision && .venv/bin/python probar_lugares.py [mapa3d_...]   (por defecto el unido más nuevo)
"""
import glob
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

AQUI = os.path.dirname(os.path.abspath(__file__))
TMP = tempfile.mkdtemp(prefix="probar_lugares_")
os.environ["ROBOT_DATASETS_LUGARES"] = os.path.join(TMP, "datasets")
os.environ["PANEL_SLAM_DIR"] = os.path.join(TMP, "shm")
os.environ["ROS_DOMAIN_ID"] = "77"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
os.environ.setdefault("OMP_NUM_THREADS", "2")
os.makedirs(os.environ["PANEL_SLAM_DIR"])
sys.path.insert(0, AQUI)

import numpy as np  # noqa: E402

import lugares_comun as L  # noqa: E402

PY = sys.executable
fallas = []


def chequear(nombre, ok, detalle=""):
    print(f"  {'✓' if ok else '✗'} {nombre}" + (f" · {detalle}" if detalle else ""))
    if not ok:
        fallas.append(nombre)


def mapa_por_defecto():
    unidos = []
    for info in sorted(glob.glob(os.path.join(L.MAPAS_3D, "mapa3d_*_info.json"))):
        base = os.path.basename(info)[:-len("_info.json")]
        if (L.leer_json(info, {}) or {}).get("tipo") == "unido" and os.path.exists(
                os.path.join(L.MAPAS_3D, base + "_cloud.ply")):
            unidos.append(base)
    return unidos[-1] if unidos else None


def ros(cmd):
    return subprocess.Popen(["bash", "-c", f"source /opt/ros/jazzy/setup.bash && {cmd}"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            preexec_fn=os.setsid)


def cortar(p, espera=20):
    try:
        os.killpg(p.pid, signal.SIGINT)
        p.wait(espera)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


PUBLICADOR = r'''
import json, math, sys, time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from tf2_ros import TransformBroadcaster
sys.path.insert(0, "%(aqui)s")
import lugares_comun as L
d = np.load("%(npz)s")
prof, color, pose = d["prof"], d["color"], d["pose"]
cuales = %(cuales)s
loc = %(loc)s
rclpy.init()
n = Node("publicador_prueba")
pp = n.create_publisher(Image, "/camera/depth/image_raw", qos_profile_sensor_data)
pc = n.create_publisher(Image, "/camera/color/image_raw", qos_profile_sensor_data)
pl = n.create_publisher(PoseWithCovarianceStamped, "/rtabmap/localization_pose", 10)
tfb = TransformBroadcaster(n)
fin = time.time() + %(segundos)s
k = 0
while time.time() < fin:
    i = cuales[(k // 8) %% len(cuales)]
    st = n.get_clock().now().to_msg()
    m = Image(); m.header.stamp = st; m.header.frame_id = "camera_depth_optical_frame"
    m.height, m.width, m.encoding, m.step = 120, 160, "16UC1", 320
    m.data = prof[i].tobytes(); pp.publish(m)
    c = Image(); c.header.stamp = st; c.height, c.width, c.encoding, c.step = 120, 160, "bgr8", 480
    c.data = color[i].tobytes(); pc.publish(c)
    if loc:
        t = TransformStamped(); t.header.stamp = st; t.header.frame_id = "map"; t.child_frame_id = "camera_link"
        x, y, z, yaw, _ = map(float, pose[i])
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
        t.transform.rotation.z, t.transform.rotation.w = math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2)
        tfb.sendTransform(t)
        if k %% 10 == 0:
            p = PoseWithCovarianceStamped(); p.header = t.header; pl.publish(p)
    json.dump({"t": time.time(), "dir": "FWD", "vel": 30, "origen": "persona"},
              open("%(shm)s/orden.json.tmp", "w")); import os; os.replace("%(shm)s/orden.json.tmp", "%(shm)s/orden.json")
    k += 1
    time.sleep(0.1)
n.destroy_node(); rclpy.shutdown()
'''


def publicar(npz, cuales, loc, segundos):
    ruta = os.path.join(TMP, f"pub_{time.time_ns()}.py")
    with open(ruta, "w") as f:
        f.write(PUBLICADOR % {"aqui": AQUI, "npz": npz, "cuales": list(cuales), "loc": loc,
                              "segundos": segundos, "shm": os.environ["PANEL_SLAM_DIR"]})
    return ros(f"{PY} {ruta}")


def main():
    base = sys.argv[1] if len(sys.argv) > 1 else mapa_por_defecto()
    if not base:
        print("✗ no hay un mapa unido con nube para probar")
        return 1
    print(f"Mapa de prueba: {base} · carpeta temporal {TMP}")

    print("1 · lugares_datos")
    import lugares_datos
    m = lugares_datos.extraer(base)
    chequear("cuadros reales con pose", m.get("cuadros", 0) >= 10, f"{m.get('cuadros')} cuadros, apto={m.get('apto')}")
    real_dir = os.path.join(L.carpeta_mapa(base), "real")
    d, _ = L.cargar_conjunto(real_dir)
    chequear("formato 160x120", d["prof"].shape[1:] == (120, 160) and d["color"].shape[1:] == (120, 160, 3))

    print("2 · vista_camara contra los cuadros reales")
    from vista_camara import Nube
    nube = Nube.de_mapa(base)
    errores, ts = [], []
    for i in range(len(d["pose"])):
        t0 = time.perf_counter()
        mm, _ = nube.vista(*d["pose"][i])
        ts.append(time.perf_counter() - t0)
        ok = (mm > 0) & (d["prof"][i] > 0)
        if ok.sum() > 200:
            errores.append(np.median(np.abs(mm[ok].astype(float) - d["prof"][i][ok])))
    med = float(np.median(errores)) if errores else 1e9
    chequear("error mediano de profundidad < 300 mm", med < 300, f"{med:.0f} mm, {np.median(ts) * 1000:.0f} ms por vista")

    print("3 · lugares_sim")
    import lugares_sim
    c_rej, man = lugares_sim.generar(base, "rejilla", paso=0.6, giro=30)
    chequear("rejilla", man and L.leer_json(os.path.join(c_rej, "manifiesto.json"))["cuadros"] > 50,
             f"{L.leer_json(os.path.join(c_rej, 'manifiesto.json'))['cuadros']} vistas, piso de {man['piso_de']}")
    c_az, _ = lugares_sim.generar(base, "azar", n=60)
    da, _ = L.cargar_conjunto(c_az)
    chequear("azar con randomización", len(da["pose"]) > 30 and (da["prof"] > 0).mean() > 0.1, f"{len(da['pose'])} vistas")

    print("4 · lugares_red")
    from lugares_red import Huella, Indice, evaluar
    h = Huella("geom-v1")
    ind = Indice.construir(base, h)
    ruta = ind.guardar(base)
    chequear("índice guardado", os.path.exists(ruta), f"{len(ind.h)} vistas")
    r = evaluar(base, h)
    chequear("evaluación sim → real corre", "aciertos_%" in r["sim → real"], json.dumps(r["sim → real"]))

    print("5 · grabador_lugares (ROS dominio 77)")
    gb = "mapa3d_20000101_000000"
    pub = publicar(os.path.join(real_dir, "datos.npz"), range(10), True, 9)
    time.sleep(1.5)
    g = ros(f"cd {AQUI} && {PY} grabador_lugares.py --base {gb} --hz 4")
    time.sleep(6)
    cortar(g)
    cortar(pub, 5)
    gdir = os.path.join(L.carpeta_mapa(gb), "grabado")
    ok = os.path.exists(os.path.join(gdir, "datos.npz"))
    if ok:
        dg, mg = L.cargar_conjunto(gdir)
        chequear("cuadros grabados con pose y orden", len(dg["pose"]) >= 5 and (dg["orden"] == 1).any(),
                 f"{len(dg['pose'])} cuadros, órdenes FWD: {int((dg['orden'] == 1).sum())}")
        chequear("recorrido.csv", os.path.exists(os.path.join(gdir, "recorrido.csv")))
    else:
        chequear("cuadros grabados con pose y orden", False, (g.stdout.read() or "")[-400:])

    print("6 · ubicacion (ROS dominio 77)")
    salida = os.path.join(os.environ["PANEL_SLAM_DIR"], "ubicacion.json")
    # a) solo la red: sin RTAB-Map, publica la profundidad de cuadros reales
    u = ros(f"cd {AQUI} && {PY} ubicacion.py --base {base} --modo red")
    pub = publicar(os.path.join(real_dir, "datos.npz"), range(0, len(d["pose"]), 3), False, 12)
    vistos = []
    fin = time.time() + 14
    while time.time() < fin:
        j = L.leer_json(salida, {}) or {}
        if j.get("red", {}).get("conf") is not None:
            vistos.append(j)
        time.sleep(0.5)
    cortar(pub, 5)
    cortar(u)
    chequear("la red da resultados en vivo", len(vistos) > 5,
             f"{len(vistos)} lecturas; estados {sorted({v['estado'] for v in vistos})}; "
             f"{vistos[-1]['red'].get('ms') if vistos else '?'} ms por consulta")
    # b) híbrido con RTAB-Map «reconociendo»
    u = ros(f"cd {AQUI} && {PY} ubicacion.py --base {base} --modo hibrido")
    pub = publicar(os.path.join(real_dir, "datos.npz"), [5], True, 8)
    time.sleep(7)
    j = L.leer_json(salida, {}) or {}
    cortar(pub, 5)
    time.sleep(1)
    chequear("híbrido: ubicado por RTAB-Map", j.get("estado") == "ubicado" and j.get("fuente") == "rtabmap",
             f"{j.get('estado')} / {j.get('fuente')}")
    j2 = None
    time.sleep(2)
    j2 = L.leer_json(salida, {}) or {}
    cortar(u)
    chequear("sin datos frescos no sigue «ubicado» por la red sola", j2.get("fuente") != "red" or j2.get("estado") != "ubicado",
             f"{j2.get('estado')} / {j2.get('fuente')}")
    j3 = L.leer_json(salida, {}) or {}
    chequear("al cerrar escribe «apagado»", j3.get("estado") == "apagado", str(j3.get("estado")))

    print(f"\n{'TODO BIEN' if not fallas else 'FALLARON: ' + ', '.join(fallas)}")
    shutil.rmtree(TMP, ignore_errors=True)
    return 1 if fallas else 0


if __name__ == "__main__":
    sys.exit(main())
