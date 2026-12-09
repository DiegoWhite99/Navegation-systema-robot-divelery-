#!/usr/bin/env python3
"""Mide cuánto consume un mapeo de verdad (2D o 3D) mientras se hace: CPU y RAM de cada proceso.
Solo mira (/proc): no lanza ni detiene nada. Úsalo con el mapeo ya andando desde la web o el panel:

  python3 ~/Documents/ROS/navegacion/medir_mapeo.py          # 60 s
  python3 ~/Documents/ROS/navegacion/medir_mapeo.py 120      # otros segundos

CPU en % de UN núcleo (la Orin tiene 6). RAM = PSS (lo que de verdad ocupa cada proceso).
Para decidir 2D o 3D: medir un mapeo de cada tipo, del mismo lugar y moviéndose igual.
"""
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from medir_recursos import Medidor, ram_disponible_mb  # noqa: E402

PROCESOS = {
    # 3D (cámara)
    "cámara Astra": "astra_camera_node",
    "RTAB-Map (SLAM 3D)": "lib/rtabmap_slam/",
    "odometría visual / ICP": "lib/rtabmap_odom/",
    "rgbd_sync": "lib/rtabmap_sync/",
    "detector YOLO": "detector_objetos.py",
    # 2D (LIDAR)
    "driver LIDAR": "ydlidar_ros2_driver_node",
    "slam_toolbox (SLAM 2D)": "async_slam_toolbox_node",
    "TF fijas": "static_transform_publisher",
    # los dos
    "plano en vivo (mapa_web)": "mapa_web.py",
    "agente": "agente_ros.py",
}


def main():
    segundos = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    med = Medidor(PROCESOS)
    print(f"Midiendo {segundos:.0f} s… (RAM libre ahora: {ram_disponible_mb():.0f} MB)", flush=True)
    fin = time.monotonic() + segundos
    while time.monotonic() < fin:
        med.muestra()
        time.sleep(2)
    r = med.resumen()
    if len(r) <= 2:
        print("No encontré procesos de mapeo andando. Empieza un mapeo y vuelve a medir.")
        return 1
    print(f"\n{'proceso':<26}{'CPU media':>10}{'CPU máx':>9}{'RAM':>9}")
    for nombre, d in r.items():
        if nombre in ("total", "ram_libre_min_mb"):
            continue
        print(f"{nombre:<26}{d['cpu_media']:>9.0f}%{d['cpu_max']:>8.0f}%{d['ram_mb']:>6.0f} MB")
    t = r["total"]
    print(f"{'TOTAL':<26}{t['cpu_media']:>9.0f}%{'':>9}{t['ram_mb']:>6.0f} MB")
    print(f"RAM libre mínima durante la medición: {r.get('ram_libre_min_mb', 0):.0f} MB")
    ruta = os.path.expanduser(f"~/.cache/robot_delivery/medicion_mapeo_{time.strftime('%Y%m%d_%H%M%S')}.json")
    os.makedirs(os.path.dirname(ruta), exist_ok=True)
    with open(ruta, "w", encoding="utf-8") as f:
        json.dump(r, f, indent=1, ensure_ascii=False)
    print(f"Guardado en {ruta}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
