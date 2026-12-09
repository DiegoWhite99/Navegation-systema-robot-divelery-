#!/bin/bash
# Guarda el mapa actual generado por slam_toolbox en ~/Documents/ROS/mapas/
# Uso: bash guardar_mapa.sh [nombre_opcional]
set -e

source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS/ros2_ws/install/setup.bash 2>/dev/null || true

NOMBRE="${1:-mapa_$(date +%Y%m%d_%H%M%S)}"
DESTINO=~/Documents/ROS/mapas/"$NOMBRE"

mkdir -p ~/Documents/ROS/mapas

echo "Guardando mapa como: $DESTINO.pgm / $DESTINO.yaml"
# save_map_timeout: por defecto espera el mapa solo 2 s, poco si la Orin está cargada
ros2 run nav2_map_server map_saver_cli -f "$DESTINO" --ros-args -p save_map_timeout:=10.0
echo "Listo."
