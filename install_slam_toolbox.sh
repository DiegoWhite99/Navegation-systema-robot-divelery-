#!/bin/bash
# Instalacion de SLAM Toolbox para ROS 2 Jazzy
# Ejecutar con: sudo bash install_slam_toolbox.sh
set -e

if [ "$EUID" -ne 0 ]; then
  echo "Este script debe ejecutarse con sudo: sudo bash install_slam_toolbox.sh"
  exit 1
fi

echo "== Instalando slam_toolbox =="
apt update
apt install -y ros-jazzy-slam-toolbox

echo ""
echo "slam_toolbox instalado correctamente."
echo "Ahora compila el paquete de configuracion con:"
echo "  cd ~/Documents/ROS/ros2_ws"
echo "  colcon build --packages-select slam_toolbox_bringup"
echo "  source install/setup.bash"
