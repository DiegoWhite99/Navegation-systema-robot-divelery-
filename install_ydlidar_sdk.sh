#!/bin/bash
# Instalacion de YDLidar-SDK (necesaria para compilar ydlidar_ros2_driver).
# El LIDAR conectado resulto ser un YDLIDAR X2/X2L, NO un RPLIDAR
# (protocolo distinto, confirmado analizando los bytes crudos del puerto serie).
# Ejecutar con: sudo bash install_ydlidar_sdk.sh
set -e

if [ "$EUID" -ne 0 ]; then
  echo "Este script debe ejecutarse con sudo: sudo bash install_ydlidar_sdk.sh"
  exit 1
fi

echo "== Instalando dependencias de build =="
apt update
apt install -y cmake build-essential

BUILD_DIR="/home/${SUDO_USER}/Documents/ROS/YDLidar-SDK"

if [ ! -d "$BUILD_DIR" ]; then
  echo "== Clonando YDLidar-SDK =="
  sudo -u "$SUDO_USER" git clone https://github.com/YDLIDAR/YDLidar-SDK.git "$BUILD_DIR"
fi

echo "== Corrigiendo permisos (por si un intento anterior dejo archivos de root) =="
chown -R "$SUDO_USER":"$SUDO_USER" "$BUILD_DIR"

echo "== Compilando YDLidar-SDK =="
sudo -u "$SUDO_USER" mkdir -p "$BUILD_DIR/build"
cd "$BUILD_DIR/build"
sudo -u "$SUDO_USER" cmake ..
sudo -u "$SUDO_USER" make -j"$(nproc)"

echo "== Instalando YDLidar-SDK en el sistema (necesario para find_package(ydlidar_sdk)) =="
make install
ldconfig

echo ""
echo "Listo. YDLidar-SDK instalado. Ahora se puede compilar ydlidar_ros2_driver con colcon."
