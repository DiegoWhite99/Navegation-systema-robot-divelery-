#!/bin/bash
# Instalacion del driver del LIDAR (RPLIDAR) y del map_saver de Nav2
# Ejecutar con: sudo bash install_rplidar.sh
set -e

if [ "$EUID" -ne 0 ]; then
  echo "Este script debe ejecutarse con sudo: sudo bash install_rplidar.sh"
  exit 1
fi

echo "== Instalando driver rplidar_ros y map_server de Nav2 =="
apt update
apt install -y ros-jazzy-rplidar-ros ros-jazzy-nav2-map-server

echo "== Agregando a $SUDO_USER al grupo dialout (acceso a /dev/ttyUSB0) =="
usermod -aG dialout "$SUDO_USER"

echo ""
echo "Listo. IMPORTANTE: el usuario $SUDO_USER debe CERRAR SESION Y VOLVER A ENTRAR"
echo "(o reiniciar) para que el nuevo grupo 'dialout' tenga efecto."
