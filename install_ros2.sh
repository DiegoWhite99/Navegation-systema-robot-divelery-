#!/bin/bash
# Script de instalacion de ROS 2 Jazzy Jalisco en Ubuntu 24.04 (Jetson)
# Ejecutar con: sudo bash install_ros2.sh
set -e

if [ "$EUID" -ne 0 ]; then
  echo "Este script debe ejecutarse con sudo: sudo bash install_ros2.sh"
  exit 1
fi

echo "== 1. Configurando locale =="
apt update && apt install -y locales
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

echo "== 2. Habilitando repositorio Universe =="
apt install -y software-properties-common
add-apt-repository universe -y

echo "== 3. Agregando el repositorio APT de ROS 2 =="
apt update && apt install -y curl gnupg2
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
apt install -y /tmp/ros2-apt-source.deb

echo "== 4. Instalando ROS 2 Jazzy (desktop) =="
apt update
apt upgrade -y
apt install -y ros-jazzy-desktop

echo "== 5. Instalando herramientas de desarrollo (colcon, rosdep) =="
apt install -y python3-colcon-common-extensions python3-rosdep python3-argcomplete

echo "== 6. Inicializando rosdep =="
rosdep init || echo "rosdep ya estaba inicializado"
su - "$SUDO_USER" -c "rosdep update"

echo ""
echo "Instalacion completa. Agrega esto a tu ~/.bashrc si no lo hace el manual:"
echo "  source /opt/ros/jazzy/setup.bash"
