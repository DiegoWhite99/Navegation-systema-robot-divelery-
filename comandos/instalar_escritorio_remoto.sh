#!/bin/bash
# Instala el ESCRITORIO REMOTO del robot: ves y manejas la pantalla real (la app completa) desde el PC.
#   x11vnc  comparte la pantalla del robot solo dentro de la Orin (127.0.0.1:5900)
#   xrdp    puerto 3389: Escritorio remoto de Windows (mstsc) / Remmina, pide la clave
# Ejecutar UNA vez con: sudo bash ~/Documents/ROS/comandos/instalar_escritorio_remoto.sh
set -e
[ "$EUID" -eq 0 ] || { echo "Ejecuta con: sudo bash $0"; exit 1; }
U=robotic; H=/home/$U; UID_U=$(id -u $U)
source $H/.config/robot_delivery/robot.conf

echo "1/4 Instalando x11vnc…"
apt-get install -y x11vnc >/dev/null

echo "2/4 Configurando xrdp para que muestre la pantalla del robot…"
INI=/etc/xrdp/xrdp.ini
[ -f $INI.bak-robot ] || cp $INI $INI.bak-robot
if ! grep -q '^\[Robot\]' $INI; then
  sed -i 's/^\[Xorg\]/[Robot]\nname=Pantalla del robot\nlib=libvnc.so\nusername=na\npassword=ask\nip=127.0.0.1\nport=5900\n\n[Xorg]/' $INI
fi
sed -i 's/^autorun=.*/autorun=Robot/' $INI

echo "3/4 Clave y servicio de pantalla…"
sudo -u $U x11vnc -storepasswd "$RDP_CLAVE" $H/.config/robot_delivery/vnc.pass >/dev/null 2>&1
chmod 600 $H/.config/robot_delivery/vnc.pass; chown $U: $H/.config/robot_delivery/vnc.pass
sudo -u $U XDG_RUNTIME_DIR=/run/user/$UID_U DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/$UID_U/bus \
  systemctl --user enable --now robot-pantalla.service

echo "4/4 Encendiendo xrdp…"
systemctl enable xrdp >/dev/null 2>&1
systemctl restart xrdp
command -v ufw >/dev/null && ufw status | grep -q "Status: active" && ufw allow 3389/tcp >/dev/null
sleep 3
echo
ss -ltn | grep -q ':3389\b' && echo "✓ xrdp escuchando (3389)" || echo "✗ xrdp no arrancó: journalctl -u xrdp -n 20"
ss -ltn | grep -q '127.0.0.1:5900' && echo "✓ pantalla del robot compartida" || echo "✗ pantalla no compartida: journalctl --user -u robot-pantalla -n 20"
echo
echo "En el PC: 'Conexión a Escritorio remoto' -> $(hostname -I | awk '{print $1}') (o 10.42.0.1 en Diver_robot)"
echo "Usuario: $RDP_USUARIO   Clave: $RDP_CLAVE"
