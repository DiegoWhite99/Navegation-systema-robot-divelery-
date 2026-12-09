#!/bin/bash
# Instala solo el servicio de mapeo (robot-mapeo) como servicio de USUARIO: sin sudo. Lo instala
# también instalar_panel_url.sh (la consola); este queda para instalarlo por separado.
# Con él, la consola (http://IP-del-robot:6080) mapea con la cámara 3D (con MAPEO_3D=si en robot.conf)
# o con el LIDAR 2D, y EXPLORAR maneja solo, sin el panel Tk.
# Si el panel Tk está abierto, el servicio espera y es el panel el que atiende (solo en 3D).
# Con el servicio instalado, ni el arranque ni "delivery" abren el panel Tk.
# El panel se abre a pedido con abrir_panel (desde tu PC: ssh -Y robotic abrir_panel).
#   Ver qué hace:  journalctl --user -u robot-mapeo -f
#   Quitarlo:      systemctl --user disable --now robot-mapeo
set -e
DIR="$(dirname "$(readlink -f "$0")")"
mkdir -p ~/.config/systemd/user
cp "$DIR/robot-mapeo.service" ~/.config/systemd/user/robot-mapeo.service
systemctl --user daemon-reload
systemctl --user enable --now robot-mapeo
sleep 2
if systemctl --user is-active --quiet robot-mapeo; then
  echo "✓ Servicio de mapeo instalado y encendido (arranca solo con la sesión del robot)."
  echo "  La consola ya no necesita el panel para mapear (cámara 3D o LIDAR 2D) ni para EXPLORAR."
  echo "  «delivery» ya no abre el panel Tk; si lo necesitas: abrir_panel (desde tu PC: ssh -Y robotic abrir_panel)."
  journalctl --user -u robot-mapeo -n 3 --no-pager | sed 's/^/    /'
else
  echo "✗ El servicio no quedó encendido. Revisa: journalctl --user -u robot-mapeo -n 30"
  exit 1
fi
