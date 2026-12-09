#!/bin/bash
# Instala la consola del robot (servicios de USUARIO, sin sudo):
#   - robot-panel-url: la consola web con clave → http://IP-del-robot:6080 (Cockpit, Mapas, Salud,
#     Calibrar, Ajustes). Le pasa las órdenes a robot-web, que solo escucha dentro de la Orin.
#   - robot-mapeo: el que mapea (cámara 3D o LIDAR 2D) y lanza Explorar, sin el panel Tk.
#   Ver qué hace:  journalctl --user -u robot-panel-url -f ; journalctl --user -u robot-mapeo -f
#   Quitarlo:      systemctl --user disable --now robot-panel-url robot-mapeo
set -e
DIR="$(dirname "$(readlink -f "$0")")"
mkdir -p ~/.config/systemd/user
cp "$DIR/robot-panel-url.service" "$DIR/robot-mapeo.service" ~/.config/systemd/user/
# El «Panel clásico» (el Tk en el navegador por noVNC) se quitó el 2026-12-04: si quedó de antes, se apaga.
systemctl --user disable --now robot-panel-pantalla 2>/dev/null || true
rm -f ~/.config/systemd/user/robot-panel-pantalla.service
systemctl --user daemon-reload
if [ ! -f ~/.config/robot_delivery/panel_url.json ]; then
  echo "Clave para entrar (anótala; se cambia en Ajustes de la consola o con: panel_url clave):"
  python3 "$DIR/panel_url.py" clave --generar | sed 's/^/  /'
fi
servicios="robot-panel-url robot-mapeo"
systemctl --user enable --now $servicios
sleep 2
mal=""
for s in $servicios; do systemctl --user is-active --quiet "$s" || mal="$mal $s"; done
if [ -n "$mal" ]; then
  echo "✗ No quedó encendido:$mal. Revisa:"
  for s in $mal; do echo "    journalctl --user -u $s -n 30"; done
  exit 1
fi
source <(sed -n '/^url_panel()/,/^}/p' "$DIR/abrir_panel")
if [ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" = yes ]; then
  echo "✓ Consola instalada y encendida (arranca sola al prender el robot, sin esperar el escritorio)."
else
  echo "✓ Consola instalada y encendida (arranca con la sesión del escritorio)."
  echo "  Para que arranque apenas prenda el robot, aunque el escritorio no abra, una vez:"
  echo "    sudo loginctl enable-linger $USER"
fi
echo "  Ábrela en el navegador:  $(url_panel)"
echo "  El mapeo (cámara 3D o LIDAR 2D) y Explorar los hace robot-mapeo: ya no hace falta el panel Tk,"
echo "  y ni el arranque ni «delivery» lo abren (si lo necesitas: abrir_panel)."
