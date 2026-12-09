#!/bin/bash
# Arranque automático del Robot Delivery al iniciar la sesión gráfica.
# Lo lanza ~/.config/autostart/robot-delivery-panel.desktop
LOG=/home/robotic/.cache/robot_delivery/autostart.log
exec >>"$LOG" 2>&1
echo "=== $(date '+%F %T') arranque de sesión (DISPLAY=$DISPLAY)"
sleep 5   # deja que GNOME termine de cargar el escritorio
# Con el Panel clásico instalado, el panel se abre en su pantalla (la que se ve en el navegador):
# se espera a que esa pantalla (servicio de usuario robot-panel-pantalla) esté lista, hasta 30 s.
if systemctl --user is-enabled --quiet robot-panel-pantalla 2>/dev/null; then
  for _ in $(seq 30); do
    DISPLAY=:51 XAUTHORITY=$HOME/.cache/robot_delivery/panel_url.xauth timeout 3 xprop -root >/dev/null 2>&1 && break
    sleep 1
  done
fi
# Con el servicio de mapeo instalado (lo instala instalar_panel_url.sh), la consola hace todo y el
# panel Tk no se abre solo (el robot no tiene monitor): a pedido con abrir_panel.
if systemctl --user is-enabled --quiet robot-mapeo 2>/dev/null; then
  /home/robotic/Documents/ROS/comandos/delivery web
else
  /home/robotic/Documents/ROS/comandos/delivery
fi
