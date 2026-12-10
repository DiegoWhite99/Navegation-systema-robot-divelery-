#!/bin/bash
# Red al encender la Orin (lo ejecuta robot-red-respaldo.service), según ARRANQUE_RED:
#   lugar -> solo la WiFi del lugar (las redes guardadas, p. ej. WIFICUN_ADMIN): NUNCA enciende el
#            hotspot. La ESP32 y el panel por URL van por esa red. Sin WiFi en 60 s queda el cable.
#   ap    -> enciende siempre la red propia (Diver_robot); desde ahí se usa add_network.
#   wifi  -> espera 60 s a una WiFi guardada; si no hay ninguna, enciende Diver_robot.
source /home/robotic/Documents/ROS/comandos/red_lib.sh
[ "$ARRANQUE_RED" = lugar ] || crear_perfil_hotspot
nmcli -t -f NAME con show 2>/dev/null | grep -qx "$AP_CON" && reforzar_hotspot   # en lugar: sin autoarranque
for _ in $(seq 20); do nmcli -t -f RUNNING general 2>/dev/null | grep -q running && break; sleep 1; done
encender_radio_wifi   # apagada desde el escritorio, seguiría apagada: sin WiFi no hay ESP32
# Hotspot de la ESP32 en su adaptador WiFi USB (AP_IFACE): siempre, sea cual sea ARRANQUE_RED, porque no
# toca la WiFi interna. Se espera hasta 30 s a que el adaptador aparezca (driver 8192eu).
if hotspot_dedicado; then
  crear_perfil_hotspot; reforzar_hotspot
  for _ in $(seq 30); do [ -e "/sys/class/net/$AP_IFACE" ] && break; sleep 1; done
  if [ -e "/sys/class/net/$AP_IFACE" ]; then
    hotspot_encendido || nmcli con up "$AP_CON" ifname "$AP_IFACE" || echo "No pude encender el hotspot de la ESP32 en $AP_IFACE."
  else
    echo "No veo el adaptador WiFi USB ($AP_IFACE): sin hotspot, la ESP32 no tiene red."
  fi
fi
if [ "$ARRANQUE_RED" = lugar ]; then
  for _ in $(seq 12); do [ -n "$(conexion_wifi)" ] && { echo "WiFi del lugar: $(conexion_wifi)"; exit 0; }; sleep 5; done
  echo "Sin WiFi del lugar en 60 s (el hotspot está quitado: ARRANQUE_RED=lugar). Queda el cable de red."
  exit 0
fi
if [ "${ARRANQUE_RED:-ap}" = ap ]; then
  sleep 5
  guardar_escaneo yes   # lista de redes para add_network (con el AP encendido no se puede buscar)
  nmcli con up "$AP_CON"
  exit 0
fi
for _ in $(seq 12); do [ -n "$(conexion_wifi)" ] && exit 0; sleep 5; done
guardar_escaneo yes
nmcli con up "$AP_CON"
