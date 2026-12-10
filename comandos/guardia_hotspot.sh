#!/bin/bash
# Vigilante (watchdog) del hotspot de la ESP32 (servicio de usuario robot-guardia-hotspot).
# Con dos WiFi (AP_IFACE para el hotspot y IFACE_WIFI para la red del lugar), cada 5 s revisa que
# AP_IFACE tenga el hotspot AP_CON. Si alguien lo apagó o puso otra red en esa WiFi (por ejemplo, desde
# el menú de red del escritorio), lo vuelve a encender: sin hotspot, la ESP32 y los motores quedan sin red.
# Para apagar el hotspot a propósito: systemctl --user stop robot-guardia-hotspot y luego hotspot_off.
source "$(dirname "$(readlink -f "$0")")/red_lib.sh"
hotspot_dedicado || { echo "El hotspot comparte la WiFi con la red del lugar (sin AP_IFACE aparte): no vigilo."; exit 0; }
echo "Vigilando el hotspot $AP_SSID en $AP_IFACE (la red del lugar va por $IFACE_WIFI)."
while true; do
  if [ -e "/sys/class/net/$AP_IFACE" ] && ! hotspot_encendido; then
    otra=$(nmcli -g GENERAL.CONNECTION dev show "$AP_IFACE" 2>/dev/null)
    echo "El hotspot no estaba en $AP_IFACE (tenía: ${otra:-nada}): lo vuelvo a encender."
    nmcli -w 30 con up "$AP_CON" ifname "$AP_IFACE" >/dev/null 2>&1 && echo "Hotspot encendido de nuevo." \
      || echo "No pude encender el hotspot en $AP_IFACE."
  fi
  sleep 5
done
