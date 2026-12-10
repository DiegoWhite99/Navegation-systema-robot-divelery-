#!/bin/bash
# Funciones compartidas por los comandos de red del Robot Delivery.
CONF="$HOME/.config/robot_delivery/robot.conf"
[ -f "$CONF" ] || CONF="/home/robotic/.config/robot_delivery/robot.conf"
# shellcheck source=/dev/null
source "$CONF"
CACHE_REDES="/home/robotic/.cache/robot_delivery/redes.txt"
# Dónde va el hotspot de la ESP32: AP_IFACE (un adaptador WiFi USB aparte, siempre encendido y sin
# tocar la WiFi interna) o, sin AP_IFACE, la misma WiFi interna (IFACE_WIFI), como antes del 2026-12-10.
AP_IFACE="${AP_IFACE:-$IFACE_WIFI}"
hotspot_dedicado() { [ "$AP_IFACE" != "$IFACE_WIFI" ]; }
hotspot_encendido() { [ "$(nmcli -g GENERAL.CONNECTION dev show "$AP_IFACE" 2>/dev/null)" = "$AP_CON" ]; }

conexion_wifi() {   # nombre de la conexión activa en la WiFi ("" si no hay)
  local c; c=$(nmcli -g GENERAL.CONNECTION dev show "$IFACE_WIFI" 2>/dev/null)
  [ "$c" = "--" ] && c=""; echo "$c"
}
ssid_de() { nmcli -g 802-11-wireless.ssid con show "$1" 2>/dev/null; }
hotspot_activo() { [ "$(conexion_wifi)" = "$AP_CON" ]; }   # el hotspot ocupa la WiFi interna (no puede buscar redes)
# La WiFi apagada desde el escritorio (o con "nmcli radio wifi off") sigue apagada al reiniciar, y
# sin ella no hay hotspot ni ESP32: los motores solo obedecen por WiFi.
radio_wifi_apagada() { [ "$(nmcli radio wifi 2>/dev/null)" = disabled ]; }
encender_radio_wifi() {
  radio_wifi_apagada || return 0
  echo "La WiFi de la Orin estaba apagada: la enciendo."
  nmcli radio wifi on || return 1
  for _ in $(seq 15); do   # hasta que la placa WiFi deja de estar «unavailable»
    [ "$(nmcli -t -f DEVICE,STATE dev 2>/dev/null | grep "^$IFACE_WIFI:" | cut -d: -f2)" != unavailable ] && return 0
    sleep 1
  done
}
ip_de() { ip -4 -o addr show dev "$1" 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1; }

guardar_escaneo() {  # SSID:SEÑAL:SEGURIDAD, sin repetidos, de mayor a menor señal
  # Con el hotspot encendido la WiFi no puede buscar redes: se conserva la última lista buena.
  hotspot_activo && return 0
  nmcli -t -f SSID,SIGNAL,SECURITY dev wifi list --rescan "${1:-yes}" ifname "$IFACE_WIFI" 2>/dev/null \
    | grep -v '^:' | grep -v "^$AP_SSID:" | sort -t: -k2,2nr | awk -F: '!vistos[$1]++' > "$CACHE_REDES.tmp"
  [ -s "$CACHE_REDES.tmp" ] && mv "$CACHE_REDES.tmp" "$CACHE_REDES"; rm -f "$CACHE_REDES.tmp"
}

crear_perfil_hotspot() {
  nmcli -t -f NAME con show | grep -qx "$AP_CON" && return
  nmcli con add type wifi ifname "$AP_IFACE" con-name "$AP_CON" autoconnect no \
    ssid "$AP_SSID" 802-11-wireless.mode ap 802-11-wireless.band bg ipv4.method shared \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$AP_CLAVE" >/dev/null
  reforzar_hotspot
}

reforzar_hotspot() {  # canal fijo, sin ahorro de energía y, en modo ap o en su adaptador, que se reencienda solo
  local auto=no; { [ "${ARRANQUE_RED:-ap}" = ap ] || hotspot_dedicado; } && auto=yes
  nmcli con modify "$AP_CON" connection.interface-name "$AP_IFACE" \
    802-11-wireless.band bg 802-11-wireless.channel "${AP_CANAL:-1}" \
    802-11-wireless.powersave 2 connection.autoconnect "$auto" connection.autoconnect-priority 999 \
    connection.autoconnect-retries 0 >/dev/null 2>&1
}
