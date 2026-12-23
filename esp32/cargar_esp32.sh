#!/bin/bash
# Compila robot_motores y lo carga a la ESP32-S3. Desde el 2026-12-09 la ESP32 TRABAJA POR CABLE USB
# (aislado con ADuM3160, ESP_TRANSPORTE=cable en robot.conf): el cable se queda conectado. La WiFi de
# la placa solo sirve para la carga por OTA.
#   cargar_esp32.sh             compila, carga por el cable USB (para robot-web con sudo mientras carga)
#                               y al final verifica la comunicación por el ESP_TRANSPORTE de robot.conf (cable o wifi)
#   cargar_esp32.sh wifi [IP]   compila y carga por WiFi (OTA, puerto 3232): sin cable y sin sudo.
#                               Necesita el firmware v2 o v3 ya cargado y el robot DETENIDO: en movimiento
#                               la ESP32 no atiende la carga.
#   cargar_esp32.sh compilar    solo compila (sirve sin la placa conectada)
# Red a la que se une la ESP32 (robot.conf):
#   ESP_RED_SSID   la WiFi del lugar (p. ej. WIFICUN_ADMIN; 2.4 GHz). Su clave la toma de NetworkManager
#                  (la Orin ya está unida a esa red; conexión ESP_RED_CON, si no, la del mismo nombre)
#                  o de ESP_RED_CLAVE. Sin ESP_RED_SSID: el hotspot de la Orin (AP_SSID / AP_CLAVE).
#   ORIN_IP        con un router dedicado: IP fija de la Orin (sin clave de órdenes, obedece a esa IP).
# Claves propias del robot (se crean solas la primera vez y quedan en robot.conf, solo letras hex):
#   ESP_CLAVE_ORDENES  firma de cada orden (firmware v3): en una red compartida nadie más mueve el robot.
#                      robot-web la lee al arrancar: tras cambiarla, cargar el firmware y reiniciar robot-web.
#   OTA_CLAVE          carga por WiFi (no la de la red: en una WiFi compartida la saben otros).
# Cambiar la red o las claves exige volver a cargar el firmware. red_config.h queda solo para el usuario.
# Desde el 2026-12-23 por cable se carga robot_freno (código del usuario + orin_cable.ino).
# robot_motores queda solo para "wifi" (OTA).
RED_DIR="$(dirname "$(readlink -f "$0")")/robot_motores"
if [ "$1" = wifi ]; then DIR="$RED_DIR"
else DIR="$(dirname "$RED_DIR")/robot_freno"; fi
FQBN="esp32:esp32:esp32s3:CDCOnBoot=cdc"   # USB nativo como Serial; el puerto UART queda como Serial0
command -v arduino-cli >/dev/null || { echo "Falta arduino-cli: corre primero instalar_arduino.sh"; exit 1; }
CONF=/home/robotic/.config/robot_delivery/robot.conf
source "$CONF"
nueva_clave() { python3 -c 'import secrets, sys; print(secrets.token_hex(int(sys.argv[1])))' "$1"; }
if [ -z "$ESP_CLAVE_ORDENES" ]; then
  ESP_CLAVE_ORDENES=$(nueva_clave 32)
  printf '\n# Firma de las órdenes de la Orin a la ESP32 (la creó cargar_esp32.sh; va en el firmware)\nESP_CLAVE_ORDENES=%s\n' \
    "$ESP_CLAVE_ORDENES" >> "$CONF"
  echo "· Clave nueva para firmar las órdenes (guardada en robot.conf)."
fi
[[ "$ESP_CLAVE_ORDENES" =~ ^[0-9a-fA-F]{32,128}$ ]] || { echo "✗ ESP_CLAVE_ORDENES en robot.conf no es una clave válida (hex)."; exit 1; }
if [ -z "$OTA_CLAVE" ]; then
  OTA_CLAVE=$(nueva_clave 16)
  printf '# Clave de la carga del firmware por WiFi (la creó cargar_esp32.sh)\nOTA_CLAVE=%s\n' "$OTA_CLAVE" >> "$CONF"
  echo "· Clave nueva para cargar el firmware por WiFi (guardada en robot.conf)."
fi
RED_SSID="${ESP_RED_SSID:-$AP_SSID}"
RED_CLAVE="$ESP_RED_CLAVE"
if [ -z "$RED_CLAVE" ] && [ -n "$ESP_RED_SSID" ]; then
  RED_CLAVE=$(nmcli --escape no -s -g 802-11-wireless-security.psk connection show "${ESP_RED_CON:-$ESP_RED_SSID}" 2>/dev/null)
  [ -n "$RED_CLAVE" ] || {
    echo "✗ No encuentro la clave de la WiFi «$ESP_RED_SSID» en NetworkManager (conexión «${ESP_RED_CON:-$ESP_RED_SSID}»)."
    echo "  Une la Orin a esa red una vez, o pon en robot.conf ESP_RED_CON=<nombre de la conexión>."; exit 1; }
fi
RED_CLAVE="${RED_CLAVE:-$AP_CLAVE}"
WEB="http://127.0.0.1:${PUERTO_WEB:-6395}"
c_cadena() { local s=${1//\\/\\\\}; s=${s//\"/\\\"}; printf '"%s"' "$s"; }
(
  umask 077
  {
    echo "// Generado por cargar_esp32.sh desde robot.conf: no editar a mano. Lleva claves: no compartirlo."
    echo "#pragma once"
    echo "#define RED_SSID  $(c_cadena "$RED_SSID")"
    echo "#define RED_CLAVE $(c_cadena "$RED_CLAVE")"
    echo "#define RED_OTA_CLAVE $(c_cadena "$OTA_CLAVE")"
    echo "#define RED_CLAVE_ORDENES \"$ESP_CLAVE_ORDENES\""
    if [ -n "$ORIN_IP" ]; then echo "#define RED_ORIN_IP \"$ORIN_IP\""; fi
  } > "$RED_DIR/red_config.h.tmp"
) && mv "$RED_DIR/red_config.h.tmp" "$RED_DIR/red_config.h" && chmod 600 "$RED_DIR/red_config.h" \
  || { echo "✗ No pude escribir $DIR/red_config.h"; exit 1; }
SALIDA="$(mktemp -d)"
trap 'rm -rf "$SALIDA"' EXIT
echo "Compilando (red: $RED_SSID, órdenes firmadas${ORIN_IP:+, Orin en $ORIN_IP})…"
arduino-cli compile --fqbn "$FQBN" --output-dir "$SALIDA" "$DIR" || { echo "✗ No compiló."; exit 1; }
[ "$1" = compilar ] && { echo "✓ Compila bien."; exit 0; }

if [ "$1" = wifi ]; then
  ESPOTA="$(ls ~/.arduino15/packages/esp32/hardware/esp32/*/tools/espota.py 2>/dev/null | sort -V | tail -1)"
  [ -f "$ESPOTA" ] || { echo "✗ No encuentro espota.py (viene con el soporte ESP32 de arduino-cli)."; exit 1; }
  BIN="$SALIDA/robot_motores.ino.bin"
  [ -f "$BIN" ] || { echo "✗ No encuentro el firmware compilado ($BIN)."; exit 1; }
  ESTADO="$(curl -s --max-time 2 "$WEB/api/motores")"
  IP="${2:-$ESP_IP}"
  [ -z "$IP" ] && IP="$(python3 -c 'import json,sys; print(json.load(sys.stdin).get("puerto","").split()[-1])' <<<"$ESTADO" 2>/dev/null)"
  [[ "$IP" =~ ^[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+$ ]] || {
    echo "✗ No sé la IP de la ESP32 (¿está encendida y conectada? revisa con calibration)."
    echo "  Si la sabes: ./cargar_esp32.sh wifi <IP de la ESP32>"; exit 1; }
  MODO="$(python3 -c 'import json,sys; print(json.load(sys.stdin).get("telemetria",{}).get("modo",""))' <<<"$ESTADO" 2>/dev/null)"
  if [ -n "$MODO" ] && [ "$MODO" != STOP ]; then
    echo "✗ El robot se está moviendo ($MODO): detenlo antes de cargar."; exit 1
  fi
  curl -s --max-time 2 -X POST -H "Content-Type: application/json" -d '{}' "$WEB/api/parar" >/dev/null
  echo "Cargando por WiFi a $IP (unos 20 s; al terminar la ESP32 se reinicia y vuelve sola)…"
  if python3 "$ESPOTA" -i "$IP" -p 3232 -a "$OTA_CLAVE" -f "$BIN" -r; then
    echo "✓ Firmware cargado por WiFi. En unos segundos vuelve a responder; revisa con: calibration"
    exit 0
  fi
  echo "✗ Falló la carga por WiFi. Revisa que el robot esté detenido y que la ESP32 ya tenga el"
  echo "  firmware v2 (la primera vez se carga por cable: ./cargar_esp32.sh)."
  exit 1
fi

mapfile -t puertos < <(ls /dev/serial/by-id/* 2>/dev/null | grep -viE "silicon_labs|cp210" ; ls /dev/ttyACM* 2>/dev/null)
[ ${#puertos[@]} -eq 0 ] && { echo "✗ No veo la ESP32. Conéctala por USB (y si no aparece, mantén BOOT y pulsa RESET)."; exit 1; }
if [ ${#puertos[@]} -gt 1 ]; then
  i=1; for p in "${puertos[@]}"; do echo "  $i) $p"; i=$((i+1)); done
  read -rp "¿En cuál está la ESP32? " n; PUERTO="${puertos[$((n-1))]}"
else PUERTO="${puertos[0]}"; fi
echo "Parando el servidor web para liberar el puerto ($PUERTO)…"
sudo systemctl stop robot-web
arduino-cli upload --fqbn "$FQBN" -p "$PUERTO" --input-dir "$SALIDA" "$DIR" && ok=1
sudo systemctl start robot-web
[ -n "$ok" ] || { echo "✗ Falló la carga. Prueba: mantén BOOT, pulsa RESET, suelta BOOT y repite."; exit 1; }
TR="${ESP_TRANSPORTE:-wifi}"
if [ "$TR" = cable ]; then
  echo "✓ Firmware cargado. NO desconectes el cable: la ESP32 trabaja por él."
  ESPERA=20
else
  echo "✓ Firmware cargado. La ESP32 se une a la WiFi «$RED_SSID» y recibe las órdenes por ella (ESP_TRANSPORTE=$TR)."
  ESPERA=40      # arrancar, unirse a la WiFi y que el puente la encuentre
fi
echo "Verificando la comunicación por $TR (hasta $ESPERA s)…"
for i in $(seq 1 $ESPERA); do
  sleep 1
  R="$(curl -s --max-time 2 "$WEB/api/motores")"
  python3 - "$R" "$i" "$TR" "$ESPERA" <<'PY' && exit 0
import json, sys
try:
    d = json.loads(sys.argv[1])
except ValueError:
    sys.exit(1)
e, t = d.get("enlace") or {}, d.get("telemetria") or {}
tr = sys.argv[3]
listo = d.get("conectada") and d.get("transporte") == tr and (tr != "cable" or t.get("tr") == "cable") \
    and e.get("estado") == "ok" and (e.get("respuestas") or 0) >= 20
if not listo and int(sys.argv[2]) < int(sys.argv[4]):
    sys.exit(1)
print(f"  Transporte:   {d.get('transporte')} ({d.get('puerto') or 'sin puerto'})")
print(f"  La placa:     firmware {e.get('firmware') or '?'}, órdenes por {t.get('tr') or '?'}, modo {t.get('modo') or '?'}")
print(f"  Ida y vuelta: mediana {e.get('p50_ms')} ms, p95 {e.get('p95_ms')} ms, pérdida {e.get('perdida_pct')} % "
      f"({e.get('respuestas')} respuestas)")
if listo:
    print(f"✓ Comunicación por {tr} estable.")
    sys.exit(0)
print(f"✗ La comunicación por {tr} no quedó bien: " + (d.get("error") or f"enlace {e.get('estado')}") +
      (". Revisa el cable USB, el ADuM3160 y que robot.conf diga ESP_TRANSPORTE=cable; luego: calibration" if tr == "cable"
       else ". Revisa que la ESP32 tenga batería, que la WiFi de ESP_RED_SSID se vea y que la Orin esté en esa red; luego: calibration"))
sys.exit(2)
PY
  [ $? -eq 2 ] && exit 1
done
exit 1
