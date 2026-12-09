#!/bin/bash
# Instala arduino-cli y el soporte para ESP32 (UNA sola vez, necesita internet ~600 MB).
set -e
mkdir -p "$HOME/.local/bin"
if ! command -v arduino-cli >/dev/null; then
  echo "Descargando arduino-cli…"
  tmp=$(mktemp -d)
  curl -fsSL -o "$tmp/acli.tgz" https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_ARM64.tar.gz
  tar xzf "$tmp/acli.tgz" -C "$tmp" arduino-cli && mv "$tmp/arduino-cli" "$HOME/.local/bin/" && rm -rf "$tmp"
fi
arduino-cli version
arduino-cli config init --overwrite >/dev/null
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
echo "Instalando el soporte ESP32 (tarda varios minutos)…"
arduino-cli core update-index
arduino-cli core install esp32:esp32
echo "Listo. Ahora: ~/Documents/ROS/esp32/cargar_esp32.sh"
