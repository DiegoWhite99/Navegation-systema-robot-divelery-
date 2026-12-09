#!/bin/bash
# Instala el driver del chip CH340 (USB-serie de la ESP32-S3 UNO), que el kernel de la Jetson no trae.
# Compilado para el kernel 6.8.12-1021-tegra desde el código oficial de Linux v6.8.
set -e
KO="$(dirname "$(readlink -f "$0")")/ch341.ko"
[ "$(uname -r)" = "6.8.12-1021-tegra" ] || { echo "El kernel cambió ($(uname -r)): hay que recompilar el driver."; exit 1; }
sudo install -D -m 644 "$KO" "/lib/modules/$(uname -r)/updates/ch341.ko"
sudo depmod -a
sudo modprobe ch341
sleep 1
ls /dev/ttyUSB* 2>/dev/null && echo "✓ Driver CH340 instalado: la ESP32 ya tiene puerto." || echo "Driver cargado; desconecta y conecta la ESP32 si no aparece el puerto."
