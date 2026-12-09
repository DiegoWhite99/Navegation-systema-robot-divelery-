#!/bin/bash
# Deja la Jetson Orin Nano en el modo de 15W (ID 0), el presupuesto de energía del
# Robot Delivery. Reemplaza a enable_max_performance.sh (MAXN_SUPER), que ya no se usa.
# Ejecutar con: sudo bash modo_15w.sh
set -e
if [ "$EUID" -ne 0 ]; then
  echo "Este script debe ejecutarse con sudo: sudo bash modo_15w.sh"
  exit 1
fi
nvpmodel -m 0
nvpmodel -q
