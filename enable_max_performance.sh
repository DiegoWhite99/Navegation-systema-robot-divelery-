#!/bin/bash
# Pone la Jetson Orin Nano Super en modo de máximo rendimiento:
# - MAXN_SUPER (sin límite de potencia, en vez de 25W actual)
# - jetson_clocks (fija los relojes de CPU/GPU al máximo, sin escalado)
# Efecto: más consumo/calor, pero libera CPU real para slam_toolbox.
# Ejecutar con: sudo bash enable_max_performance.sh
set -e

if [ "$EUID" -ne 0 ]; then
  echo "Este script debe ejecutarse con sudo: sudo bash enable_max_performance.sh"
  exit 1
fi

echo "== Modo de energia actual =="
nvpmodel -q

echo "== Cambiando a MAXN_SUPER (ID 2) =="
nvpmodel -m 2

echo "== Aplicando jetson_clocks (fija relojes al maximo) =="
jetson_clocks

echo ""
echo "Listo. Modo actual:"
nvpmodel -q
echo ""
echo "NOTA: esto sube el consumo/calor de la Jetson. Si vas a dejarla mapeando"
echo "por periodos largos, vigila la temperatura (tegrastats)."
