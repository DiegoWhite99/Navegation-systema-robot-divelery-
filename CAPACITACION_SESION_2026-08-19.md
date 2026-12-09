# Capacitación — Sesión ROS 2 + SLAM Toolbox + LIDAR (2026-08-19)

Documento de referencia de lo trabajado hoy sobre la Jetson Orin Nano Super
(`~/Documents/ROS/`). Complementa a `SESION_ROS_SLAM.md` (que es el checkpoint
vivo de continuidad) — este archivo es la version explicada, pensada para
capacitar a alguien que no estuvo presente.

## 1. Objetivo de la sesion

Retomar el proyecto de mapeo con SLAM Toolbox + LIDAR 2D en ROS 2 Jazzy,
resolver bloqueantes de hardware/software, y dejar el pipeline completo
funcionando de punta a punta: LIDAR -> SLAM -> mapa visible en RViz2 -> mapa
guardado en disco.

## 2. Arquitectura del pipeline

```
YDLIDAR X2/X2L (USB /dev/ttyUSB0, CP2102)
        |
        v
ydlidar_ros2_driver_node  --publica-->  /scan (LaserScan)
        |                                 |
        v                                 v
  /point_cloud (PointCloud)          slam_toolbox (async)
                                          |  |
                        TF: map->odom  <--+  +--> /map (OccupancyGrid)
                        (calculado)              /map_metadata
                                                       |
        TF fijos (placeholder):                       v
        odom -> base_footprint (0,0,0)           RViz2 (visualizacion)
        base_footprint -> laser (0,0,0.1)         nav2_map_server (guardar .pgm/.yaml)
```

Paquete propio: `slam_toolbox_bringup` (en `ros2_ws/src/`) — contiene el
launch que arma todo (`bringup_launch.py`), los parametros de SLAM
(`mapper_params_online_async.yaml`) y la vista de RViz (`slam_view.rviz`).

## 3. Cronologia de lo que se encontro y se corrigio hoy

### 3.1 El LIDAR no respondia (RESULT_OPERATION_TIMEOUT)

El bloqueante de la sesion anterior (usuario `robotic` sin grupo `dialout`) ya
estaba resuelto. Pero al lanzar el bringup, el driver `rplidar_ros` fallaba
siempre con timeout, probando tanto 115200 como 256000 baudios (los dos
baudrates estandar de RPLIDAR).

**Diagnostico:** se abrio el puerto serie directamente con `pyserial` y se
envio el comando `GET_INFO` del protocolo RPLIDAR (`0xA5 0x50`). El
dispositivo respondio con datos, pero el encabezado era `0xAA 0x55`, no
`0xA5 0x5A` como espera RPLIDAR — ademas los datos ya venian en streaming
continuo con paquetes de tamano estable (~48-50 bytes), la firma exacta del
protocolo YDLIDAR.

**Conclusion:** el hardware fisico **no es un RPLIDAR** (aunque trae el mismo
chip USB-serie CP2102, por eso el enganio inicial). El usuario confirmo por
la etiqueta fisica: **YDLIDAR X2 / X2L**.

**Leccion:** el chip USB-serie no identifica la marca/protocolo real del
sensor. Ante dudas, analizar los bytes crudos del puerto o verificar la
etiqueta fisica antes de asumir el driver por el chip.

### 3.2 Migracion de driver: rplidar_ros -> ydlidar_ros2_driver

- Se clono `github.com/YDLIDAR/ydlidar_ros2_driver` en el workspace.
- Se creo `install_ydlidar_sdk.sh` para compilar e instalar `YDLidar-SDK`
  (dependencia nativa via `find_package(ydlidar_sdk REQUIRED)`).
- **Bug de permisos:** el script creaba `build/` como `root` (por correr bajo
  `sudo`) pero luego compilaba como el usuario normal dentro de esa carpeta
  sin permiso de escritura. Se corrigio creando el directorio con
  `sudo -u "$SUDO_USER" mkdir -p ...` y agregando un `chown -R` de limpieza.
- **Bug de API:** la rama `master` del driver usa
  `node->declare_parameter("nombre")` (un solo argumento), API de rclcpp
  **eliminada en ROS 2 Jazzy**. Se cambio a la rama `humble` del mismo repo,
  que usa `declare_parameter("nombre", valor_default)` — compatible con
  Jazzy y con el launch actualizado a la sintaxis moderna de `launch_ros`.
- `bringup_launch.py` se actualizo para lanzar `ydlidar_ros2_driver_node` con
  los parametros del `X2.yaml` de referencia (baudrate 115200,
  `isSingleChannel: true`, `support_motor_dtr: true`, `range_max: 12.0`, etc).

Resultado: `/scan` publicando datos reales y coherentes.

### 3.3 El mapa se congelaba despues de un tramo inicial

**Causa:** `mapper_params_online_async.yaml` traia
`minimum_travel_distance: 0.5` y `minimum_travel_heading: 0.5` — umbrales que
miden el desplazamiento **segun la odometria** antes de aceptar un escaneo
nuevo. Como `odom -> base_footprint` es un TF **fijo en cero** (placeholder,
no hay robot real con encoders todavia), slam_toolbox nunca "ve" que el
robot se movio, sin importar cuanto se mueva el LIDAR a mano. Agrega el
primer escaneo y despues nunca vuelve a cumplir el umbral.

**Fix:** ambos umbrales a `0.0` (procesa cada escaneo, depende 100% del scan
matching en vez de la odometria) + `correlation_search_space_dimension`
subido de 0.5 a 1.0 para dar mas margen de busqueda sin la ayuda de una
prediccion de movimiento.

**Nota para el futuro:** si se agrega odometria real de ruedas, estos
umbrales deben volver a subirse (~0.3-0.5) — con odometria real si tiene
sentido no reprocesar cada escaneo.

### 3.4 Rendimiento lento tras el fix anterior

El fix de 3.3 tuvo un costo oculto: ampliar la ventana de busqueda a
`(dimension/resolution)^2` = 10,000 celdas evaluadas por escaneo (sin
prediccion de odometria que acote la busqueda) disparo el uso de CPU de
`slam_toolbox` a **44.3%**.

Se investigaron dos causas reales (con datos, no suposicion):
1. La configuracion de busqueda del scan matcher (arriba).
2. La Jetson Orin Nano Super estaba en modo de energia `25W` (no
   `MAXN_SUPER`) y sin `jetson_clocks` aplicado — CPU a 1344MHz de un
   maximo de 1728MHz.

**Pregunta del usuario: ¿se puede acelerar con CUDA?** No — `slam_toolbox`
no tiene ningun camino de codigo GPU/CUDA. Es Ceres Solver (optimizacion de
grafo de poses) + un scan matcher tipo Karto (busqueda por grilla), ambos
100% CPU. No existe un flag para "activar" GPU ahi.

**Fix aplicado:**
- `correlation_search_space_dimension`: 1.0 -> 0.8
- `correlation_search_space_resolution`: 0.01 -> 0.02 (grilla de 1600
  celdas, ~6x mas barata, manteniendo +-0.4m de margen)
- `minimum_time_interval`: 0.5 -> 0.75 (menos matches por segundo)
- Creado `enable_max_performance.sh` (sudo, pendiente de correr por el
  usuario): `nvpmodel -m 2` (MAXN_SUPER) + `jetson_clocks`.

**Resultado medido:** CPU de `slam_toolbox` bajo de 44.3% a ~15% (ver
seccion de indicadores).

### 3.5 Errores en RViz2 al agregar displays

- **"New subscription discovered... incompatible QoS"**: el driver publica
  `/scan` y `/point_cloud` con `SensorDataQoS()` (= `Best Effort`), pero
  RViz2 por defecto se suscribe pidiendo `Reliable`. DDS considera esas
  politicas incompatibles y no conecta. **Fix:** en el display de RViz,
  Topic -> Reliability Policy -> `Best Effort`.
- **"Error subscribing: Empty topic name"**: mas simple — el campo Topic del
  display quedo vacio (no se selecciono ningun topico). Fix: seleccionar
  `/point_cloud` (o el topico que corresponda) del desplegable.

### 3.6 Guardado de mapa

`ros2 run nav2_map_server map_saver_cli` funciono sin problemas (via el
script `guardar_mapa.sh`), generando `.pgm` + `.yaml` validos. El mapa
resultante muestra una estructura central razonable rodeada de artefactos
radiales (ruido) — esperado por la falta de odometria real: sin prediccion
de movimiento, cada escaneo se ubica solo por scan matching, y movimientos
rapidos/bruscos del sensor generan desalineaciones puntuales que quedan
grabadas como esas lineas. La solucion de fondo es agregar odometria real de
ruedas cuando esto se monte en un robot movil.

## 4. Indicadores y metricas medidas

### LIDAR (YDLIDAR X2/X2L)
| Metrica | Valor |
|---|---|
| Frecuencia de escaneo | 11.7 Hz (std dev 0.0006s — muy estable) |
| Ancho de banda | ~26.7 KB/s (mensajes de 2.22 KB) |
| Puntos por escaneo | 270 (fixed_size configurado) |
| Puntos validos (dentro de rango) | 155.4 promedio = **57.5%** |
| Distancia promedio detectada | 1.29 m |
| Rango util configurado | 0.1 m - 12.0 m |

### CPU / recursos (Jetson Orin Nano Super)
| Proceso | CPU antes del fix | CPU despues del fix |
|---|---|---|
| `async_slam_toolbox_node` | 44.3% | ~15% |
| `ydlidar_ros2_driver_node` | 2.3% | 2.3% |
| `rviz2` | 23-42%* | 17.6% |

\* rviz2 varia bastante segun si esta renderizando cambios activos en el mapa.

| Sistema | Valor |
|---|---|
| Modo de energia | `25W` (no `MAXN_SUPER` — pendiente de aplicar) |
| CPU actual / maximo | ~1300 MHz / 1728 MHz |
| Temperatura | 48.8°C |

### Mapa generado
| Metrica | Valor |
|---|---|
| Resolucion | 0.05 m/pixel |
| Tamano | 439 x 408 px (~21.9m x 20.4m de area) |
| Formato | `.pgm` (Netpbm greymap) + `.yaml` (metadata) |
| Correccion map->odom observada | -0.12m, -0.14m, -57.4° (scan matching corrigiendo la falta de odometria real) |

## 5. Guia rapida de troubleshooting (para consulta futura)

| Sintoma | Causa probable | Fix |
|---|---|---|
| `RESULT_OPERATION_TIMEOUT` en driver RPLIDAR | El hardware no es RPLIDAR (protocolo distinto) | Verificar bytes crudos del puerto serie o etiqueta fisica; puede ser YDLIDAR u otra marca |
| `colcon build` falla en `find_package(ydlidar_sdk REQUIRED)` | YDLidar-SDK no instalada en el sistema | Correr `install_ydlidar_sdk.sh` con sudo |
| Error de compilacion `declare_parameter` con 1 argumento | Rama del repo incompatible con la version de ROS 2 | Buscar rama especifica (`humble`, etc.) con `git ls-remote --heads` |
| El mapa se construye un poco y se congela | Umbrales `minimum_travel_distance/heading` basados en odometria fija | Bajarlos a 0 si no hay odometria real |
| SLAM muy lento / alto uso de CPU | Ventana de busqueda del scan matcher muy grande, o Jetson en modo de energia bajo | Reducir `correlation_search_space_dimension/resolution`; aplicar `nvpmodel -m <maximo>` + `jetson_clocks` |
| Display de RViz no muestra datos, sin error visible aparente | QoS incompatible (Reliable vs Best Effort) | Cambiar Reliability Policy del display a `Best Effort` |
| "Error subscribing: Empty topic name" en RViz | Campo Topic del display vacio | Seleccionar el topico del desplegable |
| Procesos de ROS que no sueltan `/dev/ttyUSB0` tras matar el launch | `timeout`/`&` no matan el arbol completo de procesos hijos | Matar cada PID individualmente (`ps aux \| grep`, luego `kill -9`) |

## 6. Pendientes para la proxima sesion

- Confirmar visualmente en RViz que el mapa ya no se congela con los
  parametros nuevos (ultima prueba mostro que si funciona, pero conviene
  una prueba mas larga y deliberada).
- Correr `enable_max_performance.sh` si se quiere exprimir mas rendimiento.
- Cuando haya un robot movil real: reemplazar el TF placeholder
  `odom -> base_footprint` por odometria real de encoders, y volver a subir
  `minimum_travel_distance/heading` a ~0.3-0.5.
- Revisar si vale la pena resolver el warning de QoS de forma permanente
  (cambiando el QoS override por defecto en `slam_view.rviz` en vez de
  hacerlo manualmente cada vez que se abre RViz).
