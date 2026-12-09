# Sesión ROS 2 + SLAM Toolbox + LIDAR — Estado y continuación

Última actualización: 2026-08-19

## Objetivo del proyecto
Instalar ROS 2 en `~/Documents/ROS/`, configurar SLAM Toolbox, conectar un LIDAR 2D
(RPLIDAR) y lograr mapeo en vivo visualizado en RViz + guardado de mapas a disco.

## Equipo
- Jetson, Ubuntu 24.04.4 LTS (Noble), aarch64, L4T R39.
- Usuario del sistema: `robotic`.
- El asistente NO tiene la contraseña de `sudo` de este equipo — todo paso que
  requiera sudo lo debe ejecutar el usuario manualmente (hay scripts listos para eso).

## Estado actual (checklist)
- [x] ROS 2 Jazzy Jalisco instalado (`/opt/ros/jazzy`, 294 paquetes ros-jazzy-*).
- [x] `~/.bashrc` corregido para hacer `source` de ROS 2 y del workspace automáticamente.
- [x] `slam_toolbox` instalado (`ros-jazzy-slam-toolbox` 2.8.5).
- [x] Paquete propio `slam_toolbox_bringup` creado y compilando sin errores en
      `~/Documents/ROS/ros2_ws/src/slam_toolbox_bringup/`.
- [x] Bug de lifecycle en `online_async_launch.py` corregido (el nodo se quedaba en
      `unconfigured`; ahora usa `LifecycleNode` + auto configure/activate). Verificado:
      queda `active`, publica `/map`, `/map_metadata`, `/pose`, se suscribe a `/scan`, `/tf`.
- [x] Grupo `dialout` aplicado — confirmado con `groups` (2026-08-19), LIDAR en
      `/dev/ttyUSB0` accesible sin sudo.
- [x] **DESCUBIERTO (2026-08-19): el hardware NO es un RPLIDAR.** Es un
      **YDLIDAR X2 / X2L**. `rplidar_ros` daba siempre
      `RESULT_OPERATION_TIMEOUT` (probado 115200 y 256000) porque el protocolo
      de RPLIDAR (`0xA5 0x5A`) nunca coincide con lo que responde el sensor.
      Se diagnosticó leyendo bytes crudos del puerto serie con pyserial: a
      115200 baud el dispositivo transmite streaming continuo con header
      `0xAA 0x55` y paquetes de tamaño estable ~48-50 bytes — estructura
      exacta del protocolo YDLIDAR. Usuario confirmó "YDLIDAR X2/X2L" leyendo
      la etiqueta física del sensor.
- [x] `rplidar_ros` y su nodo quedan **obsoletos para este hardware** (el
      paquete apt `ros-jazzy-rplidar-ros` puede quedarse instalado sin usarse,
      no hace daño, simplemente ya no se referencia en el launch).
- [x] Clonado `ydlidar_ros2_driver` (repo oficial EAIBOT) en
      `~/Documents/ROS/ros2_ws/src/ydlidar_ros2_driver/`. Confirmado por código:
      el nodo real es un `rclcpp::Node` normal (NO lifecycle, a pesar de que el
      launch de ejemplo del repo usa `LifecycleNode` con API vieja de ROS2
      incompatible con Jazzy — por eso se integró manualmente en
      `bringup_launch.py` en vez de incluir su launch file de ejemplo).
- [x] `bringup_launch.py` actualizado: reemplazado el nodo `rplidar_composition`
      por `ydlidar_ros2_driver_node`, con parámetros basados en
      `ydlidar_ros2_driver/params/X2.yaml` (baudrate 115200, isSingleChannel
      true, support_motor_dtr true, range_max 12.0, etc.). `package.xml` de
      `slam_toolbox_bringup` actualizado (exec_depend `ydlidar_ros2_driver` en
      vez de `rplidar_ros`).
- [x] Creado `install_ydlidar_sdk.sh` (clona y compila YDLidar-SDK, requiere
      sudo para `make install` porque `ydlidar_ros2_driver` usa
      `find_package(ydlidar_sdk REQUIRED)` en su CMakeLists).
- [x] `install_ydlidar_sdk.sh` corregido (bug de permisos: `mkdir` de `build/`
      corría como root pero luego `cmake`/`make` como el usuario) y ejecutado
      con éxito por el usuario. YDLidar-SDK instalada en `/usr/local`
      (`find_package(ydlidar_sdk)` ya resuelve bien).
- [x] Bug de compatibilidad: la rama `master` de `ydlidar_ros2_driver` usa
      `declare_parameter("nombre")` de 1 argumento, **API vieja de rclcpp
      eliminada en Jazzy**. Se cambió a la rama `humble` del mismo repo
      (`git checkout -b humble origin/humble`), que usa
      `declare_parameter("nombre", valor_default)` — compatible con Jazzy y
      además trae su `launch/ydlidar_launch.py` ya actualizado a la sintaxis
      moderna de `launch_ros` (`executable=`, `name=`, `namespace=`).
- [x] `colcon build --packages-select ydlidar_ros2_driver slam_toolbox_bringup`
      compila sin errores (solo warnings inofensivos de parametros no usados).
- [x] **Probado de punta a punta (2026-08-19) con el driver correcto:**
      `ros2 launch slam_toolbox_bringup bringup_launch.py` levanta todo el
      pipeline y `/scan` publica datos reales del YDLIDAR X2/X2L a ~11.7 Hz,
      con rangos de distancia coherentes (ej. 0.78m-0.83m). LIDAR
      **funcionando end-to-end**.
- [x] **DIAGNOSTICADO Y CORREGIDO (2026-08-19): el mapa se congelaba después de
      un tramo inicial.** Causa: `minimum_travel_distance: 0.5` y
      `minimum_travel_heading: 0.5` en `mapper_params_online_async.yaml`
      exigen que la odometría reporte ese desplazamiento antes de aceptar un
      escaneo nuevo — pero `odom->base_footprint` es un TF **fijo en cero**
      (placeholder), así que desde el punto de vista de slam_toolbox el
      "robot" nunca se mueve, sin importar cuánto se mueva el LIDAR a mano.
      Resultado: agrega el primer escaneo y nunca más cumple el umbral.
      **Fix aplicado:** `minimum_travel_distance: 0.0`,
      `minimum_travel_heading: 0.0` (procesa cada escaneo, depende 100% del
      scan matching, no de odometría) + `correlation_search_space_dimension`
      subido de 0.5 a 1.0 (más margen de búsqueda ya que no hay predicción de
      odometría) + `max_laser_range` corregido de 20.0 a 12.0 (rango real del
      X2/X2L, antes generaba warning). Recompilado con
      `colcon build --packages-select slam_toolbox_bringup`.
      **IMPORTANTE:** si más adelante se agrega odometría real de ruedas,
      revertir `minimum_travel_distance`/`minimum_travel_heading` a ~0.3-0.5
      (con odom real, sí tiene sentido usar esos umbrales para no sobrecargar
      el solver).
- [ ] Pendiente confirmar visualmente en RViz2 que el mapa ahora se construye
      de forma continua moviendo el LIDAR a mano (con los parámetros nuevos,
      sin haber sido confirmado aún por el usuario).
- [x] **Diagnosticado rendimiento lento (2026-08-19).** `async_slam_toolbox_node`
      estaba usando 44% de CPU. Dos causas confirmadas con datos reales:
      1) el fix anterior (umbrales de viaje en 0 + `correlation_search_space_dimension`
      subido a 1.0) hace que el scan matcher busque por fuerza bruta en una
      grilla de 10000 celdas (`(dimension/resolution)^2`) en cada escaneo, sin
      ayuda de odometría real. 2) La Jetson (Orin Nano Super) está en modo de
      energia `25W` (no `MAXN_SUPER`) y sin `jetson_clocks` aplicado — CPU a
      1344MHz de un maximo de 1728MHz.
      **`slam_toolbox` NO tiene ningun camino de codigo con CUDA/GPU** (es
      Ceres Solver + scan matcher tipo Karto, 100% CPU) — no hay forma de
      "activar" GPU ahi, se necesitaria una implementacion distinta.
      **Fix aplicado:** `correlation_search_space_dimension` bajado de 1.0 a
      0.8 y `correlation_search_space_resolution` de 0.01 a 0.02 (grilla de
      1600 celdas, ~6x mas barato, manteniendo +-0.4m de margen de busqueda);
      `minimum_time_interval` subido de 0.5 a 0.75. Resultado: CPU de
      `slam_toolbox` bajo de 44.3% a 8.8%. Creado tambien
      `enable_max_performance.sh` (sudo, pendiente de ejecutar por el
      usuario) que pone `nvpmodel -m 2` (MAXN_SUPER) + `jetson_clocks` para
      ganancia extra sin tocar codigo.
- [ ] Pendiente confirmar con el usuario si con estos parametros nuevos ya no
      se siente lento y el mapa sigue construyendose sin congelarse.
- [ ] Nota menor sin resolver: warning de QoS incompatible en `/scan`
      ("New subscription discovered... requesting incompatible QoS") — no
      pareció ser la causa del problema del mapa (que sí era por los umbrales
      de viaje), pero si la vista LaserScan en RViz se ve vacía/no actualiza,
      revisar esto (probablemente el display de RViz pide QoS Reliable y el
      publisher usa Best Effort/SensorData).
- [ ] Pendiente probar `guardar_mapa.sh` y confirmar que genera `.pgm`/`.yaml` válidos.
- [ ] Si esto se monta en un robot móvil real: reemplazar el placeholder de
      `tf_odom_to_base_placeholder` (transformada `odom->base_footprint` fija) por
      la odometría real del robot (encoders de las ruedas).

## Próximo paso inmediato al retomar
1. Confirmar con el usuario si ya corrió
   `sudo bash ~/Documents/ROS/install_ydlidar_sdk.sh`.
2. Verificar que YDLidar-SDK quedó instalado:
   ```
   ldconfig -p | grep ydlidar
   ```
3. Compilar el driver y el bringup:
   ```
   cd ~/Documents/ROS/ros2_ws && colcon build --packages-select ydlidar_ros2_driver slam_toolbox_bringup
   source install/setup.bash
   ```
4. Ejecutar (usando `setsid`/matando bien el árbol de procesos al terminar,
   `timeout` en background con `&` deja procesos huérfanos reteniendo
   `/dev/ttyUSB0` — ya pasó una vez en esta sesión):
   ```
   ros2 launch slam_toolbox_bringup bringup_launch.py
   ```
5. Verificar `/scan` con datos reales:
   ```
   ros2 topic hz /scan
   ros2 topic echo /scan --once
   ```
6. Abrir RViz2 con la vista lista:
   ```
   rviz2 -d ~/Documents/ROS/ros2_ws/install/slam_toolbox_bringup/share/slam_toolbox_bringup/rviz/slam_view.rviz
   ```
7. Mover el LIDAR despacio a mano y confirmar que el mapa se construye en RViz.
8. Probar guardar el mapa:
   ```
   bash ~/Documents/ROS/guardar_mapa.sh
   ```

## Archivos y estructura creados
```
~/Documents/ROS/
├── INSTALACION_ROS2.txt          # Manual completo paso a paso (fuente de verdad,
│                                  #   incluye TODOS los pasos, bugs encontrados y
│                                  #   correcciones aplicadas, con fechas)
├── SESION_ROS_SLAM.md            # Este archivo (checkpoint de la sesión)
├── install_ros2.sh               # Instala ROS 2 Jazzy (ya ejecutado)
├── install_slam_toolbox.sh       # Instala slam_toolbox (ya ejecutado)
├── install_rplidar.sh            # OBSOLETO: instalaba rplidar_ros, hardware
│                                  #   real resultó ser YDLIDAR, no RPLIDAR.
│                                  #   Se deja el paquete apt instalado (no molesta).
├── install_ydlidar_sdk.sh         # Compila e instala YDLidar-SDK (sudo, pendiente
│                                  #   de ejecutar por el usuario)
├── guardar_mapa.sh                # Guarda mapa actual con fecha/hora en mapas/
├── mapas/                         # Carpeta destino de los mapas guardados (vacía aún)
├── YDLidar-SDK/                   # Clonado por install_ydlidar_sdk.sh (build de la SDK)
└── ros2_ws/
    ├── src/
    │   ├── ydlidar_ros2_driver/       # Clonado de github.com/YDLIDAR/ydlidar_ros2_driver
    │   │                              #   (driver real del LIDAR conectado)
    │   └── slam_toolbox_bringup/
    │       ├── package.xml
    │       ├── CMakeLists.txt
    │       ├── config/
    │       │   └── mapper_params_online_async.yaml   # Parametros SLAM (base_frame,
    │       │                                          #   scan_topic, mode, etc. —
    │       │                                          #   AJUSTAR si el robot cambia)
    │       ├── launch/
    │       │   ├── online_async_launch.py   # Solo slam_toolbox (LifecycleNode, ya corregido)
    │       │   └── bringup_launch.py        # TODO junto: LIDAR (ydlidar_ros2_driver_node) + TFs + slam_toolbox
    │       └── rviz/
    │           └── slam_view.rviz           # Vista RViz2 (Map, LaserScan, TF)
    └── install/                       # Generado por colcon build (ya compilado)
```

## Decisiones tomadas y por qué (para no repetirlas/cuestionarlas sin razón)
- **ROS 2 Jazzy, no ROS 1**: Ubuntu 24.04 no tiene soporte oficial para ROS 1 Noetic.
- **`mode: mapping`** en el yaml de slam_toolbox (no `localization`) porque el objetivo
  actual es construir el mapa, no ubicarse en uno ya hecho.
- **TF `odom->base_footprint` fija (placeholder)**: no hay driver de odometría de
  ruedas todavía. Es temporal, solo para poder probar el mapeo moviendo el LIDAR a mano.
- **Baudrate 115200 por defecto**: es el valor de RPLIDAR A1 (el modelo más común);
  cambiar a 256000 si el hardware real resulta ser A2/A3/S1.
- **Paquete propio `slam_toolbox_bringup`** en vez de usar los launch/config de
  ejemplo que trae `slam_toolbox` directamente: para poder ajustar parámetros al
  robot real sin tocar archivos del sistema instalados por apt.

## Comandos de diagnóstico útiles si algo falla al retomar
```
groups                                  # confirmar grupo dialout
ls -la /dev/ttyUSB0                     # confirmar que el LIDAR sigue conectado
dpkg -l | grep -E "rplidar|slam-toolbox|nav2-map-server"
ros2 pkg list | grep -E "rplidar|slam_toolbox"
cd ~/Documents/ROS/ros2_ws && colcon build --packages-select slam_toolbox_bringup
ros2 lifecycle get /slam_toolbox         # debe decir "active" una vez lanzado
```
