# Código de terceros (no va en este repositorio)

Se clonan aparte en `ros2_ws/src/` (y el SDK en la raíz):

| Carpeta | Origen | Commit |
|---|---|---|
| `ros2_ws/src/ros2_astra_camera` | https://github.com/orbbec/ros2_astra_camera | f7e71d9 |
| `ros2_ws/src/ydlidar_ros2_driver` | https://github.com/YDLIDAR/ydlidar_ros2_driver | 4ef70d3 |
| `YDLidar-SDK` | https://github.com/YDLIDAR/YDLidar-SDK | 01cdda4 |

La cámara Astra Pro necesita el parche para Jazzy:

```bash
cd ros2_ws/src && git clone https://github.com/orbbec/ros2_astra_camera && cd ros2_astra_camera
git checkout f7e71d9
git apply ../../parches/ros2_astra_camera_jazzy.patch
```

Tampoco van los modelos (`vision/modelos/`: YOLO11n, voz Piper, Cosmos Reason 2 GGUF), el venv (`vision/.venv`), los mapas (`mapas/`) ni `esp32/robot_motores/red_config.h` (lo genera `cargar_esp32.sh` con las claves).
