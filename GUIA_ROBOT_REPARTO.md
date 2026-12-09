# Robot de reparto — Guía del sistema

**Equipo:** NVIDIA Jetson Orin Nano Super (8 GB) · cámara 3D Orbbec Astra Pro · LIDAR YDLIDAR
**Fecha:** 26 de noviembre de 2026
**Acceso remoto:** `ssh robotic` (usuario `robotic`, IP `192.168.1.213`, Wi-Fi *Robotica*)

---

## 1. ¿Qué hace el sistema?

1. **Mapea en 3D** una zona de la oficina mientras alguien camina con la cámara (RTAB-Map).
2. **Reconoce objetos** (sillas, monitores, portátiles, personas…) y los **ubica en el mapa 3D** (YOLO + cámara de profundidad).
3. **Ve y responde preguntas** sobre lo que tiene enfrente: qué hay, a qué distancia y si el paso está libre (Cosmos Reason 2).
4. **Habla en español** por un bafle Bluetooth y **guía por voz** a quien mapea ("vas muy rápido", "me perdí"…).
5. **Organiza los mapas**: *Pruebas*, con una calibración de calidad, y *Proyecto*, donde las zonas aprobadas se unen en la "casa".
6. Conserva el **mapeo 2D** con LIDAR + slam_toolbox que ya existía.

> **Meta final:** robot de reparto (delivery) que navegue solo por la oficina y esquive obstáculos. La base móvil y los motores todavía no están montados.

---

## 2. Arquitectura

```
                       ┌────────────────────── PANEL DEL ROBOT (Tkinter) ──────────────────────┐
                       │  MAPEAR · ASISTENTE · MAPAS (Pruebas/Proyecto) · AVANZADO              │
                       └──────┬──────────────┬───────────────┬──────────────┬──────────────────┘
                              │              │               │              │
 Orbbec Astra Pro ──► astra_camera ──► rgbd_sync ──► rgbd_odometry ──► rtabmap ──► mapa .db / nube .ply
   (USB 3)            (ROS 2 driver)   (color+prof.)   (odometría visual)  (SLAM 3D)
                              │
                              └──► detector_objetos.py (YOLO11n, ONNX Runtime)
                                     ├─ objetos + distancia + posición en el mapa
                                     ├─ /dev/shm/panel_slam/vista.ppm  (cámara en vivo en el panel)
                                     └─ ~/.cache/panel_slam/clip/       (imágenes para Cosmos)
                                                    │
                                                    ▼
                                   cosmos-vision (llama-server, GPU) ──► respuesta en texto
                                                    │
                                                    ▼
                                    voz_robot.py (Piper TTS) ──► bafle Bluetooth (A2DP)
```

---

## 3. Tecnologías y librerías

### 3.1 Base del sistema

| Tecnología | Versión | Para qué |
|---|---|---|
| NVIDIA JetPack / L4T | 7.2 · R39.2 | Sistema de la Jetson (kernel tegra, CUDA, TensorRT disponibles) |
| Ubuntu | 24.04 LTS | Sistema operativo |
| Python | 3.12 | Panel, detector, voz |
| `nvpmodel` + `jetson_clocks` | — | Modo de energía **MAXN_SUPER** y relojes al máximo |
| systemd | — | Servicios `cosmos-vision`, `ollama`, `bluetooth` |
| PipeWire / WirePlumber | 1.0.5 / 0.4.17 | Audio |
| BlueZ | — | Bluetooth (con A2DP reactivado) |

### 3.2 ROS 2 y mapeo

| Paquete | Versión | Para qué |
|---|---|---|
| **ROS 2 Jazzy** | — | Middleware del robot |
| **ros2_astra_camera** (Orbbec) | commit `f7e71d9` + parches para Jazzy | Driver de la Astra Pro (profundidad por OpenNI2 + color UVC) |
| libuvc | 0.0.7 | Cámara de color UVC |
| OpenNI2 + `liborbbec.so` | incluido en el driver | Sensor de profundidad |
| **RTAB-Map** (`rtabmap_ros`) | 0.23.x | SLAM 3D con odometría visual, cierres de ciclo, unión multisesión |
| `rtabmap-export` / `rtabmap-reprocess` / `rtabmap-info` | 0.23.x | Exportar nubes, unir zonas, medir calidad |
| `rtabmap-databaseViewer` | 0.23.x | Inspeccionar un mapa (grafo, fotos clave) |
| RViz2 | Jazzy | Vistas 3D (cámara, mapa con objetos) |
| slam_toolbox + ydlidar_ros2_driver | — | Mapeo 2D con LIDAR (sección AVANZADO) |
| nav2_map_server | Jazzy | Guardar mapas 2D |

> El driver oficial que trae apt (`ros-jazzy-orbbec-camera`, SDK v2) **no funciona** con la Astra Pro; por eso se usa `ros2_astra_camera`.

### 3.3 Inteligencia artificial

| Modelo / librería | Detalle | Dónde corre | Licencia |
|---|---|---|---|
| **YOLO11n** (Ultralytics) | 80 clases COCO, exportado a ONNX (640 px, opset 12) | CPU, ~3 imágenes/s | AGPL-3.0 ⚠️ |
| **ONNX Runtime** | 1.32.0 | CPU | MIT |
| OpenCV | 4.6.0 | Imágenes, NMS, dibujo | Apache 2.0 |
| NumPy | 1.26.4 | Cálculos | BSD |
| **Cosmos Reason 2 2B** (NVIDIA) | GGUF Q4_K_M (1.28 GB) + módulo de visión mmproj F16 (0.82 GB) | **GPU**, ~5 s por pregunta | Licencia abierta de NVIDIA |
| **llama-server** (llama.cpp de Ollama) | con `--mmproj-offload` | GPU (CUDA 13) | MIT |
| Ollama | 0.32.12 | Lo usa el chatbot CUNi | MIT |

> ⚠️ **YOLO11 es AGPL-3.0**: para un producto comercial hay que comprar la licencia de Ultralytics o cambiar a un detector con licencia libre (por ejemplo RT-DETR).
> **Nemotron 3 Nano 4B** se eliminó: solo entiende texto, no imágenes.

### 3.4 Voz

| Librería | Detalle | Licencia |
|---|---|---|
| **Piper TTS** | 1.8.0, voz `es_MX-ald-medium` (63 MB), CPU, ~10× más rápido que tiempo real | GPL-3.0 |
| `paplay` (PulseAudio/PipeWire) | Reproducción por el bafle | — |

### 3.5 Interfaz y visualización

| Herramienta | Para qué |
|---|---|
| **Tkinter** (Python) | Panel del robot |
| PCL `pcl_viewer` + `pcl_ply2pcd` (pcl-tools 1.14) | Ver mapas 3D guardados (la nube se convierte de `.ply` a `.pcd`) |
| RViz2 | Vista en vivo del mapa con etiquetas de objetos |

---

## 4. Instructivo de uso

### 4.1 Encender

1. Prende la Jetson y espera el escritorio. El servicio **cosmos-vision** arranca solo y se precalienta (~1 min).
2. Conecta la **cámara Astra Pro** a un puerto **USB 3** (azul) y prende el **bafle Bluetooth** "BRV-MINI".
3. Abre el ícono **"Panel del robot"** del escritorio.
4. Si acabas de reiniciar, ve a **AVANZADO → ⚡ MÁXIMO RENDIMIENTO**. El modo MAXN se mantiene después de reiniciar, pero `jetson_clocks` no.

Arriba del panel siempre ves la **RAM**, el **modo de energía** y si **Cosmos** está listo.

### 4.2 Mapear una zona (página MAPEAR)

1. Escribe el **nombre de la zona** (ej. *Oficina 1*).
2. Presiona **▶ EMPEZAR A MAPEAR**. Se prenden la cámara, el detector, RTAB-Map y la vista 3D.
3. Camina **despacio**, apuntando a paredes y muebles. Escucha la **GUÍA por voz**:
   - 🔴 "Perdí la ubicación": detente y vuelve despacio a donde ya pasaste.
   - 🟠 "Vas un poco rápido…": baja el ritmo o apunta a algo con más detalle.
   - 🟢 "Vamos bien…": sigue así.
4. Usa **📍 MARCAR LUGAR AQUÍ** para guardar destinos de entrega (*Recepción*, *Oficina 3*…).
5. **Vuelve al punto de partida** para cerrar el ciclo.
6. Presiona **■ TERMINAR Y GUARDAR**. El robot dice la calidad y qué faltó; el mapa queda en **MAPAS › PRUEBAS**.

Las 4 tarjetas muestran: cámara, **odometría** (verde/ámbar/rojo), nodos del mapa y objetos ubicados.

### 4.3 Preguntarle al robot (página ASISTENTE)

1. Presiona **👁 ENCENDER OJOS**. Aparece la cámara en vivo con los recuadros de YOLO y la lista **"Lo que ve ahora"**.
2. Escribe una pregunta o usa los botones: **¿Qué ves? · ¿Paso libre? · ¿Qué cambió? · ¿Qué hay en el mapa?**
3. Cosmos responde en ~5 s y lo dice en voz alta. Para silenciarlo, desmarca **🔊 VOZ**.

### 4.4 Revisar y aprobar mapas (página MAPAS)

**🧪 PRUEBAS.** Selecciona un mapa y mira su **CALIBRACIÓN**:

| Chequeo automático | Se aprueba si… |
|---|---|
| Recorrido | ≥ 2 m |
| Detalle | ≥ 30 nodos |
| Cierre de ciclo | ≥ 1 (volvió a un lugar ya visto) |
| Error del cierre | ≤ 30 cm |
| Nube 3D | ≥ 100 mil puntos |

El semáforo queda en 🟢 si pasa todo, 🟠 si falta algo y 🔴 si el recorrido o el detalle no alcanzan. Además marca las **4 revisiones humanas**: paredes rectas, zona completa, objetos revisados y lugares marcados.

Botones:
- **👁 VER EN 3D**: ratón para girar, rueda para zoom, `r` para centrar, `q` para cerrar.
- **🔬 INSPECCIONAR**: abre el visor técnico de RTAB-Map.
- **GUARDAR NOMBRE**, **RENOMBRAR / BORRAR** objetos falsos y lugares.
- **✅ PASAR A PROYECTO**: un mapa en 🔴 no se puede pasar.
- **🗑 BORRAR**: lo manda a la papelera; no se pierde.

**🏠 PROYECTO.**
- Ponle nombre al proyecto.
- **🔗 UNIR ZONAS EN LA CASA** junta todas las zonas aprobadas en un solo mapa (`rtabmap-reprocess`). Para que se unan, **cada zona debe incluir un pedazo de la zona vecina** (ej. el pasillo).
- **🏠 VER CASA EN 3D** muestra el resultado.

### 4.5 Mapeo 2D con LIDAR (página AVANZADO)

**▶ INICIAR LIDAR → 🖵 RVIZ 2D → 💾 GUARDAR MAPA 2D → ■ DETENER LIDAR** (el LIDAR se busca por su adaptador CP2102, no por `/dev/ttyUSB0`: ahí también puede estar el cable de la ESP32).

---

## 5. Archivos y carpetas (en la Jetson)

| Ruta | Contenido |
|---|---|
| `~/Documents/ROS/slam_control_panel.py` | **Panel del robot** (respaldos: `.bak-2026-11-26`, `.bak-v1`) |
| `~/Documents/ROS/vision/detector_objetos.py` | Detector YOLO (nodo ROS 2) |
| `~/Documents/ROS/vision/voz_robot.py` | Voz del robot (Piper) |
| `~/Documents/ROS/vision/.venv/` | Entorno Python (onnxruntime, piper-tts, numpy<2) |
| `~/Documents/ROS/vision/modelos/` | `yolo11n.onnx`, `cosmos/` (GGUF + mmproj + `calentar.py`), `voz/` |
| `~/Documents/ROS/ros2_ws/src/ros2_astra_camera/` | Driver de la cámara (parcheado; ver `git diff`) |
| `~/Documents/ROS/rviz/` | `camara_3d.rviz`, `mapa_3d.rviz` |
| `~/Documents/ROS/mapas/3d/` | Cada mapa: `.db`, `_cloud.ply/.pcd`, `_objetos.json`, `_info.json` |
| `~/Documents/ROS/mapas/3d/papelera/` | Mapas borrados |
| `~/Documents/ROS/mapas/proyecto/` | `proyecto.json`, `casa.db`, `casa_cloud.ply` |
| `~/.cache/panel_slam/` | Detecciones e imágenes para Cosmos |
| `/dev/shm/panel_slam/vista.ppm` | Imagen en vivo (en RAM) |

---

## 6. Cambios hechos al sistema (y cómo deshacerlos)

| Cambio | Archivo | Para revertir |
|---|---|---|
| Reglas USB de la cámara | `/etc/udev/rules.d/99-obsensor-libusb.rules`, `99-orbbec-todas.rules` | Borrar y `sudo udevadm control --reload-rules` |
| Servicio de visión en GPU | `/etc/systemd/system/cosmos-vision.service` | `sudo systemctl disable --now cosmos-vision` |
| Bluetooth con A2DP (NVIDIA lo trae apagado) | `/etc/systemd/system/bluetooth.service.d/zz-a2dp-robot.conf` | Borrar y `sudo systemctl daemon-reload && sudo systemctl restart bluetooth` |
| Ollama como servicio del sistema | `ollama.service` (habilitado) | `sudo systemctl disable --now ollama` |
| Arranque en modo gráfico | `graphical.target` | `sudo systemctl set-default multi-user.target` |
| Modo de energía MAXN_SUPER | `nvpmodel -m 2` | `sudo nvpmodel -m 0` (15 W) |
| Wi-Fi *Robotica* prioritaria | NetworkManager (prioridad 200; *Lab-IA-Embebida* sin conexión automática) | `nmcli con modify …` |
| Paquetes apt | `ros-jazzy-rtabmap-ros`, `ros-jazzy-orbbec-camera`, `libuvc-dev`, `pcl-tools`, `python3.12-venv`… | `sudo apt remove …` |

---

## 7. Comandos útiles

```bash
# Estado de los servicios
systemctl status cosmos-vision ollama bluetooth

# Reiniciar la visión si el asistente no responde
sudo systemctl restart cosmos-vision

# Probar la voz
cd ~/Documents/ROS/vision && echo "Hola, soy el robot" | .venv/bin/python voz_robot.py

# Ver la RAM y la temperatura
free -h
tegrastats

# Lanzar la cámara a mano
source /opt/ros/jazzy/setup.bash && source ~/Documents/ROS/ros2_ws/install/setup.bash
ros2 launch astra_camera astra_pro.launch.xml depth_registration:=true tf_publish_rate:=0.0

# Calidad de un mapa
rtabmap-info ~/Documents/ROS/mapas/3d/<mapa>.db
```

---

## 8. Solución de problemas

| Síntoma | Causa / solución |
|---|---|
| La cámara "se lanza y se corta" | Usar `astra_pro.launch.xml` (no `orbbec_camera`). Revisar el cable USB 3. |
| El bafle suena "raro" (como llamada) | El Bluetooth quedó en manos libres: revisar que exista `zz-a2dp-robot.conf` y reconectar el bafle. |
| Se oye bajito o distorsionado | Volumen del bafle en el sistema al **100 %** (más satura); subir con los botones del bafle. |
| Cosmos tarda ~35 s | Se está usando el de Ollama (visión en CPU). El panel debe usar `cosmos-vision` (puerto 8090). |
| "Ojos apagados" en el asistente | Presionar **👁 ENCENDER OJOS** (el detector da las imágenes a Cosmos). |
| RAM en rojo | Cerrar ventanas de RViz que sobren; evitar usar CUNi mientras se mapea. |
| Odometría en rojo seguido | Caminar más despacio, evitar paredes lisas, volver a una zona ya vista. |
| No conecta por SSH | La IP pudo cambiar: en la Jetson correr `hostname -I`. |
| **👁 VER EN 3D** no abre | `pcl_viewer` solo abre `.pcd` (el panel convierte automáticamente con `pcl_ply2pcd`). |

---

## 9. Rendimiento medido (26-nov-2026)

| Medida | Valor |
|---|---|
| Cámara (profundidad / color) | ~28 / ~23 fps |
| Odometría visual | ~9–14 Hz, calidad típica 170–480 |
| Detector YOLO (CPU) | 1.5–3 imágenes/s (180–370 ms) |
| Cosmos (GPU) | ~5 s por pregunta (2.4 s procesar la imagen, ~36 tokens/s) |
| Voz Piper | ~10× más rápida que tiempo real |
| RAM | Cosmos ~3.4–4.1 GB; con el mapeo la Jetson queda casi llena (7.3 GB) |

---

## 10. Próximos pasos

1. **RAM:** reducir el contexto de Cosmos (−0.6 a 0.8 GB) y decidir qué pasa con CUNi.
2. **YOLO en GPU con TensorRT:** cámara en vivo y detecciones mucho más fluidas.
3. **Base móvil:** controlador (ej. ESP32-S3), motores con encoders, `/cmd_vel`.
4. **Navegación:** Nav2 + localización en la "casa" de RTAB-Map + LIDAR para esquivar obstáculos, y rutas a los lugares 📍.
5. **Oído:** Nemotron 3.5 ASR Streaming (español) para dar órdenes por voz.
