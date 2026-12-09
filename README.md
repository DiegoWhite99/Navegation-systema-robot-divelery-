# Robot Delivery · Sistema de navegación

Robot de reparto autónomo sobre una **NVIDIA Jetson Orin Nano Super 8 GB** con **ROS 2 Jazzy**. Mapea en 2D con un LIDAR y en 3D con una cámara de profundidad, explora solo con un agente por fronteras y se maneja desde una **consola web local**. Los motores los mueve una **ESP32-S3** conectada **por cable USB con aislamiento galvánico (ADuM3160)**: el robot se mueve sin depender de la WiFi, que queda solo para mirar la consola y pararlo.

| | |
|---|---|
| **Cómputo** | Jetson Orin Nano Super 8 GB · Ubuntu 24.04 (aarch64) · JetPack 7.2 · modo de energía 15 W |
| **Software** | ROS 2 Jazzy · Python 3.12 · RTAB-Map · slam_toolbox · YOLO11n (ONNX en GPU) · CuPy (CUDA) |
| **Sensores** | Cámara de profundidad Orbbec Astra Pro (mapa 3D) · LIDAR YDLIDAR X2/X2L (mapa 2D, 360°) |
| **Motores** | ESP32-S3 · controladores BLDC ZS-X11H · sensores Hall · IMU · **cable USB aislado (ADuM3160) a 921600 baudios**; respaldo por WiFi (UDP con firma HMAC-SHA256) |
| **Interfaz** | Consola web en el puerto 6080 (Cockpit, Mapas, Salud, Calibrar, Ajustes) · panel Tk por `ssh -Y` |

---

## Métricas principales

| Métrica | Valor | Cómo se midió |
|---|---|---|
| Enlace Orin ↔ ESP32 **por cable** (ADuM3160) | **mediana 9.2 ms · p95 9.7 ms · máx. 12.5 ms · 0 % de pérdida** | medición del puente, 589 respuestas (9-dic-2026) |
| Enlace Orin ↔ ESP32 por WiFi (antes) | mediana 35 ms · p95 149 ms · máx. 278 ms · 0 % de pérdida | `prueba_enlace 30` en la WiFi del lugar (4-dic-2026) |
| Meta del enlace | **< 1 s ✓** (enlace «ok» si p95 < 150 ms) | ídem |
| Video en vivo de la cámara | **~25 cuadros por segundo** (la cámara da 25.6); con una red lenta simulada (120 KB/s), **24.5** en calidad baja | consola 6080 (9-dic-2026) |
| Costo de un mapeo 2D (LIDAR) | **0.49 GB de RAM · 52 % de CPU** (medio núcleo) | `medir_mapeo.py`, sin el driver del sensor |
| Costo de un mapeo 3D (cámara) | **1.31 GB de RAM · 151 % de CPU** (1.5 núcleos) | ídem |
| Error del mapa 2D con el robot en movimiento | **~50 cm → 8–10 cm** | simulación (`probar_mapeo2d.py`), odometría con `icp_odometry` |
| Piso explorado (casa de 10 × 8 m) | **95–100 %**, termina solo en 8–9 min | simulación (`probar_agente.py`), exploración por fronteras |
| Agente Explorar | **24/24 escenarios sin choques ni roces** | 12 escenarios a 0.2 y 0.3 m/s |
| Dibujo de una vista de mapa (plano de 21 × 20 m) | **0.1 s en GPU** (1 s en CPU) | `vista_mapa.py` con CuPy |
| Detector de objetos YOLO11n | **~23 ms por imagen** en GPU (CUDA) | onnxruntime-gpu |
| Mapeo 3D real desde la consola | 142 s · 2.27 m · 39 nodos · 7 cierres de lazo · **error máx. 9 cm** | robot real (4-dic-2026) |

### Costo de mapear: 2D contra 3D

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/recursos_2d_3d_oscuro.png">
  <img alt="RAM y CPU de un mapeo 2D (0.49 GB, 52 %) frente a uno 3D (1.31 GB, 151 %)" src="docs/img/recursos_2d_3d_claro.png">
</picture>

El 3D gasta **2.7 veces la RAM y 2.9 veces la CPU** del 2D. Con 8 GB compartidos entre CPU y GPU, la RAM es el recurso escaso: el asistente Cosmos (~2.7 GB) solo se enciende cuando se usa.

### Enlace con la ESP32: antes y después de corregir el firmware

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/enlace_esp32_oscuro.png">
  <img alt="Ida y vuelta de cada orden: la mediana bajó de 76 a 35 ms, el p95 de 752 a 149 ms, el máximo de 989 a 278 ms y el mayor corte de 1160 a 329 ms" src="docs/img/enlace_esp32_claro.png">
</picture>

La causa era la búsqueda de la IMU: el firmware la reintentaba cada 2 s con pausas que bloqueaban el bucle ~750 ms y la cola UDP se desbordaba. Ahora la consulta es corta y se calibra una muestra por vuelta.

### Enlace por cable: de 45 a 9 ms

Por cable, la ESP32 y el chip USB (CH340) hablan por un puerto serie. A 115200 baudios cada `STATUS` (~520 caracteres de telemetría) tardaba **~45 ms** solo en transmitirse. A **921600 baudios** la ida y vuelta quedó en **9 ms** y casi sin variación (p95 9.7 ms). Si la placa tiene un firmware anterior, el puente vuelve solo a 115200.

### Lo que cambió con cada mejora

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/mejoras_oscuro.png">
  <img alt="Error del mapa 2D de 50 a 9 cm, dibujo de una vista de 1.0 a 0.1 s y piso explorado de 65–94 % a 95–100 %" src="docs/img/mejoras_claro.png">
</picture>

### Pruebas que pasan sin el robot

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/img/pruebas_oscuro.png">
  <img alt="Casos superados por cada banco de pruebas, todos al 100 %" src="docs/img/pruebas_claro.png">
</picture>

| Banco de pruebas | Casos | Comando |
|---|---:|---|
| Firma HMAC: C del firmware = Python | 199 | `python3 esp32/probar_firma.py` |
| Calibración (ESP32 simulada con fallas de montaje) | 68 | `python3 comandos/probar_calibracion.py` |
| Consola web (gateway: clave, sesión, proxy, origen…) | 43 | `python3 comandos/probar_panel_url.py` |
| Puente Orin ↔ ESP32: WiFi con y sin firma, y por cable | 44 | `python3 esp32/probar_puente.py` |
| Mapeo 3D y Cámara + LIDAR | 28 | `python3 comandos/probar_mapeo3d.py` |
| Explorar de punta a punta (ROS + servicio + web) | 24 | `python3 navegacion/probar_explorar.py` |
| Agente en escenarios simulados | 24 | `python3 navegacion/probar_agente.py -j 4` |
| Consola en Chromium real | 21 | Chromium sin pantalla por DevTools |

Las gráficas salen de `docs/graficos/generar_graficos.py`: si se vuelve a medir, se cambian los números ahí y se corre otra vez.

---

## Optimización de la cámara

Cámara de profundidad **Orbbec Astra Pro**: imagen a color y distancia de cada punto. Se ve en vivo en la consola (Cockpit) y la usa el mapeo 3D.

| | Antes | Ahora |
|---|---|---|
| Encender desde la consola | a veces no hacía nada | enciende al primer clic |
| Video en vivo | 5 cuadros por segundo | **~25 cuadros por segundo** |
| Con la WiFi lenta | se congelaba o se atrasaba | sigue fluido; baja la nitidez si hace falta |
| Si un servicio se reinicia | el video quedaba congelado | se reconecta solo en 3 s |

### Qué se arregló

Cambios del 9-dic-2026:

| Problema | Causa | Ahora |
|---|---|---|
| El botón «Encender cámara» no hacía nada | El servicio de mapeo no revisaba ese pedido si, al prender la Orin, aún no existía la carpeta de pedidos | La cámara enciende al primer clic |
| A veces el detector se caía | Pedir la cámara dos veces seguidas lanzaba dos detectores que chocaban | Solo arranca uno |
| El video iba a 5 cuadros por segundo | El video salía del mismo ciclo que el detector de objetos (YOLO, 5 veces por segundo) | El video va aparte, a **~25 cuadros por segundo** (lo máximo que da la cámara) |
| El video se congelaba o se atrasaba | La WiFi del lugar deja pasar menos de 1 Mbps, y el video pedía ~3.8 Mbps | El video se ajusta a la red (ver abajo) |

### Cómo se ajusta a la red

La consola manda siempre el cuadro **más nuevo**, nunca uno atrasado. La imagen sale **nítida y completa (640 × 480)** y solo se reduce si la red no la alcanza a entregar: primero se comprime un poco más y después se achica. Se prefiere una imagen nítida a ~12–15 cuadros por segundo antes que una borrosa a 25. Apenas la red mejora, la calidad vuelve a subir. Si el video se queda quieto 3 segundos, se reconecta solo.

### Cómo leer el video

En la esquina inferior izquierda del video aparece un mensaje:

| Mensaje | Qué significa |
|---|---|
| `25 fps - calidad maxima` | La red alcanza: llega la imagen completa de la cámara (640 × 480), sin recortes |
| `20 fps - calidad alta` | Buena: 640 × 480 o 480 × 360, algo más comprimida |
| `25 fps - calidad media - red lenta` | La red está justa: la imagen se ve algo menos nítida para seguir fluida |
| `25 fps - calidad baja - red muy lenta` | La red está muy mal: imagen más pequeña y borrosa, pero en tiempo real |
| El número de fps baja de 10 | Ni con calidad baja alcanza la red: acercar el router o usar el PC por cable de red |

**fps** = cuadros (imágenes) por segundo. Con 25 el movimiento se ve fluido; con menos de 10 se ve a saltos.

### El mapeo no depende de esto

La calidad que ves en la consola solo afecta lo que llega a tu PC. El mapa 3D (RTAB-Map) usa la cámara completa (color y profundidad, 640 × 480) dentro de la Orin, sin pasar por la WiFi.

---

## Arquitectura

```mermaid
flowchart LR
    subgraph PC["PC o celular"]
        NAV["Navegador"]
    end

    subgraph ORIN["Jetson Orin Nano"]
        CONSOLA["panel_url.py<br/>consola web :6080"]
        WEB["robot_web.py<br/>API de motores :6395<br/>(solo local)"]
        MAPEO["robot_mapeo.py<br/>servicio de mapeo"]
        PANEL["slam_control_panel.py<br/>panel Tk (opcional)"]
        SHM[("/dev/shm/panel_slam/<br/>estado.json · pedidos/<br/>plano.png · lidar.json<br/>agente.json")]
        subgraph ROS["ROS 2 Jazzy"]
            CAM["Astra Pro"]
            LID["YDLIDAR X2"]
            RTAB["RTAB-Map (3D)"]
            SLAM["slam_toolbox<br/>+ icp_odometry (2D)"]
            DET["detector YOLO11n<br/>(GPU)"]
            MW["mapa_web.py<br/>plano en vivo (GPU)"]
            AG["agente_ros.py<br/>Explorar + fronteras"]
        end
    end

    subgraph ESP["ESP32-S3"]
        FW["robot_motores.ino<br/>PID · Hall · IMU"]
        MOT["Motores BLDC"]
    end

    NAV -- "HTTP" --> CONSOLA
    CONSOLA -- "/api/*" --> WEB
    CONSOLA -- "/sistema/*" --> SHM
    WEB -- "pedidos/" --> SHM
    SHM -- "pedidos/" --> MAPEO
    MAPEO -- "estado.json" --> SHM
    MAPEO -- "lanza" --> ROS
    PANEL -. "si está abierto" .-> SHM
    CAM --> RTAB & DET
    LID --> SLAM & AG
    RTAB & SLAM --> MW
    MW --> SHM
    DET --> SHM
    AG -- "/api/manejar" --> WEB
    WEB -- "cable USB aislado<br/>(ADuM3160) · 921600 baud" --> FW
    WEB -. "respaldo: UDP 4210<br/>órdenes firmadas" .-> FW
    FW --> MOT
```

Los procesos se comunican por **archivos en `/dev/shm/panel_slam/`** (escritos con `.tmp` + `os.replace`), no por ROS. Así la consola, el servicio de mapeo y el panel funcionan por separado, y si uno se cae los demás siguen.

| Componente | Archivo | Qué hace |
|---|---|---|
| Consola web | `comandos/panel_url.py` + `comandos/consola_web/` | Entrada principal: clave PBKDF2, sesión de 12 h, revisa el origen de cada POST, hace de proxy a la API |
| API de motores | `comandos/robot_web.py` + `comandos/esp32_puente.py` | Dueña del enlace con la ESP32 (por cable, o por WiFi de respaldo); decide quién puede mover el robot (persona o agente) |
| Servicio de mapeo | `comandos/robot_mapeo.py` | Mapea en 2D, 3D o Cámara + LIDAR sin ventana; guarda el mapa y su calidad |
| Panel Tk | `slam_control_panel.py` | Orquestador original con ventana (ASISTENTE con Cosmos, RViz) |
| Visión | `vision/` | Detector YOLO, plano en vivo, vistas 3D en GPU, voz (Piper TTS) |
| Navegación | `navegacion/` | Agente Explorar, planificador por fronteras, simulador del mundo y del LIDAR |
| Firmware | `esp32/robot_motores/` | PID, Hall, IMU, watchdog, órdenes por cable (o firmadas por WiFi), carga por USB u OTA |

---

## Flujos

### Una orden de manejo y sus capas de seguridad

```mermaid
sequenceDiagram
    autonumber
    participant P as Persona (navegador)
    participant C as Consola :6080
    participant W as robot_web :6395
    participant E as ESP32

    loop cada 100 ms mientras se mantiene la tecla
        P->>C: POST /api/manejar
        C->>W: proxy
        W->>E: CTRL FWD 35 s<n> (por cable; por WiFi va firmada)
        E-->>W: STATUS con seq (mide la ida y vuelta)
    end
    P->>C: suelta la tecla / pierde el foco
    C->>W: POST /api/parar
    W->>E: STOP (se repite cada 50 ms hasta «OK STOP»)
    Note over W: Hombre muerto: 0.35 s sin órdenes → STOP
    Note over E: Watchdog: 0.5 s sin órdenes → frena<br/>Órdenes por WiFi: sin WiFi → frena al instante<br/>y sin firma válida → ignora (salvo STOP)
```

| Estado del enlace | Condición | Qué hace el robot |
|---|---|---|
| **ok** | p95 ≤ 150 ms y pérdida ≤ 5 % | velocidad normal |
| **lento** | p95 > 150 ms, pérdida > 5 % o 0.3 s sin respuesta | velocidad máxima 30 % |
| **caído** | 0.8 s sin respuesta | rechaza todo movimiento |

### Un mapeo desde la consola

```mermaid
flowchart TD
    A["Cockpit: MAPEAR<br/>Cámara 3D · LIDAR 2D · Cámara + LIDAR"] --> B["POST /api/mapeo {tipo}"]
    B --> C["robot_web escribe pedidos/*.json"]
    C --> D{"¿Quién atiende?"}
    D -- "panel Tk abierto" --> P["el panel (solo 3D)"]
    D -- "si no" --> S["servicio robot-mapeo"]
    S --> T{"tipo"}
    T -- "2d" --> L2["bringup: LIDAR + icp_odometry + slam_toolbox"]
    T -- "3d" --> L3["cámara + RTAB-Map + detector YOLO"]
    T -- "fusion" --> LF["LIDAR + icp_odometry → odom<br/>cámara + RTAB-Map con scan"]
    L2 & L3 & LF --> M["mapa_web.py: plano.png + plano.json"]
    M --> G["estado.json con guía (texto + voz)"]
    G --> H["TERMINAR"]
    H --> I["guardar en mapas/2d o mapas/3d<br/>+ _info.json con la calidad"]
```

### El agente «Explorar solo»

```mermaid
stateDiagram-v2
    [*] --> AVANZA
    AVANZA --> OBSTACULO: algo en el pasillo del robot
    OBSTACULO --> AVANZA: se quitó (t_espera)
    OBSTACULO --> BUSCA: sigue ahí
    BUSCA --> GIRA: rumbo libre (cada 10°, hacia la frontera)
    BUSCA --> RETROCEDE: no hay rumbo libre
    RETROCEDE --> BUSCA
    GIRA --> AVANZA: frente libre y giro medido con el LIDAR
    GIRA --> GIRO_INVERTIDO: gira al lado contrario (> 25°)
    AVANZA --> ATASCADO: no avanza
    GIRO_INVERTIDO --> [*]: STOP y se apaga
    AVANZA --> [*]: Cierre: sin fronteras → «fin completo»
```

Cada 2 s, `fronteras.py` planea sobre el mapa de slam_toolbox (Dijkstra a 10 cm, lejos de lo ocupado) y le da al agente el rumbo hacia lo que falta por ver. **Cualquier orden de una persona** (STOP, teclas, DETENER) o **2 s sin latido** de la página le quitan el permiso para mover el robot.

---

## Puesta en marcha

```bash
# Entorno ROS 2
source /opt/ros/jazzy/setup.bash && source ~/Documents/ROS/ros2_ws/install/setup.bash

# Compilar el workspace (los drivers de terceros se bajan aparte: ver ros2_ws/parches/TERCEROS.md)
cd ~/Documents/ROS/ros2_ws && colcon build

# Consola web y servicio de mapeo (una vez, sin sudo)
~/Documents/ROS/comandos/instalar_panel_url.sh

# Firmware de la ESP32 por el cable USB (se queda conectado: el robot trabaja por él).
# Al terminar verifica la comunicación por cable y dice «✓ Comunicación por cable estable».
cd ~/Documents/ROS/esp32 && ./cargar_esp32.sh        # respaldo por WiFi (OTA): ./cargar_esp32.sh wifi
```

Luego se entra desde el navegador a `http://IP-del-robot:6080`.

| Comando | Qué hace |
|---|---|
| `delivery` | Enciende el servicio de motores y la consola y muestra la dirección |
| `calibration` | Revisa energía, red, servicios, ESP32, enlace, firma, IMU, Hall, cámara y LIDAR (solo mira) |
| `prueba_enlace 30` | Mide la ida y vuelta con la ESP32 durante 30 s y da el veredicto de la meta (< 1 s) |
| `stop_now` | Frena los motores |
| `help_robot` | Lista todos los comandos |

> ⚠️ Los motores se prueban siempre con las **ruedas en el aire** y a velocidad baja.

---

## Prototipo «salón 500 → 504»

Primer objetivo antes de F1–F7: con el hardware de hoy y **solo la cámara**, el robot va del salón 500 al 504 del 5.º piso. Se le **enseña la ruta** una vez manejándolo con el mapeo 3D y después **la repite solo**, frenando ante lo que aparezca.

| Etapa | Qué se hace | Estado |
|---|---|---|
| **A · Cable aislado** | Órdenes a la ESP32 por USB con ADuM3160; el firmware no frena por perder la WiFi si las órdenes van por cable; puente que se reconecta solo; consola con «comunicación estable · cable» | ✅ Hecho (9-dic): 9 ms de ida y vuelta, 0 % de pérdida |
| **B · Solo cámara** | `/scan` desde la profundidad (CuPy), TF de la cámara, agente con campo de visión de 58° | ❌ Pendiente |
| **C · Enseñar la ruta** | Mapeo 3D manejando y la ruta guardada cada 10 cm | ❌ Pendiente |
| **D · Repetir la ruta** | Seguidor *pure pursuit* sobre RTAB-Map en modo localización, con guardianes a bordo | ❌ Pendiente |
| **E · Repartir CPU y GPU** | Medir, pasar trabajo a la GPU con CuPy y fijar núcleos; sin salir del modo 15 W | ❌ Pendiente |

También quedó resuelto: la cámara enciende desde la consola y el video va a ~25 cuadros por segundo (ver [Optimización de la cámara](#optimización-de-la-cámara)).

---

## Plan por fases al proyecto final

**Meta:** que el robot entregue solo en un piso de la universidad, con el hardware actual. El plan sale de compararlo con «Félix», un robot de servicio autónomo con ROS 2, Nav2, AMCL y slam_toolbox. Félix navega solo porque tiene odometría de ruedas, localización en un mapa guardado y Nav2: son las tres piezas que nos faltan. Lo demás ya está construido (ver las métricas de arriba).

```mermaid
flowchart LR
    F0["F0 · Base física"] --> F1["F1 · Velocidad<br/>y odometría"] --> F2["F2 · Mapa<br/>del piso"] --> F3["F3 · Localización"]
    F3 --> F4["F4 · Nav2"] --> F5["F5 · Guardianes"] --> F6["F6 · Misión<br/>de entrega"] --> F7["F7 · Aceptación"]
    style F0 stroke-width:3px
```

| Fase | Qué se hace | Sale cuando | Estado |
|---|---|---|---|
| **F0 · Base física confiable** | Sensores Hall, IMU MPU6050, medidas del robot, prueba de ruedas en el aire | `calibration` todo en verde, ruedas sin fallas, `prueba_enlace 30` ✓ | 🟡 En curso: enlace ✓, faltan Hall e IMU |
| **F1 · Velocidad y odometría** | Orden `VEL` (v, ω) en el firmware y el puente; `/odom` + TF; EKF con `robot_localization` | 5 m en recta con < 5 % de error; giro de 360° con < 5° | ❌ Pendiente |
| **F2 · Mapa del piso** | Mapa 2D del piso (a mano o con Explorar) y puntos de entrega marcados | Mapa con los cierres de lazo bien y ≥ 3 puntos | ❌ Pendiente |
| **F3 · Localización** | AMCL sobre el mapa guardado y guardián de posición | Se ubica en < 30 s; error < 15 cm en una ruta | ❌ Pendiente |
| **F4 · Navegación con Nav2** | `/cmd_vel` → motores con permiso; mapas de costo LIDAR + profundidad; `collision_monitor` | 10 de 10 viajes sin choques (simulación y robot) | ❌ Pendiente |
| **F5 · Guardianes a bordo** | Parada sin ubicación o sin enlace; obstáculos bajos con la profundidad; despacio cerca de personas | Cada guardián se prueba por separado y frena | ❌ Pendiente |
| **F6 · Misión de entrega** | Destino desde la consola → ir → avisar por voz → confirmar → volver a la base | 3 entregas seguidas sin ayuda | ❌ Pendiente |
| **F7 · Aceptación** | Prueba de 1 h en el piso con métricas | Informe de métricas publicado | ❌ Pendiente |

Ya construido y usado dentro de F0–F2: enlace con la ESP32 por cable (✅ 9 ms), consola web, mapeo 2D y 3D, agente Explorar y modo calibración. El detalle de cada pieza está en [`ROBOT_DELIVERY.md`](ROBOT_DELIVERY.md).

---

## Estructura del repositorio

```
├── comandos/            Consola web, API de motores, servicio de mapeo y comandos de la terminal
├── navegacion/          Agente Explorar, fronteras, simulador y sus pruebas
├── vision/              Detector YOLO, plano en vivo, vistas en GPU, voz
├── esp32/               Firmware de los motores, puente simulado y pruebas de la firma
├── ros2_ws/             Workspace ROS 2 (slam_toolbox_bringup y parches de los drivers)
├── docs/                Gráficas de este README y su generador
├── informes/            Informe de arquitectura (HTML y PDF)
├── archivo/             Versiones anteriores de la app web y del panel clásico
└── slam_control_panel.py  Panel Tk (orquestador original)
```

No se suben al repositorio: los mapas, los modelos, el entorno virtual de `vision/`, los compilados de ROS, `esp32/robot_motores/red_config.h` (lleva las claves) ni los respaldos `*.bak*`.

## Documentación

- [`ROBOT_DELIVERY.md`](ROBOT_DELIVERY.md): comandos, conexiones y estado detallado de las fases.
- [`GUIA_ROBOT_REPARTO.md`](GUIA_ROBOT_REPARTO.md): arquitectura, versiones y solución de problemas.
- [`esp32/CONEXION.md`](esp32/CONEXION.md): pines y cableado de la ESP32 (sensores Hall a 3.3 V como máximo).
- [`SESION_ROS_SLAM.md`](SESION_ROS_SLAM.md): registro de la instalación de ROS 2, SLAM y el LIDAR.
- [`informes/arquitectura/`](informes/arquitectura/): informe de arquitectura en PDF.
