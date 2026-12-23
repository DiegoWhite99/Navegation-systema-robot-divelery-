# Robot Delivery — comandos y estado

_Actualizado: 9 de diciembre de 2026_

## Cómo se entra: la consola por URL
Una consola web profesional (al estilo de BotBrain, hecha sobre lo nuestro: en español, local, sin nube), en el navegador del PC o del celular, con clave:
- **http://10.3.8.192:6080** por la WiFi WIFICUN_ADMIN, o **http://172.18.32.63:6080** por el cable (las direcciones de ahora las dicen `delivery`, `ip_robot` y `panel_url`).
- **Cockpit**: información (velocidad, enlace con la ESP32 en ms, rumbo, pérdida), mapeo con selector **Cámara 3D / LIDAR 2D / Cámara + LIDAR** (este último: el LIDAR ubica al robot y ve 360°, la cámara pone el 3D a color y los objetos; dónde va la cámara: `CAMARA_X`, `CAMARA_Y`, `CAMARA_Z` y `CAMARA_CABECEO_GRADOS` en robot.conf) (por defecto la cámara de profundidad si está conectada), lugares marcados, **En vivo** con la cámara (botón **Color / Profundidad**: la profundidad a color con la distancia al centro), el radar del LIDAR (los puntos en vivo siempre que el LIDAR esté encendido: al mapear en 2D o con Explorar) y el mapa en vivo (**Plano / Calor / 2.5D**, zoom con la rueda, arrastrar para mover), y a la derecha **E-STOP**, Explorar solo, Guardar mapa, Cámara, el control (W A S D, Q/E giran en el sitio, Espacio frena) y la velocidad (Lento 20 % · Normal 35 % · Rápido 50 %). En el celular el E-STOP y el control quedan arriba.
- **Mapas**: los guardados (2D y 3D) con su calidad en **semáforo** (verde Buena, amarillo Regular, rojo Mala, con nota 0–100 y cada punto con su color y su consejo), las **medidas** (m² de piso libre, m² donde cabe el robot, m² del lugar, largo × ancho, zonas), detalles, lugares, el visor con **calor / real / plano** desde arriba o en 2.5D (lo dibuja la GPU), **Medir y calificar**, **Simular** y **Mover a la papelera**. **Unir** junta 2–12 mapas 3D del mismo lugar y dice, por cada uno, si quedó conectado, con cuántos enlaces y cuánto piso aporta él solo.
- **Simulador**: un Robot Delivery virtual en 3D (con su caja de carga, ruedas, LIDAR, cámara y banderín; mide lo de `ROBOT_ANCHO`/`ROBOT_LARGO`) sobre la casa de demostración o sobre cualquier mapa con plano de navegación. Se maneja con las teclas del Cockpit (W A S D, Q/E en el sitio, 1–4 velocidad, X detiene, C cambia la cámara) o se le manda con un clic en el piso, a un lugar marcado o a una **entrega al azar**: planea la ruta (A* con el ancho del robot + 6 cm) y va solo. LIDAR simulado de 180 rayos con radar, contador de entregas y de choques. **No mueve el robot real**: todo pasa en el navegador.
- **Salud**: la Orin (CPU, GPU, RAM, temperatura, disco, modo de energía), la WiFi, el enlace con la ESP32 (mediana, p95, máximo, pérdida, firma), los servicios, los sensores (cámara, LIDAR, ESP32, IMU, Hall) y las redes WiFi visibles (solo mirar: cambiar de red desde ahí cortaría la consola).
- **Calibrar**: la revisión, la prueba del enlace de 30 s, las ruedas en el aire con el diagnóstico, la IMU y las medidas del robot.
- **Asistente (Cosmos)**: se le escribe qué hacer («haz el recorrido del mapa ida y vuelta», «ve al inicio», «para»). Cosmos entiende la orden y arma la misión; el robot se ubica en el mapa guardado y sigue la ruta esquivando con la cámara de profundidad. Durante la misión Cosmos se apaga (RAM) y el chat solo atiende «para» y el estado. Espacio, STOP, manejar a mano o cerrar la página lo detienen. **Estado 2026-12-23**: probado solo en simulación (128 recorridos con cajas y personas: 1 choque y 1 toque a una persona; 2 sin terminar a tiempo); falta la prueba en el piso y mapear de nuevo «pasillo piso 4» (el del 23-dic perdió la ubicación desde ~7 m).
- **Ajustes**: nombre del robot, tema claro/oscuro/automático, color de acento, perfil de velocidad y cambio de clave.
- El **Panel clásico** (el panel Tk en el navegador por noVNC) se quitó el 4-dic: no hacía falta. Sus archivos quedaron en `archivo/panel_clasico_2026-12-04/`. El panel Tk sigue disponible desde un PC Linux con `ssh -Y robotic abrir_panel` (ASISTENTE/Cosmos y RViz).
- Cómo funciona: `comandos/panel_url.py` (servicio de usuario `robot-panel-url`, puerto **6080**) pide la clave y sirve la consola (`comandos/consola_web/`), le pasa `/api/*` a `robot-web` (que solo escucha dentro de la Orin) y da `/sistema/*` (salud, ajustes, papelera, profundidad; `comandos/consola_sistema.py`). Mapear y Explorar los hace el servicio `robot-mapeo`, sin el panel Tk. La vista de profundidad la escribe el detector (`/dev/shm/panel_slam/profundidad.jpg`) mientras la cámara está encendida.
- Seguridad: la clave se guarda como hash (PBKDF2) en `~/.config/robot_delivery/panel_url.json` y cada sesión dura 12 h (galleta HttpOnly y SameSite=Strict). Tras 8 claves malas, esa dirección espera 5 min (las demás siguen entrando). Otra página no puede mandar órdenes con tu sesión (se revisa el origen) y la consola lleva una política de contenido estricta. La API de los motores (puerto 6395) ya no se ve desde la red. Es HTTP sin cifrar: en una red compartida usa la clave larga que genera el instalador.
- Instalar (una vez, sin sudo): `~/Documents/ROS/comandos/instalar_panel_url.sh`. Instala la consola y el servicio de mapeo, y muestra la clave. Cambiar la clave: en Ajustes o con `panel_url clave`. Registro: `journalctl --user -u robot-panel-url -f`. Pruebas sin el robot: `python3 ~/Documents/ROS/comandos/probar_panel_url.py` (43 pruebas).

## Comandos (en la terminal de la Orin)

### Principal
| Comando | Qué hace |
|---|---|
| `delivery` | Abre todo: servicio de motores (ESP32) y la consola (con `robot-mapeo` instalado ya no abre el panel Tk); muestra la dirección de la consola |
| `panel_url` | Estado y dirección de la consola. `panel_url clave` = cambiar la clave |
| `calibration` | Revisa que todo esté bien (energía, red, servicios, panel por URL, ESP32, enlace, firma de las órdenes, IMU, Hall, cámara, LIDAR). Solo mira, no mueve nada |
| `stop_now` | ¡Frena los motores ya! |
| `prueba_enlace [seg]` | Mide la respuesta de la ESP32 por WiFi (ida y vuelta, pérdida, cortes, señal) y dice si cumple la meta de **menos de 1 s**. Solo mide, no mueve nada |
| `abrir_panel` | Abre el panel: en tu PC si entraste con `ssh -Y`; si no, en la pantalla del panel por URL (o, sin ella, en la del robot). `url` / `robot` / `reiniciar` / `cerrar` / `forzar` |
| `help_robot` | Muestra la lista de comandos |

### Modo calibración
La revisión es `calibration`, y el enlace se mide con `prueba_enlace 30`. Las pruebas guiadas (ruedas y Hall con las ruedas en el aire, IMU, medidas del robot) estaban en la página CALIBRAR de la app web, que quedó archivada (ver «La app web»). La lógica sigue en `comandos/calibracion.py` y en la API (`/api/calibracion*`, dentro de la Orin), lista para ponerla en el panel. Prueba sin el robot: `python3 ~/Documents/ROS/comandos/probar_calibracion.py` (68 pruebas, ESP32 simulada con firma).

### Red
| Comando | Qué hace |
|---|---|
| `status_network` | A qué red está conectada la Orin y si hay internet |
| `add_network` | Busca redes WiFi, escoges una y se conecta (la clave se ve al escribirla) |
| `list_networks` | Redes guardadas (★ = la activa) |
| `forget_network <red>` | Olvida una red guardada |
| `ip_robot` | IPs, SSH y dirección del panel por URL en cada red |
| `hotspot_on` / `hotspot_off` | Red propia del robot (**Diver_robot**, clave en `robot.conf`, IP `10.42.0.1`). **Ya no se usa**: la Orin y la ESP32 van en la WiFi del lugar |
| `boot_network lugar` \| `ap` \| `wifi` | Al encender: solo la WiFi del lugar, nunca el hotspot (`lugar`, **el de ahora**); siempre Diver_robot (`ap`); o una WiFi guardada con Diver_robot de respaldo (`wifi`) |

### Servicio
| Comando | Qué hace |
|---|---|
| `start_robot` / `stop_robot` / `status_robot` | Servicio de motores (`robot-web`, puerto 6395, **solo dentro de la Orin**; `WEB_ESCUCHA=0.0.0.0` en `robot.conf` lo abriría a la red, sin clave) |
| `comandos/instalar_panel_url.sh` | **Una vez, sin sudo**: instala y enciende la consola (`robot-panel-url`) y el servicio de mapeo (`robot-mapeo`) y muestra la clave. |

### ESP32 (carpeta `~/Documents/ROS/esp32`)
| Comando | Qué hace |
|---|---|
| `driver_ch341/instalar_ch341.sh` | Instala el driver del chip USB de la ESP32 (una sola vez) |
| `./cargar_esp32.sh` | Compila y carga el firmware por el cable USB (**el cable se queda**: desde el 9-dic el robot trabaja por él) y al terminar verifica la comunicación por cable («✓ Comunicación por cable estable», con la ida y vuelta). La primera vez crea en `robot.conf` la clave de las órdenes (`ESP_CLAVE_ORDENES`) y la de la carga por WiFi (`OTA_CLAVE`), y toma la clave de la WiFi del lugar (`ESP_RED_SSID=WIFICUN_ADMIN`) de NetworkManager. `red_config.h` lleva esas claves y solo lo lee tu usuario |
| `./cargar_esp32.sh wifi` | Carga el firmware por WiFi, sin cable ni sudo (necesita el v2 o el v3 ya cargado y el robot detenido) |
| `python3 probar_puente.py` | Prueba el puente Orin ↔ ESP32 con una ESP32 simulada, con y sin firma (36 pruebas; no necesita la placa ni toca el servicio) |
| `python3 probar_firma.py` | La firma del firmware (C) contra la de Python: 199 casos, incluidos los del RFC 4231 |
| `./cargar_esp32.sh compilar` | Solo compila (sirve sin la placa conectada) |
| `./instalar_arduino.sh` | Instala arduino-cli y el soporte ESP32 (ya instalado) |

## El panel (pantalla del robot)
- **MAPEAR = consola:** cámara en vivo, plano en vivo a color (como RTAB-Map, visto desde arriba), botón de mapear, **📍 MARCAR AQUÍ** para puntos de referencia, y control manual con **W A S D** (Q/E velocidad, ESPACIO frena).
- **ASISTENTE:** Cosmos (se enciende solo aquí; se apaga al mapear o a los 2 min fuera, para ahorrar 2.7 GB de RAM).
- **MAPAS / AVANZADO:** mapas guardados, calidad, LIDAR 2D.
- **Vistas 2D / 2.5D (GPU):** el plano en vivo tiene un **cubo de vistas** (FRENTE · DER · ATRÁS · IZQ · ARRIBA, esquinas = 2.5D, ◀ ▶ girar 45°, ▲ ▼ inclinar). En MAPAS, **👁 VER EN 3D** abre el visor: arrastrar = girar, clic derecho = mover, rueda = zoom. Todo lo dibuja la **GPU de la Orin con CUDA** (~0.1 s por vista) y solo viaja la imagen, así que por SSH no se cuelga. En las vistas inclinadas las paredes se recortan a 1.35 m para ver adentro.
- **🔥 CALOR (mapa de distancias para navegar):** botón en el plano en vivo y en el visor. El piso se pinta según la distancia al obstáculo más cercano: **rojo = el robot no cabe** (a menos de medio ancho del robot), naranja/amarillo = justo, verde = libre. Los obstáculos (de 8 cm a 1.5 m de alto) se pintan por altura (azul bajo → blanco alto). Mide los **pasos angostos** entre objetos: `✕` no cabe, `⚠` justo, `↔` cabe. En vivo muestra la **distancia del robot al obstáculo más cercano**. Ancho del robot supuesto: **50 cm** (`ANCHO_ROBOT` en `vision/vista_mapa.py`).

## La app web (archivada el 4-dic) → la consola
La primera app web (puerto 6395) quedó archivada en `archivo/app_web_2026-12-04/`. La reemplazó la **consola** del puerto 6080 (ver «Cómo se entra»), que trae de vuelta EXPLORAR SOLO, CALIBRAR y el mapeo sin el panel, y suma la cámara de profundidad, la salud del robot y los ajustes. La API sigue en `comandos/robot_web.py`: la usan la consola, el panel, el agente, `stop_now`, `calibration` y `prueba_enlace`.

## Usar la aplicación desde el PC (Linux)
Lo más fácil es el panel por URL (arriba). También se puede abrir como ventana en tu PC:
```bash
ssh -Y -C robotic@10.3.8.192 abrir_panel     # o: delivery
```
(`-C` comprime: las imágenes del plano y del visor llegan más rápido.)
Todo corre en la Orin; solo la ventana viaja a tu PC. Deja la terminal abierta: al cerrar el panel o pulsar Ctrl+C, el panel vuelve a la pantalla del navegador (o, sin panel por URL, a la del robot). Si desde el navegador lo traes con «TRAER EL PANEL AQUÍ», esa terminal termina sola sin tocar el panel nuevo.
- Sin `-Y` el panel se abre en la pantalla del navegador (o, sin ella, en la del robot, que no tiene monitor).
- Si el panel está mapeando en otro lado no se mueve; `abrir_panel forzar` lo obliga (se pierde lo que esté haciendo).
- Desde Windows: `escritorio_remoto` (xrdp, usuario `robot`).
- Si falla: `journalctl --user -u robot-panel`.

## 2D o 3D: lo medido (4-dic-2026)
Medido en esta Orin con los mismos comandos del servicio, sin sensores: en 3D, 108 cuadros reales de la Astra Pro (grabados el 2-dic) a 30 Hz con la hora actual (la odometría visual procesó 6.8 cuadros/s y RTAB-Map sumó 74 nodos); en 2D, el LIDAR simulado a 7 Hz recorriendo la casa de prueba. 90 s el 3D y 60 s el 2D, tras calentar.

| | **2D · LIDAR** | **3D · cámara** |
|---|---|---|
| RAM que pierde el sistema (incluye la de la GPU) | **0.49 GB** (peor momento 0.52) | **1.31 GB** (peor momento 1.34) |
| CPU (la Orin tiene 6 núcleos) | **52 %** ≈ medio núcleo | **151 %** ≈ 1.5 núcleos |
| GPU | 24 % | 29 % |
| Lo que más gasta | plano + mapa de calor (`mapa_web`, GPU): 525 MB, 26 % · odometría con el LIDAR (`icp_odometry`): 103 MB, 20 % | detector YOLO: 816 MB, 39 % · odometría visual: 68 % · plano: 451 MB · RTAB-Map: 229 MB |

No cuenta el driver de cada sensor (el de la cámara pesa más que el del LIDAR). El 3D gasta **2.7 veces la RAM y 2.9 veces la CPU** del 2D, y además EXPLORAR solo funciona en 2D. Por eso **el 3D quedó apagado** en el servicio de mapeo y en la API (`MAPEO_3D=si` en `robot.conf` lo vuelve). **Desde el 4-dic (tarde) está encendido** (`MAPEO_3D=si`): el foco ahora es la cámara de profundidad; el LIDAR sigue habilitado (selector en la consola). El panel, tal cual, sigue mapeando en 3D en MAPEAR y en 2D (LIDAR) en AVANZADO: está pendiente decidir si su MAPEAR pasa a 2D. Confirmarlo con el robot: con un mapeo 2D andando, `python3 ~/Documents/ROS/navegacion/medir_mapeo.py 60`.

## Cómo se conecta todo
- **Orin** (powerbank propio) = el cerebro. Va en la **WiFi del lugar, WIFICUN_ADMIN** (al encender se une sola, `ARRANQUE_RED=lugar`; el hotspot Diver_robot quedó quitado). El cable de red sigue sirviendo para SSH.
- **ESP32-S3 por cable (desde el 9-dic-2026)**: las órdenes van por **USB con aislamiento galvánico (ADuM3160)**, `ESP_TRANSPORTE=cable` en `robot.conf`, por el chip CH340 a **921600 baudios**: ida y vuelta de **9 ms**, 0 % de pérdida. El robot se mueve sin depender de la WiFi; con las órdenes por cable el firmware no frena al perder la WiFi (el watchdog de 0.5 s sigue). La consola muestra «comunicación estable · cable» en verde. Lo de abajo (WiFi y firma) queda como respaldo.
- **ESP32-S3** (batería de los motores) = maneja los motores, lee Hall e IMU. En el modo WiFi de respaldo se une a WIFICUN_ADMIN (2.4 GHz; firmware v3) y recibe órdenes por UDP. La Orin la encuentra sola (difusión en cada red y la última IP conocida; `ESP_IP` en `robot.conf` la fija).
- **Órdenes firmadas (firmware v3)**: en una red compartida cualquiera podría mandarle paquetes a la ESP32, así que cada orden lleva una firma (HMAC-SHA256 con `ESP_CLAVE_ORDENES`, que solo tienen la Orin y la placa) y un número que siempre sube. No se obedece una orden sin firma, con firma inventada o grabada y reenviada. Sin firma solo contesta PING y STATUS, que no cuentan para la parada de seguridad, y frena con STOP, porque frenar nunca es peligroso. Sus respuestas también van firmadas: nadie se puede hacer pasar por la ESP32. Si la placa se reinicia, la Orin lo nota y sigue sola (simulado: 0.1 s). La carga por WiFi tiene clave propia (`OTA_CLAVE`), no la de la red.
- Seguridad: soltar la tecla frena · sin órdenes por 0.5 s la ESP32 frena sola · con las órdenes por WiFi, si pierde la WiFi frena al instante · solo obedece a la Orin.
- **Video en vivo de la cámara**: ~25 cuadros por segundo. Si la WiFi no alcanza, baja la nitidez para seguir fluido. La esquina del video lo dice: `25 fps - calidad alta` (bien), `calidad media - red lenta` o `calidad baja - red muy lenta`; si los fps bajan de 15, acercar el router o usar cable de red. Si se congela 3 s, se reconecta solo. El mapeo no depende de esto: usa la cámara completa dentro de la Orin.
- WiFi del lugar, medido el 4-dic desde la Orin (5 GHz, −67 dBm): ida y vuelta a la puerta de enlace media **67 ms**, máximo 398 ms, 0 % de pérdida. Tiene 2.4 GHz (canales 1, 6 y 11) y no aísla a los equipos entre sí. Con la ESP32 en esa red, `prueba_enlace 30` da el veredicto de la meta (< 1 s; enlace «ok» si p95 < 150 ms).
- Explorar (el agente; botón **Explorar solo** del Cockpit de la consola): maneja por el servicio de motores, como el panel, y solo con permiso; **cualquier orden de una persona se lo quita** (STOP, teclas, mover, ajustes, DETENER) y ya no puede volver a mover el robot hasta que alguien pulse EXPLORAR otra vez. Si al girar el LIDAR lo ve girar al lado contrario del mandado (ROTL/ROTR al revés), se detiene y se apaga con ese aviso.
- Enlace medido: cada orden se confirma en menos de 1 s o el robot ya está quieto. Enlace **lento** (p95 > 150 ms o pérdida > 5 %) → velocidad máxima 30 %; **caído** (0.8 s sin respuesta) → no deja mover. Se ve en `calibration` y con `prueba_enlace`.
- Red: el informe **«Red del Robot Delivery — por qué un router dedicado»** (https://claude.ai/artifact/TFCk5tP2NKsQpm6MVLXKsU) explica el cambio a un router de viaje (recomendado: GL.iNet GL-SFT1200) y el plan para migrar.
- Esquema de cables de la ESP32: `esp32/CONEXION.md`. **Los Hall a 3.3 V máximo.**
- **LIDAR:** se reconoce por su adaptador USB (chip CP2102), no por `/dev/ttyUSB0`: el cable de la ESP32 (chip CH341) también aparece como `/dev/ttyUSB0`, y abrirlo como si fuera el LIDAR puede reiniciar la placa. El mapeo 2D, el panel y `calibration` ya lo buscan así; si no está, dicen «LIDAR no conectado».

## Plan al proyecto final (F0–F7)
Meta: un robot que entregue solo en **un piso de la universidad**, con el hardware que ya hay (sin compras). Sale de comparar el proyecto con «Félix» (documento «Proyecto Robot de Servicio», 9-dic-2026): Félix navega solo porque tiene odometría de ruedas, localización en un mapa guardado y Nav2, y eso es lo que nos falta. Análisis completo, riesgos y lo que no se puede sin comprar: informe **«Robot Delivery: viabilidad frente a Félix y plan por fases»** (https://claude.ai/artifact/8ERGRoNpusKuwYUnpoj7t3). Cada fase empieza cuando la anterior cumple su criterio de salida.

| Fase | Qué se hace | Sale cuando | Estado |
|---|---|---|---|
| **F0 · Base física confiable** | Hall (cables IO8-10 / IO11-13, GND común, ≤ 3.3 V), MPU6050 (IO1/IO2), medidas del robot en Calibrar, ruedas en el aire | `calibration` todo en verde, prueba de ruedas sin fallas y `prueba_enlace 30` ✓ | 🟡 En curso: enlace ✓; Hall e IMU sin respuesta |
| **F1 · Velocidad y odometría** | Orden `VEL <mm/s> <mrad/s>` en el firmware (PID con los Hall) y en `esp32_puente.py`; `/odom` + TF desde `STATUS`; EKF con `robot_localization` (ruedas + IMU + `icp_odometry`) | 5 m en recta con < 5 % de error; giro de 360° con < 5° de error | ❌ Pendiente (antes «1. Odometría por ruedas») |
| **F2 · Mapa del piso** | Mapa 2D del piso de la universidad (a mano o con Explorar) y puntos de entrega marcados en él | Mapa guardado con los cierres de lazo bien y ≥ 3 puntos marcados | ❌ Pendiente (mapeo 2D y Explorar ya hechos) |
| **F3 · Localización** | AMCL (o slam_toolbox en modo localización) sobre el mapa guardado; guardián de posición que relocaliza si se pierde | Se ubica en < 30 s; error < 15 cm en una ruta | ❌ Pendiente (antes «3. Ubicarse en un mapa guardado») |
| **F4 · Navegación con Nav2** | Puente `/cmd_vel` → `robot_web` con permiso propio (como `ControlAgente`); mapas de costo con LIDAR + profundidad; `nav2_collision_monitor`; primero en simulación | 10 de 10 viajes entre dos puntos sin choques, en simulación y en el robot | ❌ Pendiente (antes «4. Ir solo a un punto»; Nav2 ya está instalado) |
| **F5 · Guardianes a bordo** | Parada si se pierde la ubicación o el enlace; obstáculos bajos con la profundidad; despacio cerca de personas (YOLO); «alto» por voz solo si hay micrófono | Cada guardián se prueba por separado y frena | ❌ Pendiente |
| **F6 · Misión de entrega** | En la consola: escoger destino → ir → avisar por voz → esperar la confirmación → volver a la base; cola de pedidos | 3 entregas seguidas sin ayuda | ❌ Pendiente |
| **F7 · Aceptación** | Prueba de 1 h en el piso con métricas (entregas, distancia, paradas, CPU y RAM) | Informe de métricas y README actualizado | ❌ Pendiente |

Extra después de F6: órdenes a Cosmos («ve a Marca 1», antes fase 5). Sin compras no hay botón de emergencia físico, medidor de batería, segundo LIDAR ni micrófono: los cubren el E-STOP de la consola con el watchdog, tiempos de uso medidos, la cámara de profundidad y la consola.

## Reconocer dónde está (solo cámara, 21-dic-2026)
Objetivo: con un mapa 3D bien escaneado, que el robot reconozca dónde está; que los mapas y el simulador generen datos para entrenar, y que lo aprendido pase de la simulación al campo real (sistema híbrido). Hoy sin LIDAR: todo con la cámara. El entrenamiento grande va en la **Jetson Thor** (implementación nueva); en la Orin solo se ejecuta el modelo (ONNX, sin TensorFlow).

| Fase | Qué hace | Archivos | Estado |
|---|---|---|---|
| **0 · Ubicarse con RTAB-Map** | Botón **«Ubicarme aquí»** en Mapas (mapas 3D): cámara + RTAB-Map en modo localización sobre una **copia** de la .db (el mapa no se toca); la franja de arriba dice ubicado / dudoso / buscando / perdido | `robot_mapeo.py` (pedido `ubicar`/`dejar_ubicar`), `vision/ubicacion.py`, `GET /api/ubicacion` | 🟡 Hecho y probado sin el robot. Falta probar con la cámara |
| **1 · Datos reales** | Al guardar cada mapa 3D se sacan de la .db sus cuadros con la pose optimizada (`datasets/lugares/<mapa>/real/`, apto = semáforo verde o amarillo). Con `GRABAR_DATASET=si` en robot.conf, además se graban durante el mapeo cuadros con la pose en vivo y la **orden de manejo** (`orden.json` de robot_web: quién manejaba y cómo) | `vision/lugares_datos.py`, `vision/grabador_lugares.py` | 🟡 Hecho: 56 cuadros del mapa unido del 11-dic en 3 s |
| **2 · Datos simulados** | Vistas de cámara generadas desde la nube del mapa (pinhole como la Astra, 160×120): rejilla limpia para el índice y vistas al azar con randomización (ruido, huecos, personas, luz) para entrenar. Comparada con los cuadros reales en la misma pose: error mediano de 15 cm y la misma cobertura (52 % contra 55 %) | `vision/vista_camara.py`, `vision/lugares_sim.py` | 🟡 Hecho: 5935 vistas del mapa unido en ~4 min |
| **3 · Red de lugares** | Huella de cada vista + índice por mapa (sim + real). Hoy la huella sin entrenar (`geom-v1`): de simulación a real acierta el 29 % (a < 1 m y < 45°) y con sim + real el 38 % (un pasillo largo se parece mucho a sí mismo). La red entrenada en la Thor (`lugares.onnx`) se usa sola si existe; hay que medir que supere esos números | `vision/lugares_red.py`, `navegacion/entrenar_lugares_tf.py` (Thor, TensorFlow) | 🟡 Línea base hecha; entrenamiento pendiente (Thor) |
| **4 · Híbrido** | `UBICACION_MODO=hibrido` (por defecto): RTAB-Map cuando reconoce; si lleva 8 s sin reconocer y la red da el mismo lugar 3 veces seguidas, la red da la pose (dudoso) y se la pasa a RTAB-Map como pista (`/rtabmap/initialpose`). También `rtabmap` o `red` solos. Mide cuánto coinciden (`acuerdo_m`) | `vision/ubicacion.py` | 🟡 Hecho y probado sin el robot |

Pruebas: `cd vision && .venv/bin/python probar_lugares.py` (14 pruebas, ~2 min, en carpeta temporal y dominio ROS 77). Para un mapa nuevo: `lugares_datos.py <base>` → `lugares_sim.py <base> rejilla` → `lugares_red.py indexar <base>` (y `evaluar` para medir). Ajustes en robot.conf: `GRABAR_DATASET`, `UBICACION_MODO`, `UBICACION_PERDIDO_S` (8), `UBICACION_VALE_S` (20), `UBICACION_CONF_RED` (0.05). Para que funcione hay que reiniciar `robot-web` (sudo) y `robot-mapeo`.

## Base construida (lo que ya está)
| Pieza | Estado |
|---|---|
| Red, hotspot reforzado, `delivery`, `calibration` | ✅ Terminado y probado |
| Optimización de memoria (Cosmos bajo demanda) | ✅ Probado: 0.1 → 1.7 GB libres |
| Consola en el panel (video + plano a color + mapear + puntos) | ✅ Probado en pantalla. Falta probar con la cámara **derecha** |
| **0. Motores** | 🟡 Driver CH340 instalado y **firmware WiFi cargado y verificado** (READY, PING, STATUS, IMU ✓). Falta: **Hall sin señal** (revisar cables/batería/voltaje), cargar el v3 y probar por WiFi (WIFICUN_ADMIN) con ruedas en el aire |
| Enlace con la ESP32 (< 1 s medido, carga por WiFi) + **WiFi del lugar y órdenes firmadas (firmware v3)** | 🟡 Hecho. Probado con la ESP32 simulada: puente 36/36, con firma, y la firma en C igual a la de Python en 199/199 casos. El v3 compila (82 % de la memoria de programa) con WIFICUN_ADMIN y las claves. **Cargado el 4-dic (noche)**: la ESP32 entró a WIFICUN_ADMIN (10.3.8.69, 2.4 GHz canal 6, −75 dBm) con órdenes firmadas, y `robot-web` quedó solo dentro de la Orin. `prueba_enlace 30`: mediana 76 ms, p95 752 ms, p99 893 ms, máxima 989 ms, pérdida 6.6 %, mayor corte 1.16 s → **✗ no cumple la meta de < 1 s**. El firmware ya va a potencia máxima y sin ahorro de energía: el límite es la señal de 2.4 GHz de la red del lugar en el robot (la Orin va por 5 GHz con 69 %). **Causa encontrada y corregida el mismo día**: el ping de la WiFi a la ESP32 salía limpio y el PING por UDP perdía el 21 %: con la IMU sin responder, el firmware la reintentaba cada 2 s con pausas que tomaban el loop ~750 ms y la cola UDP se desbordaba. Ahora la IMU se busca con una consulta corta y se calibra de a una muestra por vuelta (cargado por WiFi). **Medido después: ✓ todo en menos de 1 s** (mediana 35 ms, p95 149 ms, máxima 278 ms, 0 % de pérdida, mayor corte 329 ms; señal −61 dBm, canal 11: al reiniciar la placa se unió a un punto de acceso mejor). Si la señal baja de −70 dBm vuelven los momentos lentos (velocidad al 30 %): ahí ayuda el router dedicado (ver el informe). Falta: revisar la IMU y los Hall (no responden) |
| **Consola web** (estilo BotBrain: Cockpit, Mapas, Salud, Calibrar, Ajustes; profundidad de la cámara) | 🟡 Hecha. Probada sin el robot: gateway 56/56 (clave, sesión, bloqueo por IP, visor, proxy a los motores, origen ajeno, video, profundidad, papelera) y en Chromium de verdad 21/21 con la ESP32 simulada con firma y un mapeo 3D falso (entrar, manejar con W y frenar al soltar, E-STOP, profundidad, mapas con calor en la GPU, salud, calibrar, ajustes, tema oscuro, celular), sin errores de JavaScript. **En el robot (4-dic, noche): instalada y en uso.** 4-dic tarde, con el LIDAR conectado: el plano en vivo 2D se veía casi vacío (cada celda de 5 cm salía como puntos sueltos; ahora `vista_mapa.py` pinta la grilla) y el radar del LIDAR solo tenía puntos con Explorar (ahora también al mapear, con `lidar.json`): probado en Chromium con el LIDAR real, 11.8 Hz. Mapeo 3D real desde la consola (142 s, 2.27 m, 39 nodos, 7 cierres, error máx. 9 cm), profundidad en vivo con la distancia al centro, detector (persona 93 %, 0.8 m), mapa de calor del mapa real en la GPU (224 531 puntos, 0.59 s) y revisión de calibración (marca bien IMU, Hall y LIDAR). Corregido al instalarla: la pantalla del Panel clásico se reiniciaba cada 3 s sin Xvfb (ahora no arranca sin él) y `calibration` desde `robot-web` decía «consola sin instalar» |
| Mapeo desde la web sin el panel (servicio `robot-mapeo`) + **mapeo 2D con LIDAR** y **calor 2D** | 🟡 Hecho. Probado con un servidor de prueba: aviso «LIDAR no conectado» sin lanzar nada, limpieza si el LIDAR no ve nada, convivencia con el panel. El mapa de calor 2D se probó con el mapa del LIDAR de agosto (0.7 s la primera vista, 0.2–0.3 s después). **2D o 3D medido** (4-dic, sin sensores): el 3D gasta 1.31 GB y 1.5 núcleos; el 2D, 0.49 GB y medio núcleo → **el 3D quedó apagado** (`MAPEO_3D=si` lo vuelve); probado: 23 de 23 en el servidor y el servicio, y 8 de 8 en Chromium. **Falta:** instalar el servicio, conectar el LIDAR y confirmar el consumo con un mapeo real (`medir_mapeo.py 60`) |
| Mapeo 2D con el robot en movimiento (odometría con el LIDAR) | 🟡 Hecho y probado en simulación: antes el mapa 2D suponía el robot quieto (error de ~50 cm al moverse); ahora `icp_odometry` sigue el movimiento con el LIDAR y slam_toolbox quedó ajustado: error del mapa ~8–10 cm. Falta probarlo con el LIDAR de verdad |
| Agente «Explorar solo» (LIDAR: si hay objeto se detiene y busca otro camino; si no, sigue) | 🟡 Hecho y probado en simulación: con giro en el sitio, 24 de 24 casos bien y sin choques ni roces (12 escenarios a 0.2 y 0.3 m/s: pasillo, persona que se cruza o se queda, callejón, hueco angosto, casa, casa explorando por fronteras, arranque junto al sofá, pared a 6 cm del costado, rincón pegado a la pared, ROTL/ROTR al revés…). Mide con el LIDAR cuánto gira y a qué velocidad, y con eso pide el espacio justo antes de cada giro; si gira al lado contrario del mandado, se detiene y avisa. **Exploración por fronteras**: con el mapa que va armando va a lo que falta por ver (cruza puertas hacia los cuartos que no conoce) y se detiene solo cuando no queda nada: en la casa de prueba de 10 × 8 m conoce el 95–100 % del piso y termina solo en 8–9 min (sin fronteras: 65–94 % y no termina nunca). Girando en arco (firmware viejo) tampoco choca, pero se atasca en 3 de 9, por eso EXPLORAR exige el firmware nuevo. De punta a punta con ROS de verdad (slam_toolbox), el servicio, la web y la ESP32 simulada: explora guiado por fronteras, se detiene con STOP/teclas/DETENER/sin latido y el mapa 2D se guarda (24 de 24); en dos cuartos unidos por una puerta cruza la puerta, mapea los dos y se detiene solo en ~2 min, con la guía en verde (12 de 12). Falta: firmware nuevo (giro en el sitio), reiniciar `robot-web`, instalar el servicio, medir el robot y probar con ruedas en el aire y luego en el piso |
| **Unir mapas, calidad y área** (`unir_mapas.py`, `medir_mapa.py`) | 🟡 Hecho (11-dic). Arreglado: la unión exportaba solo el pedazo del último recorrido si ese quedó suelto (7 poses y 21 mil puntos en vez de 49 poses y 274 mil): ahora `rtabmap-export --opt 2`. El plano de navegación decía libre lo no visto (`free_thresh` 0.25 → 0.196). Semáforo y medidas en todos los mapas (`python3 comandos/medir_mapa.py --todos`); con los 12 mapas del 10-dic: 10 de 12 conectados, 21.2 m² libres, 17.9 m² navegables, amarillo (error de cierre 0.91 m). Falta: reiniciar `robot-panel-url` y `robot-web`, y rehacer el «Mapa unido» del 11-dic 14:10 (salió con el error) |
| **Simulador 3D** en la consola (`consola_web/simulador.js`, WebGL sin librerías) | 🟡 Hecho y probado en Chromium sin pantalla: casa de demostración y mapas reales, entregas que llegan solas sin choques. Mapas guardados: falta reiniciar `robot-panel-url` |
| Modo calibración (lógica en `calibracion.py`; su página era la de la app web archivada) | 🟡 Hecho y probado con la ESP32 simulada (ahora con firma): 68 de 68 (cada falla de montaje da su arreglo exacto, las medidas raras o con texto se rechazan sin tocar `robot.conf`, STOP o una tecla cortan la prueba y el motor frena en ~10 ms) y el recorrido en Chromium de verdad, 15 de 15. Falta: reiniciar `robot-web` y hacerlo con el robot |

## Lo que falta de tu parte (F0)
La consola, el firmware v3 y el enlace ya quedaron (ver «Base construida»). Lo que sigue es F0, con el robot en la mesa y las **ruedas en el aire**:
1. Revisar los Hall: batería de motores encendida, cables a IO8-10 / IO11-13, GND común, y medir su voltaje (máx 3.3 V).
2. Revisar el MPU6050 (I2C en IO1/IO2) hasta que `calibration` marque la IMU bien.
3. Distancia entre las ruedas, diámetro de la rueda y medidas del robot (`ROBOT_ANCHO`, `ROBOT_LARGO`, `ROBOT_ENTRE_RUEDAS`, `LIDAR_X`, `LIDAR_GIRO_GRADOS`): en la consola, **Calibrar** → medidas (si no, el agente supone 50 × 55 cm con el LIDAR en el centro).
4. En **Calibrar**, la prueba de ruedas (en el aire) y la del enlace; o `prueba_enlace 30`.
5. Conectar el LIDAR y, con un mapeo 2D andando, `python3 ~/Documents/ROS/navegacion/medir_mapeo.py 60` para confirmar el consumo medido sin sensores.
6. Revisar si el bafle Bluetooth tiene micrófono (para el «alto» por voz de F5) y si la batería de los motores llega a una entrada analógica de la ESP32 (para medirla sin comprar nada).
