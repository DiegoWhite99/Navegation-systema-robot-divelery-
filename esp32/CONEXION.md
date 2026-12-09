# Robot Delivery · Conexión Jetson Orin Nano ↔ ESP32-S3 UNO

La Orin es el cerebro; la ESP32 solo mueve los motores y lee Hall + IMU. Se hablan por **WiFi**
(UDP, puerto 4210): las dos van en la **WiFi del lugar, WIFICUN_ADMIN** (la ESP32 en 2.4 GHz), y la
Orin firma cada orden: la ESP32 solo obedece las que llevan la firma de la Orin (firmware v3).
Cada una tiene su propia batería: la Orin va con su powerbank y la ESP32 y los drivers con la batería
de los motores. **No hay cable entre la Orin y la ESP32**: el USB se conecta solo un momento para cargar
el firmware la primera vez.

```
   POWERBANK                          BATERÍA DE LOS MOTORES
      │                                  │                       │
   ┌──┴────────────────────────┐   ┌─────┴───────────────────┐   │
   │ JETSON ORIN NANO          │   │ ESP32-S3 UNO            │   │
   │ USB 3 (azul) ─ cámara     │   │ IO4  → PWM motor izq.   │  ┌┴──────────────────┐
   │ USB-A ─ LIDAR (CP2102)    │   │ IO5  → DIR motor izq.   ├─►│ ZS-X11H izq / der │──► motores BLDC
   │ WiFi: WIFICUN_ADMIN       │   │ IO6  → PWM motor der.   │  │ (potencia directa)│◄── Hall A/B/C
   │       (IP del lugar)      │   │ IO7  → DIR motor der.   │  └─┬─────────────────┘
   └────────────┬──────────────┘   │ IO8/9/10   ← Hall izq A/B/C │ Hall (¡máx 3.3 V!)
                │  WiFi del lugar  │ IO11/12/13 ← Hall der A/B/C ◄┘
                └ ─ ─ UDP 4210 ─ ─►│ GND ═══ GND de los 2 drivers│
                                   └─────────────────────────────┘
   MPU6050: SDA → IO1 · SCL → IO2 · VCC → 3V3 · GND → GND
```

## Reglas
- **Enlace**: siempre por WiFi. La ESP32 solo obedece a la Orin: cada orden lleva una **firma**
  (HMAC-SHA256 con `ESP_CLAVE_ORDENES`, en robot.conf y en la placa) y un número que siempre sube, así que
  nadie más en la red puede moverla, ni repitiendo una orden grabada. Sin firma solo contesta PING y
  STATUS y obedece STOP (frenar nunca es peligroso), y nada de eso cuenta para la parada de seguridad.
  Sus respuestas también van firmadas. Sin clave (firmware sin `RED_CLAVE_ORDENES`) vuelve a lo de antes:
  solo obedece a la puerta de enlace o, si se define, a `ORIN_IP` de robot.conf.
- **Red**: WIFICUN_ADMIN (`ESP_RED_SSID` en robot.conf; la clave de la red la toma `cargar_esp32.sh` de
  NetworkManager y no queda en robot.conf). La ESP32 escoge el punto de acceso con mejor señal. La Orin
  la encuentra sola (difusión y última IP conocida; `ESP_IP` en robot.conf la fija). El hotspot
  Diver_robot ya no se usa (`ARRANQUE_RED=lugar`).
- **Antena de la ESP32**: lejos de los motores, de los cables de potencia y del metal del chasis.
  `calibration` muestra la señal (mejor que -65 dBm). Los puertos y cables USB 3 meten ruido en 2.4 GHz:
  las antenas de la Orin, lejos de ellos.
- **Tierra común**: GND de la ESP32 unido al GND de ambos ZS-X11H.
- **Hall a 3.3 V máximo**: la ESP32-S3 no aguanta 5 V. Si los Hall salen a 5 V, usar divisor
  (10 kΩ arriba / 20 kΩ abajo) o convertidor de nivel. Medir con multímetro antes de conectar.
- Los motores se alimentan de la batería, nunca de la Orin ni de la ESP32.

## Software
- Firmware: `robot_motores/robot_motores.ino` (v3: órdenes firmadas, con la firma en
  `robot_motores/firma_hmac.h`; como el v2, devuelve el número de cada orden, informa la señal WiFi y se
  puede cargar por WiFi). El original quedó intacto en `VBLDCDISTANCIA_original.ino`.
- Instalar herramientas (una vez, con internet): `./instalar_arduino.sh`
- Cargar el firmware:
  - la primera vez, por cable: `./cargar_esp32.sh` (para el servicio de motores con sudo mientras carga).
    Si faltan, crea en robot.conf `ESP_CLAVE_ORDENES` (firma de las órdenes) y `OTA_CLAVE` (carga por
    WiFi), y genera `robot_motores/red_config.h` con la red y las claves (solo lo lee tu usuario; no
    editarlo a mano ni copiarlo a otro lado);
  - después, por WiFi: `./cargar_esp32.sh wifi` (con el robot detenido; sin cable ni sudo; la placa pide
    `OTA_CLAVE`);
  - solo compilar: `./cargar_esp32.sh compilar`.
- Revisar: `calibration` (debe decir «firmware v3» y «órdenes firmadas») · medir el enlace:
  `prueba_enlace 30` · manejar: el panel (W A S D en MAPEAR), por `http://IP-del-robot:6080`.
- Probar sin la placa: `python3 probar_puente.py` (levanta `simulador_esp32.py` y un servidor de prueba en
  el puerto 6396, con y sin firma: 36 pruebas; no toca el servicio real) y `python3 probar_firma.py` (la
  firma en C del firmware contra la de Python: 199 casos).
- Cambiar la clave de las órdenes: borrar `ESP_CLAVE_ORDENES` de robot.conf, `./cargar_esp32.sh` (crea una
  nueva y la carga) y reiniciar el servicio de motores. Con claves distintas en la Orin y en la placa,
  la ESP32 no obedece (calibration lo dice: «firma mala»).
- Seguridad: soltar tecla → STOP; la Orin frena si no recibe teclas en 0.35 s y repite el STOP hasta que
  la ESP32 lo confirma; con el enlace lento limita la velocidad al 30 % y con el enlace caído no deja
  mover; la ESP32 frena sola si no recibe nada en 0.5 s o si pierde la WiFi.
- Primera prueba: **ruedas en el aire**, velocidad baja.
