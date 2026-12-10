// =====================================================================
//  ROBOT DELIVERY · ESP32-S3 UNO · control de motores BLDC (ZS-X11H)
//  Basado en VBLDCDISTANCIA.ino (lógica de PID, kickstart, frenado, Hall e IMU intacta).
//  La ESP32 tiene su propia batería y la Orin la suya: se comunican por WiFi.
//  La ESP32 se une a la WiFi que diga red_config.h (generado por cargar_esp32.sh desde
//  ~/.config/robot_delivery/robot.conf): la del lugar (ESP_RED_SSID, p. ej. WIFICUN_ADMIN) o el
//  hotspot de la Orin, y recibe órdenes por UDP (puerto 4210).
//  Solo obedece a la Orin:
//   - Firmware v3 con RED_CLAVE_ORDENES (red compartida): cada orden llega FIRMADA (HMAC-SHA256
//     con una clave que solo tienen la Orin y esta placa) y con un número mayor que el anterior,
//     desde cualquier IP. Una orden sin firma, con firma mala o repetida (grabada y reenviada)
//     no se obedece. Sin firma solo se atienden PING, STATUS y STOP (frenar nunca es peligroso),
//     y esas no cuentan para la parada de seguridad. Las respuestas por WiFi también van firmadas.
//   - Sin clave: la puerta de enlace (su hotspot, 10.42.0.1) y, si red_config.h define
//     RED_ORIN_IP (router dedicado), también esa IP.
//  También acepta las mismas órdenes por cable USB (Serial = USB nativo, Serial0 = CH341), y desde
//  el 2026-12-09 ese es el enlace del robot: USB con aislamiento galvánico (ADuM3160), sin WiFi.
//  Lo que llega por cable es de confianza (no se firma). Con las órdenes por cable, perder la WiFi
//  no frena: la WiFi queda para la carga por OTA. STATUS dice por dónde llegan ("tr").
//
//  CONFIABILIDAD / SEGURIDAD
//   - Parada de seguridad: si no llega NINGUNA orden en WATCHDOG_MS mientras se mueve, frena.
//   - Si se pierde la WiFi y las órdenes venían por WiFi, frena al instante y se reconecta sola.
//   - WiFi sin ahorro de energía (menos retraso) y potencia de transmisión máxima.
//   - MOVE lleva un número de orden: si llega repetido (reintento de la Orin), no se repite.
//   - Firmware v2: devuelve el número de cada orden (la Orin mide la ida y vuelta de cada
//     una) e informa la señal WiFi. Se puede cargar por WiFi (OTA, puerto 3232, con clave),
//     pero SOLO con el robot detenido: en movimiento no se atiende la carga.
//  Requiere el core "esp32" de Arduino 3.x o superior.
//
//  Protocolo (una orden por línea o por paquete UDP). Al final de cualquier orden puede ir un
//  número "s<n>" (p. ej. "STATUS s812"): la respuesta lo devuelve (en STATUS, como "seq").
//  Firma (v3 con clave): "<orden> s<n> f<16 hex>", con la firma = primeros 8 bytes de
//  HMAC-SHA256(clave, "O <sesión> <orden> s<n>"); la sesión (16 hex) la elige la placa al azar
//  en cada arranque y va en PONG ("ses=... ult=<último n aceptado>") y en STATUS. Cada respuesta
//  por WiFi termina en " f<16 hex>" = HMAC-SHA256(clave, "R <sesión> <respuesta>"). Rechazos:
//  "ERR FIRMA ses=<sesión> ult=<n>" y "ERR NUMERO ses=<sesión> ult=<n>" (el n no era mayor).
//    CTRL <FWD|REV|LEFT|RIGHT|ROTL|ROTR|STOP> <vel 0-100>   movimiento continuo (repetir < 0.5 s)
//         LEFT/RIGHT giran en arco avanzando (una rueda a 1/3); ROTL/ROTR giran en el sitio
//         (una rueda atrás y la otra adelante; STATUS lo anuncia con "rot":1). Una dirección
//         desconocida FRENA (no deja seguir el movimiento anterior).
//    MOVE <cm con signo> [vel] [id]               avanza (+) o retrocede (-) esa distancia
//    STOP                                         frena ya
//    PING                                         -> PONG robot_motores v3 [ses=.. ult=..] [s<n>] (la Orin la busca así)
//    STATUS                                       -> una línea JSON con todo el estado (+ "seq":"s<n>")
//    RESET | IMU | SYNC | INVYAW                  odometría a 0 | calibrar IMU | alternar sync | invertir yaw
//  Respuestas: "OK ...", "ERR ...", JSON, y eventos "EV FIN_MOVE" / "EV WATCHDOG" /
//  "EV SIN_WIFI" / "READY".
// =====================================================================
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <Wire.h>
#include "driver/gpio.h"
#include "esp_random.h"
#include "firma_hmac.h"   // HMAC-SHA256 propio (probado contra Python: esp32/probar_firma.py)
#include "red_config.h"   // RED_SSID, RED_CLAVE, RED_OTA_CLAVE [, RED_ORIN_IP, RED_CLAVE_ORDENES] (cargar_esp32.sh)
#ifndef RED_OTA_CLAVE
#define RED_OTA_CLAVE RED_CLAVE
#endif
#ifndef RED_ORIN_IP
#define RED_ORIN_IP ""        // vacío = la Orin es la puerta de enlace (su propio hotspot)
#endif
#ifndef RED_CLAVE_ORDENES
#define RED_CLAVE_ORDENES ""  // vacío = órdenes sin firma (solo en la red propia de la Orin)
#endif
const char* FW_VERSION = "v3";


// --- Asignación de Pines para ESP32-S3 UNO ---
const int PIN_PWM_IZQ = 4;
const int PIN_DIR_IZQ = 5;

const int PIN_PWM_DER = 6;
const int PIN_DIR_DER = 7;

// Pines de los 3 Sensores Hall - Motor Izquierdo
const int PIN_HALL_IZQ_A = 8;
const int PIN_HALL_IZQ_B = 9;
const int PIN_HALL_IZQ_C = 10;

// Pines de los 3 Sensores Hall - Motor Derecho
const int PIN_HALL_DER_A = 11;
const int PIN_HALL_DER_B = 12;
const int PIN_HALL_DER_C = 13;

// Pines I2C confirmados para el MPU6050 (IO1 e IO2)
const int PIN_I2C_SDA = 1;
const int PIN_I2C_SCL = 2;
const uint8_t MPU_ADDR = 0x68;

// --- Configuración PWM (12 Bits) ---
const int FREQ = 5000;          // 5 kHz compatible con drivers ZS-X11H sin filtro RC
const int RESOLUTION = 12;      // 0 a 4095 niveles
const int PWM_MAX_LIMIT = 744;  // Límite seguro de voltaje (~0.60 V). 2026-12-10: era 620 (0.50 V); lo subió el usuario

// --- IMPULSO DE ARRANQUE (KICKSTART) ---
const int PWM_KICKSTART = 330;                 // Impulso base inicial para romper fricción
const unsigned long TIEMPO_KICKSTART_MS = 95;  // Ventana corta para no saturar el PID

// --- ARRANQUE SOSTENIDO DE RESCATE (2026-12-10) ---
// Si una rueda tiene potencia pero sus Hall no cuentan en T_RUEDA_QUIETA_MS (no venció la inercia),
// la potencia sube de PWM_RESCATE_INICIAL a PWM_RESCATE_MAX en T_RAMPA_RESCATE_MS y SE MANTIENE hasta
// que los Hall cuentan; entonces vuelve a la potencia pedida. Si en T_MAX_RESCATE_MS no se movió,
// descansa T_DESCANSO_RESCATE_MS (una rueda trabada no queda empujando sin parar) y reintenta.
// Medido el 2026-12-10 (placa nueva, ruedas en el aire): la rueda izquierda no arranca desde quieta
// con 500 pero sí con 558 y 620 sostenidos; con impulsos cortos (150–200 ms) a veces no arranca ni
// con 620 (el ZS-X11H sube la potencia de a poco). Ya girando sigue con 217.
const int PWM_RESCATE_INICIAL = 450;
const int PWM_RESCATE_MAX = PWM_MAX_LIMIT;           // 744 = 0.6 V, el tope que fijó el usuario
const unsigned long T_RUEDA_QUIETA_MS = 200;         // potencia sin pulsos Hall antes de rescatar
const unsigned long T_RAMPA_RESCATE_MS = 300;
const unsigned long T_MAX_RESCATE_MS = 1000;
const unsigned long T_DESCANSO_RESCATE_MS = 300;   // con la rueda en 0 (ver el lazo de control)
// Regla del usuario: el PWM de la ESP32 NUNCA da más de 0.6 V (744 de 4095 a 3.3 V = 0.5996 V).
static_assert(PWM_MAX_LIMIT <= 744, "PWM_MAX_LIMIT pasa de 0.6 V");
static_assert(PWM_KICKSTART <= PWM_MAX_LIMIT && PWM_RESCATE_MAX <= PWM_MAX_LIMIT &&
              PWM_RESCATE_INICIAL <= PWM_RESCATE_MAX, "un impulso pasa del tope de 0.6 V");

// Orientación Física de los Motores
// 2026-12-03: invertidos (W iba hacia atrás). Antes: IZQ=HIGH, DER=LOW.
// 2026-12-10: placa nueva (USB CH340): todo iba al revés (W atrás, A a la derecha) → otra vez IZQ=HIGH, DER=LOW.
// Placa anterior: IZQ=LOW, DER=HIGH (respaldo robot_motores.ino.bak-2026-12-10).
const bool DIR_IZQ_AVANZAR = HIGH;
const bool DIR_DER_AVANZAR = LOW;

// Corrección de montaje en espejo de sensores Hall
// 2026-12-03: invertidos junto con la dirección para que avanzar siga contando positivo.
// 2026-12-10: placa nueva: con la dirección ya bien, FWD contaba -12/-14 → invertidos los dos.
// Placa anterior: IZQ=true, DER=false.
const bool INVERTIR_HALL_IZQ = false;
const bool INVERTIR_HALL_DER = true;

// --- CONFIGURACIÓN DE AVANCE/RETROCESO POR DISTANCIA (EN CENTÍMETROS) ---
const float PULSOS_POR_CM = 2.09;
const int PWM_MIN_MOVIMIENTO = 210;     // Suficiente margen para que el PID siga corrigiendo al frenar
const long ZONA_FRENADO_PULSOS = 45;    // Desacelera ~21 cm antes de la meta

// Parámetros del freno activo suave (evita coletazo final)
const int PWM_FRENO_ACTIVO = 135;
const int TIEMPO_FRENO_MS = 30;

bool modoDistanciaActivo = false;
long pulsosObjetivo = 0;
float distanciaObjetivoCm = 0.0;
int pwmCruceroDistancia = 0;

// --- PARÁMETROS DEL CONTROLADOR DE RUMBO (PID MPU6050 + ODOMETRÍA DIFERENCIAL) ---
bool invertirCorreccionYaw = true;

float KP_YAW = 14.00;           // Autoridad proporcional sobre ángulo IMU
float KI_YAW = 2.00;            // Elimina error estacionario
float KD_YAW = 1.40;            // Amortigua oscilaciones
float KP_ODO_SYNC = 1.80;       // Refuerzo por diferencia de pulsos Hall (Der - Izq) en línea recta

const float MAX_INTEGRAL_YAW = 50.0;
const int MAX_AJUSTE_PWM = 280;

bool syncHabilitada = true;
String estadoSyncTexto = "En espera";

float errorYawIntegral = 0.0;
int ajustePwmAplicado = 0;
long odoRefInicioRectaIzq = 0;
long odoRefInicioRectaDer = 0;

// --- VARIABLES DEL GIROSCOPIO MPU6050 ---
bool mpuConectado = false;
float gyroZOffset = 0.0;
float yawActual = 0.0;
float yawObjetivo = 0.0;
float velAngularZ = 0.0;
unsigned long ultimoTiempoImuUs = 0;
unsigned long ultimoIntentoImuMs = 0;
// Recuperar la IMU sin frenar el loop: antes, con la IMU sin responder, cada 2 s se reintentaba con
// delay(100) + 8 × delay(80) y una calibración de 300 × 2 ms: el loop quedaba tomado ~0.75–1.5 s,
// la cola UDP (6 paquetes) se llenaba y las órdenes llegaban tarde o se perdían (medido el 4-dic:
// p95 752 ms y 6.6 % de pérdida con el ping de la WiFi limpio). Ahora: una sola consulta corta cada
// 2 s y la calibración se hace de a una muestra por vuelta del loop.
const uint16_t I2C_TIMEOUT_MS = 5;
const int MUESTRAS_CALIB_IMU = 300;
bool imuCalibrando = false;
unsigned long imuCalibDesdeMs = 0, imuUltimaMuestraMs = 0;
long imuSumaZ = 0;
int imuMuestras = 0, imuLecturas = 0, imuFallos = 0;
unsigned long tiempoEnStopMs = 0;


// --- TABLA DE DECODIFICACIÓN DE 6 ESTADOS HALL (GRAY CODE) ---
const int8_t HALL_TRANSITION_TABLE[8][8] = {
  { 0,  0,  0,  0,  0,  0,  0,  0},
  { 0,  0,  0, -1,  0, +1,  0,  0},
  { 0,  0,  0, +1,  0,  0, -1,  0},
  { 0, +1, -1,  0,  0,  0,  0,  0},
  { 0,  0,  0,  0,  0, -1, +1,  0},
  { 0, -1,  0,  0, +1,  0,  0,  0},
  { 0,  0, +1,  0, -1,  0,  0,  0},
  { 0,  0,  0,  0,  0,  0,  0,  0}
};

// --- VARIABLES DE ODOMETRÍA Y PERIODO ENTRE PULSOS ---
volatile uint8_t estadoHallIzq = 0;
volatile uint8_t estadoHallDer = 0;

volatile long odometriaNetaIzq = 0;
volatile long odometriaNetaDer = 0;

volatile int8_t ultimoSentidoIzq = 0;
volatile int8_t ultimoSentidoDer = 0;

volatile unsigned long ultimoTiempoUsIzq = 0;
volatile unsigned long ultimoTiempoUsDer = 0;
volatile unsigned long periodoPulsoUsIzq = 0;
volatile unsigned long periodoPulsoUsDer = 0;

const unsigned long FILTRO_RUIDO_US = 150;
const unsigned long TIMEOUT_QUIETO_US = 90000;

float frecActualIzq = 0.0;
float frecActualDer = 0.0;
const float ALPHA_FILTRO = 0.45;

unsigned long ultimoCalculoMs = 0;
const unsigned long INTERVALO_CONTROL_MS = 20;

String modoActual = "STOP";
int pwmBaseIzq = 0;
int pwmBaseDer = 0;
int pwmActualIzq = 0;
int pwmActualDer = 0;
bool dirActualIzq = DIR_IZQ_AVANZAR;
bool dirActualDer = DIR_DER_AVANZAR;

unsigned long finKickstartMs = 0;

// Estado del arranque de rescate de una rueda (ver PWM_RESCATE_INICIAL)
struct Rescate {
  unsigned long quietaDesdeMs;    // 0 = no se está contando
  unsigned long inicioMs;         // 0 = no está rescatando
  unsigned long descansoHastaMs;
  unsigned long total;            // rescates empezados desde que arrancó la placa (va en STATUS)
};
Rescate rescateIzq = {0, 0, 0, 0};
Rescate rescateDer = {0, 0, 0, 0};

void reiniciarRescate(Rescate& r) {
  r.quietaDesdeMs = 0;
  r.inicioMs = 0;
  r.descansoHastaMs = 0;
}

// PWM mínimo que debe recibir la rueda ahora (0 = sin rescate). La llama el lazo de control cada 20 ms.
int impulsoRescate(Rescate& r, int pwmBase, float frec, unsigned long ahora) {
  if (pwmBase <= 0 || ahora < finKickstartMs || frec > 0.0) {   // sin potencia, en el kickstart o ya gira
    reiniciarRescate(r);
    return 0;
  }
  if (r.inicioMs) {                                // rescatando: rampa y luego se mantiene en el tope
    unsigned long t = ahora - r.inicioMs;
    if (t >= T_MAX_RESCATE_MS) {                   // no se movió: descansa antes de reintentar
      r.inicioMs = 0;
      r.quietaDesdeMs = 0;
      r.descansoHastaMs = ahora + T_DESCANSO_RESCATE_MS;
      return 0;
    }
    long pwm = PWM_RESCATE_INICIAL +
               (long)(PWM_RESCATE_MAX - PWM_RESCATE_INICIAL) * (long)min(t, T_RAMPA_RESCATE_MS) / (long)T_RAMPA_RESCATE_MS;
    return constrain(max((int)pwm, pwmBase), 0, PWM_RESCATE_MAX);
  }
  if (ahora < r.descansoHastaMs) return 0;
  if (r.quietaDesdeMs == 0) {
    r.quietaDesdeMs = ahora;
    return 0;
  }
  if (ahora - r.quietaDesdeMs < T_RUEDA_QUIETA_MS) return 0;
  r.inicioMs = ahora;
  r.total++;
  return constrain(max(PWM_RESCATE_INICIAL, pwmBase), 0, PWM_RESCATE_MAX);
}

// --- LECTURA RÁPIDA DE ESTADO DE LOS 3 PINES ---
inline uint8_t leerEstadoHallIzq() {
  uint8_t a = gpio_get_level((gpio_num_t)PIN_HALL_IZQ_A);
  uint8_t b = gpio_get_level((gpio_num_t)PIN_HALL_IZQ_B);
  uint8_t c = gpio_get_level((gpio_num_t)PIN_HALL_IZQ_C);
  return (a << 2) | (b << 1) | c;
}

inline uint8_t leerEstadoHallDer() {
  uint8_t a = gpio_get_level((gpio_num_t)PIN_HALL_DER_A);
  uint8_t b = gpio_get_level((gpio_num_t)PIN_HALL_DER_B);
  uint8_t c = gpio_get_level((gpio_num_t)PIN_HALL_DER_C);
  return (a << 2) | (b << 1) | c;
}

// --- RUTINAS DE INTERRUPCIÓN (ISR) ---
void IRAM_ATTR isrHallIzq() {
  unsigned long ahora = micros();
  unsigned long dt = ahora - ultimoTiempoUsIzq;
  if (dt < FILTRO_RUIDO_US) return;

  uint8_t nuevoEstado = leerEstadoHallIzq();
  int8_t paso = HALL_TRANSITION_TABLE[estadoHallIzq][nuevoEstado];

  if (paso != 0) {
    if (INVERTIR_HALL_IZQ) paso = -paso;
    odometriaNetaIzq += paso;
    ultimoSentidoIzq = paso;
    periodoPulsoUsIzq = dt;
    ultimoTiempoUsIzq = ahora;
  }
  estadoHallIzq = nuevoEstado;
}

void IRAM_ATTR isrHallDer() {
  unsigned long ahora = micros();
  unsigned long dt = ahora - ultimoTiempoUsDer;
  if (dt < FILTRO_RUIDO_US) return;

  uint8_t nuevoEstado = leerEstadoHallDer();
  int8_t paso = HALL_TRANSITION_TABLE[estadoHallDer][nuevoEstado];

  if (paso != 0) {
    if (INVERTIR_HALL_DER) paso = -paso;
    odometriaNetaDer += paso;
    ultimoSentidoDer = paso;
    periodoPulsoUsDer = dt;
    ultimoTiempoUsDer = ahora;
  }
  estadoHallDer = nuevoEstado;
}

// --- DESTRABE DE BUS I2C Y CALIBRACIÓN DEL MPU6050 ---
void destrabarBusI2C() {
  pinMode(PIN_I2C_SDA, INPUT_PULLUP);
  pinMode(PIN_I2C_SCL, OUTPUT);
  for (int i = 0; i < 10; i++) {
    digitalWrite(PIN_I2C_SCL, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_I2C_SCL, LOW);
    delayMicroseconds(10);
  }
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(10);
}

void reiniciarBusI2C() {
  Wire.end();                 // soltar los pines para poder destrabar el bus a mano
  destrabarBusI2C();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(I2C_TIMEOUT_MS);   // un bus colgado no puede tomar el loop
}

void configurarMPU6050() {
  Wire.beginTransmission(MPU_ADDR);   // despertar
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR);   // filtro pasa-bajos digital (DLPF ~20 Hz)
  Wire.write(0x1A);
  Wire.write(0x04);
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR);   // escala ±500 °/s
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission(true);
}

bool leerGiroZ(int16_t &rawZ) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true) != 2) return false;
  rawZ = (Wire.read() << 8) | Wire.read();
  return true;
}

// Con bloqueo (~1 s): solo al encender y con la orden IMU (la pide la calibración, robot en STOP).
void iniciarYCalibrarMPU6050() {
  imuCalibrando = false;
  reiniciarBusI2C();
  delay(100);

  mpuConectado = false;
  for (int intento = 0; intento < 8; intento++) {
    Wire.beginTransmission(MPU_ADDR);
    if (Wire.endTransmission() == 0) {
      mpuConectado = true;
      break;
    }
    delay(80);
  }

  if (!mpuConectado) {
    return;
  }

  configurarMPU6050();
  delay(100);

  // Calibración en reposo
  long sumaZ = 0;
  int muestrasValidas = 0;
  for (int i = 0; i < 300; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47);
    if (Wire.endTransmission(false) == 0) {
      if (Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true) == 2) {
        int16_t rawZ = (Wire.read() << 8) | Wire.read();
        sumaZ += rawZ;
        muestrasValidas++;
      }
    }
    delay(2);
  }

  if (muestrasValidas > 0) {
    gyroZOffset = (float)sumaZ / (float)muestrasValidas;
  }

  yawActual = 0.0;
  yawObjetivo = 0.0;
  errorYawIntegral = 0.0;
  imuFallos = 0;
  ultimoTiempoImuUs = micros();
}

// Sin bloqueo: busca la IMU con una consulta corta cada 2 s y, si aparece, la calibra de a una
// muestra cada 2 ms (300 muestras ≈ 0.7 s) mientras el robot sigue en STOP.
void recuperarImuSinBloquear() {
  unsigned long ahora = millis();
  if (modoActual != "STOP") {          // moviéndose no se calibra: se retoma al frenar
    imuCalibrando = false;
    return;
  }
  if (!imuCalibrando) {
    if (ahora - ultimoIntentoImuMs < 2000) return;
    ultimoIntentoImuMs = ahora;
    reiniciarBusI2C();
    Wire.beginTransmission(MPU_ADDR);
    if (Wire.endTransmission() != 0) return;   // sigue sin responder: otra vez en 2 s
    configurarMPU6050();
    imuCalibrando = true;
    imuCalibDesdeMs = ahora + 100;   // que el filtro se asiente
    imuUltimaMuestraMs = 0;
    imuSumaZ = 0;
    imuMuestras = 0;
    imuLecturas = 0;
    return;
  }
  if (ahora < imuCalibDesdeMs || ahora - imuUltimaMuestraMs < 2) return;
  imuUltimaMuestraMs = ahora;
  int16_t rawZ;
  imuLecturas++;
  if (leerGiroZ(rawZ)) {
    imuSumaZ += rawZ;
    imuMuestras++;
  }
  if (imuLecturas < MUESTRAS_CALIB_IMU) return;
  imuCalibrando = false;
  if (imuMuestras < MUESTRAS_CALIB_IMU / 2) return;   // respondió mal: se reintenta en 2 s
  gyroZOffset = (float)imuSumaZ / (float)imuMuestras;
  yawActual = 0.0;
  yawObjetivo = 0.0;
  errorYawIntegral = 0.0;
  imuFallos = 0;
  ultimoTiempoImuUs = micros();
  mpuConectado = true;
}

void actualizarYawMPU6050() {
  if (!mpuConectado) {
    recuperarImuSinBloquear();
    return;
  }

  unsigned long ahoraUs = micros();
  float dt = (ahoraUs - ultimoTiempoImuUs) / 1000000.0;
  if (dt < 0.005) return;
  ultimoTiempoImuUs = ahoraUs;

  int16_t rawZ;
  if (!leerGiroZ(rawZ)) {
    if (++imuFallos >= 40) {           // ~0.2 s sin respuesta: se da por perdida y se busca de nuevo
      mpuConectado = false;
      ultimoIntentoImuMs = millis();
    }
    return;
  }
  imuFallos = 0;
  {
    // Auto-ajuste lento de deriva térmica cuando el vehículo está detenido y quieto
    if (modoActual == "STOP" && frecActualIzq == 0.0 && frecActualDer == 0.0) {
      if (millis() - tiempoEnStopMs > 1500) {
        gyroZOffset = (0.995 * gyroZOffset) + (0.005 * (float)rawZ);
        velAngularZ = 0.0;
        return;
      }
    }

    float tasaZ = ((float)rawZ - gyroZOffset) / 65.5;

    if (abs(tasaZ) < 0.25) {
      tasaZ = 0.0;
    }

    velAngularZ = tasaZ;
    yawActual += velAngularZ * dt;
  }
}


// --- CONTROL DIRECTO DE MOTORES ---
void setMotoresDirecto(int pctIzq, bool dirIzq, int pctDer, bool dirDer, String nuevoModo) {
  if (nuevoModo == "STOP" || (pctIzq == 0 && pctDer == 0)) {
    if (modoActual != "STOP") {
      tiempoEnStopMs = millis();
    }
    modoActual = "STOP";
    modoDistanciaActivo = false;
    pwmBaseIzq = 0;
    pwmBaseDer = 0;
    pwmActualIzq = 0;
    pwmActualDer = 0;
    finKickstartMs = 0;
    reiniciarRescate(rescateIzq);
    reiniciarRescate(rescateDer);
    errorYawIntegral = 0.0;
    ajustePwmAplicado = 0;
    ledcWrite(PIN_PWM_IZQ, 0);
    ledcWrite(PIN_PWM_DER, 0);
    return;
  }

  int targetIzq = map(pctIzq, 0, 100, 0, PWM_MAX_LIMIT);
  int targetDer = map(pctDer, 0, 100, 0, PWM_MAX_LIMIT);

  if ((dirIzq != dirActualIzq && pwmActualIzq > 0) || (dirDer != dirActualDer && pwmActualDer > 0)) {
    while (pwmActualIzq > 0 || pwmActualDer > 0) {
      pwmActualIzq = max(0, pwmActualIzq - 30);
      pwmActualDer = max(0, pwmActualDer - 30);
      ledcWrite(PIN_PWM_IZQ, pwmActualIzq);
      ledcWrite(PIN_PWM_DER, pwmActualDer);
      delay(3);
    }
    delay(25);
  }

  // Fijar rumbo objetivo y referencia de odometría al iniciar cualquier tramo nuevo
  if (modoActual == "STOP" || nuevoModo != modoActual) {
    yawObjetivo = yawActual;
    errorYawIntegral = 0.0;
    ajustePwmAplicado = 0;

    noInterrupts();
    odoRefInicioRectaIzq = odometriaNetaIzq;
    odoRefInicioRectaDer = odometriaNetaDer;
    interrupts();

    // Ventana breve de kickstart SOLO si ambas ruedas estaban quietas
    if (frecActualIzq == 0.0 && frecActualDer == 0.0) {
      finKickstartMs = millis() + TIEMPO_KICKSTART_MS;
    }
  }

  modoActual = nuevoModo;

  digitalWrite(PIN_DIR_IZQ, dirIzq ? HIGH : LOW);
  digitalWrite(PIN_DIR_DER, dirDer ? HIGH : LOW);
  dirActualIzq = dirIzq;
  dirActualDer = dirDer;

  pwmBaseIzq = targetIzq;
  pwmBaseDer = targetDer;

  int arranqueIzq = (millis() < finKickstartMs && targetIzq > 0) ? max(targetIzq, PWM_KICKSTART) : targetIzq;
  int arranqueDer = (millis() < finKickstartMs && targetDer > 0) ? max(targetDer, PWM_KICKSTART) : targetDer;

  pwmActualIzq = arranqueIzq;
  pwmActualDer = arranqueDer;

  ledcWrite(PIN_PWM_IZQ, pwmActualIzq);
  ledcWrite(PIN_PWM_DER, pwmActualDer);
}

// --- INICIAR DESPLAZAMIENTO POR CENTÍMETROS Y DIRECCIÓN ---
void iniciarDesplazamientoCm(float centimetros, bool haciaAdelante, int speedPct) {
  float distAbs = abs(centimetros);
  if (distAbs <= 0.0 || speedPct <= 0) return;

  noInterrupts();
  odometriaNetaIzq = 0;
  odometriaNetaDer = 0;
  odoRefInicioRectaIzq = 0;
  odoRefInicioRectaDer = 0;
  interrupts();

  distanciaObjetivoCm = haciaAdelante ? distAbs : -distAbs;
  pulsosObjetivo = lround(distAbs * PULSOS_POR_CM);
  pwmCruceroDistancia = map(speedPct, 0, 100, 0, PWM_MAX_LIMIT);
  modoDistanciaActivo = true;

  if (haciaAdelante) {
    setMotoresDirecto(speedPct, DIR_IZQ_AVANZAR, speedPct, DIR_DER_AVANZAR, "FWD");
  } else {
    setMotoresDirecto(speedPct, !DIR_IZQ_AVANZAR, speedPct, !DIR_DER_AVANZAR, "REV");
  }
}

// --- PARADA DE SEGURIDAD Y PROTOCOLO SERIE CON LA ORIN ---
const unsigned long WATCHDOG_MS = 500;
unsigned long ultimaLineaMs = 0;
const uint16_t PUERTO_UDP = 4210;
WiFiUDP udp;
bool wifiConectada = false;
bool wifiAlgunaVez = false;
unsigned long ultimoIntentoWifiMs = 0;
uint32_t reconexionesWifi = 0;   // veces que volvió a unirse a la red tras perderla
uint32_t disparosWatchdog = 0;   // veces que frenó por no recibir órdenes
int32_t canalWifi = 0;           // canal de la última conexión: al reconectar se busca primero ahí
IPAddress ipOrinFija;            // RED_ORIN_IP (red con router dedicado)
bool hayIpOrinFija = false;
bool otaIniciada = false;

// --- Órdenes firmadas (v3): en una red compartida, solo la Orin (que tiene la clave) manda ---
uint8_t claveOrdenes[64];
size_t largoClave = 0;
bool conFirma = false;           // hay clave: solo se obedecen órdenes firmadas (de cualquier IP)
char sesionEsp[17] = "0000000000000000";  // al azar en cada arranque: lo grabado antes no sirve después
uint64_t ultimoNumero = 0;       // número de la última orden firmada aceptada (cada una debe ser mayor)
uint32_t firmasMalas = 0;        // órdenes rechazadas (firma mala, sin firma o número repetido)
unsigned long ultimoRechazoMs = 0;

int valorHex(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

void iniciarFirma() {
  const char* h = RED_CLAVE_ORDENES;
  size_t n = strlen(h);
  largoClave = 0;
  if (n >= 32 && n <= 128 && n % 2 == 0) {
    for (size_t i = 0; i < n; i += 2) {
      int a = valorHex(h[i]), b = valorHex(h[i + 1]);
      if (a < 0 || b < 0) { largoClave = 0; break; }
      claveOrdenes[largoClave++] = (uint8_t)(a * 16 + b);
    }
  }
  conFirma = largoClave >= 16;
}

void nuevaSesion() {   // con la WiFi encendida esp_random() es aleatorio de verdad
  snprintf(sesionEsp, sizeof(sesionEsp), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
  ultimoNumero = 0;
}

String numeroTexto(uint64_t v) {
  char b[21];
  snprintf(b, sizeof(b), "%llu", (unsigned long long)v);
  return String(b);
}

void firmar(const String& texto, char* salida17) {
  firma_corta(claveOrdenes, largoClave, texto.c_str(), texto.length(), salida17);
}

// Respuesta por UDP: acumula lo que se imprime y lo envía a la Orin en cada fin de línea.
class RespuestaUDP : public Stream {
 public:
  IPAddress ip;
  uint16_t puerto = 0;
  String linea;
  size_t write(uint8_t c) override {
    if (c == '\n') {
      if (puerto && WiFi.status() == WL_CONNECTED) {
        if (conFirma) {   // la Orin solo cree lo que viene firmado con la misma clave
          char f[17];
          firmar("R " + String(sesionEsp) + " " + linea, f);
          linea += " f";
          linea += f;
        }
        udp.beginPacket(ip, puerto);
        udp.print(linea);
        udp.endPacket();
      }
      linea = "";
    } else if (c != '\r' && linea.length() < 1400) {
      linea += (char)c;
    }
    return 1;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
};
RespuestaUDP respUdp;   // respuesta a quien mandó el paquete (aunque no sea de confianza)
RespuestaUDP orinUdp;   // la Orin (última orden de confianza): ahí van también los eventos

Stream* puertoOrin = &Serial;
char bufUsb[96];  uint8_t lenUsb = 0;
char bufUart[96]; uint8_t lenUart = 0;

void pararMotores() {
  modoDistanciaActivo = false;
  setMotoresDirecto(0, dirActualIzq, 0, dirActualDer, "STOP");
}

String estadoJson(const String& num) {
  uint8_t rawIzq = leerEstadoHallIzq();
  uint8_t rawDer = leerEstadoHallDer();
  bool okIzq = (rawIzq != 0 && rawIzq != 7);
  bool okDer = (rawDer != 0 && rawDer != 7);
  float errYaw = yawObjetivo - yawActual;
  noInterrupts();
  long pIzq = odometriaNetaIzq;
  long pDer = odometriaNetaDer;
  interrupts();
  float distRecorridaCm = ((pIzq + pDer) / 2.0) / PULSOS_POR_CM;
  String j = "{";
  if (num.length()) j += "\"seq\":\"" + num + "\",";
  j += "\"modo\":\"" + modoActual + "\",";
  j += "\"distMode\":" + String(modoDistanciaActivo ? "true" : "false") + ",";
  j += "\"distRec\":" + String(distRecorridaCm, 1) + ",";
  j += "\"distObj\":" + String(distanciaObjetivoCm, 1) + ",";
  j += "\"frecIzq\":" + String(frecActualIzq, 1) + ",";
  j += "\"frecDer\":" + String(frecActualDer, 1) + ",";
  j += "\"odoIzq\":" + String(pIzq) + ",";
  j += "\"odoDer\":" + String(pDer) + ",";
  j += "\"pwmIzq\":" + String(pwmActualIzq) + ",";
  j += "\"pwmDer\":" + String(pwmActualDer) + ",";
  j += "\"dirIzq\":" + String(ultimoSentidoIzq) + ",";
  j += "\"dirDer\":" + String(ultimoSentidoDer) + ",";
  j += "\"okIzq\":" + String(okIzq ? "true" : "false") + ",";
  j += "\"okDer\":" + String(okDer ? "true" : "false") + ",";
  j += "\"rawIzq\":" + String(rawIzq) + ",";
  j += "\"rawDer\":" + String(rawDer) + ",";
  j += "\"imuOk\":" + String(mpuConectado ? "true" : "false") + ",";
  j += "\"yawAct\":" + String(yawActual, 1) + ",";
  j += "\"yawObj\":" + String(yawObjetivo, 1) + ",";
  j += "\"errYaw\":" + String(errYaw, 1) + ",";
  j += "\"syncOn\":" + String(syncHabilitada ? "true" : "false") + ",";
  j += "\"invYaw\":" + String(invertirCorreccionYaw ? "true" : "false") + ",";
  j += "\"syncEst\":\"" + estadoSyncTexto + "\",";
  j += "\"adjPwm\":" + String(ajustePwmAplicado) + ",";
  j += "\"impIzq\":" + String(rescateIzq.total) + ",\"impDer\":" + String(rescateDer.total) + ",";   // rescates de arranque empezados
  j += "\"fw\":\"" + String(FW_VERSION) + "\",";
  j += "\"rot\":1,";   // sabe girar en el sitio (CTRL ROTL/ROTR)
  j += "\"tr\":\"" + String(puertoOrin == &orinUdp ? "wifi" : "cable") + "\",";   // por dónde llegan las órdenes
  j += "\"rssi\":" + (wifiConectada ? String(WiFi.RSSI()) : String("null")) + ",";
  j += "\"canal\":" + (wifiConectada ? String(WiFi.channel()) : String("null")) + ",";
  j += "\"reconex\":" + String(reconexionesWifi) + ",";
  if (conFirma) {
    j += "\"firma\":1,\"ses\":\"" + String(sesionEsp) + "\",\"ult\":" + numeroTexto(ultimoNumero) + ",";
    j += "\"malas\":" + String(firmasMalas) + ",";
  }
  j += "\"wdog\":" + String(disparosWatchdog);
  j += "}";
  return j;
}

// "s<dígitos>" al final de la línea: número de orden que pone la Orin para medir la ida y
// vuelta de cada orden. Se quita de la línea y se devuelve al final de la respuesta.
String sacarNumeroOrden(String& linea) {
  int esp = linea.lastIndexOf(' ');
  if (esp < 1) return "";
  String tok = linea.substring(esp + 1);
  if (tok.length() < 2 || tok.length() > 20 || tok[0] != 's') return "";
  for (unsigned int i = 1; i < tok.length(); i++) {
    if (!isDigit(tok[i])) return "";
  }
  linea = linea.substring(0, esp);
  linea.trim();
  return tok;
}

// confiable: viene de la Orin (USB, firmada o, sin clave, de su IP). Lo que no es de confianza
// (PING, STATUS o STOP sin firma) se contesta, pero no cuenta para la parada de seguridad.
void procesarLinea(String linea, Stream* origen, bool confiable = true) {
  linea.trim();
  if (linea.length() == 0) return;
  if (confiable) {
    puertoOrin = origen;
    ultimaLineaMs = millis();
  }
  String num = sacarNumeroOrden(linea);
  String fin = "";
  if (num.length()) fin = " " + num;

  int e1 = linea.indexOf(' ');
  String cmd = (e1 < 0) ? linea : linea.substring(0, e1);
  String resto = (e1 < 0) ? "" : linea.substring(e1 + 1);
  resto.trim();
  int e2 = resto.indexOf(' ');
  String a1 = (e2 < 0) ? resto : resto.substring(0, e2);
  String a2 = (e2 < 0) ? "" : resto.substring(e2 + 1);
  a2.trim();
  cmd.toUpperCase();
  a1.toUpperCase();

  if (cmd == "PING") {
    String ses = conFirma ? " ses=" + String(sesionEsp) + " ult=" + numeroTexto(ultimoNumero) : "";
    origen->println("PONG robot_motores " + String(FW_VERSION) + ses + fin);
    return;
  }
  if (cmd == "STATUS") { origen->println(estadoJson(num)); return; }
  if (cmd == "STOP") { pararMotores(); origen->println("OK STOP" + fin); return; }

  if (cmd == "CTRL") {
    int speedPct = constrain(a2.toInt(), 0, 100);
    static int ultimaVelCtrl = -1;
    // Misma orden repetida (la Orin la reenvía para mantenerla viva): solo renueva la parada de seguridad
    if (!modoDistanciaActivo && a1 == modoActual && speedPct == ultimaVelCtrl && a1 != "STOP") {
      origen->println("OK CTRL " + a1 + " " + String(speedPct) + fin);
      return;
    }
    ultimaVelCtrl = speedPct;
    modoDistanciaActivo = false;
    if (a1 == "FWD") setMotoresDirecto(speedPct, DIR_IZQ_AVANZAR, speedPct, DIR_DER_AVANZAR, "FWD");
    else if (a1 == "REV") setMotoresDirecto(speedPct, !DIR_IZQ_AVANZAR, speedPct, !DIR_DER_AVANZAR, "REV");
    else if (a1 == "LEFT") setMotoresDirecto(speedPct / 3, DIR_IZQ_AVANZAR, speedPct, DIR_DER_AVANZAR, "LEFT");
    else if (a1 == "RIGHT") setMotoresDirecto(speedPct, DIR_IZQ_AVANZAR, speedPct / 3, DIR_DER_AVANZAR, "RIGHT");
    else if (a1 == "ROTL") setMotoresDirecto(speedPct, !DIR_IZQ_AVANZAR, speedPct, DIR_DER_AVANZAR, "ROTL");
    else if (a1 == "ROTR") setMotoresDirecto(speedPct, DIR_IZQ_AVANZAR, speedPct, !DIR_DER_AVANZAR, "ROTR");
    else if (a1 == "STOP") pararMotores();
    else { pararMotores(); origen->println("ERR CTRL direccion" + fin); return; }   // ante la duda, frena
    origen->println("OK CTRL " + a1 + " " + String(speedPct) + fin);
    return;
  }

  if (cmd == "MOVE") {
    static String ultimoIdMove = "";
    float cm = a1.toFloat();
    int e3 = a2.indexOf(' ');
    String velTxt = (e3 < 0) ? a2 : a2.substring(0, e3);
    String id = (e3 < 0) ? "" : a2.substring(e3 + 1);
    id.trim();
    int speedPct = (velTxt.length() > 0) ? constrain(velTxt.toInt(), 1, 100) : 45;
    if (cm == 0.0) { origen->println("ERR MOVE cm" + fin); return; }
    if (id.length() == 0 || id != ultimoIdMove) {   // un reintento con el mismo id no se repite
      ultimoIdMove = id;
      iniciarDesplazamientoCm(abs(cm), cm > 0.0, speedPct);
    }
    origen->println("OK MOVE " + String(cm, 1) + " " + String(speedPct) + (id.length() ? " " + id : "") + fin);
    return;
  }

  if (cmd == "RESET") {
    noInterrupts();
    odometriaNetaIzq = 0; odometriaNetaDer = 0;
    odoRefInicioRectaIzq = 0; odoRefInicioRectaDer = 0;
    interrupts();
    distanciaObjetivoCm = 0.0;
    origen->println("OK RESET" + fin);
    return;
  }

  if (cmd == "IMU") {
    if (modoActual == "STOP") iniciarYCalibrarMPU6050();
    else { yawActual = 0.0; yawObjetivo = 0.0; errorYawIntegral = 0.0; }
    origen->println(String(mpuConectado ? "OK IMU" : "ERR IMU sin MPU6050") + fin);
    return;
  }

  if (cmd == "SYNC" || cmd == "INVYAW") {
    if (cmd == "SYNC") syncHabilitada = !syncHabilitada;
    else invertirCorreccionYaw = !invertirCorreccionYaw;
    yawObjetivo = yawActual;
    errorYawIntegral = 0.0;
    ajustePwmAplicado = 0;
    noInterrupts();
    odoRefInicioRectaIzq = odometriaNetaIzq;
    odoRefInicioRectaDer = odometriaNetaDer;
    interrupts();
    origen->println("OK " + cmd + " " + String(cmd == "SYNC" ? syncHabilitada : invertirCorreccionYaw) + fin);
    return;
  }

  // Compatibilidad con el monitor serie original: un número = centímetros al 45 %
  float cm = linea.toFloat();
  if (cm != 0.0) {
    iniciarDesplazamientoCm(abs(cm), cm > 0.0, 45);
    origen->println("OK MOVE " + String(cm, 1) + " 45" + fin);
    return;
  }
  origen->println("ERR orden desconocida: " + cmd + fin);
}

// Lectura sin bloqueo (readStringUntil se quedaba esperando hasta 1 s)
void leerPuerto(Stream& s, char* buf, uint8_t& len) {
  while (s.available() > 0) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) { buf[len] = 0; procesarLinea(String(buf), &s); len = 0; }
    } else if (len < 95) {
      buf[len++] = c;
    } else {
      len = 0;  // línea demasiado larga: se descarta
    }
  }
}

void iniciarWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                 // sin ahorro de energía: menos retraso
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);       // red grande con varios puntos de acceso:
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);   // se une al que se oye más fuerte
  WiFi.begin(RED_SSID, RED_CLAVE);      // no bloquea: el setup sigue
  WiFi.setTxPower(WIFI_POWER_19_5dBm);  // potencia máxima
  ultimoIntentoWifiMs = millis();
}

// Con clave. 1 = la línea trae "s<n> f<firma>" válidos y un número nuevo (queda sin la firma),
// 0 = no trae firma, -1 = la firma no sirve, -2 = el número no es mayor que el último aceptado
// (una orden grabada y reenviada, o atrasada).
int revisarFirma(String& linea) {
  int esp = linea.lastIndexOf(' ');
  if (esp < 1 || (int)linea.length() - esp - 1 != 17 || linea[esp + 1] != 'f') return 0;
  String cuerpo = linea.substring(0, esp);
  char calculada[17];
  firmar("O " + String(sesionEsp) + " " + cuerpo, calculada);
  if (!firmas_iguales(linea.c_str() + esp + 2, calculada)) return -1;
  int esp2 = cuerpo.lastIndexOf(' ');
  if (esp2 < 1 || cuerpo[esp2 + 1] != 's') return -1;
  uint64_t n = strtoull(cuerpo.c_str() + esp2 + 2, nullptr, 10);
  if (n <= ultimoNumero) return -2;
  ultimoNumero = n;
  linea = cuerpo;
  return 1;
}

bool ordenLibre(const String& linea) {   // sin firma se contesta, pero no es de confianza
  int e = linea.indexOf(' ');
  String cmd = (e < 0) ? linea : linea.substring(0, e);
  cmd.toUpperCase();
  return cmd == "PING" || cmd == "STATUS" || cmd == "STOP";
}

void leerUdp() {
  int tam = udp.parsePacket();
  int paquetes = 0;
  while (tam > 0 && paquetes++ < 8) {   // como mucho 8 por vuelta: una inundación no frena el control
    char buf[256];
    int n = udp.read(buf, sizeof(buf) - 1);
    buf[max(n, 0)] = 0;
    IPAddress de = udp.remoteIP();
    uint16_t puerto = udp.remotePort();
    // Sin clave: solo la Orin, por IP (la puerta de enlace de su hotspot o RED_ORIN_IP; se aceptan
    // las dos para poder cargar el firmware nuevo antes de cambiar de red).
    // Con clave: de cualquier IP, pero solo lo firmado es de confianza.
    bool ipOrin = (de == WiFi.gatewayIP() || (hayIpOrinFija && de == ipOrinFija));
    if (n > 0 && (conFirma || ipOrin)) {
      respUdp.ip = de;
      respUdp.puerto = puerto;
      String paquete = String(buf);
      int ini = 0;
      while (ini < (int)paquete.length()) {   // un paquete puede traer varias líneas
        int fin = paquete.indexOf('\n', ini);
        if (fin < 0) fin = paquete.length();
        String linea = paquete.substring(ini, fin);
        ini = fin + 1;
        linea.trim();
        if (linea.length() == 0) continue;
        int r = conFirma ? revisarFirma(linea) : 1;
        if (r == 1) {
          orinUdp.ip = de;
          orinUdp.puerto = puerto;
          procesarLinea(linea, &orinUdp, true);
        } else if (r == 0 && ordenLibre(linea)) {
          procesarLinea(linea, &respUdp, false);
        } else {
          firmasMalas++;
          if (millis() - ultimoRechazoMs >= 100) {   // como mucho 10 avisos por segundo
            ultimoRechazoMs = millis();
            respUdp.println(String(r == -2 ? "ERR NUMERO" : "ERR FIRMA") + " ses=" + String(sesionEsp) +
                            " ult=" + numeroTexto(ultimoNumero));
          }
        }
      }
    }
    tam = udp.parsePacket();
  }
}

// Carga de firmware por WiFi (ArduinoOTA, puerto 3232, con clave). loop() solo la atiende con
// el robot detenido; al empezar una carga se frenan los motores igual, por si acaso.
void iniciarOTA() {
  ArduinoOTA.setHostname("robot-motores");
  ArduinoOTA.setPassword(RED_OTA_CLAVE);
  ArduinoOTA.setMdnsEnabled(false);
  ArduinoOTA.onStart([]() { pararMotores(); puertoOrin->println("EV OTA_INICIO"); });
  ArduinoOTA.onEnd([]() { Serial.println("EV OTA_FIN"); });
  ArduinoOTA.onError([](ota_error_t e) { Serial.println("ERR OTA " + String((int)e)); });
  ArduinoOTA.begin();
  otaIniciada = true;
}

void vigilarWifi() {
  bool ahora = (WiFi.status() == WL_CONNECTED);
  if (ahora && !wifiConectada) {
    wifiConectada = true;
    if (wifiAlgunaVez) reconexionesWifi++;
    wifiAlgunaVez = true;
    canalWifi = WiFi.channel();
    udp.begin(PUERTO_UDP);
    if (!otaIniciada) iniciarOTA();
    Serial.println("WIFI conectada " + WiFi.localIP().toString() + " canal " + String(canalWifi) +
                   " RSSI " + String(WiFi.RSSI()) + " dBm");
  } else if (!ahora && wifiConectada) {
    wifiConectada = false;
    // Sin enlace con la Orin: frenar YA. Si las órdenes llegan por el cable (USB aislado), la
    // WiFi solo sirve para la carga por OTA: perderla no corta nada (el watchdog sigue igual).
    if (modoActual != "STOP" && puertoOrin == &orinUdp) pararMotores();
    Serial.println("EV SIN_WIFI");
  }
  if (!ahora && millis() - ultimoIntentoWifiMs > 5000) {   // reintento por si acaso
    ultimoIntentoWifiMs = millis();
    WiFi.disconnect();
    // empieza buscando en el canal de la última conexión; si la red cambió de canal, sigue con los demás
    WiFi.begin(RED_SSID, RED_CLAVE, canalWifi);
  }
}

void vigilarSeguridad() {
  static bool estabaEnDistancia = false;
  // Fin de un MOVE: avisar a la Orin
  if (estabaEnDistancia && !modoDistanciaActivo && modoActual == "STOP") puertoOrin->println("EV FIN_MOVE");
  estabaEnDistancia = modoDistanciaActivo;
  // Sin órdenes de la Orin mientras se mueve: frenar
  if (modoActual != "STOP" && (millis() - ultimaLineaMs > WATCHDOG_MS)) {
    pararMotores();
    estabaEnDistancia = false;
    disparosWatchdog++;
    puertoOrin->println("EV WATCHDOG");
  }
}

// --- CÁLCULO DE VELOCIDAD, DISTANCIA Y LAZO PID DE RUMBO ---
void actualizarMedicionYSincronizacion() {
  unsigned long ahoraMs = millis();
  if (ahoraMs - ultimoCalculoMs >= INTERVALO_CONTROL_MS) {
    float dt = (ahoraMs - ultimoCalculoMs) / 1000.0;
    ultimoCalculoMs = ahoraMs;

    unsigned long ahoraUs = micros();

    noInterrupts();
    unsigned long pUsIzq = periodoPulsoUsIzq;
    unsigned long pUsDer = periodoPulsoUsDer;
    unsigned long uTiempoIzq = ultimoTiempoUsIzq;
    unsigned long uTiempoDer = ultimoTiempoUsDer;
    long pIzq = odometriaNetaIzq;
    long pDer = odometriaNetaDer;
    interrupts();

    float rawFrecIzq = 0.0;
    if ((ahoraUs - uTiempoIzq) > TIMEOUT_QUIETO_US) {
      ultimoSentidoIzq = 0;
      rawFrecIzq = 0.0;
    } else if (pUsIzq > 0) {
      unsigned long periodoEfectivoIzq = max(pUsIzq, ahoraUs - uTiempoIzq);
      rawFrecIzq = 1000000.0 / (float)periodoEfectivoIzq;
    }

    float rawFrecDer = 0.0;
    if ((ahoraUs - uTiempoDer) > TIMEOUT_QUIETO_US) {
      ultimoSentidoDer = 0;
      rawFrecDer = 0.0;
    } else if (pUsDer > 0) {
      unsigned long periodoEfectivoDer = max(pUsDer, ahoraUs - uTiempoDer);
      rawFrecDer = 1000000.0 / (float)periodoEfectivoDer;
    }

    frecActualIzq = (ALPHA_FILTRO * rawFrecIzq) + ((1.0 - ALPHA_FILTRO) * frecActualIzq);
    frecActualDer = (ALPHA_FILTRO * rawFrecDer) + ((1.0 - ALPHA_FILTRO) * frecActualDer);

    if (frecActualIzq < 1.0) frecActualIzq = 0.0;
    if (frecActualDer < 1.0) frecActualDer = 0.0;

    // --- SUPERVISIÓN DE DISTANCIA OBJETIVO (ADELANTE O ATRÁS) ---
    if (modoDistanciaActivo) {
      long pulsosAvanzados = abs((pIzq + pDer) / 2);
      long pulsosRestantes = pulsosObjetivo - pulsosAvanzados;

      if (pulsosRestantes <= 0) {
        modoDistanciaActivo = false;

        // Pulso suave de freno activo para detener sin torcer el chasis
        digitalWrite(PIN_DIR_IZQ, !dirActualIzq);
        digitalWrite(PIN_DIR_DER, !dirActualDer);
        ledcWrite(PIN_PWM_IZQ, PWM_FRENO_ACTIVO);
        ledcWrite(PIN_PWM_DER, PWM_FRENO_ACTIVO);
        delay(TIEMPO_FRENO_MS);

        setMotoresDirecto(0, dirActualIzq, 0, dirActualDer, "STOP");
        return;
      } else if (pulsosRestantes < ZONA_FRENADO_PULSOS) {
        int pwmReducido = map(pulsosRestantes, 0, ZONA_FRENADO_PULSOS, PWM_MIN_MOVIMIENTO, pwmCruceroDistancia);
        pwmBaseIzq = constrain(pwmReducido, PWM_MIN_MOVIMIENTO, pwmCruceroDistancia);
        pwmBaseDer = pwmBaseIzq;
      }
    }

    if (modoActual == "STOP" || (pwmBaseIzq == 0 && pwmBaseDer == 0)) {
      estadoSyncTexto = "En espera";
      errorYawIntegral = 0.0;
      ajustePwmAplicado = 0;
      pwmActualIzq = 0;
      pwmActualDer = 0;
      ledcWrite(PIN_PWM_IZQ, 0);
      ledcWrite(PIN_PWM_DER, 0);
      return;
    }

    // Potencia base efectiva (incluye kickstart sobre el nivel base, sin anular el diferencial PID)
    int baseEfectivaIzq = (ahoraMs < finKickstartMs && pwmBaseIzq > 0) ? max(pwmBaseIzq, PWM_KICKSTART) : pwmBaseIzq;
    int baseEfectivaDer = (ahoraMs < finKickstartMs && pwmBaseDer > 0) ? max(pwmBaseDer, PWM_KICKSTART) : pwmBaseDer;

    // Rueda con potencia pero quieta: arranque sostenido de rescate (hasta que los Hall cuentan)
    baseEfectivaIzq = max(baseEfectivaIzq, impulsoRescate(rescateIzq, pwmBaseIzq, frecActualIzq, ahoraMs));
    baseEfectivaDer = max(baseEfectivaDer, impulsoRescate(rescateDer, pwmBaseDer, frecActualDer, ahoraMs));

    bool enLineaRecta = (modoActual == "FWD" || modoActual == "REV") && (pwmBaseIzq > 0);

    if (!syncHabilitada) {
      estadoSyncTexto = "Desactivado";
      errorYawIntegral = 0.0;
      ajustePwmAplicado = 0;
      pwmActualIzq = baseEfectivaIzq;
      pwmActualDer = baseEfectivaDer;
    } else if (!mpuConectado) {
      estadoSyncTexto = "⚠️ Sin MPU6050 (Lazo Abierto)";
      errorYawIntegral = 0.0;
      ajustePwmAplicado = 0;
      pwmActualIzq = baseEfectivaIzq;
      pwmActualDer = baseEfectivaDer;
    } else if (enLineaRecta) {
      if (modoDistanciaActivo) {
        estadoSyncTexto = (modoActual == "FWD") ? "Avance Recto (IMU+Odo)" : "Retroceso Recto (IMU+Odo)";
      } else {
        estadoSyncTexto = "Activo (Heading Hold)";
      }

      // 1. Error angular del giroscopio
      float errorYaw = yawObjetivo - yawActual;
      errorYawIntegral += errorYaw * dt;
      errorYawIntegral = constrain(errorYawIntegral, -MAX_INTEGRAL_YAW, MAX_INTEGRAL_YAW);
      float salidaPID = (KP_YAW * errorYaw) + (KI_YAW * errorYawIntegral) - (KD_YAW * velAngularZ);

      // 2. Refuerzo por diferencia de pulsos Hall en el tramo recto (evita deriva del giroscopio)
      long deltaIzq = pIzq - odoRefInicioRectaIzq;
      long deltaDer = pDer - odoRefInicioRectaDer;
      float errorOdo = (float)(deltaDer - deltaIzq); // Positivo si derecha avanzó más (giró a la izquierda)
      float signoMarcha = (modoActual == "FWD") ? 1.0 : -1.0;

      // En marcha adelante, si derecha avanzó más (errorOdo > 0), acelera izquierda / frena derecha
      float correccionOdo = KP_ODO_SYNC * errorOdo * signoMarcha;

      float signoPolaridad = invertirCorreccionYaw ? -1.0 : 1.0;
      float correccionTotal = constrain((salidaPID * signoMarcha * signoPolaridad) + correccionOdo, -MAX_AJUSTE_PWM, MAX_AJUSTE_PWM);

      ajustePwmAplicado = round(correccionTotal / 2.0);

      pwmActualIzq = constrain(baseEfectivaIzq + ajustePwmAplicado, 0, PWM_MAX_LIMIT);
      pwmActualDer = constrain(baseEfectivaDer - ajustePwmAplicado, 0, PWM_MAX_LIMIT);
    } else {
      estadoSyncTexto = "Pausado (Giro)";
      yawObjetivo = yawActual;
      errorYawIntegral = 0.0;
      ajustePwmAplicado = 0;
      pwmActualIzq = baseEfectivaIzq;
      pwmActualDer = baseEfectivaDer;
    }

    // Descanso tras un rescate fallido: esa rueda en 0, para que el ZS-X11H suelte su protección de
    // rotor bloqueado (solo se suelta con la señal en cero) antes del siguiente intento.
    if (ahoraMs < rescateIzq.descansoHastaMs) pwmActualIzq = 0;
    if (ahoraMs < rescateDer.descansoHastaMs) pwmActualDer = 0;

    ledcWrite(PIN_PWM_IZQ, pwmActualIzq);
    ledcWrite(PIN_PWM_DER, pwmActualDer);
  }
}

void setup() {
  // 1. PRIORIDAD MÁXIMA: Bloquear pines PWM a 0V antes de calibrar sensores o iniciar Wi-Fi
  pinMode(PIN_PWM_IZQ, OUTPUT);
  pinMode(PIN_PWM_DER, OUTPUT);
  digitalWrite(PIN_PWM_IZQ, LOW);
  digitalWrite(PIN_PWM_DER, LOW);

  pinMode(PIN_DIR_IZQ, OUTPUT);
  pinMode(PIN_DIR_DER, OUTPUT);
  digitalWrite(PIN_DIR_IZQ, DIR_IZQ_AVANZAR);
  digitalWrite(PIN_DIR_DER, DIR_DER_AVANZAR);

  #if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_PWM_IZQ, FREQ, RESOLUTION);
    ledcAttach(PIN_PWM_DER, FREQ, RESOLUTION);
  #else
    ledcSetup(0, FREQ, RESOLUTION);
    ledcAttachPin(PIN_PWM_IZQ, 0);
    ledcSetup(1, FREQ, RESOLUTION);
    ledcAttachPin(PIN_PWM_DER, 1);
  #endif

  ledcWrite(PIN_PWM_IZQ, 0);
  ledcWrite(PIN_PWM_DER, 0);

  // 2. Inicializar comunicación serie (USB nativo y UART0: sirve cualquiera de los dos USB-C) y calibrar MPU6050 con los motores ya asegurados en 0V
  Serial.begin(115200);
  // UART hacia el chip USB (CH340) del cable: a 921600 un STATUS (~520 caracteres) tarda ~6 ms
  // (a 115200 eran ~45 ms). El puente prueba 921600 y, si no hay respuesta, 115200.
  Serial0.begin(921600);
  iniciarYCalibrarMPU6050();

  // 3. Configurar sensores Hall e interrupciones
  pinMode(PIN_HALL_IZQ_A, INPUT_PULLUP);
  pinMode(PIN_HALL_IZQ_B, INPUT_PULLUP);
  pinMode(PIN_HALL_IZQ_C, INPUT_PULLUP);

  pinMode(PIN_HALL_DER_A, INPUT_PULLUP);
  pinMode(PIN_HALL_DER_B, INPUT_PULLUP);
  pinMode(PIN_HALL_DER_C, INPUT_PULLUP);

  estadoHallIzq = leerEstadoHallIzq();
  estadoHallDer = leerEstadoHallDer();

  attachInterrupt(digitalPinToInterrupt(PIN_HALL_IZQ_A), isrHallIzq, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL_IZQ_B), isrHallIzq, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL_IZQ_C), isrHallIzq, CHANGE);

  attachInterrupt(digitalPinToInterrupt(PIN_HALL_DER_A), isrHallDer, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL_DER_B), isrHallDer, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL_DER_C), isrHallDer, CHANGE);

  // 4. WiFi: unirse a la red de la Jetson Orin (el cerebro)
  hayIpOrinFija = strlen(RED_ORIN_IP) > 0 && ipOrinFija.fromString(RED_ORIN_IP);
  iniciarFirma();
  iniciarWifi();
  nuevaSesion();   // después de encender la WiFi: esp_random() es aleatorio de verdad
  ultimaLineaMs = millis();
  String listo = "READY robot_motores " + String(FW_VERSION) + (conFirma ? " firma" : " sin_firma");
  Serial.println(listo);
  Serial0.println(listo);
}

void loop() {
  leerPuerto(Serial, bufUsb, lenUsb);
  leerPuerto(Serial0, bufUart, lenUart);
  vigilarWifi();
  if (wifiConectada) leerUdp();
  // carga por WiFi solo con el robot detenido (mientras dura, el loop queda tomado)
  if (otaIniciada && wifiConectada && modoActual == "STOP" && !modoDistanciaActivo) ArduinoOTA.handle();
  actualizarYawMPU6050();
  actualizarMedicionYSincronizacion();
  vigilarSeguridad();
}
