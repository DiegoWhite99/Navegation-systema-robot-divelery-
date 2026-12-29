// =====================================================================
//  ROBOT DELIVERY · ESP32-S3 UNO · firmware unificado
//  Combina la lógica de motor de VBLDCLAST.ino (deadzone, destrabe automático y manual,
//  transición de dirección no bloqueante, freno físico) con el protocolo de la Orin de
//  robot_motores.ino (CTRL/MOVE/STATUS/PING, firma HMAC, watchdog, OTA, rescate de arranque).
//
//  La ESP32 se une a la WiFi que diga red_config.h (generado por cargar_esp32.sh desde
//  ~/.config/robot_delivery/robot.conf) y recibe órdenes por UDP (puerto 4210).
//  También acepta las mismas órdenes por cable USB (Serial = USB nativo, Serial0 = CH341).
//
//  CONFIABILIDAD / SEGURIDAD
//   - Parada de seguridad: si no llega NINGUNA orden en WATCHDOG_MS mientras se mueve, frena.
//   - Si se pierde la WiFi y las órdenes venían por WiFi, frena al instante y se reconecta sola.
//   - MOVE lleva un número de orden: si llega repetido (reintento de la Orin), no se repite.
//   - Freno físico: IO17/IO18 activan los frenos del ZS-X11H al detenerse.
//   - Destrabe: si una rueda se traba, un pulso breve en sentido contrario la libera.
//   - Firmware v3: órdenes firmadas HMAC-SHA256 en red compartida.
//
//  Protocolo (una orden por línea o por paquete UDP). Al final de cualquier orden puede ir un
//  número "s<n>" (p. ej. "STATUS s812"): la respuesta lo devuelve (en STATUS, como "seq").
//  Firma (v3 con clave): "<orden> s<n> f<16 hex>", ver robot_motores.ino para los detalles.
//    CTRL <FWD|REV|LEFT|RIGHT|ROTL|ROTR|STOP> <vel 0-100>   movimiento continuo (repetir < 0.5 s)
//    MOVE <cm con signo> [vel] [id]               avanza (+) o retrocede (-) esa distancia
//    STOP                                         frena ya
//    DESTRABE                                     pulso breve en sentido contrario para liberar una rueda
//    PING                                         -> PONG robot_delivery v3 [ses=.. ult=..] [s<n>]
//    STATUS                                       -> una línea JSON con todo el estado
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
#include "firma_hmac.h"
#include "red_config.h"
#ifndef RED_OTA_CLAVE
#define RED_OTA_CLAVE RED_CLAVE
#endif
#ifndef RED_ORIN_IP
#define RED_ORIN_IP ""
#endif
#ifndef RED_CLAVE_ORDENES
#define RED_CLAVE_ORDENES ""
#endif
const char* FW_VERSION = "v3";


// --- Pines ESP32-S3 UNO ---
const int PIN_PWM_IZQ = 4;
const int PIN_DIR_IZQ = 5;
const int PIN_PWM_DER = 6;
const int PIN_DIR_DER = 7;

const int PIN_HALL_IZQ_A = 8;
const int PIN_HALL_IZQ_B = 9;
const int PIN_HALL_IZQ_C = 10;
const int PIN_HALL_DER_A = 11;
const int PIN_HALL_DER_B = 12;
const int PIN_HALL_DER_C = 13;

const int PIN_I2C_SDA = 1;
const int PIN_I2C_SCL = 2;
const uint8_t MPU_ADDR = 0x68;

// Freno físico de los ZS-X11H
const int PIN_BRAKE_IZQ = 17;
const int PIN_BRAKE_DER = 18;
const bool BRAKE_NIVEL_ACTIVO = HIGH;

// --- PWM (12 bits) ---
const int FREQ = 5000;
const int RESOLUTION = 12;
const int PWM_MAX_LIMIT = 744;

// --- Impulso de arranque (kickstart) ---
const int PWM_KICKSTART = 330;
const unsigned long TIEMPO_KICKSTART_MS = 95;

// --- Arranque sostenido de rescate ---
const int PWM_RESCATE_INICIAL = 450;
const int PWM_RESCATE_MAX = PWM_MAX_LIMIT;
const unsigned long T_RUEDA_QUIETA_MS = 200;
const unsigned long T_RAMPA_RESCATE_MS = 300;
const unsigned long T_MAX_RESCATE_MS = 1000;
const unsigned long T_DESCANSO_RESCATE_MS = 300;
static_assert(PWM_MAX_LIMIT <= 744, "PWM_MAX_LIMIT pasa de 0.6 V");
static_assert(PWM_KICKSTART <= PWM_MAX_LIMIT && PWM_RESCATE_MAX <= PWM_MAX_LIMIT &&
              PWM_RESCATE_INICIAL <= PWM_RESCATE_MAX, "un impulso pasa del tope de 0.6 V");

// --- Destrabe (pulso breve en sentido contrario para liberar una rueda trabada) ---
const int PWM_DESTRABE = 500;
const unsigned long DURACION_PULSO_DESTRABE_MS = 90;
const unsigned long TIEMPO_DETECCION_ATASCO_MS = 240;
const int MAX_INTENTOS_DESTRABE = 2;
static_assert(PWM_DESTRABE <= PWM_MAX_LIMIT, "PWM_DESTRABE pasa del tope de 0.6 V");

bool enPulsoDestrabe = false;
unsigned long finPulsoDestrabeMs = 0;
bool destrabeManualActivo = false;
int intentosDestrabe = 0;
unsigned long inicioMovimientoMs = 0;

// --- Transición de dirección no bloqueante ---
bool transicionDirActiva = false;
unsigned long finPausaDirMs = 0;
int targetPctPendIzq = 0, targetPctPendDer = 0;
bool targetDirPendIzq = false, targetDirPendDer = false;
String targetModoPend = "STOP";

// Orientación física de los motores
const bool DIR_IZQ_AVANZAR = HIGH;
const bool DIR_DER_AVANZAR = LOW;

// Hall invertidos
const bool INVERTIR_HALL_IZQ = false;
const bool INVERTIR_HALL_DER = true;

// --- Distancia ---
const float PULSOS_POR_CM = 2.09;
const int PWM_MIN_MOVIMIENTO = 210;
const long ZONA_FRENADO_PULSOS = 45;

const int PWM_FRENO_ACTIVO = 135;
const int TIEMPO_FRENO_MS = 30;

bool modoDistanciaActivo = false;
long pulsosObjetivo = 0;
float distanciaObjetivoCm = 0.0;
int pwmCruceroDistancia = 0;

// --- Heading hold (PID IMU + odometría) ---
bool invertirCorreccionYaw = true;

float KP_YAW = 14.00;
float KI_YAW = 2.00;
float KD_YAW = 1.40;
float KP_ODO_SYNC = 1.80;

const float MAX_INTEGRAL_YAW = 50.0;
const int MAX_AJUSTE_PWM = 280;

bool syncHabilitada = true;
String estadoSyncTexto = "En espera";

float errorYawIntegral = 0.0;
int ajustePwmAplicado = 0;
long odoRefInicioRectaIzq = 0;
long odoRefInicioRectaDer = 0;

// --- IMU MPU6050 ---
bool mpuConectado = false;
float gyroZOffset = 0.0;
float yawActual = 0.0;
float yawObjetivo = 0.0;
float velAngularZ = 0.0;
unsigned long ultimoTiempoImuUs = 0;
unsigned long ultimoIntentoImuMs = 0;
const uint16_t I2C_TIMEOUT_MS = 5;
const int MUESTRAS_CALIB_IMU = 300;
bool imuCalibrando = false;
unsigned long imuCalibDesdeMs = 0, imuUltimaMuestraMs = 0;
long imuSumaZ = 0;
int imuMuestras = 0, imuLecturas = 0, imuFallos = 0;
unsigned long tiempoEnStopMs = 0;


// --- Tabla Hall Gray code ---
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

// --- Odometría y pulsos ---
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

// Rescate de arranque
struct Rescate {
  unsigned long quietaDesdeMs;
  unsigned long inicioMs;
  unsigned long descansoHastaMs;
  unsigned long total;
};
Rescate rescateIzq = {0, 0, 0, 0};
Rescate rescateDer = {0, 0, 0, 0};

void reiniciarRescate(Rescate& r) {
  r.quietaDesdeMs = 0;
  r.inicioMs = 0;
  r.descansoHastaMs = 0;
}

int impulsoRescate(Rescate& r, int pwmBase, float frec, unsigned long ahora) {
  if (pwmBase <= 0 || ahora < finKickstartMs || frec > 0.0) {
    reiniciarRescate(r);
    return 0;
  }
  if (r.inicioMs) {
    unsigned long t = ahora - r.inicioMs;
    if (t >= T_MAX_RESCATE_MS) {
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

// --- Detección de fases Hall muertas ---
// Mantiene un histograma de los valores vistos por cada fase (A, B, C) de cada motor.
// Si una fase queda siempre en el mismo valor (0 o 1) durante una ventana, se marca como muerta.
struct FaseHall {
  uint32_t visto[2];  // veces que se vio 0 y 1
  bool muerta;
  uint8_t valorFijo;  // si muerta, en qué valor quedó fija
};
FaseHall fasesIzq[3] = {{}, {}, {}};  // A, B, C
FaseHall fasesDer[3] = {{}, {}, {}};
const uint32_t FASE_VENTANA = 100;    // después de este total de observaciones, si una sigue fija → muerta

void actualizarFasesHall() {
  uint8_t a, b, c;
  a = gpio_get_level((gpio_num_t)PIN_HALL_IZQ_A);
  b = gpio_get_level((gpio_num_t)PIN_HALL_IZQ_B);
  c = gpio_get_level((gpio_num_t)PIN_HALL_IZQ_C);
  fasesIzq[0].visto[a]++; fasesIzq[1].visto[b]++; fasesIzq[2].visto[c]++;

  a = gpio_get_level((gpio_num_t)PIN_HALL_DER_A);
  b = gpio_get_level((gpio_num_t)PIN_HALL_DER_B);
  c = gpio_get_level((gpio_num_t)PIN_HALL_DER_C);
  fasesDer[0].visto[a]++; fasesDer[1].visto[b]++; fasesDer[2].visto[c]++;

  for (int i = 0; i < 3; i++) {
    uint32_t totalI = fasesIzq[i].visto[0] + fasesIzq[i].visto[1];
    if (totalI >= FASE_VENTANA) {
      fasesIzq[i].muerta = (fasesIzq[i].visto[0] == 0 || fasesIzq[i].visto[1] == 0);
      if (fasesIzq[i].muerta) fasesIzq[i].valorFijo = (fasesIzq[i].visto[1] > 0) ? 1 : 0;
    }
    uint32_t totalD = fasesDer[i].visto[0] + fasesDer[i].visto[1];
    if (totalD >= FASE_VENTANA) {
      fasesDer[i].muerta = (fasesDer[i].visto[0] == 0 || fasesDer[i].visto[1] == 0);
      if (fasesDer[i].muerta) fasesDer[i].valorFijo = (fasesDer[i].visto[1] > 0) ? 1 : 0;
    }
  }
}

bool hallOkReal(FaseHall* fases, uint8_t raw);
bool hallOkReal(FaseHall* fases, uint8_t raw) {
  if (raw == 0 || raw == 7) return false;
  int muertas = 0;
  for (int i = 0; i < 3; i++) if (fases[i].muerta) muertas++;
  return muertas == 0;
}


// --- Lectura rápida de Hall ---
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

// --- ISR ---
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

// --- I2C y MPU6050 ---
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
  Wire.end();
  destrabarBusI2C();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

void configurarMPU6050() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x04);
  Wire.endTransmission(true);
  Wire.beginTransmission(MPU_ADDR);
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

  if (!mpuConectado) return;

  configurarMPU6050();
  delay(100);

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

void recuperarImuSinBloquear() {
  unsigned long ahora = millis();
  if (modoActual != "STOP") {
    imuCalibrando = false;
    return;
  }
  if (!imuCalibrando) {
    if (ahora - ultimoIntentoImuMs < 2000) return;
    ultimoIntentoImuMs = ahora;
    reiniciarBusI2C();
    Wire.beginTransmission(MPU_ADDR);
    if (Wire.endTransmission() != 0) return;
    configurarMPU6050();
    imuCalibrando = true;
    imuCalibDesdeMs = ahora + 100;
    imuUltimaMuestraMs = 0;
    imuSumaZ = 0;
    imuMuestras = 0;
    return;
  }
  if (ahora < imuCalibDesdeMs) return;
  if (ahora - max(imuUltimaMuestraMs, imuCalibDesdeMs) < 2) return;
  imuUltimaMuestraMs = ahora;
  int16_t rawZ;
  if (leerGiroZ(rawZ)) {
    imuSumaZ += rawZ;
    imuMuestras++;
    imuLecturas++;
  } else {
    imuFallos++;
  }
  if (imuMuestras >= MUESTRAS_CALIB_IMU) {
    mpuConectado = true;
    gyroZOffset = (float)imuSumaZ / (float)imuMuestras;
    yawActual = 0.0;
    yawObjetivo = 0.0;
    errorYawIntegral = 0.0;
    imuFallos = 0;
    imuCalibrando = false;
    ultimoTiempoImuUs = micros();
  } else if (imuFallos > 10) {
    imuCalibrando = false;
  }
}

void actualizarYawMPU6050() {
  if (!mpuConectado) {
    recuperarImuSinBloquear();
    return;
  }
  unsigned long ahoraUs = micros();
  unsigned long dtUs = ahoraUs - ultimoTiempoImuUs;
  if (dtUs < 2000) return;
  ultimoTiempoImuUs = ahoraUs;

  int16_t rawZ;
  if (!leerGiroZ(rawZ)) {
    imuFallos++;
    if (imuFallos >= 20) {
      mpuConectado = false;
      imuFallos = 0;
    }
    return;
  }
  imuFallos = 0;
  float dt = dtUs / 1000000.0;

  if (modoActual == "STOP") {
    if (tiempoEnStopMs == 0) tiempoEnStopMs = millis();
    if (millis() - tiempoEnStopMs > 1500) {
      gyroZOffset = (0.995 * gyroZOffset) + (0.005 * (float)rawZ);
      velAngularZ = 0.0;
      return;
    }
  }

  float tasaZ = ((float)rawZ - gyroZOffset) / 65.5;
  if (abs(tasaZ) < 0.25) tasaZ = 0.0;
  velAngularZ = tasaZ;
  yawActual += velAngularZ * dt;
}


// --- Freno físico ---
void setFrenoFisico(bool activo) {
  digitalWrite(PIN_BRAKE_IZQ, activo ? BRAKE_NIVEL_ACTIVO : !BRAKE_NIVEL_ACTIVO);
  digitalWrite(PIN_BRAKE_DER, activo ? BRAKE_NIVEL_ACTIVO : !BRAKE_NIVEL_ACTIVO);
}

// --- Control de motores con transición no bloqueante y freno físico ---
void aplicarMotoresInmediato(int pctIzq, bool dirIzq, int pctDer, bool dirDer, String nuevoModo) {
  setFrenoFisico(false);

  int targetIzq = map(pctIzq, 0, 100, 0, PWM_MAX_LIMIT);
  int targetDer = map(pctDer, 0, 100, 0, PWM_MAX_LIMIT);

  if (modoActual == "STOP" || nuevoModo != modoActual) {
    yawObjetivo = yawActual;
    errorYawIntegral = 0.0;
    ajustePwmAplicado = 0;

    noInterrupts();
    odoRefInicioRectaIzq = odometriaNetaIzq;
    odoRefInicioRectaDer = odometriaNetaDer;
    interrupts();

    if (frecActualIzq == 0.0 && frecActualDer == 0.0) {
      finKickstartMs = millis() + TIEMPO_KICKSTART_MS;
    }
    inicioMovimientoMs = millis();
    intentosDestrabe = 0;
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

void setMotoresDirecto(int pctIzq, bool dirIzq, int pctDer, bool dirDer, String nuevoModo) {
  if (nuevoModo == "STOP" || (pctIzq == 0 && pctDer == 0)) {
    if (modoActual != "STOP") {
      tiempoEnStopMs = millis();
    }
    modoActual = "STOP";
    modoDistanciaActivo = false;
    transicionDirActiva = false;
    enPulsoDestrabe = false;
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
    setFrenoFisico(true);
    return;
  }

  // Transición no bloqueante si cambia de dirección con potencia
  if ((dirIzq != dirActualIzq && pwmActualIzq > 0) || (dirDer != dirActualDer && pwmActualDer > 0)) {
    transicionDirActiva = true;
    finPausaDirMs = 0;
    targetPctPendIzq = pctIzq;
    targetDirPendIzq = dirIzq;
    targetPctPendDer = pctDer;
    targetDirPendDer = dirDer;
    targetModoPend = nuevoModo;
    return;
  }

  aplicarMotoresInmediato(pctIzq, dirIzq, pctDer, dirDer, nuevoModo);
}


// --- Desplazamiento por distancia ---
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


// --- Protocolo serie y UDP con la Orin ---
const unsigned long WATCHDOG_MS = 500;
unsigned long ultimaLineaMs = 0;
const uint16_t PUERTO_UDP = 4210;
WiFiUDP udp;
bool wifiConectada = false;
bool wifiAlgunaVez = false;
unsigned long ultimoIntentoWifiMs = 0;
uint32_t reconexionesWifi = 0;
uint32_t disparosWatchdog = 0;
int32_t canalWifi = 0;
IPAddress ipOrinFija;
bool hayIpOrinFija = false;
bool otaIniciada = false;

// --- Firma HMAC ---
uint8_t claveOrdenes[64];
size_t largoClave = 0;
bool conFirma = false;
char sesionEsp[17] = "0000000000000000";
uint64_t ultimoNumero = 0;
uint32_t firmasMalas = 0;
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

void nuevaSesion() {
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

class RespuestaUDP : public Stream {
 public:
  IPAddress ip;
  uint16_t puerto = 0;
  String linea;
  size_t write(uint8_t c) override {
    if (c == '\n') {
      if (puerto && WiFi.status() == WL_CONNECTED) {
        if (conFirma) {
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
RespuestaUDP respUdp;
RespuestaUDP orinUdp;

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
  bool okIzq = hallOkReal(fasesIzq, rawIzq);
  bool okDer = hallOkReal(fasesDer, rawDer);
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
  // Fases Hall muertas
  String muertasIzq = "", muertasDer = "";
  const char* nombres = "ABC";
  for (int i = 0; i < 3; i++) {
    if (fasesIzq[i].muerta) { if (muertasIzq.length()) muertasIzq += ","; muertasIzq += nombres[i]; }
    if (fasesDer[i].muerta) { if (muertasDer.length()) muertasDer += ","; muertasDer += nombres[i]; }
  }
  if (muertasIzq.length()) j += "\"faseMuertaIzq\":\"" + muertasIzq + "\",";
  if (muertasDer.length()) j += "\"faseMuertaDer\":\"" + muertasDer + "\",";
  j += "\"imuOk\":" + String(mpuConectado ? "true" : "false") + ",";
  j += "\"yawAct\":" + String(yawActual, 1) + ",";
  j += "\"yawObj\":" + String(yawObjetivo, 1) + ",";
  j += "\"errYaw\":" + String(errYaw, 1) + ",";
  j += "\"syncOn\":" + String(syncHabilitada ? "true" : "false") + ",";
  j += "\"invYaw\":" + String(invertirCorreccionYaw ? "true" : "false") + ",";
  j += "\"syncEst\":\"" + estadoSyncTexto + "\",";
  j += "\"adjPwm\":" + String(ajustePwmAplicado) + ",";
  j += "\"impIzq\":" + String(rescateIzq.total) + ",\"impDer\":" + String(rescateDer.total) + ",";
  j += "\"fw\":\"" + String(FW_VERSION) + "\",";
  j += "\"rot\":1,";
  j += "\"freno\":1,";
  j += "\"tr\":\"" + String(puertoOrin == &orinUdp ? "wifi" : "cable") + "\",";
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
    origen->println("PONG robot_delivery " + String(FW_VERSION) + ses + fin);
    return;
  }
  if (cmd == "STATUS") { origen->println(estadoJson(num)); return; }
  if (cmd == "STOP") { pararMotores(); origen->println("OK STOP" + fin); return; }

  if (cmd == "DESTRABE") {
    setFrenoFisico(false);
    modoDistanciaActivo = false;
    transicionDirActiva = false;
    enPulsoDestrabe = true;
    destrabeManualActivo = true;
    finPulsoDestrabeMs = millis() + DURACION_PULSO_DESTRABE_MS;
    estadoSyncTexto = "Destrabando (manual)...";
    digitalWrite(PIN_DIR_IZQ, !dirActualIzq);
    digitalWrite(PIN_DIR_DER, !dirActualDer);
    ledcWrite(PIN_PWM_IZQ, PWM_DESTRABE);
    ledcWrite(PIN_PWM_DER, PWM_DESTRABE);
    origen->println("OK DESTRABE" + fin);
    return;
  }

  if (cmd == "CTRL") {
    int speedPct = constrain(a2.toInt(), 0, 100);
    static int ultimaVelCtrl = -1;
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
    else { pararMotores(); origen->println("ERR CTRL direccion" + fin); return; }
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
    if (id.length() == 0 || id != ultimoIdMove) {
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

  float cm = linea.toFloat();
  if (cm != 0.0) {
    iniciarDesplazamientoCm(abs(cm), cm > 0.0, 45);
    origen->println("OK MOVE " + String(cm, 1) + " 45" + fin);
    return;
  }
  origen->println("ERR orden desconocida: " + cmd + fin);
}

void leerPuerto(Stream& s, char* buf, uint8_t& len) {
  while (s.available() > 0) {
    char c = (char)s.read();
    if (c == '\n' || c == '\r') {
      if (len > 0) { buf[len] = 0; procesarLinea(String(buf), &s); len = 0; }
    } else if (len < 95) {
      buf[len++] = c;
    } else {
      len = 0;
    }
  }
}

void iniciarWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.begin(RED_SSID, RED_CLAVE);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  ultimoIntentoWifiMs = millis();
}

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

bool ordenLibre(const String& linea) {
  int e = linea.indexOf(' ');
  String cmd = (e < 0) ? linea : linea.substring(0, e);
  cmd.toUpperCase();
  return cmd == "PING" || cmd == "STATUS" || cmd == "STOP";
}

void leerUdp() {
  int tam = udp.parsePacket();
  int paquetes = 0;
  while (tam > 0 && paquetes++ < 8) {
    char buf[256];
    int n = udp.read(buf, sizeof(buf) - 1);
    buf[max(n, 0)] = 0;
    IPAddress de = udp.remoteIP();
    uint16_t puerto = udp.remotePort();
    bool ipOrin = (de == WiFi.gatewayIP() || (hayIpOrinFija && de == ipOrinFija));
    if (n > 0 && (conFirma || ipOrin)) {
      respUdp.ip = de;
      respUdp.puerto = puerto;
      String paquete = String(buf);
      int ini = 0;
      while (ini < (int)paquete.length()) {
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
          if (millis() - ultimoRechazoMs >= 100) {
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

void iniciarOTA() {
  ArduinoOTA.setHostname("robot-delivery");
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
    if (modoActual != "STOP" && puertoOrin == &orinUdp) pararMotores();
    Serial.println("EV SIN_WIFI");
  }
  if (!ahora && millis() - ultimoIntentoWifiMs > 5000) {
    ultimoIntentoWifiMs = millis();
    WiFi.disconnect();
    WiFi.begin(RED_SSID, RED_CLAVE, canalWifi);
  }
}

void vigilarSeguridad() {
  static bool estabaEnDistancia = false;
  if (estabaEnDistancia && !modoDistanciaActivo && modoActual == "STOP") puertoOrin->println("EV FIN_MOVE");
  estabaEnDistancia = modoDistanciaActivo;
  if (modoActual != "STOP" && (millis() - ultimaLineaMs > WATCHDOG_MS)) {
    pararMotores();
    estabaEnDistancia = false;
    disparosWatchdog++;
    puertoOrin->println("EV WATCHDOG");
  }
}

// --- Lazo de control: velocidad, destrabe, transiciones, distancia, PID ---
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

    // Pulso de destrabe activo
    if (enPulsoDestrabe) {
      if (ahoraMs < finPulsoDestrabeMs) {
        return;
      } else {
        enPulsoDestrabe = false;
        digitalWrite(PIN_DIR_IZQ, dirActualIzq ? HIGH : LOW);
        digitalWrite(PIN_DIR_DER, dirActualDer ? HIGH : LOW);
        ledcWrite(PIN_PWM_IZQ, 0);
        ledcWrite(PIN_PWM_DER, 0);
        if (destrabeManualActivo) {
          destrabeManualActivo = false;
          setMotoresDirecto(0, dirActualIzq, 0, dirActualDer, "STOP");
          estadoSyncTexto = "Destrabe completado";
        } else {
          inicioMovimientoMs = ahoraMs;
          finKickstartMs = ahoraMs + TIEMPO_KICKSTART_MS;
        }
        return;
      }
    }

    // Transición de dirección no bloqueante
    if (transicionDirActiva) {
      estadoSyncTexto = "Cambiando sentido...";
      setFrenoFisico(false);
      if (pwmActualIzq > 0 || pwmActualDer > 0) {
        pwmActualIzq = max(0, pwmActualIzq - 120);
        pwmActualDer = max(0, pwmActualDer - 120);
        ledcWrite(PIN_PWM_IZQ, pwmActualIzq);
        ledcWrite(PIN_PWM_DER, pwmActualDer);
      } else {
        if (finPausaDirMs == 0) {
          finPausaDirMs = ahoraMs + 60;
        } else if (ahoraMs >= finPausaDirMs) {
          transicionDirActiva = false;
          finPausaDirMs = 0;
          aplicarMotoresInmediato(targetPctPendIzq, targetDirPendIzq, targetPctPendDer, targetDirPendDer, targetModoPend);
        }
      }
      return;
    }

    // Distancia objetivo
    if (modoDistanciaActivo) {
      long pulsosAvanzados = abs((pIzq + pDer) / 2);
      long pulsosRestantes = pulsosObjetivo - pulsosAvanzados;

      if (pulsosRestantes <= 0) {
        modoDistanciaActivo = false;

        // Freno activo suave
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
      estadoSyncTexto = "En espera (Freno ON)";
      errorYawIntegral = 0.0;
      ajustePwmAplicado = 0;
      pwmActualIzq = 0;
      pwmActualDer = 0;
      ledcWrite(PIN_PWM_IZQ, 0);
      ledcWrite(PIN_PWM_DER, 0);
      setFrenoFisico(true);
      return;
    }

    // Destrabe automático: solo en FWD/REV con potencia, después de TIEMPO_DETECCION_ATASCO_MS
    if ((modoActual == "FWD" || modoActual == "REV") &&
        (pwmBaseIzq > 0 && pwmBaseDer > 0) &&
        (intentosDestrabe < MAX_INTENTOS_DESTRABE) &&
        (ahoraMs - inicioMovimientoMs > TIEMPO_DETECCION_ATASCO_MS)) {
      bool izqTrabado = (frecActualIzq == 0.0);
      bool derTrabado = (frecActualDer == 0.0);

      if (izqTrabado || derTrabado) {
        setFrenoFisico(false);
        intentosDestrabe++;
        enPulsoDestrabe = true;
        finPulsoDestrabeMs = ahoraMs + DURACION_PULSO_DESTRABE_MS;
        estadoSyncTexto = "Destrabando auto...";

        if (izqTrabado) {
          digitalWrite(PIN_DIR_IZQ, !dirActualIzq);
          ledcWrite(PIN_PWM_IZQ, PWM_DESTRABE);
        }
        if (derTrabado) {
          digitalWrite(PIN_DIR_DER, !dirActualDer);
          ledcWrite(PIN_PWM_DER, PWM_DESTRABE);
        }
        return;
      } else {
        intentosDestrabe = 0;
      }
    }

    int baseEfectivaIzq = (ahoraMs < finKickstartMs && pwmBaseIzq > 0) ? max(pwmBaseIzq, PWM_KICKSTART) : pwmBaseIzq;
    int baseEfectivaDer = (ahoraMs < finKickstartMs && pwmBaseDer > 0) ? max(pwmBaseDer, PWM_KICKSTART) : pwmBaseDer;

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
      estadoSyncTexto = "Sin MPU6050 (Lazo Abierto)";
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

      float errorYaw = yawObjetivo - yawActual;
      errorYawIntegral += errorYaw * dt;
      errorYawIntegral = constrain(errorYawIntegral, -MAX_INTEGRAL_YAW, MAX_INTEGRAL_YAW);
      float salidaPID = (KP_YAW * errorYaw) + (KI_YAW * errorYawIntegral) - (KD_YAW * velAngularZ);

      long deltaIzq = pIzq - odoRefInicioRectaIzq;
      long deltaDer = pDer - odoRefInicioRectaDer;
      float errorOdo = (float)(deltaDer - deltaIzq);
      float signoMarcha = (modoActual == "FWD") ? 1.0 : -1.0;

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

    // Descanso tras rescate fallido
    if (ahoraMs < rescateIzq.descansoHastaMs) pwmActualIzq = 0;
    if (ahoraMs < rescateDer.descansoHastaMs) pwmActualDer = 0;

    ledcWrite(PIN_PWM_IZQ, pwmActualIzq);
    ledcWrite(PIN_PWM_DER, pwmActualDer);
  }
}


void setup() {
  // 1. Pines PWM a 0V y freno físico
  pinMode(PIN_PWM_IZQ, OUTPUT);
  pinMode(PIN_PWM_DER, OUTPUT);
  digitalWrite(PIN_PWM_IZQ, LOW);
  digitalWrite(PIN_PWM_DER, LOW);

  pinMode(PIN_BRAKE_IZQ, OUTPUT);
  pinMode(PIN_BRAKE_DER, OUTPUT);
  setFrenoFisico(false);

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

  // 2. Serie y MPU6050
  Serial.begin(115200);
  Serial0.begin(921600);
  iniciarYCalibrarMPU6050();

  // 3. Hall e interrupciones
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

  // 4. WiFi y firma
  hayIpOrinFija = strlen(RED_ORIN_IP) > 0 && ipOrinFija.fromString(RED_ORIN_IP);
  iniciarFirma();
  iniciarWifi();
  nuevaSesion();
  ultimaLineaMs = millis();
  String listo = "READY robot_delivery " + String(FW_VERSION) + (conFirma ? " firma" : " sin_firma");
  Serial.println(listo);
  Serial0.println(listo);
}

void loop() {
  leerPuerto(Serial, bufUsb, lenUsb);
  leerPuerto(Serial0, bufUart, lenUart);
  vigilarWifi();
  if (wifiConectada) leerUdp();
  if (otaIniciada && wifiConectada && modoActual == "STOP" && !modoDistanciaActivo) ArduinoOTA.handle();
  actualizarYawMPU6050();
  actualizarMedicionYSincronizacion();
  actualizarFasesHall();
  vigilarSeguridad();
}
