#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include "driver/gpio.h"

// --- Configuración Wi-Fi (Modo Punto de Acceso) ---
const char* ssid = "Vehiculo_BLDC";
const char* password = "12345678";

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
const int PWM_MAX_LIMIT = 620;  // Límite seguro de voltaje (~0.50 V)

// --- IMPULSO DE ARRANQUE (KICKSTART) ---
const int PWM_KICKSTART = 330;                 // Impulso base inicial para romper fricción
const unsigned long TIEMPO_KICKSTART_MS = 95;  // Ventana corta para no saturar el PID

// Orientación Física de los Motores
const bool DIR_IZQ_AVANZAR = HIGH;
const bool DIR_DER_AVANZAR = LOW;

// Corrección de montaje en espejo de sensores Hall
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
unsigned long tiempoEnStopMs = 0;

WebServer server(80);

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

void iniciarYCalibrarMPU6050() {
  destrabarBusI2C();
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);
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

  // Despertar el MPU6050
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission(true);

  // Filtro pasa-bajos digital (DLPF ~20 Hz)
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);
  Wire.write(0x04);
  Wire.endTransmission(true);

  // Escala ±500 °/s
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);
  Wire.write(0x08);
  Wire.endTransmission(true);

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
  ultimoTiempoImuUs = micros();
}

void actualizarYawMPU6050() {
  if (!mpuConectado) {
    if (modoActual == "STOP" && (millis() - ultimoIntentoImuMs > 2000)) {
      ultimoIntentoImuMs = millis();
      iniciarYCalibrarMPU6050();
    }
    return;
  }

  unsigned long ahoraUs = micros();
  float dt = (ahoraUs - ultimoTiempoImuUs) / 1000000.0;
  if (dt < 0.005) return;
  ultimoTiempoImuUs = ahoraUs;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);
  if (Wire.endTransmission(false) != 0) return;

  if (Wire.requestFrom(MPU_ADDR, (uint8_t)2, (uint8_t)true) == 2) {
    int16_t rawZ = (Wire.read() << 8) | Wire.read();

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

// --- INTERFAZ WEB CON CONTROL DE DISTANCIA Y DIRECCIÓN ---
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Control BLDC + IMU (Centímetros)</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; margin-top: 10px; background-color: #1a1a1a; color: white; }
    .card { background: #2b2b2b; padding: 16px; border-radius: 15px; display: inline-block; box-shadow: 0 4px 15px rgba(0,0,0,0.5); max-width: 400px; width: 92%; }
    h2 { color: #007bff; margin: 0 0 10px 0; font-size: 1.3rem; }
    .slider-container { margin: 10px 0; }
    input[type=range] { width: 100%; cursor: pointer; }
    .val-display { font-size: 1.1rem; font-weight: bold; color: #28a745; margin: 4px 0; }
    .telemetry-box { background: #1f1f1f; border: 1px solid #444; border-radius: 10px; padding: 10px; margin-bottom: 10px; text-align: left; }
    .telemetry-box h3 { margin: 0 0 8px 0; font-size: 0.95rem; color: #17a2b8; text-align: center; }
    .motor-block { background: #262626; padding: 8px; border-radius: 6px; margin-bottom: 6px; }
    .sync-block { background: #222a35; border: 1px solid #2b4c7e; padding: 8px; border-radius: 6px; margin-bottom: 6px; }
    .dist-box { background: #1f1f1f; border: 1px solid #28a745; border-radius: 10px; padding: 10px; margin: 10px 0; }
    .tel-row { display: flex; justify-content: space-between; font-size: 0.84rem; margin: 3px 0; }
    .tel-val { font-weight: bold; color: #ffc107; }
    .badge-ok { background: #28a745; color: white; padding: 1px 6px; border-radius: 4px; font-size: 0.75rem; }
    .badge-err { background: #dc3545; color: white; padding: 1px 6px; border-radius: 4px; font-size: 0.75rem; }
    .badge-sync { background: #007bff; color: white; padding: 1px 6px; border-radius: 4px; font-size: 0.75rem; }
    .btn-row { display: flex; gap: 6px; margin-top: 6px; flex-wrap: wrap; }
    .btn-small { background: #495057; color: white; border: none; padding: 6px 8px; border-radius: 5px; font-size: 0.75rem; cursor: pointer; flex: 1; min-width: 80px; }
    .btn-small:active { background: #343a40; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 10px; }
    .btn { padding: 10px 2px; font-size: 1.2rem; font-weight: bold; border: none; border-radius: 8px; background: #007bff; color: white; cursor: pointer; user-select: none; }
    .btn small { font-size: 0.72rem; display: block; margin-top: 2px; font-weight: normal; }
    .btn:active { background: #0056b3; }
    .btn-center { background: #6c757d; }
    .btn-stop { background: #dc3545; grid-column: span 3; padding: 12px; font-size: 1rem; margin-top: 5px; }
    .btn-empty { visibility: hidden; }
  </style>
</head>
<body>
  <div class="card">
    <h2>Control BLDC + MPU6050</h2>
    <div class="telemetry-box">
      <h3>🧭 Telemetría IMU y Odometría</h3>

      <div class="sync-block">
        <div class="tel-row">
          <strong>Desplazamiento / Meta:</strong>
          <span class="tel-val" style="color:#28a745; font-size:0.95rem;"><span id="distRec">0.0</span> / <span id="distObj">0.0</span> cm</span>
        </div>
        <div class="tel-row">
          <strong>Giroscopio MPU6050:</strong>
          <span id="estImu" class="badge-ok">OK</span>
        </div>
        <div class="tel-row">
          <span>Rumbo Actual / Objetivo:</span>
          <span class="tel-val"><span id="yawAct">0.0</span>° / <span id="yawObj">0.0</span>°</span>
        </div>
        <div class="tel-row">
          <span>Error Rumbo / Ajuste:</span>
          <span class="tel-val"><span id="errYaw">0.0</span>° (ΔPWM: <span id="adjPwm">0</span>)</span>
        </div>
        <div class="tel-row">
          <span>Estado Heading Hold:</span>
          <span id="syncEstado" class="badge-sync">En espera</span>
        </div>
      </div>

      <div class="motor-block">
        <div class="tel-row"><strong>Motor Izquierdo:</strong><span id="estIzq" class="badge-ok">OK</span></div>
        <div class="tel-row"><span>Velocidad / Sentido:</span><span class="tel-val"><span id="frecIzq">0.0</span> Hz (<span id="dirIzq">Quieto</span>)</span></div>
        <div class="tel-row"><span>Odometría / PWM:</span><span class="tel-val"><span id="odoIzq">0</span> p | PWM: <span id="pwmIzq">0</span></span></div>
      </div>

      <div class="motor-block">
        <div class="tel-row"><strong>Motor Derecho:</strong><span id="estDer" class="badge-ok">OK</span></div>
        <div class="tel-row"><span>Velocidad / Sentido:</span><span class="tel-val"><span id="frecDer">0.0</span> Hz (<span id="dirDer">Quieto</span>)</span></div>
        <div class="tel-row"><span>Odometría / PWM:</span><span class="tel-val"><span id="odoDer">0</span> p | PWM: <span id="pwmDer">0</span></span></div>
      </div>

      <div class="btn-row">
        <button class="btn-small" onclick="resetOdo()">🔄 Cero Odo</button>
        <button class="btn-small" onclick="calibrarImu()">🧭 Cero Gyro</button>
        <button class="btn-small" id="btnToggleSync" onclick="toggleSync()">⚖️ Hold: ON</button>
        <button class="btn-small" id="btnInvertYaw" onclick="invertYaw()">🔁 Polaridad: Normal</button>
      </div>
    </div>

    <div class="slider-container">
      <label style="font-size:0.88rem;">Potencia Aceleración</label>
      <input type="range" id="throttle" min="0" max="100" value="45" oninput="actualizarDisplay(this.value)">
      <div class="val-display"><span id="pctVal">45</span>% (<span id="voltVal">0.225</span> V)</div>
    </div>

    <div class="dist-box">
      <label style="font-size:0.9rem; font-weight:bold; color:#28a745; display:block; margin-bottom:6px;">
        📏 Desplazamiento Exacto (cm) y Dirección
      </label>
      <div style="display:flex; gap:6px; align-items:center;">
        <input type="number" id="inputCm" step="1" min="1" max="2000" value="100"
               style="width:95px; padding:9px 4px; border-radius:6px; border:none; font-size:1.15rem; text-align:center; font-weight:bold;">
        <button class="btn" style="flex:1; background:#28a745; padding:9px 4px; font-size:0.95rem;" onclick="ejecutarDistancia('FWD')">
          ⬆️ ADELANTE
        </button>
        <button class="btn" style="flex:1; background:#e67e22; padding:9px 4px; font-size:0.95rem;" onclick="ejecutarDistancia('REV')">
          ⬇️ ATRÁS
        </button>
      </div>
      <div class="btn-row" style="margin-top:8px;">
        <button class="btn-small" onclick="fijarCm(25)">25 cm</button>
        <button class="btn-small" onclick="fijarCm(50)">50 cm</button>
        <button class="btn-small" onclick="fijarCm(100)">100 cm</button>
        <button class="btn-small" onclick="fijarCm(200)">200 cm</button>
      </div>
    </div>

    <div class="dpad">
      <button class="btn btn-empty"></button>
      <button class="btn" onclick="enviarComando('FWD')">⬆️<small>Adelante</small></button>
      <button class="btn btn-empty"></button>
      <button class="btn" onclick="enviarComando('LEFT')">⬅️<small>Izq</small></button>
      <button class="btn btn-center" onclick="enviarComando('STOP')">⏹️<small>Parar</small></button>
      <button class="btn" onclick="enviarComando('RIGHT')">➡️<small>Der</small></button>
      <button class="btn btn-empty"></button>
      <button class="btn" onclick="enviarComando('REV')">⬇️<small>Atrás</small></button>
      <button class="btn btn-empty"></button>
      <button class="btn btn-stop" onclick="enviarComando('STOP')">🛑 DETENER TODO</button>
    </div>
  </div>

  <script>
    function actualizarDisplay(val) {
      document.getElementById("pctVal").innerText = val;
      let volt = ((val / 100) * 0.50).toFixed(3);
      document.getElementById("voltVal").innerText = volt;
    }
    function fijarCm(cm) {
      document.getElementById("inputCm").value = Math.round(cm);
    }
    function ejecutarDistancia(dir) {
      let cm = parseFloat(document.getElementById("inputCm").value);
      if (isNaN(cm) || cm <= 0) return;
      let pct = document.getElementById("throttle").value;
      fetch("/moveCm?cm=" + cm + "&dir=" + dir + "&speed=" + pct);
    }
    function enviarComando(cmd) {
      let pct = document.getElementById("throttle").value;
      fetch("/control?cmd=" + cmd + "&speed=" + pct);
    }
    function resetOdo() { fetch("/reset"); }
    function calibrarImu() { fetch("/calibrarImu"); }
    function toggleSync() { fetch("/toggleSync"); }
    function invertYaw() { fetch("/invertYaw"); }
    function textoSentido(val) {
      if (val > 0) return "⬆️ Adelante";
      if (val < 0) return "⬇️ Atrás";
      return "⏹️ Quieto";
    }
    setInterval(function() {
      fetch("/status").then(r => r.json()).then(d => {
        document.getElementById("distRec").innerText = d.distRec;
        document.getElementById("distObj").innerText = d.distObj;

        document.getElementById("frecIzq").innerText = d.frecIzq;
        document.getElementById("odoIzq").innerText = d.odoIzq;
        document.getElementById("pwmIzq").innerText = d.pwmIzq;
        document.getElementById("dirIzq").innerText = textoSentido(d.dirIzq);

        document.getElementById("frecDer").innerText = d.frecDer;
        document.getElementById("odoDer").innerText = d.odoDer;
        document.getElementById("pwmDer").innerText = d.pwmDer;
        document.getElementById("dirDer").innerText = textoSentido(d.dirDer);

        let bIzq = document.getElementById("estIzq");
        bIzq.innerText = d.okIzq ? "OK (" + d.rawIzq + ")" : "⚠️ CABLE (" + d.rawIzq + ")";
        bIzq.className = d.okIzq ? "badge-ok" : "badge-err";

        let bDer = document.getElementById("estDer");
        bDer.innerText = d.okDer ? "OK (" + d.rawDer + ")" : "⚠️ CABLE (" + d.rawDer + ")";
        bDer.className = d.okDer ? "badge-ok" : "badge-err";

        let bImu = document.getElementById("estImu");
        bImu.innerText = d.imuOk ? "Conectado (0x68)" : "⚠️ NO DETECTADO";
        bImu.className = d.imuOk ? "badge-ok" : "badge-err";

        document.getElementById("yawAct").innerText = d.yawAct;
        document.getElementById("yawObj").innerText = d.yawObj;
        document.getElementById("errYaw").innerText = d.errYaw;
        document.getElementById("syncEstado").innerText = d.syncEst;
        document.getElementById("adjPwm").innerText = (d.adjPwm > 0 ? "+" : "") + d.adjPwm;
        document.getElementById("btnToggleSync").innerText = d.syncOn ? "⚖️ Hold: ON" : "⚖️ Hold: OFF";
        document.getElementById("btnInvertYaw").innerText = d.invYaw ? "🔁 Polaridad: Invertida" : "🔁 Polaridad: Normal";
      }).catch(e => {});
    }, 300);
  </script>
</body>
</html>
)rawliteral";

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

void handleMoveCm() {
  if (server.hasArg("cm")) {
    float cm = server.arg("cm").toFloat();
    int speedPct = server.hasArg("speed") ? server.arg("speed").toInt() : 45;
    String dir = server.hasArg("dir") ? server.arg("dir") : "FWD";

    bool haciaAdelante = (dir != "REV") && (cm >= 0.0);
    iniciarDesplazamientoCm(abs(cm), haciaAdelante, speedPct);
    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Falta parametro cm");
  }
}

void handleControl() {
  if (server.hasArg("cmd") && server.hasArg("speed")) {
    String cmd = server.arg("cmd");
    int speedPct = server.arg("speed").toInt();

    modoDistanciaActivo = false;

    if (cmd == "FWD") setMotoresDirecto(speedPct, DIR_IZQ_AVANZAR, speedPct, DIR_DER_AVANZAR, "FWD");
    else if (cmd == "REV") setMotoresDirecto(speedPct, !DIR_IZQ_AVANZAR, speedPct, !DIR_DER_AVANZAR, "REV");
    else if (cmd == "LEFT") setMotoresDirecto(speedPct / 3, DIR_IZQ_AVANZAR, speedPct, DIR_DER_AVANZAR, "LEFT");
    else if (cmd == "RIGHT") setMotoresDirecto(speedPct, DIR_IZQ_AVANZAR, speedPct / 3, DIR_DER_AVANZAR, "RIGHT");
    else if (cmd == "STOP") setMotoresDirecto(0, dirActualIzq, 0, dirActualDer, "STOP");

    server.send(200, "text/plain", "OK");
  } else {
    server.send(400, "text/plain", "Error");
  }
}

void handleReset() {
  noInterrupts();
  odometriaNetaIzq = 0;
  odometriaNetaDer = 0;
  odoRefInicioRectaIzq = 0;
  odoRefInicioRectaDer = 0;
  interrupts();
  distanciaObjetivoCm = 0.0;
  server.send(200, "text/plain", "OK");
}

void handleCalibrarImu() {
  if (modoActual == "STOP") {
    iniciarYCalibrarMPU6050();
  } else {
    yawActual = 0.0;
    yawObjetivo = 0.0;
    errorYawIntegral = 0.0;
  }
  server.send(200, "text/plain", "OK");
}

void handleToggleSync() {
  syncHabilitada = !syncHabilitada;
  yawObjetivo = yawActual;
  errorYawIntegral = 0.0;
  ajustePwmAplicado = 0;
  noInterrupts();
  odoRefInicioRectaIzq = odometriaNetaIzq;
  odoRefInicioRectaDer = odometriaNetaDer;
  interrupts();
  server.send(200, "text/plain", "OK");
}

void handleInvertYaw() {
  invertirCorreccionYaw = !invertirCorreccionYaw;
  yawObjetivo = yawActual;
  errorYawIntegral = 0.0;
  ajustePwmAplicado = 0;
  noInterrupts();
  odoRefInicioRectaIzq = odometriaNetaIzq;
  odoRefInicioRectaDer = odometriaNetaDer;
  interrupts();
  server.send(200, "text/plain", "OK");
}

void handleStatus() {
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

  String json = "{";
  json += "\"distRec\":" + String(distRecorridaCm, 1) + ",";
  json += "\"distObj\":" + String(distanciaObjetivoCm, 1) + ",";
  json += "\"frecIzq\":" + String(frecActualIzq, 1) + ",";
  json += "\"frecDer\":" + String(frecActualDer, 1) + ",";
  json += "\"odoIzq\":" + String(pIzq) + ",";
  json += "\"odoDer\":" + String(pDer) + ",";
  json += "\"pwmIzq\":" + String(pwmActualIzq) + ",";
  json += "\"pwmDer\":" + String(pwmActualDer) + ",";
  json += "\"dirIzq\":" + String(ultimoSentidoIzq) + ",";
  json += "\"dirDer\":" + String(ultimoSentidoDer) + ",";
  json += "\"okIzq\":" + String(okIzq ? "true" : "false") + ",";
  json += "\"okDer\":" + String(okDer ? "true" : "false") + ",";
  json += "\"rawIzq\":" + String(rawIzq) + ",";
  json += "\"rawDer\":" + String(rawDer) + ",";
  json += "\"imuOk\":" + String(mpuConectado ? "true" : "false") + ",";
  json += "\"yawAct\":" + String(yawActual, 1) + ",";
  json += "\"yawObj\":" + String(yawObjetivo, 1) + ",";
  json += "\"errYaw\":" + String(errYaw, 1) + ",";
  json += "\"syncOn\":" + String(syncHabilitada ? "true" : "false") + ",";
  json += "\"invYaw\":" + String(invertirCorreccionYaw ? "true" : "false") + ",";
  json += "\"syncEst\":\"" + estadoSyncTexto + "\",";
  json += "\"adjPwm\":" + String(ajustePwmAplicado);
  json += "}";

  server.send(200, "application/json", json);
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

    ledcWrite(PIN_PWM_IZQ, pwmActualIzq);
    ledcWrite(PIN_PWM_DER, pwmActualDer);
  }
}

// --- LECTURA OPCIONAL POR MONITOR SERIE (POSITIVO = ADELANTE, NEGATIVO = ATRÁS) ---
void leerComandoSerial() {
  if (Serial.available() > 0) {
    String entrada = Serial.readStringUntil('\n');
    entrada.trim();
    float cm = entrada.toFloat();
    if (cm != 0.0) {
      bool adelante = (cm > 0.0);
      Serial.printf("%s %.1f cm al 45%%...\n", adelante ? "Avanzando" : "Retrocediendo", abs(cm));
      iniciarDesplazamientoCm(abs(cm), adelante, 45);
    }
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

  // 2. Inicializar comunicación serie y calibrar MPU6050 con los motores ya asegurados en 0V
  Serial.begin(115200);
  Serial0.begin(115200);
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

  // 4. Iniciar punto de acceso Wi-Fi y servidor web
  WiFi.softAP(ssid, password);

  server.on("/", []() { server.send(200, "text/html", index_html); });
  server.on("/moveCm", handleMoveCm);
  server.on("/control", handleControl);
  server.on("/status", handleStatus);
  server.on("/reset", handleReset);
  server.on("/calibrarImu", handleCalibrarImu);
  server.on("/toggleSync", handleToggleSync);
  server.on("/invertYaw", handleInvertYaw);
  server.begin();
}

void loop() {
  server.handleClient();
  leerComandoSerial();
  actualizarYawMPU6050();
  actualizarMedicionYSincronizacion();
}