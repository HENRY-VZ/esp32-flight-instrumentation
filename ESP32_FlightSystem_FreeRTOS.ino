/*
 * ============================================================
 *  FLIGHT INSTRUMENTATION SYSTEM — ESP32 + FreeRTOS
 * ============================================================
 *  Sensores:
 *    - MPU6050  (IMU — I2C  @ GPIO21/22)
 *    - BMP280   (Barométrico — I2C @ GPIO21/22)
 *    - NEO-6M   (GPS — UART2 @ GPIO16/17)
 *
 *  Arquitectura FreeRTOS (dual-core):
 *    Core 0 → taskGPS    (continuo, alta prioridad)
 *             taskOutput (JSON serial @ 20 Hz)
 *    Core 1 → taskIMU    (100 Hz, alta prioridad)
 *             taskBaro   (20 Hz)
 *             taskSystem (máquina de estados, batería)
 *
 *  Salida: JSON por Serial (115200 baud) cada 50ms
 *
 *  Librerías requeridas:
 *    - Adafruit MPU6050
 *    - Adafruit BMP280
 *    - Adafruit Unified Sensor
 *    - TinyGPSPlus (by Mikal Hart)
 * ============================================================
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

// ================================================================
//  CONFIGURACIÓN DE PINES
// ================================================================
#define GPS_RX_PIN      16      // ESP32 RX2 ← NEO-6M TX
#define GPS_TX_PIN      17      // ESP32 TX2 → NEO-6M RX
#define GPS_BAUD        9600
#define LED_PIN         2       // LED azul integrado
#define BAT_PIN         34      // ADC entrada batería (solo lectura)
#define I2C_SDA         21
#define I2C_SCL         22

// ================================================================
//  CONFIGURACIÓN DEL SISTEMA
// ================================================================
#define SEA_LEVEL_HPA   1013.25f
#define ALPHA           0.96f       // filtro complementario IMU
#define IMU_HZ          100         // frecuencia tarea IMU
#define OUTPUT_HZ       20          // frecuencia envío JSON
#define MIN_SATS_FIX    4           // satélites mínimos para fix válido
#define G_WARN          4.5f        // umbral G-Force alerta
#define TEMP_WARN       70.0f       // umbral temperatura alerta °C
#define BAT_R1          100000.0f   // resistor divisor alto (100kΩ)
#define BAT_R2          47000.0f    // resistor divisor bajo (47kΩ)
#define CALIB_SAMPLES   200         // muestras de calibración IMU

// ================================================================
//  MÁQUINA DE ESTADOS
// ================================================================
typedef enum {
  STATE_INIT        = 0,
  STATE_CALIBRATING = 1,
  STATE_ARMED       = 2,
  STATE_FLIGHT      = 3,
  STATE_DESCENT     = 4,
  STATE_LANDED      = 5,
  STATE_ERROR       = 6
} FlightState;

const char* STATE_NAMES[] = {
  "INIT", "CALIBRATING", "ARMED",
  "FLIGHT", "DESCENT", "LANDED", "ERROR"
};

// ================================================================
//  ESTRUCTURA DE DATOS COMPARTIDOS (protegida por mutex)
// ================================================================
typedef struct {
  // IMU
  float roll;
  float pitch;
  float yaw;
  float ax, ay, az;
  float gx, gy, gz;
  float imuTemp;
  float gForce;

  // Barométrico
  float pressure;
  float baroTemp;
  float altitudeRel;
  float altitudeAbs;
  float vSpeed;

  // GPS
  double lat;
  double lon;
  float  gpsAlt;
  float  speedKmh;
  float  course;
  int    satellites;
  float  hdop;
  bool   fixValid;
  int    fixType;

  // Sistema
  FlightState state;
  float  batteryV;
  int    errIMU;
  int    errBaro;
  int    errGPS;
  int    errSD;
  float  loopTimeMs;
  uint32_t uptimeS;
  bool   armed;
} TelemetryData;

// ================================================================
//  VARIABLES GLOBALES
// ================================================================

// Objetos de sensores
Adafruit_MPU6050  mpu;
Adafruit_BMP280   bmp;
TinyGPSPlus       gps;
HardwareSerial    gpsSerial(2);

// Sincronización FreeRTOS
SemaphoreHandle_t dataMutex;        // protege TelemetryData
SemaphoreHandle_t i2cMutex;         // protege el bus I2C compartido
SemaphoreHandle_t serialMutex;      // protege Serial.print

// Datos compartidos
TelemetryData tData;

// Variables internas de la tarea IMU (no compartidas)
static float _roll      = 0.0f;
static float _pitch     = 0.0f;
static float _yaw       = 0.0f;
static float _gxOff     = 0.0f;
static float _gyOff     = 0.0f;
static float _gzOff     = 0.0f;
static unsigned long _lastImuUs = 0;

// Variables internas de la tarea Baro
static float _altBaseline = 0.0f;
static float _prevAlt     = 0.0f;
static float _vSpeed      = 0.0f;
static float _maxAlt      = 0.0f;

// Flags de inicialización
static volatile bool _mpuOk  = false;
static volatile bool _bmpOk  = false;
static volatile bool _sysReady = false;

// ================================================================
//  PROTOTIPOS
// ================================================================
void taskIMU    (void* pvParameters);
void taskBaro   (void* pvParameters);
void taskGPS    (void* pvParameters);
void taskSystem (void* pvParameters);
void taskOutput (void* pvParameters);

bool     initMPU6050();
bool     initBMP280();
void     initGPS();
void     calibrateIMU();
void     setupBaseline();
float    readBatteryVoltage();
void     updateStateMachine(TelemetryData* d);
void     sendJSON(const TelemetryData* d);
void     blinkLED(int times, int ms);


// ================================================================
//  SETUP — Inicialización y arranque de tareas
// ================================================================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // Bus I2C
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);

  // Inicializar estructura de datos en cero
  memset(&tData, 0, sizeof(TelemetryData));
  tData.state    = STATE_INIT;
  tData.batteryV = 4.2f;
  tData.hdop     = 99.9f;
  tData.pressure = SEA_LEVEL_HPA;

  // Crear semáforos / mutex
  dataMutex   = xSemaphoreCreateMutex();
  i2cMutex    = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateMutex();

  if (!dataMutex || !i2cMutex || !serialMutex) {
    Serial.println("{\"error\":\"Fallo al crear mutex\"}");
    while (true) delay(1000);
  }

  // Señal de arranque
  blinkLED(3, 100);
  Serial.println("{\"info\":\"FLIGHT SYSTEM BOOT — FreeRTOS\"}");

  // Inicializar sensores (antes de lanzar tareas)
  _mpuOk = initMPU6050();
  _bmpOk = initBMP280();
  initGPS();
  calibrateIMU();
  setupBaseline();
  _sysReady = true;

  // ── Crear tareas ──────────────────────────────────────────────
  //
  //  xTaskCreatePinnedToCore(
  //    función,   nombre,   stack(bytes), param, prioridad, handle, core
  //  )
  //  Prioridades: 1=baja … 5=alta  (configMAX_PRIORITIES-1 = máxima)
  //
  xTaskCreatePinnedToCore(
    taskIMU,    "IMU",    4096, NULL, 5, NULL, 1);  // Core 1, prioridad máx

  xTaskCreatePinnedToCore(
    taskBaro,   "BARO",   3072, NULL, 3, NULL, 1);  // Core 1

  xTaskCreatePinnedToCore(
    taskGPS,    "GPS",    4096, NULL, 4, NULL, 0);  // Core 0, alta prioridad

  xTaskCreatePinnedToCore(
    taskSystem, "SYS",    3072, NULL, 2, NULL, 0);  // Core 0

  xTaskCreatePinnedToCore(
    taskOutput, "OUT",    4096, NULL, 1, NULL, 0);  // Core 0, baja prioridad

  // El loop queda suspendido — FreeRTOS toma el control
}

void loop() {
  vTaskDelay(portMAX_DELAY);
}


// ================================================================
//  TAREA IMU — Core 1, 100 Hz
// ================================================================
void taskIMU(void* pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / IMU_HZ);
  unsigned long lastUs = micros();

  for (;;) {
    // dt real en segundos
    unsigned long nowUs = micros();
    float dt = (nowUs - lastUs) / 1000000.0f;
    if (dt <= 0 || dt > 0.5f) dt = 1.0f / IMU_HZ;
    lastUs = nowUs;

    // Tomar bus I2C
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(8)) == pdTRUE) {
      sensors_event_t accel, gyro, temp;
      bool ok = mpu.getEvent(&accel, &gyro, &temp);
      xSemaphoreGive(i2cMutex);

      if (ok) {
        // Aceleración m/s²
        float ax = accel.acceleration.x;
        float ay = accel.acceleration.y;
        float az = accel.acceleration.z;

        // Giroscopio deg/s (corregido offset)
        float gx = (gyro.gyro.x - _gxOff) * RAD_TO_DEG;
        float gy = (gyro.gyro.y - _gyOff) * RAD_TO_DEG;
        float gz = (gyro.gyro.z - _gzOff) * RAD_TO_DEG;

        // Ángulos del acelerómetro
        float accRoll  = atan2f(ay, az) * RAD_TO_DEG;
        float accPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * RAD_TO_DEG;

        // Filtro complementario
        _roll  = ALPHA * (_roll  + gx * dt) + (1.0f - ALPHA) * accRoll;
        _pitch = ALPHA * (_pitch + gy * dt) + (1.0f - ALPHA) * accPitch;
        _yaw  += gz * dt;
        if (_yaw >  180.0f) _yaw -= 360.0f;
        if (_yaw < -180.0f) _yaw += 360.0f;

        float gForce = sqrtf(ax*ax + ay*ay + az*az) / 9.81f;
        float imTemp = temp.temperature;

        // Escribir datos compartidos
        if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(4)) == pdTRUE) {
          tData.roll    = _roll;
          tData.pitch   = _pitch;
          tData.yaw     = _yaw;
          tData.ax      = ax;
          tData.ay      = ay;
          tData.az      = az;
          tData.gx      = gx;
          tData.gy      = gy;
          tData.gz      = gz;
          tData.imuTemp = imTemp;
          tData.gForce  = gForce;
          xSemaphoreGive(dataMutex);
        }
      } else {
        if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(4)) == pdTRUE) {
          tData.errIMU++;
          xSemaphoreGive(dataMutex);
        }
      }
    }

    vTaskDelayUntil(&lastWake, period);
  }
}


// ================================================================
//  TAREA BARÓMETRO — Core 1, 20 Hz
// ================================================================
void taskBaro(void* pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / OUTPUT_HZ);
  float prevTime = 0;

  for (;;) {
    float dt = 1.0f / OUTPUT_HZ;

    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(15)) == pdTRUE) {
      float rawPress = bmp.readPressure();
      float rawTemp  = bmp.readTemperature();
      float rawAlt   = bmp.readAltitude(SEA_LEVEL_HPA);
      xSemaphoreGive(i2cMutex);

      if (!isnan(rawPress) && rawPress > 30000.0f) {
        float pressure  = rawPress / 100.0f;     // Pa → hPa
        float altAbs    = rawAlt;
        float altRel    = rawAlt - _altBaseline;

        // Velocidad vertical con filtro paso bajo
        float rawVS = (altAbs - _prevAlt) / dt;
        _vSpeed     = _vSpeed * 0.85f + rawVS * 0.15f;
        _prevAlt    = altAbs;

        if (altRel > _maxAlt) _maxAlt = altRel;

        if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(4)) == pdTRUE) {
          tData.pressure    = pressure;
          tData.baroTemp    = rawTemp;
          tData.altitudeAbs = altAbs;
          tData.altitudeRel = altRel;
          tData.vSpeed      = _vSpeed;
          xSemaphoreGive(dataMutex);
        }
      } else {
        if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(4)) == pdTRUE) {
          tData.errBaro++;
          xSemaphoreGive(dataMutex);
        }
      }
    }

    vTaskDelayUntil(&lastWake, period);
  }
}


// ================================================================
//  TAREA GPS — Core 0, continua
// ================================================================
void taskGPS(void* pvParameters) {
  uint32_t noFixCount = 0;

  for (;;) {
    // Leer todos los bytes disponibles del UART GPS
    while (gpsSerial.available() > 0) {
      gps.encode(gpsSerial.read());
    }

    // Extraer datos parseados y copiar a estructura compartida
    int    sats     = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
    float  hdop     = gps.hdop.isValid()       ? gps.hdop.hdop()             : 99.9f;
    bool   valid    = gps.location.isValid() && sats >= MIN_SATS_FIX;
    int    fixType  = valid ? 3 : (sats > 0 ? 1 : 0);

    double lat_v    = valid ? gps.location.lat()                     : 0.0;
    double lon_v    = valid ? gps.location.lng()                     : 0.0;
    float  alt_v    = (valid && gps.altitude.isValid()) ? (float)gps.altitude.meters() : 0.0f;
    float  spd_v    = (valid && gps.speed.isValid())    ? (float)gps.speed.kmph()      : 0.0f;
    float  crs_v    = (valid && gps.course.isValid() && spd_v > 2.0f)
                      ? (float)gps.course.deg() : -1.0f;

    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
      tData.satellites = sats;
      tData.hdop       = hdop;
      tData.fixValid   = valid;
      tData.fixType    = fixType;

      if (valid) {
        tData.lat      = lat_v;
        tData.lon      = lon_v;
        tData.gpsAlt   = alt_v;
        tData.speedKmh = spd_v;
        if (crs_v >= 0.0f) {
          tData.course = crs_v;
          // Sincronizar yaw del IMU con GPS cuando hay fix y movimiento
          _yaw = crs_v;
          tData.yaw = crs_v;
        }
        noFixCount = 0;
      } else {
        noFixCount++;
        // Contar como error solo tras 30s de uptime
        if (tData.uptimeS > 30 && noFixCount % 200 == 0) {
          tData.errGPS++;
        }
      }
      xSemaphoreGive(dataMutex);
    }

    // Cede CPU brevemente — no bloquea ni espera
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}


// ================================================================
//  TAREA SISTEMA — Core 0, 10 Hz
//  Máquina de estados, batería, LED, uptime
// ================================================================
void taskSystem(void* pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(100);  // 10 Hz

  for (;;) {
    float  batV   = readBatteryVoltage();
    uint32_t now  = millis() / 1000;

    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(8)) == pdTRUE) {
      tData.batteryV = batV;
      tData.uptimeS  = now;

      // Copiar snapshot para la máquina de estados
      TelemetryData snap = tData;
      xSemaphoreGive(dataMutex);

      // Calcular nuevo estado
      updateStateMachine(&snap);

      // Escribir nuevo estado
      if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(4)) == pdTRUE) {
        tData.state = snap.state;
        tData.armed = (snap.state >= STATE_ARMED);
        xSemaphoreGive(dataMutex);
      }
    }

    // LED según estado
    FlightState st;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(4)) == pdTRUE) {
      st = tData.state;
      xSemaphoreGive(dataMutex);
    }

    uint32_t ms = millis();
    switch (st) {
      case STATE_ARMED:
        digitalWrite(LED_PIN, (ms / 200) % 2);   break;  // rápido
      case STATE_FLIGHT:
        digitalWrite(LED_PIN, (ms / 500) % 2);   break;  // lento
      case STATE_DESCENT:
        digitalWrite(LED_PIN, (ms / 100) % 2);   break;  // muy rápido
      case STATE_LANDED:
        digitalWrite(LED_PIN, HIGH);             break;  // fijo
      case STATE_ERROR:
        digitalWrite(LED_PIN, (ms / 80) % 2);    break;  // frenético
      default:
        digitalWrite(LED_PIN, LOW);              break;
    }

    vTaskDelayUntil(&lastWake, period);
  }
}


// ================================================================
//  TAREA OUTPUT — Core 0, 20 Hz
//  Envía JSON por Serial
// ================================================================
void taskOutput(void* pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / OUTPUT_HZ);
  unsigned long lastMs = millis();

  for (;;) {
    unsigned long now   = millis();
    float loopMs        = (float)(now - lastMs);
    lastMs              = now;

    // Hacer copia local para no bloquear mutex durante el print
    TelemetryData snap;
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(8)) == pdTRUE) {
      snap = tData;
      snap.loopTimeMs = loopMs;
      xSemaphoreGive(dataMutex);
    }

    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
      sendJSON(&snap);
      xSemaphoreGive(serialMutex);
    }

    vTaskDelayUntil(&lastWake, period);
  }
}


// ================================================================
//  INICIALIZACIÓN MPU6050
// ================================================================
bool initMPU6050() {
  if (!mpu.begin()) {
    Serial.println("{\"error\":\"MPU6050 no encontrado\"}");
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      tData.state = STATE_ERROR;
      tData.errIMU++;
      xSemaphoreGive(dataMutex);
    }
    return false;
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  Serial.println("{\"info\":\"MPU6050 OK\"}");
  return true;
}


// ================================================================
//  INICIALIZACIÓN BMP280
// ================================================================
bool initBMP280() {
  bool found = bmp.begin(0x76);
  if (!found) found = bmp.begin(0x77);
  if (!found) {
    Serial.println("{\"error\":\"BMP280 no encontrado\"}");
    if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      tData.errBaro++;
      xSemaphoreGive(dataMutex);
    }
    return false;
  }
  bmp.setSampling(
    Adafruit_BMP280::MODE_NORMAL,
    Adafruit_BMP280::SAMPLING_X2,
    Adafruit_BMP280::SAMPLING_X16,
    Adafruit_BMP280::FILTER_X16,
    Adafruit_BMP280::STANDBY_MS_500
  );
  Serial.println("{\"info\":\"BMP280 OK\"}");
  return true;
}


// ================================================================
//  INICIALIZACIÓN GPS
// ================================================================
void initGPS() {
  gpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial.println("{\"info\":\"GPS UART2 OK\"}");
}


// ================================================================
//  CALIBRACIÓN IMU (promedio de offsets de giroscopio)
// ================================================================
void calibrateIMU() {
  if (!_mpuOk) return;

  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    tData.state = STATE_CALIBRATING;
    xSemaphoreGive(dataMutex);
  }

  Serial.println("{\"info\":\"Calibrando IMU...\"}");
  float sx = 0, sy = 0, sz = 0;

  for (int i = 0; i < CALIB_SAMPLES; i++) {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);
    sx += g.gyro.x;
    sy += g.gyro.y;
    sz += g.gyro.z;
    delay(5);
  }

  _gxOff = sx / CALIB_SAMPLES;
  _gyOff = sy / CALIB_SAMPLES;
  _gzOff = sz / CALIB_SAMPLES;

  Serial.println("{\"info\":\"Calibracion completa\"}");
}


// ================================================================
//  ESTABLECER ALTITUD BASE
// ================================================================
void setupBaseline() {
  if (!_bmpOk) return;
  float sum = 0;
  for (int i = 0; i < 20; i++) {
    sum += bmp.readAltitude(SEA_LEVEL_HPA);
    delay(50);
  }
  _altBaseline = sum / 20.0f;
  _prevAlt     = _altBaseline;
  Serial.printf("{\"info\":\"Altitud base: %.2f m\"}\n", _altBaseline);

  if (xSemaphoreTake(dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
    tData.state = STATE_ARMED;
    xSemaphoreGive(dataMutex);
  }
  blinkLED(5, 80);
}


// ================================================================
//  LECTURA DE BATERÍA (divisor de voltaje en GPIO34)
// ================================================================
float readBatteryVoltage() {
  int   raw  = analogRead(BAT_PIN);
  float vADC = (raw / 4095.0f) * 3.3f;
  float vBat = vADC * (BAT_R1 + BAT_R2) / BAT_R2;
  return constrain(vBat, 2.8f, 4.25f);
}


// ================================================================
//  MÁQUINA DE ESTADOS
//  Recibe puntero a snapshot — modifica snap.state
// ================================================================
void updateStateMachine(TelemetryData* d) {
  static FlightState prev = STATE_INIT;
  static uint32_t    landedConfirmMs = 0;

  switch (d->state) {

    case STATE_ARMED:
      // Detectar despegue
      if (d->altitudeRel > 5.0f || d->gForce > 1.8f) {
        d->state = STATE_FLIGHT;
      }
      if (d->errIMU > 10 || d->errBaro > 10) {
        d->state = STATE_ERROR;
      }
      break;

    case STATE_FLIGHT:
      if (_maxAlt < d->altitudeRel) _maxAlt = d->altitudeRel;
      // Detectar descenso sostenido
      if (d->vSpeed < -1.5f && d->altitudeRel < (_maxAlt - 10.0f)) {
        d->state = STATE_DESCENT;
      }
      break;

    case STATE_DESCENT:
      // Detectar aterrizaje — confirmar durante 1 segundo
      if (d->altitudeRel < 3.0f
          && fabsf(d->vSpeed) < 0.5f
          && d->gForce > 0.8f && d->gForce < 1.3f) {
        if (landedConfirmMs == 0) {
          landedConfirmMs = millis();
        } else if (millis() - landedConfirmMs > 1000) {
          d->state = STATE_LANDED;
        }
      } else {
        landedConfirmMs = 0;
      }
      // ¿Volvió a subir?
      if (d->vSpeed > 2.0f) {
        d->state      = STATE_FLIGHT;
        landedConfirmMs = 0;
      }
      break;

    case STATE_ERROR:
      // Intentar recuperar si los errores se estabilizan
      if (d->errIMU < 5 && d->errBaro < 5) {
        d->state = STATE_ARMED;
      }
      break;

    case STATE_LANDED:
      // Estado final — no cambiar
      break;

    default:
      break;
  }
}


// ================================================================
//  ENVÍO DE JSON POR SERIAL
//  Recibe puntero a snapshot constante
// ================================================================
void sendJSON(const TelemetryData* d) {
  Serial.print(F("{"));

  // IMU
  Serial.print(F("\"roll\":")); Serial.print(d->roll, 2);        Serial.print(F(","));
  Serial.print(F("\"pitch\":")); Serial.print(d->pitch, 2);      Serial.print(F(","));
  Serial.print(F("\"yaw\":")); Serial.print(d->yaw, 2);          Serial.print(F(","));
  Serial.print(F("\"ax\":")); Serial.print(d->ax, 3);            Serial.print(F(","));
  Serial.print(F("\"ay\":")); Serial.print(d->ay, 3);            Serial.print(F(","));
  Serial.print(F("\"az\":")); Serial.print(d->az, 3);            Serial.print(F(","));
  Serial.print(F("\"gx\":")); Serial.print(d->gx, 3);            Serial.print(F(","));
  Serial.print(F("\"gy\":")); Serial.print(d->gy, 3);            Serial.print(F(","));
  Serial.print(F("\"gz\":")); Serial.print(d->gz, 3);            Serial.print(F(","));
  Serial.print(F("\"imu_temp\":")); Serial.print(d->imuTemp, 1); Serial.print(F(","));
  Serial.print(F("\"g_force\":")); Serial.print(d->gForce, 3);   Serial.print(F(","));

  // Barométrico
  Serial.print(F("\"pressure\":")); Serial.print(d->pressure, 2);       Serial.print(F(","));
  Serial.print(F("\"baro_temp\":")); Serial.print(d->baroTemp, 1);      Serial.print(F(","));
  Serial.print(F("\"altitude\":")); Serial.print(d->altitudeRel, 2);    Serial.print(F(","));
  Serial.print(F("\"altitude_abs\":")); Serial.print(d->altitudeAbs, 2);Serial.print(F(","));
  Serial.print(F("\"vspeed\":")); Serial.print(d->vSpeed, 3);           Serial.print(F(","));

  // GPS
  Serial.print(F("\"lat\":")); Serial.print(d->lat, 6);             Serial.print(F(","));
  Serial.print(F("\"lon\":")); Serial.print(d->lon, 6);             Serial.print(F(","));
  Serial.print(F("\"gps_alt\":")); Serial.print(d->gpsAlt, 1);     Serial.print(F(","));
  Serial.print(F("\"speed_kmh\":")); Serial.print(d->speedKmh, 1); Serial.print(F(","));
  Serial.print(F("\"course\":")); Serial.print(d->course, 1);       Serial.print(F(","));
  Serial.print(F("\"satellites\":")); Serial.print(d->satellites);  Serial.print(F(","));
  Serial.print(F("\"hdop\":")); Serial.print(d->hdop, 2);           Serial.print(F(","));
  Serial.print(F("\"fix_valid\":")); Serial.print(d->fixValid ? "true" : "false"); Serial.print(F(","));
  Serial.print(F("\"fix_type\":")); Serial.print(d->fixType);       Serial.print(F(","));

  // Sistema
  Serial.print(F("\"state\":\"")); Serial.print(STATE_NAMES[d->state]); Serial.print(F("\","));
  Serial.print(F("\"battery_v\":")); Serial.print(d->batteryV, 3);   Serial.print(F(","));
  Serial.print(F("\"err_imu\":")); Serial.print(d->errIMU);           Serial.print(F(","));
  Serial.print(F("\"err_baro\":")); Serial.print(d->errBaro);         Serial.print(F(","));
  Serial.print(F("\"err_gps\":")); Serial.print(d->errGPS);           Serial.print(F(","));
  Serial.print(F("\"err_sd\":")); Serial.print(d->errSD);             Serial.print(F(","));
  Serial.print(F("\"loop_ms\":")); Serial.print(d->loopTimeMs, 1);    Serial.print(F(","));
  Serial.print(F("\"uptime\":")); Serial.print(d->uptimeS);           Serial.print(F(","));
  Serial.print(F("\"armed\":")); Serial.print(d->armed ? "true" : "false");

  Serial.println(F("}"));
}


// ================================================================
//  UTILIDAD: parpadeo LED (solo usar antes de lanzar tareas)
// ================================================================
void blinkLED(int times, int ms) {
  for (int i = 0; i < times; i++) {
    digitalWrite(LED_PIN, HIGH); delay(ms);
    digitalWrite(LED_PIN, LOW);  delay(ms);
  }
}
