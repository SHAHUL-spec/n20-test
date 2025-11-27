#include <Arduino.h>
#include <Wire.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <arduinoFFT.h>
#include <math.h>
#include <driver/ledc.h>
#include <esp_task_wdt.h>

// =====================================================
// CONFIG
// =====================================================
#define SAMPLES 64                  // smaller window -> faster response
#define SAMPLE_RATE 250             // Hz
#define ENCODER_PPR 200
#define DEBUG_ENABLED 1
#define MOTOR_TEST_MODE 0
#define CALIBRATION_SAMPLES 25      // ~1.6 s at ~15 Hz DSP
#define WIFI_CONNECT_TIMEOUT_MS 30000

// I2C
#define I2C_SDA 5
#define I2C_SCL 6

// Encoders (not used right now)
#define M0_ENC_A 2
#define M0_ENC_B 3
#define M1_ENC_A 0
#define M1_ENC_B 1

// Motor0 (L293D, single channel)
#define M0_EN_PIN 7   // EN1 -> PWM
#define M0_IN1_PIN 8  // IN1
#define M0_IN2_PIN 9  // IN2

// Motor1 pins (optional / second channel)
#define M1_EN_PIN 10
#define M1_IN1_PIN 8
#define M1_IN2_PIN 10

#define PWM_FREQ 20000
#define PWM_RES 8
#define PWM_CH_M0 0
#define PWM_CH_M1 1

// ===== WiFi =====
const char* ssid     = "Sky Net";
const char* password = "nizam@kollam";

// =====================================================
// GLOBALS
// =====================================================
Adafruit_MPU6050 mpu1, mpu2;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// Sensor data
struct SensorReading {
  float ax, ay, az;
  float gx, gy, gz;
  float magnitude;
};

static SensorReading sensor1Buffer[SAMPLES];
static SensorReading sensor2Buffer[SAMPLES];

// DSP / FFT
static double vReal[SAMPLES];
static double vImag[SAMPLES];
arduinoFFT FFT(vReal, vImag, SAMPLES, SAMPLE_RATE);

// Tremor analysis results
struct TremorResult {
  float  dominantFreq;
  float  amplitude;
  float  rms;
  float  consistency;
  bool   isTremor;
  String classification;
  float  confidence;
};

TremorResult tremorResults[2];
float rmsBaseline[2]   = {0.0f, 0.0f};
bool  isCalibrated     = false;
int   calibrationCount = 0;

// Biquad filter states
struct BiquadState {
  float x1, x2, y1, y2;
};
static BiquadState hpState[2] = {{0, 0, 0, 0}, {0, 0, 0, 0}};
static BiquadState lpState[2] = {{0, 0, 0, 0}, {0, 0, 0, 0}};
static float tmpFiltered[SAMPLES];

// Motor control
volatile long encCount0 = 0;
volatile long encCount1 = 0;
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
float motorRPM[2] = {0.0f, 0.0f};
float motorCmd[2] = {0.0f, 0.0f};

struct PIDState {
  float kp, ki, kd;
  float integral;
  float lastError;
};
PIDState pidState[2];

portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

// Boot status
struct BootStatus {
  bool i2c_ok;
  bool mpu1_ok;
  bool mpu2_ok;
  bool encoder0_ok;
  bool encoder1_ok;
  bool motor0_ok;
  bool motor1_ok;
  bool wifi_ok;
} bootStatus = {false, false, false, false, false, false, false, false};

// =====================================================
// UTILITIES
// =====================================================
void debugPrint(const char* msg) {
  if (DEBUG_ENABLED) Serial.println(msg);
}

void debugPrintf(const char* fmt, ...) {
  if (!DEBUG_ENABLED) return;
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);
  Serial.println(buf);
}

static inline double clipd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static inline float clipf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// =====================================================
// INTERRUPTS (encoders disabled for now)
// =====================================================
void IRAM_ATTR encoder0_ISR() { return; }
void IRAM_ATTR encoder1_ISR() { return; }

// =====================================================
// I2C / SENSORS
// =====================================================
bool testI2CConnection() {
  debugPrint("[BOOT] Testing I2C bus...");
  byte count = 0;
  for (byte i = 1; i < 127; i++) {
    Wire.beginTransmission(i);
    if (Wire.endTransmission() == 0) {
      debugPrintf("  Found device at 0x%02X", i);
      count++;
    }
    if ((i & 0x0F) == 0) {
      delay(1);
    }
  }
  debugPrintf("  Total devices: %d", count);
  return count > 0;
}

bool sensorInit() {
  debugPrint("[BOOT] Initializing sensors...");
  
  if (!mpu1.begin(0x68)) {
    if (!mpu1.begin(0x69)) {
      debugPrint("  ✗ MPU1 failed");
      return false;
    }
  }
  debugPrint("  ✓ MPU1 initialized");
  
  if (!mpu2.begin(0x69)) {
    if (!mpu2.begin(0x68)) {
      debugPrint("  ✗ MPU2 failed");
      return false;
    }
  }
  debugPrint("  ✓ MPU2 initialized");
  
  mpu1.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu1.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu1.setFilterBandwidth(MPU6050_BAND_21_HZ);
  
  mpu2.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu2.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu2.setFilterBandwidth(MPU6050_BAND_21_HZ);
  
  bootStatus.mpu1_ok = true;
  bootStatus.mpu2_ok = true;
  return true;
}

SensorReading readSensor(Adafruit_MPU6050& mpu) {
  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);
  SensorReading r;
  r.ax = a.acceleration.x;
  r.ay = a.acceleration.y;
  r.az = a.acceleration.z;
  r.gx = g.gyro.x;
  r.gy = g.gyro.y;
  r.gz = g.gyro.z;
  r.magnitude = sqrtf(r.ax * r.ax + r.ay * r.ay + r.az * r.az);
  return r;
}

// WDT-safe sampling
void readSensorBlock() {
  const TickType_t samplePeriodTicks = pdMS_TO_TICKS(1000 / SAMPLE_RATE); // 4 ms
  TickType_t lastWakeTime = xTaskGetTickCount();

  for (int i = 0; i < SAMPLES; i++) {
    SensorReading s1 = readSensor(mpu1);
    SensorReading s2 = readSensor(mpu2);

    portENTER_CRITICAL(&dataMux);
    sensor1Buffer[i] = s1;
    sensor2Buffer[i] = s2;
    portEXIT_CRITICAL(&dataMux);

    vTaskDelayUntil(&lastWakeTime, samplePeriodTicks);
  }
}

// =====================================================
// DSP / FILTERS
// =====================================================
float highpass3Hz_biquad(float x, BiquadState& s) {
  const float a0 = 0.9390625f, a1 = -1.878125f, a2 = 0.9390625f;
  const float b1 = -1.873028f, b2 = 0.878676f;
  float y = a0 * x + a1 * s.x1 + a2 * s.x2 - b1 * s.y1 - b2 * s.y2;
  s.x2 = s.x1;
  s.x1 = x;
  s.y2 = s.y1;
  s.y1 = y;
  return y;
}

float lowpass12Hz_biquad(float x, BiquadState& s) {
  const float a0 = 0.020083f, a1 = 0.040166f, a2 = 0.020083f;
  const float b1 = -1.56102f, b2 = 0.64135f;
  float y = a0 * x + a1 * s.x1 + a2 * s.x2 - b1 * s.y1 - b2 * s.y2;
  s.x2 = s.x1;
  s.x1 = x;
  s.y2 = s.y1;
  s.y1 = y;
  return y;
}

float bandpass3to12_forSensor(float x, int idx) {
  float hp = highpass3Hz_biquad(x, hpState[idx]);
  return lowpass12Hz_biquad(hp, lpState[idx]);
}

float computeRMS(const float* arr) {
  float s = 0.0f;
  for (int i = 0; i < SAMPLES; i++) s += arr[i] * arr[i];
  return sqrtf(s / (float)SAMPLES);
}

TremorResult analyzeTremorBlock(float* data, int sensorIdx) {
  TremorResult r;
  
  // Bandpass filter
  for (int i = 0; i < SAMPLES; i++) {
    tmpFiltered[i] = bandpass3to12_forSensor(data[i], sensorIdx);
    if ((i & 31) == 0) taskYIELD(); // avoid WDT
  }
  
  r.rms = computeRMS(tmpFiltered);
  
  // FFT
  for (int i = 0; i < SAMPLES; i++) {
    vReal[i] = (double)tmpFiltered[i];
    vImag[i] = 0.0;
  }

  FFT.Windowing(vReal, SAMPLES, FFT_WIN_TYP_HANN, FFT_FORWARD);
  FFT.Compute(vReal, vImag, SAMPLES, FFT_FORWARD);
  FFT.ComplexToMagnitude(vReal, vImag, SAMPLES);
  
  // Find dominant frequency in 3–12 Hz
  const float freqRes = (float)SAMPLE_RATE / (float)SAMPLES;
  int minBin = max(1, (int)floorf(3.0f / freqRes));
  int maxBin = min((int)(SAMPLES / 2 - 1), (int)ceilf(12.0f / freqRes));
  float maxAmp = 0.0f;
  int maxIndex = minBin;
  
  for (int b = minBin; b <= maxBin; ++b) {
    float amp = (float)vReal[b];
    if (amp > maxAmp) {
      maxAmp = amp;
      maxIndex = b;
    }
  }
  
  r.dominantFreq = maxIndex * freqRes;
  r.amplitude    = maxAmp;
  
  float fund  = (float)vReal[maxIndex];
  float harm2 = 0.0f;
  float harm3 = 0.0f;
  if (maxIndex * 2 <= SAMPLES / 2 - 1) harm2 = (float)vReal[maxIndex * 2];
  if (maxIndex * 3 <= SAMPLES / 2 - 1) harm3 = (float)vReal[maxIndex * 3];
  float denom = fund + harm2 + harm3 + 1e-9f;
  r.consistency = denom > 0.0f ? fund / denom : 0.0f;
  
  r.isTremor   = false;
  r.confidence = 0.0f;
  
  const float RMS_THRESHOLD = 0.5f;
  if (r.rms > RMS_THRESHOLD && r.dominantFreq >= 3.0f && r.dominantFreq <= 12.0f) {
    float ampScore  = clipf(r.amplitude / (r.rms + 1e-6f), 0.0f, 2.0f);
    float consScore = clipf(r.consistency, 0.0f, 1.0f);
    float rmsScore  = clipf(r.rms / (RMS_THRESHOLD * 2.0f), 0.0f, 1.0f);
    r.confidence    = ampScore * 0.4f + consScore * 0.4f + rmsScore * 0.2f;
    if (r.confidence > 0.4f) r.isTremor = true;
  }
  
  if (!r.isTremor) {
    r.classification = "Normal";
  } else if (r.dominantFreq <= 6.0f) {
    r.classification = "Rest Tremor";
  } else if (r.dominantFreq <= 9.0f) {
    r.classification = "Action Tremor";
  } else {
    r.classification = "High-Freq Tremor";
  }
  
  return r;
}

// =====================================================
// MOTORS (L293D)
// =====================================================
void motorInitPins() {
  debugPrint("[BOOT] Initializing motors...");
  
  ledcSetup(PWM_CH_M0, PWM_FREQ, PWM_RES);
  ledcAttachPin(M0_EN_PIN, PWM_CH_M0);
  
  ledcSetup(PWM_CH_M1, PWM_FREQ, PWM_RES);
  ledcAttachPin(M1_EN_PIN, PWM_CH_M1);
  
  pinMode(M0_IN1_PIN, OUTPUT);
  pinMode(M0_IN2_PIN, OUTPUT);
  pinMode(M1_IN1_PIN, OUTPUT);
  pinMode(M1_IN2_PIN, OUTPUT);
  
  pinMode(M0_ENC_A, INPUT_PULLUP);
  pinMode(M0_ENC_B, INPUT_PULLUP);
  pinMode(M1_ENC_A, INPUT_PULLUP);
  pinMode(M1_ENC_B, INPUT_PULLUP);
  
  delay(50);
  int a0 = digitalRead(M0_ENC_A);
  int b0 = digitalRead(M0_ENC_B);
  int a1 = digitalRead(M1_ENC_A);
  int b1 = digitalRead(M1_ENC_B);
  
  bootStatus.encoder0_ok = (a0 == 1 || b0 == 1);
  bootStatus.encoder1_ok = (a1 == 1 || b1 == 1);
  bootStatus.motor0_ok   = true;
  bootStatus.motor1_ok   = true;
  
  debugPrint("  ✓ Motors ready");
}

void motorSetRaw(int motor, int duty, bool dirForward) {
  duty = (int)clipd(duty, 0, (1 << PWM_RES) - 1);
  
  if (motor == 0) {
    if (dirForward) {
      digitalWrite(M0_IN1_PIN, HIGH);
      digitalWrite(M0_IN2_PIN, LOW);
    } else {
      digitalWrite(M0_IN1_PIN, LOW);
      digitalWrite(M0_IN2_PIN, HIGH);
    }
    ledcWrite(PWM_CH_M0, duty);
  } else if (motor == 1) {
    if (dirForward) {
      digitalWrite(M1_IN1_PIN, HIGH);
      digitalWrite(M1_IN2_PIN, LOW);
    } else {
      digitalWrite(M1_IN1_PIN, LOW);
      digitalWrite(M1_IN2_PIN, HIGH);
    }
    ledcWrite(PWM_CH_M1, duty);
  }
}

// Motor self-test with detailed logging for both motors
void motorSelfTest() {
  Serial.println();
  Serial.println("========== MOTOR SELF TEST START ==========");

  Serial.println("[TEST] Stopping both motors...");
  motorSetRaw(0, 0, true);
  motorSetRaw(1, 0, true);
  delay(500);

  for (int m = 0; m < 2; m++) {
    Serial.println();
    Serial.printf("[TEST] === Motor %d: FORWARD (PULL) RAMP ===\n", m);

    for (int duty = 60; duty <= 200; duty += 20) {
      Serial.printf("[TEST] Motor %d FORWARD, duty=%d\n", m, duty);
      motorSetRaw(m, duty, true);
      delay(300);
    }

    Serial.printf("[TEST] Motor %d FORWARD HOLD, duty=150\n", m);
    motorSetRaw(m, 150, true);
    delay(500);

    Serial.printf("[TEST] Motor %d STOP\n", m);
    motorSetRaw(m, 0, true);
    delay(400);

    Serial.printf("[TEST] === Motor %d: REVERSE (RELEASE) RAMP ===\n", m);
    for (int duty = 60; duty <= 200; duty += 20) {
      Serial.printf("[TEST] Motor %d REVERSE, duty=%d\n", m, duty);
      motorSetRaw(m, duty, false);
      delay(300);
    }

    Serial.printf("[TEST] Motor %d REVERSE HOLD, duty=150\n", m);
    motorSetRaw(m, 150, false);
    delay(500);

    Serial.printf("[TEST] Motor %d STOP\n", m);
    motorSetRaw(m, 0, true);
    delay(600);
  }

  Serial.println();
  Serial.println("========== MOTOR SELF TEST END ==========");
  Serial.println();
}

// (encoder RPM helper; unused)
double computeRPMFromCounts(volatile long* countPtr, int ppr, int interval_ms) {
  portENTER_CRITICAL(&encMux);
  long cnt = *countPtr;
  *countPtr = 0;
  portEXIT_CRITICAL(&encMux);
  double edgesPerRev = (double)ppr * 4.0;
  double revs = (double)cnt / edgesPerRev;
  double minutes = (double)interval_ms / 60000.0;
  if (minutes <= 0.0) return 0.0;
  return revs / minutes;
}

// =====================================================
// WEB INTERFACE
// =====================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Tremor Glove Monitor</title>
  <style>
    * { margin: 0; padding: 0; box-sizing: border-box; }
    body { font-family: Arial, sans-serif; background: #1a1a2e; color: #eee; padding: 20px; }
    .container { max-width: 1200px; margin: 0 auto; }
    h1 { color: #00d4ff; margin-bottom: 20px; text-align: center; }
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 15px; }
    .card { background: #16213e; border-radius: 8px; padding: 15px; border-left: 4px solid #0f3460; }
    .card h3 { color: #00d4ff; margin-bottom: 10px; font-size: 14px; }
    .metric { display: flex; justify-content: space-between; padding: 8px; margin: 5px 0; background: rgba(15, 52, 96, 0.5); border-radius: 4px; }
    .value { font-weight: bold; color: #00d4ff; }
    .bar { width: 100%; background: #0f3460; height: 20px; border-radius: 4px; margin: 10px 0; overflow: hidden; }
    .bar-fill { height: 100%; background: linear-gradient(90deg, #00d084, #00d4ff); transition: width 0.3s; }
  </style>
</head>
<body>
  <div class="container">
    <h1>Tremor Suppression Glove - Live Monitor</h1>
    <div class="grid">
      <div class="card">
        <h3>System Status</h3>
        <div class="metric"><span>Uptime</span><span class="value" id="uptime">0:00</span></div>
        <div class="metric"><span>WiFi</span><span class="value" id="wifi">Connecting...</span></div>
        <div class="metric"><span>Calibrated</span><span class="value" id="calib">Initializing...</span></div>
      </div>
      <div class="card">
        <h3>Sensor 1 (Upper Arm)</h3>
        <div class="metric"><span>RMS</span><span class="value" id="s0rms">0.00</span></div>
        <div class="bar"><div class="bar-fill" id="s0bar" style="width: 0%;"></div></div>
        <div class="metric"><span>Freq</span><span class="value" id="s0freq">0.0 Hz</span></div>
        <div class="metric"><span>Tremor</span><span class="value" id="s0tremor">No</span></div>
      </div>
      <div class="card">
        <h3>Sensor 2 (Forearm)</h3>
        <div class="metric"><span>RMS</span><span class="value" id="s1rms">0.00</span></div>
        <div class="bar"><div class="bar-fill" id="s1bar" style="width: 0%;"></div></div>
        <div class="metric"><span>Freq</span><span class="value" id="s1freq">0.0 Hz</span></div>
        <div class="metric"><span>Tremor</span><span class="value" id="s1tremor">No</span></div>
      </div>
      <div class="card">
        <h3>Motor Control</h3>
        <div class="metric"><span>M0 Cmd</span><span class="value" id="m0rpm">0</span></div>
        <div class="bar"><div class="bar-fill" id="m0bar" style="width: 0%;"></div></div>
        <div class="metric"><span>M1 Cmd</span><span class="value" id="m1rpm">0</span></div>
        <div class="bar"><div class="bar-fill" id="m1bar" style="width: 0%;"></div></div>
      </div>
    </div>
  </div>
  <script>
    let ws = null;
    let uptime = 0;
    function connectWS() {
      ws = new WebSocket('ws://' + location.host + '/ws');
      ws.onmessage = (evt) => {
        let d = JSON.parse(evt.data);
        uptime = d.uptime || 0;
        let mins = Math.floor(uptime / 60000);
        let secs = Math.floor((uptime % 60000) / 1000);
        document.getElementById('uptime').innerText = mins + ':' + (secs < 10 ? '0' : '') + secs;
        document.getElementById('wifi').innerText = d.wifi ? '✓' : '✗';
        document.getElementById('calib').innerText = d.calib ? '✓' : '◯';
        
        if (d.s0) {
          document.getElementById('s0rms').innerText = d.s0.rms.toFixed(2);
          document.getElementById('s0bar').style.width = Math.min(d.s0.rms / 5 * 100, 100) + '%';
          document.getElementById('s0freq').innerText = d.s0.freq.toFixed(1) + ' Hz';
          document.getElementById('s0tremor').innerText = d.s0.tremor ? '✓' : '✗';
        }
        if (d.s1) {
          document.getElementById('s1rms').innerText = d.s1.rms.toFixed(2);
          document.getElementById('s1bar').style.width = Math.min(d.s1.rms / 5 * 100, 100) + '%';
          document.getElementById('s1freq').innerText = d.s1.freq.toFixed(1) + ' Hz';
          document.getElementById('s1tremor').innerText = d.s1.tremor ? '✓' : '✗';
        }
        if (d.m) {
          document.getElementById('m0rpm').innerText = Math.round(d.m.cmd0);
          document.getElementById('m0bar').style.width = Math.min(Math.abs(d.m.cmd0) / 255 * 100, 100) + '%';
          document.getElementById('m1rpm').innerText = Math.round(d.m.cmd1);
          document.getElementById('m1bar').style.width = Math.min(Math.abs(d.m.cmd1) / 255 * 100, 100) + '%';
        }
      };
      ws.onclose = () => setTimeout(connectWS, 3000);
    }
    connectWS();
  </script>
</body>
</html>
)rawliteral";

void onWsEvent(AsyncWebSocket* server,
               AsyncWebSocketClient* client,
               AwsEventType type,
               void* arg,
               uint8_t* data,
               size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("[WS] Client %u connected from %s\n",
                  client->id(), client->remoteIP().toString().c_str());
  } else if (type == WS_EVT_DISCONNECT) {
    Serial.printf("[WS] Client %u disconnected\n", client->id());
  }
}

void initWeb() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send_P(200, "text/html", INDEX_HTML);
  });
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.begin();
  debugPrint("  ✓ Web server started");
}

void sendTelemetry() {
  // Snapshot shared data in short critical section
  TremorResult r0, r1;
  float cmd0, cmd1;
  bool calib, wifi;

  portENTER_CRITICAL(&dataMux);
  r0    = tremorResults[0];
  r1    = tremorResults[1];
  cmd0  = motorCmd[0];
  cmd1  = motorCmd[1];
  calib = isCalibrated;
  wifi  = bootStatus.wifi_ok;
  portEXIT_CRITICAL(&dataMux);

  StaticJsonDocument<384> doc;
  doc["uptime"] = millis();
  doc["wifi"]   = wifi;
  doc["calib"]  = calib;
  
  JsonObject s0 = doc.createNestedObject("s0");
  s0["rms"]    = r0.rms;
  s0["freq"]   = r0.dominantFreq;
  s0["tremor"] = r0.isTremor;
  
  JsonObject s1 = doc.createNestedObject("s1");
  s1["rms"]    = r1.rms;
  s1["freq"]   = r1.dominantFreq;
  s1["tremor"] = r1.isTremor;
  
  JsonObject m = doc.createNestedObject("m");
  m["cmd0"] = cmd0;
  m["cmd1"] = cmd1;
  
  String out;
  serializeJson(doc, out);
  ws.textAll(out);
}

// =====================================================
// FREERTOS TASKS
// =====================================================
void SensorTask(void* pv) {
  (void)pv;
  debugPrint("[TASK] SensorTask started");
  while (1) {
    readSensorBlock();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void DSPTask(void* pv) {
  (void)pv;
  debugPrint("[TASK] DSPTask started");
  static float mag[SAMPLES];
  static float rmsSum[2] = {0.0f, 0.0f};
  
  while (1) {
    // Copy both sensors in a short critical section
    SensorReading buf1[SAMPLES];
    SensorReading buf2[SAMPLES];

    portENTER_CRITICAL(&dataMux);
    for (int i = 0; i < SAMPLES; i++) {
      buf1[i] = sensor1Buffer[i];
      buf2[i] = sensor2Buffer[i];
    }
    portEXIT_CRITICAL(&dataMux);

    // Sensor 1
    for (int i = 0; i < SAMPLES; i++) mag[i] = buf1[i].magnitude;
    TremorResult r0 = analyzeTremorBlock(mag, 0);
    
    // Sensor 2
    for (int i = 0; i < SAMPLES; i++) mag[i] = buf2[i].magnitude;
    TremorResult r1 = analyzeTremorBlock(mag, 1);
    
    // Calibration
    if (!isCalibrated && calibrationCount < CALIBRATION_SAMPLES) {
      rmsSum[0] += r0.rms;
      rmsSum[1] += r1.rms;
      calibrationCount++;
      
      if (calibrationCount >= CALIBRATION_SAMPLES) {
        rmsBaseline[0] = rmsSum[0] / (float)CALIBRATION_SAMPLES;
        rmsBaseline[1] = rmsSum[1] / (float)CALIBRATION_SAMPLES;
        isCalibrated   = true;
        debugPrintf("[DSP] Calibration complete! Baselines: %.3f, %.3f",
                    rmsBaseline[0], rmsBaseline[1]);
      }
    }
    
    portENTER_CRITICAL(&dataMux);
    tremorResults[0] = r0;
    tremorResults[1] = r1;
    portEXIT_CRITICAL(&dataMux);
    
    vTaskDelay(pdMS_TO_TICKS(50)); // ~20 Hz DSP
  }
}

// Motor suppression: real-time-ish, both motors, homing when no tremor
void MotorTask(void* pv) {
  (void)pv;
  debugPrint("[TASK] MotorTask started");

  const int   interval_ms = 30;         // ~33 Hz
  static float tension    = 0.0f;       // 0 = relaxed, 1 = max pull
  unsigned long lastTime  = millis();

  while (1) {
    bool  localCalib;
    TremorResult r0;
    float base0;

    portENTER_CRITICAL(&dataMux);
    localCalib = isCalibrated;
    r0         = tremorResults[0];
    base0      = rmsBaseline[0];
    portEXIT_CRITICAL(&dataMux);

    // 1. Determine if tremor is active
    float targetTension = 0.0f;
    bool tremorActive   = false;

    if (localCalib) {
      float thresh0 = base0 * 1.05f;   // slightly above baseline
      if (r0.isTremor && r0.rms > thresh0) {
        tremorActive = true;
        float excess = r0.rms - thresh0;
        float norm   = excess / (thresh0 * 2.0f);
        targetTension = clipf(norm, 0.0f, 1.0f);
      } else {
        targetTension = 0.0f;          // no tremor → want relaxed
      }
    }

    // 2. Smooth tension (fast up, slower down)
    unsigned long now = millis();
    float dt = (now - lastTime) / 1000.0f;
    if (dt <= 0.0f) dt = interval_ms / 1000.0f;
    lastTime = now;

    const float upRate   = 15.0f;  // per second -> very snappy pull
    const float downRate = 1.2f;   // per second -> slower release

    float diffT = targetTension - tension;
    if (diffT > 0.0f) {
      tension += upRate * dt;
      if (tension > targetTension) tension = targetTension;
    } else if (diffT < 0.0f) {
      tension -= downRate * dt;
      if (tension < targetTension) tension = targetTension;
    }
    tension = clipf(tension, 0.0f, 1.0f);

    // 3. Decide motor command:
    //    - If tremor active: move according to tension changes
    //    - If NO tremor: *ensure* we return to initial position (tension → 0)
    float diff = 0.0f;
    bool homing = false;

    if (tremorActive) {
      diff = diffT;  // follow tremor-based target
    } else {
      // Tremor is gone: actively home if tension is not zero
      if (fabsf(tension) > 0.02f) {
        diff   = -tension;   // drive tension back to 0 → unwind
        homing = true;
      } else {
        diff   = 0.0f;
        homing = false;
      }
    }

    float absDiff = fabsf(diff);
    float deadband = homing ? 0.005f : 0.02f;  // smaller deadband when homing

    int  duty       = 0;
    bool dirForward = true;  // forward = tighten (pull), reverse = loosen

    if (absDiff > deadband) {
      dirForward = (diff > 0.0f);
      duty = (int)clipf(70.0f + absDiff * (255.0f - 70.0f), 70.0f, 255.0f);
    } else {
      duty = 0;
    }

    // 4. Drive BOTH motors symmetrically
    motorSetRaw(0, duty, dirForward);
    motorSetRaw(1, duty, dirForward);

    // 5. Save debug info for web
    float cmdVal = (float)duty * (dirForward ? 1.0f : -1.0f);

    portENTER_CRITICAL(&dataMux);
    motorRPM[0] = 0.0f;
    motorRPM[1] = 0.0f;
    motorCmd[0] = cmdVal;
    motorCmd[1] = cmdVal;
    portEXIT_CRITICAL(&dataMux);

    if (DEBUG_ENABLED && localCalib) {
      Serial.printf(
        "[SUPPRESS] rms=%.3f base=%.3f tgt=%.2f tension=%.2f tremor=%d homing=%d diff=%.3f dir=%s duty=%d\n",
        r0.rms,
        base0,
        targetTension,
        tension,
        tremorActive ? 1 : 0,
        homing ? 1 : 0,
        diff,
        (duty == 0 ? "STOP" : (dirForward ? "PULL/TIGHTEN" : "RELEASE/LOOSEN")),
        duty
      );
    }

    vTaskDelay(pdMS_TO_TICKS(interval_ms));
  }
}

void WebTask(void* pv) {
  (void)pv;
  debugPrint("[TASK] WebTask started");
  while (1) {
    ws.cleanupClients();
    // Update wifi_ok flag
    bootStatus.wifi_ok = (WiFi.status() == WL_CONNECTED);
    if (ws.count() > 0) {
      sendTelemetry();              // ~10 Hz updates
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// =====================================================
// SETUP / LOOP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(2000);

  Serial.println();
  Serial.println("\n\n╔════════════════════════════════════════╗");
  Serial.println("║  TREMOR GLOVE - MAX OPTIMISED RT      ║");
  Serial.println("╚════════════════════════════════════════╝\n");
  
  // Disable Task WDT (interrupt WDT still active)
  esp_task_wdt_deinit();
  
  debugPrint("[BOOT] Initializing...");
  
  // I2C
  debugPrint("[BOOT] I2C bus...");
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  bootStatus.i2c_ok = testI2CConnection();
  
  // Sensors
  sensorInit();
  
  // Motors
  motorInitPins();
  motorSelfTest();   // full verbose test of both motors
  
  // PID (kept for possible future use)
  debugPrint("[BOOT] PID init...");
  for (int i = 0; i < 2; i++) {
    pidState[i].kp = 1.2f;
    pidState[i].ki = 0.02f;
    pidState[i].kd = 0.0f;
    pidState[i].integral  = 0.0f;
    pidState[i].lastError = 0.0f;
  }
  
  // WiFi + WebServer (do this in setup to avoid lwIP issues)
  debugPrint("[WIFI] Initializing WiFi stack...");
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);

  debugPrintf("[WIFI] Connecting to '%s'...", ssid);
  WiFi.begin(ssid, password);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED &&
         (millis() - startAttempt) < WIFI_CONNECT_TIMEOUT_MS) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    bootStatus.wifi_ok = true;
    debugPrintf("[WIFI] ✓ Connected, IP: %s",
                WiFi.localIP().toString().c_str());
  } else {
    bootStatus.wifi_ok = false;
    debugPrint("[WIFI] ✗ Failed to connect (continuing without WiFi)");
  }

  debugPrint("[WEB] Starting web server...");
  initWeb();
  
  // Boot summary
  Serial.println("\n========== BOOT STATUS ==========");
  debugPrintf("I2C:    %s", bootStatus.i2c_ok ? "✓" : "✗");
  debugPrintf("MPU1:   %s", bootStatus.mpu1_ok ? "✓" : "✗");
  debugPrintf("MPU2:   %s", bootStatus.mpu2_ok ? "✓" : "✗");
  debugPrintf("ENC0:   %s", bootStatus.encoder0_ok ? "✓" : "✗");
  debugPrintf("ENC1:   %s", bootStatus.encoder1_ok ? "✓" : "✗");
  debugPrintf("MOT0:   %s", bootStatus.motor0_ok ? "✓" : "✗");
  debugPrintf("MOT1:   %s", bootStatus.motor1_ok ? "✓" : "✗");
  debugPrintf("WiFi:   %s", bootStatus.wifi_ok ? "✓" : "✗");
  Serial.println("=================================\n");
  
  Serial.println("[BOOT] Starting calibration... (keep still)");

  // Tasks
  xTaskCreatePinnedToCore(SensorTask, "Sensor", 4096,      NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(DSPTask,    "DSP",    12 * 1024, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(MotorTask,  "Motor",  4096,      NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(WebTask,    "Web",    4096,      NULL, 1, NULL, 0);
  
  debugPrint("[BOOT] Ready!\n");
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last > 2000) {
    last = millis();
    Serial.println("[LOOP] alive");
  }
  delay(10);
}
