/*
  MiniQuad - brushed X quadcopter on AI Thinker ESP32-CAM (camera removed)
  STATUS: UNTESTED ON HARDWARE. Not flight-ready. Follow the build guide, props OFF first.

  Arduino IDE
    Boards package : "esp32 by Espressif Systems" 3.x
    Board          : ESP32 Dev Module
    PSRAM          : Disabled
    CPU            : 240 MHz      Flash: 4MB, 80 MHz, QIO
    Partition      : Default 4MB
    Library        : "WebSockets" by Markus Sattler (Library Manager)

  Board modifications (required): camera removed, SD card out, white flash LED removed,
  red LED (or its resistor) removed, battery divider soldered to GPIO33.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <math.h>

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Install esp32 boards package 3.x"
#endif

// ---------------- User settings ----------------
static const char *AP_SSID = "MiniQuad";
static const char *AP_PASS = "fly12345678";      // change this (8+ characters)

static const int PIN_SDA = 13, PIN_SCL = 14;
static const int PIN_BATT = 33;                  // ADC1, via 100k/100k divider
static const int PIN_CAM_PWDN = 32;              // HIGH = camera rail off
enum { FL = 0, FR, RR, RL };
static const int MOTOR_PIN[4] = {2, 4, 12, 15};  // FL(CW), FR(CCW), RR(CW), RL(CCW)

// Sensor mounting: MPU6050 X arrow forward, Y arrow left, component side up.
static const bool USE_BATTERY_CHECK = false;    // set true once the GPIO33 divider is fitted
static const float BATT_SCALE = 2.00f;           // calibrate with a multimeter
static const float VBAT_WARN = 3.40f, VBAT_CRIT = 3.10f, VBAT_ARM = 3.75f;

static const uint32_t PWM_HZ = 20000;
static const uint8_t  PWM_BITS = 10;
static const float MOTOR_MAX = 0.85f;            // duty limit (battery and MOSFET margin)
static const float MOTOR_IDLE = 0.06f;           // keeps motors turning when armed
static const float THR_MAX = 0.75f;              // leaves headroom for stabilisation

static const float MAX_ANGLE = 20.0f;            // deg at full stick
static const float MAX_YAW_RATE = 120.0f;        // deg/s at full stick
static const float MAX_RATE = 250.0f;            // deg/s limit from angle loop
static const uint32_t LOOP_MS = 2;               // 500 Hz
static const uint32_t LINK_TIMEOUT_MS = 500;
static const float LAND_RAMP = 0.030f;           // throttle fraction per second
static const float LAND_CUT = 0.25f;             // motors stop below this while landing

// ---------------- Tunable gains (starting guesses) ----------------
struct Gains { float rp, ri, rd, ap, yp, yi; };
static const Gains DEFAULT_GAINS = {0.0007f, 0.0008f, 0.000012f, 4.0f, 0.0015f, 0.0010f};
static Gains gains = DEFAULT_GAINS;

// ---------------- Shared state ----------------
enum State { ST_CAL, ST_DISARMED, ST_ARMED, ST_LANDING, ST_FAULT };
static const char *STATE_NAME[] = {"CALIBRATING", "DISARMED", "ARMED", "LANDING", "SENSOR FAULT"};
enum Req { RQ_NONE = 0, RQ_ARM, RQ_DISARM, RQ_LAND, RQ_CALG, RQ_CALA, RQ_TEST };

struct Imu { float ax, ay, az, gx, gy, gz; };    // g and deg/s, sensor axes
struct Command { float thr, yaw, pitch, roll; uint32_t stamp; };
struct Telemetry { int state; float vbat, roll, pitch, m[4]; bool accCal, lowBatt; const char *msg; };

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static Command cmdShared = {0, 0, 0, 0, 0};
static Telemetry telShared = {ST_CAL, 0, 0, 0, {0, 0, 0, 0}, false, false, "Booting"};
static volatile int reqShared = RQ_NONE;
static volatile int testMotor = 0;
static volatile bool stopShared = false;         // emergency stop, never overwritten
static volatile bool gainsDirty = false;
static Gains gainsNew;

// ---------------- Flight-task state ----------------
static State state = ST_CAL;
static const char *statusMsg = "Booting";
static float gyroBias[3] = {0, 0, 0}, accOff[3] = {0, 0, 0};
static bool accCalibrated = false, gyroCalibrated = false;
static float rollAng = 0, pitchAng = 0;
static float iRoll = 0, iPitch = 0, iYaw = 0;
static float prevGx = 0, prevGy = 0, dRoll = 0, dPitch = 0;
static float motorOut[4] = {0, 0, 0, 0};
static float vbat = 0, landThr = 0;
static uint32_t critSince = 0, tiltSince = 0, testUntil = 0;
static bool lowBatt = false, critBatt = false;

WebServer http(80);
WebSocketsServer ws(81);
Preferences prefs;                               // calibration (flight task)
Preferences gainStore;                           // gains (network task)

// ================= Motors =================
static void motorWrite(int i, float x) {
  x = constrain(x, 0.0f, MOTOR_MAX);
  motorOut[i] = x;
  ledcWrite(MOTOR_PIN[i], (uint32_t)(x * ((1 << PWM_BITS) - 1)));
}
static void motorsOff() { for (int i = 0; i < 4; i++) motorWrite(i, 0); }

// ================= MPU6050 =================
static const uint8_t MPU = 0x68;

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool mpuRead(uint8_t reg, uint8_t *buf, size_t n) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, (int)n) != (int)n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
static bool mpuInit() {
  uint8_t id = 0;
  if (!mpuRead(0x75, &id, 1)) return false;
  if (id != 0x68 && id != 0x70 && id != 0x72 && id != 0x98) return false;
  if (!mpuWrite(0x6B, 0x80)) return false;       // reset
  delay(100);
  bool ok = mpuWrite(0x6B, 0x01);                // wake, gyro clock
  delay(30);
  ok &= mpuWrite(0x1A, 0x02);                    // low-pass about 94 Hz
  ok &= mpuWrite(0x19, 0x00);                    // 1 kHz sample rate
  ok &= mpuWrite(0x1B, 0x08);                    // gyro +-500 deg/s
  ok &= mpuWrite(0x1C, 0x08);                    // accel +-4 g
  ok &= mpuWrite(0x1D, 0x02);                    // accel filter (MPU6500 clones)
  delay(50);
  return ok;
}
// Returns false for bus errors and implausible or frozen data.
static bool imuRead(Imu &s) {
  static uint8_t last[14];
  static int same = 0;
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return false;
  bool identical = true, allZero = true, allOnes = true;
  for (int i = 0; i < 14; i++) {
    if (i == 6 || i == 7) continue;              // temperature
    if (b[i] != last[i]) identical = false;
    if (b[i] != 0x00) allZero = false;
    if (b[i] != 0xFF) allOnes = false;
  }
  memcpy(last, b, 14);
  same = identical ? same + 1 : 0;
  if (allZero || allOnes || same > 50) return false;
  auto v = [&](int i) { return (float)(int16_t)((b[i] << 8) | b[i + 1]); };
  s.ax = v(0) / 8192.0f; s.ay = v(2) / 8192.0f; s.az = v(4) / 8192.0f;
  s.gx = v(8) / 65.5f;   s.gy = v(10) / 65.5f;  s.gz = v(12) / 65.5f;
  return true;
}

// ================= Calibration (only while disarmed) =================
static void publish();
static char calMsg[80];                          // why calibration failed
static bool sampleStill(float mean[6]) {
  const int N = 1000;
  double sum[6] = {0}, sq[3] = {0};
  int errors = 0;
  for (int n = 0; n < N; n++) {
    Imu s;
    if (!imuRead(s)) {                           // tolerate a few glitches
      if (++errors > 10) { snprintf(calMsg, sizeof(calMsg), "Calibration failed: sensor read errors, check SDA/SCL"); return false; }
      esp_task_wdt_reset();
      vTaskDelay(pdMS_TO_TICKS(2));
      n--;
      continue;
    }
    float v[6] = {s.ax, s.ay, s.az, s.gx, s.gy, s.gz};
    for (int k = 0; k < 6; k++) sum[k] += v[k];
    for (int k = 0; k < 3; k++) sq[k] += (double)v[k + 3] * v[k + 3];
    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
  for (int k = 0; k < 6; k++) mean[k] = sum[k] / N;
  for (int k = 0; k < 3; k++) {
    double var = sq[k] / N - (double)mean[k + 3] * mean[k + 3];
    if (var > 4.0) {                             // std dev over 2 deg/s
      snprintf(calMsg, sizeof(calMsg), "Calibration failed: movement or noise %.1f deg/s on axis %d", sqrt(var), k);
      return false;
    }
  }
  return true;
}
static bool calibrateGyro() {
  motorsOff();
  state = ST_CAL; statusMsg = "Gyro calibration: keep still"; publish();
  float m[6];
  if (!sampleStill(m)) { statusMsg = calMsg; return false; }
  for (int k = 0; k < 3; k++) gyroBias[k] = m[k + 3];
  gyroCalibrated = true;
  statusMsg = "Gyro calibrated";
  return true;
}
static void calibrateAccel() {
  motorsOff();
  state = ST_CAL; statusMsg = "Level calibration: keep flat and still"; publish();
  float m[6];
  if (!sampleStill(m) || fabsf(m[0]) > 0.2f || fabsf(m[1]) > 0.2f || fabsf(m[2] - 1.0f) > 0.2f) {
    statusMsg = "Level calibration failed: check mounting and surface";
    return;
  }
  accOff[0] = m[0]; accOff[1] = m[1]; accOff[2] = m[2] - 1.0f;
  prefs.putFloat("ax", accOff[0]); prefs.putFloat("ay", accOff[1]); prefs.putFloat("az", accOff[2]);
  prefs.putBool("acc", true);
  accCalibrated = true;
  rollAng = pitchAng = 0;
  statusMsg = "Level calibration saved";
}

// ================= Sensor fusion =================
static void attitudeUpdate(const Imu &s, float dt) {
  float ax = s.ax - accOff[0], ay = s.ay - accOff[1], az = s.az - accOff[2];
  float p = s.gx - gyroBias[0];                  // roll rate, right side down +
  float q = -(s.gy - gyroBias[1]);               // pitch rate, nose up +
  rollAng += p * dt;
  pitchAng += q * dt;
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  if (mag > 0.85f && mag < 1.15f) {
    float accRoll = atan2f(ay, az) * RAD_TO_DEG;
    float accPitch = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
    float k = dt / (0.5f + dt);                  // complementary filter, tau = 0.5 s
    rollAng += k * (accRoll - rollAng);
    pitchAng += k * (accPitch - pitchAng);
  }
}

// ================= Battery =================
static void batteryUpdate() {
  if (!USE_BATTERY_CHECK) { vbat = 0; lowBatt = critBatt = false; return; }
  float v = analogReadMilliVolts(PIN_BATT) * 0.001f * BATT_SCALE;
  vbat = (vbat < 0.5f) ? v : vbat + 0.05f * (v - vbat);   // called at 50 Hz
  bool valid = vbat > 2.5f && vbat < 4.5f;
  if (valid && vbat < VBAT_WARN) lowBatt = true;
  if (valid && vbat > VBAT_WARN + 0.15f) lowBatt = false;
  if (valid && vbat < VBAT_CRIT) {
    if (!critSince) critSince = millis();
    if (millis() - critSince > 2000) critBatt = true;
  } else {
    critSince = 0;
    if (state == ST_DISARMED && valid && vbat > VBAT_ARM) critBatt = false;
  }
}

// ================= State changes =================
static void resetPid() { iRoll = iPitch = iYaw = dRoll = dPitch = 0; }
static void disarm(const char *why) {
  motorsOff();
  resetPid();
  testUntil = 0;
  if (state != ST_FAULT) state = ST_DISARMED;
  statusMsg = why;
}
static void startLanding(float throttle, const char *why) {
  if (state != ST_ARMED) return;
  if (throttle < LAND_CUT) { disarm(why); return; }
  state = ST_LANDING;
  landThr = throttle * 0.95f;
  statusMsg = why;
}
static void tryArm(const Command &c, bool linkOk) {
  if (state != ST_DISARMED) return;
  if (!gyroCalibrated) statusMsg = "Arm refused: calibrate gyro";
  else if (!accCalibrated) statusMsg = "Arm refused: run level calibration";
  else if (!linkOk) statusMsg = "Arm refused: no control link";
  else if (c.thr > 0.03f) statusMsg = "Arm refused: lower throttle";
  else if (USE_BATTERY_CHECK && (vbat < VBAT_ARM || vbat > 4.5f)) statusMsg = "Arm refused: battery low or not measured";
  else if (fabsf(rollAng) > 15 || fabsf(pitchAng) > 15) statusMsg = "Arm refused: not level";
  else {
    resetPid();
    testUntil = 0;
    state = ST_ARMED;
    statusMsg = "ARMED";
  }
}

// ================= PID and mixer =================
static float ratePid(float err, float gyro, float &integ, float &prev, float &dFilt,
                     float dt, bool integrate) {
  if (integrate) integ = constrain(integ + gains.ri * err * dt, -0.10f, 0.10f);
  float raw = (gyro - prev) / dt;                // derivative on measurement
  prev = gyro;
  dFilt += (dt / (dt + 0.004f)) * (raw - dFilt); // about 40 Hz low-pass
  return constrain(gains.rp * err + integ - gains.rd * dFilt, -0.25f, 0.25f);
}
static void controlUpdate(const Imu &s, const Command &c, float thr, bool level, float dt) {
  float p = s.gx - gyroBias[0];
  float q = -(s.gy - gyroBias[1]);
  float r = -(s.gz - gyroBias[2]);               // yaw rate, nose right +

  if (thr < 0.05f) {                             // on the ground: idle, no PID
    resetPid();
    prevGx = p; prevGy = q;
    for (int i = 0; i < 4; i++) motorWrite(i, MOTOR_IDLE);
    return;
  }
  float rollSet = level ? 0 : c.roll * MAX_ANGLE;
  float pitchSet = level ? 0 : -c.pitch * MAX_ANGLE;   // stick up = nose down
  float yawSet = level ? 0 : c.yaw * MAX_YAW_RATE;

  float pSet = constrain(gains.ap * (rollSet - rollAng), -MAX_RATE, MAX_RATE);
  float qSet = constrain(gains.ap * (pitchSet - pitchAng), -MAX_RATE, MAX_RATE);
  bool integrate = thr > 0.25f;
  float uR = ratePid(pSet - p, p, iRoll, prevGx, dRoll, dt, integrate);
  float uP = ratePid(qSet - q, q, iPitch, prevGy, dPitch, dt, integrate);
  float ey = yawSet - r;
  if (integrate) iYaw = constrain(iYaw + gains.yi * ey * dt, -0.10f, 0.10f);
  float uY = constrain(gains.yp * ey + iYaw, -0.15f, 0.15f);

  float m[4];
  m[FL] = thr + uR + uP - uY;
  m[FR] = thr - uR + uP + uY;
  m[RR] = thr - uR - uP - uY;
  m[RL] = thr + uR - uP + uY;

  float hi = max(max(m[0], m[1]), max(m[2], m[3]));
  float shift = hi > MOTOR_MAX ? hi - MOTOR_MAX : 0;   // keep differential on saturation
  for (int i = 0; i < 4; i++) motorWrite(i, constrain(m[i] - shift, MOTOR_IDLE, MOTOR_MAX));
}

static void publish() {
  portENTER_CRITICAL(&mux);
  telShared.state = state; telShared.vbat = vbat;
  telShared.roll = rollAng; telShared.pitch = pitchAng;
  for (int i = 0; i < 4; i++) telShared.m[i] = motorOut[i];
  telShared.accCal = accCalibrated; telShared.lowBatt = lowBatt || critBatt;
  telShared.msg = statusMsg;
  portEXIT_CRITICAL(&mux);
}

static void request(int r) { portENTER_CRITICAL(&mux); reqShared = r; portEXIT_CRITICAL(&mux); }

// ================= Flight task (core 1, 500 Hz) =================
static void flightTask(void *) {
  esp_task_wdt_add(NULL);
  if (mpuInit()) {
    calibrateGyro();
    state = ST_DISARMED;
  } else {
    state = ST_FAULT; statusMsg = "MPU6050 not found";
  }

  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros(), lastBatt = 0, lastPub = 0;
  int bad = 0;
  Imu s = {0, 0, 1, 0, 0, 0};

  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_MS));
    esp_task_wdt_reset();
    uint32_t nowUs = micros();
    float dt = constrain((nowUs - lastUs) * 1e-6f, 0.0005f, 0.01f);
    lastUs = nowUs;
    uint32_t now = millis();

    Command c; int req, tm; bool stop;
    portENTER_CRITICAL(&mux);
    c = cmdShared;
    req = reqShared; reqShared = RQ_NONE;
    tm = testMotor;
    stop = stopShared; stopShared = false;
    if (gainsDirty && state == ST_DISARMED) { gains = gainsNew; gainsDirty = false; }
    portEXIT_CRITICAL(&mux);
    bool linkOk = c.stamp != 0 && (now - c.stamp) < LINK_TIMEOUT_MS;

    if (stop) { disarm("EMERGENCY STOP"); req = RQ_NONE; }

    bool good = state != ST_FAULT && imuRead(s);
    if (good) {
      bad = 0;
      attitudeUpdate(s, dt);
    } else if (state != ST_FAULT && ++bad >= 10) {   // 20 ms without valid data
      motorsOff(); resetPid();
      state = ST_FAULT; statusMsg = "IMU failure: motors stopped. Power cycle";
    }

    if (now - lastBatt >= 20) { lastBatt = now; batteryUpdate(); }

    switch (req) {
      case RQ_DISARM: disarm("Disarmed"); break;
      case RQ_ARM:    tryArm(c, linkOk); break;
      case RQ_LAND:
        if (state == ST_ARMED) startLanding(c.thr * THR_MAX, "Landing requested");
        else if (state == ST_LANDING && linkOk && !critBatt) {
          if (c.thr * THR_MAX < landThr - 0.10f) statusMsg = "Raise throttle, then tap cancel";
          else { state = ST_ARMED; statusMsg = "Landing cancelled"; }
        }
        break;
      case RQ_CALG:
      case RQ_CALA:
        if (state == ST_DISARMED) {
          if (req == RQ_CALG) calibrateGyro(); else calibrateAccel();
          state = ST_DISARMED;
          request(RQ_NONE);                      // drop taps made during calibration
          wake = xTaskGetTickCount(); lastUs = micros();
          continue;
        }
        break;
      case RQ_TEST:
        if (state == ST_DISARMED && tm >= 0 && tm < 4) { testUntil = now + 1500; statusMsg = "Motor test (props off)"; }
        break;
    }

    if (state == ST_ARMED || state == ST_LANDING) {
      if (fabsf(rollAng) > 70 || fabsf(pitchAng) > 70) {
        if (!tiltSince) tiltSince = now;
        if (now - tiltSince > 300) disarm("Crash/flip detected: disarmed");
      } else tiltSince = 0;
    }

    if (state == ST_ARMED) {
      if (!linkOk) startLanding(c.thr * THR_MAX, "Link lost: landing");
      else if (critBatt) startLanding(c.thr * THR_MAX, "Battery critical: landing");
    }

    if (!good) {
      // hold the last outputs for up to 20 ms, then the fault above stops motors
    } else if (state == ST_ARMED) {
      controlUpdate(s, c, c.thr * THR_MAX, false, dt);
    } else if (state == ST_LANDING) {
      landThr -= LAND_RAMP * dt;
      if (landThr < LAND_CUT) disarm("Landing sequence finished");
      else controlUpdate(s, c, landThr, !linkOk, dt);
    } else if (state == ST_DISARMED && testUntil && now < testUntil) {
      for (int i = 0; i < 4; i++) motorWrite(i, i == tm ? 0.15f : 0.0f);
    } else {
      testUntil = 0;
      motorsOff();
    }

    if (now - lastPub >= 50) { lastPub = now; publish(); }
  }
}

// ================= Web page =================
static const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>MiniQuad</title><style>
:root{--bg:#eef2f4;--fg:#14232b;--pad:#d5dfe4;--knob:#14232b;--ok:#146c43;--bad:#b3261e;color-scheme:light}
@media(prefers-color-scheme:dark){:root{--bg:#10212b;--fg:#e8f1f4;--pad:#1d3846;--knob:#e8f1f4;--ok:#5ed39a;--bad:#ff7b70;color-scheme:dark}}
*{box-sizing:border-box;user-select:none}body{margin:0;background:var(--bg);color:var(--fg);font:14px system-ui,sans-serif;touch-action:none}
#top{display:flex;gap:8px;padding:6px 8px;justify-content:space-between;flex-wrap:wrap;font-weight:600}
#main{display:flex;justify-content:space-between;align-items:center;gap:6px;padding:0 10px}
.pad{width:min(32vw,62vh);height:min(32vw,62vh);background:var(--pad);border-radius:18px;position:relative;touch-action:none;flex:none}
.knob{position:absolute;width:26%;height:26%;border-radius:50%;background:var(--knob);transform:translate(-50%,-50%);pointer-events:none}
#mid{display:flex;flex-direction:column;gap:6px;flex:1;max-width:210px}
button{font:600 15px system-ui,sans-serif;padding:9px;border:2px solid var(--fg);border-radius:8px;background:transparent;color:var(--fg)}
#stop{background:var(--bad);border-color:var(--bad);color:var(--bg);font-size:18px}
#msg{text-align:center;min-height:2.4em;margin:4px}.bad{color:var(--bad)}.ok{color:var(--ok)}
details{padding:8px;touch-action:auto}input[type=number]{width:96px}label{display:inline-block;margin:4px}
body.open{touch-action:auto}
</style></head><body>
<div id="top"><span id="link" class="bad">Wi-Fi: connecting</span><span id="st">-</span><span id="bat">-</span><span id="att">-</span></div>
<div id="main">
<div class="pad" id="L"><div class="knob"></div></div>
<div id="mid"><button id="arm">ARM</button><button id="dis">DISARM</button><button id="land">AUTO LAND / CANCEL</button><button id="stop">EMERGENCY STOP</button></div>
<div class="pad" id="R"><div class="knob"></div></div></div>
<p id="msg">Left: throttle and yaw. Right: pitch and roll.</p>
<details id="set"><summary>Setup and tuning (disarmed only)</summary>
<button id="cg">Calibrate gyro</button> <button id="ca">Calibrate level</button>
<p><label><input type="checkbox" id="off"> All propellers are removed</label><br>
<button data-m="0">Test FL</button> <button data-m="1">Test FR</button> <button data-m="2">Test RR</button> <button data-m="3">Test RL</button></p>
<p id="mot">Motors: -</p>
<div id="g"></div><button id="send">Apply gains</button> <button id="save">Save gains</button> <button id="def">Defaults</button></details>
<script>
const $=i=>document.getElementById(i);let ws,thr=0,yaw=0,pit=0,rol=0,last=0,filled=false;
const names=['Rate P','Rate I','Rate D','Angle P','Yaw P','Yaw I'];
names.forEach((n,i)=>$('g').insertAdjacentHTML('beforeend','<label>'+n+' <input type="number" step="any" id="g'+i+'"></label>'));
function send(s){if(ws&&ws.readyState==1)ws.send(s)}
function connect(){ws=new WebSocket('ws://'+location.hostname+':81/');
ws.onopen=()=>{filled=false};
ws.onclose=()=>{centre();thr=0;draw();setTimeout(connect,500)};
ws.onmessage=e=>{const d=JSON.parse(e.data);last=Date.now();
$('st').textContent=d.s;$('st').className=(d.s=='ARMED'||d.s=='LANDING')?'bad':'ok';
$('bat').textContent='Battery '+d.v.toFixed(2)+' V'+(d.low?' LOW':'');$('bat').className=d.low?'bad':'';
$('att').textContent='R '+d.r.toFixed(0)+'\u00b0 P '+d.p.toFixed(0)+'\u00b0';
$('msg').textContent=d.msg+(d.acc?'':' | Level calibration needed');
$('mot').textContent='Motors % FL FR RR RL: '+d.m.join('  ');
if(!filled){d.g.forEach((v,i)=>$('g'+i).value=v);filled=true}}}
const L=$('L'),R=$('R');
function draw(){L.firstChild.style.left=(50+yaw*37)+'%';L.firstChild.style.top=(87-thr*74)+'%';
R.firstChild.style.left=(50+rol*37)+'%';R.firstChild.style.top=(50-pit*37)+'%'}
function centre(){yaw=pit=rol=0}
function stick(el,move,release){let id=null;
const at=e=>{const b=el.getBoundingClientRect();const c=v=>Math.max(-1,Math.min(1,v));
move(c(((e.clientX-b.left)/b.width-.5)/.37),c((.5-(e.clientY-b.top)/b.height)/.37));draw()};
el.onpointerdown=e=>{if(id!==null)return;id=e.pointerId;el.setPointerCapture(id);at(e)};
el.onpointermove=e=>{if(e.pointerId===id)at(e)};
el.onpointerup=el.onpointercancel=el.onlostpointercapture=e=>{if(e.pointerId===id){id=null;release();draw()}}}
const dz=v=>Math.abs(v)<.08?0:(v-Math.sign(v)*.08)/.92;
/* throttle moves relative to the touch, so a first touch never jumps it */
let x0=null,y0=null,t0=0;
stick(L,(x,y)=>{if(y0===null){x0=x;y0=y;t0=thr}yaw=dz(Math.max(-1,Math.min(1,x-x0)));thr=Math.max(0,Math.min(1,t0+(y-y0)/2))},()=>{yaw=0;x0=y0=null});
stick(R,(x,y)=>{rol=dz(x);pit=dz(y)},()=>{rol=pit=0});
$('arm').onclick=()=>{thr=0;draw();send('C,0,0,0,0');send('ARM')};
$('dis').onclick=()=>{thr=0;draw();send('DISARM')};
$('stop').onpointerdown=()=>{thr=0;draw();send('STOP')};
$('land').onclick=()=>send('LAND');
$('cg').onclick=()=>send('CALG');$('ca').onclick=()=>send('CALA');
document.querySelectorAll('[data-m]').forEach(b=>b.onclick=()=>{if($('off').checked)send('TEST,'+b.dataset.m);else alert('Remove all propellers, then tick the box.')});
$('send').onclick=()=>send('PID,'+names.map((n,i)=>$('g'+i).value).join(','));
$('save').onclick=()=>send('SAVE');
$('def').onclick=()=>{send('DEF');filled=false};
$('set').ontoggle=()=>document.body.classList.toggle('open',$('set').open);
setInterval(()=>{if(!document.hidden)send('C,'+[thr*1000,yaw*1000,pit*1000,rol*1000].map(Math.round).join(','));
const ok=Date.now()-last<800;$('link').textContent='Wi-Fi: '+(ok?'connected':'LOST');$('link').className=ok?'ok':'bad'},40);
document.addEventListener('visibilitychange',()=>{centre();draw()});
draw();connect();
</script></body></html>)HTML";

// ================= Network (runs in loop(), core 1, low priority) =================
static int pilot = -1;                           // only this client may fly

static void emergencyStop() { portENTER_CRITICAL(&mux); stopShared = true; portEXIT_CRITICAL(&mux); }
static bool disarmedNow() {
  portENTER_CRITICAL(&mux); bool d = telShared.state == ST_DISARMED; portEXIT_CRITICAL(&mux);
  return d;
}

static void onWs(uint8_t num, WStype_t type, uint8_t *payload, size_t len) {
  if (type == WStype_CONNECTED) { if (pilot < 0) pilot = num; return; }
  if (type == WStype_DISCONNECTED) {
    if (pilot == num) {
      pilot = -1;
      portENTER_CRITICAL(&mux); cmdShared.stamp = 0; portEXIT_CRITICAL(&mux);  // link lost now
    }
    return;
  }
  if (type != WStype_TEXT || len == 0 || len > 100) return;
  char t[101];
  memcpy(t, payload, len);
  t[len] = 0;
  if (!strcmp(t, "STOP")) { emergencyStop(); return; }   // any client
  if (pilot < 0) pilot = num;
  if (num != pilot) return;

  int a, b, c, d;
  Gains g;
  if (sscanf(t, "C,%d,%d,%d,%d", &a, &b, &c, &d) == 4) {
    if (a < 0 || a > 1000 || abs(b) > 1000 || abs(c) > 1000 || abs(d) > 1000) return;
    portENTER_CRITICAL(&mux);
    cmdShared = {a / 1000.0f, b / 1000.0f, c / 1000.0f, d / 1000.0f, millis() | 1};
    portEXIT_CRITICAL(&mux);
  } else if (!strcmp(t, "ARM")) request(RQ_ARM);
  else if (!strcmp(t, "DISARM")) request(RQ_DISARM);
  else if (!strcmp(t, "LAND")) request(RQ_LAND);
  else if (!disarmedNow()) return;               // everything below needs DISARMED
  else if (!strcmp(t, "CALG")) request(RQ_CALG);
  else if (!strcmp(t, "CALA")) request(RQ_CALA);
  else if (sscanf(t, "TEST,%d", &a) == 1 && a >= 0 && a < 4) { testMotor = a; request(RQ_TEST); }
  else if (sscanf(t, "PID,%f,%f,%f,%f,%f,%f", &g.rp, &g.ri, &g.rd, &g.ap, &g.yp, &g.yi) == 6) {
    auto ok = [](float v, float hi) { return isfinite(v) && v >= 0 && v <= hi; };
    if (ok(g.rp, 0.005f) && ok(g.ri, 0.005f) && ok(g.rd, 0.0001f) && ok(g.ap, 10) &&
        ok(g.yp, 0.006f) && ok(g.yi, 0.005f)) {
      portENTER_CRITICAL(&mux); gainsNew = g; gainsDirty = true; portEXIT_CRITICAL(&mux);
    }
  } else if (!strcmp(t, "DEF")) {
    portENTER_CRITICAL(&mux); gainsNew = DEFAULT_GAINS; gainsDirty = true; portEXIT_CRITICAL(&mux);
  } else if (!strcmp(t, "SAVE")) {
    Gains copy = gains;
    gainStore.putBytes("g", &copy, sizeof(copy));
  }
}

static void sendTelemetry() {
  Telemetry t; Gains g;
  portENTER_CRITICAL(&mux); t = telShared; g = gains; portEXIT_CRITICAL(&mux);
  char out[400];
  snprintf(out, sizeof(out),
    "{\"s\":\"%s\",\"v\":%.2f,\"low\":%d,\"acc\":%d,\"r\":%.1f,\"p\":%.1f,\"m\":[%d,%d,%d,%d],"
    "\"g\":[%.6f,%.6f,%.7f,%.2f,%.6f,%.6f],\"msg\":\"%s\"}",
    STATE_NAME[t.state], t.vbat, t.lowBatt, t.accCal, t.roll, t.pitch,
    (int)(t.m[0] * 100), (int)(t.m[1] * 100), (int)(t.m[2] * 100), (int)(t.m[3] * 100),
    g.rp, g.ri, g.rd, g.ap, g.yp, g.yi, t.msg);
  ws.broadcastTXT(out);
}

// ================= Setup / loop =================
void setup() {
  // Motors first: hold every gate low before anything else starts.
  for (int i = 0; i < 4; i++) { pinMode(MOTOR_PIN[i], OUTPUT); digitalWrite(MOTOR_PIN[i], LOW); }
  bool pwmOk = true;
  for (int i = 0; i < 4; i++) pwmOk &= ledcAttach(MOTOR_PIN[i], PWM_HZ, PWM_BITS);
  motorsOff();
  pinMode(PIN_CAM_PWDN, OUTPUT);
  digitalWrite(PIN_CAM_PWDN, HIGH);
  Serial.begin(115200);
  if (!pwmOk) { Serial.println("PWM init failed"); for (;;) delay(1000); }

  analogReadResolution(12);

  prefs.begin("cal", false);
  accCalibrated = prefs.getBool("acc", false);
  accOff[0] = prefs.getFloat("ax", 0); accOff[1] = prefs.getFloat("ay", 0); accOff[2] = prefs.getFloat("az", 0);
  gainStore.begin("gains", false);
  if (gainStore.getBytesLength("g") == sizeof(Gains)) gainStore.getBytes("g", &gains, sizeof(Gains));

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(3);

  WiFi.persistent(false);
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 1)) {   // one phone only
    Serial.println("Access point failed");
    for (;;) delay(1000);
  }
  WiFi.setSleep(false);
  http.on("/", []() { http.send_P(200, "text/html", PAGE); });
  http.onNotFound([]() { http.send(404, "text/plain", "Not found"); });
  http.begin();
  ws.begin();
  ws.onEvent(onWs);

  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = 1000;
  wdt.idle_core_mask = 0;
  wdt.trigger_panic = true;                        // reset: motors come up off
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);

  if (xTaskCreatePinnedToCore(flightTask, "flight", 8192, NULL, configMAX_PRIORITIES - 2, NULL, 1) != pdPASS) {
    Serial.println("Flight task failed");
    for (;;) delay(1000);
  }
  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  http.handleClient();
  ws.loop();
  static uint32_t last = 0;
  if (millis() - last >= 200) { last = millis(); sendTelemetry(); }
  delay(2);
}
