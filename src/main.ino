/*
 * SMD Hot-Air Blower Controller  --  ESP32-WROOM-32 (38-pin DevKit)
 * Hardware : 2x KY-040 encoder (Temp + Fan), ILI9341 2.8" 240x320 TFT, TTP223 touch,
 *            reed switch, MAX6675 + K-type, triac/SSR heater, PWM fan, buzzer
 * Libraries: Adafruit GFX Library (canvas + fonts only), TFT_eSPI (display driver)
 *
 * v10.0  : full phone control + new web dashboard, half-wave zero-cross compensation,
 *         quick heat, faster braking default, time-to-ready.
 * v8.3  : BOOST (hold Temp button), AUTO reflow profile (hold Fan button), progress status bar,
 *         ready ripple, heat embers, filled graph, session timer, night dim, new web page with STOP,
 *         fixes: heater off in service menu, air-temp limit instead of OVER TEMP trip.
 * v8.2  : Wi-Fi monitor page (view only).
 * v8.1  : touch HOLD 1 s for ON/OFF, heater gate stuck-HIGH fix, no heat from service menu.
 * v8.0  : arc dials, live graph, eye glow, boot animation, tap = love eyes.
 * v7.4  : touch double tap, fan speed never changes on its own when heat is lowered.
 * v7.3  : fast heat-up / coast-down control, thermocouple spike filter.
 * v7.1  : AC phase-angle heater (zero-cross GPIO16, MOC3021 gate GPIO26), predictive PID.
 *         Wiring: GPIO26 -> 150R -> MOC3021 pin1 (10k GPIO26-GND); 4N35 pin5 -> GPIO16 (10k to 3.3V)
 *
 *   - Display wiring (VSPI):  SCK -> GPIO18, MOSI(SDI) -> GPIO23, CS -> GPIO15,
 *                             DC -> GPIO2,  RST -> GPIO4,  MISO not connected. BL -> 3.3V
 *   - GPIO34/35/36/39 have NO internal pull-up: fit 10k to 3.3V on GPIO36 (fan button),
 *     and on 34/35 too if the encoder module has no pull-ups there.
 *   - Required User_Setup.h (TFT_eSPI):
 *         #define ILI9341_DRIVER
 *         #define TFT_MISO -1
 *         #define TFT_MOSI 23
 *         #define TFT_SCLK 18
 *         #define TFT_CS   15
 *         #define TFT_DC    2
 *         #define TFT_RST   4
 *         #define SPI_FREQUENCY 40000000      (use 27000000 if you see glitches)
 *
 * Touch: hold 1 second = ON, hold 1 second again = OFF. Short tap in standby = love eyes.
 * Service menu: hold both encoder buttons together for 2 seconds.
 *      Turn FAN encoder (or press Fan button) = select item, turn TEMP encoder = change value,
 *      Temp button (short press) = save and exit.
 * Encoders: Temp button short press = next channel, Fan button short press = previous channel.
 * While heating: hold Temp button = BOOST +50C for 30 s, hold Fan button = AUTO profile on/off.
 */

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>          // must come before TFT_eSPI (GFXcanvas16 + GFX fonts)
#include <TFT_eSPI.h>
#include <Fonts/FreeSansBold9pt7b.h>
#include <Fonts/FreeSansBold12pt7b.h>
#include <Fonts/FreeSansBold24pt7b.h>
#include <Fonts/FreeSans9pt7b.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include "esp_task_wdt.h"

// =====================================================================
//  PIN MAP
// =====================================================================
#define PIN_TFT_BL     -1
#define PIN_TC_SCK     22
#define PIN_TC_CS      21
#define PIN_TC_SO      19
#define PIN_ENT_CLK    32
#define PIN_ENT_DT     33
#define PIN_ENT_SW     25
#define PIN_ENF_CLK    34
#define PIN_ENF_DT     35
#define PIN_ENF_SW     36
#define PIN_TOUCH      39
#define PIN_REED       14
#define PIN_HEATER     26
#define PIN_FAN        27
#define PIN_BUZZER     13
#define PIN_ZC         16      // zero-cross input (4N35)

// =====================================================================
//  CONFIG
// =====================================================================
#define TFT_ROTATION     1
#define DISPLAY_INVERT   0      // 0 = normal, 1 = inverted
#define DISPLAY_BGR      0      // 0 = RGB panel, 1 = BGR panel
#define DISPLAY_FLIP     1      // 0..3 mirror / rotate
#define USE_DMA          1


#define HEATER_WINDOW_MS 500
#define FAN_PWM_HZ       25000
#define FAN_KICK_MS      300
#define FAN_KICK_BELOW   70.0f
#define REED_AUTO        1

#define ENC_TEMP_INVERT  true
#define ENC_FAN_INVERT   true

#define TAP_MAX_MS       500    // a tap must be shorter than this
#define HOLD_MS          1000   // touch hold time for ON / OFF

#define NUM_CH           4
#define AUTO_OFF_DEFAULT_MIN 20
#define AUTO_OFF_WARN_MS 30000
#define SHORT_PRESS_MS   700

const int SET_MIN_C = 100, SET_MAX_C = 500, SET_STEP_C = 5;
const int FAN_MIN_PCT = 10, FAN_MAX_PCT = 100, FAN_STEP_PCT = 5;
const int FAN_DISPLAY_MIN = 10;

const int CH_DEF_SET[NUM_CH] = {180, 250, 320, 380};
const int CH_DEF_FAN[NUM_CH] = { 40,  50,  60,  70};

float PEAK_MAX_DUTY            = 100.0f;   // service menu
float NORMAL_MAX_DUTY          = 90.0f;    // service menu
const float PEAK_EXIT_ERR_C    = 3.0f;
const uint32_t PEAK_MAX_RUN_MS = 150000;

// fast heat-up / coast-down controller
const float FAST_ENTER_C       = 15.0f;    // error that starts fast mode
const float FAST_GAIN          = 6.0f;     // % power per predicted degree

float COOL_DONE_C              = 100.0f;    // service menu

const float SENSOR_CUTOFF_C    = 700.0f;
const float REAL_CUTOFF_C      = 540.0f;
const float OVERSHOOT_INHIBIT_C= 30.0f;
const float OVERSHOOT_FAULT_C  = 80.0f;
const uint32_t TC_READ_MS      = 230;
const uint32_t TC_FAIL_MS      = 1000;
const uint32_t CTRL_STALE_MS   = 600;
const uint32_t NO_RISE_WIN_MS  = 30000;
const float    NO_RISE_MIN_C   = 3.0f;
const float    NO_RISE_BELOW_C = 150.0f;
const float    HOT_FAN_HYST_C  = 40.0f;   // fan restarts only if the gun really reheats

// =====================================================================
//  Helpers
// =====================================================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  #define PWM_SETUP(pin, ch, freq, bits) ledcAttach(pin, freq, bits)
  #define PWM_WRITE(pin, ch, val)        ledcWrite(pin, val)
#else
  #define PWM_SETUP(pin, ch, freq, bits) do { ledcSetup(ch, freq, bits); ledcAttachPin(pin, ch); } while (0)
  #define PWM_WRITE(pin, ch, val)        ledcWrite(ch, val)
#endif
#define CH_FAN    1
#define CH_BL     2

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int   clampi(int v, int lo, int hi)       { return v < lo ? lo : (v > hi ? hi : v); }
static constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

// =====================================================================
//  Shared data  (safetyTask  <->  loop)
// =====================================================================
int  heatMode = 0;          // 0 = phase angle (triac), 1 = ON/OFF window (SSR)
int  zcOffsetUs = 350;
int  softStep = 2;          // soft start: max % rise per 10 ms
int  brakeSec = 4;          // predictive braking time
bool quickHeat = true;      // less air while far below the target
static uint32_t lastReachS = 0, zcRate = 0;
static bool armed = false;          // main switch: only touch (or web) turns it on; boots OFF
static uint32_t askOnUntil = 0;     // gun lifted while OFF: ask to be switched on
static bool srcStand = false;   // last ON/OFF request: true = stand (reed), false = touch
bool reedAuto = REED_AUTO, encInvT = ENC_TEMP_INVERT, encInvF = ENC_FAN_INVERT;

enum Fault : uint8_t { F_NONE = 0, F_SENSOR, F_OVER_SENSOR, F_OVER_REAL, F_OVERSHOOT, F_NO_RISE, F_NO_ZC, F_STUCK };
static const char *faultName(uint8_t f) {
  switch (f) {
    case F_SENSOR:      return "SENSOR ERR";
    case F_OVER_SENSOR: return "OVER TEMP";
    case F_OVER_REAL:   return "OVER TEMP";
    case F_OVERSHOOT:   return "OVERSHOOT";
    case F_NO_RISE:     return "NO HEAT RISE";
    case F_NO_ZC:       return "NO ZERO CROSS";
    case F_STUCK:       return "TRIAC SHORT";
    default:            return "";
  }
}

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile float    g_raw = NAN, g_sensor = NAN, g_real = NAN;
static volatile bool     g_valid = false;
static volatile uint32_t g_seq = 0, g_sampleMs = 0;
static volatile float    g_reqHeater = 0, g_reqFan = 0;
static volatile uint32_t g_reqMs = 0;
static volatile float    g_outHeater = 0, g_outFan = 0;
static volatile uint8_t  g_fault = F_NONE;
static volatile bool     g_airLimit = false;
static volatile bool     g_clearFault = false;
static volatile int      g_setpoint = 200;
static volatile int      g_offset = 0;
static volatile bool     g_calOn = true;
static volatile int      g_fanMinPct = 30;

struct SensorSnap { bool valid; float raw, sensor, real; uint32_t seq, ms; };
static SensorSnap getSensor() {
  SensorSnap s;
  portENTER_CRITICAL(&g_mux);
  s.valid = g_valid; s.raw = g_raw; s.sensor = g_sensor; s.real = g_real;
  s.seq = g_seq; s.ms = g_sampleMs;
  portEXIT_CRITICAL(&g_mux);
  return s;
}

// =====================================================================
//  Airflow calibration
// =====================================================================
const int16_t calFanPts[]  = {30, 60, 90};
const int16_t calSensPts[] = {100, 150, 200, 250, 300, 350, 400, 450, 500};
const int16_t calRealDefault[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};
int16_t calRealTbl[3][9] = {
  {81, 116, 156, 193, 235, 273, 315, 349, 383},
  {85, 119, 150, 189, 225, 260, 310, 343, 384},
  {85, 127, 160, 190, 229, 261, 300, 333, 367}};

static float lerpf(float x, float x0, float x1, float y0, float y1) {
  if (x1 == x0) return y0;
  return y0 + (y1 - y0) * ((x - x0) / (x1 - x0));
}
static float interpSeries(float x, const int16_t *xs, const int16_t *ys, uint8_t n) {
  if (x <= xs[0]) return lerpf(x, xs[0], xs[1], ys[0], ys[1]);
  for (uint8_t i = 1; i < n; i++)
    if (x <= xs[i]) return lerpf(x, xs[i - 1], xs[i], ys[i - 1], ys[i]);
  return lerpf(x, xs[n - 2], xs[n - 1], ys[n - 2], ys[n - 1]);
}
static float airflowCal(float sensorC, float fanPct) {
  uint8_t lo = 0, hi = 1;
  if (fanPct <= calFanPts[0]) { lo = 0; hi = 1; }
  else if (fanPct >= calFanPts[2]) { lo = 1; hi = 2; }
  else for (uint8_t i = 1; i < 3; i++) if (fanPct <= calFanPts[i]) { lo = i - 1; hi = i; break; }
  float a = interpSeries(sensorC, calSensPts, calRealTbl[lo], 9);
  float b = interpSeries(sensorC, calSensPts, calRealTbl[hi], 9);
  return lerpf(fanPct, calFanPts[lo], calFanPts[hi], a, b);
}

static int mapFanDisplayToActual(int disp) {
  int fm = g_fanMinPct;
  if (disp <= FAN_DISPLAY_MIN) return fm;
  if (disp >= FAN_MAX_PCT) return FAN_MAX_PCT;
  return fm + (disp - FAN_DISPLAY_MIN) * (FAN_MAX_PCT - fm) / (FAN_MAX_PCT - FAN_DISPLAY_MIN);
}

// =====================================================================
//  AC phase-angle heater drive (50/60 Hz)
// =====================================================================
static hw_timer_t *phTimer = NULL;
static volatile uint32_t phDelayUs = 0, phLastZcUs = 0, phFeedMs = 0, phZcCount = 0, phHalfUs = 10000;
static volatile bool    phHalfWave = false, phSecond = false;
static volatile uint8_t phLongGaps = 0;
static float phApplied = 0, phDone = -1;
static int   phDoneOfs = 0;
static uint32_t phDoneHalf = 0;

static void IRAM_ATTR phFire() {
  uint32_t d = phDelayUs;
  if (!d) return;
  digitalWrite(PIN_HEATER, HIGH);
  delayMicroseconds(100);
  digitalWrite(PIN_HEATER, LOW);
  if (phHalfWave && !phSecond) {                 // fire the other half cycle too
    phSecond = true;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    timerAlarm(phTimer, d + phHalfUs, false, 0);
#else
    timerAlarmWrite(phTimer, d + phHalfUs, false);
    timerAlarmEnable(phTimer);
#endif
  }
}
static void IRAM_ATTR phZeroCross() {
  uint32_t us = micros(), gap = us - phLastZcUs;
  if (gap < 7000) return;                        // noise filter
  phLastZcUs = us;
  if (gap < 11000) { phHalfUs = gap; phLongGaps = 0; phHalfWave = false; }
  else if (gap > 15000 && gap < 23000) {         // one zero-cross per full cycle
    if (phLongGaps < 10) phLongGaps = phLongGaps + 1;
    else { phHalfWave = true; phHalfUs = gap / 2; }
  }
  phSecond = false;
  phZcCount = phZcCount + 1;
  uint32_t d = phDelayUs;
  if (!d || (int32_t)(millis() - phFeedMs) > 100) return;   // safety task stalled -> off
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  timerWrite(phTimer, 0);
  timerAlarm(phTimer, d, false, 0);
#else
  timerRestart(phTimer);
  timerAlarmWrite(phTimer, d, false);
  timerAlarmEnable(phTimer);
#endif
}
static void phaseStop() { phDelayUs = 0; phApplied = 0; phDone = -1; }
// power % -> firing delay, linear in real heating power
static void phaseSet(float pct) {
  if (pct > phApplied + softStep) phApplied += softStep;   // soft rise
  else phApplied = pct;                                    // instant fall
  phFeedMs = millis();
  uint32_t half = (phHalfUs + 250) / 500 * 500;
  if (phApplied == phDone && zcOffsetUs == phDoneOfs && half == phDoneHalf) return;
  phDone = phApplied; phDoneOfs = zcOffsetUs; phDoneHalf = half;
  if (phApplied < 2.0f) { phDelayUs = 0; return; }
  float target = phApplied / 100.0f, lo = 0, hi = PI;
  for (int i = 0; i < 16; i++) {
    float a = (lo + hi) * 0.5f;
    if (1.0f - a / PI + sinf(2 * a) / (2 * PI) > target) lo = a; else hi = a;
  }
  uint32_t us = (uint32_t)(lo / PI * half);
  us = constrain(us, 500UL, (unsigned long)(half - 1000));
  phDelayUs = min((uint32_t)(us + zcOffsetUs), (uint32_t)(half - 500));
}
static void phaseBegin() {
  pinMode(PIN_ZC, INPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  phTimer = timerBegin(1000000);
  timerAttachInterrupt(phTimer, &phFire);
#else
  phTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(phTimer, &phFire, true);
#endif
  attachInterrupt(digitalPinToInterrupt(PIN_ZC), phZeroCross, RISING);
}

// =====================================================================
//  SAFETY TASK  (core 0) : sensor + heater/fan output owner
// =====================================================================
static bool tcRead(float &c) {
  digitalWrite(PIN_TC_CS, LOW);
  delayMicroseconds(10);
  uint16_t v = 0;
  for (int i = 15; i >= 0; i--) {
    digitalWrite(PIN_TC_SCK, LOW);
    delayMicroseconds(2);
    if (digitalRead(PIN_TC_SO)) v |= (1u << i);
    digitalWrite(PIN_TC_SCK, HIGH);
    delayMicroseconds(2);
  }
  digitalWrite(PIN_TC_CS, HIGH);
  digitalWrite(PIN_TC_SCK, LOW);
  if ((v & 0x8000) || (v & 0x0004)) return false;
  if ((v >> 3) == 0) return false;
  c = (v >> 3) * 0.25f;
  return true;
}

// reject a single wild reading; accept a jump only if the next reading agrees
static bool spikeOk(float c) {
  static float good = NAN, last = NAN;
  bool ok = isnan(good) || fabsf(c - good) < 40 || fabsf(c - last) < 20;
  last = c;
  if (ok) good = c;
  return ok;
}

static void safetyLatch(uint8_t f) {
  if (g_fault == F_NONE) g_fault = f;
}

static void safetyTask(void *) {
  esp_task_wdt_add(NULL);
  uint32_t startMs = millis(), lastRead = 0, lastValidMs = startMs, lastHeaterOnMs = 0;
  bool forceFan = false, riseActive = false;
  float riseRef = 0; uint32_t riseMs = 0;
  int prevSet = g_setpoint; uint32_t setChgMs = 0;
  float prevFanOut = 0; uint32_t kickUntil = 0;
  uint32_t zcSeen = 0, zcSeenMs = startMs;
  float offMin = NAN;
  int lastHeatMode = -1;

  for (;;) {
    uint32_t now = millis();
    esp_task_wdt_reset();

    if (now - lastRead >= TC_READ_MS) {
      lastRead = now;
      float c;
      if (tcRead(c) && spikeOk(c)) {
        lastValidMs = now;
        float sensor = c + (g_calOn ? (float)g_offset : 0.0f);
        float real = g_calOn ? airflowCal(sensor, g_outFan > 0 ? (float)g_outFan : (float)g_fanMinPct) : c;
        portENTER_CRITICAL(&g_mux);
        g_raw = c; g_sensor = sensor; g_real = real; g_valid = true;
        g_sampleMs = now; g_seq++;
        portEXIT_CRITICAL(&g_mux);
      }
    }
    if (now - lastValidMs > TC_FAIL_MS) {
      portENTER_CRITICAL(&g_mux);
      g_valid = false; g_raw = g_sensor = g_real = NAN;
      portEXIT_CRITICAL(&g_mux);
    }

    SensorSnap s = getSensor();

    if (g_setpoint != prevSet) { prevSet = g_setpoint; setChgMs = now; }

    if (g_fault == F_NONE) {
      if (!s.valid) {
        if (now - startMs > TC_FAIL_MS + 500) safetyLatch(F_SENSOR);
      } else {
        if (s.sensor >= SENSOR_CUTOFF_C) safetyLatch(F_OVER_SENSOR);
        else if (s.real >= REAL_CUTOFF_C) safetyLatch(F_OVER_REAL);
        else if (s.real > g_setpoint + OVERSHOOT_FAULT_C && (now - lastHeaterOnMs) < 3000 &&
                 (now - setChgMs) > 5000)
          safetyLatch(F_OVERSHOOT);
        // heater off for 20 s but temperature climbing = shorted triac
        if (now - lastHeaterOnMs > 20000) {
          if (isnan(offMin) || s.sensor < offMin) offMin = s.sensor;
          if (s.sensor > 150 && s.sensor - offMin > 40) safetyLatch(F_STUCK);
        } else offMin = NAN;
        bool cond = (g_outHeater >= 60.0f) && (g_outFan > 0) && s.sensor < NO_RISE_BELOW_C &&
                    (g_setpoint - s.real) > 30.0f;
        if (cond) {
          if (!riseActive) { riseActive = true; riseRef = s.sensor; riseMs = now; }
          else if (now - riseMs >= NO_RISE_WIN_MS) {
            if (s.sensor - riseRef < NO_RISE_MIN_C) safetyLatch(F_NO_RISE);
            riseRef = s.sensor; riseMs = now;
          }
        } else riseActive = false;
      }
    } else if (g_clearFault) {
      g_clearFault = false;
      if (s.valid && s.raw <= COOL_DONE_C) { g_fault = F_NONE; riseActive = false; }
    }

    float heater = clampf(g_reqHeater, 0, PEAK_MAX_DUTY);
    float fan = clampf(g_reqFan, 0, 100);
    // signed compare: the other core may write g_reqMs after "now" was taken
    if ((int32_t)(now - g_reqMs) > (int32_t)CTRL_STALE_MS) heater = 0;
    if (g_fault != F_NONE || !s.valid) { heater = 0; fan = 100; }
    else if (s.real > g_setpoint + OVERSHOOT_INHIBIT_C) heater = 0;
    // hold just below the sensor cut-off instead of tripping OVER TEMP
    g_airLimit = heater > 0 && s.valid && s.sensor >= SENSOR_CUTOFF_C - 20.0f;
    if (g_airLimit) heater = 0;

    if (s.valid) {
      if (s.raw >= COOL_DONE_C + HOT_FAN_HYST_C) forceFan = true;
      else if (s.raw <= COOL_DONE_C) forceFan = false;
    } else forceFan = true;
    if (forceFan && fan < 100) fan = (fan > 0) ? fan : 100;
    if (heater > 0 && fan < g_fanMinPct) fan = g_fanMinPct;

    g_outHeater = heater; g_outFan = fan;
    if (heater > 0) lastHeaterOnMs = now;

    if (phZcCount != zcSeen) { zcSeen = phZcCount; zcSeenMs = now; }
    // changing heater mode must never leave the gate pin stuck HIGH
    if (heatMode != lastHeatMode) {
      lastHeatMode = heatMode;
      phaseStop();
      digitalWrite(PIN_HEATER, LOW);
    }
    if (heatMode == 0) {
      if (heater > 10 && now - zcSeenMs > 1500) safetyLatch(F_NO_ZC);
      phaseSet(heater);
    } else {
      phaseStop();
      digitalWrite(PIN_HEATER, (now % HEATER_WINDOW_MS) < (uint32_t)(heater * HEATER_WINDOW_MS / 100.0f));
    }
    float fanDrive = fan;
    if (fan > 0.5f && prevFanOut < 0.5f && fan < FAN_KICK_BELOW) kickUntil = now + FAN_KICK_MS;
    if (fan > 0.5f && (int32_t)(kickUntil - now) > 0) fanDrive = 100.0f;
    prevFanOut = fan;
    PWM_WRITE(PIN_FAN, CH_FAN, (uint32_t)(fanDrive * 1023.0f / 100.0f + 0.5f));

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// =====================================================================
//  Settings (NVS)
// =====================================================================
Preferences prefs;
int   setpointC = 200;
int   fanCmdPct = 50;
float Kp = 2.0f, Ki = 0.12f, Kd = 6.0f;
bool  settingsDirty = false;
uint32_t settingsDirtyMs = 0;

int      chSet[NUM_CH], chFan[NUM_CH];
int      curCh = 0;
int      autoOffMin = AUTO_OFF_DEFAULT_MIN;
bool     buzzMute = false;
int      postSec = 20;            // fan after-run below "cool done"
bool     chLock = true;           // knobs do not overwrite channel presets
uint32_t runMin = 0, runAccMs = 0;

int dispInv = DISPLAY_INVERT, dispBgr = DISPLAY_BGR, dispFlip = DISPLAY_FLIP;

#define PAL_N 8
static const uint16_t PAL[PAL_N] = {0xFFFF, 0x7EFF, 0x5FF1, 0xFF08, 0xFC63, 0xFBD7, 0xABDF, 0xFA28};
static const char *PAL_NAME[PAL_N] = {"White", "Ice", "Green", "Yellow", "Orange", "Pink", "Purple", "Red"};
int eyeColIdx = 0;
int fxColIdx  = 0;

static void markDirty(uint32_t now) { settingsDirty = true; settingsDirtyMs = now; }
static void saveSettings() {
  prefs.putInt("set", setpointC);   prefs.putInt("fan", fanCmdPct);
  prefs.putInt("off", g_offset);    prefs.putInt("fmin", g_fanMinPct);
  prefs.putBool("cal", g_calOn);
  prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
  prefs.putBytes("tbl", calRealTbl, sizeof(calRealTbl));
  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); prefs.putInt(k, chSet[i]);
    snprintf(k, sizeof k, "c%df", i); prefs.putInt(k, chFan[i]);
  }
  prefs.putInt("ch", curCh);
  prefs.putInt("aoff", autoOffMin);
  prefs.putInt("post", postSec);  prefs.putBool("lock", chLock);
  prefs.putBool("mute", buzzMute);
  prefs.putUInt("runm", runMin);
  prefs.putInt("eyec", eyeColIdx);
  prefs.putInt("fxc", fxColIdx);
  prefs.putInt("dinv", dispInv);
  prefs.putInt("dbgr", dispBgr);
  prefs.putInt("dflp", dispFlip);
  prefs.putInt("hmode", heatMode);  prefs.putInt("zco", zcOffsetUs);
  prefs.putInt("soft", softStep);   prefs.putInt("brk9", brakeSec); prefs.putBool("qh", quickHeat);
  prefs.putFloat("maxn", NORMAL_MAX_DUTY); prefs.putFloat("maxp", PEAK_MAX_DUTY);
  prefs.putFloat("cool2", COOL_DONE_C);
  prefs.putBool("reed", reedAuto); prefs.putBool("invt2", encInvT); prefs.putBool("invf2", encInvF);
  settingsDirty = false;
}
static void loadSettings() {
  prefs.begin("blower", false);
  setpointC = clampi(prefs.getInt("set", 200), SET_MIN_C, SET_MAX_C);
  fanCmdPct = clampi(prefs.getInt("fan", 50), FAN_MIN_PCT, FAN_MAX_PCT);
  g_offset = clampi(prefs.getInt("off", 0), -100, 100);
  g_fanMinPct = clampi(prefs.getInt("fmin", 30), 10, 100);
  g_calOn = prefs.getBool("cal", true);
  Kp = prefs.getFloat("kp", Kp); Ki = prefs.getFloat("ki", Ki); Kd = prefs.getFloat("kd", Kd);
  if (prefs.getBytesLength("tbl") == sizeof(calRealTbl)) {
    int16_t tmp[3][9];
    prefs.getBytes("tbl", tmp, sizeof(tmp));
    bool ok = true;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) if (tmp[i][j] < 0 || tmp[i][j] > 900) ok = false;
    if (ok) memcpy(calRealTbl, tmp, sizeof(tmp));
  }

  char k[8];
  for (int i = 0; i < NUM_CH; i++) {
    snprintf(k, sizeof k, "c%dt", i); chSet[i] = clampi(prefs.getInt(k, CH_DEF_SET[i]), SET_MIN_C, SET_MAX_C);
    snprintf(k, sizeof k, "c%df", i); chFan[i] = clampi(prefs.getInt(k, CH_DEF_FAN[i]), FAN_MIN_PCT, FAN_MAX_PCT);
  }
  if (!prefs.isKey("ch")) {
    chSet[0] = setpointC; chFan[0] = fanCmdPct; curCh = 0;
  } else curCh = clampi(prefs.getInt("ch", 0), 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  autoOffMin = clampi(prefs.getInt("aoff", AUTO_OFF_DEFAULT_MIN), 0, 120);
  buzzMute = prefs.getBool("mute", false);
  postSec = clampi(prefs.getInt("post", 20), 0, 120);
  chLock = prefs.getBool("lock", true);
  runMin = prefs.getUInt("runm", 0);
  eyeColIdx = clampi(prefs.getInt("eyec", 0), 0, PAL_N - 1);
  fxColIdx  = clampi(prefs.getInt("fxc", 0), 0, PAL_N - 1);
  dispInv  = clampi(prefs.getInt("dinv", DISPLAY_INVERT), 0, 1);
  dispBgr  = clampi(prefs.getInt("dbgr", DISPLAY_BGR), 0, 1);
  dispFlip = clampi(prefs.getInt("dflp", DISPLAY_FLIP), 0, 3);
  heatMode = clampi(prefs.getInt("hmode", 0), 0, 1);
  zcOffsetUs = clampi(prefs.getInt("zco", 350), 0, 1500);
  softStep = clampi(prefs.getInt("soft", 2), 1, 10);
  brakeSec = clampi(prefs.getInt("brk9", 2), 0, 15);
  quickHeat = prefs.getBool("qh", true);
  NORMAL_MAX_DUTY = clampf(prefs.getFloat("maxn", 90), 30, 100);
  PEAK_MAX_DUTY = clampf(prefs.getFloat("maxp", 100), 30, 100);
  COOL_DONE_C = clampf(prefs.getFloat("cool2", 100), 40, 100);
  reedAuto = prefs.getBool("reed", REED_AUTO);
  encInvT = prefs.getBool("invt2", ENC_TEMP_INVERT);
  encInvF = prefs.getBool("invf2", ENC_FAN_INVERT);
  g_setpoint = setpointC;
}

enum { OV_NONE, OV_BOOST, OV_PROF };
static uint8_t  ov = OV_NONE, profStage = 0;
static int      ovBase = 200;
static uint32_t ovUntil = 0, stageStart = 0, holdStart = 0, heatStartMs = 0;
static float    heatFrom = 25, coolFrom = 300;
static const int      BOOST_ADD_C = 50;
static const uint32_t BOOST_MS = 30000, STAGE_LIMIT_MS = 150000;
static const int      PROF_TEMP[2] = {150, 180};                  // preheat, soak; peak = channel temp
static const uint32_t PROF_HOLD_MS[3] = {60000, 60000, 40000};
static const char    *PROF_NAME[3] = {"Preheat", "Soak", "Reflow"};

static void endOverride() {
  if (ov == OV_NONE) return;
  ov = OV_NONE; setpointC = ovBase; g_setpoint = setpointC;
}
static void syncChannel() { if (chLock) return; chSet[curCh] = ov ? ovBase : setpointC; chFan[curCh] = fanCmdPct; }

// =====================================================================
//  Rotary encoders (KY-040)
// =====================================================================
#define DIR_CW  0x10
#define DIR_CCW 0x20
enum { R_START, R_CW_FINAL, R_CW_BEGIN, R_CW_NEXT, R_CCW_BEGIN, R_CCW_FINAL, R_CCW_NEXT };
static const uint8_t DRAM_ATTR ttable[7][4] = {
  {R_START,    R_CW_BEGIN,  R_CCW_BEGIN, R_START},
  {R_CW_NEXT,  R_START,     R_CW_FINAL,  R_START | DIR_CW},
  {R_CW_NEXT,  R_CW_BEGIN,  R_START,     R_START},
  {R_CW_NEXT,  R_CW_BEGIN,  R_CW_FINAL,  R_START},
  {R_CCW_NEXT, R_START,     R_CCW_BEGIN, R_START},
  {R_CCW_NEXT, R_CCW_FINAL, R_START,     R_START | DIR_CCW},
  {R_CCW_NEXT, R_CCW_FINAL, R_CCW_BEGIN, R_START}};

struct Encoder {
  uint8_t pClk, pDt, pSw;
  bool invert;
  volatile uint8_t state;
  volatile int32_t delta;
  bool swStable, swLast;
  uint32_t swChangeMs, swPressMs;
  bool swPressedEvent;
  uint32_t lastDetentMs;
  bool swShortEvent;
  bool swLongDone, swLongEvent;
};
static Encoder encT = {PIN_ENT_CLK, PIN_ENT_DT, PIN_ENT_SW, ENC_TEMP_INVERT, 0, 0, false, false, 0, 0, false, 0, false};
static Encoder encF = {PIN_ENF_CLK, PIN_ENF_DT, PIN_ENF_SW, ENC_FAN_INVERT, 0, 0, false, false, 0, 0, false, 0, false};

static void IRAM_ATTR encIsr(void *arg) {
  Encoder *e = (Encoder *)arg;
  uint8_t p = (digitalRead(e->pDt) << 1) | digitalRead(e->pClk);
  e->state = ttable[e->state & 0x0f][p];
  uint8_t d = e->state & 0x30;
  if (d == DIR_CW) e->delta = e->delta + 1;
  else if (d == DIR_CCW) e->delta = e->delta - 1;
}
static void encBegin(Encoder &e) {
  pinMode(e.pClk, INPUT_PULLUP); pinMode(e.pDt, INPUT_PULLUP); pinMode(e.pSw, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(e.pClk), encIsr, &e, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(e.pDt), encIsr, &e, CHANGE);
}
static int32_t encTake(Encoder &e) {
  portENTER_CRITICAL(&g_mux);
  int32_t d = e.delta; e.delta = 0;
  portEXIT_CRITICAL(&g_mux);
  return (e.pClk == PIN_ENT_CLK ? encInvT : encInvF) ? -d : d;
}
static int encSteps(Encoder &e, int32_t d, uint32_t now, int maxMul) {
  if (d == 0) return 0;
  uint32_t gap = now - e.lastDetentMs;
  e.lastDetentMs = now;
  int mul = 1;
  if (gap < 45 || abs(d) >= 3) mul = 4; else if (gap < 100 || abs(d) >= 2) mul = 2;
  if (mul > maxMul) mul = maxMul;
  return d * mul;
}
static void encPollSwitch(Encoder &e, uint32_t now) {
  bool pressed = (digitalRead(e.pSw) == LOW);
  if (pressed != e.swLast) { e.swLast = pressed; e.swChangeMs = now; }
  if ((now - e.swChangeMs) > 30 && pressed != e.swStable) {
    e.swStable = pressed;
    if (pressed) { e.swPressMs = now; e.swPressedEvent = true; e.swLongDone = false; }
    else if (now - e.swPressMs < SHORT_PRESS_MS) e.swShortEvent = true;
  }
  if (e.swStable && !e.swLongDone && now - e.swPressMs >= 800) { e.swLongDone = true; e.swLongEvent = true; }
}

// =====================================================================
//  ON/OFF inputs  (Touch: hold 1 s  +  Magnetic switch)
// =====================================================================
static bool touchLast = false, touchStable = false, reedLast = false, reedStable = false;
static bool touchFired = true;          // true at boot: a finger/object already there is ignored
static uint32_t touchChg = 0, touchDownMs = 0, reedChg = 0, lastToggleMs = 0, petUntil = 0;
static bool toggleReq = false;
static uint8_t petCount = 0;
static uint8_t petStrokes = 0;                       // quick taps in one burst
static uint32_t petLastMs = 0, petBurstMs = 0, angryUntil = 0;
static int8_t reedReq = 0;

static void pollOnOff(uint32_t now) {
  bool t = digitalRead(PIN_TOUCH) == HIGH;
  if (t != touchLast) { touchLast = t; touchChg = now; }
  if (now - touchChg > 40 && t != touchStable) {
    touchStable = t;
    if (t) { touchDownMs = now; touchFired = false; }
    else if (!touchFired && now - touchDownMs <= TAP_MAX_MS) {   // short tap
      if (now - petLastMs > 1500) { petStrokes = 0; petBurstMs = now; }
      petLastMs = now; petUntil = now + 3000; petCount++;
      if (petStrokes < 250) petStrokes++;
      if (petStrokes >= 12 || (petStrokes >= 6 && now - petBurstMs > 4000)) angryUntil = now + 5000;
    }
  }
  if (touchStable && !touchFired && now - touchDownMs >= HOLD_MS) {
    touchFired = true;                  // only once per touch
    toggleReq = true; srcStand = false;
  }
  bool r = digitalRead(PIN_REED) == LOW;
  if (r != reedLast) { reedLast = r; reedChg = now; }
  if (now - reedChg > 60 && r != reedStable) {
    reedStable = r;
    if (reedAuto) { reedReq = r ? -1 : 1; srcStand = true; }
    else if (now - lastToggleMs > 600) { toggleReq = true; srcStand = true; lastToggleMs = now; }
  }
}

// =====================================================================
//  Buzzer
// =====================================================================
static const uint16_t BP_ON[]      = {70};
static const uint16_t BP_OFF[]     = {55, 70, 55};
static const uint16_t BP_REACHED[] = {300};
static const uint16_t BP_DENIED[]  = {40, 60, 40};
static const uint16_t BP_FAULT[]   = {220, 140, 220, 140, 220};
static const uint16_t BP_TICK[]    = {25};
static struct { const uint16_t *p; uint8_t n, i; uint32_t t; } beepS = {nullptr, 0, 0, 0};
#define BEEP(arr) beepStart(arr, sizeof(arr) / sizeof(arr[0]))
static void beepStart(const uint16_t *p, uint8_t n) {
  if (buzzMute && p != BP_FAULT) return;
  beepS.p = p; beepS.n = n; beepS.i = 0; beepS.t = millis();
  digitalWrite(PIN_BUZZER, HIGH);
}
static void beepUpdate(uint32_t now) {
  if (!beepS.p) return;
  if (now - beepS.t >= beepS.p[beepS.i]) {
    beepS.i++; beepS.t = now;
    if (beepS.i >= beepS.n) { digitalWrite(PIN_BUZZER, LOW); beepS.p = nullptr; }
    else digitalWrite(PIN_BUZZER, (beepS.i % 2) == 0);
  }
}

// =====================================================================
//  Heating controller  (loop / core 1)
// =====================================================================
enum Mode : uint8_t { M_SLEEP, M_HEAT, M_COOL, M_FAULT };
static Mode mode = M_COOL;
static bool calUi = false;                 // service menu open
static bool bootDecided = false;
static bool peakActive = false, peakLocked = false, reachedArmed = true, faultAck = false;
static uint32_t peakRunMs = 0, coolOkSince = 0, wakeUntil = 0, reachedUntil = 0;
static uint32_t lastSeq = 0, lastSampleMs = 0, adjustUntil = 0;
static float lastDuty = 0, holdEst = 30.0f;
static bool fast = false;
static float holdSp = 250;                 // temperature that holdEst belongs to
static int prevSp = 0;
static uint32_t chToastUntil = 0;
static uint8_t  autoWarnSec = 0;
static uint32_t lastWarnBeepMs = 0;

struct Pid {
  float integ = 0, lastMeas = NAN, dFilt = 0, lastSp = NAN;
  void reset() { integ = 0; lastMeas = NAN; dFilt = 0; lastSp = NAN; }
  float step(float sp, float meas, float dt, bool integrate, float outMax) {
    if (!isnan(lastSp) && sp != lastSp)
      integ = clampf(integ * clampf((sp - 25) / (lastSp - 25), 0.3f, 1.8f), 0, outMax);
    lastSp = sp;
    float e = sp - meas;
    if (!isnan(lastMeas) && dt > 0) {
      float raw = -(meas - lastMeas) / dt;
      dFilt += 0.25f * (raw - dFilt);
    }
    lastMeas = meas;
    float p = Kp * e, u = p + integ + Kd * dFilt;
    if (integrate && !(u >= outMax && e > 0) && !(u <= 0 && e < 0)) {
      float gain = (e < 0) ? 2.5f : 1.0f;
      integ = clampf(integ + Ki * gain * e * dt, 0, outMax);
    }
    return clampf(p + integ + Kd * dFilt, 0, outMax);
  }
} pid;

// Wi-Fi is on: stay at 240 MHz (switching the clock with the radio running is risky)
static void setCpu(uint32_t) { if (getCpuFrequencyMhz() != 240) setCpuFrequencyMhz(240); }

static uint32_t lastActivityMs = 0;
// stand-e rekhe OFF hole main screen thakbe, eto somoy por robot eyes
#define STAND_EYES_MS  (2UL * 60UL * 1000UL)
static bool offByStand = false;  // heater was switched off by the stand
static uint8_t blLevel = 255;
static void setBacklight(uint8_t v) {
  blLevel = v;
  if (PIN_TFT_BL >= 0) PWM_WRITE(PIN_TFT_BL, CH_BL, v);
}
static void activity(uint32_t now) { lastActivityMs = now; }

static void applyChannel(int c, uint32_t now, bool toast) {
  ov = OV_NONE;
  curCh = clampi(c, 0, NUM_CH - 1);
  setpointC = chSet[curCh]; fanCmdPct = chFan[curCh];
  g_setpoint = setpointC;
  reachedArmed = true; peakLocked = false;
  markDirty(now); adjustUntil = now + 1300; activity(now);
  if (toast) { chToastUntil = now + 1500; BEEP(BP_TICK); }
}

static void startHeating(uint32_t now) {
  mode = M_HEAT;
  SensorSnap st = getSensor(); heatFrom = st.valid ? st.real : 25; heatStartMs = now; lastReachS = 0;
  pid.reset(); peakActive = false; peakLocked = false; peakRunMs = 0;
  fast = false;
  reachedArmed = true; lastDuty = 0;
  wakeUntil = now + 1200; reachedUntil = 0;
  lastSampleMs = 0;
  setCpu(240); activity(now);
  BEEP(BP_ON);
}
static void startCooling(uint32_t now) {
  endOverride();
  SensorSnap st = getSensor(); coolFrom = st.valid ? st.raw : 300;
  mode = M_COOL; coolOkSince = 0; lastDuty = 0; peakActive = false;
  offByStand = false;
  fast = false;
  activity(now);
  prefs.putUInt("runm", runMin);
  BEEP(BP_OFF);
}

// one control step per new temperature sample
static void heatStep(float temp, float dt) {
  float err = setpointC - temp;

  if (setpointC != prevSp) {
    prevSp = setpointC;
    peakLocked = false; peakRunMs = 0;
    if (fabsf(err) > 8.0f) reachedArmed = true;     // no repeat beep on small knob changes
  }

  float pidDuty = pid.step(setpointC, temp, dt, !fast, NORMAL_MAX_DUTY);
  float rate = -pid.dFilt;                 // degrees per second, + = rising
  float hold = clampf(holdEst * (setpointC - 25) / (holdSp - 25), 0, NORMAL_MAX_DUTY);

  if (!peakLocked && fabsf(err) > FAST_ENTER_C) fast = true;

  if (fast) {
    // full power far away, 0 % when coasting down, brakes before the target
    lastDuty = clampf(hold + FAST_GAIN * (err - rate * brakeSec), 0, PEAK_MAX_DUTY);
    bool arrived = fabsf(err) < 4.0f && fabsf(rate) < 2.0f;
    bool settled = fabsf(err) <= 12.0f && fabsf(rate) < 0.5f;
    if (arrived || settled) {
      fast = false;
      pid.integ = clampf(hold + 2.0f * err, 0, NORMAL_MAX_DUTY);
    }
  } else {
    lastDuty = pidDuty;
    if (fabsf(err) < 3.0f && fabsf(rate) < 0.5f) {   // learn the holding power
      holdEst = hold + 0.02f * (lastDuty - hold);
      holdSp = setpointC;
    }
  }

  // limit on continuous full power
  if (fast && lastDuty > NORMAL_MAX_DUTY) peakRunMs += (uint32_t)(dt * 1000);
  if (peakRunMs > PEAK_MAX_RUN_MS) { fast = false; peakLocked = true; pid.integ = hold; }
  if (err <= PEAK_EXIT_ERR_C) { peakRunMs = 0; peakLocked = false; }
  peakActive = fast && lastDuty > NORMAL_MAX_DUTY;

  if (reachedArmed && fabsf(err) <= 2.0f) {
    reachedArmed = false; reachedUntil = millis() + 2500; BEEP(BP_REACHED);
    if (!lastReachS) lastReachS = (millis() - heatStartMs) / 1000 + 1;
  } else if (!reachedArmed && err > 15.0f) reachedArmed = true;
}

static void startBoost(uint32_t now) {
  if (ov == OV_BOOST) { endOverride(); BEEP(BP_TICK); }
  else {
    endOverride(); ovBase = setpointC; ov = OV_BOOST; ovUntil = now + BOOST_MS;
    setpointC = clampi(setpointC + BOOST_ADD_C, SET_MIN_C, SET_MAX_C); g_setpoint = setpointC; BEEP(BP_ON);
  }
  activity(now);
}
static void setStage(uint8_t n, uint32_t now) {
  profStage = n; stageStart = now; holdStart = 0;
  setpointC = n < 2 ? min(PROF_TEMP[n], ovBase) : ovBase; g_setpoint = setpointC;
  activity(now); BEEP(BP_TICK);
}
static void toggleProfile(uint32_t now) {
  if (ov == OV_PROF) { endOverride(); BEEP(BP_OFF); activity(now); return; }
  endOverride(); ovBase = setpointC; ov = OV_PROF; setStage(0, now);
}
static void overrideTick(uint32_t now, const SensorSnap &s) {
  if (ov == OV_BOOST && (int32_t)(now - ovUntil) >= 0) { endOverride(); BEEP(BP_TICK); }
  if (ov != OV_PROF || !s.valid) return;
  if (!holdStart) {
    if (s.real >= setpointC - 8) holdStart = now;
    else if (now - stageStart > STAGE_LIMIT_MS) { armed = false; startCooling(now); }   // cannot reach: stop
  } else if (now - holdStart >= PROF_HOLD_MS[profStage]) {
    if (profStage < 2) setStage(profStage + 1, now); else { armed = false; startCooling(now); }
  }
}

static void applyPanelCfg();
struct Cmd { char a[8]; float v; };
static Cmd cmdQ[32];
static volatile uint8_t cmdHead = 0, cmdTail = 0;
static volatile uint32_t webPollMs = 0;
static bool webRun = false;                 // heater was started from the phone

static void webProcess(uint32_t now) {
  static uint32_t zcT = 0, zcPrev = 0;
  if (now - zcT >= 1000) { zcT = now; zcRate = phZcCount - zcPrev; zcPrev = phZcCount; }
  while (cmdTail != cmdHead) {
    Cmd c = cmdQ[cmdTail]; cmdTail = (cmdTail + 1) % 32;
    auto is = [&](const char *n) { return !strcmp(c.a, n); };
    int i = (int)c.v;
    if (is("off")) { armed = false; offByStand = false; if (mode == M_HEAT) startCooling(now); continue; }
    if (calUi) continue;                      // service menu owns the settings
    activity(now);
    if (is("on")) {
      if (mode != M_HEAT && mode != M_FAULT && bootDecided && !(reedAuto && reedStable)) {
        armed = true; askOnUntil = 0; webRun = true; webPollMs = now; startHeating(now);
      } else BEEP(BP_DENIED);
    }
    else if (is("set"))   { endOverride(); setpointC = clampi(i, SET_MIN_C, SET_MAX_C); g_setpoint = setpointC; syncChannel(); adjustUntil = now + 1300; }
    else if (is("fan"))   { fanCmdPct = clampi(i, FAN_MIN_PCT, FAN_MAX_PCT); syncChannel(); adjustUntil = now + 1300; }
    else if (is("ch"))    applyChannel(i, now, true);
    else if (is("boost")) { if (mode == M_HEAT) startBoost(now); }
    else if (is("prof"))  { if (mode == M_HEAT) toggleProfile(now); }
    else if (is("ack"))   { if (mode == M_FAULT) faultAck = true; }
    else if (is("quick")) quickHeat = i != 0;
    else if (is("mute"))  buzzMute = i != 0;
    else if (is("aoff"))  autoOffMin = clampi(i, 0, 120);
    else if (is("brake")) brakeSec = clampi(i, 0, 15);
    else if (is("fmin"))  g_fanMinPct = clampi(i, 10, 100);
    else if (is("ofs"))   g_offset = clampi(i, -100, 100);
    else if (is("maxp"))  PEAK_MAX_DUTY = clampf(c.v, 30, 100);
    else if (is("kp"))    { Kp = clampf(c.v, 0, 20); pid.reset(); }
    else if (is("ki"))    { Ki = clampf(c.v, 0, 2); pid.reset(); }
    else if (is("kd"))    { Kd = clampf(c.v, 0, 60); pid.reset(); }
    else if (is("maxn"))  NORMAL_MAX_DUTY = clampf(c.v, 30, 100);
    else if (is("cal"))   g_calOn = i != 0;
    else if (is("hmode")) heatMode = clampi(i, 0, 1);
    else if (is("zc"))    zcOffsetUs = clampi(i, 0, 1500);
    else if (is("soft"))  softStep = clampi(i, 1, 10);
    else if (is("coolt")) COOL_DONE_C = clampf(c.v, 40, 100);
    else if (is("post"))  postSec = clampi(i, 0, 120);
    else if (is("lock"))  chLock = i != 0;
    else if (is("reed"))  reedAuto = i != 0;
    else if (is("invt"))  encInvT = i != 0;
    else if (is("invf"))  encInvF = i != 0;
    else if (is("eye"))   eyeColIdx = clampi(i, 0, PAL_N - 1);
    else if (is("fx"))    fxColIdx = clampi(i, 0, PAL_N - 1);
    else if (is("dinv"))  { dispInv = i != 0; applyPanelCfg(); }
    else if (is("dbgr"))  { dispBgr = i != 0; applyPanelCfg(); }
    else if (is("flip"))  { dispFlip = clampi(i, 0, 3); applyPanelCfg(); }
    else if (is("rst"))   { if (i == 5 && mode != M_HEAT) { prefs.clear(); delay(200); ESP.restart(); } }
    else if (c.a[0] == 't' && c.a[1] >= '0' && c.a[1] <= '2' && c.a[2] >= '0' && c.a[2] <= '8')
      calRealTbl[c.a[1] - '0'][c.a[2] - '0'] = clampi(i, 0, 900);
    else if (c.a[0] == 'c' && c.a[1] >= '0' && c.a[1] <= '3') {   // channel preset
      int n = c.a[1] - '0';
      if (c.a[2] == 't') {
        chSet[n] = clampi(i, SET_MIN_C, SET_MAX_C);
        if (n == curCh) { endOverride(); setpointC = chSet[n]; g_setpoint = setpointC; }
      } else { chFan[n] = clampi(i, FAN_MIN_PCT, FAN_MAX_PCT); if (n == curCh) fanCmdPct = chFan[n]; }
    }
    markDirty(now);
  }
  // dead-man switch: phone started the heat, phone must stay connected
  if (mode != M_HEAT) webRun = false;
  else if (webRun && (int32_t)(now - webPollMs) > 6000) { armed = false; startCooling(now); }
}

static void controlUpdate(uint32_t now) {
  SensorSnap s = getSensor();
  uint8_t fault = g_fault;

  if (!bootDecided) {
    if (s.valid) { bootDecided = true; mode = (s.raw > COOL_DONE_C) ? M_COOL : M_SLEEP; }
    else if (now > 3000) { bootDecided = true; mode = M_COOL; }
    toggleReq = false; reedReq = 0;
  }

  if (fault && mode != M_FAULT) {
    mode = M_FAULT; armed = false; faultAck = false; peakActive = false; lastDuty = 0;
    fast = false;
    setCpu(240); activity(now); BEEP(BP_FAULT);
  }

  if (toggleReq || reedReq) {
    const bool tq = toggleReq; const int8_t rq = reedReq;
    toggleReq = false; reedReq = 0;
    activity(now);
    if (mode == M_FAULT) { faultAck = true; BEEP(BP_DENIED); }
    else if (bootDecided) {
      if (tq && !srcStand) {                       // touch hold = main switch
        if (armed || mode == M_HEAT) {
          armed = false; offByStand = false;
          if (mode == M_HEAT) startCooling(now); else BEEP(BP_TICK);
        }
        else if (calUi) BEEP(BP_DENIED);
        else {
          armed = true; askOnUntil = 0;
          if (reedAuto && reedStable) { offByStand = true; activity(now); BEEP(BP_ON); }   // heat on lift
          else startHeating(now);
        }
      } else {                                     // stand (reed)
        const bool lifted = reedAuto ? (rq > 0) : !reedStable;
        if (!lifted) {
          askOnUntil = 0;
          if (mode == M_HEAT) { startCooling(now); offByStand = true; }
        }
        else if (!armed) { askOnUntil = now + 5000; activity(now); BEEP(BP_DENIED); }
        else if (!calUi && mode != M_HEAT) startHeating(now);
      }
    }
  }

  webProcess(now);
  static uint8_t seenPet = 0;                      // a tap keeps the heater awake
  if (petCount != seenPet) { seenPet = petCount; if (mode == M_HEAT) activity(now); }

  autoWarnSec = 0;
  if (mode == M_HEAT && autoOffMin > 0) {
    uint32_t lim = (uint32_t)autoOffMin * 60000UL, idle = (int32_t)(now - lastActivityMs) > 0 ? now - lastActivityMs : 0;
    if (idle >= lim) { armed = false; startCooling(now); }
    else if (lim - idle <= AUTO_OFF_WARN_MS) {
      autoWarnSec = (uint8_t)((lim - idle) / 1000 + 1);
      if (now - lastWarnBeepMs >= 5000) { lastWarnBeepMs = now; BEEP(BP_DENIED); }
    }
  }

  float reqH = 0, reqF = 0;
  switch (mode) {
    case M_SLEEP:
      reqF = 0;
      break;
    case M_COOL:
      reqF = 100;
      if (s.valid && s.raw <= COOL_DONE_C) {
        if (!coolOkSince) coolOkSince = now;
      } else if (!s.valid || s.raw > COOL_DONE_C + 3) coolOkSince = 0;
      if (coolOkSince && now - coolOkSince >= 2000UL + postSec * 1000UL) { mode = M_SLEEP; activity(now); }
      break;
    case M_FAULT:
      reqF = 100;
      if (!fault) { mode = M_COOL; coolOkSince = 0; }
      else if (faultAck && s.valid && s.raw <= COOL_DONE_C) g_clearFault = true;
      break;
    case M_HEAT: {
      overrideTick(now, s);
      if (mode != M_HEAT) { reqF = 100; break; }
      reqF = mapFanDisplayToActual(fanCmdPct);
      if (quickHeat && fast && fanCmdPct > 40 && s.valid && setpointC - s.real > 60) reqF = mapFanDisplayToActual(40);
      if (s.valid && s.seq != lastSeq) {
        float dt = clampf((lastSampleMs ? (s.ms - lastSampleMs) : 230) / 1000.0f, 0.05f, 1.0f);
        lastSeq = s.seq; lastSampleMs = s.ms;
        heatStep(s.real, dt);
      }
      reqH = s.valid ? lastDuty : 0;
      break;
    }
  }
  g_reqHeater = reqH; g_reqFan = reqF; g_reqMs = now;
}

static void runtimeTick(uint32_t now) {
  static uint32_t last = 0;
  if (mode == M_HEAT && g_outHeater > 0) { if (last) runAccMs += now - last; last = now; }
  else last = 0;
  if (runAccMs >= 60000) {
    runAccMs -= 60000; runMin++;
    if (runMin % 10 == 0) prefs.putUInt("runm", runMin);
  }
}

// =====================================================================
//  DISPLAY  : native 320x240, strip renderer (2 x 320x30 RAM buffers) + DMA
// =====================================================================
#define SCR_W    320
#define SCR_H    240
#define STRIP_H  30
#define LS       2.0f

TFT_eSPI tft = TFT_eSPI();
static GFXcanvas16 *cvs[2] = {nullptr, nullptr};
static GFXcanvas16 *cv = nullptr;
static uint16_t    *fb = nullptr;
static int          oy = 0;
static bool         dmaOk = false;
static uint32_t     stripHash[240 / 30];
static bool         redrawAll = true;

static const uint16_t WHITE = 0xFFFF;
static uint16_t eyeC = 0xFFFF, fxC = 0xFFFF;

static const uint16_t C_PANEL = rgb565(10, 17, 38);
static const uint16_t C_GREY  = rgb565(150, 165, 200);

static void applyPanelCfg() {
  uint8_t flip = 0;
  switch (dispFlip) { case 1: flip = 0x80; break; case 2: flip = 0x40; break; case 3: flip = 0xC0; break; default: break; }
  uint8_t madctl = 0x20 | flip | (dispBgr ? 0x08 : 0x00);
  tft.writecommand(0x36); tft.writedata(madctl);
  tft.writecommand(dispInv ? 0x21 : 0x20);
  redrawAll = true;
}

// ---------------------------------------------------------------------
//  Pixel primitives (all write into the current strip, anti-aliased)
// ---------------------------------------------------------------------
static inline uint16_t mix565(uint16_t bg, uint16_t fg, uint8_t a) {
  if (a == 255) return fg;
  if (a == 0) return bg;
  uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07E0F81FUL;
  uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07E0F81FUL;
  uint32_t al = (a + 4) >> 3;
  uint32_t r = (((f - b) * al) >> 5) + b;
  r &= 0x07E0F81FUL;
  return (uint16_t)(r | (r >> 16));
}
static inline bool rowVis(int y0, int y1) { return y1 >= oy && y0 < oy + STRIP_H; }

// Fast polynomial atan2 in degrees (~5x faster than atan2f, <0.02 deg error)
static inline float fastAtan2Deg(float y, float x) {
  float ax = fabsf(x), ay = fabsf(y);
  float mn = min(ax, ay), mx = max(ax, ay);
  if (mx < 1e-6f) return 0.0f;
  float a = mn / mx;
  float s = a * a;
  float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
  if (ay > ax) r = 1.57079637f - r;
  if (x < 0)   r = 3.14159274f - r;
  if (y < 0)   r = -r;
  return r * 57.2957795f;
}

static inline void putPx(int x, int y, uint16_t c, uint8_t a) {
  y -= oy;
  if ((unsigned)x >= SCR_W || (unsigned)y >= STRIP_H) return;
  uint16_t *p = fb + y * SCR_W + x;
  *p = (a == 255) ? c : mix565(*p, c, a);
}
static void hSpan(int x0, int x1, int y, uint16_t c, uint8_t a) {
  y -= oy;
  if ((unsigned)y >= STRIP_H) return;
  if (x0 < 0) x0 = 0;
  if (x1 > SCR_W) x1 = SCR_W;
  if (x1 <= x0) return;
  uint16_t *p = fb + y * SCR_W + x0;
  if (a == 255) { for (int i = x0; i < x1; i++) *p++ = c; }
  else { for (int i = x0; i < x1; i++, p++) *p = mix565(*p, c, a); }
}
static void spanAA(float xa, float xb, int y, uint16_t c, uint8_t a = 255) {
  if (xb <= xa || a == 0) return;
  if (y - oy < 0 || y - oy >= STRIP_H) return;
  int ia = (int)floorf(xa), ib = (int)floorf(xb);
  if (ia == ib) { putPx(ia, y, c, (uint8_t)(a * (xb - xa))); return; }
  putPx(ia, y, c, (uint8_t)(a * (1.0f - (xa - ia))));
  hSpan(ia + 1, ib, y, c, a);
  float fr = xb - ib;
  if (fr > 0.004f) putPx(ib, y, c, (uint8_t)(a * fr));
}

static void fillRRect(float x, float y, float w, float h, float r, uint16_t c, uint8_t a = 255) {
  if (w <= 0 || h <= 0) return;
  int ys = max((int)floorf(y), oy), ye = min((int)ceilf(y + h), oy + STRIP_H);
  r = min(r, min(w, h) * 0.5f);
  for (int py = ys; py < ye; py++) {
    float yc = py + 0.5f;
    float vc = clampf(min(py + 1.0f, y + h) - max((float)py, y), 0, 1);
    float dy = 0;
    if (yc < y + r) dy = y + r - yc; else if (yc > y + h - r) dy = yc - (y + h - r);
    float inset = dy > 0 ? r - sqrtf(max(0.0f, r * r - dy * dy)) : 0;
    spanAA(x + inset, x + w - inset, py, c, (uint8_t)(a * vc));
  }
}

// 1px sleek anti-aliased rounded rectangle border (for glass cards & pills)
static void strokeRRect(float x, float y, float w, float h, float r, uint16_t c, uint8_t a = 255) {
  if (w <= 2 || h <= 2 || a == 0) return;
  int ys = max((int)floorf(y), oy), ye = min((int)ceilf(y + h), oy + STRIP_H);
  r = min(r, min(w, h) * 0.5f);
  float ri = max(0.0f, r - 1.2f);
  for (int py = ys; py < ye; py++) {
    float yc = py + 0.5f;
    float dy = 0;
    if (yc < y + r) dy = y + r - yc; else if (yc > y + h - r) dy = yc - (y + h - r);
    if (yc < y + 1.2f || yc > y + h - 1.2f) {
      float ins = dy > 0 ? r - sqrtf(max(0.0f, r * r - dy * dy)) : 0;
      spanAA(x + ins, x + w - ins, py, c, a);
    } else if (dy > 0) {
      float outIns = r - sqrtf(max(0.0f, r * r - dy * dy));
      float inIns  = (dy < ri) ? (r - sqrtf(max(0.0f, ri * ri - dy * dy))) : (outIns + 1.3f);
      spanAA(x + outIns, x + inIns, py, c, a);
      spanAA(x + w - inIns, x + w - outIns, py, c, a);
    } else {
      spanAA(x, x + 1.15f, py, c, a);
      spanAA(x + w - 1.15f, x + w, py, c, a);
    }
  }
}

static void fillCircleAA(float cx, float cy, float r, uint16_t c, uint8_t a = 255) {
  int ys = max((int)floorf(cy - r - 1), oy), ye = min((int)ceilf(cy + r + 1), oy + STRIP_H);
  for (int py = ys; py < ye; py++) {
    float dy = fabsf(py + 0.5f - cy);
    float vc = clampf(r + 0.5f - dy, 0, 1);
    if (vc <= 0) continue;
    float hw = max(sqrtf(max(0.0f, r * r - dy * dy)), 0.6f);
    spanAA(cx - hw, cx + hw, py, c, (uint8_t)(a * vc));
  }
}
static void ringAA(float cx, float cy, float r, float th, uint16_t c, uint8_t a = 255) {
  float ro = r + th * 0.5f, ri = max(0.0f, r - th * 0.5f);
  int ys = max((int)floorf(cy - ro - 1), oy), ye = min((int)ceilf(cy + ro + 1), oy + STRIP_H);
  for (int py = ys; py < ye; py++) {
    float dy = fabsf(py + 0.5f - cy);
    float vc = clampf(ro + 0.5f - dy, 0, 1);
    if (vc <= 0) continue;
    float ho = max(sqrtf(max(0.0f, ro * ro - dy * dy)), 0.6f);
    uint8_t aa = (uint8_t)(a * vc);
    if (dy < ri) {
      float hi = sqrtf(ri * ri - dy * dy);
      spanAA(cx - ho, cx - hi, py, c, aa);
      spanAA(cx + hi, cx + ho, py, c, aa);
    } else spanAA(cx - ho, cx + ho, py, c, aa);
  }
}
static void lineAA(float x0, float y0, float x1, float y1, float th, uint16_t c, uint8_t a = 255) {
  float r = th * 0.5f;
  float rlim = r + 0.5f, rlim2 = rlim * rlim;
  int xs = max(0, (int)floorf(min(x0, x1) - r - 1)), xe = min(SCR_W, (int)ceilf(max(x0, x1) + r + 1));
  int ys = max((int)floorf(min(y0, y1) - r - 1), oy), ye = min((int)ceilf(max(y0, y1) + r + 1), oy + STRIP_H);
  float dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy;
  for (int py = ys; py < ye; py++) {
    for (int px = xs; px < xe; px++) {
      float qx = px + 0.5f - x0, qy = py + 0.5f - y0;
      float t = l2 > 0 ? clampf((qx * dx + qy * dy) / l2, 0, 1) : 0;
      float ex = qx - t * dx, ey = qy - t * dy;
      float d2 = ex * ex + ey * ey;
      if (d2 >= rlim2) continue;                    // skip sqrtf for outside pixels
      float cov = clampf(rlim - sqrtf(d2), 0, 1);
      if (cov > 0) putPx(px, py, c, (uint8_t)(a * cov));
    }
  }
}
static void heartAA(float cx, float cy, float s, uint16_t c, uint8_t a = 255) {
  float ext = s * 1.4f;
  int ys = max((int)floorf(cy - ext), oy), ye = min((int)ceilf(cy + ext), oy + STRIP_H);
  int xs = max(0, (int)floorf(cx - ext)), xe = min(SCR_W, (int)ceilf(cx + ext));
  float k = 1.0f / (s * 1.15f);
  for (int py = ys; py < ye; py++) {
    for (int px = xs; px < xe; px++) {
      int hit = 0;
      for (int sy = 0; sy < 2; sy++) for (int sx = 0; sx < 2; sx++) {
        float X = (px + 0.25f + 0.5f * sx - cx) * k;
        float Y = (cy - (py + 0.25f + 0.5f * sy)) * k + 0.1f;
        float q = X * X + Y * Y - 1.0f;
        if (q * q * q - X * X * Y * Y * Y <= 0) hit++;
      }
      if (hit) putPx(px, py, c, (uint8_t)(a * hit / 4));
    }
  }
}
static void sparkleAA(float x, float y, float s, uint16_t c, uint8_t a = 255) {
  if (s < 0.8f) return;
  lineAA(x - s, y, x + s, y, 2.0f, c, a);
  lineAA(x, y - s, x, y + s, 2.0f, c, a);
  lineAA(x - s * 0.45f, y - s * 0.45f, x + s * 0.45f, y + s * 0.45f, 1.4f, c, a);
  lineAA(x - s * 0.45f, y + s * 0.45f, x + s * 0.45f, y - s * 0.45f, 1.4f, c, a);
}
static void smileAA(float cx, float my, float hw, float depth, float th, uint16_t c) {
  const int N = 14;
  float px = cx - hw, py = my;
  for (int i = 1; i <= N; i++) {
    float x = -hw + 2.0f * hw * i / N;
    float y = my + depth * (1.0f - (x * x) / (hw * hw));
    lineAA(px, py, cx + x, y, th, c);
    px = cx + x; py = y;
  }
}
static void zAA(float x, float y, float s, uint16_t c, uint8_t a) {
  float th = max(2.0f, s * 0.2f);
  lineAA(x, y, x + s, y, th, c, a);
  lineAA(x + s, y, x, y + s, th, c, a);
  lineAA(x, y + s, x + s, y + s, th, c, a);
}

static void fillGradient(uint8_t r0, uint8_t g0, uint8_t b0, uint8_t r1, uint8_t g1, uint8_t b1) {
  for (int r = 0; r < STRIP_H; r++) {
    float t = (oy + r) / (float)(SCR_H - 1);
    uint16_t c = rgb565((uint8_t)(r0 + (r1 - r0) * t), (uint8_t)(g0 + (g1 - g0) * t), (uint8_t)(b0 + (b1 - b0) * t));
    uint16_t *p = fb + r * SCR_W;
    for (int x = 0; x < SCR_W; x++) *p++ = c;
  }
}

// ---------------------------------------------------------------------
//  Text helpers
// ---------------------------------------------------------------------
static int textW(const char *s, const GFXfont *f) {
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(f); cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  return w;
}
static void textL(const char *s, int x, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  cv->setFont(f); cv->setTextColor(col); cv->setCursor(x, baseline - oy); cv->print(s);
}
static void textC(const char *s, int cx, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(f); cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  cv->setTextColor(col); cv->setCursor(cx - w / 2 - x1, baseline - oy); cv->print(s);
}
static void textR(const char *s, int xr, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  int16_t x1, y1; uint16_t w, h;
  cv->setFont(f); cv->getTextBounds(s, 0, 0, &x1, &y1, &w, &h);
  cv->setTextColor(col); cv->setCursor(xr - w - x1, baseline - oy); cv->print(s);
}

static void tempText(const char *pre, int val, int cx, int baseline, uint16_t col, const GFXfont *f) {
  if (!rowVis(baseline - 40, baseline + 12)) return;
  char b[20]; snprintf(b, sizeof b, "%s%d", pre, val);
  int16_t x1, y1, cx1, cy1; uint16_t w, h, cw, ch;
  cv->setFont(f);
  cv->getTextBounds(b, 0, 0, &x1, &y1, &w, &h);
  cv->getTextBounds("C", 0, 0, &cx1, &cy1, &cw, &ch);
  int total = w + 3 + 5 + 2 + cw;
  int x = cx - total / 2;
  textL(b, x - x1, baseline, col, f);
  ringAA(x + w + 3 + 2.5f, baseline + cy1 + 3.0f, 2.0f, 1.4f, col);
  textL("C", x + w + 10 - cx1, baseline, col, f);
}

static void bigValue(int cx, int cyc, const char *num, bool temp, uint16_t col) {
  if (!rowVis(cyc - 30, cyc + 30)) return;
  int16_t x1, y1, ux1, uy1; uint16_t w, h, uw, uh;
  cv->setFont(&FreeSansBold24pt7b); cv->getTextBounds(num, 0, 0, &x1, &y1, &w, &h);
  const char *u = temp ? "C" : "%";
  cv->setFont(&FreeSansBold12pt7b); cv->getTextBounds(u, 0, 0, &ux1, &uy1, &uw, &uh);
  int deg = temp ? 9 : 0;
  int total = w + 5 + deg + uw;
  int x = cx - total / 2;
  int base = cyc - y1 - h / 2;
  int top = base + y1;
  textL(num, x - x1, base, col, &FreeSansBold24pt7b);
  int ux = x + w + 5;
  if (temp) { ringAA(ux + 3.5f, top + 5.5f, 3.2f, 2.3f, col); ux += 9; }
  int ubase = temp ? top - uy1 : base;
  textL(u, ux - ux1, ubase, col, &FreeSansBold12pt7b);
}

static uint16_t chColor(int i) {
  switch (i) {
    case 0:  return rgb565(80, 200, 255);
    case 1:  return rgb565(110, 230, 120);
    case 2:  return rgb565(255, 200, 60);
    default: return rgb565(255, 110, 90);
  }
}

// ---------------------------------------------------------------------
//  Logos / widgets
// ---------------------------------------------------------------------
static void drawFanLogo(float cx, float cy, float r, float ang, uint16_t col, uint16_t hub) {
  if (!rowVis((int)(cy - r - 2), (int)(cy + r + 2))) return;
  for (int i = 0; i < 3; i++) {
    float base = ang + i * 2.0944f;
    for (int k = 0; k <= 9; k++) {
      float t = k / 9.0f;
      float a = base + t * 0.95f;
      float rad = r * (0.20f + 0.76f * t);
      float sz = r * (0.09f + 0.23f * sinf(3.14159f * (0.12f + 0.74f * t)));
      fillCircleAA(cx + rad * cosf(a), cy + rad * sinf(a), sz, col);
    }
  }
  fillCircleAA(cx, cy, r * 0.24f, col);
  fillCircleAA(cx, cy, r * 0.10f, hub);
}

static void drawWaves(int x, int y, uint16_t col, bool anim, uint32_t now) {
  if (!rowVis(y - 4, y + 34)) return;
  float ph = anim ? now * 0.008f : 0.0f;
  for (int i = 0; i < 3; i++) {
    float px = 0, py = 0;
    for (int yy = 0; yy <= 28; yy += 4) {
      float xx = x + 5 + i * 9 + 3.0f * sinf(yy * 0.42f + ph + i * 0.8f);
      if (yy) lineAA(px, py, xx, y + yy, 2.6f, col);
      px = xx; py = y + yy;
    }
  }
}

static float fanAng = 0;
static float fanBarV = 0, fanBarVel = 0, tempBarV = 0, tempBarVel = 0;
static float dispSetV = 200, dispSetVel = 0, dispFanV = 50, dispFanVel = 0;
static float uiSlideY = 0, menuSelY = 0, menuSelVel = 0;
static uint32_t setAdjMs = 0, fanAdjMs = 0;

static float uiSmooth(float cur, float tgt, float &vel, float st, float dt) {
  float om = 2.0f / st, x = om * dt;
  float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
  float ch = cur - tgt, tmp = (vel + om * ch) * dt;
  vel = (vel - om * tmp) * ex;
  return tgt + (ch + tmp) * ex;
}

// ---------------------------------------------------------------------
//  NORMAL UI : arc dials + 60 s live graph
// ---------------------------------------------------------------------
#define HIST_N 150
static int16_t histT[HIST_N];
static uint8_t histP[HIST_N];
static int histHead = 0, histCnt = 0;

static void histUpdate(uint32_t now) {
  static uint32_t last = 0;
  if (now - last < 400) return;
  last = now;
  SensorSnap s = getSensor();
  histT[histHead] = s.valid ? (int16_t)lroundf(s.real) : -1;
  histP[histHead] = (uint8_t)clampf(g_outHeater, 0, 100);
  histHead = (histHead + 1) % HIST_N;
  if (histCnt < HIST_N) histCnt++;
}

// Radial scale ticks around a 270 deg gauge (lit as value rises)
static void arcTicks(float cx, float cy, float rIn, int count, int majorEvery,
                     float frac, uint16_t c0, uint16_t c1, uint16_t cDim) {
  if (!rowVis((int)(cy - rIn - 8), (int)(cy + rIn + 8))) return;
  float lit = clampf(frac, 0, 1) * count;
  for (int i = 0; i <= count; i++) {
    bool major = (i % majorEvery) == 0;
    float a = (135.0f + 270.0f * i / count) * DEG_TO_RAD;
    float ca = cosf(a), sa = sinf(a);
    float r0 = rIn, r1 = rIn + (major ? 4.8f : 2.6f);
    float y0 = cy + r0 * sa, y1 = cy + r1 * sa;
    if (!rowVis((int)min(y0, y1) - 2, (int)max(y0, y1) + 2)) continue;
    bool on = (i <= lit + 0.05f);
    uint16_t col = on ? mix565(c0, c1, (uint8_t)(i * 255 / count)) : cDim;
    lineAA(cx + r0 * ca, y0, cx + r1 * ca, y1, major ? 1.7f : 1.1f, col, on ? 220 : 120);
  }
}

// 270 degree anti-aliased gauge with fast atan2, colour gradient and glowing tip
static void arcAA(float cx, float cy, float r, float th, float frac,
                  uint16_t c0, uint16_t c1, uint16_t track) {
  float ro = r + th * 0.5f, ri = r - th * 0.5f;
  float end = 270.0f * clampf(frac, 0, 1);
  int ys = max((int)floorf(cy - ro - 1), oy), ye = min((int)ceilf(cy + ro + 1), oy + STRIP_H);
  for (int py = ys; py < ye; py++) {
    float dy = py + 0.5f - cy;
    float o2 = (ro + 1) * (ro + 1) - dy * dy;
    if (o2 <= 0) continue;
    int hw = (int)sqrtf(o2) + 1;
    float i2 = (ri - 1) * (ri - 1) - dy * dy;
    int hole = i2 > 0 ? (int)sqrtf(i2) - 1 : -1;
    for (int px = (int)cx - hw; px <= (int)cx + hw; px++) {
      float dx = px + 0.5f - cx;
      if (fabsf(dx) < hole) continue;
      float d = sqrtf(dx * dx + dy * dy);
      float cov = clampf(th * 0.5f + 0.5f - fabsf(d - r), 0, 1);
      if (cov <= 0) continue;
      float rel = fastAtan2Deg(dy, dx) - 135.0f;
      if (rel < 0) rel += 360.0f;
      if (rel > 270.0f) continue;
      uint16_t c = rel <= end ? mix565(c0, c1, (uint8_t)(rel * 255.0f / 270.0f)) : track;
      putPx(px, py, c, (uint8_t)(255 * cov));
    }
  }
  float a0 = 135.0f * DEG_TO_RAD, a1 = 405.0f * DEG_TO_RAD;
  fillCircleAA(cx + r * cosf(a0), cy + r * sinf(a0), th * 0.5f, end > 0 ? c0 : track);
  fillCircleAA(cx + r * cosf(a1), cy + r * sinf(a1), th * 0.5f, end >= 270 ? c1 : track);
  if (end > 0) {                                     // glowing tip
    float a = (135.0f + end) * DEG_TO_RAD;
    float tx = cx + r * cosf(a), ty = cy + r * sinf(a);
    uint16_t tc = mix565(c0, c1, (uint8_t)(end * 255.0f / 270.0f));
    fillCircleAA(tx, ty, th * 1.25f, tc, 55);
    fillCircleAA(tx, ty, th * 0.55f, tc);
    fillCircleAA(tx, ty, th * 0.24f, WHITE);
  }
}

static void drawGraph(int x, int y, int w, int h, uint32_t now, bool ready) {
  if (!rowVis(y - 2, y + h + 2)) return;
  fillRRect(x, y, w, h, 10, rgb565(9, 15, 34), 235);
  strokeRRect(x, y, w, h, 10, rgb565(36, 54, 96), 190);

  // Subtle horizontal gridlines
  hSpan(x + 8, x + w - 8, y + h / 3,     rgb565(45, 65, 110), 42);
  hSpan(x + 8, x + w - 8, y + 2 * h / 3, rgb565(45, 65, 110), 42);

  int lo = setpointC, hi = setpointC;
  for (int i = 0; i < histCnt; i++) {
    int v = histT[(histHead - histCnt + i + HIST_N) % HIST_N];
    if (v < 0) continue;
    lo = min(lo, v); hi = max(hi, v);
  }
  lo -= 20; hi += 20;
  const float k = (h - 10) / (float)(hi - lo);
  const int bottom = y + h - 4;

  // Dynamic curve palette based on mode
  uint16_t lineCol = rgb565(90, 230, 255);
  uint16_t fillCol = rgb565(60, 185, 255);
  if (mode == M_FAULT)      { lineCol = rgb565(255, 80, 90);  fillCol = rgb565(255, 50, 60); }
  else if (mode == M_HEAT) {
    if (ready)              { lineCol = rgb565(80, 255, 175); fillCol = rgb565(45, 220, 140); }
    else if (g_outHeater > 35) { lineCol = rgb565(255, 185, 65); fillCol = rgb565(255, 110, 40); }
  }

  float sy = bottom - (setpointC - lo) * k;            // dashed set line
  for (int px = x + 6; px < x + w - 6; px += 9) lineAA(px, sy, px + 4, sy, 1.3f, C_GREY, 140);

  int x0 = x + w - 6 - histCnt * 2;                    // newest at the right
  float lx = 0, ly = 0; bool have = false;
  for (int i = 0; i < histCnt; i++) {
    int j = (histHead - histCnt + i + HIST_N) % HIST_N;
    int px = x0 + i * 2;
    if (px < x + 4) continue;
    int ph = histP[j] * (h - 10) / 100;                // gradient heater power shading
    if (ph > 0) {
      int yTop = bottom - ph;
      int ys = max(yTop, oy), ye = min(bottom, oy + STRIP_H);
      for (int yy = ys; yy < ye; yy++) {
        uint8_t pa = (uint8_t)(12 + 48 * (bottom - yy) / max(1, ph));
        hSpan(px, px + 2, yy, rgb565(255, 125, 30), pa);
      }
    }
    if (histT[j] < 0) { have = false; continue; }
    float py = bottom - (histT[j] - lo) * k;
    int spanH = max(1, bottom - (int)py);
    int ys = max((int)py, oy), ye = min(bottom, oy + STRIP_H);
    for (int yy = ys; yy < ye; yy++) {                 // smooth vertical gradient under curve
      uint8_t ga = (uint8_t)(6 + 76 * (bottom - yy) / spanH);
      hSpan(px, px + 2, yy, fillCol, ga);
    }
    if (have) lineAA(lx, ly, px, py, 2.3f, lineCol);
    lx = px; ly = py; have = true;
  }
  if (have) {                                          // pulsing live tip dot
    float pulse = 0.5f + 0.5f * sinf(now * 0.007f);
    fillCircleAA(lx, ly, 4.2f + 2.6f * pulse, lineCol, (uint8_t)(110 - 65 * pulse));
    fillCircleAA(lx, ly, 2.8f, WHITE);
  }

  char b[36];
  uint32_t sec = mode == M_HEAT ? (millis() - heatStartMs) / 1000 : 0;
  if (mode == M_HEAT) snprintf(b, sizeof b, "Pwr %d%%  %u:%02u", (int)g_outHeater, (unsigned)(sec / 60), (unsigned)(sec % 60));
  else snprintf(b, sizeof b, "Power %d%%", (int)g_outHeater);
  textL(b, x + 8, y + 15, C_GREY, &FreeSans9pt7b);

  snprintf(b, sizeof b, "%d-%d", max(0, lo + 20), hi - 20);
  textR(b, x + w - 8, y + 15, rgb565(105, 122, 160), &FreeSans9pt7b);
}

static void renderMain(const SensorSnap &s, uint32_t now) {
  char b[24];
  int live = s.valid ? (int)lroundf(s.real) : 0;
  float tf = s.valid ? clampf(s.real / (float)SET_MAX_C, 0, 1) : 0;
  bool ready = (mode == M_HEAT) && s.valid && (now < reachedUntil || fabsf(setpointC - s.real) <= 5.0f);

  // ---- Dynamic ambient background synced to mode & temperature ----
  if (mode == M_FAULT) {
    uint8_t p = (uint8_t)(24 + 16 * (0.5f + 0.5f * sinf(now * 0.008f)));
    fillGradient(p, 4, 9, 5, 1, 3);
  } else if (mode == M_COOL) {
    fillGradient(4, 15, 34, 1, 4, 12);
  } else if (ready) {
    fillGradient(4, 21, 22, 1, 5, 9);
  } else if (mode == M_HEAT) {
    uint8_t r0 = (uint8_t)(7 + 26 * tf);
    uint8_t g0 = (uint8_t)(9 + 5 * tf);
    uint8_t b0 = (uint8_t)(24 - 12 * tf);
    fillGradient(r0, g0, b0, 2, 3, 9);
  } else {
    fillGradient(5, 9, 24, 1, 3, 9);
  }

  const float CY = 76 - uiSlideY * 0.7f, R = 64;
  const uint16_t track = rgb565(20, 30, 58);
  bool adjusting = now < adjustUntil;
  bool focusTemp = adjusting && (now - setAdjMs < 1350);
  bool focusFan  = adjusting && (now - fanAdjMs < 1350) && !focusTemp;

  // Soft ambient OLED glow behind both dials
  fillCircleAA(81, CY, 54, rgb565(40, 140, 255), focusFan ? 28 : 16);
  uint16_t tempAura = (mode == M_COOL) ? rgb565(60, 180, 255)
                    : ready            ? rgb565(50, 240, 150)
                                       : rgb565(255, 110, 45);
  fillCircleAA(239, CY, 56, tempAura, focusTemp ? 30 : (mode == M_HEAT ? 24 : 15));

  // ---- Fan dial ----
  if (focusFan) {
    float p = 0.5f + 0.5f * sinf(now * 0.01f);
    ringAA(81, CY, R + 9 + 2.0f * p, 2.0f, rgb565(80, 235, 255), (uint8_t)(110 + 70 * p));
  }
  arcTicks(81, CY, R + 6.0f, 18, 3, fanBarV, rgb565(40, 130, 255), rgb565(90, 245, 255), rgb565(34, 48, 84));
  arcAA(81, CY, R, 9.5f, fanBarV, rgb565(40, 120, 255), rgb565(80, 240, 255), track);
  drawFanLogo(81, CY - 35, 14, fanAng, rgb565(95, 210, 255), WHITE);
  snprintf(b, sizeof b, "%d", (int)lroundf(dispFanV));
  bigValue(81, (int)(CY + 4), b, false, focusFan ? rgb565(120, 240, 255) : WHITE);
  textC("Fan", 81, (int)(CY + 42), C_GREY, &FreeSans9pt7b);

  // ---- Temperature dial ----
  uint16_t merc = mix565(rgb565(70, 170, 255), rgb565(255, 65, 75), (uint8_t)(tf * 255));
  if (focusTemp) {
    float p = 0.5f + 0.5f * sinf(now * 0.01f);
    ringAA(239, CY, R + 9 + 2.0f * p, 2.0f, merc, (uint8_t)(115 + 75 * p));
  }
  if (mode == M_HEAT && now < reachedUntil)
    for (int i = 0; i < 2; i++) {
      float ph = fmodf(now / 800.0f + i * 0.5f, 1.0f);
      ringAA(239, CY, R + 6 + ph * 18, 2.5f, rgb565(80, 255, 160), (uint8_t)(180 * (1.0f - ph)));
    }
  if (mode == M_HEAT && g_outHeater > 5) {
    int n = 2 + (int)g_outHeater / 14;
    for (int i = 0; i < n; i++) {
      float ph = fmodf(now / 1300.0f + i * 0.618f, 1.0f);
      float x = 239 + ((i * 37) % 76 - 38) + 4.0f * sinf(ph * 8 + i);
      fillCircleAA(x, CY + 50 - ph * 90, 2.6f * (1.0f - ph) + 0.6f, rgb565(255, 145, 45), (uint8_t)(160 * (1.0f - ph)));
    }
  }
  arcTicks(239, CY, R + 6.0f, 20, 4, tempBarV, rgb565(255, 200, 60), rgb565(255, 55, 85), rgb565(34, 48, 84));
  arcAA(239, CY, R, 9.5f, tempBarV, rgb565(255, 200, 60), rgb565(255, 50, 80), track);

  if (mode == M_HEAT && tempBarV > 0.03f) {          // comet running along the arc
    float ph = fmodf(now / 1100.0f, 1.0f);
    for (int i = 0; i < 6; i++) {
      float f = ph - i * 0.035f; if (f < 0) continue;
      float a = (135.0f + 270.0f * tempBarV * f) * DEG_TO_RAD;
      fillCircleAA(239 + R * cosf(a), CY + R * sinf(a), 3.6f - i * 0.45f, WHITE, (uint8_t)(210 - i * 33));
    }
  }
  if (mode == M_COOL)                                 // falling frost
    for (int i = 0; i < 9; i++) {
      float ph = fmodf(now / 1800.0f + i * 0.618f, 1.0f);
      sparkleAA(197 + (i * 41) % 84 + 3.0f * sinf(ph * 7 + i), CY - 46 + ph * 90, 3.0f * (1.0f - ph) + 1.0f, rgb565(140, 210, 255), (uint8_t)(175 * (1.0f - ph)));
    }

  // Crisp glowing setpoint marker with dark halo
  float sa = (135.0f + 270.0f * clampf(dispSetV / (float)SET_MAX_C, 0, 1)) * DEG_TO_RAD;
  float mx = 239 + R * cosf(sa), my = CY + R * sinf(sa);
  fillCircleAA(mx, my, 5.2f, 0x0000, 185);
  fillCircleAA(mx, my, 3.3f, WHITE);

  // Channel badge inside Temp dial
  snprintf(b, sizeof b, "CH%d", curCh + 1);
  fillRRect(219, CY - 46, 40, 20, 8, chColor(curCh));
  textC(b, 239, (int)(CY - 31), 0x0000, &FreeSansBold9pt7b);

  // Center pill badge for BOOST / AUTO
  if (ov) {
    uint16_t oc = (ov == OV_BOOST) ? rgb565(255, 110, 45) : rgb565(180, 110, 255);
    fillRRect(126, 6, 68, 20, 9, oc, 215);
    textC(ov == OV_BOOST ? "BOOST" : "AUTO", 160, 20, 0x0000, &FreeSansBold9pt7b);
  }

  snprintf(b, sizeof b, "%d", (adjusting || !s.valid) ? (int)lroundf(dispSetV) : live);
  bigValue(239, (int)(CY + 4), b, true, !s.valid ? rgb565(255, 70, 70) : (focusTemp ? merc : WHITE));
  if (s.valid) {
    if (adjusting) tempText("NOW ", live, 239, (int)(CY + 42), C_GREY, &FreeSans9pt7b);
    else tempText("SET ", setpointC, 239, (int)(CY + 42), C_GREY, &FreeSans9pt7b);
  }

  if (WiFi.softAPgetStationNum()) {                 // phone connected
    uint16_t wc = webRun ? rgb565(255, 160, 40) : rgb565(80, 240, 160);
    fillCircleAA(160, CY + 52, 2.5f, wc);
    smileAA(160, CY + 46, 6, -4, 1.8f, wc); smileAA(160, CY + 42, 11, -6, 1.8f, wc);
  }

  int gy = (int)(137 + uiSlideY);
  drawGraph(6, gy, 308, 59, now, ready);

  // ---- Status pill ----
  const char *txt = ""; uint16_t col = rgb565(40, 230, 70); bool anim = false;
  static char stBuf[32];
  float prog = -1;
  if (mode == M_FAULT) { txt = faultName(g_fault); col = rgb565(255, 70, 70); anim = true; }
  else if (autoWarnSec) {
    snprintf(stBuf, sizeof stBuf, "Auto-off in %ds", autoWarnSec); txt = stBuf;
    col = ((now / 500) & 1) ? rgb565(255, 200, 60) : WHITE;
  }
  else if (mode == M_COOL) {
    txt = "Cooling"; col = rgb565(90, 180, 255); anim = true;
    if (s.valid && coolFrom > COOL_DONE_C + 1) {
      prog = clampf((coolFrom - s.raw) / (coolFrom - COOL_DONE_C), 0, 1);
      snprintf(stBuf, sizeof stBuf, "Cooling %d%%", (int)(prog * 100)); txt = stBuf;
    }
    if (coolOkSince && postSec) {
      int left = (int)((2000 + postSec * 1000 - (int32_t)(now - coolOkSince)) / 1000);
      snprintf(stBuf, sizeof stBuf, "After-run %ds", max(left, 0)); txt = stBuf; prog = 1;
    }
  }
  else if (mode == M_SLEEP) { txt = armed ? "ON - lift to heat" : "OFF - hold touch"; col = rgb565(170, 150, 255); }
  else if (!s.valid) { txt = "Sensor Error"; col = rgb565(255, 70, 70); }
  else if (now < wakeUntil) { txt = "Starting..."; col = WHITE; anim = true; }
  else if (g_airLimit) { txt = "Air limit reached"; col = rgb565(255, 200, 60); anim = true; }
  else if (ov == OV_PROF) {
    if (holdStart) {
      uint32_t el = now - holdStart, tot = PROF_HOLD_MS[profStage];
      prog = clampf(el / (float)tot, 0, 1);
      snprintf(stBuf, sizeof stBuf, "%s %us", PROF_NAME[profStage], (unsigned)((tot - min(el, tot)) / 1000));
    } else snprintf(stBuf, sizeof stBuf, "%s...", PROF_NAME[profStage]);
    txt = stBuf; col = rgb565(255, 160, 40); anim = true;
  }
  else if (ov == OV_BOOST) {
    int32_t left = max((int32_t)0, (int32_t)(ovUntil - now));
    prog = left / (float)BOOST_MS;
    snprintf(stBuf, sizeof stBuf, "Boost %ds", (int)(left / 1000)); txt = stBuf; col = rgb565(255, 100, 60); anim = true;
  }
  else if (s.real > setpointC + 5) { txt = "Cooling down"; col = rgb565(90, 180, 255); anim = true; }
  else if (ready) {
    if (now < reachedUntil && lastReachS) { snprintf(stBuf, sizeof stBuf, "Ready in %us", (unsigned)lastReachS); txt = stBuf; }
    else txt = "Hot Air Ready";
    anim = true;
  }
  else if (peakActive) { txt = "Peak Power"; col = rgb565(255, 130, 30); anim = true; }
  else {
    col = rgb565(255, 160, 40); anim = true;
    prog = clampf((s.real - heatFrom) / max(1.0f, setpointC - heatFrom), 0, 1);
    snprintf(stBuf, sizeof stBuf, "Heating %d%%", (int)(prog * 100)); txt = stBuf;
  }

  int py = (int)(201 + uiSlideY);
  uint8_t glow = anim ? (uint8_t)(75 + 65 * (1.0f + sinf(now * 0.005f))) : 85;
  fillRRect(6, py, 308, 36, 14, col, glow);
  fillRRect(8, py + 2, 304, 32, 12, rgb565(9, 15, 34));
  if (prog > 0.02f) {
    float pw = 304.0f * prog;
    fillRRect(8, py + 2, pw, 32, 12, col, 72);
    if (pw > 14 && pw < 296) lineAA(8 + pw, py + 6, 8 + pw, py + 30, 2.0f, WHITE, 120);
  }
  strokeRRect(8, py + 2, 304, 32, 12, col, 110);
  int tw = textW(txt, &FreeSansBold12pt7b);
  bool icon = tw < 220;
  int total = tw + (icon ? 36 : 0), x0 = 160 - total / 2;
  if (icon) drawWaves(x0, py + 4, col, anim, now);
  textL(txt, x0 + (icon ? 36 : 0), py + 26, col, &FreeSansBold12pt7b);

  // ---- Floating top-center Channel Toast (keeps bottom status visible) ----
  if (now < chToastUntil) {
    float rem = (chToastUntil - now) / 1500.0f;
    float k = rem > 0.85f ? (1.0f - rem) / 0.15f : (rem < 0.2f ? rem / 0.2f : 1.0f);
    float ty = -24.0f + 29.0f * clampf(k, 0, 1);
    uint16_t cc = chColor(curCh);
    fillRRect(78, ty, 164, 24, 11, rgb565(10, 16, 36), 235);
    strokeRRect(78, ty, 164, 24, 11, cc, 230);
    snprintf(b, sizeof b, "CH%d  %dC  %d%%", curCh + 1, setpointC, fanCmdPct);
    textC(b, 160, (int)(ty + 17), cc, &FreeSansBold9pt7b);
  }
}

// ---------------------------------------------------------------------
//  SETTINGS MENU
// ---------------------------------------------------------------------
static int  calSel = 0, calFanRow = 0, calPoint = 0, resetArm = 0;
enum { M_OFS, M_FMIN, M_CAL, M_CFAN, M_CPT, M_CVAL, M_KP, M_KI, M_KD, M_BRAKE, M_MAXN, M_MAXP, M_HMODE,
       M_ZC, M_SOFT, M_COOLT, M_AOFF, M_REED, M_INVT, M_INVF, M_BUZ, M_EYE, M_FX, M_DINV, M_DBGR, M_FLIP,
       M_POST, M_LOCK, M_RESET, CAL_ITEMS };
#define CAL_ROWS 7

static const char *menuLabel[CAL_ITEMS] = {
  "Offset", "Fan min", "Airflow cal", "Cal: fan row", "Cal: sensor", "Cal: real temp",
  "PID Kp", "PID Ki", "PID Kd", "Brake time", "Max heat", "Max boost", "Heater mode",
  "ZC adjust", "Soft start", "Cool done at", "Auto-off", "Reed switch", "Temp knob", "Fan knob",
  "Buzzer", "Eye color", "FX color", "Invert screen", "Red/Blue swap", "Screen flip", "After-run", "Lock presets", "Factory reset"};

static void menuValue(int i, char *v, size_t n) {
  switch (i) {
    case M_OFS:   snprintf(v, n, "%+d C", (int)g_offset); break;
    case M_FMIN:  snprintf(v, n, "%d %%", (int)g_fanMinPct); break;
    case M_CAL:   snprintf(v, n, "%s", g_calOn ? "ON" : "OFF"); break;
    case M_CFAN:  snprintf(v, n, "%d %%", calFanPts[calFanRow]); break;
    case M_CPT:   snprintf(v, n, "%d C", calSensPts[calPoint]); break;
    case M_CVAL:  snprintf(v, n, "%d C", calRealTbl[calFanRow][calPoint]); break;
    case M_KP:    snprintf(v, n, "%.1f", Kp); break;
    case M_KI:    snprintf(v, n, "%.2f", Ki); break;
    case M_KD:    snprintf(v, n, "%.1f", Kd); break;
    case M_BRAKE: snprintf(v, n, "%d s", brakeSec); break;
    case M_MAXN:  snprintf(v, n, "%d %%", (int)NORMAL_MAX_DUTY); break;
    case M_MAXP:  snprintf(v, n, "%d %%", (int)PEAK_MAX_DUTY); break;
    case M_HMODE: snprintf(v, n, "%s", heatMode ? "ON/OFF" : "PHASE"); break;
    case M_ZC:    snprintf(v, n, "%d us", zcOffsetUs); break;
    case M_SOFT:  snprintf(v, n, "%d", softStep); break;
    case M_COOLT: snprintf(v, n, "%d C", (int)COOL_DONE_C); break;
    case M_AOFF:  if (autoOffMin) snprintf(v, n, "%d min", autoOffMin); else snprintf(v, n, "OFF"); break;
    case M_REED:  snprintf(v, n, "%s", reedAuto ? "AUTO" : "TOGGLE"); break;
    case M_INVT:  snprintf(v, n, "%s", encInvT ? "REVERSE" : "NORMAL"); break;
    case M_INVF:  snprintf(v, n, "%s", encInvF ? "REVERSE" : "NORMAL"); break;
    case M_BUZ:   snprintf(v, n, "%s", buzzMute ? "MUTE" : "ON"); break;
    case M_EYE:   snprintf(v, n, "%s", PAL_NAME[eyeColIdx]); break;
    case M_FX:    snprintf(v, n, "%s", PAL_NAME[fxColIdx]); break;
    case M_DINV:  snprintf(v, n, "%s", dispInv ? "ON" : "OFF"); break;
    case M_DBGR:  snprintf(v, n, "%s", dispBgr ? "ON" : "OFF"); break;
    case M_FLIP:  snprintf(v, n, "%d", dispFlip); break;
    case M_POST:  snprintf(v, n, "%d s", postSec); break;
    case M_LOCK:  snprintf(v, n, "%s", chLock ? "ON" : "OFF"); break;
    default:      snprintf(v, n, "turn %d/5", resetArm); break;
  }
}

static void menuAdjust(int i, int d) {
  int dir = d > 0 ? 1 : -1;
  switch (i) {
    case M_OFS:   g_offset = clampi((int)g_offset + d, -100, 100); break;
    case M_FMIN:  g_fanMinPct = clampi((int)g_fanMinPct + d, 10, 100); break;
    case M_CAL:   g_calOn = d > 0; break;
    case M_CFAN:  calFanRow = clampi(calFanRow + dir, 0, 2); break;
    case M_CPT:   calPoint = clampi(calPoint + dir, 0, 8); break;
    case M_CVAL:  calRealTbl[calFanRow][calPoint] = clampi(calRealTbl[calFanRow][calPoint] + d, 0, 900); break;
    case M_KP:    Kp = clampf(Kp + d * 0.1f, 0, 20); pid.reset(); break;
    case M_KI:    Ki = clampf(Ki + d * 0.01f, 0, 2); pid.reset(); break;
    case M_KD:    Kd = clampf(Kd + d * 0.5f, 0, 60); pid.reset(); break;
    case M_BRAKE: brakeSec = clampi(brakeSec + dir, 0, 15); break;
    case M_MAXN:  NORMAL_MAX_DUTY = clampf(NORMAL_MAX_DUTY + d, 30, 100); break;
    case M_MAXP:  PEAK_MAX_DUTY = clampf(PEAK_MAX_DUTY + d, 30, 100); break;
    case M_HMODE: heatMode = d > 0; break;
    case M_ZC:    zcOffsetUs = clampi(zcOffsetUs + d * 25, 0, 1500); break;
    case M_SOFT:  softStep = clampi(softStep + dir, 1, 10); break;
    case M_COOLT: COOL_DONE_C = clampf(COOL_DONE_C + d, 40, 100); break;
    case M_AOFF:  autoOffMin = clampi(autoOffMin + d * 5, 0, 120); break;
    case M_REED:  reedAuto = d > 0; break;
    case M_INVT:  encInvT = d > 0; break;
    case M_INVF:  encInvF = d > 0; break;
    case M_BUZ:   buzzMute = d < 0; break;
    case M_EYE:   eyeColIdx = ((eyeColIdx + dir) % PAL_N + PAL_N) % PAL_N; break;
    case M_FX:    fxColIdx  = ((fxColIdx + dir) % PAL_N + PAL_N) % PAL_N; break;
    case M_DINV:  dispInv = d > 0; applyPanelCfg(); break;
    case M_DBGR:  dispBgr = d > 0; applyPanelCfg(); break;
    case M_FLIP:  dispFlip = clampi(dispFlip + dir, 0, 3); applyPanelCfg(); break;
    case M_POST:  postSec = clampi(postSec + dir * 5, 0, 120); break;
    case M_LOCK:  chLock = d > 0; break;
    case M_RESET:
      resetArm = clampi(resetArm + dir, 0, 5);
      if (resetArm >= 5) { prefs.clear(); delay(200); ESP.restart(); }
      break;
  }
}

static void renderSettings(const SensorSnap &s) {
  fillGradient(6, 10, 24, 2, 3, 9);
  char t[24]; snprintf(t, sizeof t, "SERVICE  %d/%d", calSel + 1, CAL_ITEMS);
  textC(t, 160, 24, rgb565(255, 210, 60), &FreeSansBold12pt7b);
  lineAA(12, 32, 308, 32, 1.4f, rgb565(45, 62, 110));

  int first = clampi(calSel - CAL_ROWS / 2, 0, CAL_ITEMS - CAL_ROWS);
  // Gliding selection pill with category color accent
  uint16_t acc = (calSel == M_RESET) ? rgb565(255, 70, 80)
               : (calSel >= M_EYE && calSel <= M_FLIP) ? rgb565(175, 120, 255)
               : (calSel >= M_KP && calSel <= M_SOFT)  ? rgb565(255, 165, 50)
                                                       : rgb565(80, 210, 255);
  float sy = 38.0f + menuSelY * 22.0f;
  fillRRect(8, sy, 298, 20, 7, rgb565(32, 46, 92), 230);
  strokeRRect(8, sy, 298, 20, 7, acc, 165);
  fillRRect(10, sy + 3, 3.5f, 14, 2, acc);

  for (int r = 0; r < CAL_ROWS; r++) {
    int i = first + r, y = 38 + r * 22;
    if (!rowVis(y - 2, y + 22)) continue;
    bool sel = (i == calSel);
    char val[16]; menuValue(i, val, sizeof val);
    uint16_t vc = sel ? rgb565(255, 220, 90) : rgb565(195, 205, 225);
    textL(menuLabel[i], 20, y + 15, sel ? WHITE : rgb565(165, 175, 200), &FreeSansBold9pt7b);

    bool isBool = (i == M_CAL || i == M_REED || i == M_INVT || i == M_INVF ||
                   i == M_BUZ || i == M_DINV || i == M_DBGR || i == M_LOCK);
    if (i == M_EYE || i == M_FX) {
      fillRRect(262, y + 4, 30, 12, 5, PAL[i == M_EYE ? eyeColIdx : fxColIdx]);
      strokeRRect(262, y + 4, 30, 12, 5, WHITE, 120);
      textR(val, 254, y + 15, vc, &FreeSansBold9pt7b);
    } else if (isBool) {
      bool on = (i == M_CAL) ? g_calOn : (i == M_REED) ? reedAuto : (i == M_INVT) ? encInvT
              : (i == M_INVF) ? encInvF : (i == M_BUZ) ? !buzzMute : (i == M_DINV) ? (dispInv != 0)
              : (i == M_DBGR) ? (dispBgr != 0) : chLock;
      fillRRect(264, y + 3, 30, 14, 7, on ? rgb565(55, 210, 130) : rgb565(45, 52, 78));
      fillCircleAA(on ? 287 : 271, y + 10, 5.2f, WHITE);
    } else {
      textR(val, 294, y + 15, vc, &FreeSansBold9pt7b);
    }
  }

  // Slim scrollbar on the right edge
  fillRRect(311, 38, 3.5f, 152, 2, rgb565(26, 36, 66));
  float thumbH = max(18.0f, 152.0f * CAL_ROWS / CAL_ITEMS);
  float thumbY = 38.0f + (152.0f - thumbH) * calSel / max(1, CAL_ITEMS - 1);
  fillRRect(311, thumbY, 3.5f, thumbH, 2, acc);

  char hint[48]; snprintf(hint, sizeof hint, "FAN: select  TEMP: change  |  %luh", (unsigned long)(runMin / 60));
  textC(hint, 160, 208, rgb565(120, 130, 160), &FreeSans9pt7b);
  char f[48];
  snprintf(f, sizeof f, "Sen %d  Real %d  ZC %s  %d%%", s.valid ? (int)s.sensor : 0, s.valid ? (int)s.real : 0,
           micros() - phLastZcUs < 100000 ? "OK" : "--",
           (int)g_outHeater);
  textC(f, 160, 230, rgb565(120, 200, 255), &FreeSans9pt7b);
}

// ---------------------------------------------------------------------
//  SLEEP SCREEN: black background + robot eyes
// ---------------------------------------------------------------------
enum Mood : uint8_t {
  MOOD_SLEEP, MOOD_SLEEPY, MOOD_DEEP, MOOD_DREAM, MOOD_YAWN,
  MOOD_OPEN, MOOD_CURIOUS, MOOD_SURPRISE, MOOD_HAPPY, MOOD_CUTE,
  MOOD_LOOK, MOOD_THINK, MOOD_RELAX, MOOD_SNIFF,
  MOOD_WINK, MOOD_SHY, MOOD_FOLLOW, MOOD_DIZZY, MOOD_HMPH, MOOD_MUSIC, MOOD_ANGRY, MOOD_SAD, MOOD_LAUGH,
  MOOD_BUBBLE, MOOD_METEOR,
  MOOD_COUNT };

struct EyeP { float w, h, r, lidFlat, lidSlope, lidBot, happy, asym; };
static_assert(sizeof(EyeP) == 8 * sizeof(float), "EyeP must be 8 floats");

// order must match enum Mood
static const EyeP MD[MOOD_COUNT] = {
  /* SLEEP    */ {40,  5, 2.5f, 0,    0,     0, 0,    0},
  /* SLEEPY   */ {40, 30, 11,   0.45f,0,     0, 0,    0},
  /* DEEP     */ {40,  3, 1.5f, 0,    0,     0, 0,    0},
  /* DREAM    */ {40,  6, 3,    0,    0,     0, 0,    0},
  /* YAWN     */ {40,  5, 2.5f, 0,    0,     0, 0,    0},
  /* OPEN     */ {40, 46, 14,   0,    0,     0, 0,    0},
  /* CURIOUS  */ {40, 50, 15,   0,    0,     0, 0,    0.8f},
  /* SURPRISE */ {34, 62, 17,   0,    0,     0, 0,    0},
  /* HAPPY    */ {40, 38, 14,   0,    0,     0, 0.85f,0},
  /* CUTE     */ {40, 42, 15,   0,    0,     0, 0.90f,0},
  /* LOOK     */ {40, 48, 14,   0,    0,     0, 0,    0},
  /* THINK    */ {40, 36, 13,   0.20f,0.20f, 0, 0,   -0.6f},
  /* RELAX    */ {40, 30, 14,   0.10f,0,     0, 0.55f,0},
  /* SNIFF    */ {40, 44, 14,   0,    0,     0, 0,    0},
  /* WINK     */ {40, 42, 15,   0,    0,     0, 0,    0},
  /* SHY      */ {36, 32, 14,   0,    0,     0, 0.55f,0},
  /* FOLLOW   */ {40, 48, 15,   0,    0,     0, 0,    0},
  /* DIZZY    */ {40, 46, 20,   0,    0,     0, 0,    0},
  /* HMPH     */ {40, 26, 9,    0.35f,0.10f, 0, 0,    0},
  /* MUSIC    */ {40, 40, 15,   0,    0,     0, 0.80f,0},
  /* ANGRY    */ {42, 40, 12,   0.25f,0.25f, 0, 0,    0},
  /* SAD      */ {38, 40, 14,   0.25f,-0.24f,0, 0,    0},
  /* LAUGH    */ {44, 30, 14,   0,    0,     0, 0.95f,0},
  /* BUBBLE   */ {40, 48, 16,   0,    0,     0, 0,    0},
  /* METEOR   */ {40, 52, 17,   0,    0,     0, 0,    0}
};

struct Eyes {
  EyeP cur{40, 5, 2.5f, 0, 0, 0, 0, 0};
  float vel[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  float lookX = 0, lookY = 0, tLookX = 0, tLookY = 0, vLX = 0, vLY = 0, blink = 0, bob = 0;
  uint32_t nextBlink = 1500, blinkStart = 0, nextLook = 800;
  bool blinking = false, slowBlink = false;
  Mood mood = MOOD_SLEEP;
  float gLook = 0, gCy = 56, gHm = 1;
  Mood shown = MOOD_SLEEP;
  uint32_t moodMs = 0;
} eyes;

static inline float smoothDamp(float cur, float tgt, float &vel, float st, float dt) {
  float om = 2.0f / st, x = om * dt;
  float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
  float ch = cur - tgt, tmp = (vel + om * ch) * dt;
  vel = (vel - om * tmp) * ex;
  return tgt + (ch + tmp) * ex;
}

static void bouncy(float &x, float tgt, float &v, float st, float dt) {
  float om = 2.0f / st;
  int n = (int)(dt / 0.008f) + 1;
  float h = dt / n;
  while (n--) { v += (om * om * (tgt - x) - 2.0f * 0.68f * om * v) * h; x += v * h; }
}

static void eyesUpdate(float dt, uint32_t now, Mood m) {
  if (m != eyes.mood) {
    eyes.moodMs = now;
    bool closed = (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_DREAM || m == MOOD_YAWN);
    if (!closed && !eyes.blinking) { eyes.blinking = true; eyes.slowBlink = false; eyes.blinkStart = now; }
  }
  eyes.mood = m;
  if (now - eyes.moodMs >= 80) eyes.shown = m;

  float st = 0.09f;
  if (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_DREAM || m == MOOD_YAWN) st = 0.26f;
  else if (m == MOOD_SLEEPY) st = 0.22f;
  else if (m == MOOD_SURPRISE) st = 0.045f;
  else if (m == MOOD_CUTE || m == MOOD_HAPPY) st = 0.11f;
  const float *t = (const float *)&MD[m];
  float *c = (float *)&eyes.cur;
  for (int i = 0; i < 8; i++) {
    if (i < 2) bouncy(c[i], t[i], eyes.vel[i], st, dt);
    else c[i] = smoothDamp(c[i], t[i], eyes.vel[i], st, dt);
  }

  bool still = (m == MOOD_SLEEP || m == MOOD_DEEP || m == MOOD_YAWN);
  float klTau = 0.14f;
  if (still) { eyes.tLookX = 0; eyes.tLookY = 0; }
  else if (m == MOOD_DREAM) {
    klTau = 0.06f;
    if (now >= eyes.nextLook) {
      eyes.tLookX = random(-70, 71) / 100.0f; eyes.tLookY = random(-40, 41) / 100.0f;
      eyes.nextLook = now + 220 + random(0, 900);
    }
  }
  else if (m == MOOD_SLEEPY) { klTau = 0.2f; eyes.tLookX = 0; eyes.tLookY = 0.6f; }
  else if (m == MOOD_LOOK)   { eyes.tLookX = ((now / 2600) & 1) ? 1.0f : -1.0f; eyes.tLookY = 0; }
  else if (m == MOOD_THINK)  { eyes.tLookX = ((now / 4200) & 1) ? -0.8f : 0.8f; eyes.tLookY = -0.8f; }
  else if (m == MOOD_SHY)    { eyes.tLookX = ((now / 2200) & 1) ? 0.7f : 0.45f; eyes.tLookY = 0.8f; }
  else if (m == MOOD_HMPH)   { eyes.tLookX = -1.0f; eyes.tLookY = -0.3f; }
  else if (m == MOOD_BUBBLE) { float bt = (float)(now - eyes.moodMs); eyes.tLookX = 0.9f; eyes.tLookY = clampf(1.0f - bt / 2500.0f, -1.0f, 1.0f); }
  else if (m == MOOD_METEOR) { float k = clampf(((float)(now - eyes.moodMs) - 900.0f) / 1600.0f, 0, 1); eyes.tLookX = k * 2.0f - 1.0f; eyes.tLookY = -0.8f; }
  else if (m == MOOD_FOLLOW) { eyes.tLookX = sinf(now * 0.0007f); eyes.tLookY = 0.5f * sinf(now * 0.0017f) - 0.4f; }
  else if (m == MOOD_DIZZY) { eyes.tLookX = 0.3f * sinf(now * 0.002f); eyes.tLookY = 0; }
  else if (m == MOOD_MUSIC)  { eyes.tLookX = 0.7f * sinf(now * 0.006f); eyes.tLookY = 0; }
  else if (m == MOOD_SAD)    { eyes.tLookX = 0; eyes.tLookY = 0.7f; }
  else if (m == MOOD_ANGRY)  { eyes.tLookX = 0.08f * sinf(now * 0.05f); eyes.tLookY = 0; }
  else if (m == MOOD_SNIFF)  { eyes.tLookX = 0.25f * sinf(now * 0.012f); eyes.tLookY = 0.3f; }
  else if (now >= eyes.nextLook) {
    eyes.tLookX = random(-100, 101) / 100.0f; eyes.tLookY = random(-70, 71) / 100.0f;
    if (random(0, 4) == 0) { eyes.tLookX = 0; eyes.tLookY = 0; }   // rest in the middle
    eyes.nextLook = now + 2800 + random(0, 3000);
  }
  eyes.lookX = smoothDamp(eyes.lookX, eyes.tLookX, eyes.vLX, klTau, dt);
  eyes.lookY = smoothDamp(eyes.lookY, eyes.tLookY, eyes.vLY, klTau, dt);

  bool noBlink = still || (m == MOOD_DREAM);
  if (noBlink) { eyes.blink = 0; eyes.blinking = false; }
  else {
    bool slow = (m == MOOD_SLEEPY);
    if (!eyes.blinking && now >= eyes.nextBlink) {
      eyes.blinking = true; eyes.blinkStart = now; eyes.slowBlink = slow;
      eyes.nextBlink = now + (slow ? 1400 + random(0, 1800) : (random(0, 4) == 0 ? 420 : 2200 + random(0, 3500)));
    }
    if (eyes.blinking) {
      float cd = eyes.slowBlink ? 170.0f : 80.0f, od = eyes.slowBlink ? 280.0f : 150.0f;
      float tt = (float)(now - eyes.blinkStart);
      if (tt < cd) { float x = tt / cd; eyes.blink = x * x; }
      else if (tt < cd + od) { float x = 1.0f - (tt - cd) / od; eyes.blink = x * x * (3.0f - 2.0f * x); }
      else { eyes.blink = 0; eyes.blinking = false; }
    } else eyes.blink = 0;
  }

  float sp = 0.004f, amp = 1.0f;
  switch (m) {
    case MOOD_SLEEP:  sp = 0.0016f; amp = 1.6f; break;
    case MOOD_DEEP:   sp = 0.0012f; amp = 2.0f; break;
    case MOOD_SLEEPY: sp = 0.0022f; amp = 2.4f; break;
    case MOOD_DREAM:  sp = 0.0018f; amp = 1.4f; break;
    case MOOD_YAWN:   sp = 0.0015f; amp = 1.5f; break;
    case MOOD_CUTE:   sp = 0.008f;  amp = 1.6f; break;
    case MOOD_HAPPY:  sp = 0.006f;  amp = 1.3f; break;
    case MOOD_LAUGH:  sp = 0.005f;  amp = 3.0f; break;
    case MOOD_MUSIC:  sp = 0.002f;  amp = 3.5f; break;
    default: break;
  }
  eyes.bob = sinf(now * sp * 6.2832f) * amp;

  float micro = still ? 0.0f : 0.45f * sinf(now * 0.0013f) + 0.25f * sinf(now * 0.0029f + 1.0f);
  eyes.gLook = eyes.lookX * 8.0f + micro;
  float hm = 1.0f + eyes.cur.asym * 0.25f;
  float half = eyes.cur.h * max(hm, 2.0f - hm) * 0.5f;
  float cy = 56.0f + eyes.lookY * 6.0f + eyes.bob;
  eyes.gCy = clampf(cy, 4.0f + half, 86.0f - half);
  eyes.gHm = hm;
}

static void drawEyeP(float cx, float cy, float u, float hm) {
  const EyeP &p = eyes.cur;
  const uint32_t t = millis() - eyes.moodMs;
  const float open = 1.0f - eyes.blink * 0.9f;

  // Mood-adaptive subtle eye color tint
  uint16_t curEyeC = eyeC;
  if (eyes.shown == MOOD_ANGRY)     curEyeC = mix565(eyeC, rgb565(255, 70, 50), 170);
  else if (eyes.shown == MOOD_SAD)  curEyeC = mix565(eyeC, rgb565(90, 185, 255), 140);
  else if (eyes.shown == MOOD_CUTE) curEyeC = mix565(eyeC, rgb565(255, 160, 210), 100);

  if (eyes.shown == MOOD_DIZZY) {
    float px = cx, py = cy, spin = t * 0.009f * u;
    for (int i = 1; i <= 40; i++) {
      float r = i * 0.95f * open, a = i * 0.42f - spin;
      float x = cx + r * cosf(a), y = cy + r * sinf(a);
      lineAA(px, py, x, y, 4.0f, curEyeC);
      px = x; py = y;
    }
    return;
  }
  float winkK = 1.0f;
  if (eyes.shown == MOOD_WINK && u < 0 && t > 250 && t < 900) winkK = 0.08f;
  float w = p.w * LS * (1.0f + eyes.blink * 0.08f);
  float effH = max(5.0f, p.h * LS * hm * winkK * (1.0f - eyes.blink * 0.93f));
  float r = min(p.r * LS, min(effH * 0.5f, w * 0.5f));
  float top = cy - effH * 0.5f, bottom = top + effH, left = cx - w * 0.5f;
  if (!rowVis((int)top - 22, (int)bottom + 22)) return;

  float B = effH * p.lidSlope * u / (w * 0.5f);
  float A = top + effH * p.lidFlat - B * cx;
  float R = w * 0.62f;
  float ccy = bottom + R - p.happy * effH * 0.62f;
  bool lid = p.lidFlat > 0.001f || fabsf(p.lidSlope) > 0.001f;

  int ys = max((int)floorf(top), oy), ye = min((int)ceilf(bottom), oy + STRIP_H);
  for (int y = ys; y < ye; y++) {
    float vc = clampf(min(y + 1.0f, bottom) - max((float)y, top), 0, 1);
    float yc = clampf(y + 0.5f, top + 0.5f, bottom - 0.5f);
    float dT = yc - top, dB = bottom - yc, inset = 0;
    if (dT < r)      { float q = r - dT; inset = r - sqrtf(max(0.0f, r * r - q * q)); }
    else if (dB < r) { float q = r - dB; inset = r - sqrtf(max(0.0f, r * r - q * q)); }
    float x0 = left + inset, x1 = left + w - inset;

    if (lid) {
      if (fabsf(B) < 1e-4f) { vc *= clampf(y + 1.0f - A, 0, 1); if (vc <= 0) continue; }
      else {
        float xb = (yc - A) / B;
        if (B > 0) x1 = min(x1, xb); else x0 = max(x0, xb);
      }
    }
    if (p.lidBot > 0.001f && yc > bottom - effH * p.lidBot) continue;

    uint8_t a = (uint8_t)(255.0f * vc);
    uint16_t rc = mix565(curEyeC, 0, (uint8_t)(85 * clampf((yc - top) / effH, 0, 1)));   // smooth shading
    if (p.happy > 0.01f) {
      float dy = yc - ccy;
      if (fabsf(dy) < R) {
        float hw = sqrtf(R * R - dy * dy);
        spanAA(x0, min(x1, cx - hw), y, rc, a);
        spanAA(max(x0, cx + hw), x1, y, rc, a);
        continue;
      }
    }
    spanAA(x0, x1, y, rc, a);
  }
}

// ---- mouths / decorations ----
static void drawMouth(Mood m, uint32_t now) {
  const float cx = 80 * LS, my = 96 * LS;
  switch (m) {
    case MOOD_HAPPY:    smileAA(cx, my - 4, 18, 10, 3.2f, fxC); break;
    case MOOD_WINK: case MOOD_FOLLOW: smileAA(cx, my - 4, 17, 9, 3.2f, fxC); break;
    case MOOD_SHY:      for (int i = -12; i < 12; i += 4)
        lineAA(cx + i, my + 2.0f * sinf(i * 0.55f), cx + i + 4, my + 2.0f * sinf((i + 4) * 0.55f), 2.6f, fxC);
      break;
    case MOOD_HMPH:     lineAA(cx + 2, my + 3, cx + 18, my - 1, 3.0f, fxC); break;
    case MOOD_SAD:      smileAA(cx, my + 6, 14, -8, 3.0f, fxC); break;
    case MOOD_ANGRY:    lineAA(cx - 13, my + 2, cx + 13, my + 2, 3.2f, fxC); break;
    case MOOD_MUSIC:    ringAA(cx, my + 2, 5.0f + 2.0f * fabsf(sinf(now * 0.008f)), 3.0f, fxC); break;
    case MOOD_DIZZY:
      for (int i = -18; i < 18; i += 4)
        lineAA(cx + i, my + 4.0f * sinf(i * 0.35f + now * 0.012f), cx + i + 4, my + 4.0f * sinf((i + 4) * 0.35f + now * 0.012f), 3.0f, fxC);
      break;
    case MOOD_LAUGH: {
      float o = 11.0f + 3.0f * fabsf(sinf(now * 0.016f));
      fillCircleAA(cx, my - 2, o, fxC);
      fillRRect(cx - 20, my - 20, 40, 18, 0, 0x0000);
      break;
    }
    case MOOD_RELAX:    smileAA(cx, my - 4, 16, 5, 3.0f, fxC); break;
    case MOOD_CUTE: {
      lineAA(cx - 13, my - 2, cx - 6.5f, my + 4, 2.8f, fxC); lineAA(cx - 6.5f, my + 4, cx, my - 2, 2.8f, fxC);
      lineAA(cx, my - 2, cx + 6.5f, my + 4, 2.8f, fxC);     lineAA(cx + 6.5f, my + 4, cx + 13, my - 2, 2.8f, fxC);
      break;
    }
    case MOOD_YAWN: {
      float ph = 0.5f + 0.5f * sinf(now * 0.004f);
      float rr = 4.0f + 12.0f * ph;
      fillCircleAA(cx, my + 4, rr, fxC);
      if (rr > 6.5f) fillCircleAA(cx, my + 4, rr - 3.5f, 0x0000);
      break;
    }
    case MOOD_SNIFF: {
      float tw = 3.0f * sinf(now * 0.03f);
      fillRRect(cx - 8 + tw, my - 6, 16, 12, 6, fxC);
      break;
    }
    default: break;
  }
}

static void zzzFx(uint32_t now, int n, float period) {
  for (int k = 0; k < n; k++) {
    float ph = fmodf(now / 1000.0f + k * (period / 3.0f), period) / period;
    float x = 224 + k * 20 + 6.0f * sinf(ph * 9);
    float y = 180 - ph * 140;
    float sz = 9.0f + 11.0f * ph;
    float fade = clampf(min(ph * 8.0f, (1.0f - ph) * 2.5f), 0, 1);
    zAA(x, y, sz, fxC, (uint8_t)(255 * fade));
  }
}

static void noteFx(float x, float y, uint16_t c, uint8_t a) {
  fillCircleAA(x, y, 6, c, a);
  lineAA(x + 5, y, x + 5, y - 22, 2.6f, c, a);
  lineAA(x + 5, y - 22, x + 14, y - 15, 3.4f, c, a);
}

static void drawDecor(Mood m, uint32_t now) {
  switch (m) {
    case MOOD_MUSIC:
      for (int i = 0; i < 4; i++) {
        float ph = fmodf(now / 2000.0f + i * 0.25f, 1.0f);
        float fade = clampf(min(ph * 6.0f, (1.0f - ph) * 3.0f), 0, 1);
        noteFx((i & 1 ? 280 : 30) + 9.0f * sinf(ph * 8), 200 - ph * 160, i & 2 ? rgb565(120, 220, 255) : rgb565(255, 160, 210), (uint8_t)(255 * fade));
      }
      break;
    case MOOD_DIZZY:
      for (int i = 0; i < 3; i++) {
        float a = now * 0.006f + i * 2.0944f;
        sparkleAA(160 + 70 * cosf(a), 32 + 12 * sinf(a), 7, rgb565(255, 230, 90));
      }
      break;
    case MOOD_ANGRY: {
      uint16_t red = rgb565(255, 60, 60);
      float k = 9.0f + 3.0f * fabsf(sinf(now * 0.012f));
      lineAA(280 - k, 36 - k / 3, 280 - k / 3, 36 - k / 3, 3.5f, red); lineAA(280 - k / 3, 36 - k / 3, 280 - k / 3, 36 - k, 3.5f, red);
      lineAA(280 + k, 36 + k / 3, 280 + k / 3, 36 + k / 3, 3.5f, red); lineAA(280 + k / 3, 36 + k / 3, 280 + k / 3, 36 + k, 3.5f, red);
      break;
    }
    case MOOD_SAD: {
      float ph = fmodf(now / 1100.0f, 1.0f);
      uint16_t blue = rgb565(90, 180, 255);
      fillCircleAA(74, 140 + 55 * ph * ph, 6, blue, (uint8_t)(255 * (1.0f - ph)));
      break;
    }
    case MOOD_LAUGH:
      textC("ha", 36, 60 + (int)(5 * sinf(now * 0.014f)), fxC, &FreeSansBold12pt7b);
      textC("ha", 284, 60 - (int)(5 * sinf(now * 0.014f)), fxC, &FreeSansBold12pt7b);
      break;
    case MOOD_SLEEP:  zzzFx(now, 3, 2.25f); break;
    case MOOD_DEEP:   zzzFx(now, 3, 3.2f);  break;
    case MOOD_SLEEPY: zzzFx(now, 1, 3.0f);  break;
    case MOOD_DREAM: {
      uint16_t c = rgb565(210, 215, 255);
      fillCircleAA(224, 168, 2.5f, c); fillCircleAA(236, 148, 4.5f, c); fillCircleAA(250, 124, 6.5f, c);
      ringAA(272, 72, 28, 2.6f, c);
      int kind = (now / 1600) % 3;
      float ph = (now % 1600) / 1600.0f;
      float fade = clampf(min(ph * 6.0f, (1.0f - ph) * 6.0f), 0, 1);
      if (kind == 0) noteFx(272, 70, rgb565(255, 160, 210), (uint8_t)(255 * fade));
      else if (kind == 1) sparkleAA(272, 72, 12, rgb565(255, 230, 90), (uint8_t)(255 * fade));
      else if (fade > 0.5f) drawFanLogo(272, 72, 15, now * 0.012f, rgb565(120, 200, 255), 0x0000);
      break;
    }
    case MOOD_HAPPY: {
      static const int16_t sx[4] = {32, 288, 60, 260}, sy[4] = {40, 44, 92, 88};
      for (int i = 0; i < 4; i++) {
        float tw = 0.5f + 0.5f * sinf(now * 0.011f + i * 1.7f);
        sparkleAA(sx[i], sy[i], 3.0f + 7.0f * tw, rgb565(255, 230, 90), (uint8_t)(120 + 135 * tw));
      }
      break;
    }
    case MOOD_SURPRISE:
      fillRRect(268, 16, 10, 22, 5, fxC); fillCircleAA(273, 50, 5.2f, fxC);
      lineAA(32, 20, 48, 32, 2.8f, fxC); lineAA(20, 44, 40, 48, 2.8f, fxC); lineAA(24, 70, 42, 64, 2.8f, fxC);
      break;
    case MOOD_THINK:
      for (int i = 0; i < 3; i++) fillCircleAA(224 + i * 18, 24, ((now / 250) % 3 == (uint32_t)i) ? 6.0f : 4.0f, fxC);
      break;
    case MOOD_CURIOUS: {
      int base = 44 + (int)(2.0f * sinf(now * 0.02f));
      textC("?", 272, base, fxC, &FreeSansBold24pt7b);
      break;
    }
    case MOOD_RELAX:
      if ((now / 700) & 1) sparkleAA(268, 28, 7, fxC);
      break;
    case MOOD_SHY:
      for (int side = 0; side < 2; side++) {
        float x = side ? 246 : 44;
        fillRRect(x, 164, 30, 14, 7, rgb565(255, 90, 140), 210);
        for (int i = 0; i < 3; i++) lineAA(x + 6 + i * 8, 175, x + 10 + i * 8, 167, 2.0f, WHITE, 150);
      }
      break;
    case MOOD_BUBBLE: {
      uint32_t t = now - eyes.moodMs;
      uint16_t c = rgb565(150, 220, 255);
      if (t < 4800) {
        float x = 285 + 12 * sinf(t * 0.003f), y = 195 - t * 0.033f, r = 8 + t * 0.0016f;
        ringAA(x, y, r, 2.0f, c);
        fillCircleAA(x - r * 0.35f, y - r * 0.35f, 2.2f, WHITE);
      } else if (t < 5400) {                                  // pop!
        float d = (t - 4800) / 600.0f;
        for (int i = 0; i < 6; i++) {
          float a = i * 1.047f, r = 10 + 22 * d;
          fillCircleAA(285 + r * cosf(a), 37 + r * sinf(a), 2.6f, c, (uint8_t)(255 * (1.0f - d)));
        }
      }
      break;
    }
    case MOOD_METEOR: {
      uint32_t t = now - eyes.moodMs;
      if (t > 900 && t < 2500) {
        float k = (t - 900) / 1600.0f, x = 20 + 280 * k, y = 14 + 40 * k;
        lineAA(x - 34, y - 5, x, y, 2.0f, rgb565(180, 210, 255), 150);
        sparkleAA(x, y, 7, rgb565(255, 245, 180));
      }
      break;
    }
    case MOOD_FOLLOW: {
      float x = 160 + 115 * sinf(now * 0.0007f), y = 34 + 18 * sinf(now * 0.0017f);
      float glow = 0.5f + 0.5f * sinf(now * 0.006f);
      fillCircleAA(x, y, 8 + 4 * glow, rgb565(200, 255, 120), 50);
      fillCircleAA(x, y, 3.2f, rgb565(235, 255, 170));
      break;
    }
    case MOOD_CUTE: {
      uint16_t pink = rgb565(255, 90, 140);
      fillRRect(44, 164, 30, 14, 7, pink, 220);
      fillRRect(246, 164, 30, 14, 7, pink, 220);
      static const int16_t hx[3] = {272, 48, 256};
      for (int i = 0; i < 3; i++) {
        float ph = fmodf(now / 1000.0f + i * 0.6f, 1.8f) / 1.8f;
        float fade = clampf(min(ph * 6.0f, (1.0f - ph) * 3.0f), 0, 1);
        sparkleAA(hx[i], 220 - ph * 160, 5.0f + (i == 0 ? 2.0f : 0.0f), rgb565(255, 235, 245), (uint8_t)(255 * fade));
      }
      break;
    }
    default: break;
  }
}

// ---- scene director ----
struct Phase { uint8_t m; uint16_t ms; };
struct Scene { const Phase *p; uint8_t n; };
#define SCN(a) {a, (uint8_t)(sizeof(a) / sizeof(a[0]))}

static const Phase SL0[]  = {{MOOD_SLEEPY,1400},{MOOD_SLEEP,1000},{MOOD_DEEP,6500}};
static const Phase SL1[]  = {{MOOD_SLEEP,2500},{MOOD_SLEEPY,600},{MOOD_SLEEP,2200}};
static const Phase SL2[]  = {{MOOD_SLEEP,900},{MOOD_DREAM,7000},{MOOD_SLEEP,1200}};
static const Phase SL3[]  = {{MOOD_SLEEPY,500},{MOOD_CURIOUS,1700},{MOOD_SLEEPY,800},{MOOD_SLEEP,1200}};
static const Phase SL4[]  = {{MOOD_SLEEPY,600},{MOOD_OPEN,800},{MOOD_LOOK,1800},{MOOD_SLEEPY,1000},{MOOD_SLEEP,1500}};
static const Phase SL5[]  = {{MOOD_SLEEPY,700},{MOOD_SNIFF,2400},{MOOD_SLEEPY,800},{MOOD_SLEEP,1500}};
static const Phase SL6[]  = {{MOOD_SLEEP,1500},{MOOD_CUTE,1400},{MOOD_SLEEPY,800},{MOOD_SLEEP,2000}};
static const Phase SL7[]  = {{MOOD_SLEEPY,900},{MOOD_YAWN,2200},{MOOD_SLEEP,1200},{MOOD_DEEP,3500}};
static const Phase SL8[]  = {{MOOD_DEEP,9000}};
static const Phase SL9[]  = {{MOOD_DEEP,2500},{MOOD_SURPRISE,700},{MOOD_SLEEPY,900},{MOOD_SLEEP,1500}};
static const Phase SL10[] = {{MOOD_SLEEP,1200},{MOOD_HAPPY,1500},{MOOD_RELAX,1000},{MOOD_SLEEPY,700},{MOOD_SLEEP,1500}};
static const Phase SL11[] = {{MOOD_SLEEPY,600},{MOOD_THINK,2200},{MOOD_SLEEPY,800},{MOOD_SLEEP,1500}};
static const Phase SL12[] = {{MOOD_OPEN,900},{MOOD_WINK,1600},{MOOD_HAPPY,900},{MOOD_SLEEPY,700}};
static const Phase SL13[] = {{MOOD_OPEN,900},{MOOD_FOLLOW,7000},{MOOD_HAPPY,1200},{MOOD_SLEEPY,900}};
static const Phase SL14[] = {{MOOD_OPEN,4500},{MOOD_RELAX,1800},{MOOD_SLEEPY,900}};
static const Phase SL15[] = {{MOOD_SURPRISE,600},{MOOD_DIZZY,3000},{MOOD_SLEEPY,900}};
static const Phase SL16[] = {{MOOD_CURIOUS,2000},{MOOD_FOLLOW,5000},{MOOD_CUTE,1400},{MOOD_SLEEPY,900}};
static const Phase SL17[] = {{MOOD_RELAX,700},{MOOD_MUSIC,5000},{MOOD_SLEEPY,800}};
static const Phase SL18[] = {{MOOD_SURPRISE,500},{MOOD_ANGRY,1800},{MOOD_OPEN,500},{MOOD_CUTE,1200},{MOOD_SLEEPY,700}};
static const Phase SL19[] = {{MOOD_OPEN,600},{MOOD_SAD,2500},{MOOD_CURIOUS,800},{MOOD_HAPPY,1200},{MOOD_SLEEPY,700}};
static const Phase SL20[] = {{MOOD_OPEN,500},{MOOD_LAUGH,2600},{MOOD_RELAX,900},{MOOD_SLEEPY,700}};
static const Phase SL21[] = {{MOOD_OPEN,500},{MOOD_BUBBLE,3200},{MOOD_SURPRISE,500},{MOOD_HAPPY,900}};
static const Phase SL22[] = {{MOOD_OPEN,500},{MOOD_METEOR,1700},{MOOD_HAPPY,900},{MOOD_SLEEPY,600}};
static const Scene SLEEP_SC[] = {SCN(SL21),SCN(SL22),SCN(SL12),SCN(SL13),SCN(SL14),SCN(SL15),SCN(SL16),SCN(SL17),SCN(SL18),SCN(SL19),SCN(SL20),SCN(SL0),SCN(SL1),SCN(SL2),SCN(SL3),SCN(SL4),SCN(SL5),SCN(SL6),SCN(SL7),SCN(SL8),SCN(SL9),SCN(SL10),SCN(SL11)};
static const uint8_t SLEEP_N = sizeof(SLEEP_SC) / sizeof(SLEEP_SC[0]);

struct Director { int8_t scene, last, forced; uint8_t ph; uint32_t phEnd, gapEnd; bool active, inGap; };
static Director dirSleep = {-1, -1, 0, 0, 0, 0, false, false};
static void dirReset(Director &d, int8_t forced) {
  d.scene = -1; d.forced = forced; d.ph = 0; d.phEnd = 0; d.gapEnd = 0; d.active = false; d.inGap = false;
}
static Mood runDirector(Director &d, const Scene *sc, uint8_t n, uint32_t now, Mood rest,
                        uint16_t gMin, uint16_t gMax) {
  if (!d.active) {
    if (d.inGap && (int32_t)(d.gapEnd - now) > 0) return rest;
    d.inGap = false;
    int8_t pick;
    if (d.forced >= 0) { pick = d.forced; d.forced = -1; }
    else { static uint32_t used = 0;
      if (used == (1UL << n) - 1) used = 0;
      do { pick = (int8_t)random(0, n); } while ((used & (1UL << pick)) || (pick == d.last && n > 1 && used == 0));
      used |= 1UL << pick; }
    d.scene = pick; d.last = pick; d.ph = 0; d.active = true;
    d.phEnd = now + (uint32_t)sc[pick].p[0].ms * random(160, 231) / 100;
  }
  if (now >= d.phEnd) {
    d.ph++;
    if (d.ph >= sc[d.scene].n) { d.active = false; d.inGap = true; d.gapEnd = now + random(gMin, gMax); return rest; }
    d.phEnd = now + (uint32_t)sc[d.scene].p[d.ph].ms * random(160, 231) / 100;
  }
  return (Mood)sc[d.scene].p[d.ph].m;
}

static void sleepPrepare(uint32_t now, float dt, uint32_t shownMs) {
  static Mode prevMode = M_COOL;
  if (mode != prevMode) { prevMode = mode; dirReset(dirSleep, -1); }

  Mood mood;
  if (shownMs < 1200)       mood = MOOD_SLEEPY;     // eyes open slowly
  else if (shownMs < 2000)  mood = MOOD_SURPRISE;
  else if (shownMs < 4000)  mood = MOOD_HAPPY;
  else if (shownMs < 5500)  mood = MOOD_WINK;
  else if (mode == M_COOL) {                        // awake while the gun is hot
    static const Mood COOL[6] = {MOOD_RELAX, MOOD_LOOK, MOOD_OPEN, MOOD_THINK, MOOD_FOLLOW, MOOD_CURIOUS};
    mood = COOL[(shownMs / 8000) % 6];
  }
  else mood = runDirector(dirSleep, SLEEP_SC, SLEEP_N, now, MOOD_SLEEP, 1800, 4000);
  if (shownMs < 5500) dirReset(dirSleep, -1);
  const bool asking = (int32_t)(askOnUntil - now) > 0;
  // touch: happy -> shy -> angry -> sulk
  if (angryUntil && (int32_t)(angryUntil - now) > 0)        mood = MOOD_ANGRY;
  else if (angryUntil && now - angryUntil < 3500)           mood = MOOD_HMPH;
  else if ((int32_t)(petUntil - now) > 0)                   mood = petStrokes >= 3 ? MOOD_SHY : MOOD_HAPPY;
  if (asking) mood = (askOnUntil - now) > 4300 ? MOOD_SURPRISE : (((now / 1500) & 1) ? MOOD_CUTE : MOOD_SAD);

  eyeC = PAL[eyeColIdx]; fxC = PAL[fxColIdx];
  eyesUpdate(dt, now, mood);
}

static void renderSleep(uint32_t now) {
  memset(fb, 0, SCR_W * STRIP_H * sizeof(uint16_t));
  float cy = eyes.gCy * LS, hm = eyes.gHm;
  drawEyeP((80 - 30) * LS + eyes.gLook * LS, cy, +1.0f, hm);
  drawEyeP((80 + 30) * LS + eyes.gLook * LS, cy, -1.0f, 2.0f - hm);
  // Synced with eyes.shown so mouth & decor switch cleanly inside the blink!
  drawMouth(eyes.shown, now);
  drawDecor(eyes.shown, now);

  // Sleek standby info pill with thermal status dot
  SensorSnap s = getSensor();
  int rawT = s.valid ? (int)lroundf(s.raw) : 0;
  uint16_t dotCol = !s.valid ? rgb565(255, 70, 70)
                  : rawT > 55 ? rgb565(255, 130, 45)
                              : rgb565(75, 210, 255);
  fillRRect(54, 216, 212, 22, 11, rgb565(12, 16, 30), 220);
  strokeRRect(54, 216, 212, 22, 11, rgb565(34, 46, 78), 160);
  fillCircleAA(67, 227, 3.6f, dotCol);
  char b[40];
  if ((int32_t)(askOnUntil - now) > 0) {
    float ph = (now % 1000) / 1000.0f;                     // ripple like a finger press
    ringAA(46, 34, 8 + 16 * ph, 2.0f, rgb565(90, 200, 255), (uint8_t)(230 * (1.0f - ph)));
    fillCircleAA(46, 34, 7, rgb565(90, 200, 255));
    textC("Turn me ON!", 176, 42, WHITE, &FreeSans9pt7b);
    snprintf(b, sizeof b, "Hold touch 1 sec");
  }
  else if (mode == M_COOL) snprintf(b, sizeof b, "Cooling...  %dC", rawT);
  else snprintf(b, sizeof b, "CH%d  %dC  |  now %dC", curCh + 1, setpointC, rawT);
  textC(b, 166, 232, rgb565(130, 145, 185), &FreeSans9pt7b);
}

// ---------------------------------------------------------------------
//  Frame: render 8 strips, DMA each one while the next is being drawn
// ---------------------------------------------------------------------
static uint32_t lastFrameMs = 0;
enum { SC_MAIN = 0, SC_SLEEP, SC_SET };

static void uiFrame(uint32_t now) {
  float dt = clampf((now - lastFrameMs) / 1000.0f, 0.001f, 0.1f);
  lastFrameMs = now;
  SensorSnap s = getSensor();

  // Detect which knob changed (zero edits needed in handleEncoders!)
  static int lastTrackedSet = -1, lastTrackedFan = -1;
  if (lastTrackedSet < 0) { lastTrackedSet = setpointC; dispSetV = setpointC; }
  if (lastTrackedFan < 0) { lastTrackedFan = fanCmdPct; dispFanV = fanCmdPct; }
  if (setpointC != lastTrackedSet) { lastTrackedSet = setpointC; setAdjMs = now; }
  if (fanCmdPct != lastTrackedFan) { lastTrackedFan = fanCmdPct; fanAdjMs = now; }

  static float dispT = NAN; static uint32_t dispSeq = 0;
  if (s.valid) {
    if (s.seq != dispSeq) { dispSeq = s.seq; dispT = isnan(dispT) ? s.real : dispT * 0.7f + s.real * 0.3f; }
  } else dispT = NAN;
  SensorSnap sd = s; if (s.valid) sd.real = dispT;

  int scn;
  if (calUi) scn = SC_SET;
  else {
    bool eyesMode = false;
    if (mode == M_SLEEP || mode == M_COOL) {
      if (!offByStand) eyesMode = true;                       // touch OFF: eyes at once
      else eyesMode = mode == M_SLEEP && (int32_t)(now - lastActivityMs) > (int32_t)STAND_EYES_MS;
      if ((int32_t)(askOnUntil - now) > 0) eyesMode = true;
      if ((int32_t)(petUntil - now) > 0 || (angryUntil && (int32_t)(angryUntil + 3500 - now) > 0)) eyesMode = true;   // petting
    }
    if (now < adjustUntil || now < chToastUntil) eyesMode = false;
    scn = eyesMode ? SC_SLEEP : SC_MAIN;
  }

  static int lastScn = -1; static uint32_t sceneMs = 0;
  if (scn != lastScn) { lastScn = scn; sceneMs = now; }
  uint32_t el = now - sceneMs;
  float sp = clampf(el / 260.0f, 0.0f, 1.0f);
  float ease = 1.0f - (1.0f - sp) * (1.0f - sp) * (1.0f - sp);   // cubic ease-out
  uint8_t fadeA = (uint8_t)(ease * 255.0f);
  uiSlideY = (1.0f - ease) * 14.0f;                              // subtle slide-in

  if (scn == SC_SLEEP) sleepPrepare(now, dt, el);
  fanAng += (g_outFan > 1 ? 3.0f + 0.15f * g_outFan : 0.0f) * dt;
  if (fanAng > 6.2832f) fanAng -= 6.2832f;
  fanBarV  = uiSmooth(fanBarV,  fanCmdPct / 100.0f, fanBarVel, 0.10f, dt);
  float tgtBar = sd.valid ? clampf(sd.real / (float)SET_MAX_C, 0, 1) : 0;
  tempBarV = uiSmooth(tempBarV, tgtBar, tempBarVel, 0.12f, dt);
  dispSetV = uiSmooth(dispSetV, (float)setpointC, dispSetVel, 0.07f, dt);
  dispFanV = uiSmooth(dispFanV, (float)fanCmdPct, dispFanVel, 0.07f, dt);

  int firstRow = clampi(calSel - CAL_ROWS / 2, 0, CAL_ITEMS - CAL_ROWS);
  menuSelY = uiSmooth(menuSelY, (float)(calSel - firstRow), menuSelVel, 0.06f, dt);

  tft.startWrite();
  for (int y0 = 0, i = 0, buf = 0; y0 < SCR_H; y0 += STRIP_H, i++) {
    cv = cvs[buf]; fb = cv->getBuffer(); oy = y0;
    switch (scn) {
      case SC_SET:   renderSettings(s); break;
      case SC_SLEEP: renderSleep(now);  break;
      default:       renderMain(sd, now); break;
    }
    // Eased hold-to-toggle progress ring
    if (touchStable && !touchFired && now - touchDownMs > 140) {
      float hp = clampf((now - touchDownMs) / (float)HOLD_MS, 0, 1);
      float pop = clampf((now - touchDownMs - 140) / 140.0f, 0, 1);
      float sc = 0.65f + 0.35f * (1.0f - (1.0f - pop) * (1.0f - pop));
      uint16_t hc0 = (mode == M_HEAT) ? rgb565(255, 160, 40) : rgb565(40, 130, 255);
      uint16_t hc1 = (mode == M_HEAT) ? rgb565(255, 60, 80)  : rgb565(80, 255, 165);
      fillCircleAA(160, 120, 52.0f * sc, rgb565(5, 8, 18), (uint8_t)(220 * pop));
      strokeRRect(160 - 52.0f * sc, 120 - 52.0f * sc, 104.0f * sc, 104.0f * sc, 52.0f * sc, hc1, (uint8_t)(90 * pop));
      arcAA(160, 120, 36.0f * sc, 8.0f * sc, hp, hc0, hc1, rgb565(28, 38, 68));
      textC(mode == M_HEAT ? "OFF" : "ON", 160, 127, WHITE, &FreeSansBold12pt7b);
    }
    if (fadeA < 255) { uint16_t *p = fb; for (int k = 0; k < SCR_W * STRIP_H; k++, p++) *p = mix565(0, *p, fadeA); }
    uint32_t h = 2166136261u;
    const uint32_t *w32 = (const uint32_t *)fb;               // 2 pixels per step
    for (int k = 0; k < SCR_W * STRIP_H / 2; k++) { h ^= w32[k]; h = ((h << 5) | (h >> 27)) * 0x9E3779B1u; }
    if (!redrawAll && h == stripHash[i]) continue;
    stripHash[i] = h;
    if (dmaOk) { tft.dmaWait(); tft.pushImageDMA(0, y0, SCR_W, STRIP_H, fb); buf ^= 1; }
    else tft.pushImage(0, y0, SCR_W, STRIP_H, fb);
  }
  redrawAll = false;
  if (dmaOk) tft.dmaWait();
  tft.endWrite();
}

// ---------------------------------------------------------------------
//  Boot animation (staggered reveal + smooth fade-out)
// ---------------------------------------------------------------------
static void bootSplash() {
  uint32_t t0 = millis(), el;
  const uint32_t DUR = 1550;
  tft.startWrite();
  while ((el = millis() - t0) < DUR) {
    float p = clampf(el / 1100.0f, 0, 1);
    float e = 1.0f - (1.0f - p) * (1.0f - p) * (1.0f - p);
    float tp = clampf((el - 350.0f) / 480.0f, 0, 1);
    float te = 1.0f - (1.0f - tp) * (1.0f - tp);
    uint8_t fadeOut = el > 1250 ? (uint8_t)(255.0f * (DUR - el) / 300.0f) : 255;

    for (int y0 = 0, buf = 0; y0 < SCR_H; y0 += STRIP_H) {
      cv = cvs[buf]; fb = cv->getBuffer(); oy = y0;
      fillGradient(5, 10, 26, 1, 3, 9);
      fillCircleAA(160, 96, 68, rgb565(50, 130, 255), (uint8_t)(26 * e));
      arcTicks(160, 96, 67, 24, 4, e, rgb565(40, 130, 255), rgb565(255, 80, 120), rgb565(26, 38, 70));
      arcAA(160, 96, 60, 9, e, rgb565(40, 120, 255), rgb565(255, 80, 120), rgb565(20, 30, 60));
      drawFanLogo(160, 96, 36 * (0.4f + 0.6f * e), e * 13.5f, rgb565(95, 210, 255), WHITE);
      if (te > 0.02f) {
        int ty = (int)(206 - 10 * te);
        uint16_t tc = mix565(rgb565(2, 4, 12), WHITE, (uint8_t)(255 * te));
        textC("SMD BLOWER", 160, ty, tc, &FreeSansBold12pt7b);
        float lw = 52.0f * te;
        lineAA(160 - lw, ty + 6, 160 + lw, ty + 6, 2.0f, rgb565(80, 210, 255), (uint8_t)(200 * te));
        textC("v10.0", 160, ty + 25, mix565(rgb565(2, 4, 12), C_GREY, (uint8_t)(255 * te)), &FreeSans9pt7b);
      }
      if (fadeOut < 255) { uint16_t *px = fb; for (int k = 0; k < SCR_W * STRIP_H; k++, px++) *px = mix565(0, *px, fadeOut); }
      if (dmaOk) { tft.dmaWait(); tft.pushImageDMA(0, y0, SCR_W, STRIP_H, fb); buf ^= 1; }
      else tft.pushImage(0, y0, SCR_W, STRIP_H, fb);
    }
    if (dmaOk) tft.dmaWait();
    esp_task_wdt_reset();
    delay(1);
  }
  tft.endWrite();
  redrawAll = true;
}

// =====================================================================
//  User input handling (encoders, channels, settings menu)
// =====================================================================
static uint32_t comboStartMs = 0;
static bool comboSeen = false;
static void handleEncoders(uint32_t now) {   // may clear webRun
  encPollSwitch(encT, now); encPollSwitch(encF, now);
  int32_t dT = encTake(encT), dF = encTake(encF);

  if (encT.swStable && encF.swStable) {
    comboSeen = true;
    if (!comboStartMs) comboStartMs = now;
    if (!calUi && now - comboStartMs >= 2000) { armed = false; if (mode == M_HEAT) startCooling(now); calUi = true; calSel = 0; resetArm = 0; BEEP(BP_ON); activity(now); }
  } else comboStartMs = 0;

  bool tShort = encT.swShortEvent, fShort = encF.swShortEvent;
  encT.swShortEvent = encF.swShortEvent = false;
  encT.swPressedEvent = encF.swPressedEvent = false;
  bool tLong = encT.swLongEvent, fLong = encF.swLongEvent;
  encT.swLongEvent = encF.swLongEvent = false;
  if (comboSeen) {
    tLong = fLong = false;
    tShort = fShort = false;
    if (!encT.swStable && !encF.swStable) comboSeen = false;
  }

  if (dT || dF || tShort || fShort) webRun = false;

  if (calUi) {
    if (dF) { calSel = clampi(calSel + (dF > 0 ? 1 : -1), 0, CAL_ITEMS - 1); resetArm = 0; activity(now); }
    if (dT) {
      int st = encSteps(encT, dT, now, (calSel == M_CVAL || calSel == M_OFS) ? 4 : 1);
      menuAdjust(calSel, st);
      activity(now);
      if (calSel != M_RESET) markDirty(now);
    }
    if (fShort) { calSel = (calSel + 1) % CAL_ITEMS; resetArm = 0; activity(now); }
    if (tShort) { calUi = false; saveSettings(); BEEP(BP_REACHED); activity(now); }
    return;
  }

  if (mode == M_HEAT && tLong) startBoost(now);
  if (mode == M_HEAT && fLong) toggleProfile(now);
  if (dT) endOverride();
  if (tShort) applyChannel((curCh + 1) % NUM_CH, now, true);
  else if (fShort) applyChannel((curCh + NUM_CH - 1) % NUM_CH, now, true);

  if (dT) {
    int st = encSteps(encT, dT, now, 4);
    setpointC = clampi(setpointC + st * SET_STEP_C, SET_MIN_C, SET_MAX_C);
    g_setpoint = setpointC; syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
  if (dF) {
    int st = encSteps(encF, dF, now, 2);
    fanCmdPct = clampi(fanCmdPct + st * FAN_STEP_PCT, FAN_MIN_PCT, FAN_MAX_PCT);
    syncChannel(); markDirty(now); adjustUntil = now + 1300; activity(now);
  }
}

// =====================================================================
//  Serial console
// =====================================================================
static char sbuf[64]; static uint8_t sidx = 0;
static void serialCmd(char *l) {
  float a, b, c; int n, fi, ti, v, cn, ct, cf;
  if (!strcmp(l, "help")) {
    Serial.println(F("set N | fan N | offset N | fanmin N | cal 0/1 | calrow F T V | caltbl | calreset | pid kp ki kd | on | off | save"));
    Serial.println(F("ch N(1-4) | chset N T F | chlist | chreset | autooff MIN(0=off) | mute 0/1 | eyecol 0-7 | fxcol 0-7"));
    Serial.println(F("display: inv 0/1 | bgr 0/1 | flip 0-3  -> then 'save'"));
  }
  else if (sscanf(l, "inv %d", &n) == 1)  { dispInv = clampi(n, 0, 1);  applyPanelCfg(); markDirty(millis()); }
  else if (sscanf(l, "bgr %d", &n) == 1)  { dispBgr = clampi(n, 0, 1);  applyPanelCfg(); markDirty(millis()); }
  else if (sscanf(l, "flip %d", &n) == 1) { dispFlip = clampi(n, 0, 3); applyPanelCfg(); markDirty(millis()); }
  else if (sscanf(l, "set %d", &n) == 1)    { endOverride(); setpointC = clampi(n, SET_MIN_C, SET_MAX_C); g_setpoint = setpointC; syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "fan %d", &n) == 1)    { fanCmdPct = clampi(n, FAN_MIN_PCT, FAN_MAX_PCT); syncChannel(); markDirty(millis()); }
  else if (sscanf(l, "offset %d", &n) == 1) { g_offset = clampi(n, -100, 100); markDirty(millis()); }
  else if (sscanf(l, "fanmin %d", &n) == 1) { g_fanMinPct = clampi(n, 10, 100); markDirty(millis()); }
  else if (sscanf(l, "calrow %d %d %d", &fi, &ti, &v) == 3) {
    if (fi >= 0 && fi < 3 && ti >= 0 && ti < 9 && v >= 0 && v <= 900) { calRealTbl[fi][ti] = (int16_t)v; markDirty(millis()); }
    else Serial.println(F("range: fan 0-2, temp 0-8, value 0-900"));
  }
  else if (!strcmp(l, "caltbl")) { for (int i = 0; i < 3; i++) for (int j = 0; j < 9; j++) Serial.printf("%d%c", calRealTbl[i][j], j == 8 ? '\n' : ' '); }
  else if (!strcmp(l, "calreset")) { memcpy(calRealTbl, calRealDefault, sizeof(calRealTbl)); markDirty(millis()); }
  else if (sscanf(l, "cal %d", &n) == 1)    { g_calOn = n != 0; markDirty(millis()); }
  else if (sscanf(l, "pid %f %f %f", &a, &b, &c) == 3) {
    Kp = clampf(a, 0, 20); Ki = clampf(b, 0, 2); Kd = clampf(c, 0, 60); pid.reset(); markDirty(millis());
  }
  else if (!strcmp(l, "chlist")) {
    for (int i = 0; i < NUM_CH; i++) Serial.printf("CH%d%s: %dC  fan %d%%\n", i + 1, i == curCh ? "*" : " ", chSet[i], chFan[i]);
  }
  else if (!strcmp(l, "chreset")) {
    for (int i = 0; i < NUM_CH; i++) { chSet[i] = CH_DEF_SET[i]; chFan[i] = CH_DEF_FAN[i]; }
    applyChannel(curCh, millis(), false);
  }
  else if (sscanf(l, "chset %d %d %d", &cn, &ct, &cf) == 3) {
    if (cn >= 1 && cn <= NUM_CH) {
      chSet[cn - 1] = clampi(ct, SET_MIN_C, SET_MAX_C);
      chFan[cn - 1] = clampi(cf, FAN_MIN_PCT, FAN_MAX_PCT);
      if (cn - 1 == curCh) applyChannel(curCh, millis(), false); else markDirty(millis());
    } else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "ch %d", &n) == 1) {
    if (n >= 1 && n <= NUM_CH) applyChannel(n - 1, millis(), true);
    else Serial.println(F("range: ch 1-4"));
  }
  else if (sscanf(l, "autooff %d", &n) == 1) { autoOffMin = clampi(n, 0, 120); markDirty(millis()); }
  else if (sscanf(l, "mute %d", &n) == 1)    { buzzMute = n != 0; markDirty(millis()); }
  else if (sscanf(l, "eyecol %d", &n) == 1)  { eyeColIdx = clampi(n, 0, PAL_N - 1); markDirty(millis()); }
  else if (sscanf(l, "fxcol %d", &n) == 1)   { fxColIdx = clampi(n, 0, PAL_N - 1); markDirty(millis()); }
  else if (!strcmp(l, "on"))  { if (mode != M_HEAT && !armed) { toggleReq = true; srcStand = false; } }
  else if (!strcmp(l, "off")) { if (mode == M_HEAT || armed) { toggleReq = true; srcStand = false; } }
  else if (!strcmp(l, "save")) saveSettings();
  else Serial.println(F("? (type help)"));
}
static void serialPoll() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (sidx) { sbuf[sidx] = 0; serialCmd(sbuf); sidx = 0; } }
    else if (sidx < sizeof(sbuf) - 1) sbuf[sidx++] = ch;
  }
}
static uint32_t lastPrintMs = 0;
static void serialStatus(uint32_t now) {
  if (now - lastPrintMs < 1000) return;
  lastPrintMs = now;
  SensorSnap s = getSensor();
  static const char *mn[] = {"SLEEP", "HEAT", "COOL", "FAULT"};
  Serial.printf("mode=%s%s ch=%d raw=%.1f real=%.1f set=%d heater=%.0f%% fan=%.0f%% fault=%s cpu=%luMHz zc=%lu\n",
                mn[mode], (mode == M_HEAT && fast) ? "/FAST" : "", curCh + 1, s.raw, s.real, setpointC,
                (float)g_outHeater, (float)g_outFan, faultName(g_fault)[0] ? faultName(g_fault) : "-",
                (unsigned long)getCpuFrequencyMhz(), (unsigned long)phZcCount);
}

// =====================================================================
//  Wi-Fi monitor (view only)  --  phone -> "SMD-Blower" -> http://192.168.4.1
// =====================================================================
#define WIFI_NAME "SMD-Blower"
#define WIFI_PASS "blower1234"        // change this, minimum 8 characters
static WebServer web(80);

#include "smd_blower_ui.h"   // phone page (gzipped)

static void webData() {
  SensorSnap s = getSensor();
  webPollMs = millis();
  static const char *mn[] = {"Standby", "Heating", "Cooling", "FAULT"};
  char j[640];
  snprintf(j, sizeof j,
    "{\"temp\":%d,\"raw\":%d,\"set\":%d,\"ch\":%d,\"chs\":[%d,%d,%d,%d],\"fan\":%d,\"heat\":%d,\"mode\":\"%s\",\"fault\":\"%s\","
    "\"run\":%d,\"ov\":%d,\"quick\":%d,\"mute\":%d,\"sec\":%lu,\"reach\":%lu,\"zc\":%lu,\"half\":%d,\"hours\":%lu,"
    "\"aoff\":%d,\"brake\":%d,\"fmin\":%d,\"ofs\":%d,\"maxp\":%d,\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"fanout\":%d}",
    s.valid ? (int)lroundf(s.real) : -1, s.valid ? (int)s.raw : -1, setpointC, curCh, chSet[0], chSet[1], chSet[2], chSet[3],
    fanCmdPct, (int)g_outHeater, mn[mode], faultName(g_fault), mode == M_HEAT, (int)ov, quickHeat, buzzMute,
    (unsigned long)(mode == M_HEAT ? (millis() - heatStartMs) / 1000 : 0), (unsigned long)lastReachS,
    (unsigned long)zcRate, (int)phHalfWave, (unsigned long)(runMin / 60),
    autoOffMin, brakeSec, (int)g_fanMinPct, (int)g_offset, (int)PEAK_MAX_DUTY, Kp, Ki, Kd, (int)g_outFan);
  web.send(200, "application/json", j);
}

static void webCfg() {
  char j[640];
  snprintf(j, sizeof j, "{\"ofs\":%d,\"fmin\":%d,\"cal\":%d,\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"brake\":%d,\"maxn\":%d,\"maxp\":%d,"
    "\"hmode\":%d,\"zc\":%d,\"soft\":%d,\"coolt\":%d,\"post\":%d,\"aoff\":%d,\"lock\":%d,\"reed\":%d,\"invt\":%d,\"invf\":%d,"
    "\"mute\":%d,\"quick\":%d,\"eye\":%d,\"fx\":%d,\"dinv\":%d,\"dbgr\":%d,\"flip\":%d",
    (int)g_offset, (int)g_fanMinPct, (int)g_calOn, Kp, Ki, Kd, brakeSec, (int)NORMAL_MAX_DUTY, (int)PEAK_MAX_DUTY,
    heatMode, zcOffsetUs, softStep, (int)COOL_DONE_C, postSec, autoOffMin, (int)chLock, (int)reedAuto, (int)encInvT, (int)encInvF,
    (int)buzzMute, (int)quickHeat, eyeColIdx, fxColIdx, dispInv, dispBgr, dispFlip);
  String o = j;
  for (int i = 0; i < NUM_CH; i++) o += ",\"c" + String(i) + "t\":" + chSet[i] + ",\"c" + String(i) + "f\":" + chFan[i];
  for (int r = 0; r < 3; r++) for (int c = 0; c < 9; c++) o += ",\"t" + String(r) + String(c) + "\":" + calRealTbl[r][c];
  web.send(200, "application/json", o + "}");
}

static void webCmd() {
  uint8_t next = (cmdHead + 1) % 32;
  if (next != cmdTail && web.hasArg("a")) {
    snprintf(cmdQ[cmdHead].a, sizeof cmdQ[cmdHead].a, "%s", web.arg("a").c_str());
    cmdQ[cmdHead].v = web.arg("v").toFloat();
    cmdHead = next;
  }
  else { web.send(503, "text/plain", "busy"); return; }
  web.send(200, "text/plain", "ok");
}

// own low-priority task, so a slow phone can never stall loop() or the safety task
static void webTask(void *) {
  for (;;) { web.handleClient(); vTaskDelay(pdMS_TO_TICKS(10)); }
}

static void webBegin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASS);
  web.on("/", []() {
    web.sendHeader("Content-Encoding", "gzip");
    web.send_P(200, "text/html; charset=utf-8", (const char *)SMD_BLOWER_HTML_GZ, SMD_BLOWER_HTML_GZ_LEN);
  });
  web.on("/data", webData);
  web.on("/cfg", webCfg);
  web.on("/cmd", HTTP_POST, webCmd);
  web.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, NULL, 1, NULL, 0);
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  pinMode(PIN_HEATER, OUTPUT); digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, LOW);
  Serial.begin(115200);
  Serial.println(F("boot..."));

  pinMode(PIN_TC_CS, OUTPUT); digitalWrite(PIN_TC_CS, HIGH);
  pinMode(PIN_TC_SCK, OUTPUT); digitalWrite(PIN_TC_SCK, LOW);
  pinMode(PIN_TC_SO, INPUT);
  pinMode(PIN_TOUCH, INPUT);
  pinMode(PIN_REED, INPUT_PULLUP);
  touchLast = touchStable = (digitalRead(PIN_TOUCH) == HIGH);
  reedLast = reedStable = (digitalRead(PIN_REED) == LOW);

  loadSettings();

  phaseBegin();
  PWM_SETUP(PIN_FAN, CH_FAN, FAN_PWM_HZ, 10);          PWM_WRITE(PIN_FAN, CH_FAN, 0);
  if (PIN_TFT_BL >= 0) { PWM_SETUP(PIN_TFT_BL, CH_BL, 5000, 8); PWM_WRITE(PIN_TFT_BL, CH_BL, 255); }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t wc = {.timeout_ms = 3000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wc) != ESP_OK) esp_task_wdt_init(&wc);
#else
  esp_task_wdt_init(3, true);
#endif
  esp_task_wdt_add(NULL);

  xTaskCreatePinnedToCore(safetyTask, "safety", 6144, NULL, 5, NULL, 0);

  tft.init();
  tft.setRotation(TFT_ROTATION);
  tft.setSwapBytes(true);
  applyPanelCfg();
  tft.fillScreen(TFT_BLACK);
#if USE_DMA
  dmaOk = tft.initDMA();
#endif
  Serial.println(dmaOk ? F("TFT init done (DMA)") : F("TFT init done"));

  for (int i = 0; i < 2; i++) {
    cvs[i] = new GFXcanvas16(SCR_W, STRIP_H);
    if (!cvs[i] || !cvs[i]->getBuffer()) { Serial.println(F("canvas alloc failed")); delay(500); ESP.restart(); }
    cvs[i]->setTextWrap(false);
  }
  cv = cvs[0]; fb = cv->getBuffer();
  bootSplash();

  encBegin(encT); encBegin(encF);
  randomSeed(esp_random());
  activity(millis());
  webBegin();
  Serial.println(F("SMD Blower ESP32 v10.0 ready. type 'help'"));
}

void loop() {
  uint32_t now = millis();
  esp_task_wdt_reset();

  serialPoll();
  pollOnOff(now);
  handleEncoders(now);
  controlUpdate(now);
  runtimeTick(now);
  beepUpdate(millis());
  histUpdate(now);

  if (settingsDirty && now - settingsDirtyMs > 2500 && !calUi) saveSettings();

  bool sleeping = (mode == M_SLEEP);
  if (sleeping) {
    setCpu(160);
    if (PIN_TFT_BL >= 0) {
      uint32_t idle = now - lastActivityMs;
      if (idle > 60000) { if (blLevel) setBacklight(0); }
      else if (idle > 10000) { if (blLevel != 35) setBacklight(35); }
      else if (blLevel != 255) setBacklight(255);
    }
  } else {
    setCpu(240);
    if (PIN_TFT_BL >= 0 && blLevel != 255) setBacklight(255);
  }

  uint32_t period = (blLevel == 255) ? (sleeping ? 20 : 25) : (blLevel ? 100 : 250);
  if (!(sleeping && blLevel == 0 && now - lastFrameMs < 1000) && now - lastFrameMs >= period) uiFrame(now);

  serialStatus(now);
  delay(1);
}
