/*
  SMART BRAKE LIGHT - firmware v0.3.1
  Knibbaz, July 2026

  Runs NOW on:   ESP-WROOM-32 + WS2812 LED ring + MPU6050/BMI160
  Runs LATER on: ESP32-C3 + WS2812B strip 144/m + MPU6050/BMI160

  Hardware auto-detect: Tries MPU6050 first, then BMI160, falls back to DEMO mode.
  Profile 0 (Auto):  All LEDs on, brightness scales with brake force.
  Profile 1 (Fiets): LED count (bar) scales with brake force.

  New in v0.3.0/v0.3.1:
  DEV_MODE compile flag. Set to 0 for production builds!
    DEV_MODE 1: firmware version in the BLE name ("Remlicht-A1B2 d0.3.1"),
                rich telemetry (raw gravity estimate, free heap),
                no pairing required for writes (fast iteration)
    DEV_MODE 0: clean name, lean telemetry, writes require bonding + PIN

  Required libraries: FastLED, NimBLE-Arduino 2.x
  Partition scheme:   "Minimal SPIFFS (1.9MB APP with OTA)" (mandatory)
*/

#include <Arduino.h>
#include <Wire.h>
#include <FastLED.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPUpdate.h>
#include <esp_mac.h>

// ================== BUILD MODE ==================
#define DEV_MODE 1   // <-- 0 for production builds. Test at least once with 0 before release!

// ================== HARDWARE CONFIG ==================
// WROOM-32 (now): LED_PIN 4, SDA 21, SCL 22, WAKE_PIN 33
// ESP32-C3 (later): LED_PIN 4, SDA 8, SCL 9, WAKE_PIN 3 (GPIO0-5 = wake-capable)
// NOTE: avoid GPIO12 for I2C on the WROOM-32: it is a bootstrap pin and a
// peripheral pulling it high during reset can prevent the board from booting.
// Safe alternatives: 21, 22, 25, 26, 27, 32, 33.
#define LED_PIN       13
#define NUM_LEDS      12 // <-- set to the number of leds on your ring/strip
#define I2C_SDA       21
#define I2C_SCL       22
#define IMU_INT_PIN   33 // Shared interrupt pin for waking from sleep (MPU/BMI)
#define FW_VERSION    "0.3.1"
#define DEVICE_NAME   "Remlicht" // prefix; full name becomes "Remlicht-XXXX"

// Pairing PIN. Hardcoded for the prototype.
// PRODUCTION: generate a unique PIN per unit, store it in NVS during
// factory flashing and print it on a sticker in the package.
#define PAIRING_PIN 482913

// Write properties: open in dev, bonded-only in production
#if DEV_MODE
#define WRITE_PROPS (NIMBLE_PROPERTY::WRITE)
#else
#define WRITE_PROPS (NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_ENC | NIMBLE_PROPERTY::WRITE_AUTHEN)
#endif

// ================== BLE UUIDs (the fixed contract with the app) ==================
// Generated once. NEVER change these: the app is built on them.
#define UUID_SERVICE   "8f1d0001-4b3a-4e6f-9c2d-7a5e1b8c3d40"
#define UUID_TELEMETRY "8f1d0002-4b3a-4e6f-9c2d-7a5e1b8c3d40" // notify (open)
#define UUID_CONFIG    "8f1d0003-4b3a-4e6f-9c2d-7a5e1b8c3d40" // read open, write per WRITE_PROPS
#define UUID_COMMAND   "8f1d0004-4b3a-4e6f-9c2d-7a5e1b8c3d40" // write per WRITE_PROPS
#define UUID_DEVINFO   "8f1d0005-4b3a-4e6f-9c2d-7a5e1b8c3d40" // read (open)

// ================== Settings (NVS) ==================
struct Config {
  uint8_t  profile;         // 0 = auto, 1 = fiets
  float    thresholdLight;  // g at which the first leds turn on
  float    thresholdHard;   // g at which everything is lit
  uint8_t  brightness;      // 0-255
  uint16_t filterMs;        // low-pass filter on the brake value
  uint16_t holdMs;          // time to let the LEDS stay red (in milliseconds)
  uint16_t sleepMin;        // minutes without motion until deep sleep
  bool     alwaysOn;        // opt-in: BLE reachable at rest (costs battery!)
  char     alias[24];       // user-facing display name, shown by the app
};

Config cfg;
Preferences prefs;
void configSave(); // forward declaration

void configDefaults(uint8_t profile) {
  cfg.profile = profile;
  if (profile == 0) { 
    // Auto profile defaults
    cfg.thresholdLight = 0.15f; 
    cfg.thresholdHard = 0.50f; 
    cfg.filterMs = 100; 
  } else { 
    // Fiets profile defaults (trilt meer, dus andere filtering)
    cfg.thresholdLight = 0.04f; 
    cfg.thresholdHard = 0.15f; 
    cfg.filterMs = 180; 
  }
  cfg.holdMs = 1000;    // default 1000 ms (1 second) hold time
  cfg.brightness = 160;
  cfg.sleepMin = 5;
  cfg.alwaysOn = false; // default OFF, user enables it consciously via the app
  strlcpy(cfg.alias, "", sizeof(cfg.alias));
}

void configLoad() {
  prefs.begin("remlicht", true);
  if (!prefs.isKey("prof")) { 
    prefs.end(); 
    configDefaults(1); // Standaard fietsprofiel
    configSave(); 
    return; 
  }
  cfg.profile        = prefs.getUChar("prof", 1);
  cfg.thresholdLight = prefs.getFloat("thLight", 0.08f);
  cfg.thresholdHard  = prefs.getFloat("thHard", 0.25f);
  cfg.brightness     = prefs.getUChar("bright", 160);
  cfg.filterMs       = prefs.getUShort("filt", 180);
  cfg.holdMs         = prefs.getUShort("holdMs", 1000);
  cfg.sleepMin       = prefs.getUShort("sleep", 5);
  cfg.alwaysOn       = prefs.getBool("always", false);
  prefs.getString("alias", cfg.alias, sizeof(cfg.alias));
  prefs.end();
}

void configSave() {
  prefs.begin("remlicht", false);
  prefs.putUChar("prof", cfg.profile);
  prefs.putFloat("thLight", cfg.thresholdLight);
  prefs.putFloat("thHard", cfg.thresholdHard);
  prefs.putUChar("bright", cfg.brightness);
  prefs.putUShort("filt", cfg.filterMs);
  prefs.putUShort("holdMs", cfg.holdMs);
  prefs.putUShort("sleep", cfg.sleepMin);
  prefs.putBool("always", cfg.alwaysOn);
  prefs.putString("alias", cfg.alias);
  prefs.end();
}

// Calibration offsets, stored separately
float calOffX = 0, calOffY = 0, calOffZ = 0;
void calLoad() {
  prefs.begin("remcal", true);
  calOffX = prefs.getFloat("ox", 0); calOffY = prefs.getFloat("oy", 0); calOffZ = prefs.getFloat("oz", 0);
  prefs.end();
}
void calSave() {
  prefs.begin("remcal", false);
  prefs.putFloat("ox", calOffX); prefs.putFloat("oy", calOffY); prefs.putFloat("oz", calOffZ);
  prefs.end();
}

// ================== Global state ==================
CRGB leds[NUM_LEDS];
char deviceName[32];   // "Remlicht-XXXX" (+ " dX.Y.Z" in dev mode)
bool demoMode = false; // true when no IMU was found
float brakeG = 0;                           // current filtered brake force in g
float gravX = 0, gravY = 0, gravZ = 1.0f;   // low-pass estimate of gravity
float lastAx = 0, lastAy = 0, lastAz = 1.0f; // most recent raw (calibrated) accel sample, for telemetry
uint32_t lastMotion = 0;                    // millis() of last significant motion
bool otaRequested = false;
String otaSsid, otaPass, otaUrl;
NimBLECharacteristic *chTelemetry, *chConfig, *chDevInfo;

// ================== IMU Abstraction Layer (Minimal drivers) ==================
enum ImuType { IMU_NONE, IMU_MPU6050, IMU_BMI160 };
ImuType activeImu = IMU_NONE;
uint8_t imuAddr = 0;

// -- MPU6050 Registers --
// Counts-to-g conversion: both chips output a signed 16-bit two's-complement
// count per axis, spanning the chip's configured full-scale range over the
// full int16 span [-32768, 32767]. For a full-scale range of +/-R g, that's
// LSB_PER_G = 32768 / R.
// MPU6050 here runs at its power-on-reset default full-scale range of +/-2g
// (ACCEL_CONFIG register is never touched, so the default stands):
//   LSB_PER_G = 32768 / 2 = 16384.
#define MPU_ADDR 0x68
#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_WHO_AM_I 0x75
#define MPU_LSB_PER_G 16384.0f

// -- BMI160 Registers --
// bmiInit() explicitly sets ACC_RANGE = 0x05, which per the BMI160 datasheet
// selects the +/-4g range, so here: LSB_PER_G = 32768 / 4 = 8192.
#define BMI160_ADDR1  0x68
#define BMI160_ADDR2  0x69
#define REG_CHIPID    0x00     // should read 0xD1
#define REG_DATA_ACC  0x12     // 6 bytes: X L/H, Y L/H, Z L/H
#define REG_CMD       0x7E
#define REG_ACC_RANGE 0x41
#define ACC_LSB_PER_G 8192.0f  // at +/-4g

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool mpuInit() {
  // BMI160 can also sit at 0x68, so a bare ACK isn't enough to identify the
  // chip -- check WHO_AM_I first or a BMI160 gets misdetected as an MPU6050
  // and read through the wrong register map (garbage brakeG readings).
  uint8_t who = 0;
  if (!i2cRead(MPU_ADDR, MPU_REG_WHO_AM_I, &who, 1) || who != MPU_ADDR) return false;

  // Wake up MPU6050
  if (!i2cWrite(MPU_ADDR, MPU_REG_PWR_MGMT_1, 0x00)) return false;

  imuAddr = MPU_ADDR;
  return true;
}

bool bmiInit() {
  for (uint8_t adr : {BMI160_ADDR1, BMI160_ADDR2}) {
    uint8_t id = 0;
    if (i2cRead(adr, REG_CHIPID, &id, 1) && id == 0xD1) {
      i2cWrite(adr, REG_CMD, 0xB6); delay(60); // Soft reset
      i2cWrite(adr, REG_CMD, 0x11); delay(5);  // Accel normal
      i2cWrite(adr, REG_CMD, 0x15); delay(80); // Gyro normal
      i2cWrite(adr, REG_ACC_RANGE, 0x05);      // ACC_RANGE_4G (+/-4g is plenty)
      Serial.printf("BMI160 found at 0x%02X\n", adr);
      imuAddr = adr;
      return true;
    }
  }
  return false;
}

// Auto-detect the connected sensor hardware
bool imuDetect() {
  if (mpuInit()) {
    activeImu = IMU_MPU6050;
    Serial.println("IMU Detected: MPU6050");
    return true;
  }
  if (bmiInit()) {
    activeImu = IMU_BMI160;
    Serial.println("IMU Detected: BMI160");
    return true;
  }
  activeImu = IMU_NONE;
  return false;
}

// Reads acceleration in g. Returns false on I2C error.
bool imuReadAccel(float &ax, float &ay, float &az) {
  uint8_t b[6];
  if (activeImu == IMU_MPU6050) {
    if (!i2cRead(imuAddr, MPU_REG_ACCEL_XOUT_H, b, 6)) return false;
    ax = (int16_t)(b[0] << 8 | b[1]) / MPU_LSB_PER_G - calOffX;
    ay = (int16_t)(b[2] << 8 | b[3]) / MPU_LSB_PER_G - calOffY;
    az = (int16_t)(b[4] << 8 | b[5]) / MPU_LSB_PER_G - calOffZ;
    return true;
  } 
  else if (activeImu == IMU_BMI160) {
    if (!i2cRead(imuAddr, REG_DATA_ACC, b, 6)) return false;
    ax = (int16_t)(b[1] << 8 | b[0]) / ACC_LSB_PER_G - calOffX;
    ay = (int16_t)(b[3] << 8 | b[2]) / ACC_LSB_PER_G - calOffY;
    az = (int16_t)(b[5] << 8 | b[4]) / ACC_LSB_PER_G - calOffZ;
    return true;
  }
  return false;
}

// ================== Brake detection ==================
// Mounting convention v1: the sensor's X axis points in the direction of travel.
// Gravity is tracked with a slow low-pass filter and subtracted from the
// measurement. Standing still on a slope gives NO brake signal. Fast tilts of
// the housing are additionally rejected via a total-magnitude check (see
// below) since gravity tracking alone lags behind a quick reorientation.
//
// ---- MATH NOTE: discrete exponential moving average (EMA) as a low-pass ----
// Every filter in this file (gravity tracking here, and the brakeG filter
// below, and the demo-mode filter) uses the same recurrence:
//     y[n] = y[n-1] + alpha * (x[n] - y[n-1]),   alpha = min(1, dt / tau)
// This is the forward-Euler discretization of the continuous 1st-order
// low-pass / RC differential equation  dy/dt = (x - y) / tau, with time
// constant tau (seconds) and cutoff frequency f_c = 1 / (2*pi*tau).
// The discretization is only a good approximation of the continuous filter
// when dt << tau; the main loop runs at ~100 Hz (dt ~= 0.01 s), so for the
// tau = 2 s gravity filter dt/tau ~= 0.005, safely in the valid regime. For
// cfg.filterMs (typically 100-180 ms) the same holds since dt (10 ms) is
// still roughly one order of magnitude below tau (0.1-0.18 s).
void updateBrakeDetection(float dt) {
  float ax, ay, az;

  if (demoMode) {
    // Simulated brake wave, purely for demoing without hardware:
    // - force(t) = 0.1 + 0.35 * (0.5 + 0.5*sin(0.37 t)) is a slow envelope
    //   oscillating between 0.1 g and 0.45 g with period 2*pi/0.37 ~= 17.0 s.
    // - Every 4 s (wave = t mod 4), for the first 1.2 s of that window, a
    //   single half-sine pulse sin(wave/1.2 * pi) (argument sweeps 0..pi, so
    //   the pulse rises smoothly from 0 to a peak and back to 0) is scaled by
    //   force(t) to produce one synthetic braking event per cycle.
    float t = millis() / 1000.0f;
    float wave = fmodf(t, 4.0f);
    float force = 0.1f + 0.35f * (0.5f + 0.5f * sinf(t * 0.37f));
    float sim = (wave < 1.2f) ? force * sinf(wave / 1.2f * PI) : 0.0f;
    brakeG += (sim - brakeG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
    return;
  }

  if (!imuReadAccel(ax, ay, az)) return;
  lastAx = ax; lastAy = ay; lastAz = az;

  // track motion for the sleep logic: total is the L1 norm (sum of absolute
  // values) of the raw accel vector, not the true (rotation-invariant) L2
  // magnitude -- it's a cheap proxy that is "hovers near 1 at rest, deviates
  // under any motion or reorientation", which is all the sleep timer needs.
  // (Contrast with `mag` below, which deliberately uses the true L2 norm
  // because the tilt-rejection math depends on exact rotation-invariance.)
  float total = fabsf(ax) + fabsf(ay) + fabsf(az);
  if (fabsf(total - 1.0f) > 0.06f) lastMotion = millis();

  // Gravity tracking: EMA of the raw accel vector with tau = 2 s (see MATH
  // NOTE above). At rest (or under constant orientation/velocity), ax/ay/az
  // consists only of the gravity-reaction vector, so this converges to it.
  // A step change in orientation (a tilt) reaches (1 - 1/e) ~= 63% of the
  // way to the new value after 1 tau = 2 s, and ~95% after 3*tau = 6 s --
  // i.e. it deliberately lags fast reorientations. That lag window is
  // exactly what the magnitude gate below defends against.
  float aG = min(1.0f, dt / 2.0f);
  gravX += (ax - gravX) * aG;
  gravY += (ay - gravY) * aG;
  gravZ += (az - gravZ) * aG;

  // Linear (gravity-free) acceleration along the direction of travel: this is
  // ax high-pass filtered by subtracting its own low-pass (gravity) estimate,
  // i.e. lx = ax - LP(ax). Physically it's meant to isolate the vehicle's true
  // kinematic acceleration, assuming X stays aligned with the direction of
  // travel and gravX has converged to the current tilt/slope.
  float lx = ax - gravX;

  // braking = deceleration along the direction of travel (negative X)
  float raw = max(0.0f, -lx);

  // ---- Tilt-rejection (magnitude gate) ----
  // Physical model: the accelerometer measures the specific force vector
  // a = g_hat + a_lin, where g_hat is the (unit, 1g) reaction to gravity in
  // the sensor's current orientation, and a_lin is the vehicle's true
  // kinematic acceleration in the inertial frame.
  //   |a|^2 = |g_hat|^2 + 2 (g_hat . a_lin) + |a_lin|^2 = 1 + 2(g_hat.a_lin) + |a_lin|^2
  // On level ground with braking purely along the horizontal direction of
  // travel, g_hat (vertical) and a_lin (horizontal) are ~orthogonal, so the
  // cross term g_hat.a_lin ~= 0 and, with lx ~= |a_lin| for lx >= 0:
  //   |a| ~= sqrt(1 + lx^2)  =>  bump := |a| - 1 ~= lx^2 / 2   (Taylor series
  //   sqrt(1+x) - 1 ~= x/2 for small x, here x = lx^2, error O(lx^4)).
  // Pure ROTATION (tilting the housing) has a_lin = 0: it only redistributes
  // g_hat's components across ax/ay/az (so lx can swing hard), but |a| stays
  // exactly 1 (magnitude is rotation-invariant) -- so the bump predicted by
  // the lx-only formula above will NOT show up in the actually measured |a|.
  // `confidence` is the ratio of measured bump to the bump a real deceleration
  // of this size should have produced; genuine braking scores ~1, a pure
  // tilt scores ~0, and raw is scaled down accordingly. Note `mag` is
  // computed from the CURRENT raw sample only (not gravX/Y/Z), so unlike
  // `lx` it needs no convergence time and is immune to the gravity-filter lag
  // entirely -- it also covers the lag window noted above.
  // Known assumption to validate: this derivation assumes g_hat and a_lin are
  // orthogonal, which only holds exactly on level ground with travel-axis-
  // aligned braking. On a slope, or for lateral/vertical accelerations, the
  // cross term is nonzero and the gate's confidence estimate picks up a
  // (typically small, sign-dependent) systematic bias.
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  float actualBump = max(0.0f, mag - 1.0f);
  float expectedBump = max(1e-4f, 0.5f * lx * lx);
  float confidence = constrain(actualBump / expectedBump, 0.0f, 1.0f);
  raw *= confidence;

  // low-pass filter against bumps and vibration (EMA, tau = cfg.filterMs/1000
  // seconds; see MATH NOTE above -- dt*1000/filterMs is dt(s)/tau(s) since
  // filterMs is in milliseconds).
  brakeG += (raw - brakeG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
}

// ================== LED rendering ==================
void updateLeds() {
  static float holdF = 0;        // Remembers the maximum brake force
  static uint32_t holdTimer = 0; // Keeps track of the time

  // Piecewise-linear ramp mapping brakeG (in g) onto a dimensionless 0..1
  // display force: 0 at/below thresholdLight, rising linearly to 1 at
  // thresholdHard, clamped at 1 above that.
  //   actualF = clamp((brakeG - thresholdLight) / (thresholdHard - thresholdLight), 0, 1)
  float actualF = 0; // The actual, current brake force b/w 0.0 and 1.0
  if (brakeG > cfg.thresholdLight) {
    actualF = min(1.0f, (brakeG - cfg.thresholdLight) / (cfg.thresholdHard - cfg.thresholdLight));
  }

  // Peak-hold with per-decrease re-arming timeout (not a filter -- exact
  // millis() comparisons, no smoothing): holdF instantly tracks actualF while
  // it is rising (or steady), latching the timestamp of that peak. Once
  // actualF drops below the held peak, holdF stays pinned at the peak value
  // until cfg.holdMs has elapsed since the last update, at which point holdF
  // snaps down to the (then-current) actualF and the timer restarts -- so a
  // gradual release produces a staircase of holdMs-long steps rather than one
  // hold followed by live tracking.
  // LOGIC: Are we braking harder or maintaining brake pressure?
  // Instantly update the display and start/reset the timer!
  if (actualF >= holdF && actualF > 0) {
    holdF = actualF;
    holdTimer = millis();
  }
  // LOGIC: Are we braking less or not anymore? Check if the hold time has elapsed.
  else if (millis() - holdTimer > cfg.holdMs) {
    holdF = actualF; // Time is up, let the light drop back to the actual value
    holdTimer = millis(); // Reset so a further decrease gets its own full hold period
  }

  // From here on, we use 'holdF' instead of 'f' to render the LEDs
  if (cfg.profile == 0) {
    // CAR PROFILE: All LEDs on, brightness scales with brake force.
    // Linear map holdF in [0,1] -> brightness in [90,255] (8-bit PWM range);
    // 90 is the dimmest visible level chosen for the just-triggered case
    // (holdF -> 0+), 255 is max brightness at holdF = 1 (thresholdHard).
    uint8_t level = 90 + (uint8_t)(165 * holdF); // brighter the harder you brake
    
    if (holdF > 0) {
        fill_solid(leds, NUM_LEDS, CRGB::Red);
        FastLED.setBrightness(level);
    } else {
        fill_solid(leds, NUM_LEDS, CRGB::Black); // Turn off if not braking
    }
  } else {
    // BIKE PROFILE: Rising red bar, number of LEDs scales with brake force.
    // Linear map holdF in [0,1] -> lit count in [0, NUM_LEDS], rounded to the
    // nearest integer LED count.
    int lit = (int)roundf(holdF * NUM_LEDS);
    for (int i = 0; i < NUM_LEDS; i++) {
      if (i < lit) {
        leds[i] = CRGB::Red;
      } else {
        leds[i] = CRGB::Black;
      }
    }
    FastLED.setBrightness(cfg.brightness);
  }
  FastLED.show();
}

// ================== BLE ==================
String configJson() {
  char b[260];
  snprintf(b, sizeof(b),
    "{\"profile\":%u,\"thLight\":%.2f,\"thHard\":%.2f,\"bright\":%u,\"filterMs\":%u,\"holdMs\":%u,\"sleepMin\":%u,\"alwaysOn\":%s,\"alias\":\"%s\"}",
    cfg.profile, cfg.thresholdLight, cfg.thresholdHard, cfg.brightness, cfg.filterMs, cfg.holdMs, cfg.sleepMin,
    cfg.alwaysOn ? "true" : "false", cfg.alias);
  return String(b);
}

// tiny json value parsers (v1, no library needed)
float jsonGetF(const String &s, const char *key, float def) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return def;
  i = s.indexOf(':', i);
  return s.substring(i + 1).toFloat();
}

bool jsonGetB(const String &s, const char *key, bool def) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return def;
  return s.indexOf("true", i) == s.indexOf(':', i) + 1;
}

// extracts a quoted string value: "alias":"My bike"
bool jsonGetS(const String &s, const char *key, char *out, size_t outLen) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return false;
  i = s.indexOf(':', i);
  int q1 = s.indexOf('"', i + 1);
  int q2 = s.indexOf('"', q1 + 1);
  if (q1 < 0 || q2 < 0) return false;
  strlcpy(out, s.substring(q1 + 1, q2).c_str(), outLen);
  return true;
}

// Bias-only (zeroth-order) calibration: assumes the vehicle is stationary on
// level ground with the sensor mounted per convention (X forward, Y lateral,
// Z up), so the TRUE mean reading over the sample window should be exactly
// (0, 0, 1) g. calOffX/Y/Z is simply that expected vector subtracted from the
// measured sample mean (a Monte-Carlo estimate of the true bias, with
// estimator variance decreasing as 1/n over n=200 samples):
//   calOff = mean(raw_samples) - (0, 0, 1)
// and imuReadAccel() later applies it as ax = raw/LSB_PER_G - calOffX, etc.
// This corrects constant sensor bias and small mounting misalignment (a
// fixed tilt reads as a nonzero X/Y offset here), but NOT scale-factor error
// or non-orthogonality between axes -- a full 6-orientation calibration would
// be needed for those, which this firmware does not implement.
void runCalibration() {
  if (demoMode) return;
  // Vehicle must be stationary on level ground! Average 200 samples.
  float sx = 0, sy = 0, sz = 0; int n = 0;
  calOffX = calOffY = calOffZ = 0;
  for (int i = 0; i < 200; i++) {
    float ax, ay, az;
    if (imuReadAccel(ax, ay, az)) { sx += ax; sy += ay; sz += az; n++; }
    delay(5);
  }
  if (n > 100) {
    // X and Y should be 0 at rest (sensor mounted with X forward, Z up)
    calOffX = sx / n;
    calOffY = sy / n;
    calOffZ = sz / n - 1.0f; // Z should read exactly 1 g
    calSave();
    gravX = 0; gravY = 0; gravZ = 1.0f;
  }
}

// NimBLE 2.x callback signature: onWrite takes a NimBLEConnInfo reference
class CmdCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    Serial.println("CMD: " + v);
    
    if (v == "CAL") runCalibration();
    if (v == "REBOOT") ESP.restart();
    if (v == "FACTORY") { configDefaults(cfg.profile); configSave(); }
    if (v == "UNPAIR") {
      // Removes all bonds, e.g. when the light changes owner.
      // The next connection will require the pairing PIN again.
      NimBLEDevice::deleteAllBonds();
      Serial.println("All bonds removed");
    }
    // Format: OTA:ssid:password:http://ip:port/firmware.bin
    if (v.startsWith("OTA:")) {
      int p1 = v.indexOf(':', 4), p2 = v.indexOf(':', p1 + 1);
      if (p1 > 0 && p2 > 0) {
        otaSsid = v.substring(4, p1);
        otaPass = v.substring(p1 + 1, p2);
        otaUrl = v.substring(p2 + 1);
        otaRequested = true;
      }
    }
  }
};

class CfgCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    cfg.profile = (uint8_t)jsonGetF(v, "profile", cfg.profile);
    cfg.thresholdLight = jsonGetF(v, "thLight", cfg.thresholdLight);
    cfg.thresholdHard = jsonGetF(v, "thHard", cfg.thresholdHard);
    cfg.brightness = (uint8_t)jsonGetF(v, "bright", cfg.brightness);
    cfg.filterMs = (uint16_t)jsonGetF(v, "filterMs", cfg.filterMs);
    cfg.holdMs = (uint16_t)jsonGetF(v, "holdMs", cfg.holdMs); // <-- NIEUW
    cfg.sleepMin = (uint16_t)jsonGetF(v, "sleepMin", cfg.sleepMin);
    cfg.alwaysOn = jsonGetB(v, "alwaysOn", cfg.alwaysOn);
    jsonGetS(v, "alias", cfg.alias, sizeof(cfg.alias));
    configSave();
    chConfig->setValue(configJson().c_str());
  }
};

void bleStart() {
  // Unique name per unit: prefix + last two MAC bytes, e.g. "Remlicht-A1B2".
  // This is the permanent "serial number" name; the user-facing alias
  // lives in the Config characteristic and can change freely.
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  
  #if DEV_MODE
  // Dev builds advertise the firmware version too: "Remlicht-A1B2 d0.3.1".
  // Keep the total under ~26 chars or it won't fit the advertisement.
  snprintf(deviceName, sizeof(deviceName), "%s-%02X%02X d%s",
           DEVICE_NAME, mac[4], mac[5], FW_VERSION);
  #else
  snprintf(deviceName, sizeof(deviceName), "%s-%02X%02X",
           DEVICE_NAME, mac[4], mac[5]);
  #endif

  NimBLEDevice::init(deviceName);
  
  // Security: bonding with a passkey known by the owner.
  // In DEV_MODE the write characteristics don't enforce it (fast iteration),
  // but the security stack stays configured so production behaviour is close.
  NimBLEDevice::setSecurityAuth(true, true, true);
  NimBLEDevice::setSecurityPasskey(PAIRING_PIN);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);
  
  NimBLEServer *srv = NimBLEDevice::createServer();
  NimBLEService *svc = srv->createService(UUID_SERVICE);
  
  // Telemetry: open. Anyone nearby may watch the brake values (harmless,
  // and convenient for demos), but cannot change anything.
  chTelemetry = svc->createCharacteristic(UUID_TELEMETRY, NIMBLE_PROPERTY::NOTIFY);
  
  // Config: reading is open, writing per WRITE_PROPS (bonded-only in production).
  chConfig = svc->createCharacteristic(UUID_CONFIG, NIMBLE_PROPERTY::READ | WRITE_PROPS);
  chConfig->setCallbacks(new CfgCallback());
  chConfig->setValue(configJson().c_str());
  
  // Commands: per WRITE_PROPS (bonded-only in production).
  NimBLECharacteristic *chCmd = svc->createCharacteristic(UUID_COMMAND, WRITE_PROPS);
  chCmd->setCallbacks(new CmdCallback());
  
  chDevInfo = svc->createCharacteristic(UUID_DEVINFO, NIMBLE_PROPERTY::READ);
  char info[160];
  snprintf(info, sizeof(info),
           "{\"fw\":\"%s\",\"hw\":\"proto-wroom32\",\"name\":\"%s\",\"dev\":%s,\"demo\":%s,\"gps\"}",
           FW_VERSION, deviceName, DEV_MODE ? "true" : "false", demoMode ? "true" : "false");
  chDevInfo->setValue(info);
  
  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setName(deviceName); // NimBLE 2.x: name must be set explicitly
  adv->addServiceUUID(UUID_SERVICE);
  adv->enableScanResponse(true); // extra room so name + UUID both fit
  adv->start();
  
  Serial.printf("BLE active as '%s': connect with nRF Connect\n", deviceName);
}

// ================== OTA via phone hotspot ==================
void runOta() {
  otaRequested = false;
  fill_solid(leds, NUM_LEDS, CRGB(0, 0, 60)); FastLED.show(); // blue = update mode
  Serial.printf("OTA: connecting to %s ...\n", otaSsid.c_str());
  
  WiFi.begin(otaSsid.c_str(), otaPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);
  
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("OTA: wifi failed");
    WiFi.disconnect(true); return;
  }
  
  Serial.println("OTA: fetching firmware from " + otaUrl);
  WiFiClient client;
  t_httpUpdate_return r = httpUpdate.update(client, otaUrl);
  
  // On success it reboots into the new OTA slot automatically.
  // If the new firmware fails to boot, the bootloader rolls back
  // to the previous slot: the unit can never brick itself.
  if (r != HTTP_UPDATE_OK) Serial.printf("OTA failed: %s\n", httpUpdate.getLastErrorString().c_str());
  
  WiFi.disconnect(true);
}

// ================== Sleep ==================
// v1 skeleton: deep sleep after cfg.sleepMin without motion, wake on INT.
// Requires the IMU any-motion interrupt to be configured on IMU_INT_PIN
// That part follows in phase 2; the wake wiring and this check belong here already.
void checkSleep() {
  if (demoMode || cfg.alwaysOn) return;
  if (millis() - lastMotion < cfg.sleepMin * 60000UL) return;
  
  Serial.println("No motion: entering deep sleep");
  fill_solid(leds, NUM_LEDS, CRGB::Black); FastLED.show();
  
  // TODO phase 2: enable IMU any-motion interrupt and put accel in low-power mode.
  esp_sleep_enable_ext0_wakeup((gpio_num_t)IMU_INT_PIN, 1);
  esp_deep_sleep_start();
}

// ================== Setup & loop ==================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nSmart brake light " FW_VERSION);
  
  #if DEV_MODE
  Serial.println("*** DEV_MODE build: not for release! ***");
  #endif
  
  configLoad();
  calLoad();
  
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(cfg.brightness);
  
  Wire.begin(I2C_SDA, I2C_SCL);
  pinMode(IMU_INT_PIN, INPUT);
  
  if (!imuDetect()) {
    demoMode = true;
    Serial.println("No IMU found: DEMO mode active");
  }
  
  lastMotion = millis();
  bleStart();
  
  // short startup animation: red circle
  for (int i = 0; i < NUM_LEDS; i++) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    leds[i] = CRGB::Red; FastLED.show(); delay(25);
  }
}

uint32_t prevMicros = 0, prevTelemetry = 0;

void loop() {
  uint32_t now = micros();
  float dt = (now - prevMicros) / 1e6f;
  if (dt < 0.01f) return; // ~100 Hz measurement loop
  prevMicros = now;
  
  updateBrakeDetection(dt);
  updateLeds();
  
  // telemetry 10x per second
  if (millis() - prevTelemetry > 100) {
    prevTelemetry = millis();
    char t[200];
    
    #if DEV_MODE
    // Rich dev telemetry: raw accel + gravity estimate per axis + free heap.
    // Flat and still on the desk this should read gx~0, gy~0, gz~1.00 and
    // ax/ay/az should match gx/gy/gz closely (no motion, no braking).
    snprintf(t, sizeof(t),
             "{\"g\":%.3f,\"braking\":%s,\"demo\":%s,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"heap\":%u}",
             brakeG, brakeG > cfg.thresholdLight ? "true" : "false",
             demoMode ? "true" : "false", lastAx, lastAy, lastAz, gravX, gravY, gravZ, ESP.getFreeHeap());
    #else
    snprintf(t, sizeof(t), "{\"g\":%.3f,\"braking\":%s,\"demo\":%s}",
             brakeG, brakeG > cfg.thresholdLight ? "true" : "false", demoMode ? "true" : "false");
    #endif
    
    chTelemetry->setValue(t);
    chTelemetry->notify();
  }
  
  if (otaRequested) runOta();
  checkSleep();
}
