/*
  SMART BRAKE LIGHT - firmware v0.6.0
  Knibbaz, August 2026

  Runs NOW on:   ESP-WROOM-32 + WS2812 LED ring + MPU6050/BMI160
  Runs LATER on: ESP32-C3 + WS2812B strip 144/m + MPU6050/BMI160

  Hardware auto-detect: Tries MPU6050 first, then BMI160, falls back to DEMO mode.
  Profile 0 (Auto):  All LEDs on, brightness scales with brake force.
  Profile 1 (Fiets): LED count (bar) scales with brake force.

  ============================ FILE MAP ============================
  This sketch used to be one 2030-line .ino holding everything from I2C
  register writes to trigonometry to BLE plumbing, with about fifty loose
  globals between them. It is now four host-compilable units plus this file:

    Vec3.h                  a 3-vector and the geometry the brake math needs.
                            Replaces ~15 separate xxxX/xxxY/xxxZ global triples.
    ImuSensor.h/.cpp        the sensor behind an interface. The MPU/BMI register
                            maps are the only Arduino-dependent part.
    Kinematics.h/.cpp       ALL the physics: complementary filter, accel gate,
                            travel-axis learning, mounting lock, brake output.
                            No Arduino, no clock, no flash, no Serial.
    Json.h/.cpp             a strict scanner for flat JSON objects.
    Settings.h/.cpp         the Config struct, its defaults, its VALIDATION,
                            and its JSON encoding.

  WHAT THIS FILE STILL OWNS, and deliberately: the things that are genuinely
  about this board -- pins, NVS, BLE, FastLED, WiFi/OTA, deep sleep -- plus the
  policy decisions the algorithm must not make for itself, above all WHEN to
  write to flash.

  WHY IT MATTERS BEYOND TIDINESS: `make -C test` runs the brake algorithm on a
  laptop against synthetic rides. Every bug in the v0.5.x changelog below was
  found by flashing a device and going for a ride. Most are now expressible as
  a test that runs in a second.

  New in v0.6.0:
    - The refactor above, which is behaviour-preserving except where noted.
    - THE CONFIG WRITE PATH IS VALIDATED. BLE writes went straight into the
      struct and then into flash with no bounds anywhere. thHard <= thLight
      divides by zero in the LED ramp; sleepMin = 0 deep-sleeps the unit into a
      state it cannot be reconfigured out of. See Settings.h.
    - THE JSON BOOLEAN PARSER WAS WRONG. jsonGetB compared the position of
      "true" against the colon + 1, so {"alwaysOn": true} -- one space -- read
      as FALSE. Latent only because the web app emits compact JSON.
    - calOffX/Y/Z is gone. It has been unconditionally zero since v0.5.1, but
      was still loaded from NVS, so a unit flashed with v0.4.0 could restore a
      ruinous stored offset (calOffZ = -2.03) if a recalibration was rejected.
      The stale NVS keys are now actively deleted at boot.
    - The gyro is no longer read when cfg.compFilter is off. It always was
      skipped; the single read() that now fetches both had to be told.

  New in v0.5.2:
    - DYNAMIC ACCEL GATE. The freeze band was a static 0.05-0.12 g, and a car
      braking at 0.08 g sat right inside it: the tilt reference kept being
      pulled toward the brake vector and the signal washed out mid-stop. The
      band is now tied to cfg.thresholdLight, so the reference is fully frozen
      at the moment the first LED comes on, whatever the profile.
    - The mounting-drift limit went from 20 to 45 degrees: a bike on its
      kickstand already leans 15-20 and was unlocking itself.
    - fwdReset() now clears fwdLocked too. Discarding the axis while staying
      locked froze a wrong guess forever, since the learner returns
      immediately when locked -- unrecoverable without a factory reset.
    - The LOCKFWD window now times out without a gyro, instead of leaving the
      unit permanently armed (farm:true) until reboot.
    - Both profiles temporarily render the bar; see updateLeds().

  New in v0.5.1:
  THE DEVICE NO LONGER BRAKES WHILE STANDING STILL. Two sensor errors that
  nothing measured, each individually survivable, together produced a steady
  stream of phantom brake events on a motionless unit (telemetry_20260807_*:
  lx sweeping the full +/-1.03 g at a standstill, brakeG peaking at 0.27 g
  against a 0.08 g threshold).
    - THE GYRO BIAS WAS NEVER MEASURED. runCalibration() was only ever reached
      from the BLE "CAL" command, so a unit nobody had explicitly calibrated
      ran with a zero bias forever. This prototype's raw offset is -17.5 deg/s:
      integrated into the v0.4.0 tilt reference, that walks gravity through a
      full circle every 20 s, and the projection onto the travel axis is a 1 g
      sine wave indistinguishable from braking. Calibration now runs
      automatically at boot when no bias is stored, and verifies the unit was
      actually still (peak-to-peak, not just the mean) before storing anything.
    - THE OPPORTUNISTIC BIAS TRACKER COULD NOT FIRE. The one mechanism that
      could have recovered from the above required the gyro to read under
      3 deg/s on every axis -- it used the corrupted quantity as evidence that
      no correction was needed, so at 17.5 deg/s it was permanently disabled.
      Rest is now judged by the accelerometer instead, which is independent of
      the gyro, and convergence is two-speed so a large residual clears fast.
    - |a| WAS ASSUMED TO BE EXACTLY 1 g AT REST; this part reads 1.037. Both
      gates built on rotation-invariance read that 3.7% as permanent linear
      acceleration. The resting magnitude is now measured, stored, and divided
      out before either comparison.

  New in v0.5.0:
  MOUNTING ORIENTATION NO LONGER MATTERS. v0.4.0 assumed the sensor's X axis
  pointed in the direction of travel and its Z axis pointed up. Mounted any
  other way -- as this prototype was, Z-down with travel along Y -- a 0.3 g
  brake landed on an axis nothing was looking at. The travel axis is now
  learned from riding (or measured once and locked), the tilt reference is
  seeded from the first real sample, and the accelerometer's anti-alias filter
  is configured (it ran wide open at ~220 Hz against a 100 Hz sample loop).

  New in v0.4.0:
  Complementary filter on the tilt reference: the gyro is integrated, and the
  accelerometer only corrects that estimate when it is trustworthy. That is
  what stops a sustained brake from being filtered away.

  New in v0.3.0/v0.3.1:
  DEV_MODE compile flag. Set to 0 for production builds!
    DEV_MODE 1: firmware version in the BLE name, rich telemetry, no pairing
    DEV_MODE 0: clean name, lean telemetry, writes require bonding + PIN

  Required libraries: FastLED, NimBLE-Arduino 2.x
  Partition scheme:   "Minimal SPIFFS (1.9MB APP with OTA)" (mandatory)

  IRAM budget (classic ESP32): build_opt.h next to this sketch sets
  -DFASTLED_ESP32_HAS_RMT=0 and -DFASTLED_ESP32_HAS_CLOCKLESS_SPI=0, and both
  MUST stay there. BLE (libbtdm_app ~33k), FreeRTOS (~15k), libc (~12k) and PHY
  (~9k) nearly fill the 128k iram0_0_seg; with FastLED's default RMT5 backend
  libesp_driver_rmt pushes it over and the link fails with "region
  `iram0_0_seg' overflowed".

  Disabling RMT alone makes FastLED fall back to its SPI+DMA driver, which is
  NOT usable here: ChannelEngineSpi grows an fl::vector every frame until the
  heap is gone. With both flags off FastLED uses ClocklessBlockingGeneric --
  plain bit-banging, no peripheral driver, no per-frame allocation. It drives
  NUM_LEDS with interrupts disabled for ~30us per LED, so the cost scales with
  NUM_LEDS, not with the LEDs/m of the strip. At 12 LEDs that is ~360us per
  frame; re-check only if NUM_LEDS grows past ~40.
*/

#include <Arduino.h>
#include <Wire.h>
#include <FastLED.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPUpdate.h>
#include <esp_mac.h>

#include "Vec3.h"
#include "ImuSensor.h"
#include "Kinematics.h"
#include "Settings.h"
#include "LampLink.h"

// ================== BUILD MODE ==================
#define DEV_MODE 1   // <-- 0 for production builds. Test at least once with 0 before release!

// ================== HARDWARE CONFIG ==================
// WROOM-32 (now): LED_PIN 13, SDA 21, SCL 22, WAKE_PIN 33
// ESP32-C3 (later): LED_PIN 4, SDA 8, SCL 9, WAKE_PIN 3 (GPIO0-5 = wake-capable)
// NOTE: avoid GPIO12 for I2C on the WROOM-32: it is a bootstrap pin and a
// peripheral pulling it high during reset can prevent the board from booting.
// Safe alternatives: 21, 22, 25, 26, 27, 32, 33.
#define LED_PIN       13
#define NUM_LEDS      12
#define I2C_SDA       21
#define I2C_SCL       22
#define IMU_INT_PIN   33 // Shared interrupt pin for waking from sleep (MPU/BMI) Deze doet nu nog niks
#define FW_VERSION    "0.6.0"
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

// ================== Global state ==================
Config           cfg;
Preferences      prefs;
KinematicsEngine engine;
I2cImuSensor     imu;

CRGB     leds[NUM_LEDS];
char     deviceName[32];      // "Remlicht-XXXX" (+ " dX.Y.Z" in dev mode)
bool     demoMode = false;    // true when no IMU was found
uint32_t lastMotion = 0;      // millis() of last significant motion
bool     otaRequested = false;
uint8_t  lampLevel = 0;       // brake level sent to the lamps, 0..255
String   otaSsid, otaPass, otaUrl;
NimBLECharacteristic *chTelemetry, *chConfig, *chDevInfo;

void devInfoPublish();   // forward declaration: the calibration paths below
                         // report their result immediately, and sit above BLE

// The tuning the engine reads, rebuilt from cfg on every use so a BLE config
// write takes effect on the very next sample and there is only ever one copy
// of these values. Note the accel gate is derived from thresholdLight inside
// the engine (v0.5.2), so changing the threshold moves the gate with it.
static inline BrakeTuning currentTuning() {
  BrakeTuning t;
  t.thresholdLight = cfg.thresholdLight;
  t.thresholdHard  = cfg.thresholdHard;
  t.filterMs       = cfg.filterMs;
  t.compFilter     = cfg.compFilter;
  t.freezeMs       = cfg.freezeMs;
  return t;
}

// ================== Settings (NVS) ==================
void configSave();

// Print the settings that are actually in effect. Worth having on every path
// that changes cfg: a stale NVS value that survives a firmware update looks
// exactly like a working unit until it brakes at the wrong threshold.
void configDump(const char *source) {
  Serial.printf("Config (%s):\n", source);
  Serial.printf("  profile   %u (%s)\n", cfg.profile, cfg.profile == 0 ? "auto" : "fiets");
  Serial.printf("  threshold %.3f g light / %.3f g hard\n", cfg.thresholdLight, cfg.thresholdHard);
  Serial.printf("  brightness %u   filter %u ms   hold %u ms\n", cfg.brightness, cfg.filterMs, cfg.holdMs);
  Serial.printf("  sleep %u min   alwaysOn %s\n", cfg.sleepMin, cfg.alwaysOn ? "yes" : "no");
  Serial.printf("  compFilter %s   freeze %u ms\n", cfg.compFilter ? "yes" : "no", cfg.freezeMs);
  Serial.printf("  alias '%s'\n", cfg.alias);
}

void configLoad() {
  prefs.begin("remlicht", true);
  if (!prefs.isKey("prof")) {
    prefs.end();
    configDefaults(cfg, 0); // Standaardprofiel (0=auto). Keep in sync with the
                            // fallback argument to getUChar a few lines below.
    configSave();
    configDump("first boot, defaults written to NVS");
    return;
  }
  // Seed cfg with the profile defaults first, so any key that is missing from
  // NVS (a setting added in a later firmware) falls back to the same value
  // configDefaults() would have given it, instead of a second set of literals
  // that has to be kept in sync by hand.
  configDefaults(cfg, prefs.getUChar("prof", 0));

  String missing;
  #define LOADKEY(key, expr) do { if (prefs.isKey(key)) { expr; } else { missing += " " key; } } while (0)
  LOADKEY("thLight", cfg.thresholdLight = prefs.getFloat("thLight"));
  LOADKEY("thHard",  cfg.thresholdHard  = prefs.getFloat("thHard"));
  LOADKEY("bright",  cfg.brightness     = prefs.getUChar("bright"));
  LOADKEY("filt",    cfg.filterMs       = prefs.getUShort("filt"));
  LOADKEY("holdMs",  cfg.holdMs         = prefs.getUShort("holdMs"));
  LOADKEY("sleep",   cfg.sleepMin       = prefs.getUShort("sleep"));
  LOADKEY("always",  cfg.alwaysOn       = prefs.getBool("always"));
  LOADKEY("comp",    cfg.compFilter     = prefs.getBool("comp"));
  LOADKEY("freeze",  cfg.freezeMs       = prefs.getUShort("freeze"));
  LOADKEY("alias",   prefs.getString("alias", cfg.alias, sizeof(cfg.alias)));
  #undef LOADKEY
  prefs.end();

  // Validate on LOAD, not only on write. A unit that was configured into a bad
  // state by an older firmware (or a partial NVS write) holds that value in
  // flash, and the whole point of the sleepMin floor is that such a unit can no
  // longer be reached over BLE to fix it. Correcting here is what lets it boot
  // back into something reconfigurable.
  if (configValidate(cfg)) {
    Serial.println("  NOTE: stored settings were out of range and have been corrected.");
    configSave();
  }

  configDump("loaded from NVS");
  if (missing.length()) {
    Serial.printf("  NOTE: missing in NVS, using defaults:%s\n", missing.c_str());
  }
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
  prefs.putBool("comp", cfg.compFilter);
  prefs.putUShort("freeze", cfg.freezeMs);
  prefs.putString("alias", cfg.alias);
  prefs.end();
}

// ================== Calibration (NVS) ==================
// Mirror of what is currently in flash, for the write throttling in
// fwdMaybeSave() below.
Vec3     savedFwd = Vec3(1, 0, 0);
uint32_t lastFwdSave = 0;

void calLoad() {
  Calibration c;
  prefs.begin("remcal", true);
  c.gyroBias   = Vec3(prefs.getFloat("gx", 0), prefs.getFloat("gy", 0), prefs.getFloat("gz", 0));
  c.accelScale = prefs.getFloat("as", 1.0f);
  // "has this unit ever measured its gyro bias?" -- an explicit flag, not a
  // test on the stored value, which cannot tell a calibrated-and-genuinely-
  // tiny offset apart from one that was never measured. Units flashed before
  // v0.5.1 have no flag and so recalibrate once at their next boot, which is
  // the right outcome anyway: none of them can have a valid bias.
  c.gyroCalibrated = prefs.getBool("gcal", false);
  c.fwd        = Vec3(prefs.getFloat("fx", 1.0f), prefs.getFloat("fy", 0), prefs.getFloat("fz", 0));
  c.fwdSkew    = prefs.getFloat("fs", 0);
  c.fwdN       = prefs.getUInt("fn", 0);
  c.fwdLocked  = prefs.getBool("flock", false);
  c.lockGravity = Vec3(prefs.getFloat("lgx", 0), prefs.getFloat("lgy", 0), prefs.getFloat("lgz", 0));
  prefs.end();

  // setCalibration() sanitises: a scale factor far from 1 is a wrong
  // full-scale range rather than a scale error, a non-unit fwd silently
  // rescales every brake projection, and a lock with no gravity reference
  // behind it can never be checked for drift.
  engine.setCalibration(c);
  savedFwd = engine.calibration().fwd;

  // The v0.4.0 accelerometer bias keys are actively removed rather than
  // ignored. A stored calOffZ of -2.03 is not merely unused now -- leaving it
  // in flash means any future code that reads "ox"/"oy"/"oz" gets a value that
  // looks plausible and destroys |a| at every attitude but the calibration
  // pose. See the note on Calibration in Kinematics.h.
  prefs.begin("remcal", false);
  if (prefs.isKey("ox")) {
    prefs.remove("ox"); prefs.remove("oy"); prefs.remove("oz");
    Serial.println("Removed obsolete v0.4.0 accelerometer bias from NVS.");
  }
  prefs.end();
}

void calSave() {
  const Calibration &c = engine.calibration();
  prefs.begin("remcal", false);
  prefs.putFloat("gx", c.gyroBias.x); prefs.putFloat("gy", c.gyroBias.y); prefs.putFloat("gz", c.gyroBias.z);
  prefs.putFloat("as", c.accelScale);
  prefs.putBool("gcal", c.gyroCalibrated);
  prefs.putFloat("fx", c.fwd.x); prefs.putFloat("fy", c.fwd.y); prefs.putFloat("fz", c.fwd.z);
  prefs.putFloat("fs", c.fwdSkew);
  prefs.putUInt("fn", c.fwdN);
  prefs.putBool("flock", c.fwdLocked);
  prefs.putFloat("lgx", c.lockGravity.x);
  prefs.putFloat("lgy", c.lockGravity.y);
  prefs.putFloat("lgz", c.lockGravity.z);
  prefs.end();
  savedFwd = c.fwd;
}

// The travel axis is learned continuously but written to flash sparingly: NVS
// endures ~100k erase cycles and this would otherwise run at loop rate. Save
// only when the axis has actually moved appreciably since the last write, and
// never more than once every 10 minutes.
//
// This is exactly the kind of decision the engine deliberately does not make:
// flash wear is not physics, and a test replaying an hour of riding must not
// be pacing itself against a 10-minute timer.
void fwdMaybeSave() {
  const Calibration &c = engine.calibration();
  if (c.fwdLocked) return;      // nothing is changing; nothing to write
  if (millis() - lastFwdSave < 600000UL) return;
  if ((c.fwd - savedFwd).normL1() < 0.10f) return;
  lastFwdSave = millis();

  // Deliberately NOT calSave(): that would also persist the gyro bias, which
  // the opportunistic tracker keeps in RAM only (see the note by that tracker
  // in Kinematics.cpp). A bias picked up while the bike sat on a moving train
  // would otherwise be written to flash and outlive the ride that caused it.
  prefs.begin("remcal", false);
  prefs.putFloat("fx", c.fwd.x); prefs.putFloat("fy", c.fwd.y); prefs.putFloat("fz", c.fwd.z);
  prefs.putFloat("fs", c.fwdSkew);
  prefs.putUInt("fn", c.fwdN);
  prefs.end();
  savedFwd = c.fwd;
}

// Anything the engine decided during update() that needs flash, a log line or
// the app told about it. Draining this in one place is what lets the engine
// stay free of Serial and Preferences.
void drainEngineEvents() {
  const uint8_t ev = engine.takeEvents();
  if (!ev) return;

  if (ev & EV_LOCK_SUCCEEDED) {
    const Vec3 &f = engine.calibration().fwd;
    Serial.printf("Travel axis LOCKED to %.3f %.3f %.3f (%.2f g peak over %.2f s)\n",
                  f.x, f.y, f.z, engine.lastLockPeak(), engine.lastLockDuration());
    Serial.println("NOTE: a single brake places this within roughly 5-40 degrees.");
    Serial.println("A GPS calibration ride is the accurate route -- see telemetry_live.html.");
  }
  if (ev & EV_LOCK_FAILED) {
    Serial.printf("LOCKFWD failed: %s. Not locked.\n", engine.lastMessage());
  }
  if (ev & EV_MOUNTING_DRIFTED) {
    Serial.printf("%s\n", engine.lastMessage());
  }

  if (ev & (EV_LOCK_SUCCEEDED | EV_MOUNTING_DRIFTED)) calSave();
  devInfoPublish();
}

// ================== Calibration pass ==================
// Bias-only static calibration. The sampling loop and its delays live here
// because they are hardware pacing; the arithmetic and the accept/reject
// verdict live in StaticCalibrator, where they can be tested.
//
// Returns false if the unit was moving during the pass, in which case nothing
// is stored: a mean taken over motion is not a bias, and writing one to flash
// makes the device permanently worse in a way no later sample can undo.
bool runCalibration() {
  if (demoMode) return false;

  StaticCalibrator cal;
  cal.begin();
  for (int i = 0; i < 200; i++) {
    ImuSample s;
    if (imu.read(s, true)) cal.add(s);
    delay(5);
  }
  const StaticCalibrator::Result r = cal.finish();

  if (r.rejectedForMotion) {
    Serial.printf("Calibration REJECTED: unit was moving (accel p-p %.3f g, gyro p-p %.1f deg/s).\n",
                  r.accelSpread, r.gyroSpread);
    Serial.println("Put the unit down, hold it still, and retry.");
    return false;
  }

  if (!engine.applyCalibration(r)) {
    Serial.println("Calibration failed: too few samples read from the IMU.");
    return false;
  }

  if (r.scaleOutOfBand) {
    Serial.printf("WARNING: |a| is %.3f g at rest, expected 1.000. That is too\n",
                  r.gravity.norm());
    Serial.println("far off to be a scale error: check that the accelerometer's");
    Serial.println("full-scale range matches what this firmware assumes,");
    Serial.println("and that the unit was still.");
  }
  if (r.haveAccel) {
    Serial.printf("Gravity reference: %.2f %.2f %.2f (accel scale = %.4f g)\n",
                  r.gravity.x, r.gravity.y, r.gravity.z, engine.calibration().accelScale);
  }
  if (r.haveGyro) {
    const Vec3 &b = engine.calibration().gyroBias;
    Serial.printf("Gyro bias: %.2f %.2f %.2f deg/s\n", b.x, b.y, b.z);
  }

  calSave();
  devInfoPublish();
  return true;
}

// ================== LED rendering ==================
// COLOUR IS THE TRUST SIGNAL. Red means "this is a measured brake action, act
// on it". Yellow means "no IMU: whatever this is doing is not a measurement".
// Nothing else in the firmware may light red, so that red never has to be
// second-guessed.
#define COLOR_BRAKE CRGB::Red
#define COLOR_DEMO  CRGB::Yellow

// Time constants of the fade between brake levels.
#define FADE_IN_MS   50.0f
#define FADE_OUT_MS 300.0f

// Fault pattern for "no IMU found", used in production builds where there is
// no demo wave to render. Slow yellow breathing: same "not a measurement"
// colour as demo mode, but an idle pulse rather than brake-shaped output, and
// only two LEDs so a permanently-lit fault state costs no meaningful current.
void renderFault() {
  float phase = (millis() % 2000) / 2000.0f;      // 0.5 Hz
  uint8_t v = (uint8_t)(40 + 60 * (0.5f + 0.5f * sinf(phase * 2 * PI)));
  fill_solid(leds, NUM_LEDS, CRGB::Black);
  leds[0] = CRGB(v, v, 0);
  if (NUM_LEDS > 1) leds[NUM_LEDS / 2] = CRGB(v, v, 0);
  FastLED.setBrightness(cfg.brightness);
  FastLED.show();
}

void updateLeds() {
  // Demo mode renders the synthetic wave in yellow instead of red, so a bench
  // unit is unmistakable from across the room and can never be mistaken for a
  // working brake light.
  const CRGB activeColor = demoMode ? COLOR_DEMO : COLOR_BRAKE;
  const float brakeG = engine.state().brakeG;

  static float holdF = 0;        // Remembers the maximum brake force
  static uint32_t holdTimer = 0; // Keeps track of the time

  #if !DEV_MODE
  // No IMU: show the fault, never the brake signal. In DEV_MODE the demo wave
  // drives the normal rendering path instead, which is the point of demo mode.
  if (demoMode) { lampLevel = 0; renderFault(); return; }
  #endif

  // Piecewise-linear ramp mapping brakeG (in g) onto a dimensionless 0..1
  // display force: 0 at/below thresholdLight, rising linearly to 1 at
  // thresholdHard, clamped at 1 above that.
  // The divisor cannot be zero: configValidate() holds thresholdHard at least
  // CFG_TH_MIN_GAP above thresholdLight on every path that sets either.
  float actualF = 0;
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
  if (actualF >= holdF && actualF > 0) {
    holdF = actualF;
    holdTimer = millis();
  } else if (millis() - holdTimer > cfg.holdMs) {
    holdF = actualF;      // Time is up, let the light drop back to the actual value
    holdTimer = millis(); // Reset so a further decrease gets its own full hold period
  }

  // Fade towards holdF instead of jumping: quick on, so braking is not delayed
  // noticeably, and slow off, so a signal hovering around the threshold does
  // not flicker. Both strips render this same value.
  static float shownF = 0;
  static uint32_t fadedAt = 0;
  const uint32_t nowMs = millis();
  const float tauMs = holdF > shownF ? FADE_IN_MS : FADE_OUT_MS;
  shownF += (holdF - shownF) * min(1.0f, (nowMs - fadedAt) / tauMs);
  fadedAt = nowMs;
  if (holdF == 0 && shownF < 0.02f) shownF = 0;

  lampLevel = (uint8_t)lroundf(shownF * 255);

  // From here on, we use 'holdF' instead of 'f' to render the LEDs
  //
  // TEMPORARY (2026-08-08): beide profielen gebruiken de balk-weergave zodat
  // de remkracht inzichtelijk is tijdens het testen in de auto. De auto-
  // helderheidsmodus was lastiger in één oogopslag te lezen. Terugdraaien
  // zodra de drempels zijn ingeregeld:
  //   profiel 0 (auto) → alle LEDs aan, helderheid schaalt met remkracht.
  //   profiel 1 (fiets) → oplopende balk, aantal LEDs schaalt met remkracht.
  if (shownF > 0) {
    // The last LED of the bar is dimmed by the remainder, so the bar grows
    // smoothly instead of one whole LED at a time.
    const float lit = shownF * NUM_LEDS;
    for (int i = 0; i < NUM_LEDS; i++) {
      CRGB c = activeColor;
      leds[i] = c.nscale8((uint8_t)(255 * constrain(lit - i, 0.0f, 1.0f)));
    }
    FastLED.setBrightness(cfg.brightness);
  } else {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
  }
  FastLED.show();
}

// ================== BLE ==================
// Device info, read once by a client right after connecting. This is the
// contract that lets a tool decide whether the device is worth listening to
// BEFORE it opens a log file: "demo":true means there is no IMU and every
// subsequent telemetry sample is synthetic. It must therefore be valid JSON.
void devInfoPublish() {
  if (!chDevInfo) return;
  const Calibration &c = engine.calibration();

  // Generous, and deliberately so: snprintf TRUNCATES rather than failing, and
  // a truncated document here is invalid JSON that takes the client's
  // pre-flight demo check down with it. Worst case of the format below is
  // ~264 bytes with a full-length name; unlike the 10 Hz telemetry frame there
  // is no MTU ceiling to respect, because this is a read (which falls back to
  // ATT_READ_BLOB for long values), not a notification.
  char info[320];
  snprintf(info, sizeof(info),
           "{\"fw\":\"%s\",\"hw\":\"proto-wroom32\",\"name\":\"%s\",\"dev\":%s,\"demo\":%s,\"imu\":\"%s\","
           // "fwd" is the learned direction of travel in the sensor's own
           // frame and "skew" the evidence behind its sign; together they say
           // whether this unit has worked out how it is mounted yet.
           "\"fwd\":[%.2f,%.2f,%.2f],\"skew\":%.2f,"
           // The calibration state, so a tool can tell "this unit knows its
           // own errors" from "this unit is guessing" before it trusts a
           // recording. gcal false means the gyro bias has never been
           // measured and every tilt-derived number below is suspect.
           "\"gcal\":%s,\"gbias\":[%.1f,%.1f,%.1f],\"ascale\":%.4f,"
           // Mounting state, so the app can run the install procedure and say
           // when a unit has been knocked: locked = the axis is measured and
           // frozen, arming = a LOCKFWD window is open and waiting for a
           // brake, drifted = gravity moved too far from where it was locked
           // and the lock was dropped on its own.
           "\"flock\":%s,\"farm\":%s,\"fdrift\":%s}",
           FW_VERSION, deviceName, DEV_MODE ? "true" : "false",
           demoMode ? "true" : "false",
           demoMode ? "none" : imu.name(),
           c.fwd.x, c.fwd.y, c.fwd.z, c.fwdSkew,
           c.gyroCalibrated ? "true" : "false",
           c.gyroBias.x, c.gyroBias.y, c.gyroBias.z, c.accelScale,
           c.fwdLocked ? "true" : "false",
           engine.lockArmed() ? "true" : "false",
           engine.mountingDrifted() ? "true" : "false");
  chDevInfo->setValue(info);
}

void configPublish() {
  char b[320];
  if (configToJson(cfg, b, sizeof(b)) && chConfig) chConfig->setValue(b);
}

// NimBLE 2.x callback signature: onWrite takes a NimBLEConnInfo reference
class CmdCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    Serial.println("CMD: " + v);

    if (v == "CAL") runCalibration();
    if (v == "SCAN") I2cImuSensor::busScan(I2C_SDA, I2C_SCL);
    if (v == "REBOOT") ESP.restart();
    if (v == "FACTORY") {
      configDefaults(cfg, cfg.profile);
      configSave();
      configPublish();
      configDump("factory reset");
    }
    if (v == "UNPAIR") {
      // Removes all bonds, e.g. when the light changes owner.
      // The next connection will require the pairing PIN again.
      NimBLEDevice::deleteAllBonds();
      Serial.println("All bonds removed");
    }
    // Step two of installing a fixed unit: drive straight, brake once hard,
    // and the axis is measured rather than inferred.
    if (v == "LOCKFWD") {
      engine.armLock();
      Serial.println("LOCKFWD armed: drive straight and brake ONCE, hard.");
      devInfoPublish();
    }
    if (v == "UNLOCKFWD") {
      engine.unlock();
      calSave();
      Serial.println("Travel axis unlocked: learning from riding again.");
      devInfoPublish();
    }

    // Format: FWD x,y,z -- set the direction of travel in the sensor's frame.
    //
    // The axis is normally learned from riding, which is right for a device
    // that ships to someone who will never think about it, but useless in two
    // situations that keep coming up: a bench test never generates the
    // straight-line events the learner needs, and a unit whose axis is 90
    // degrees out measures almost none of the braking that would teach it
    // better. telemetry_analyze.py computes this vector from a ride's GPS
    // speed -- an independent measurement the device itself does not have --
    // and prints exactly this command.
    if (v.startsWith("FWD ")) {
      String a = v.substring(4);
      int c1 = a.indexOf(','), c2 = a.indexOf(',', c1 + 1);
      if (c1 > 0 && c2 > c1) {
        const Vec3 want(a.substring(0, c1).toFloat(),
                        a.substring(c1 + 1, c2).toFloat(),
                        a.substring(c2 + 1).toFloat());
        if (engine.setForward(want)) {
          calSave();
          const Vec3 &f = engine.calibration().fwd;
          Serial.printf("Travel axis set to %.3f %.3f %.3f\n", f.x, f.y, f.z);
          devInfoPublish();
        } else {
          Serial.println("FWD: vector has no length, ignored");
        }
      } else {
        Serial.println("FWD: expected 'FWD x,y,z'");
      }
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
    const std::string v = c->getValue();
    bool clamped = false;

    if (!configApplyJson(cfg, v.c_str(), &clamped)) {
      Serial.println("Config write ignored: not a JSON object.");
      // Echo the unchanged config back, so a client that sent something
      // malformed sees what the device actually holds rather than assuming
      // its write took.
      configPublish();
      return;
    }

    configSave();
    configPublish();
    if (clamped) {
      Serial.println("Config write: one or more values were out of range and were clamped.");
    }
    configDump("BLE write");
  }
};

void bleStart() {
  // Unique name per unit: prefix + last two MAC bytes, e.g. "Remlicht-A1B2".
  // This is the permanent "serial number" name; the user-facing alias
  // lives in the Config characteristic and can change freely.
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);

  #if DEV_MODE
  // Dev builds advertise the firmware version too: "Remlicht-A1B2 d0.6.0".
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

  // Advertise again after the phone goes away. NimBLE 2.x defaults this to
  // FALSE, so without it the very first disconnect ends the unit's radio life
  // until someone power-cycles it: nothing is advertising, so nothing can find
  // it to reconnect. That is invisible on the bench, where you connect once
  // and stay connected, and infuriating on the road, where a phone locking its
  // screen or a car door closing between the two is enough to lose the rest of
  // the session.
  srv->advertiseOnDisconnect(true);

  NimBLEService *svc = srv->createService(UUID_SERVICE);

  // Telemetry: open. Anyone nearby may watch the brake values (harmless,
  // and convenient for demos), but cannot change anything.
  chTelemetry = svc->createCharacteristic(UUID_TELEMETRY, NIMBLE_PROPERTY::NOTIFY);

  // Config: reading is open, writing per WRITE_PROPS (bonded-only in production).
  chConfig = svc->createCharacteristic(UUID_CONFIG, NIMBLE_PROPERTY::READ | WRITE_PROPS);
  chConfig->setCallbacks(new CfgCallback());
  configPublish();

  // Commands: per WRITE_PROPS (bonded-only in production).
  NimBLECharacteristic *chCmd = svc->createCharacteristic(UUID_COMMAND, WRITE_PROPS);
  chCmd->setCallbacks(new CmdCallback());

  chDevInfo = svc->createCharacteristic(UUID_DEVINFO, NIMBLE_PROPERTY::READ);
  devInfoPublish();

  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setName(deviceName); // NimBLE 2.x: name must be set explicitly
  adv->addServiceUUID(UUID_SERVICE);
  adv->enableScanResponse(true); // extra room so name + UUID both fit
  adv->start();

  Serial.printf("BLE active as '%s': connect with nRF Connect\n", deviceName);
}

// ================== OTA via phone hotspot ==================
// A failed OTA leaves the radio on the hotspot's channel or switched off; bring
// the lamp link back.
static void otaDone() {
  WiFi.disconnect(true);
  esp_now_deinit();
  lampLinkBegin();
}

void runOta() {
  otaRequested = false;
  // The update indication is currently BLANK rather than blue, so it does not
  // interfere with the LED hardware test in setup(). Restore CRGB(0, 0, 60)
  // together with that test.
  fill_solid(leds, NUM_LEDS, CRGB(0, 0, 0)); FastLED.show();
  Serial.printf("OTA: connecting to %s ...\n", otaSsid.c_str());

  WiFi.begin(otaSsid.c_str(), otaPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("OTA: wifi failed");
    otaDone(); return;
  }

  Serial.println("OTA: fetching firmware from " + otaUrl);
  WiFiClient client;
  t_httpUpdate_return r = httpUpdate.update(client, otaUrl);

  // On success it reboots into the new OTA slot automatically.
  // If the new firmware fails to boot, the bootloader rolls back
  // to the previous slot: the unit can never brick itself.
  if (r != HTTP_UPDATE_OK) Serial.printf("OTA failed: %s\n", httpUpdate.getLastErrorString().c_str());

  otaDone();
}

// ================== Sleep ==================
// v1 skeleton: deep sleep after cfg.sleepMin without motion, wake on INT.
// Requires the IMU any-motion interrupt to be configured on IMU_INT_PIN.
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

// ================== IMU recovery ==================
// A connector that is loose at boot used to condemn the unit to demo mode
// until someone power-cycled it -- the exact failure that is hardest to
// diagnose in the field, because it looks like the firmware "sometimes"
// misbehaving. Retry the detection every 3 s for as long as no IMU is active.
// The scan is two short I2C reads, so it costs nothing at this interval.
void retryImuDetect() {
  static uint32_t lastTry = 0;
  if (!demoMode) return;
  if (millis() - lastTry < 3000) return;
  lastTry = millis();

  if (imu.detect()) {
    demoMode = false;
    engine.clearOutput();
    engine.reseedGravity();   // reseed from the first sample of the new sensor
    lastMotion = millis();
    // Republish, or a client that connected while the unit was still in demo
    // mode would keep reading a stale "demo":true for the rest of the session.
    devInfoPublish();
    Serial.println("IMU appeared: leaving DEMO mode");
  }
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
  FastLED.setBrightness(20);  // low on purpose: USB power, ignore config

  // -- LED hardware test: R -> G -> B -> rainbow sweep -----------------
  // If the strip stays white through all of this, the data line is not
  // reaching the LEDs (broken wire, wrong pin, or driver timing mismatch).
  #define TEST(ms, r, g, b) \
    fill_solid(leds, NUM_LEDS, CRGB(r, g, b)); FastLED.show(); delay(ms);
  TEST(400, 0, 0, 0);    // off (clears any latch from power-up)
  TEST(500, 255, 0, 0);  // full red
  TEST(500, 0, 255, 0);  // full green
  TEST(500, 0, 0, 255);  // full blue
  // rainbow sweep: hue 0-255 wraps the colour wheel
  for (int hue = 0; hue < 256; hue += 2) {
    fill_solid(leds, NUM_LEDS, CHSV(hue, 255, 255));
    FastLED.show(); delay(10);
  }
  TEST(400, 0, 0, 0);    // off again
  #undef TEST
  FastLED.setBrightness(cfg.brightness);  // restore user setting
  // --------------------------------------------------------------------

  Wire.begin(I2C_SDA, I2C_SCL);
  pinMode(IMU_INT_PIN, INPUT);

  // Give the sensor time to come up, and try more than once.
  //
  // The ESP32 is out of reset and executing within ~300 ms; an MPU6050 needs
  // its own start-up before it will answer, and a module with a regulator and
  // a bulk capacitor takes longer still. Probing once, immediately, therefore
  // loses a race that has nothing to do with wiring -- and the failure is
  // maximally confusing, because the very next thing setup() does is scan the
  // bus, by which point the chip HAS woken and the scan cheerfully reports it
  // as present and supported. That is exactly what a boot log showed: "No IMU
  // found", then the scan listing WHO_AM_I 0x72, then retryImuDetect()
  // succeeding three seconds later.
  //
  // Retrying here rather than leaning on retryImuDetect() matters because the
  // first seconds after power-on are not free: until an IMU is found the unit
  // is in demo mode, and in a production build demo mode renders the fault
  // pattern instead of braking.
  bool found = false;
  for (int attempt = 0; attempt < 10 && !found; attempt++) {
    delay(50);                       // 500 ms total, well past any datasheet
    found = imu.detect();            // start-up time for these parts
  }

  if (!found) {
    demoMode = true;
    Serial.println("*** No IMU found on I2C. DEMO mode active: the 'g' value");
    Serial.println("*** in the telemetry is a SYNTHETIC WAVE, not a measurement,");
    Serial.println("*** and the LEDs run YELLOW instead of red to show it.");
    I2cImuSensor::busScan(I2C_SDA, I2C_SCL);
  } else if (!engine.calibration().gyroCalibrated) {
    // First boot on this unit (or the first after an NVS erase): measure the
    // gyro zero-rate offset now rather than waiting for someone to send the
    // BLE "CAL" command. Running with a zero bias is not a mildly degraded
    // state -- this prototype's raw bias of -17.5 deg/s walks the integrated
    // tilt reference right around the compass every 20 s, firing the brake
    // light at a standstill -- and until v0.5.1 nothing forced the issue.
    // Safe to do unattended because the pass verifies the unit was actually
    // still and stores nothing if it was not; a device powered up mid-ride
    // simply stays uncalibrated and tries again next boot.
    Serial.println("No gyro calibration stored: measuring now, hold the unit STILL.");
    if (!runCalibration()) {
      Serial.println("Auto-calibration did not complete. Send 'CAL' over BLE when");
      Serial.println("the unit is stationary, or it will retry at the next boot.");
    }
  }

  lastMotion = millis();
  bleStart();
  lampLinkBegin();

  // Short startup animation: a running dot, in the same colour the unit will
  // use for braking. Yellow here is your first and earliest warning that this
  // unit found no IMU -- before any telemetry is even connected.
  for (int i = 0; i < NUM_LEDS; i++) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    leds[i] = demoMode ? COLOR_DEMO : COLOR_BRAKE; FastLED.show(); delay(25);
  }
}

uint32_t prevMicros = 0, prevTelemetry = 0;

void loop() {
  uint32_t now = micros();
  float dt = (now - prevMicros) / 1e6f;
  if (dt < 0.01f) return; // ~100 Hz measurement loop
  prevMicros = now;

  const BrakeTuning tuning = currentTuning();

  retryImuDetect();

  if (demoMode) {
    #if DEV_MODE
    engine.updateDemo(dt, tuning);
    #else
    // PRODUCTION: no IMU means no measurement, and a brake light that invents
    // brake events is worse than one that stays dark. updateLeds() renders a
    // fault pattern instead, so the failure is visible without being mistaken
    // for braking.
    engine.clearOutput();
    #endif
  } else {
    ImuSample s;
    // wantGyro follows cfg.compFilter: an accel-only build must not pay ~0.9 ms
    // of I2C per sample for six bytes it will discard.
    if (imu.read(s, cfg.compFilter)) {
      engine.update(s, dt, tuning);
      if (engine.state().moving) lastMotion = millis();
    }
    drainEngineEvents();
    fwdMaybeSave();
  }

  updateLeds();
  lampLinkSend(lampLevel, demoMode);

  // telemetry 10x per second
  // Phase-accurate 10 Hz: advance the deadline by exactly 100 ms rather than
  // restarting it from now. Restarting adds however late this loop iteration
  // was to every subsequent period, so the nominal 10 Hz became a measured
  // 8.3 Hz -- and the loop is not the only thing adding delay, because a
  // notification does not leave until the next BLE connection event. iOS
  // negotiates 30 ms, and the recorded intervals land on multiples of it:
  // 120 ms most of the time, 90 ms often, which is the "sometimes 9, sometimes
  // 10 Hz" you can see by eye. The grid is the phone's to choose, but at least
  // the drift on top of it is ours.
  //
  // Catch-up is capped: after a stall (an OTA, a long I2C retry) an uncapped
  // deadline would fire repeatedly to "make up" samples that no longer
  // describe anything. All comparisons are on unsigned millis() differences,
  // which wrap correctly at the 49-day rollover.
  if (millis() - prevTelemetry >= 100) {
    prevTelemetry += 100;
    if (millis() - prevTelemetry > 500) prevTelemetry = millis();

    const BrakeState &st = engine.state();
    char t[224];

    #if DEV_MODE
    // Rich dev telemetry. SIZE MATTERS HERE: this goes out as one BLE
    // notification, and a notification cannot exceed (ATT_MTU - 3) bytes.
    // macOS CoreBluetooth caps ATT_MTU at 185, so anything over ~182 bytes is
    // silently TRUNCATED and the receiver sees invalid JSON. The worst-case
    // rendering of the format below is 169 bytes; keep it that way when adding
    // fields, and re-measure rather than assuming.
    // That budget is why the gravity vector is not sent as three axes: `lx`
    // is the quantity that actually drives the brake signal, and gravX is
    // recoverable from it as ax - lx. Gyro rates go out as whole deg/s and the
    // heap as KiB for the same reason.
    //
    // Flat and still on the desk this should read ax~0, ay~0, az~1.00,
    // lx~0.00, wx/wy/wz ~0 after calibration, trust ~1.00 and frozen 0.
    // During a real brake: lx goes negative, trust drops toward 0 and frozen
    // counts up in ms.
    // If "demo" is true NONE of the above means anything: no IMU was found and
    // "g" is a synthetic wave, not a measurement.
    snprintf(t, sizeof(t),
             "{\"g\":%.3f,\"braking\":%s,\"demo\":%s,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"lx\":%.2f,"
             "\"wx\":%d,\"wy\":%d,\"wz\":%d,\"gyro\":%s,\"trust\":%.2f,\"frozen\":%u,\"heapk\":%u}",
             st.brakeG, st.brakeG > cfg.thresholdLight ? "true" : "false",
             demoMode ? "true" : "false",
             st.accel.x, st.accel.y, st.accel.z, st.lx,
             (int)st.gyro.x, (int)st.gyro.y, (int)st.gyro.z,
             st.gyroOk ? "true" : "false", st.accelTrust,
             (unsigned)min(st.frozenMs, (uint32_t)65535),
             (unsigned)(ESP.getFreeHeap() / 1024));

    // The learned travel axis is a calibration quantity, not a measurement: it
    // moves on a minutes-long time constant, so it goes in the (read-on-demand)
    // device-info characteristic rather than costing 39 bytes in every one of
    // these 10 Hz notifications -- which would have pushed the worst case to
    // 208 bytes, past the 182-byte ceiling above, and silently truncated the
    // JSON for every client. Refreshed here so a client that reads it mid-ride
    // sees the current estimate rather than the one from connection time.
    devInfoPublish();
    #else
    snprintf(t, sizeof(t), "{\"g\":%.3f,\"braking\":%s,\"demo\":%s}",
             st.brakeG, st.brakeG > cfg.thresholdLight ? "true" : "false",
             demoMode ? "true" : "false");
    #endif

    chTelemetry->setValue(t);
    chTelemetry->notify();
  }

  if (otaRequested) runOta();
  checkSleep();
}
