/*
  SMART BRAKE LIGHT - firmware v0.5.1
  Knibbaz, August 2026

  Runs NOW on:   ESP-WROOM-32 + WS2812 LED ring + MPU6050/BMI160
  Runs LATER on: ESP32-C3 + WS2812B strip 144/m + MPU6050/BMI160

  Hardware auto-detect: Tries MPU6050 first, then BMI160, falls back to DEMO mode.
  Profile 0 (Auto):  All LEDs on, brightness scales with brake force.
  Profile 1 (Fiets): LED count (bar) scales with brake force.

  New in v0.5.1:
  THE DEVICE NO LONGER BRAKES WHILE STANDING STILL. Two sensor errors that
  nothing measured, each individually survivable, together produced a steady
  stream of phantom brake events on a motionless unit (telemetry_20260807_*:
  lx sweeping the full +/-1.03 g at a standstill, brakeG peaking at 0.27 g
  against a 0.08 g threshold).
    - THE GYRO BIAS WAS NEVER MEASURED. runCalibration() was only ever reached
      from the BLE "CAL" command, so a unit nobody had explicitly calibrated
      ran with gyrOff = 0 forever. This prototype's raw offset is -17.5 deg/s:
      integrated into the v0.4.0 tilt reference, that walks gravity through a
      full circle every 20 s, and the projection onto the travel axis is a 1 g
      sine wave indistinguishable from braking. Calibration now runs
      automatically at boot when no bias is stored, and verifies the unit was
      actually still (peak-to-peak, not just the mean) before storing anything.
    - THE OPPORTUNISTIC BIAS TRACKER COULD NOT FIRE. The one mechanism that
      could have recovered from the above required the gyro to read under
      3 deg/s on every axis -- it used the corrupted quantity as evidence that
      no correction was needed, so at 17.5 deg/s it was permanently disabled.
      Rest is now judged by the accelerometer instead (gravity at 1 g AND not
      moving in the sensor frame), which is independent of the gyro, and
      convergence is two-speed so a large residual clears in seconds.
    - |a| WAS ASSUMED TO BE EXACTLY 1 g AT REST; this part reads 1.037. Both
      gates built on rotation-invariance read that 3.7% as permanent linear
      acceleration: the tilt-rejection gate credited a standing device with up
      to 0.27 g of "confirmed" brake force, and the accel-trust gate saw
      0.27 g of phantom motion and never opened (trust 0.00, frozen counting
      up forever in the recordings). The resting magnitude is now measured --
      the one accelerometer error a single static pose CAN separate -- stored,
      and divided out before either comparison.

  New in v0.5.0:
  MOUNTING ORIENTATION NO LONGER MATTERS. v0.4.0 assumed the sensor's X axis
  pointed in the direction of travel and its Z axis pointed up. Mounted any
  other way -- as it turned out this prototype was, Z-down with travel along Y
  -- a 0.3 g brake landed on an axis nothing was looking at, and the device
  measured 0.06 g of it: below the threshold at which the light comes on.
  Three separate things carried that assumption, all now removed:
    - the brake projection, which read ax outright. It now projects onto a
      travel axis learned from riding and persisted (see updateTravelAxis).
    - the tilt reference, which was seeded at +Z and left to walk to wherever
      gravity actually was. It is now seeded from the first real sample.
    - the calibration, which charged the difference between the reading and an
      assumed (0,0,+1) to "accelerometer bias". Mounted Z-down that produced
      calOffZ = -2.03, which reads correctly at rest and destroys |a| at every
      other attitude, taking the tilt-rejection gate down with it. A single
      static pose cannot separate bias from gravity, so it no longer tries.
  Also: the accelerometer's anti-alias filter is now configured (it ran wide
  open at ~220 Hz against a 100 Hz sample loop), and WHO_AM_I 0x72 (MPU6880)
  is accepted.

  New in v0.4.0:
  Complementary filter on the tilt (gravity) reference. The gyro is now
  actually read and integrated; the accelerometer only corrects that estimate
  when it is trustworthy. The correction weight is accel-gated: as soon as the
  specific-force magnitude departs from 1 g there is real linear acceleration
  in play, so the accel correction is faded out and the tilt reference is
  effectively frozen on the gyro alone. That is what stops a sustained brake
  from being filtered away. Gyro drift means the freeze cannot last forever,
  so the gate leaks back open after cfg.freezeMs (see updateBrakeDetection).

  New in v0.3.0/v0.3.1:
  DEV_MODE compile flag. Set to 0 for production builds!
    DEV_MODE 1: firmware version in the BLE name ("Remlicht-A1B2 d0.5.0"),
                rich telemetry (raw gravity estimate, free heap),
                no pairing required for writes (fast iteration)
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
  heap is gone ("FASTLED ASSERT FAILED: allocation failed in grow_to"). With
  both flags off FastLED uses ClocklessBlockingGeneric -- plain bit-banging,
  no peripheral driver, no per-frame allocation. It drives NUM_LEDS with
  interrupts disabled for ~30us per LED (24 bits x 1.25us), so the cost scales
  with NUM_LEDS, not with the LEDs/m of the strip. At 12 LEDs that is ~360us
  per frame; re-check only if NUM_LEDS grows past ~40.

  Headroom after this is ~2.3k of IRAM. The next lever if it overflows again
  is dropping the WiFi/HTTPUpdate OTA path (~5k of IRAM).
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
#define FW_VERSION    "0.5.2"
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
  bool     compFilter;      // use gyro + complementary filter for the tilt reference
  uint16_t freezeMs;        // max time the tilt reference may run on gyro alone
  char     alias[24];       // user-facing display name, shown by the app
};

Config cfg;
Preferences prefs;
void configSave();      // forward declaration
void devInfoPublish();  // idem: het vergrendelmechaniek hieronder meldt zijn
                        // resultaat meteen, en staat boven de BLE-code

void configDefaults(uint8_t profile) {
  cfg.profile = profile;
  if (profile == 0) { 
    // Auto profile defaults
    cfg.thresholdLight = 0.08f; 
    cfg.thresholdHard = 0.15f; 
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
  cfg.compFilter = true; // gyro-backed tilt reference; falls back automatically without a gyro
  cfg.freezeMs = 8000;   // 8 s of gyro-only tilt tracking before the accel is let back in
  strlcpy(cfg.alias, "", sizeof(cfg.alias));
}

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
    configDefaults(0); // Standaardprofiel (0=auto). Keep in sync with the
                       // fallback argument to getUChar a few lines below.
    configSave();
    configDump("first boot, defaults written to NVS");
    return;
  }
  // Seed cfg with the profile defaults first, so any key that is missing from
  // NVS (a setting added in a later firmware) falls back to the same value
  // configDefaults() would have given it, instead of a second set of literals
  // that has to be kept in sync by hand.
  configDefaults(prefs.getUChar("prof", 0));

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

// Calibration offsets, stored separately.
// calOff* is the accelerometer bias in g; gyrOff* is the gyro zero-rate offset
// in deg/s. The gyro one matters more than it looks: an uncorrected bias of
// b deg/s tilts the integrated reference by b*t degrees, which after t seconds
// of frozen (gyro-only) tracking leaks sin(b*t) g straight into the brake
// signal. A typical uncalibrated MPU6050 sits at 1-5 deg/s.
float calOffX = 0, calOffY = 0, calOffZ = 0;
float gyrOffX = 0, gyrOffY = 0, gyrOffZ = 0;

// ---- Accelerometer scale factor ----
// What this part actually reads for |a| when it is standing still, in the same
// units as ax/ay/az. It ought to be 1.000 g; the prototype reads 1.037, a 3.7%
// error well inside the MPU6050's spec.
// A single static pose cannot separate the per-axis BIAS from gravity (see the
// note in runCalibration), but it CAN measure this, because the magnitude of a
// vector is rotation-invariant: whatever attitude the module is in at rest,
// |a| is one number that must equal 1 g, and anything else is the part's own
// scale error.
// It matters far more than 3.7% suggests, because two gates in
// updateBrakeDetection are built on |a| being EXACTLY 1 for a pure rotation --
// they read every deviation as evidence of real linear acceleration. At 1.037
// the tilt-rejection gate credited a standing-still device with up to 0.27 g
// of brake force (peaking where 0.5*lx^2 = 0.037), and the accel-trust gate saw
// a permanent sqrt(2*0.037) = 0.27 g of phantom motion and never opened. Both
// now divide by this before comparing to 1.
// Persisted: it is a property of the silicon, not of the ride.
float accelScale = 1.0f;

// True once a gyro zero-rate offset has actually been measured on this unit
// (i.e. NVS holds one). Drives the automatic boot calibration in setup():
// running with gyrOff = 0 is not a slightly-degraded state but a broken one --
// this prototype's raw bias is -17.5 deg/s, which rotates the integrated tilt
// reference through a full circle every 20 s and manufactures a brake event
// on every pass. Until v0.5.1 the only way to measure it was the BLE "CAL"
// command, so a unit that was never explicitly calibrated ran like that
// forever.
bool gyroCalibrated = false;

// ---- Learned direction of travel (unit vector in the sensor's own frame) ----
// v0.5.0 no longer assumes the sensor's X axis points forward. fwd* is learned
// from riding and persisted, so the module may be mounted in any orientation.
// The default (1,0,0) reproduces the old X-forward convention exactly, so a
// device that has never learned anything behaves as it did in v0.4.0.
// fwdSkew is the running third moment of the along-travel acceleration; its
// SIGN is what resolves forward from backward (see updateTravelAxis).
float fwdX = 1.0f, fwdY = 0, fwdZ = 0;
float fwdSkew = 0;

// ---- Locked mounting ----
// A unit bolted to a bike does not move again, so where it hangs is something
// to establish ONCE rather than to keep re-deriving from every ride. With this
// set, updateTravelAxis() stops entirely and the axis is simply what the
// install procedure measured.
//
// The gain is larger than "one less thing running". The learner resolves which
// way round its axis points from the third moment of the longitudinal
// acceleration -- "the heavy tail is where the hard events are, and hard events
// are braking". That holds for a cyclist braking at 0.5 g and pulling away at
// 0.1. Measured over three real car drives it does not: braking and
// accelerating came out at -0.082 g against +0.080 g, the third moment reached
// 0.02 against the 0.05 it needs to commit, and the axis kept whichever sign it
// started with -- backwards, firing the brake light on 8 of 9 accelerations.
// Locking takes that whole inference out of the path that decides which way the
// vehicle is going. The code stays for the unlocked case; it just no longer
// gets a vote.
//
// Stored with fwd rather than in cfg, deliberately: it describes the mounting,
// it has to be written in the same operation as fwd (a lock flag that survived
// a half-written axis would be worse than no lock at all), and cfg lives in a
// different NVS namespace with its own save.
bool  fwdLocked = false;
// Gravity in the sensor frame at the moment of locking, as the evidence that
// the module still hangs the way it did. Unit vector.
float lockGravX = 0, lockGravY = 0, lockGravZ = 0;
bool lockDrifted = false;   // surfaced in devinfo so the app can say so
// Count of learning events behind the current estimate. Drives the adaptive
// gain in updateTravelAxis: a fresh estimate must move fast (or the first ride
// spends half an hour with the brake light on the wrong axis), a settled one
// must move slowly (or a single odd ride can undo months of evidence).
// Persisted, so a device that already knows its mounting does not drop back
// into fast-learning mode at every power-up.
uint32_t fwdN = 0;

// Mirror of what is currently in flash, for the write throttling in
// fwdMaybeSave() below. Declared here because calLoad() seeds it.
float savedFwdX = 1.0f, savedFwdY = 0, savedFwdZ = 0;
uint32_t lastFwdSave = 0;

void calLoad() {
  prefs.begin("remcal", true);
  calOffX = prefs.getFloat("ox", 0); calOffY = prefs.getFloat("oy", 0); calOffZ = prefs.getFloat("oz", 0);
  gyrOffX = prefs.getFloat("gx", 0); gyrOffY = prefs.getFloat("gy", 0); gyrOffZ = prefs.getFloat("gz", 0);
  fwdX = prefs.getFloat("fx", 1.0f); fwdY = prefs.getFloat("fy", 0); fwdZ = prefs.getFloat("fz", 0);
  fwdSkew = prefs.getFloat("fs", 0);
  fwdN = prefs.getUInt("fn", 0);
  fwdLocked = prefs.getBool("flock", false);
  lockGravX = prefs.getFloat("lgx", 0);
  lockGravY = prefs.getFloat("lgy", 0);
  lockGravZ = prefs.getFloat("lgz", 0);
  accelScale = prefs.getFloat("as", 1.0f);
  // "has this unit ever measured its gyro bias?" -- an explicit flag, not a
  // test on the stored value, which cannot tell a calibrated-and-genuinely-
  // tiny offset apart from one that was never measured. Units flashed before
  // v0.5.1 have no flag and so recalibrate once at their next boot, which is
  // the right outcome anyway: none of them can have a valid bias, since the
  // only way to measure one was a "CAL" command the gyro data says was never
  // sent.
  gyroCalibrated = prefs.getBool("gcal", false);
  prefs.end();
  // A scale factor this far from 1 is not a scale factor -- it is a wrong
  // full-scale range or a corrupt read. Ignore it rather than let it distort
  // both gates; the boot calibration will measure a fresh one.
  if (!(accelScale > 0.8f && accelScale < 1.25f)) accelScale = 1.0f;
  // Baseline for the write-throttling below: what is already in flash.
  savedFwdX = fwdX; savedFwdY = fwdY; savedFwdZ = fwdZ;
}
void calSave() {
  prefs.begin("remcal", false);
  prefs.putFloat("ox", calOffX); prefs.putFloat("oy", calOffY); prefs.putFloat("oz", calOffZ);
  prefs.putFloat("gx", gyrOffX); prefs.putFloat("gy", gyrOffY); prefs.putFloat("gz", gyrOffZ);
  prefs.putFloat("as", accelScale);
  prefs.putBool("gcal", gyroCalibrated);
  prefs.putFloat("fx", fwdX); prefs.putFloat("fy", fwdY); prefs.putFloat("fz", fwdZ);
  prefs.putFloat("fs", fwdSkew);
  prefs.putUInt("fn", fwdN);
  prefs.putBool("flock", fwdLocked);
  prefs.putFloat("lgx", lockGravX); prefs.putFloat("lgy", lockGravY); prefs.putFloat("lgz", lockGravZ);
  prefs.end();
}

// The travel axis is learned continuously but written to flash sparingly: NVS
// endures ~100k erase cycles and this would otherwise run at loop rate. Save
// only when the axis has actually moved appreciably since the last write, and
// never more than once every 10 minutes.
void fwdMaybeSave() {
  if (fwdLocked) return;      // nothing is changing; nothing to write
  if (millis() - lastFwdSave < 600000UL) return;
  float d = fabsf(fwdX - savedFwdX) + fabsf(fwdY - savedFwdY) + fabsf(fwdZ - savedFwdZ);
  if (d < 0.10f) return;
  savedFwdX = fwdX; savedFwdY = fwdY; savedFwdZ = fwdZ;
  lastFwdSave = millis();

  // Deliberately NOT calSave(): that would also persist gyrOff*, which the
  // opportunistic bias tracker keeps deliberately in RAM only (see the note by
  // that tracker). A bias picked up while the bike sat on a moving train would
  // otherwise be written to flash and outlive the ride that caused it.
  prefs.begin("remcal", false);
  prefs.putFloat("fx", fwdX); prefs.putFloat("fy", fwdY); prefs.putFloat("fz", fwdZ);
  prefs.putFloat("fs", fwdSkew);
  prefs.putUInt("fn", fwdN);
  prefs.end();
}

// ================== Global state ==================
CRGB leds[NUM_LEDS];
char deviceName[32];   // "Remlicht-XXXX" (+ " dX.Y.Z" in dev mode)
bool demoMode = false; // true when no IMU was found
float brakeG = 0;                           // current filtered brake force in g
float gravX = 0, gravY = 0, gravZ = 1.0f;   // low-pass estimate of gravity
// The tilt reference used to start at +Z and rely on the accel EMA to walk it
// to wherever gravity actually was. Mounted Z-down that start is 180 degrees
// wrong, and the walk runs straight through the accel gate, which reads the
// resulting huge lin as "hard braking" and freezes the reference mid-flight.
// Seeding from the first real sample removes the transient entirely.
bool gravSeeded = false;
float lastAx = 0, lastAy = 0, lastAz = 1.0f; // most recent raw (calibrated) accel sample, for telemetry
float lastGx = 0, lastGy = 0, lastGz = 0;   // most recent gyro sample in deg/s, for telemetry
float lastLx = 0;            // most recent lx = ax - gravX, for telemetry
bool  gyroOk = false;        // true once a gyro has been found and read successfully
float accelTrust = 1.0f;     // 0..1 gate: how much the accel may correct the tilt reference
uint32_t frozenSince = 0;    // millis() when the gate first closed (0 = not frozen)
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
#define MPU_ADDR_ALT 0x69   // same part with AD0 tied high
#define MPU_REG_PWR_MGMT_1 0x6B
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_GYRO_CONFIG 0x1B
#define MPU_REG_GYRO_XOUT_H 0x43
#define MPU_REG_WHO_AM_I 0x75
#define MPU_REG_CONFIG 0x1A         // DLPF_CFG (gyro on all parts, accel on 6050)
#define MPU_REG_ACCEL_CONFIG2 0x1D  // A_DLPF_CFG -- MPU6500-family ONLY, see below
#define MPU_LSB_PER_G 16384.0f

// Gyro full-scale range: both chips are configured to +/-1000 deg/s below, so
// they share one scale factor, LSB_PER_DPS = 32768 / 1000 = 32.768 (the
// datasheets round this to 32.8). +/-1000 is chosen over the MPU's +/-250
// power-on default because a rider snapping their head around on a helmet
// mount clears 250 deg/s easily, and a saturated gyro corrupts the integrated
// tilt reference exactly when it is being trusted most.
#define GYRO_LSB_PER_DPS 32.8f
#define DEG_TO_RAD_F 0.017453293f

// -- BMI160 Registers --
// bmiInit() explicitly sets ACC_RANGE = 0x05, which per the BMI160 datasheet
// selects the +/-4g range, so here: LSB_PER_G = 32768 / 4 = 8192.
#define BMI160_ADDR1  0x68
#define BMI160_ADDR2  0x69
#define REG_CHIPID    0x00     // should read 0xD1
#define REG_DATA_GYR  0x0C     // 6 bytes: X L/H, Y L/H, Z L/H
#define REG_DATA_ACC  0x12     // 6 bytes: X L/H, Y L/H, Z L/H
#define REG_CMD       0x7E
#define REG_ACC_RANGE 0x41
#define REG_GYR_RANGE 0x43
#define REG_ACC_CONF  0x40     // acc_us | acc_bwp[6:4] | acc_odr[3:0]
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

// WHO_AM_I values accepted as "InvenSense part with the MPU6050 register map".
// The MPU6500/9250/9255 are pin- and register-compatible with the MPU6050 for
// everything this firmware touches (PWR_MGMT_1 0x6B, GYRO_CONFIG 0x1B,
// ACCEL_XOUT_H 0x3B, GYRO_XOUT_H 0x43) and share its scale-factor encoding, so
// driving them through this same code path is correct, not a workaround.
// This matters in practice: a large share of modules sold as "MPU6050" are
// MPU6500/6880/9250 dies that report 0x70/0x71/0x72/0x73. Rejecting those on ID
// alone dropped a perfectly good sensor straight into demo mode.
static bool mpuWhoAmIKnown(uint8_t who) {
  return who == 0x68     // MPU6050
      || who == 0x70     // MPU6500
      || who == 0x71     // MPU9250
      || who == 0x72     // MPU6880
      || who == 0x73;    // MPU9255
}

bool mpuInit() {
  // Probe BOTH addresses: AD0 low = 0x68, AD0 high = 0x69. Modules that pull
  // AD0 high, or leave it floating near VCC, sit at 0x69 -- previously
  // invisible here even though bmiInit() has always checked both.
  for (uint8_t adr : {MPU_ADDR, MPU_ADDR_ALT}) {
    // A BMI160 can also sit at these addresses, so a bare ACK isn't enough to
    // identify the chip -- check WHO_AM_I or a BMI160 gets misdetected as an
    // MPU and read through the wrong register map (garbage brakeG readings).
    uint8_t who = 0;
    if (!i2cRead(adr, MPU_REG_WHO_AM_I, &who, 1)) continue;
    if (!mpuWhoAmIKnown(who)) continue;

    // Wake the device (clears SLEEP, selects the internal oscillator)
    if (!i2cWrite(adr, MPU_REG_PWR_MGMT_1, 0x00)) continue;

    // GYRO_CONFIG: FS_SEL = 2 (bits 4:3 = 0b10) selects +/-1000 deg/s.
    // Bits 1:0 (FCHOICE_B) stay 00, which is what leaves the DLPF below in
    // circuit on the MPU6500-family parts; setting them would bypass it.
    i2cWrite(adr, MPU_REG_GYRO_CONFIG, 0x10);

    // ---- Anti-alias filtering ----
    // Out of reset these parts run their widest bandwidth (~250 Hz gyro,
    // ~220 Hz accel) while the main loop samples at ~100 Hz. Everything above
    // the 50 Hz Nyquist limit -- road buzz, drivetrain, motor whine -- folds
    // back into the passband as broadband noise indistinguishable from real
    // acceleration, and no amount of downstream low-pass can undo that once
    // it has aliased. DLPF_CFG = 3 puts both channels near 42 Hz, safely
    // under Nyquist, at a cost of ~5 ms group delay (negligible next to the
    // cfg.filterMs EMA that follows).
    i2cWrite(adr, MPU_REG_CONFIG, 0x03);

    // On the MPU6050, DLPF_CFG above governs the accelerometer as well and
    // register 0x1D is FF_THR (free-fall threshold) -- writing an A_DLPF_CFG
    // there would arm an unrelated feature. The MPU6500/6880/9250/9255 moved
    // the accel filter into its own ACCEL_CONFIG2, which still defaults wide
    // open, so it must be set separately. Hence the gate on WHO_AM_I: same
    // register map for everything else, but not for this one.
    if (who != 0x68) i2cWrite(adr, MPU_REG_ACCEL_CONFIG2, 0x03);

    Serial.printf("MPU-family IMU at 0x%02X (WHO_AM_I 0x%02X)\n", adr, who);
    imuAddr = adr;
    return true;
  }
  return false;
}

bool bmiInit() {
  for (uint8_t adr : {BMI160_ADDR1, BMI160_ADDR2}) {
    uint8_t id = 0;
    if (i2cRead(adr, REG_CHIPID, &id, 1) && id == 0xD1) {
      i2cWrite(adr, REG_CMD, 0xB6); delay(60); // Soft reset
      i2cWrite(adr, REG_CMD, 0x11); delay(5);  // Accel normal
      i2cWrite(adr, REG_CMD, 0x15); delay(80); // Gyro normal
      i2cWrite(adr, REG_ACC_RANGE, 0x05);      // ACC_RANGE_4G (+/-4g is plenty)
      i2cWrite(adr, REG_GYR_RANGE, 0x01);      // GYR_RANGE 0x01 = +/-1000 deg/s
      // ACC_CONF = 0x28: acc_bwp = 0b010 (normal filter) + acc_odr = 0x8
      // (100 Hz), giving ~40 Hz bandwidth -- already under the 50 Hz Nyquist
      // limit of the ~100 Hz read loop, so no aliasing fix is needed here.
      // This is the post-reset default; written explicitly so the choice is
      // deliberate and survives anyone raising the ODR later (a higher ODR
      // widens the filter with it and would reintroduce the problem).
      i2cWrite(adr, REG_ACC_CONF, 0x28);
      Serial.printf("BMI160 found at 0x%02X\n", adr);
      imuAddr = adr;
      return true;
    }
  }
  return false;
}

// Prints every device that ACKs on the I2C bus, plus the two ID registers that
// distinguish the parts this firmware knows. Runs on the real bus, with the
// real pins and clock the firmware itself uses -- which a separate scanner
// sketch cannot tell you, because it proves nothing about THIS build's wiring.
// The distinction it buys you: an empty bus is a wiring or power fault, while
// an ACK with an unexpected ID is a chip this firmware does not yet accept.
void i2cBusScan() {
  Serial.printf("I2C scan on SDA=%d SCL=%d:\n", I2C_SDA, I2C_SCL);
  int found = 0;
  for (uint8_t adr = 0x08; adr < 0x78; adr++) {
    Wire.beginTransmission(adr);
    if (Wire.endTransmission() != 0) continue;
    found++;

    uint8_t who = 0, chip = 0;
    bool haveWho  = i2cRead(adr, MPU_REG_WHO_AM_I, &who, 1);
    bool haveChip = i2cRead(adr, REG_CHIPID, &chip, 1);

    const char *hint = "unknown device";
    if (haveWho && mpuWhoAmIKnown(who))  hint = "MPU6050-compatible (supported)";
    else if (haveChip && chip == 0xD1)   hint = "BMI160 (supported)";
    else if (haveWho && who == 0xEA)     hint = "ICM-20948 -- different register map, NOT supported";
    else if (haveChip && chip == 0x8A)   hint = "BMI270 -- different register map, NOT supported";

    Serial.printf("  0x%02X  WHO_AM_I(0x75)=0x%02X  CHIPID(0x00)=0x%02X  -> %s\n",
                  adr, haveWho ? who : 0xFF, haveChip ? chip : 0xFF, hint);
  }
  if (found == 0) {
    Serial.println("  NOTHING ACKED. The bus is dead, not the sensor:");
    Serial.println("   - check SDA/SCL are not swapped, and that GND is shared");
    Serial.println("   - check the module has power (measure VCC at the module)");
    Serial.println("   - a GY-521 breakout needs 5V on VCC; 3V3 into its regulator is marginal");
    Serial.println("   - without the module's own pull-ups, add 4k7 from SDA and SCL to 3V3");
  }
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

// Reads angular rate in deg/s, bias-corrected. Returns false on I2C error or
// when no gyro-capable IMU is active. Axis convention follows the accel: the
// rates are about the same X (forward) / Y (lateral) / Z (up) body axes, and
// both chips use a right-handed positive-rotation sense.
bool imuReadGyro(float &gx, float &gy, float &gz) {
  uint8_t b[6];
  if (activeImu == IMU_MPU6050) {
    if (!i2cRead(imuAddr, MPU_REG_GYRO_XOUT_H, b, 6)) return false;
    gx = (int16_t)(b[0] << 8 | b[1]) / GYRO_LSB_PER_DPS - gyrOffX;
    gy = (int16_t)(b[2] << 8 | b[3]) / GYRO_LSB_PER_DPS - gyrOffY;
    gz = (int16_t)(b[4] << 8 | b[5]) / GYRO_LSB_PER_DPS - gyrOffZ;
    return true;
  }
  else if (activeImu == IMU_BMI160) {
    if (!i2cRead(imuAddr, REG_DATA_GYR, b, 6)) return false;
    gx = (int16_t)(b[1] << 8 | b[0]) / GYRO_LSB_PER_DPS - gyrOffX;
    gy = (int16_t)(b[3] << 8 | b[2]) / GYRO_LSB_PER_DPS - gyrOffY;
    gz = (int16_t)(b[5] << 8 | b[4]) / GYRO_LSB_PER_DPS - gyrOffZ;
    return true;
  }
  return false;
}

// ================== Brake detection ==================
// Mounting convention v2 (v0.5.0): none. The module may be mounted in any
// orientation. Gravity gives the vertical, the travel axis within the
// remaining horizontal plane is learned from riding (see updateTravelAxis),
// and both are expressed in the sensor's own frame.
// Gravity is tracked with a complementary filter and subtracted from the
// measurement. Standing still on a slope gives NO brake signal. Fast tilts of
// the housing are additionally rejected via a total-magnitude check (see
// below) since gravity tracking alone lags behind a quick reorientation.
//
// ---- Accel-gate thresholds (dynamic, per the active profile) ----
// The gate freezes the tilt reference when linear acceleration is detected,
// so a sustained brake is not filtered away as "the new gravity direction".
// The key invariant: gateHi MUST NOT exceed thresholdLight. If it does, a
// gentle brake (0.08-0.10 g in a car) sits inside the gate's transition
// band -- the reference is still being pulled toward the brake vector -- and
// the signal washes out halfway through the stop. Tying gateHi to the
// threshold guarantees the reference is fully frozen at the moment the
// first LED comes on, regardless of which profile is active.
// gateLo is half the threshold, clamped above the ~0.02 g noise floor of
// these parts, so the gate does not chatter at rest.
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
// ================== Travel-axis learning ==================
// The problem this solves: braking is deceleration ALONG THE DIRECTION OF
// TRAVEL, and nothing in an accelerometer reading says which body-frame axis
// that is. v0.4.0 answered it by decree ("X points forward"). Mounted any
// other way, a 0.3 g brake landed on an axis nobody was looking at.
//
// Gravity already gives us one axis for free: the tilt reference grav is the
// vertical, so travel must lie in the plane perpendicular to it. That leaves a
// direction within that plane, which is learned in two separate parts:
//
//   AXIS (which line): braking and accelerating both act along the travel
//   line, cornering acts across it. Feed each horizontal acceleration event
//   into a power iteration -- with its sign folded away, so a brake and a
//   launch reinforce the same line rather than cancelling -- and the estimate
//   converges on the direction carrying the most longitudinal energy.
//
//   SIGN (which way along it): this is the part that cannot be had from the
//   accelerometer's geometry at all, because +fwd and -fwd fit the data
//   equally well. It comes from an asymmetry of the vehicle instead: bicycles
//   brake far harder than they accelerate (0.3-0.6 g against 0.1-0.2 g), so
//   the distribution of along-travel acceleration is skewed, with its heavy
//   tail on the braking side. The third moment fwdSkew measures exactly that
//   asymmetry; a positive value means the heavy tail sits on +fwd, i.e. fwd is
//   pointing backwards, and the vector is flipped.
//
// Cornering is the one thing that would corrupt the axis estimate, since
// lateral acceleration is perpendicular to travel and would drag the estimate
// 90 degrees off. It is rejected using the gyro: a turn has yaw rate about the
// gravity axis, straight-line braking has essentially none.
// Learning threshold, NOT a detection threshold: braking is still measured all
// the way down to cfg.thresholdLight (0.04 g on the bike profile). This only
// decides which events are clean enough to learn the geometry FROM. Measured
// road vibration on this hardware runs about 0.08 g RMS per axis at 50 km/h,
// so 0.08 would feed mostly buzz into the learner; 0.12 sits above it while
// staying well below a real brake (0.3 g and up). Offline replay: raising it
// from 0.08 to 0.12 roughly doubled the margin between the learned sign
// evidence and the flip threshold, from -0.23 to -0.55.
#define FWD_LEARN_MIN 0.12f   // g of horizontal accel below which it's noise
#define FWD_REF       0.30f   // g treated as a "full size" event for weighting
#define FWD_TAU       60.0f   // s, axis-estimate time constant (deliberately slow)
#define FWD_SKEW_TAU  120.0f  // s, sign-estimate time constant (slower still)
#define FWD_YAW_MAX   15.0f   // deg/s of yaw above which the event is a corner
#define FWD_FLIP_HYST 0.05f   // skew magnitude needed to commit to a flip

// Discards whatever was learned and restarts from a horizontal guess. Simply
// resetting to (1,0,0) is not good enough: mounted with X vertical that guess
// is parallel to gravity, which is the one direction travel cannot lie along,
// and the re-orthogonalisation would immediately annihilate it. So pick the
// body axis that gravity leans on LEAST and make it horizontal.
void fwdReset() {
  float ax = fabsf(gravX), ay = fabsf(gravY), az = fabsf(gravZ);
  if (ax <= ay && ax <= az)      { fwdX = 1.0f; fwdY = 0; fwdZ = 0; }
  else if (ay <= az)             { fwdX = 0; fwdY = 1.0f; fwdZ = 0; }
  else                           { fwdX = 0; fwdY = 0; fwdZ = 1.0f; }

  float gn2 = gravX * gravX + gravY * gravY + gravZ * gravZ;
  if (gn2 > 1e-6f) {
    float k = (fwdX * gravX + fwdY * gravY + fwdZ * gravZ) / gn2;
    fwdX -= gravX * k; fwdY -= gravY * k; fwdZ -= gravZ * k;
    float fn = sqrtf(fwdX * fwdX + fwdY * fwdY + fwdZ * fwdZ);
    if (fn > 1e-6f) { fwdX /= fn; fwdY /= fn; fwdZ /= fn; }
  }
  fwdSkew = 0;
  fwdN = 0;   // back to fast learning: there is no evidence behind this guess
  // A repositioned module must actually be allowed to LEARN again.
  // Leaving fwdLocked true while discarding the axis would freeze a
  // wrong guess forever: updateTravelAxis() returns immediately when
  // locked, so the unit would never recover without a factory reset.
  fwdLocked = false;
  lockDrifted = false;
}

void updateTravelAxis(float hx, float hy, float hz, float hmag,
                      float yawRate, float dt) {
  // A locked mounting is a measured fact, not a running estimate. Everything
  // below -- including the third-moment sign inference this firmware has been
  // shown to get wrong in a car -- is for units that still have to work out
  // how they hang.
  if (fwdLocked) return;
  if (hmag < FWD_LEARN_MIN) return;          // nothing but noise
  if (fabsf(yawRate) > FWD_YAW_MAX) return;  // cornering, not longitudinal

  // Signed projection of this event onto the current estimate. Negative means
  // deceleration (see the sign convention in updateBrakeDetection).
  float s = hx * fwdX + hy * fwdY + hz * fwdZ;

  if (fwdN < 0xFFFFFFFFUL) fwdN++;

  // ---- Adaptive gain ----
  // max(1/n, dt/tau) is the running-mean gain with an EMA floor: for the first
  // events 1/n dominates, so the estimate is essentially the average of what
  // it has seen and converges within a few minutes of riding; once n passes
  // tau/dt it hands over to the fixed EMA and the estimate stops chasing
  // individual rides. Without this the fixed EMA alone needed roughly half an
  // hour to swing 90 degrees, which is most of a first ride spent measuring
  // braking on the wrong axis.
  float gain = max(1.0f / (float)fwdN, min(1.0f, dt / FWD_TAU));

  // ---- Axis: power iteration with the sign folded away ----
  float sgn = (s >= 0) ? 1.0f : -1.0f;
  float w = gain * min(1.0f, hmag / FWD_REF);
  fwdX += (sgn * hx / hmag - fwdX) * w;
  fwdY += (sgn * hy / hmag - fwdY) * w;
  fwdZ += (sgn * hz / hmag - fwdZ) * w;

  // ---- Re-orthogonalise against gravity and renormalise ----
  // Travel is horizontal by definition; drift out of that plane is error.
  float gn2 = gravX * gravX + gravY * gravY + gravZ * gravZ;
  if (gn2 > 1e-6f) {
    float k = (fwdX * gravX + fwdY * gravY + fwdZ * gravZ) / gn2;
    fwdX -= gravX * k; fwdY -= gravY * k; fwdZ -= gravZ * k;
  }
  float fn = sqrtf(fwdX * fwdX + fwdY * fwdY + fwdZ * fwdZ);
  if (fn < 1e-3f) {
    // Degenerate: the estimate collapsed onto the gravity axis. Restart rather
    // than propagate a zero vector.
    fwdReset();
    return;
  }
  fwdX /= fn; fwdY /= fn; fwdZ /= fn;

  // ---- Sign: running third moment, clamped ----
  // The clamp stops one violent event (a pothole, a dropped bike) from
  // deciding the orientation on its own; the sign has to be earned across many
  // events, which is why FWD_SKEW_TAU is minutes rather than seconds.
  float u = constrain(s / FWD_REF, -1.5f, 1.5f);
  fwdSkew += (u * u * u - fwdSkew) * max(1.0f / (float)fwdN, min(1.0f, dt / FWD_SKEW_TAU));

  // Heavy tail on +fwd means +fwd is where the hard events point, i.e. it is
  // the braking direction, i.e. fwd is currently reversed. Flip it, and flip
  // the accumulated evidence with it so the estimate stays consistent.
  if (fwdSkew > FWD_FLIP_HYST) {
    fwdX = -fwdX; fwdY = -fwdY; fwdZ = -fwdZ;
    fwdSkew = -fwdSkew;
  }
}

// ================== Locking the mounting ==================
// The install procedure's second step. LOCKFWD arms a capture window; the
// rider then brakes once, hard; the strongest horizontal specific force inside
// that window becomes the travel axis.
//
// ARM FIRST, BRAKE SECOND, and not the other way round. Taking the peak from
// the seconds BEFORE the command would be friendlier -- brake, then press --
// but it cannot tell a hard brake from a hard pull-away, and getting that
// backwards is precisely the failure this whole mechanism exists to avoid.
// With the window opening on the command, "the next big thing" is known to be
// the brake the procedure just asked for.
//
// Sign: the accelerometer reads specific force, so a deceleration of magnitude
// D along +fwd shows up as -D*fwd. The captured vector therefore points
// BACKWARDS along travel, and fwd is its negative.
#define LOCK_WINDOW_MS 12000
#define LOCK_MIN_G     0.20f   // horizontal force below this is not an event
#define LOCK_QUIET_S   0.25f   // silence that ends an event
#define LOCK_MIN_S     0.35f   // shorter than this is a pothole, not a brake
#define LOCK_MAX_S     3.00f   // longer than this is several actions merged
#define LOCK_SPREAD_D  25.0f   // the two halves must agree within this
#define LOCK_YAW_MAX   25.0f   // deg/s; a braked corner is not a straight line

uint32_t lockArmedUntil = 0;
bool  lockInEvent = false;
float lockQuiet = 0, lockDur = 0, lockPeak = 0;
// Running vector sums, whole event and second half, weighted by |h|*dt: a
// direction taken from one 10 ms sample is noise, and weighting by magnitude
// lets the strong middle of a brake outvote its ragged edges.
float lockSumX = 0, lockSumY = 0, lockSumZ = 0;
float lockHalfX = 0, lockHalfY = 0, lockHalfZ = 0, lockHalfAt = 0;

void lockArm() {
  lockArmedUntil = millis() + LOCK_WINDOW_MS;
  lockInEvent = false;
  lockQuiet = lockDur = lockPeak = 0;
  lockSumX = lockSumY = lockSumZ = 0;
  lockHalfX = lockHalfY = lockHalfZ = lockHalfAt = 0;
  Serial.println("LOCKFWD armed: drive straight and brake ONCE, hard.");
}

static void lockGiveUp(const char *why) {
  lockArmedUntil = 0;
  lockInEvent = false;
  Serial.printf("LOCKFWD failed: %s. Not locked.\n", why);
  devInfoPublish();
}

// Called every sample with the horizontal (gravity-removed) specific force.
void lockCapture(float hx, float hy, float hz, float hmag, float yaw, float dt) {
  if (!lockArmedUntil) return;

  bool active = hmag > LOCK_MIN_G && fabsf(yaw) < LOCK_YAW_MAX;
  if (active) {
    lockInEvent = true;
    lockQuiet = 0;
    lockDur += dt;
    lockPeak = max(lockPeak, hmag);
    float w = hmag * dt;
    lockSumX += hx * w; lockSumY += hy * w; lockSumZ += hz * w;
    // Second half accumulates once the event is past LOCK_MIN_S, which is a
    // usable stand-in for "halfway" without buffering every sample.
    if (lockDur > LOCK_MIN_S) {
      lockHalfX += hx * w; lockHalfY += hy * w; lockHalfZ += hz * w; lockHalfAt += w;
    }
    if (lockDur > LOCK_MAX_S) { lockGiveUp("event ran too long -- several actions merged"); }
    return;
  }

  if (lockInEvent) {
    lockQuiet += dt;
    if (lockQuiet < LOCK_QUIET_S) return;      // a dip, not the end
  } else {
    if (millis() < lockArmedUntil) return;     // still waiting for the brake
    lockGiveUp("no braking seen in the window");
    return;
  }

  // ---- the event ended: judge it ----
  if (lockDur < LOCK_MIN_S) { lockGiveUp("event too short -- a bump, not a brake"); return; }
  float n = sqrtf(lockSumX * lockSumX + lockSumY * lockSumY + lockSumZ * lockSumZ);
  if (n < 1e-6f) { lockGiveUp("no usable direction"); return; }

  // Consistency: a brake pushes the same way from start to finish. A window
  // holding a brake, a steering input and a pull-away does not, and that is
  // exactly the case that otherwise locks the axis 150 degrees out. Measured
  // on real drives this is what turns the failures into refusals.
  if (lockHalfAt > 1e-6f) {
    float hn = sqrtf(lockHalfX * lockHalfX + lockHalfY * lockHalfY + lockHalfZ * lockHalfZ);
    if (hn > 1e-6f) {
      float c = (lockSumX * lockHalfX + lockSumY * lockHalfY + lockSumZ * lockHalfZ) / (n * hn);
      float spread = degrees(acosf(constrain(c, -1.0f, 1.0f)));
      if (spread > LOCK_SPREAD_D) {
        Serial.printf("LOCKFWD failed: direction moved %.0f degrees during the event.\n", spread);
        lockGiveUp("not one clean action");
        return;
      }
    }
  }

  // Sign: the accelerometer reads specific force, so a deceleration of
  // magnitude D along +fwd appears as -D*fwd. The captured vector points
  // BACKWARDS along travel, and fwd is its negative.
  fwdX = -lockSumX / n; fwdY = -lockSumY / n; fwdZ = -lockSumZ / n;

  float gn = sqrtf(gravX * gravX + gravY * gravY + gravZ * gravZ);
  if (gn > 1e-6f) { lockGravX = gravX / gn; lockGravY = gravY / gn; lockGravZ = gravZ / gn; }

  fwdLocked = true;
  lockDrifted = false;   // a fresh lock supersedes any old drift warning
  fwdSkew = 0;
  fwdN = 0;
  lockArmedUntil = 0;
  lockInEvent = false;
  calSave();
  Serial.printf("Travel axis LOCKED to %.3f %.3f %.3f (%.2f g peak over %.2f s)\n",
                fwdX, fwdY, fwdZ, lockPeak, lockDur);
  Serial.println("NOTE: a single brake places this within roughly 5-40 degrees.");
  Serial.println("A GPS calibration ride is the accurate route -- see telemetry_live.html.");
  devInfoPublish();
}

// Has the module been knocked or remounted since it was locked?
//
// Checked only while genuinely at rest, because that is the only time gravity
// is measured rather than inferred: during a ride the reference carries the
// filter's lag and any residual gyro drift, and judging a mounting by it would
// unlock a perfectly good unit halfway down a hill.
#define LOCK_TILT_MAX_DEG 45.0f   // was 20.0f: a bike on its kickstand already leans 15-20 degrees

void lockCheckMounting() {
  if (!fwdLocked) return;
  float gn = sqrtf(gravX * gravX + gravY * gravY + gravZ * gravZ);
  float ln = sqrtf(lockGravX * lockGravX + lockGravY * lockGravY + lockGravZ * lockGravZ);
  if (gn < 1e-6f || ln < 1e-6f) return;
  float c = (gravX * lockGravX + gravY * lockGravY + gravZ * lockGravZ) / (gn * ln);
  float deg = degrees(acosf(constrain(c, -1.0f, 1.0f)));
  if (deg <= LOCK_TILT_MAX_DEG) return;

  fwdLocked = false;
  lockDrifted = true;
  fwdN = 0;
  fwdSkew = 0;
  calSave();
  Serial.printf("Mounting moved %.0f degrees since locking: axis UNLOCKED, relearning.\n", deg);
  devInfoPublish();
}

void updateBrakeDetection(float dt) {
  float ax, ay, az;

  if (demoMode) {
    #if !DEV_MODE
    // PRODUCTION: no IMU means no measurement, and a brake light that invents
    // brake events is worse than one that stays dark -- it trains the traffic
    // behind you to ignore it. Hold the signal at zero; updateLeds() renders a
    // fault pattern instead, so the failure is visible without being mistaken
    // for braking. The synthetic wave below is a DEV_MODE bench aid only.
    brakeG = 0;
    return;
    #else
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
    #endif
  }

  if (!imuReadAccel(ax, ay, az)) return;
  lastAx = ax; lastAy = ay; lastAz = az;

  // First real sample after boot, calibration or an IMU (re)appearing: the
  // sensor is wherever it is mounted, so take its reading as the tilt
  // reference outright instead of easing toward it from an assumed +Z.
  if (!gravSeeded) {
    gravX = ax; gravY = ay; gravZ = az;
    gravSeeded = true;
    // The stored travel axis was learned in this same frame, but if it now
    // lies close to the measured gravity (module remounted on a different
    // face) it is meaningless -- start that estimate over.
    float gn = sqrtf(ax * ax + ay * ay + az * az);
    if (gn > 1e-3f) {
      float c = fabsf(ax * fwdX + ay * fwdY + az * fwdZ) / gn;
      if (c > 0.9f) fwdReset();
    }
  }

  // track motion for the sleep logic: total is the L1 norm (sum of absolute
  // values) of the raw accel vector, not the true (rotation-invariant) L2
  // magnitude -- it's a cheap proxy that is "hovers near 1 at rest, deviates
  // under any motion or reorientation", which is all the sleep timer needs.
  // (Contrast with `mag` below, which deliberately uses the true L2 norm
  // because the tilt-rejection math depends on exact rotation-invariance.)
  float total = fabsf(ax) + fabsf(ay) + fabsf(az);
  if (fabsf(total - 1.0f) > 0.06f) lastMotion = millis();

  // The true L2 norm of the raw reading, and the same norm divided by what
  // this part reads at rest. Everything downstream that reasons about "is |a|
  // still exactly 1 g, as a pure rotation demands?" must use magN, never mag:
  // an uncorrected 3.7% scale error otherwise reads as a permanent 0.037 g of
  // linear acceleration that no attitude change can ever account for. See the
  // note by accelScale.
  float mag = sqrtf(ax * ax + ay * ay + az * az);
  float magN = mag / accelScale;

  // ================= COMPLEMENTARY FILTER =================
  // The tilt reference gravX/Y/Z is the gravity-reaction vector expressed in
  // the sensor's own (rotating) frame. Two independent ways to track it:
  //
  //   HIGH-FREQUENCY / gyro: gravity is fixed in the inertial frame, so seen
  //   from a body rotating at angular velocity omega it appears to rotate the
  //   other way:  dg/dt|_body = -(omega x g). Integrating this is exact over
  //   short spans and completely immune to linear acceleration -- but the
  //   gyro's zero-rate bias integrates into unbounded angular drift.
  //
  //   LOW-FREQUENCY / accel: at rest the accelerometer IS the gravity vector,
  //   with no drift at all -- but it cannot tell gravity from any other
  //   specific force, so every real acceleration corrupts it.
  //
  // The complementary filter takes the gyro for the fast part and lets the
  // accel slowly pull the estimate back (tau = 2 s) for the drift-free part.
  // The correction weight is not constant: it is gated on how much linear
  // acceleration the accel appears to be carrying (see below).
  float wx, wy, wz;
  bool haveGyro = cfg.compFilter && imuReadGyro(wx, wy, wz);
  gyroOk = haveGyro;

  if (haveGyro) {
    lastGx = wx; lastGy = wy; lastGz = wz;
    float rx = wx * DEG_TO_RAD_F, ry = wy * DEG_TO_RAD_F, rz = wz * DEG_TO_RAD_F;

    // Forward-Euler step of dg/dt = -(omega x g), with
    //   (omega x g) = (ry*gz - rz*gy, rz*gx - rx*gz, rx*gy - ry*gx).
    float n0 = sqrtf(gravX * gravX + gravY * gravY + gravZ * gravZ);
    float px = gravX - (ry * gravZ - rz * gravY) * dt;
    float py = gravY - (rz * gravX - rx * gravZ) * dt;
    float pz = gravZ - (rx * gravY - ry * gravX) * dt;

    // A true rotation preserves length; forward-Euler does not (it inflates it
    // by a factor sqrt(1 + |omega*dt|^2) per step, which at 100 Hz and 300
    // deg/s compounds to several percent per second). Rescale back to the
    // pre-rotation length -- note this restores the OLD length rather than
    // forcing 1.0 g, so an accel scale-factor error stays out of the loop.
    float n1 = sqrtf(px * px + py * py + pz * pz);
    if (n1 > 1e-6f) { float k = n0 / n1; px *= k; py *= k; pz *= k; }
    gravX = px; gravY = py; gravZ = pz;
  }

  // ---- The accel gate: how much linear acceleration is in this sample? ----
  // Two independent estimates of |a_lin|, whichever is larger wins:
  //   linVec = |a - grav|, first-order in the acceleration and therefore
  //     sensitive to moderate braking, but it reads the reference's own drift
  //     as "acceleration" -- self-reinforcing, which the leak below bounds.
  //   linMag = sqrt(2*(|a| - 1)), from |a| ~= sqrt(1 + |a_lin|^2) for
  //     acceleration orthogonal to gravity. Only second-order sensitive, but
  //     rotation-invariant and completely independent of the reference, so it
  //     still fires on a hard brake even if grav has drifted badly.
  float dx = ax - gravX, dy = ay - gravY, dz = az - gravZ;
  float linVec = sqrtf(dx * dx + dy * dy + dz * dz);
  float linMag = sqrtf(2.0f * max(0.0f, magN - 1.0f));
  float lin = max(linVec, linMag);
  // Dynamic gate: fully frozen by the time the brake light comes on,
  // regardless of profile. A car at 0.08 g was sitting inside the old
  // static band (0.05-0.12) and washing out over seconds.
  float gateHi = cfg.thresholdLight;
  float gateLo = max(0.035f, 0.5f * gateHi);
  float trust = constrain(1.0f - (lin - gateLo) / max(0.01f, gateHi - gateLo), 0.0f, 1.0f);

  // Without a gyro there is no second source: the accel is the only tilt
  // reference there is, so gating it would freeze the estimate forever.
  // Falls back exactly to the v0.3 accel-only behaviour.
  if (!haveGyro) trust = 1.0f;

  // ---- Bounded freeze: the leak ----
  // While the gate is shut the reference runs on the gyro alone, which is what
  // holds a long brake up instead of filtering it away. It cannot last: a
  // residual bias of b deg/s tilts the reference by b*t degrees, injecting
  // sin(b*t) g of phantom brake force. So after cfg.freezeMs the gate is
  // forced back open over a second window of the same length (leak ramps 0->1
  // across [freezeMs, 2*freezeMs]), re-anchoring the reference on the accel.
  // At the 8 s default and a typical post-calibration bias under 0.5 deg/s the
  // accumulated error stays around 4 deg ~= 0.07 g -- long enough for a
  // sustained descent, short enough that drift never runs away.
  if (haveGyro) {
    if (trust < 0.05f) {
      if (frozenSince == 0) frozenSince = millis();
      // Both terms are cast to float BEFORE subtracting: an unsigned
      // frozenMs - freezeMs would wrap to a huge value while still frozen for
      // less than freezeMs, which would open the gate immediately.
      float frozenMs = (float)(millis() - frozenSince);
      float window = max(1.0f, (float)cfg.freezeMs);
      float leak = constrain((frozenMs - window) / window, 0.0f, 1.0f);
      trust = max(trust, leak);
    } else {
      frozenSince = 0;
    }
  } else {
    frozenSince = 0;
  }
  accelTrust = trust;

  // Accel correction step: the same tau = 2 s EMA as before (see MATH NOTE),
  // but scaled by the gate. trust = 1 gives the old behaviour, trust = 0
  // leaves the gyro-propagated reference untouched.
  float aG = min(1.0f, dt / 2.0f) * trust;
  gravX += (ax - gravX) * aG;
  gravY += (ay - gravY) * aG;
  gravZ += (az - gravZ) * aG;

  // ---- Opportunistic gyro bias tracking ----
  // At genuine rest, whatever the gyro still reports IS its bias, so nudge the
  // offset toward it. Runtime only -- deliberately not written to NVS, to
  // avoid flash wear on every stop at a traffic light; the boot calibration is
  // what persists a bias.
  //
  // WHAT COUNTS AS REST. Until v0.5.1 this asked "does the gyro read under
  // 3 deg/s on every axis?", which is circular: it uses the quantity being
  // corrected as the evidence that it needs no correcting. With this
  // prototype's -17.5 deg/s residual the test could never pass, so the one
  // mechanism that could have dug the firmware out of an uncalibrated state
  // was disabled by exactly the condition it was meant to fix.
  // The accelerometer is the independent witness. Its primary answer is that
  // the accel VECTOR IS NOT MOVING: at rest gravity sits still in the sensor
  // frame, and this is what separates a standing device from one genuinely
  // rotating at 17 deg/s -- a real rotation sweeps gravity across the axes at
  // 0.3 g/s and is rejected here, whatever the gyro says. Tracked as a short
  // (tau = 0.3 s) EMA of the reading.
  static float restAx = 0, restAy = 0, restAz = 0;
  static bool restSeeded = false;
  static uint32_t restSince = 0;
  if (!restSeeded) { restAx = ax; restAy = ay; restAz = az; restSeeded = true; }
  float rdx = ax - restAx, rdy = ay - restAy, rdz = az - restAz;
  float rmove = sqrtf(rdx * rdx + rdy * rdy + rdz * rdz);
  float aR = min(1.0f, dt / 0.3f);
  restAx += rdx * aR; restAy += rdy * aR; restAz += rdz * aR;

  // Deliberately a RAW-magnitude plausibility band and not the normalised
  // |magN - 1| < 0.03 test used further down. That test divides by
  // accelScale, and accelScale is one of the things learned here, so gating
  // the learner on it deadlocks any unit that starts with the wrong value --
  // which is every unit that has not been calibrated. Replaying the 0807
  // recordings through both versions is what caught this: with the normalised
  // test in front, |a| = 1.037 fails the 0.03 tolerance on every single
  // sample, the tracker never fires once, and the "self-healing" path is
  // exactly as broken as the v0.5.0 one it replaced.
  bool still = rmove < 0.02f && mag > 0.8f && mag < 1.25f;
  if (!still) restSince = 0;
  else if (restSince == 0) restSince = millis();

  // Two seconds of continuous stillness before anything is believed: it costs
  // nothing (a stop at a light lasts far longer) and it rules out the one
  // motion that can briefly mimic rest, a swing through the top of its arc.
  bool settled = restSince && millis() - restSince > 2000;

  // The gyro bias additionally requires the specific force to BE gravity, and
  // that test is worth normalising: what it rules out is a steady corner,
  // where the module can hold a constant attitude (gravity still in the body
  // frame, so `still` passes) while genuinely yawing -- and the centripetal
  // force that necessarily accompanies it pushes |a| above 1. A straight-line
  // acceleration passes, which is correct: it does not rotate the module, so
  // whatever the gyro reads there really is bias.
  if (settled && haveGyro && fabsf(mag / accelScale - 1.0f) < 0.03f) {
    // Two-speed convergence. A large residual is a broken state, not a drift,
    // and must not take ten minutes to clear: pull it in with tau = 2 s until
    // it is under 3 deg/s, then fall back to the original tau = 20 s so that
    // ordinary thermal drift is tracked without the estimate twitching at
    // every stop.
    float resid = max(max(fabsf(wx), fabsf(wy)), fabsf(wz));
    float aB = min(1.0f, dt / (resid > 3.0f ? 2.0f : 20.0f));
    gyrOffX += wx * aB;
    gyrOffY += wy * aB;
    gyrOffZ += wz * aB;
    // A part whose zero-rate offset is really this large is faulty, and an
    // unbounded offset would corrupt every subsequent reading rather than
    // just the ones that produced it.
    gyrOffX = constrain(gyrOffX, -100.0f, 100.0f);
    gyrOffY = constrain(gyrOffY, -100.0f, 100.0f);
    gyrOffZ = constrain(gyrOffZ, -100.0f, 100.0f);
  }

  // Same opportunity, weaker evidence needed: a gravity vector that is holding
  // still but does not have length 1 g IS the scale error, and nothing else
  // has to be true for that to follow. Hence `settled` alone -- not the
  // magnitude test above (see why), and not haveGyro either, since rest here
  // is established by the accelerometer and an accel-only build (no gyro, or
  // cfg.compFilter off) needs this correction just as much: the tilt-rejection
  // gate downstream is exactly where the error lands.
  // Two-speed like the bias above, and for the same reason: a wrong value is a
  // broken state that must clear in seconds, while a converged one should
  // barely move (this is silicon, not weather) and a wrong nudge here silently
  // reshapes both gates. Bounded as on load.
  if (settled) {
    float aS = min(1.0f, dt / (fabsf(mag - accelScale) > 0.01f ? 5.0f : 60.0f));
    accelScale += (mag - accelScale) * aS;
    accelScale = constrain(accelScale, 0.8f, 1.25f);
    // Same opportunity, and the only honest one: at rest the tilt reference IS
    // gravity, so this is where a moved module can be told from a filter that
    // has merely drifted.
    lockCheckMounting();
  }

  // ---- Project onto the direction of travel ----
  // d = a - grav is the gravity-free (linear) acceleration vector; splitting
  // it against the learned travel axis gives the longitudinal component that
  // drives the brake signal, and the horizontal remainder that feeds the axis
  // learner. Note this no longer assumes anything about how the module is
  // mounted -- the only geometric assumption left is that travel is horizontal.
  //
  // Sign convention: the accelerometer measures specific force a_true - g_true,
  // so a deceleration of magnitude D along +fwd contributes -D*fwd to the
  // reading. Braking is therefore NEGATIVE along fwd, exactly as before, and
  // the threshold logic downstream is unchanged.
  float lx = dx * fwdX + dy * fwdY + dz * fwdZ;
  lastLx = lx;

  // Horizontal part of d with the longitudinal part removed is what cornering
  // and axis learning live in.
  float gn2 = gravX * gravX + gravY * gravY + gravZ * gravZ;
  float gk = (gn2 > 1e-6f) ? (dx * gravX + dy * gravY + dz * gravZ) / gn2 : 0.0f;
  float hx = dx - gravX * gk, hy = dy - gravY * gk, hz = dz - gravZ * gk;
  float hmag = sqrtf(hx * hx + hy * hy + hz * hz);

  // Yaw rate = component of the angular velocity about the gravity axis. Only
  // meaningful with a gyro; without one, cornering cannot be told apart from
  // braking and the axis learner has to stay switched off entirely.
  if (haveGyro && gn2 > 1e-6f) {
    float gn = sqrtf(gn2);
    float yaw = (wx * gravX + wy * gravY + wz * gravZ) / gn;
    lockCapture(hx, hy, hz, hmag, yaw, dt);
    updateTravelAxis(hx, hy, hz, hmag, yaw, dt);
    fwdMaybeSave();
  }
  // lock window timeout must also run without a gyro, or a unit whose gyro
  // is absent or whose compFilter is off stays permanently armed with
  // farm:true in its devinfo until the next reboot.
  if (!haveGyro && lockArmedUntil && millis() >= lockArmedUntil && !lockInEvent) {
    lockGiveUp("no braking seen in the window");
  }

  // braking = deceleration along the direction of travel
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
  // With the complementary filter in front of it this gate is no longer the
  // primary tilt defence (the gyro now tracks rotations directly), but it is
  // kept as the drift backstop: if the frozen reference drifts, lx grows while
  // the measured |a| stays at 1, confidence collapses, and the phantom brake
  // signal is suppressed until the leak re-anchors the reference.
  // `mag` is computed above, before the filter, from the CURRENT raw sample
  // only (not gravX/Y/Z), so it needs no convergence time.
  float actualBump = max(0.0f, magN - 1.0f);
  float expectedBump = max(1e-4f, 0.5f * lx * lx);
  float confidence = constrain(actualBump / expectedBump, 0.0f, 1.0f);
  raw *= confidence;

  // low-pass filter against bumps and vibration (EMA, tau = cfg.filterMs/1000
  // seconds; see MATH NOTE above -- dt*1000/filterMs is dt(s)/tau(s) since
  // filterMs is in milliseconds).
  brakeG += (raw - brakeG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
}

// ================== LED rendering ==================
// COLOUR IS THE TRUST SIGNAL. Red means "this is a measured brake action, act
// on it". Yellow means "no IMU: whatever this is doing is not a measurement".
// Nothing else in the firmware may light red, so that red never has to be
// second-guessed -- which is the whole reason the previous recording was
// misleading: a synthetic wave rendered in exactly the same red as the real
// thing, with nothing on the device to tell them apart.
#define COLOR_BRAKE CRGB::Red
#define COLOR_DEMO  CRGB::Yellow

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

  static float holdF = 0;        // Remembers the maximum brake force
  static uint32_t holdTimer = 0; // Keeps track of the time

  #if !DEV_MODE
  // No IMU: show the fault, never the brake signal. In DEV_MODE the demo wave
  // drives the normal rendering path instead, which is the point of demo mode.
  if (demoMode) { renderFault(); return; }
  #endif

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
  //
  // TEMPORARY (2026-08-08): beide profielen gebruiken de balk-weergave zodat
  // de remkracht inzichtelijk is tijdens het testen in de auto. De auto-
  // helderheidsmodus was lastiger in één oogopslag te lezen. Terugdraaien
  // zodra de drempels zijn ingeregeld:
  //   profiel 0 (auto) → alle LEDs aan, helderheid schaalt met remkracht.
  //   profiel 1 (fiets) → oplopende balk, aantal LEDs schaalt met remkracht.
  if (holdF > 0) {
    int lit = (int)roundf(holdF * NUM_LEDS);
    for (int i = 0; i < NUM_LEDS; i++) {
      leds[i] = (i < lit) ? activeColor : CRGB::Black;
    }
    FastLED.setBrightness(cfg.brightness);
  } else {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
  }
  FastLED.show();
}

// ================== BLE ==================
String configJson() {
  char b[320];
  snprintf(b, sizeof(b),
    "{\"profile\":%u,\"thLight\":%.2f,\"thHard\":%.2f,\"bright\":%u,\"filterMs\":%u,\"holdMs\":%u,\"sleepMin\":%u,\"alwaysOn\":%s,\"compFilter\":%s,\"freezeMs\":%u,\"alias\":\"%s\"}",
    cfg.profile, cfg.thresholdLight, cfg.thresholdHard, cfg.brightness, cfg.filterMs, cfg.holdMs, cfg.sleepMin,
    cfg.alwaysOn ? "true" : "false", cfg.compFilter ? "true" : "false", cfg.freezeMs, cfg.alias);
  return String(b);
}

// Device info, read once by a client right after connecting. This is the
// contract that lets a tool decide whether the device is worth listening to
// BEFORE it opens a log file: "demo":true means there is no IMU and every
// subsequent telemetry sample is synthetic.
// It must therefore be valid JSON -- it previously ended in a stray "gps" key
// with no value, which made the whole document unparseable. Nothing noticed
// because the only consumer printed it as text instead of parsing it.
void devInfoPublish() {
  if (!chDevInfo) return;
  // "fwd" is the learned direction of travel in the sensor's own frame and
  // "skew" the evidence behind its sign; together they say whether this unit
  // has worked out how it is mounted yet. A fresh device reads [1,0,0] with
  // skew 0, which is the v0.4.0 X-forward assumption as a starting guess.
  // Generous, and deliberately so: snprintf TRUNCATES rather than failing, and
  // a truncated document here is invalid JSON that takes the client's
  // pre-flight demo check down with it. Worst case of the format below is ~264 bytes
  // bytes with a full-length name; unlike the 10 Hz telemetry frame there is
  // no MTU ceiling to respect, because this is a read (which falls back to
  // ATT_READ_BLOB for long values), not a notification.
  char info[320];
  snprintf(info, sizeof(info),
           "{\"fw\":\"%s\",\"hw\":\"proto-wroom32\",\"name\":\"%s\",\"dev\":%s,\"demo\":%s,\"imu\":\"%s\","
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
           activeImu == IMU_MPU6050 ? "mpu" : (activeImu == IMU_BMI160 ? "bmi160" : "none"),
           fwdX, fwdY, fwdZ, fwdSkew,
           gyroCalibrated ? "true" : "false", gyrOffX, gyrOffY, gyrOffZ, accelScale,
           fwdLocked ? "true" : "false",
           lockArmedUntil && millis() < lockArmedUntil ? "true" : "false",
           lockDrifted ? "true" : "false");
  chDevInfo->setValue(info);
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
// The gyro is calibrated in the same pass and by the same logic, only simpler:
// at rest the true angular rate is exactly (0, 0, 0), so the sample mean IS
// the zero-rate offset, gyrOff = mean(raw_gyro_samples).
// Returns false if the unit was moving during the pass, in which case nothing
// is stored: a mean taken over motion is not a bias, and writing one to flash
// makes the device permanently worse in a way no later sample can undo.
bool runCalibration() {
  if (demoMode) return false;
  // Vehicle must be stationary on level ground! Average 200 samples.
  float sx = 0, sy = 0, sz = 0; int n = 0;
  float gx = 0, gy = 0, gz = 0; int gn = 0;
  // Peak-to-peak spread over the pass, the evidence for "was it actually
  // still?". Spread, not mean: a slow steady rotation has a perfectly
  // plausible mean and a spread that gives it away.
  float aLo[3] = {1e9f, 1e9f, 1e9f}, aHi[3] = {-1e9f, -1e9f, -1e9f};
  float gLo[3] = {1e9f, 1e9f, 1e9f}, gHi[3] = {-1e9f, -1e9f, -1e9f};
  calOffX = calOffY = calOffZ = 0;
  gyrOffX = gyrOffY = gyrOffZ = 0;
  for (int i = 0; i < 200; i++) {
    float ax, ay, az;
    if (imuReadAccel(ax, ay, az)) {
      sx += ax; sy += ay; sz += az; n++;
      float a[3] = {ax, ay, az};
      for (int k = 0; k < 3; k++) { aLo[k] = min(aLo[k], a[k]); aHi[k] = max(aHi[k], a[k]); }
    }
    float wx, wy, wz;
    if (imuReadGyro(wx, wy, wz)) {
      gx += wx; gy += wy; gz += wz; gn++;
      float w[3] = {wx, wy, wz};
      for (int k = 0; k < 3; k++) { gLo[k] = min(gLo[k], w[k]); gHi[k] = max(gHi[k], w[k]); }
    }
    delay(5);
  }

  // Thresholds are peak-to-peak over a 1 s pass and sit well above these
  // parts' noise floors (~0.01 g and ~1 deg/s) but far below any real
  // handling: 0.05 g is a nudge of the housing, 5 deg/s is a slow lean.
  float aSpread = 0, gSpread = 0;
  for (int k = 0; k < 3; k++) {
    if (n > 0) aSpread = max(aSpread, aHi[k] - aLo[k]);
    if (gn > 0) gSpread = max(gSpread, gHi[k] - gLo[k]);
  }
  if ((n > 0 && aSpread > 0.05f) || (gn > 0 && gSpread > 5.0f)) {
    Serial.printf("Calibration REJECTED: unit was moving (accel p-p %.3f g, gyro p-p %.1f deg/s).\n",
                  aSpread, gSpread);
    Serial.println("Put the unit down, hold it still, and retry.");
    calLoad(); // restore the offsets this pass zeroed
    return false;
  }

  if (n > 100) {
    float mx = sx / n, my = sy / n, mz = sz / n;
    float m = sqrtf(mx * mx + my * my + mz * mz);

    // What a single static pose can and cannot tell you.
    //
    // It CANNOT give a per-axis accelerometer bias. At rest the reading is
    // gravity plus bias, one measured vector against two unknown ones -- they
    // are not separable. v0.4.0 appeared to separate them only by assuming it
    // already knew where gravity was (X=0, Y=0, Z=+1) and charging the entire
    // difference to bias. Mounted Z-down, az reads about -1 g and that rule
    // computed calOffZ = -2.03: an offset that makes the device read +1 g at
    // rest and then destroys |a| at every other attitude -- taking the
    // tilt-rejection gate, which depends on |a| being rotation-invariant,
    // down with it. Separating bias properly needs a multi-position tumble.
    // So: leave the offsets at zero, and clear any ruinous stored value.
    calOffX = calOffY = calOffZ = 0;

    // It CAN give the gravity direction, which is the tilt reference.
    gravX = mx; gravY = my; gravZ = mz;
    gravSeeded = true;

    // And it CAN give the scale factor, because |gravity| must be 1 g and a
    // magnitude does not care which way the module is pointing. This is the
    // one accelerometer error a single static pose does separate, and it is
    // the one the two |a|-based gates depend on -- see the note by accelScale.
    // Only accepted inside a plausible band: outside it the reading is not a
    // scale error but a wrong full-scale range, and folding that into
    // accelScale would hide the fault instead of reporting it.
    if (m > 0.8f && m < 1.25f) {
      accelScale = m;
    } else {
      accelScale = 1.0f;
      Serial.printf("WARNING: |a| is %.3f g at rest, expected 1.000. That is too\n", m);
      Serial.println("far off to be a scale error: check that the accelerometer's");
      Serial.println("full-scale range matches what this firmware assumes");
      Serial.println("(MPU_LSB_PER_G / ACC_LSB_PER_G), and that the unit was still.");
    }
    Serial.printf("Gravity reference: %.2f %.2f %.2f (accel scale = %.4f g)\n", mx, my, mz, accelScale);

    // A recalibration usually means the module was just remounted, so the
    // learned travel axis is suspect. Keep it if it is still sensibly
    // horizontal in the new pose, otherwise start that estimate over.
    if (m > 1e-3f) {
      float c = fabsf(mx * fwdX + my * fwdY + mz * fwdZ) / m;
      if (c > 0.5f) {
        fwdReset();
        Serial.println("Travel axis no longer horizontal: relearning from scratch.");
      }
    }
  }
  if (gn > 100) {
    gyrOffX = gx / gn;
    gyrOffY = gy / gn;
    gyrOffZ = gz / gn;
    gyroCalibrated = true;
    Serial.printf("Gyro bias: %.2f %.2f %.2f deg/s\n", gyrOffX, gyrOffY, gyrOffZ);
  }
  if (n > 100 || gn > 100) calSave();
  frozenSince = 0;
  return n > 100 || gn > 100;
}

// NimBLE 2.x callback signature: onWrite takes a NimBLEConnInfo reference
class CmdCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    Serial.println("CMD: " + v);
    
    if (v == "CAL") runCalibration();
    if (v == "SCAN") i2cBusScan(); // re-probe the bus without rebooting
    if (v == "REBOOT") ESP.restart();
    if (v == "FACTORY") { configDefaults(cfg.profile); configSave(); configDump("factory reset"); }
    if (v == "UNPAIR") {
      // Removes all bonds, e.g. when the light changes owner.
      // The next connection will require the pairing PIN again.
      NimBLEDevice::deleteAllBonds();
      Serial.println("All bonds removed");
    }
    // Step two of installing a fixed unit: drive straight, brake once hard,
    // and the axis is measured rather than inferred. See lockArm().
    if (v == "LOCKFWD") lockArm();
    if (v == "UNLOCKFWD") {
      fwdLocked = false;
      lockDrifted = false;
      fwdN = 0; fwdSkew = 0;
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
        float nx = a.substring(0, c1).toFloat();
        float ny = a.substring(c1 + 1, c2).toFloat();
        float nz = a.substring(c2 + 1).toFloat();
        float n = sqrtf(nx * nx + ny * ny + nz * nz);
        if (n > 1e-3f) {
          fwdX = nx / n; fwdY = ny / n; fwdZ = nz / n;

          // Travel is horizontal by definition, and a hand-supplied vector has
          // no reason to respect that. Project out whatever leans along
          // gravity rather than trusting the caller, exactly as the learner
          // does after every update.
          float gn2 = gravX * gravX + gravY * gravY + gravZ * gravZ;
          if (gn2 > 1e-6f) {
            float k = (fwdX * gravX + fwdY * gravY + fwdZ * gravZ) / gn2;
            fwdX -= gravX * k; fwdY -= gravY * k; fwdZ -= gravZ * k;
            float fn = sqrtf(fwdX * fwdX + fwdY * fwdY + fwdZ * fwdZ);
            if (fn > 1e-3f) { fwdX /= fn; fwdY /= fn; fwdZ /= fn; }
          }

          // Evidence weight: enough that fwdN is past the 1/n phase and the
          // learner is in its slow-EMA regime, so a single odd ride cannot
          // undo a measured axis -- but not infinite, so it can still be
          // refined by riding. FWD_TAU / 0.01 s is where that handover sits.
          // A hand-supplied axis is a measurement too -- from a GPS
          // calibration ride, usually -- so it locks like one rather than
          // being left for the learner to drift away from.
          fwdLocked = true;
          lockDrifted = false;
          float gnq = sqrtf(gravX * gravX + gravY * gravY + gravZ * gravZ);
          if (gnq > 1e-6f) { lockGravX = gravX / gnq; lockGravY = gravY / gnq; lockGravZ = gravZ / gnq; }
          fwdN = 6000;
          fwdSkew = 0;
          calSave();
          Serial.printf("Travel axis set to %.3f %.3f %.3f\n", fwdX, fwdY, fwdZ);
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
    String v = String(c->getValue().c_str());
    cfg.profile = (uint8_t)jsonGetF(v, "profile", cfg.profile);
    cfg.thresholdLight = jsonGetF(v, "thLight", cfg.thresholdLight);
    cfg.thresholdHard = jsonGetF(v, "thHard", cfg.thresholdHard);
    cfg.brightness = (uint8_t)jsonGetF(v, "bright", cfg.brightness);
    cfg.filterMs = (uint16_t)jsonGetF(v, "filterMs", cfg.filterMs);
    cfg.holdMs = (uint16_t)jsonGetF(v, "holdMs", cfg.holdMs); // <-- NIEUW
    cfg.sleepMin = (uint16_t)jsonGetF(v, "sleepMin", cfg.sleepMin);
    cfg.alwaysOn = jsonGetB(v, "alwaysOn", cfg.alwaysOn);
    cfg.compFilter = jsonGetB(v, "compFilter", cfg.compFilter);
    cfg.freezeMs = (uint16_t)jsonGetF(v, "freezeMs", cfg.freezeMs);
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
  chConfig->setValue(configJson().c_str());
  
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
void runOta() {
  otaRequested = false;
  fill_solid(leds, NUM_LEDS, CRGB(0, 0, 0)); FastLED.show(); // blue = update mode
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

  if (imuDetect()) {
    demoMode = false;
    brakeG = 0;
    gravSeeded = false;   // reseed from the first sample of the new sensor
    frozenSince = 0;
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
  FastLED.setBrightness(64);  // fixed brightness for the test, ignore config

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
    found = imuDetect();             // start-up time for these parts
  }

  if (!found) {
    demoMode = true;
    Serial.println("*** No IMU found on I2C. DEMO mode active: the 'g' value");
    Serial.println("*** in the telemetry is a SYNTHETIC WAVE, not a measurement,");
    Serial.println("*** and the LEDs run YELLOW instead of red to show it.");
    i2cBusScan();
  } else if (!gyroCalibrated) {
    // First boot on this unit (or the first after an NVS erase): measure the
    // gyro zero-rate offset now rather than waiting for someone to send the
    // BLE "CAL" command. Running with gyrOff = 0 is not a mildly degraded
    // state -- this prototype's raw bias of -17.5 deg/s walks the integrated
    // tilt reference right around the compass every 20 s, firing the brake
    // light at a standstill -- and until v0.5.1 nothing forced the issue.
    // Safe to do unattended because runCalibration() now verifies the unit
    // was actually still and stores nothing if it was not; a device powered
    // up mid-ride simply stays uncalibrated and tries again next boot.
    Serial.println("No gyro calibration stored: measuring now, hold the unit STILL.");
    if (!runCalibration()) {
      Serial.println("Auto-calibration did not complete. Send 'CAL' over BLE when");
      Serial.println("the unit is stationary, or it will retry at the next boot.");
    }
  }

  lastMotion = millis();
  bleStart();
  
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
  
  retryImuDetect();
  updateBrakeDetection(dt);
  updateLeds();
  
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
  // Catch-up is capped: after a stall (an OTA, a long I2C retry) an
  // uncapped deadline would fire repeatedly to "make up" samples that no
  // longer describe anything.
  if (millis() - prevTelemetry >= 100) {
    prevTelemetry += 100;
    if (millis() - prevTelemetry > 500) prevTelemetry = millis();
    char t[224];

    #if DEV_MODE
    // Rich dev telemetry. SIZE MATTERS HERE: this goes out as one BLE
    // notification, and a notification cannot exceed (ATT_MTU - 3) bytes.
    // macOS CoreBluetooth caps ATT_MTU at 185, so anything over ~182 bytes is
    // silently TRUNCATED and the receiver sees invalid JSON. The worst-case
    // rendering of the format below is 169 bytes; keep it that way when adding
    // fields, and re-measure rather than assuming.
    // That budget is why the gravity vector is not sent as three axes: `lx`
    // (= ax - gravX) is the quantity that actually drives the brake signal,
    // and gravX is recoverable from it as ax - lx. Gyro rates go out as whole
    // deg/s and the heap as KiB for the same reason.
    //
    // Flat and still on the desk this should read ax~0, ay~0, az~1.00,
    // lx~0.00, wx/wy/wz ~0 after calibration, trust ~1.00 and frozen 0.
    // During a real brake: lx goes negative, trust drops toward 0 and frozen
    // counts up in ms.
    // If "demo" is true NONE of the above means anything: no IMU was found and
    // "g" is a synthetic wave, not a measurement.
    uint32_t frozenMs = frozenSince ? millis() - frozenSince : 0;
    snprintf(t, sizeof(t),
             "{\"g\":%.3f,\"braking\":%s,\"demo\":%s,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,\"lx\":%.2f,"
             "\"wx\":%d,\"wy\":%d,\"wz\":%d,\"gyro\":%s,\"trust\":%.2f,\"frozen\":%u,\"heapk\":%u}",
             brakeG, brakeG > cfg.thresholdLight ? "true" : "false",
             demoMode ? "true" : "false", lastAx, lastAy, lastAz, lastLx,
             (int)lastGx, (int)lastGy, (int)lastGz, gyroOk ? "true" : "false", accelTrust,
             (unsigned)min(frozenMs, (uint32_t)65535), (unsigned)(ESP.getFreeHeap() / 1024));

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
             brakeG, brakeG > cfg.thresholdLight ? "true" : "false", demoMode ? "true" : "false");
    #endif
    
    chTelemetry->setValue(t);
    chTelemetry->notify();
  }
  
  if (otaRequested) runOta();
  checkSleep();
}
