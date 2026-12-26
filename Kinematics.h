// KinematicsEngine -- everything the brake light knows about physics.
//
// PURE C++: no Arduino.h, no Wire, no FastLED, no Serial, no millis(), no
// Preferences. It is compiled unchanged into the firmware and into a host test
// binary, which is the whole point -- the algorithm that decides whether the
// light comes on can be run against a recorded ride, or against a fixture that
// synthesises an exact 0.3 g brake, without an ESP32 anywhere in sight.
//
// THREE THINGS WERE DELIBERATELY PUSHED OUT to make that possible, and each was
// previously tangled into the middle of the math:
//
//   TIME. The engine has no clock. It accumulates its own seconds from the dt
//   it is handed, so a test can replay an hour of riding in a millisecond and
//   get bit-identical results every run. Everything that used to compare
//   against millis() -- the freeze leak, the rest timer, the lock window --
//   now measures against that accumulated time.
//
//   PERSISTENCE. The engine mutates its Calibration in RAM and raises an event
//   when something happened that is worth writing to flash. It never decides
//   when to write, because NVS wear policy is not physics.
//
//   REPORTING. Nothing here prints. Outcomes that used to go straight to
//   Serial (why a lock attempt was refused, that a mounting had moved) are
//   events plus a message string the sketch can render however it likes --
//   which is also what lets a test assert on them.
#pragma once

#include <stdint.h>
#include "Vec3.h"
#include "ImuSensor.h"

// ---- The subset of the user's Config that the algorithm actually reads ----
// Passed in per update rather than held, so there is exactly one copy of these
// values (the sketch's cfg) and no chance of the engine acting on a stale one
// after a BLE config write.
struct BrakeTuning {
  float    thresholdLight = 0.08f;  // g at which the first LEDs turn on
  float    thresholdHard  = 0.15f;  // g at which everything is lit
  uint16_t filterMs       = 100;    // low-pass time constant on the brake value
  bool     compFilter     = true;   // use the gyro for the tilt reference
  uint16_t freezeMs       = 8000;   // max gyro-only tracking before the leak
};

// ---- Per-unit calibration: the things this device learned about itself ----
//
// All of it is persisted by the sketch. Note what is NOT here any more: the
// per-axis accelerometer bias calOffX/Y/Z. A single static pose cannot
// separate bias from gravity (see StaticCalibrator), so since v0.5.1 the
// firmware has set it to zero unconditionally and never used it for anything.
// It was still being loaded from NVS, though, which meant a unit flashed with
// v0.4.0 -- where the bug produced values like calOffZ = -2.03 -- could
// restore that ruinous offset if a recalibration was rejected for motion.
// Carrying a field whose only possible values are "zero" and "wrong" is worse
// than not carrying it, so it is gone.
struct Calibration {
  Vec3     gyroBias;                // deg/s, subtracted from every gyro read
  float    accelScale = 1.0f;       // what this part reads for |a| at rest
  bool     gyroCalibrated = false;  // has a bias ever actually been measured?

  Vec3     fwd = Vec3(1, 0, 0);     // direction of travel, sensor frame, unit
  float    fwdSkew = 0;             // third moment of along-travel accel
  uint32_t fwdN = 0;                // learning events behind the estimate
  bool     fwdLocked = false;       // mounting established; stop learning
  Vec3     lockGravity;             // gravity at the moment of locking, unit

  // Forces every field into the range the algorithm can actually cope with.
  // Called after loading from NVS, where a value can arrive from a different
  // firmware version, a partial write, or a corrupt page.
  void sanitise();
};

// ---- What the engine produces ----
struct BrakeState {
  float    brakeG     = 0;            // filtered brake force, g. THE output.
  Vec3     gravity    = Vec3(0, 0, 1);// tilt reference, sensor frame
  Vec3     accel;                     // last raw accel sample, for telemetry
  Vec3     gyro;                      // last bias-corrected rate, deg/s
  float    lx          = 0;           // along-travel component of linear accel
  float    accelTrust  = 1.0f;        // 0..1 accel-correction gate
  uint32_t frozenMs    = 0;           // how long the gate has been shut
  bool     gyroOk      = false;       // gyro read and in use this sample
  bool     moving      = false;       // motion proxy, drives the sleep timer
};

// Things that happened during update() which the sketch has to act on.
// Drained with takeEvents(); each is paired with lastMessage() when it fires.
enum EngineEvent : uint8_t {
  EV_LOCK_SUCCEEDED   = 1 << 0,  // travel axis measured and locked
  EV_LOCK_FAILED      = 1 << 1,  // a LOCKFWD window closed without a result
  EV_MOUNTING_DRIFTED = 1 << 2,  // gravity moved: lock dropped, relearning
};

// ================== Static calibration pass ==================
// Split out from the engine because it is a different shape of computation:
// the engine consumes a stream forever, this consumes a fixed batch and
// returns a verdict. Splitting it also makes the verdict testable, which
// matters -- "was the unit actually still?" is the check whose absence let a
// meaningless bias get written to flash in the first place.
//
// The sketch owns the sampling loop and its delays; this owns the arithmetic.
class StaticCalibrator {
public:
  struct Result {
    bool  ok = false;             // anything usable at all?
    bool  rejectedForMotion = false;
    float accelSpread = 0;        // peak-to-peak, g, worst axis
    float gyroSpread = 0;         // peak-to-peak, deg/s, worst axis
    Vec3  gravity;                // measured gravity direction (mean accel)
    Vec3  gyroBias;               // measured zero-rate offset
    float accelScale = 1.0f;      // |mean accel|, the one separable accel error
    bool  scaleOutOfBand = false; // |a| implausible: wrong full-scale range?
    int   nAccel = 0, nGyro = 0;
    bool  haveAccel = false;      // enough accel samples to trust the result
    bool  haveGyro = false;
  };

  void begin();
  void add(const ImuSample &s);
  Result finish() const;

private:
  Vec3  accelSum_, gyroSum_;
  float aLo_[3], aHi_[3], gLo_[3], gHi_[3];
  int   nAccel_ = 0, nGyro_ = 0;
};

// ================== The engine ==================
class KinematicsEngine {
public:
  // ---- wiring ----
  void setCalibration(const Calibration &c);
  const Calibration &calibration() const { return cal_; }
  const BrakeState &state() const { return st_; }

  // Re-seed the tilt reference from the next sample. Used at boot, after a
  // calibration pass, and when an IMU reappears after being unplugged --
  // anything that means "the reference we are holding describes a different
  // situation than the one we are now in".
  void reseedGravity() { gravSeeded_ = false; frozen_ = false; }

  // Adopt the result of a static calibration pass. Returns false (changing
  // nothing) if the pass did not produce something worth keeping.
  bool applyCalibration(const StaticCalibrator::Result &r);

  // ---- the sample loop ----
  void update(const ImuSample &s, float dt, const BrakeTuning &t);

  // Forces the brake output to zero. Used by production builds in demo mode:
  // no IMU means no measurement, and a brake light that invents brake events
  // is worse than one that stays dark -- it trains the traffic behind you to
  // ignore it. Also stops a stale reading from being notified as telemetry
  // after the sensor disappears.
  void clearOutput() { st_.brakeG = 0; }

  // DEV_MODE bench aid: a synthetic brake wave for a unit with no IMU. Lives
  // here rather than in the sketch so that "what drives brakeG" has exactly
  // one home, and so a test can assert the wave never leaks into a
  // production-shaped build.
  void updateDemo(float dt, const BrakeTuning &t);

  // ---- events ----
  uint8_t takeEvents() { uint8_t e = events_; events_ = 0; return e; }
  const char *lastMessage() const { return msg_; }

  // ---- travel axis / mounting ----
  void armLock(float windowSeconds = 12.0f);
  bool lockArmed() const { return lockArmed_; }
  void unlock();                       // UNLOCKFWD: go back to learning
  bool setForward(const Vec3 &v);      // FWD x,y,z: adopt and lock a measured axis
  void resetForward();                 // discard what was learned, restart
  bool mountingDrifted() const { return mountingDrifted_; }
  void clearMountingDrift() { mountingDrifted_ = false; }

  // Peak and duration of the last lock capture, for the operator message.
  float lastLockPeak() const { return lockPeak_; }
  float lastLockDuration() const { return lockDur_; }

private:
  void updateTravelAxis(const Vec3 &h, float hmag, float yawRate, float dt);
  void lockCapture(const Vec3 &h, float hmag, float yawRate, float dt);
  void lockGiveUp(const char *why);
  void checkMounting();

  Calibration cal_;
  BrakeState  st_;

  // The engine's own clock, in seconds since construction. See the note at the
  // top: this is what makes a replay deterministic.
  float timeS_ = 0;

  bool  gravSeeded_ = false;
  bool  frozen_ = false;
  float frozenAt_ = 0;

  // Rest detection, the accelerometer's independent witness that the unit is
  // standing still. restSince_ < 0 means "not currently at rest".
  Vec3  restAccel_;
  bool  restSeeded_ = false;
  float restSince_ = -1.0f;

  // Lock capture window
  bool  lockArmed_ = false;
  float lockArmedUntil_ = 0;
  bool  lockInEvent_ = false;
  float lockQuiet_ = 0, lockDur_ = 0, lockPeak_ = 0;
  Vec3  lockSum_, lockHalf_;
  float lockHalfWeight_ = 0;

  bool  mountingDrifted_ = false;

  uint8_t events_ = 0;
  const char *msg_ = "";
};
