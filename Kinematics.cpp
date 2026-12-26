#include "Kinematics.h"

#include <math.h>

// ---- Local helpers, so this file needs nothing from Arduino.h ----
static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
static inline float clamp01(float v) { return clampf(v, 0.0f, 1.0f); }
static inline float maxf(float a, float b) { return a > b ? a : b; }
static inline float minf(float a, float b) { return a < b ? a : b; }

static const float DEG_TO_RAD_F = 0.017453293f;
static const float PI_F = 3.14159265f;

// ---- Accel-gate thresholds (dynamic, per the active profile; v0.5.2) ----
// The gate freezes the tilt reference when linear acceleration is detected,
// so a sustained brake is not filtered away as "the new gravity direction".
// The key invariant: gateHi MUST NOT exceed thresholdLight. If it does, a
// gentle brake (0.08-0.10 g in a car) sits inside the gate's transition band
// -- the reference is still being pulled toward the brake vector -- and the
// signal washes out halfway through the stop. Tying gateHi to the threshold
// guarantees the reference is fully frozen at the moment the first LED comes
// on, regardless of which profile is active. This replaced a static
// 0.05/0.12 band, which a car at 0.08 g sat right inside.
// gateLo is half of that, floored above the ~0.02 g noise floor of these
// parts so the gate does not chatter at rest.
//
// v0.6.0 FIX: the floor and the threshold could collide. With the BIKE
// profile's default thresholdLight of 0.04, a floor of 0.035 left a span of
// 0.005, which the divide-by-zero guard then widened to 0.01 -- so trust was
// still 0.50 at the exact moment the first LED came on, and the reference kept
// creeping toward the brake vector at half rate for the whole stop. The
// invariant above held for the car profile (0.08) and quietly failed for the
// one whose threshold is lowest. gateLo is now additionally held one full span
// BELOW gateHi, so trust reaches 0 at thresholdLight for every profile, and
// gateHi has a floor of its own so that gateLo can never be dragged down into
// the noise.
#define GATE_LO_FLOOR 0.035f
#define GATE_HI_FLOOR 0.030f   // keeps gateLo >= 0.02 g, the parts' noise floor
#define GATE_MIN_SPAN 0.01f    // never divide by zero if the two coincide

// ---- Travel-axis learning constants ----
// FWD_LEARN_MIN is a LEARNING threshold, not a detection threshold: braking is
// still measured all the way down to cfg.thresholdLight (0.04 g on the bike
// profile). This only decides which events are clean enough to learn the
// geometry FROM. Measured road vibration on this hardware runs about 0.08 g
// RMS per axis at 50 km/h, so 0.08 would feed mostly buzz into the learner;
// 0.12 sits above it while staying well below a real brake (0.3 g and up).
// Offline replay: raising it from 0.08 to 0.12 roughly doubled the margin
// between the learned sign evidence and the flip threshold, -0.23 to -0.55.
#define FWD_LEARN_MIN 0.12f   // g of horizontal accel below which it's noise
#define FWD_REF       0.30f   // g treated as a "full size" event for weighting
#define FWD_TAU       60.0f   // s, axis-estimate time constant (deliberately slow)
#define FWD_SKEW_TAU  120.0f  // s, sign-estimate time constant (slower still)
#define FWD_YAW_MAX   15.0f   // deg/s of yaw above which the event is a corner
#define FWD_FLIP_HYST 0.05f   // skew magnitude needed to commit to a flip

// ---- Lock capture constants ----
#define LOCK_MIN_G     0.20f   // horizontal force below this is not an event
#define LOCK_QUIET_S   0.25f   // silence that ends an event
#define LOCK_MIN_S     0.35f   // shorter than this is a pothole, not a brake
#define LOCK_MAX_S     3.00f   // longer than this is several actions merged
#define LOCK_SPREAD_D  25.0f   // the two halves must agree within this
#define LOCK_YAW_MAX   25.0f   // deg/s; a braked corner is not a straight line
// Was 20 degrees: a bike parked on its kickstand already leans 15-20, which
// unlocked perfectly good units every time they were stood up. (v0.5.2)
#define LOCK_TILT_MAX_DEG 45.0f  // gravity may move this far before unlocking

// ================== Calibration ==================
void Calibration::sanitise() {
  // A scale factor this far from 1 is not a scale factor -- it is a wrong
  // full-scale range or a corrupt read. Ignore it rather than let it distort
  // both |a|-based gates; a calibration pass will measure a fresh one.
  if (!(accelScale > 0.8f && accelScale < 1.25f)) accelScale = 1.0f;

  // A part whose zero-rate offset is really this large is faulty, and an
  // unbounded offset corrupts every subsequent reading rather than just the
  // ones that produced it.
  gyroBias.x = clampf(gyroBias.x, -100.0f, 100.0f);
  gyroBias.y = clampf(gyroBias.y, -100.0f, 100.0f);
  gyroBias.z = clampf(gyroBias.z, -100.0f, 100.0f);

  // fwd must be a unit vector; anything else silently rescales every brake
  // projection that is taken against it. A zero vector (a half-written NVS
  // page, say) falls back to the X-forward guess this firmware started with.
  if (fwd.isZero(1e-3f)) fwd = Vec3(1, 0, 0);
  else fwd = fwd.normalized();

  if (!(fwdSkew > -10.0f && fwdSkew < 10.0f)) fwdSkew = 0;

  // A lock with no gravity reference behind it cannot be checked for drift,
  // which makes it a lock that can never be wrong -- exactly the failure the
  // drift check exists to catch. Treat it as not locked.
  if (fwdLocked && lockGravity.isZero(1e-3f)) fwdLocked = false;
  if (!lockGravity.isZero(1e-3f)) lockGravity = lockGravity.normalized();
}

void KinematicsEngine::setCalibration(const Calibration &c) {
  cal_ = c;
  cal_.sanitise();
}

// ================== Static calibration pass ==================
void StaticCalibrator::begin() {
  accelSum_ = Vec3();
  gyroSum_ = Vec3();
  nAccel_ = nGyro_ = 0;
  for (int k = 0; k < 3; k++) {
    aLo_[k] = gLo_[k] = 1e9f;
    aHi_[k] = gHi_[k] = -1e9f;
  }
}

void StaticCalibrator::add(const ImuSample &s) {
  if (s.haveAccel) {
    accelSum_ += Vec3(s.ax, s.ay, s.az);
    nAccel_++;
    const float a[3] = {s.ax, s.ay, s.az};
    for (int k = 0; k < 3; k++) {
      aLo_[k] = minf(aLo_[k], a[k]);
      aHi_[k] = maxf(aHi_[k], a[k]);
    }
  }
  if (s.haveGyro) {
    gyroSum_ += Vec3(s.gx, s.gy, s.gz);
    nGyro_++;
    const float w[3] = {s.gx, s.gy, s.gz};
    for (int k = 0; k < 3; k++) {
      gLo_[k] = minf(gLo_[k], w[k]);
      gHi_[k] = maxf(gHi_[k], w[k]);
    }
  }
}

StaticCalibrator::Result StaticCalibrator::finish() const {
  Result r;
  r.nAccel = nAccel_;
  r.nGyro = nGyro_;
  r.haveAccel = nAccel_ > 100;
  r.haveGyro = nGyro_ > 100;

  // Peak-to-peak spread over the pass, the evidence for "was it actually
  // still?". Spread, not mean: a slow steady rotation has a perfectly
  // plausible mean and a spread that gives it away.
  for (int k = 0; k < 3; k++) {
    if (nAccel_ > 0) r.accelSpread = maxf(r.accelSpread, aHi_[k] - aLo_[k]);
    if (nGyro_ > 0)  r.gyroSpread  = maxf(r.gyroSpread,  gHi_[k] - gLo_[k]);
  }

  // Thresholds are peak-to-peak over a ~1 s pass and sit well above these
  // parts' noise floors (~0.01 g and ~1 deg/s) but far below any real
  // handling: 0.05 g is a nudge of the housing, 5 deg/s is a slow lean.
  if ((nAccel_ > 0 && r.accelSpread > 0.05f) ||
      (nGyro_ > 0 && r.gyroSpread > 5.0f)) {
    r.rejectedForMotion = true;
    return r;   // ok stays false: a mean taken over motion is not a bias
  }

  if (r.haveAccel) {
    Vec3 mean = accelSum_ * (1.0f / (float)nAccel_);
    float m = mean.norm();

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
    // down with it. Separating bias properly needs a multi-position tumble,
    // which this firmware does not implement. So it is not estimated at all.
    //
    // It CAN give the gravity DIRECTION, which is the tilt reference.
    r.gravity = mean;

    // And it CAN give the scale factor, because |gravity| must be 1 g and a
    // magnitude does not care which way the module is pointing. This is the
    // one accelerometer error a single static pose does separate, and it is
    // the one the two |a|-based gates depend on.
    // Only accepted inside a plausible band: outside it the reading is not a
    // scale error but a wrong full-scale range, and folding that into
    // accelScale would hide the fault instead of reporting it.
    if (m > 0.8f && m < 1.25f) {
      r.accelScale = m;
    } else {
      r.accelScale = 1.0f;
      r.scaleOutOfBand = true;
    }
  }

  if (r.haveGyro) {
    // At rest the true angular rate is exactly (0,0,0), so the sample mean IS
    // the zero-rate offset.
    r.gyroBias = gyroSum_ * (1.0f / (float)nGyro_);
  }

  r.ok = r.haveAccel || r.haveGyro;
  return r;
}

bool KinematicsEngine::applyCalibration(const StaticCalibrator::Result &r) {
  if (!r.ok) return false;

  if (r.haveAccel) {
    cal_.accelScale = r.accelScale;

    // The pass measured gravity directly, so adopt it as the tilt reference
    // rather than easing toward it from wherever the filter had drifted.
    st_.gravity = r.gravity;
    gravSeeded_ = true;

    // A recalibration usually means the module was just remounted, so the
    // learned travel axis is suspect. Keep it if it is still sensibly
    // horizontal in the new pose, otherwise start that estimate over.
    float m = r.gravity.norm();
    if (m > 1e-3f && fabsf(r.gravity.dot(cal_.fwd)) / m > 0.5f) {
      resetForward();
    }
  }

  if (r.haveGyro) {
    cal_.gyroBias = r.gyroBias;
    cal_.gyroCalibrated = true;
  }

  frozen_ = false;
  cal_.sanitise();
  return true;
}

// ================== Travel axis ==================
// The problem this solves: braking is deceleration ALONG THE DIRECTION OF
// TRAVEL, and nothing in an accelerometer reading says which body-frame axis
// that is. v0.4.0 answered it by decree ("X points forward"). Mounted any
// other way, a 0.3 g brake landed on an axis nobody was looking at.
//
// Gravity already gives us one axis for free: the tilt reference is the
// vertical, so travel must lie in the plane perpendicular to it. That leaves a
// direction within that plane, which is learned in two separate parts:
//
//   AXIS (which line): braking and accelerating both act along the travel
//   line, cornering acts across it. Feed each horizontal acceleration event
//   into a power iteration -- with its sign folded away, so a brake and a
//   launch reinforce the same line rather than cancelling -- and the estimate
//   converges on the direction carrying the most longitudinal energy.
//
//   SIGN (which way along it): this cannot be had from the accelerometer's
//   geometry at all, because +fwd and -fwd fit the data equally well. It comes
//   from an asymmetry of the vehicle instead: bicycles brake far harder than
//   they accelerate (0.3-0.6 g against 0.1-0.2 g), so the distribution of
//   along-travel acceleration is skewed, with its heavy tail on the braking
//   side. fwdSkew measures exactly that asymmetry; a positive value means the
//   heavy tail sits on +fwd, i.e. fwd points backwards, and it is flipped.
//
// Cornering is the one thing that would corrupt the axis estimate, since
// lateral acceleration is perpendicular to travel and would drag the estimate
// 90 degrees off. It is rejected using the gyro: a turn has yaw rate about the
// gravity axis, straight-line braking has essentially none.

// Discards whatever was learned and restarts from a horizontal guess. Simply
// resetting to (1,0,0) is not good enough: mounted with X vertical that guess
// is parallel to gravity, which is the one direction travel cannot lie along,
// and the re-orthogonalisation would immediately annihilate it. So pick the
// body axis that gravity leans on LEAST and make it horizontal.
void KinematicsEngine::resetForward() {
  const Vec3 &g = st_.gravity;
  float ax = fabsf(g.x), ay = fabsf(g.y), az = fabsf(g.z);

  if (ax <= ay && ax <= az)  cal_.fwd = Vec3(1, 0, 0);
  else if (ay <= az)         cal_.fwd = Vec3(0, 1, 0);
  else                       cal_.fwd = Vec3(0, 0, 1);

  if (g.norm2() > 1e-6f) {
    Vec3 h = cal_.fwd.rejectFrom(g);
    if (!h.isZero()) cal_.fwd = h.normalized();
  }
  cal_.fwdSkew = 0;
  cal_.fwdN = 0;   // back to fast learning: no evidence behind this guess

  // A repositioned module must actually be allowed to LEARN again. Leaving
  // fwdLocked true while discarding the axis would freeze a wrong guess
  // forever: updateTravelAxis() returns immediately when locked, so the unit
  // would never recover without a factory reset. (v0.5.2)
  cal_.fwdLocked = false;
  mountingDrifted_ = false;
}

void KinematicsEngine::updateTravelAxis(const Vec3 &h, float hmag,
                                        float yawRate, float dt) {
  // A locked mounting is a measured fact, not a running estimate. Everything
  // below -- including the third-moment sign inference this firmware has been
  // shown to get wrong in a car -- is for units that still have to work out
  // how they hang.
  if (cal_.fwdLocked) return;
  if (hmag < FWD_LEARN_MIN) return;          // nothing but noise
  if (fabsf(yawRate) > FWD_YAW_MAX) return;  // cornering, not longitudinal

  // Signed projection of this event onto the current estimate. Negative means
  // deceleration (see the sign convention in update()).
  float s = h.dot(cal_.fwd);

  if (cal_.fwdN < 0xFFFFFFFFUL) cal_.fwdN++;

  // ---- Adaptive gain ----
  // max(1/n, dt/tau) is the running-mean gain with an EMA floor: for the first
  // events 1/n dominates, so the estimate is essentially the average of what
  // it has seen and converges within a few minutes of riding; once n passes
  // tau/dt it hands over to the fixed EMA and the estimate stops chasing
  // individual rides. Without this the fixed EMA alone needed roughly half an
  // hour to swing 90 degrees, which is most of a first ride spent measuring
  // braking on the wrong axis.
  float gain = maxf(1.0f / (float)cal_.fwdN, minf(1.0f, dt / FWD_TAU));

  // ---- Axis: power iteration with the sign folded away ----
  float sgn = (s >= 0) ? 1.0f : -1.0f;
  float w = gain * minf(1.0f, hmag / FWD_REF);
  cal_.fwd += (h * (sgn / hmag) - cal_.fwd) * w;

  // ---- Re-orthogonalise against gravity and renormalise ----
  // Travel is horizontal by definition; drift out of that plane is error.
  if (st_.gravity.norm2() > 1e-6f) cal_.fwd = cal_.fwd.rejectFrom(st_.gravity);

  if (cal_.fwd.norm() < 1e-3f) {
    // Degenerate: the estimate collapsed onto the gravity axis. Restart rather
    // than propagate a zero vector.
    resetForward();
    return;
  }
  cal_.fwd = cal_.fwd.normalized();

  // ---- Sign: running third moment, clamped ----
  // The clamp stops one violent event (a pothole, a dropped bike) from
  // deciding the orientation on its own; the sign has to be earned across many
  // events, which is why FWD_SKEW_TAU is minutes rather than seconds.
  float u = clampf(s / FWD_REF, -1.5f, 1.5f);
  float skewGain = maxf(1.0f / (float)cal_.fwdN, minf(1.0f, dt / FWD_SKEW_TAU));
  cal_.fwdSkew += (u * u * u - cal_.fwdSkew) * skewGain;

  // Heavy tail on +fwd means +fwd is where the hard events point, i.e. it is
  // the braking direction, i.e. fwd is currently reversed. Flip it, and flip
  // the accumulated evidence with it so the estimate stays consistent.
  if (cal_.fwdSkew > FWD_FLIP_HYST) {
    cal_.fwd = -cal_.fwd;
    cal_.fwdSkew = -cal_.fwdSkew;
  }
}

bool KinematicsEngine::setForward(const Vec3 &v) {
  if (v.norm() < 1e-3f) return false;
  cal_.fwd = v.normalized();

  // Travel is horizontal by definition, and a hand-supplied vector has no
  // reason to respect that. Project out whatever leans along gravity rather
  // than trusting the caller, exactly as the learner does after every update.
  if (st_.gravity.norm2() > 1e-6f) {
    Vec3 h = cal_.fwd.rejectFrom(st_.gravity);
    if (h.norm() > 1e-3f) cal_.fwd = h.normalized();
  }

  // A hand-supplied axis is a measurement too -- from a GPS calibration ride,
  // usually -- so it locks like one rather than being left for the learner to
  // drift away from.
  cal_.fwdLocked = true;
  cal_.lockGravity = st_.gravity.normalized();
  cal_.fwdSkew = 0;
  cal_.fwdN = 0;
  mountingDrifted_ = false;
  return true;
}

void KinematicsEngine::unlock() {
  cal_.fwdLocked = false;
  cal_.fwdN = 0;
  cal_.fwdSkew = 0;
  mountingDrifted_ = false;
}

// ================== Locking the mounting ==================
// The install procedure's second step. armLock() opens a capture window; the
// rider then brakes once, hard; the strongest horizontal specific force inside
// that window becomes the travel axis.
//
// ARM FIRST, BRAKE SECOND, and not the other way round. Taking the peak from
// the seconds BEFORE the command would be friendlier -- brake, then press --
// but it cannot tell a hard brake from a hard pull-away, and getting that
// backwards is precisely the failure this whole mechanism exists to avoid.
// With the window opening on the command, "the next big thing" is known to be
// the brake the procedure just asked for.
void KinematicsEngine::armLock(float windowSeconds) {
  lockArmed_ = true;
  lockArmedUntil_ = timeS_ + windowSeconds;
  lockInEvent_ = false;
  lockQuiet_ = lockDur_ = lockPeak_ = 0;
  lockSum_ = Vec3();
  lockHalf_ = Vec3();
  lockHalfWeight_ = 0;
}

void KinematicsEngine::lockGiveUp(const char *why) {
  lockArmed_ = false;
  lockInEvent_ = false;
  msg_ = why;
  events_ |= EV_LOCK_FAILED;
}

void KinematicsEngine::lockCapture(const Vec3 &h, float hmag,
                                   float yawRate, float dt) {
  if (!lockArmed_) return;

  bool active = hmag > LOCK_MIN_G && fabsf(yawRate) < LOCK_YAW_MAX;
  if (active) {
    lockInEvent_ = true;
    lockQuiet_ = 0;
    lockDur_ += dt;
    lockPeak_ = maxf(lockPeak_, hmag);
    // Running vector sums weighted by |h|*dt: a direction taken from one 10 ms
    // sample is noise, and weighting by magnitude lets the strong middle of a
    // brake outvote its ragged edges.
    float w = hmag * dt;
    lockSum_ += h * w;
    // The second half accumulates once the event is past LOCK_MIN_S, which is
    // a usable stand-in for "halfway" without buffering every sample.
    if (lockDur_ > LOCK_MIN_S) {
      lockHalf_ += h * w;
      lockHalfWeight_ += w;
    }
    if (lockDur_ > LOCK_MAX_S) lockGiveUp("event ran too long -- several actions merged");
    return;
  }

  if (lockInEvent_) {
    lockQuiet_ += dt;
    if (lockQuiet_ < LOCK_QUIET_S) return;      // a dip, not the end
  } else {
    if (timeS_ < lockArmedUntil_) return;       // still waiting for the brake
    lockGiveUp("no braking seen in the window");
    return;
  }

  // ---- the event ended: judge it ----
  if (lockDur_ < LOCK_MIN_S) { lockGiveUp("event too short -- a bump, not a brake"); return; }
  float n = lockSum_.norm();
  if (n < 1e-6f) { lockGiveUp("no usable direction"); return; }

  // Consistency: a brake pushes the same way from start to finish. A window
  // holding a brake, a steering input and a pull-away does not, and that is
  // exactly the case that otherwise locks the axis 150 degrees out. Measured
  // on real drives this is what turns the failures into refusals.
  if (lockHalfWeight_ > 1e-6f && lockHalf_.norm() > 1e-6f) {
    if (lockSum_.angleDeg(lockHalf_) > LOCK_SPREAD_D) {
      lockGiveUp("not one clean action -- direction moved during the event");
      return;
    }
  }

  // Sign: the accelerometer reads specific force, so a deceleration of
  // magnitude D along +fwd appears as -D*fwd. The captured vector points
  // BACKWARDS along travel, and fwd is its negative.
  cal_.fwd = -(lockSum_ * (1.0f / n));
  cal_.lockGravity = st_.gravity.normalized();
  cal_.fwdLocked = true;
  cal_.fwdSkew = 0;
  cal_.fwdN = 0;

  lockArmed_ = false;
  lockInEvent_ = false;
  mountingDrifted_ = false;
  msg_ = "travel axis locked";
  events_ |= EV_LOCK_SUCCEEDED;
}

// Has the module been knocked or remounted since it was locked?
//
// Checked only while genuinely at rest, because that is the only time gravity
// is measured rather than inferred: during a ride the reference carries the
// filter's lag and any residual gyro drift, and judging a mounting by it would
// unlock a perfectly good unit halfway down a hill.
void KinematicsEngine::checkMounting() {
  if (!cal_.fwdLocked) return;
  if (st_.gravity.isZero() || cal_.lockGravity.isZero()) return;
  if (st_.gravity.angleDeg(cal_.lockGravity) <= LOCK_TILT_MAX_DEG) return;

  cal_.fwdLocked = false;
  cal_.fwdN = 0;
  cal_.fwdSkew = 0;
  mountingDrifted_ = true;
  msg_ = "mounting moved since locking: relearning the travel axis";
  events_ |= EV_MOUNTING_DRIFTED;
}

// ================== The sample loop ==================
void KinematicsEngine::update(const ImuSample &s, float dt, const BrakeTuning &t) {
  if (!s.haveAccel) return;   // a dropped transfer is not a measurement
  timeS_ += dt;

  const Vec3 a(s.ax, s.ay, s.az);
  st_.accel = a;

  // First real sample after boot, calibration or an IMU (re)appearing: the
  // sensor is wherever it is mounted, so take its reading as the tilt
  // reference outright instead of easing toward it from an assumed +Z.
  if (!gravSeeded_) {
    st_.gravity = a;
    gravSeeded_ = true;
    // The stored travel axis was learned in this same frame, but if it now
    // lies close to the measured gravity (module remounted on a different
    // face) it is meaningless -- start that estimate over.
    float gn = a.norm();
    if (gn > 1e-3f && fabsf(a.dot(cal_.fwd)) / gn > 0.9f) resetForward();
  }

  // Motion proxy for the sleep logic: the L1 norm (sum of absolute values) of
  // the raw accel vector, not the true (rotation-invariant) L2 magnitude --
  // it's a cheap proxy that "hovers near 1 at rest, deviates under any motion
  // or reorientation", which is all the sleep timer needs. Contrast with `mag`
  // below, which deliberately uses the true L2 norm because the tilt-rejection
  // math depends on exact rotation-invariance.
  st_.moving = fabsf(a.normL1() - 1.0f) > 0.06f;

  // The true L2 norm of the raw reading, and the same norm divided by what
  // this part reads at rest. Everything downstream that reasons about "is |a|
  // still exactly 1 g, as a pure rotation demands?" must use magN, never mag:
  // an uncorrected 3.7% scale error otherwise reads as a permanent 0.037 g of
  // linear acceleration that no attitude change can ever account for.
  const float mag = a.norm();
  const float magN = mag / cal_.accelScale;

  // ================= COMPLEMENTARY FILTER =================
  // The tilt reference is the gravity-reaction vector expressed in the
  // sensor's own (rotating) frame. Two independent ways to track it:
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
  // The correction weight is gated on how much linear acceleration the accel
  // appears to be carrying (see below).
  const bool haveGyro = t.compFilter && s.haveGyro;
  st_.gyroOk = haveGyro;

  Vec3 w;
  if (haveGyro) {
    w = Vec3(s.gx, s.gy, s.gz) - cal_.gyroBias;
    st_.gyro = w;

    // Forward-Euler step of dg/dt = -(omega x g).
    const Vec3 r = w * DEG_TO_RAD_F;
    const float n0 = st_.gravity.norm();
    Vec3 p = st_.gravity - r.cross(st_.gravity) * dt;

    // A true rotation preserves length; forward-Euler does not (it inflates it
    // by sqrt(1 + |omega*dt|^2) per step, which at 100 Hz and 300 deg/s
    // compounds to several percent per second). Rescale back to the
    // pre-rotation length -- note this restores the OLD length rather than
    // forcing 1.0 g, so an accel scale-factor error stays out of the loop.
    const float n1 = p.norm();
    if (n1 > 1e-6f) p *= n0 / n1;
    st_.gravity = p;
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
  //
  // NOTE `d` is taken BEFORE the accel correction below and reused all the way
  // down to the brake projection. That ordering is deliberate and load-bearing:
  // correcting the reference first and then subtracting would fold part of
  // this sample's own acceleration into the reference it is measured against,
  // shrinking every brake by the correction weight.
  const Vec3 d = a - st_.gravity;
  const float linVec = d.norm();
  const float linMag = sqrtf(2.0f * maxf(0.0f, magN - 1.0f));
  const float lin = maxf(linVec, linMag);

  // Dynamic gate: fully frozen by the time the brake light comes on,
  // regardless of profile. See the note by GATE_LO_FLOOR.
  const float gateHi = maxf(t.thresholdLight, GATE_HI_FLOOR);
  const float gateLo = minf(maxf(GATE_LO_FLOOR, 0.5f * gateHi),
                            gateHi - GATE_MIN_SPAN);
  float trust = clamp01(1.0f - (lin - gateLo) / (gateHi - gateLo));

  // Without a gyro there is no second source: the accel is the only tilt
  // reference there is, so gating it would freeze the estimate forever.
  // Falls back exactly to the v0.3 accel-only behaviour.
  if (!haveGyro) trust = 1.0f;

  // ---- Bounded freeze: the leak ----
  // While the gate is shut the reference runs on the gyro alone, which is what
  // holds a long brake up instead of filtering it away. It cannot last: a
  // residual bias of b deg/s tilts the reference by b*t degrees, injecting
  // sin(b*t) g of phantom brake force. So after freezeMs the gate is forced
  // back open over a second window of the same length (leak ramps 0->1 across
  // [freezeMs, 2*freezeMs]), re-anchoring the reference on the accel.
  // At the 8 s default and a typical post-calibration bias under 0.5 deg/s the
  // accumulated error stays around 4 deg ~= 0.07 g -- long enough for a
  // sustained descent, short enough that drift never runs away.
  if (haveGyro && trust < 0.05f) {
    if (!frozen_) { frozen_ = true; frozenAt_ = timeS_; }
    const float frozenS = timeS_ - frozenAt_;
    const float window = maxf(0.001f, t.freezeMs / 1000.0f);
    trust = maxf(trust, clamp01((frozenS - window) / window));
  } else {
    frozen_ = false;
  }
  st_.accelTrust = trust;
  st_.frozenMs = frozen_ ? (uint32_t)((timeS_ - frozenAt_) * 1000.0f) : 0;

  // Accel correction step: the same tau = 2 s EMA as before, scaled by the
  // gate. trust = 1 gives the ungated behaviour, trust = 0 leaves the
  // gyro-propagated reference untouched.
  st_.gravity += (a - st_.gravity) * (minf(1.0f, dt / 2.0f) * trust);

  // ---- Opportunistic gyro bias tracking ----
  // At genuine rest, whatever the gyro still reports IS its bias, so nudge the
  // offset toward it. Runtime only -- the sketch deliberately does not write
  // this to NVS, to avoid flash wear on every stop at a traffic light; the
  // boot calibration is what persists a bias.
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
  // 0.3 g/s and is rejected here, whatever the gyro says.
  if (!restSeeded_) { restAccel_ = a; restSeeded_ = true; }
  const Vec3 rd = a - restAccel_;
  const float rmove = rd.norm();
  restAccel_ += rd * minf(1.0f, dt / 0.3f);

  // Deliberately a RAW-magnitude plausibility band and not the normalised
  // |magN - 1| < 0.03 test used below. That test divides by accelScale, and
  // accelScale is one of the things learned here, so gating the learner on it
  // deadlocks any unit that starts with the wrong value -- which is every unit
  // that has not been calibrated. Replaying the 0807 recordings through both
  // versions is what caught this: with the normalised test in front,
  // |a| = 1.037 fails the 0.03 tolerance on every single sample, the tracker
  // never fires once, and the "self-healing" path is exactly as broken as the
  // v0.5.0 one it replaced.
  const bool still = rmove < 0.02f && mag > 0.8f && mag < 1.25f;
  if (!still) restSince_ = -1.0f;
  else if (restSince_ < 0) restSince_ = timeS_;

  // Two seconds of continuous stillness before anything is believed: it costs
  // nothing (a stop at a light lasts far longer) and it rules out the one
  // motion that can briefly mimic rest, a swing through the top of its arc.
  const bool settled = restSince_ >= 0 && (timeS_ - restSince_) > 2.0f;

  // The gyro bias additionally requires the specific force to BE gravity, and
  // that test is worth normalising: what it rules out is a steady corner,
  // where the module can hold a constant attitude (gravity still in the body
  // frame, so `still` passes) while genuinely yawing -- and the centripetal
  // force that necessarily accompanies it pushes |a| above 1. A straight-line
  // acceleration passes, which is correct: it does not rotate the module, so
  // whatever the gyro reads there really is bias.
  if (settled && haveGyro && fabsf(magN - 1.0f) < 0.03f) {
    // Two-speed convergence. A large residual is a broken state, not a drift,
    // and must not take ten minutes to clear: pull it in with tau = 2 s until
    // it is under 3 deg/s, then fall back to tau = 20 s so ordinary thermal
    // drift is tracked without the estimate twitching at every stop.
    const float resid = maxf(maxf(fabsf(w.x), fabsf(w.y)), fabsf(w.z));
    cal_.gyroBias += w * minf(1.0f, dt / (resid > 3.0f ? 2.0f : 20.0f));
    cal_.gyroBias.x = clampf(cal_.gyroBias.x, -100.0f, 100.0f);
    cal_.gyroBias.y = clampf(cal_.gyroBias.y, -100.0f, 100.0f);
    cal_.gyroBias.z = clampf(cal_.gyroBias.z, -100.0f, 100.0f);
  }

  // Same opportunity, weaker evidence needed: a gravity vector that is holding
  // still but does not have length 1 g IS the scale error, and nothing else
  // has to be true for that to follow. Hence `settled` alone -- not the
  // magnitude test above (see why), and not haveGyro either, since rest here
  // is established by the accelerometer and an accel-only build needs this
  // correction just as much: the tilt-rejection gate is where the error lands.
  // Two-speed for the same reason as the bias: a wrong value is a broken state
  // that must clear in seconds, while a converged one should barely move (this
  // is silicon, not weather).
  if (settled) {
    const float aS = minf(1.0f, dt / (fabsf(mag - cal_.accelScale) > 0.01f ? 5.0f : 60.0f));
    cal_.accelScale = clampf(cal_.accelScale + (mag - cal_.accelScale) * aS, 0.8f, 1.25f);
    // The only honest moment to judge a mounting: at rest the tilt reference
    // IS gravity, so this is where a moved module can be told from a filter
    // that has merely drifted.
    checkMounting();
  }

  // ---- Project onto the direction of travel ----
  // d = a - grav is the gravity-free (linear) acceleration; splitting it
  // against the learned travel axis gives the longitudinal component that
  // drives the brake signal, and the horizontal remainder that feeds the axis
  // learner. The only geometric assumption left is that travel is horizontal.
  //
  // Sign convention: the accelerometer measures specific force a_true - g_true,
  // so a deceleration of magnitude D along +fwd contributes -D*fwd to the
  // reading. Braking is therefore NEGATIVE along fwd.
  const float lx = d.dot(cal_.fwd);
  st_.lx = lx;

  // Horizontal part of d with the longitudinal part removed is where cornering
  // and axis learning live.
  const Vec3 h = d.rejectFrom(st_.gravity);
  const float hmag = h.norm();

  // Yaw rate = component of the angular velocity about the gravity axis. Only
  // meaningful with a gyro; without one, cornering cannot be told apart from
  // braking and the axis learner has to stay switched off entirely.
  if (haveGyro && st_.gravity.norm2() > 1e-6f) {
    const float yaw = w.dot(st_.gravity) / st_.gravity.norm();
    lockCapture(h, hmag, yaw, dt);
    updateTravelAxis(h, hmag, yaw, dt);
  } else if (lockArmed_ && !lockInEvent_ && timeS_ >= lockArmedUntil_) {
    // The lock window must also time out WITHOUT a gyro, or a unit whose gyro
    // is absent (or whose compFilter is off) stays permanently armed, with
    // farm:true in its devinfo, until the next reboot. (v0.5.2)
    lockGiveUp("no braking seen in the window");
  }

  // braking = deceleration along the direction of travel
  float raw = maxf(0.0f, -lx);

  // ---- Tilt-rejection (magnitude gate) ----
  // Physical model: the accelerometer measures the specific force vector
  // a = g_hat + a_lin, where g_hat is the (unit, 1g) reaction to gravity in
  // the sensor's current orientation, and a_lin is the vehicle's true
  // kinematic acceleration in the inertial frame.
  //   |a|^2 = 1 + 2(g_hat . a_lin) + |a_lin|^2
  // On level ground with braking purely along the horizontal direction of
  // travel, g_hat (vertical) and a_lin (horizontal) are ~orthogonal, so the
  // cross term vanishes and, with lx ~= |a_lin| for lx >= 0:
  //   |a| ~= sqrt(1 + lx^2)  =>  bump := |a| - 1 ~= lx^2 / 2
  // (Taylor: sqrt(1+x) - 1 ~= x/2 for small x, here x = lx^2, error O(lx^4).)
  // Pure ROTATION (tilting the housing) has a_lin = 0: it only redistributes
  // g_hat's components across the axes (so lx can swing hard), but |a| stays
  // exactly 1 -- so the bump predicted by the lx-only formula will NOT show up
  // in the measured |a|. `confidence` is the ratio of measured bump to the
  // bump a real deceleration of this size should have produced; genuine
  // braking scores ~1, a pure tilt scores ~0, and raw is scaled accordingly.
  //
  // Known assumption to validate: this derivation assumes g_hat and a_lin are
  // orthogonal, which only holds exactly on level ground with travel-axis-
  // aligned braking. On a slope, or for lateral/vertical accelerations, the
  // cross term is nonzero and the confidence estimate picks up a (typically
  // small, sign-dependent) systematic bias.
  //
  // With the complementary filter in front of it this gate is no longer the
  // primary tilt defence (the gyro now tracks rotations directly), but it is
  // kept as the drift backstop: if the frozen reference drifts, lx grows while
  // the measured |a| stays at 1, confidence collapses, and the phantom brake
  // signal is suppressed until the leak re-anchors the reference.
  // Note magN comes from the CURRENT raw sample only (not the reference), so
  // unlike lx it needs no convergence time and is immune to the filter's lag.
  const float actualBump = maxf(0.0f, magN - 1.0f);
  const float expectedBump = maxf(1e-4f, 0.5f * lx * lx);
  raw *= clamp01(actualBump / expectedBump);

  // ---- Output low-pass ----
  // EMA against bumps and vibration, tau = filterMs/1000 seconds:
  //     y[n] = y[n-1] + alpha * (x[n] - y[n-1]),  alpha = min(1, dt / tau)
  // the forward-Euler discretisation of dy/dt = (x - y) / tau, valid while
  // dt << tau. The loop runs at ~100 Hz (dt ~= 0.01 s) against a tau of
  // 0.1-0.18 s, so that holds with an order of magnitude to spare.
  // filterMs is floored at 1 because a zero would divide by zero here; the
  // config validator rejects it long before, this is the belt to that braces.
  const float tauMs = maxf(1.0f, (float)t.filterMs);
  st_.brakeG += (raw - st_.brakeG) * minf(1.0f, dt * 1000.0f / tauMs);
}

// ================== Demo wave (DEV_MODE bench aid) ==================
// Simulated brake wave, purely for demoing without hardware:
// - force(t) = 0.1 + 0.35 * (0.5 + 0.5*sin(0.37 t)) is a slow envelope
//   oscillating between 0.1 g and 0.45 g with period 2*pi/0.37 ~= 17.0 s.
// - Every 4 s (wave = t mod 4), for the first 1.2 s of that window, a single
//   half-sine pulse sin(wave/1.2 * pi) (argument sweeps 0..pi, so the pulse
//   rises smoothly from 0 to a peak and back to 0) is scaled by force(t) to
//   produce one synthetic braking event per cycle.
void KinematicsEngine::updateDemo(float dt, const BrakeTuning &t) {
  timeS_ += dt;
  const float wave = fmodf(timeS_, 4.0f);
  const float force = 0.1f + 0.35f * (0.5f + 0.5f * sinf(timeS_ * 0.37f));
  const float sim = (wave < 1.2f) ? force * sinf(wave / 1.2f * PI_F) : 0.0f;
  const float tauMs = maxf(1.0f, (float)t.filterMs);
  st_.brakeG += (sim - st_.brakeG) * minf(1.0f, dt * 1000.0f / tauMs);
}
