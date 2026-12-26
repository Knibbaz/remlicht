// Host tests for the brake algorithm, the JSON reader and the config
// validator. Build and run with:  make -C test
//
// No ESP32, no IMU, no BLE. The engine takes a stream of ImuSamples and its
// own dt, so a ride is a for-loop and an hour of riding costs milliseconds.
//
// WHAT THESE ARE FOR. Every bug in the v0.5.x changelog was found by flashing
// a device, going for a ride, and reading the telemetry afterwards. The ones
// below are the same failures written down as assertions, so the next person
// to touch the complementary filter finds out in a second rather than at a
// junction. Where a test encodes a specific historical bug it says so.

#include "../Kinematics.h"
#include "../Settings.h"
#include "../Json.h"

#include <cstdio>
#include <cstring>
#include <cmath>
#include <initializer_list>

static const float DEG2RAD = 0.017453293f;

// ================== a very small test framework ==================
static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                            \
  do {                                                                         \
    g_checks++;                                                                \
    if (!(cond)) {                                                             \
      g_failures++;                                                            \
      printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);                 \
    }                                                                          \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                  \
  do {                                                                         \
    g_checks++;                                                                \
    const double va = (a), vb = (b);                                           \
    if (!(std::fabs(va - vb) <= (tol))) {                                      \
      g_failures++;                                                            \
      printf("  FAIL %s:%d  %s = %.6f, expected %.6f +/- %.6f\n",              \
             __FILE__, __LINE__, #a, va, vb, (double)(tol));                   \
    }                                                                          \
  } while (0)

static void beginTest(const char *name) { printf("== %s\n", name); }

// ================== fixtures ==================

// Builds one raw sensor reading.
//   up   unit vector pointing along world-UP expressed in the SENSOR frame.
//        At rest the accelerometer reads the gravity REACTION, i.e. +1 g along
//        world-up. A module mounted Z-down therefore reads az = -1.
//   lin  the vehicle's linear acceleration in the sensor frame, in g. A
//        deceleration of D along the travel axis fwd contributes -D*fwd.
//   gyro raw angular rate in deg/s, INCLUDING whatever bias the part has.
//   scale the part's accelerometer scale error; this prototype reads 1.037.
static ImuSample sample(const Vec3 &up, const Vec3 &lin, const Vec3 &gyro,
                        float scale = 1.0f, bool haveGyro = true) {
  ImuSample s;
  const Vec3 a = (up + lin) * scale;
  s.ax = a.x; s.ay = a.y; s.az = a.z;
  s.haveAccel = true;
  s.gx = gyro.x; s.gy = gyro.y; s.gz = gyro.z;
  s.haveGyro = haveGyro;
  return s;
}

static BrakeTuning bikeTuning() {
  BrakeTuning t;
  t.thresholdLight = 0.08f;   // car/auto profile default
  t.thresholdHard  = 0.15f;
  t.filterMs       = 100;
  t.compFilter     = true;
  t.freezeMs       = 8000;
  return t;
}

static const float DT = 0.01f;   // the firmware's ~100 Hz sample loop

// Runs the engine for `seconds` with a constant situation.
static void run(KinematicsEngine &e, const BrakeTuning &t, float seconds,
                const Vec3 &up, const Vec3 &lin, const Vec3 &gyro,
                float scale = 1.0f) {
  const int n = (int)(seconds / DT);
  for (int i = 0; i < n; i++) e.update(sample(up, lin, gyro, scale), DT, t);
}

// ================== Vec3 ==================
static void testVec3() {
  beginTest("Vec3 geometry");

  const Vec3 x(1, 0, 0), y(0, 1, 0), z(0, 0, 1);
  CHECK_NEAR(x.dot(y), 0.0, 1e-6);
  CHECK_NEAR(x.cross(y).z, 1.0, 1e-6);
  CHECK_NEAR(Vec3(3, 4, 0).norm(), 5.0, 1e-6);
  CHECK_NEAR(Vec3(3, 4, 0).normL1(), 7.0, 1e-6);
  CHECK_NEAR(x.angleDeg(y), 90.0, 1e-3);
  CHECK_NEAR(x.angleDeg(-x), 180.0, 1e-3);

  // angleDeg must not produce NaN when the dot product lands just outside
  // [-1,1] through rounding -- acos(1.0000001) is NaN, and a NaN angle in
  // checkMounting() would compare false and silently disable the drift check.
  const Vec3 a = Vec3(0.577f, 0.577f, 0.577f).normalized();
  CHECK(!std::isnan(a.angleDeg(a)));
  CHECK_NEAR(a.angleDeg(a), 0.0, 1e-2);

  // rejectFrom removes exactly the component along the axis
  const Vec3 v(1, 2, 3);
  const Vec3 r = v.rejectFrom(z);
  CHECK_NEAR(r.z, 0.0, 1e-6);
  CHECK_NEAR(r.x, 1.0, 1e-6);

  // A zero vector has no direction; normalized() must return zero, not NaN.
  CHECK(Vec3(0, 0, 0).normalized().isZero());
  CHECK(!std::isnan(Vec3(0, 0, 0).normalized().x));
}

// ================== JSON ==================
static void testJson() {
  beginTest("JSON reader");

  const char *doc =
      "{\"profile\":1,\"thLight\":0.04,\"alwaysOn\":true,\"alias\":\"My bike\"}";

  float f = 0;
  CHECK(jsonGetFloat(doc, "thLight", &f));
  CHECK_NEAR(f, 0.04, 1e-6);

  bool b = false;
  CHECK(jsonGetBool(doc, "alwaysOn", &b));
  CHECK(b == true);

  char s[24] = {0};
  CHECK(jsonGetString(doc, "alias", s, sizeof(s)));
  CHECK(strcmp(s, "My bike") == 0);

  // Absent key: reports failure and does not touch the output. This is what
  // lets the config write path keep the current value for keys the app did
  // not send.
  f = 123.0f;
  CHECK(!jsonGetFloat(doc, "nosuch", &f));
  CHECK_NEAR(f, 123.0, 1e-6);

  // ---- REGRESSION: the whitespace bug ----
  // jsonGetB used to test  indexOf("true") == indexOf(':') + 1, so a single
  // space after the colon made a true value read as FALSE -- not as the
  // caller's default, but as the opposite of what was sent.
  b = false;
  CHECK(jsonGetBool("{\"alwaysOn\" : true}", "alwaysOn", &b));
  CHECK(b == true);
  b = true;
  CHECK(jsonGetBool("{ \"alwaysOn\" :\n false }", "alwaysOn", &b));
  CHECK(b == false);

  // Whitespace everywhere else too
  f = 0;
  CHECK(jsonGetFloat("{ \"thLight\" : 0.25 , \"x\":1 }", "thLight", &f));
  CHECK_NEAR(f, 0.25, 1e-6);

  // ---- REGRESSION: a key matching inside a string VALUE ----
  // The old reader searched the raw text for "profile" and read past the next
  // colon, so an alias containing a key name hijacked the lookup.
  const char *tricky = "{\"alias\":\"profile\\\":9,\\\"x\",\"profile\":1}";
  f = 0;
  CHECK(jsonGetFloat(tricky, "profile", &f));
  CHECK_NEAR(f, 1.0, 1e-6);

  // Key order must not matter, in either direction
  f = 0;
  CHECK(jsonGetFloat("{\"z\":1,\"y\":2,\"thLight\":0.07}", "thLight", &f));
  CHECK_NEAR(f, 0.07, 1e-6);

  // A key must match in full: "th" must not match "thLight"
  CHECK(!jsonGetFloat(doc, "th", &f));
  CHECK(!jsonGetFloat(doc, "profil", &f));

  // Type discipline: a boolean is not a number, and a number is not a boolean.
  // Without this, `null` and `true` both parsed as a perfectly plausible 0.
  CHECK(!jsonGetFloat("{\"a\":true}", "a", &f));
  CHECK(!jsonGetFloat("{\"a\":null}", "a", &f));
  CHECK(!jsonGetBool("{\"a\":1}", "a", &b));

  // Malformed documents are rejected rather than half-read
  CHECK(!jsonGetFloat("not json", "a", &f));
  CHECK(!jsonGetFloat("{\"a\":", "a", &f));
  CHECK(!jsonGetFloat("", "a", &f));
  CHECK(jsonFindValue("{}", "a") == nullptr);

  // Nested values are skipped correctly, including braces inside strings
  f = 0;
  CHECK(jsonGetFloat("{\"o\":{\"a\":1},\"arr\":[1,2,{\"b\":3}],\"v\":5}", "v", &f));
  CHECK_NEAR(f, 5.0, 1e-6);
  f = 0;
  CHECK(jsonGetFloat("{\"s\":\"}}}\",\"v\":6}", "v", &f));
  CHECK_NEAR(f, 6.0, 1e-6);

  // String escapes
  memset(s, 0, sizeof(s));
  CHECK(jsonGetString("{\"a\":\"q\\\"uote\"}", "a", s, sizeof(s)));
  CHECK(strcmp(s, "q\"uote") == 0);
  memset(s, 0, sizeof(s));
  CHECK(jsonGetString("{\"a\":\"caf\\u00e9\"}", "a", s, sizeof(s)));
  CHECK(strcmp(s, "caf\xc3\xa9") == 0);          // UTF-8 e-acute
  memset(s, 0, sizeof(s));
  CHECK(jsonGetString("{\"a\":\"\\ud83d\\ude00\"}", "a", s, sizeof(s)));  // emoji
  CHECK(strcmp(s, "\xf0\x9f\x98\x80") == 0);

  // Overlong values truncate without overrunning and stay NUL-terminated
  char small[8];
  memset(small, 0x7F, sizeof(small));
  CHECK(jsonGetString("{\"a\":\"abcdefghijklmnop\"}", "a", small, sizeof(small)));
  CHECK(strlen(small) == sizeof(small) - 1);
  CHECK(small[sizeof(small) - 1] == '\0');
}

// ================== Config validation ==================
static void testConfigValidation() {
  beginTest("config validation");

  Config c;
  configDefaults(c, 0);
  CHECK(!configValidate(c));   // the defaults must already be valid
  configDefaults(c, 1);
  CHECK(!configValidate(c));

  // ---- the divide-by-zero in the LED ramp ----
  // updateLeds() computes (brakeG - thLight) / (thHard - thLight). Equal
  // thresholds made that inf/NaN and the uint8 brightness cast undefined.
  configDefaults(c, 0);
  c.thresholdLight = 0.20f;
  c.thresholdHard  = 0.20f;
  CHECK(configValidate(c));
  CHECK(c.thresholdHard - c.thresholdLight >= CFG_TH_MIN_GAP - 1e-6f);

  // Inverted thresholds
  configDefaults(c, 0);
  c.thresholdLight = 0.50f;
  c.thresholdHard  = 0.10f;
  CHECK(configValidate(c));
  CHECK(c.thresholdHard > c.thresholdLight);

  // ---- the unrecoverable one ----
  // sleepMin = 0 deep-sleeps the unit immediately and forever: it wakes on
  // motion, sees none, and sleeps again before anyone can connect to undo it.
  configDefaults(c, 0);
  c.sleepMin = 0;
  CHECK(configValidate(c));
  CHECK(c.sleepMin >= CFG_SLEEP_MIN_MIN);

  // filterMs = 0 divides by zero in the output EMA
  configDefaults(c, 0);
  c.filterMs = 0;
  CHECK(configValidate(c));
  CHECK(c.filterMs >= CFG_FILTER_MIN_MS);

  // A brake light configured dark
  configDefaults(c, 0);
  c.brightness = 0;
  CHECK(configValidate(c));
  CHECK(c.brightness >= CFG_BRIGHT_MIN);

  // NaN and infinity survive every ordinary comparison, so they need catching
  // explicitly. Both are reachable: "1e999" parses to infinity.
  configDefaults(c, 0);
  c.thresholdLight = NAN;
  c.thresholdHard  = INFINITY;
  CHECK(configValidate(c));
  CHECK(std::isfinite(c.thresholdLight));
  CHECK(std::isfinite(c.thresholdHard));
  CHECK(c.thresholdHard > c.thresholdLight);

  // Control characters in the alias would break the JSON echoed back
  configDefaults(c, 0);
  strcpy(c.alias, "bad\"name\nhere");
  CHECK(configValidate(c));
  CHECK(strchr(c.alias, '"') == nullptr);
  CHECK(strchr(c.alias, '\n') == nullptr);
}

static void testConfigJsonRoundTrip() {
  beginTest("config JSON round trip");

  Config a;
  configDefaults(a, 1);
  strcpy(a.alias, "Racefiets");
  a.thresholdLight = 0.045f;
  a.brightness = 200;

  char buf[320];
  CHECK(configToJson(a, buf, sizeof(buf)) > 0);

  Config b;
  configDefaults(b, 0);
  CHECK(configApplyJson(b, buf, nullptr));
  CHECK(b.profile == a.profile);
  CHECK_NEAR(b.thresholdLight, a.thresholdLight, 1e-3);
  CHECK_NEAR(b.thresholdHard, a.thresholdHard, 1e-3);
  CHECK(b.brightness == a.brightness);
  CHECK(b.filterMs == a.filterMs);
  CHECK(strcmp(b.alias, a.alias) == 0);

  // A partial write leaves everything it did not mention alone
  Config c;
  configDefaults(c, 0);
  const uint8_t wasBright = c.brightness;
  bool clamped = false;
  CHECK(configApplyJson(c, "{\"holdMs\":500}", &clamped));
  CHECK(c.holdMs == 500);
  CHECK(c.brightness == wasBright);
  CHECK(!clamped);

  // A hostile write is clamped, reported, and still leaves a usable config
  Config d;
  configDefaults(d, 0);
  CHECK(configApplyJson(d, "{\"thLight\":9e9,\"thHard\":-5,\"sleepMin\":0,"
                           "\"filterMs\":1e30,\"bright\":0}", &clamped));
  CHECK(clamped);
  CHECK(d.thresholdHard > d.thresholdLight);
  CHECK(d.sleepMin >= CFG_SLEEP_MIN_MIN);
  CHECK(d.filterMs >= CFG_FILTER_MIN_MS && d.filterMs <= CFG_FILTER_MAX_MS);
  CHECK(d.brightness >= CFG_BRIGHT_MIN);

  // A malformed document must change nothing at all
  Config e;
  configDefaults(e, 0);
  const Config before = e;
  CHECK(!configApplyJson(e, "garbage", nullptr));
  CHECK(memcmp(&e, &before, sizeof(Config)) == 0);

  // Truncation is reported rather than emitting invalid JSON
  char tiny[16];
  CHECK(configToJson(a, tiny, sizeof(tiny)) == 0);
  CHECK(tiny[0] == '\0');
}

// ================== StaticCalibrator ==================
static void testStaticCalibrator() {
  beginTest("static calibration pass");

  // A still unit: measures the scale error and the gyro bias, and refuses to
  // guess a per-axis accelerometer bias (which a single pose cannot separate
  // from gravity -- the v0.4.0 bug that produced calOffZ = -2.03).
  {
    StaticCalibrator cal;
    cal.begin();
    for (int i = 0; i < 200; i++) {
      cal.add(sample(Vec3(0, 0, -1), Vec3(), Vec3(0, 0, -17.5f), 1.037f));
    }
    const StaticCalibrator::Result r = cal.finish();
    CHECK(r.ok);
    CHECK(!r.rejectedForMotion);
    CHECK_NEAR(r.accelScale, 1.037, 1e-3);
    CHECK_NEAR(r.gyroBias.z, -17.5, 1e-3);
    CHECK_NEAR(r.gravity.normalized().z, -1.0, 1e-3);
  }

  // ---- REGRESSION: a mean taken over motion is not a bias ----
  // Before v0.5.1 nothing checked, so a calibration run while the unit was
  // being handled wrote a meaningless offset to flash permanently.
  {
    StaticCalibrator cal;
    cal.begin();
    for (int i = 0; i < 200; i++) {
      const float t = i * 0.005f;
      cal.add(sample(Vec3(0, 0, -1), Vec3(0.2f * std::sin(t * 6.0f), 0, 0),
                     Vec3(0, 0, -17.5f)));
    }
    const StaticCalibrator::Result r = cal.finish();
    CHECK(!r.ok);
    CHECK(r.rejectedForMotion);
  }

  // A wildly wrong magnitude is a wrong full-scale range, not a scale error,
  // and must be reported rather than folded in and hidden.
  {
    StaticCalibrator cal;
    cal.begin();
    for (int i = 0; i < 200; i++) cal.add(sample(Vec3(0, 0, -1), Vec3(), Vec3(), 2.0f));
    const StaticCalibrator::Result r = cal.finish();
    CHECK(r.scaleOutOfBand);
    CHECK_NEAR(r.accelScale, 1.0, 1e-6);
  }
}

// ================== The engine ==================

// REGRESSION, v0.5.1: "the device no longer brakes while standing still".
// A motionless unit with an uncalibrated -17.5 deg/s gyro and a part that
// reads |a| = 1.037 produced a continuous stream of phantom brake events --
// lx swinging the full +/-1 g, brakeG peaking at 0.27 against a 0.08 threshold.
static void testStandingStillNeverBrakes() {
  beginTest("standing still never brakes (v0.5.1 regression)");

  KinematicsEngine e;
  const BrakeTuning t = bikeTuning();
  const Vec3 up(0, 0, -1);              // module mounted Z-down
  const Vec3 gyroRaw(0, 0, -17.5f);     // the prototype's real bias
  const float scale = 1.037f;           // the prototype's real scale error

  // Give it the time the self-calibration needs, then hold it to account.
  run(e, t, 40.0f, up, Vec3(), gyroRaw, scale);

  float peak = 0;
  for (int i = 0; i < 6000; i++) {      // 60 more seconds
    e.update(sample(up, Vec3(), gyroRaw, scale), DT, t);
    if (e.state().brakeG > peak) peak = e.state().brakeG;
  }

  printf("   peak brakeG at standstill: %.4f g (threshold %.2f)\n",
         peak, t.thresholdLight);
  CHECK(peak < 0.02f);

  // And it got there by actually measuring its own errors, not by luck.
  CHECK_NEAR(e.calibration().accelScale, 1.037, 0.005);
  CHECK(std::fabs(e.calibration().gyroBias.z - (-17.5f)) < 1.5f);
}

// REGRESSION, v0.5.0: "mounting orientation no longer matters". With the
// module Z-down and travel along Y, a 0.3 g brake used to land on an axis
// nothing was looking at and register as 0.06 g -- below the threshold.
static void testBrakeOnArbitraryAxis() {
  beginTest("a real brake is detected on any mounting (v0.5.0 regression)");

  KinematicsEngine e;
  const BrakeTuning t = bikeTuning();
  const Vec3 up(0, 0, -1);          // Z-down
  const Vec3 fwd(0, 1, 0);          // travel along +Y

  // Settle, then tell it the mounting (as the FWD command or a lock would).
  run(e, t, 5.0f, up, Vec3(), Vec3());
  CHECK(e.setForward(fwd));
  CHECK(e.calibration().fwdLocked);

  // A 0.3 g deceleration along +fwd reads as -0.3*fwd in specific force.
  const Vec3 brake = fwd * -0.30f;
  run(e, t, 1.5f, up, brake, Vec3());

  printf("   brakeG under a 0.30 g decel: %.3f g\n", e.state().brakeG);
  CHECK(e.state().brakeG > 0.20f);
  CHECK(e.state().brakeG > t.thresholdHard);   // "everything is lit"
  CHECK(e.state().lx < -0.20f);                // braking is negative along fwd

  // Releasing the brake brings it back down.
  run(e, t, 2.0f, up, Vec3(), Vec3());
  CHECK(e.state().brakeG < 0.02f);
}

// A pure rotation of the housing has no linear acceleration in it. The
// magnitude gate exists precisely to catch this: |a| stays exactly 1 through
// any rotation, so the bump a real deceleration would have produced is absent.
static void testPureTiltDoesNotBrake() {
  beginTest("tilting the housing does not brake");

  KinematicsEngine e;
  const BrakeTuning t = bikeTuning();
  const Vec3 fwd(0, 1, 0);

  run(e, t, 5.0f, Vec3(0, 0, -1), Vec3(), Vec3());
  CHECK(e.setForward(fwd));

  // Rotate about X at 40 deg/s for 1.5 s: the up vector sweeps through 60
  // degrees while the gyro reports the rotation consistently.
  float peak = 0;
  const float rate = 40.0f;                       // deg/s about +X
  for (int i = 0; i < 150; i++) {
    const float ang = -(rate * DEG2RAD) * (i * DT);
    // Rotating the body about +X by +theta moves world-up in the body frame
    // by -theta about the same axis.
    const Vec3 up(0, -std::sin(ang), -std::cos(ang));
    e.update(sample(up, Vec3(), Vec3(rate, 0, 0)), DT, t);
    if (e.state().brakeG > peak) peak = e.state().brakeG;
  }

  printf("   peak brakeG through a 60 degree tilt: %.4f g\n", peak);
  CHECK(peak < 0.03f);
}

// v0.5.2 invariant: the accel gate must be fully shut by the time the first
// LED comes on, whatever the profile. A static 0.05-0.12 band left a car
// braking at 0.08 g inside the transition, so the tilt reference kept being
// pulled toward the brake vector and the signal washed out mid-stop.
static void testGateIsShutByThreshold() {
  beginTest("accel gate is shut at thresholdLight (v0.5.2 invariant)");

  for (float thLight : {0.04f, 0.08f, 0.15f}) {
    KinematicsEngine e;
    BrakeTuning t = bikeTuning();
    t.thresholdLight = thLight;
    t.thresholdHard = thLight + 0.07f;

    const Vec3 up(0, 0, -1), fwd(0, 1, 0);
    run(e, t, 5.0f, up, Vec3(), Vec3());
    e.setForward(fwd);

    // Brake at exactly the light threshold and let the gate respond.
    run(e, t, 0.5f, up, fwd * -thLight, Vec3());
    printf("   thLight %.2f -> trust %.3f\n", thLight, e.state().accelTrust);
    CHECK(e.state().accelTrust < 0.05f);
  }

  // A sustained brake must not wash out: the reference stays frozen, so the
  // signal is still there seconds later. This is what the gate buys.
  {
    KinematicsEngine e;
    const BrakeTuning t = bikeTuning();
    const Vec3 up(0, 0, -1), fwd(0, 1, 0);
    run(e, t, 5.0f, up, Vec3(), Vec3());
    e.setForward(fwd);

    run(e, t, 1.0f, up, fwd * -0.25f, Vec3());
    const float early = e.state().brakeG;
    run(e, t, 4.0f, up, fwd * -0.25f, Vec3());
    const float late = e.state().brakeG;

    printf("   sustained 0.25 g brake: %.3f g at 1 s, %.3f g at 5 s\n", early, late);
    CHECK(early > 0.15f);
    CHECK(late > 0.15f);       // it did not wash away
  }
}

// The freeze cannot last forever: gyro drift would otherwise inject a phantom
// brake that nothing could correct. After cfg.freezeMs the gate leaks open.
static void testFreezeLeaksOpen() {
  beginTest("the frozen tilt reference leaks back open");

  KinematicsEngine e;
  BrakeTuning t = bikeTuning();
  t.freezeMs = 1000;                    // 1 s, to keep the test quick
  const Vec3 up(0, 0, -1), fwd(0, 1, 0);

  run(e, t, 5.0f, up, Vec3(), Vec3());
  e.setForward(fwd);

  // Hold a hard brake well past 2 * freezeMs.
  run(e, t, 0.5f, up, fwd * -0.40f, Vec3());
  CHECK(e.state().frozenMs > 0);
  CHECK(e.state().accelTrust < 0.05f);

  run(e, t, 3.0f, up, fwd * -0.40f, Vec3());
  printf("   trust after 3.5 s of frozen brake: %.2f\n", e.state().accelTrust);
  CHECK(e.state().accelTrust > 0.9f);   // fully leaked open
}

// Without a gyro the whole complementary filter has to fall back to the
// accel-only behaviour rather than freezing the reference forever.
static void testAccelOnlyFallback() {
  beginTest("accel-only build still works");

  KinematicsEngine e;
  BrakeTuning t = bikeTuning();
  const Vec3 up(0, 0, -1), fwd(0, 1, 0);

  // haveGyro = false on every sample
  for (int i = 0; i < 500; i++) e.update(sample(up, Vec3(), Vec3(), 1.0f, false), DT, t);
  CHECK(!e.state().gyroOk);
  CHECK_NEAR(e.state().accelTrust, 1.0, 1e-6);   // never gated without a gyro
  CHECK(e.setForward(fwd));

  for (int i = 0; i < 60; i++) e.update(sample(up, fwd * -0.30f, Vec3(), 1.0f, false), DT, t);
  printf("   accel-only brakeG: %.3f g\n", e.state().brakeG);
  CHECK(e.state().brakeG > 0.12f);
}

// REGRESSION, v0.5.2: the LOCKFWD window has to time out without a gyro too,
// or the unit stays armed (farm:true in devinfo) until the next reboot.
static void testLockWindowTimesOutWithoutGyro() {
  beginTest("LOCKFWD times out without a gyro (v0.5.2 regression)");

  KinematicsEngine e;
  const BrakeTuning t = bikeTuning();
  const Vec3 up(0, 0, -1);

  for (int i = 0; i < 500; i++) e.update(sample(up, Vec3(), Vec3(), 1.0f, false), DT, t);
  e.takeEvents();

  e.armLock(2.0f);
  CHECK(e.lockArmed());

  for (int i = 0; i < 400; i++) e.update(sample(up, Vec3(), Vec3(), 1.0f, false), DT, t);
  CHECK(!e.lockArmed());
  CHECK(e.takeEvents() & EV_LOCK_FAILED);
}

// REGRESSION, v0.5.2: resetting the travel axis while leaving it locked froze
// a wrong guess forever, since the learner returns immediately when locked.
static void testResetForwardUnlocks() {
  beginTest("resetting the travel axis also unlocks it (v0.5.2 regression)");

  KinematicsEngine e;
  const BrakeTuning t = bikeTuning();
  run(e, t, 3.0f, Vec3(0, 0, -1), Vec3(), Vec3());

  CHECK(e.setForward(Vec3(0, 1, 0)));
  CHECK(e.calibration().fwdLocked);

  e.resetForward();
  CHECK(!e.calibration().fwdLocked);
  CHECK(e.calibration().fwdN == 0);
}

// The lock capture must refuse a window that is not one clean action, rather
// than locking the axis 150 degrees out. Measured on real drives, this is what
// turned the failures into refusals.
static void testLockRejectsMessyEvent() {
  beginTest("LOCKFWD refuses a messy capture");

  KinematicsEngine e;
  const BrakeTuning t = bikeTuning();
  const Vec3 up(0, 0, -1);
  run(e, t, 5.0f, up, Vec3(), Vec3());
  e.takeEvents();

  e.armLock(12.0f);
  // A "brake" whose direction swings 90 degrees halfway through.
  run(e, t, 0.5f, up, Vec3(0, -0.35f, 0), Vec3());
  run(e, t, 0.5f, up, Vec3(-0.35f, 0, 0), Vec3());
  run(e, t, 0.5f, up, Vec3(), Vec3());     // let the event end

  const uint8_t ev = e.takeEvents();
  printf("   verdict: %s\n", e.lastMessage());
  CHECK(ev & EV_LOCK_FAILED);
  CHECK(!e.calibration().fwdLocked);

  // A clean, sustained brake is accepted, and the axis comes out opposite the
  // measured specific force (which points backwards along travel).
  e.armLock(12.0f);
  run(e, t, 1.2f, up, Vec3(0, -0.35f, 0), Vec3());
  run(e, t, 0.5f, up, Vec3(), Vec3());
  const uint8_t ev2 = e.takeEvents();
  CHECK(ev2 & EV_LOCK_SUCCEEDED);
  CHECK(e.calibration().fwdLocked);
  CHECK_NEAR(e.calibration().fwd.y, 1.0, 0.1);
}

// A calibration loaded from a corrupt or older NVS page must not be able to
// poison the algorithm.
static void testCalibrationSanitising() {
  beginTest("calibration is sanitised on load");

  KinematicsEngine e;
  Calibration bad;
  bad.accelScale = 47.0f;              // wrong full-scale range, not a scale error
  bad.gyroBias = Vec3(5000, 0, 0);     // no real part drifts this far
  bad.fwd = Vec3(0, 0, 0);             // half-written page
  bad.fwdLocked = true;                // locked with no gravity reference
  bad.lockGravity = Vec3(0, 0, 0);
  e.setCalibration(bad);

  const Calibration &c = e.calibration();
  CHECK_NEAR(c.accelScale, 1.0, 1e-6);
  CHECK(std::fabs(c.gyroBias.x) <= 100.0f);
  CHECK_NEAR(c.fwd.norm(), 1.0, 1e-3);
  CHECK(!c.fwdLocked);                 // a lock that could never be checked
}

// ================== main ==================
int main() {
  printf("\nremlicht firmware -- host tests\n\n");

  testVec3();
  testJson();
  testConfigValidation();
  testConfigJsonRoundTrip();
  testStaticCalibrator();
  testStandingStillNeverBrakes();
  testBrakeOnArbitraryAxis();
  testPureTiltDoesNotBrake();
  testGateIsShutByThreshold();
  testFreezeLeaksOpen();
  testAccelOnlyFallback();
  testLockWindowTimesOutWithoutGyro();
  testResetForwardUnlocks();
  testLockRejectsMessyEvent();
  testCalibrationSanitising();

  printf("\n%d checks, %d failures\n\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
