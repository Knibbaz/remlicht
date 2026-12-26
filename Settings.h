// Settings -- the user-facing configuration, its defaults, its validation and
// its JSON encoding.
//
// PURE C++ and host-compilable. Persistence (NVS) stays in the sketch; what
// lives here is everything that can be got wrong without a device present.
//
// THE VALIDATION IS THE POINT. Until now the BLE config write path did this:
//
//     cfg.thresholdHard = jsonGetF(v, "thHard", cfg.thresholdHard);
//     ... nine more of the same ...
//     configSave();
//
// -- straight from the wire into the struct and then into flash, with no
// bounds anywhere. That is a bigger hole than the parser it went through, and
// swapping in a stricter parser would not have closed any of it, because every
// value below is a perfectly well-formed number that happens to be ruinous:
//
//   thresholdHard <= thresholdLight  divides by zero in the LED ramp
//                                    ((brakeG - lo) / (hi - lo)), producing
//                                    inf or NaN and, through the uint8 cast,
//                                    an undefined brightness
//   filterMs == 0                    divides by zero in the output EMA
//   sleepMin == 0                    deep-sleeps the unit immediately and
//                                    permanently: it wakes on motion, sees no
//                                    motion, and sleeps again before anyone
//                                    can connect to undo the setting
//   brightness == 0                  a brake light that emits no light
//
// The last two are the ones that matter most, because a bad value is written
// to NVS and survives a power cycle: the device can be configured into a state
// from which it cannot be reconfigured. Validation runs on load as well as on
// write, so a unit that already holds such a value recovers at the next boot.
#pragma once

#include <stdint.h>
#include <stddef.h>

struct Config {
  uint8_t  profile;         // 0 = auto/car, 1 = fiets/bike
  float    thresholdLight;  // g at which the first LEDs turn on
  float    thresholdHard;   // g at which everything is lit
  uint8_t  brightness;      // 0-255
  uint16_t filterMs;        // low-pass filter on the brake value
  uint16_t holdMs;          // how long the LEDs stay red
  uint16_t sleepMin;        // minutes without motion until deep sleep
  bool     alwaysOn;        // opt-in: BLE reachable at rest (costs battery!)
  bool     compFilter;      // gyro + complementary filter for the tilt reference
  uint16_t freezeMs;        // max time the tilt reference may run on gyro alone
  char     alias[24];       // user-facing display name, shown by the app
};

// ---- Accepted ranges ----
// Public so that the tests assert against the same numbers the firmware
// enforces, rather than a second copy that can drift out of step.
#define CFG_TH_LIGHT_MIN   0.005f
#define CFG_TH_LIGHT_MAX   1.500f
#define CFG_TH_HARD_MAX    2.000f
// The light and hard thresholds must stay strictly apart: their difference is
// a divisor in the LED ramp. 0.01 g is below anything a rider could mean to
// set and far above the float noise that would still make the division blow up.
#define CFG_TH_MIN_GAP     0.010f
// A brake light configured dark is a broken brake light, and at brightness 0
// there is no way to tell it from a dead one. The floor is low enough to be
// unobtrusive at night and high enough to be visibly lit.
#define CFG_BRIGHT_MIN     10
#define CFG_FILTER_MIN_MS  10
#define CFG_FILTER_MAX_MS  2000
#define CFG_HOLD_MAX_MS    10000
#define CFG_SLEEP_MIN_MIN  1
#define CFG_SLEEP_MAX_MIN  1440
#define CFG_FREEZE_MIN_MS  500
#define CFG_FREEZE_MAX_MS  60000

// Fills cfg with the defaults for a profile. Profile 1 (bike) vibrates more,
// so it triggers lower and filters harder.
void configDefaults(Config &cfg, uint8_t profile);

// Forces every field into its accepted range. Returns true if anything had to
// be changed, so the caller can log it -- a silently corrected setting that
// the app still displays at its original value is its own kind of confusing.
bool configValidate(Config &cfg);

// Serialises cfg into `out` as the flat JSON object the app reads. Returns the
// number of bytes written excluding the terminator, or 0 if it would not fit
// (in which case nothing usable is written -- a truncated document here is
// invalid JSON, and the app's parse of it fails rather than yielding a
// plausible-but-wrong config).
size_t configToJson(const Config &cfg, char *out, size_t outLen);

// Applies the keys present in `json` on top of cfg, leaving absent keys alone,
// then validates. Returns true if the document parsed as an object at all.
// `clamped` (optional) reports whether validation had to correct anything.
bool configApplyJson(Config &cfg, const char *json, bool *clamped = nullptr);
