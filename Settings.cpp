#include "Settings.h"
#include "Json.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

void configDefaults(Config &cfg, uint8_t profile) {
  cfg.profile = (profile > 1) ? 0 : profile;
  if (cfg.profile == 0) {
    // Auto/car profile
    cfg.thresholdLight = 0.08f;
    cfg.thresholdHard  = 0.15f;
    cfg.filterMs       = 100;
  } else {
    // Bike profile: vibrates more, so it triggers lower and filters harder
    cfg.thresholdLight = 0.04f;
    cfg.thresholdHard  = 0.15f;
    cfg.filterMs       = 180;
  }
  cfg.holdMs     = 1000;
  cfg.brightness = 160;
  cfg.sleepMin   = 5;
  cfg.alwaysOn   = false;   // default OFF, the user enables it consciously
  cfg.compFilter = true;    // falls back automatically without a gyro
  cfg.freezeMs   = 8000;    // 8 s of gyro-only tilt tracking before the leak
  cfg.alias[0]   = '\0';
}

// Clamps a value and reports whether it moved. Templated over the arithmetic
// types the config actually uses, so each call site reads as one line.
template <typename T>
static bool clampField(T &v, T lo, T hi) {
  if (v < lo) { v = lo; return true; }
  if (v > hi) { v = hi; return true; }
  return false;
}

// Written out rather than using isfinite(), which Arduino.h defines as a macro
// on some cores and which then fights with <cmath>. The comparison against a
// value below FLT_MAX rejects infinities; `v == v` rejects NaN.
static bool finiteF(float v) { return v == v && v < 3.0e38f && v > -3.0e38f; }

// Float to unsigned, saturating. A plain cast is UNDEFINED BEHAVIOUR when the
// value does not fit the destination -- and every one of these comes straight
// off a BLE write, so `{"filterMs":1e30}` is a reachable input, not a
// hypothetical. Saturating here means configValidate() below always sees a
// value it can reason about.
static uint32_t toUintSat(float f, uint32_t hi) {
  if (!(f > 0)) return 0;                 // also catches NaN, whose every
  if (f >= (float)hi) return hi;          // comparison is false
  return (uint32_t)f;
}

bool configValidate(Config &cfg) {
  bool changed = false;

  if (cfg.profile > 1) { cfg.profile = 0; changed = true; }

  // NaN and infinity have to be caught explicitly: every comparison against
  // them is false, so a plain clamp would let them straight through. They are
  // reachable -- "1e999" parses to infinity, and inf - inf is NaN.
  if (!finiteF(cfg.thresholdLight)) { cfg.thresholdLight = 0.08f; changed = true; }
  if (!finiteF(cfg.thresholdHard))  { cfg.thresholdHard  = 0.15f; changed = true; }

  changed |= clampField(cfg.thresholdLight, CFG_TH_LIGHT_MIN, CFG_TH_LIGHT_MAX);
  changed |= clampField(cfg.thresholdHard,  CFG_TH_LIGHT_MIN + CFG_TH_MIN_GAP,
                                            CFG_TH_HARD_MAX);

  // The ordering constraint, which is the one that actually divides by zero.
  // The HARD threshold is the one that moves: the light threshold is where the
  // brake light starts working, and quietly raising it would make the device
  // less sensitive than the rider asked for, which is the wrong way to fail.
  if (cfg.thresholdHard < cfg.thresholdLight + CFG_TH_MIN_GAP) {
    cfg.thresholdHard = cfg.thresholdLight + CFG_TH_MIN_GAP;
    changed = true;
    // If that pushed it past the ceiling, the light threshold has to give way
    // after all -- but only now, and only by the minimum.
    if (cfg.thresholdHard > CFG_TH_HARD_MAX) {
      cfg.thresholdHard  = CFG_TH_HARD_MAX;
      cfg.thresholdLight = CFG_TH_HARD_MAX - CFG_TH_MIN_GAP;
    }
  }

  changed |= clampField<uint8_t>(cfg.brightness, CFG_BRIGHT_MIN, 255);
  changed |= clampField<uint16_t>(cfg.filterMs, CFG_FILTER_MIN_MS, CFG_FILTER_MAX_MS);
  changed |= clampField<uint16_t>(cfg.holdMs, 0, CFG_HOLD_MAX_MS);
  changed |= clampField<uint16_t>(cfg.sleepMin, CFG_SLEEP_MIN_MIN, CFG_SLEEP_MAX_MIN);
  changed |= clampField<uint16_t>(cfg.freezeMs, CFG_FREEZE_MIN_MS, CFG_FREEZE_MAX_MS);

  // The alias is echoed straight back into a JSON document, so a raw control
  // character or a stray quote would produce something the app cannot parse.
  // Strip rather than escape: this is a display name, and a name containing a
  // literal newline is a mistake in every case that can produce one.
  cfg.alias[sizeof(cfg.alias) - 1] = '\0';
  for (size_t i = 0; i < sizeof(cfg.alias) && cfg.alias[i]; i++) {
    const unsigned char c = (unsigned char)cfg.alias[i];
    if (c < 0x20 || c == 0x7F || c == '"' || c == '\\') {
      cfg.alias[i] = ' ';
      changed = true;
    }
  }

  return changed;
}

size_t configToJson(const Config &cfg, char *out, size_t outLen) {
  if (!out || outLen == 0) return 0;
  const int n = snprintf(out, outLen,
      "{\"profile\":%u,\"thLight\":%.3f,\"thHard\":%.3f,\"bright\":%u,"
      "\"filterMs\":%u,\"holdMs\":%u,\"sleepMin\":%u,\"alwaysOn\":%s,"
      "\"compFilter\":%s,\"freezeMs\":%u,\"alias\":\"%s\"}",
      (unsigned)cfg.profile, cfg.thresholdLight, cfg.thresholdHard,
      (unsigned)cfg.brightness, (unsigned)cfg.filterMs, (unsigned)cfg.holdMs,
      (unsigned)cfg.sleepMin,
      cfg.alwaysOn ? "true" : "false",
      cfg.compFilter ? "true" : "false",
      (unsigned)cfg.freezeMs, cfg.alias);

  // snprintf TRUNCATES rather than failing, and a truncated document is
  // invalid JSON. Report nothing written instead of handing the app half an
  // object it will fail to parse in a way that looks like a connection fault.
  if (n < 0 || (size_t)n >= outLen) { out[0] = '\0'; return 0; }
  return (size_t)n;
}

bool configApplyJson(Config &cfg, const char *json, bool *clamped) {
  if (clamped) *clamped = false;
  if (!json) return false;

  // One structural check up front, so a malformed document changes nothing at
  // all. Previously each field was read independently and a document that fell
  // apart halfway through would apply its first few keys and drop the rest --
  // a partial config, saved to flash, with nothing reporting it.
  const char *probe = json;
  while (*probe == ' ' || *probe == '\t' || *probe == '\n' || *probe == '\r') probe++;
  if (*probe != '{') return false;

  // Work on a copy: if validation has to correct a field, the caller still
  // gets a coherent config rather than a half-applied one.
  Config next = cfg;

  float f;
  bool  b;
  if (jsonGetFloat(json, "profile", &f))    next.profile    = (uint8_t)toUintSat(f, 255);
  if (jsonGetFloat(json, "thLight", &f))    next.thresholdLight = f;
  if (jsonGetFloat(json, "thHard", &f))     next.thresholdHard  = f;
  if (jsonGetFloat(json, "bright", &f))     next.brightness = (uint8_t)toUintSat(f, 255);
  if (jsonGetFloat(json, "filterMs", &f))   next.filterMs   = (uint16_t)toUintSat(f, 65535);
  if (jsonGetFloat(json, "holdMs", &f))     next.holdMs     = (uint16_t)toUintSat(f, 65535);
  if (jsonGetFloat(json, "sleepMin", &f))   next.sleepMin   = (uint16_t)toUintSat(f, 65535);
  if (jsonGetFloat(json, "freezeMs", &f))   next.freezeMs   = (uint16_t)toUintSat(f, 65535);
  if (jsonGetBool(json, "alwaysOn", &b))    next.alwaysOn   = b;
  if (jsonGetBool(json, "compFilter", &b))  next.compFilter = b;
  jsonGetString(json, "alias", next.alias, sizeof(next.alias));

  const bool didClamp = configValidate(next);
  if (clamped) *clamped = didClamp;
  cfg = next;
  return true;
}
