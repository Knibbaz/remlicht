// Json -- a minimal, strict reader for flat JSON objects.
//
// PURE C++ and host-compilable, so every case below is covered by tests rather
// than by hoping the app never sends anything unusual.
//
// WHY NOT A LIBRARY. ArduinoJson would be the obvious answer and is the right
// call for anything with nested documents or unknown shape. The document this
// firmware parses is one flat object of eleven scalars arriving over a BLE
// characteristic capped near 500 bytes. Against that, a ~200-line scanner with
// no allocation at all is a smaller, more predictable thing to own than a
// dependency -- and note that ArduinoJson 7 removed StaticJsonDocument, so the
// "allocate it on the stack" version of that trade is no longer on offer:
// v7's JsonDocument is heap-backed and elastic.
//
// WHAT THIS REPLACES, AND WHY IT HAD TO. The previous parsers searched the raw
// string for "key" with indexOf and read whatever followed the next colon.
// Two consequences:
//
//   jsonGetB WAS WRONG WITH A SINGLE SPACE. It tested
//       s.indexOf("true", i) == s.indexOf(':', i) + 1
//   so {"alwaysOn": true} -- one space -- put "true" at colon+2, failed the
//   equality, and returned FALSE. Not the caller's default: false. A setting
//   silently inverted by whitespace. Latent only because the web app uses
//   JSON.stringify (compact); anything hand-typed from nRF Connect hits it.
//
//   A KEY COULD MATCH INSIDE A STRING VALUE. With the alias free-form and
//   emitted before the other keys by some clients, {"alias":"profile", ...}
//   let the search for "profile" land inside the alias text and read a value
//   from the wrong place entirely.
//
// This scanner walks the document structurally: it only ever matches keys at
// the top level, in key position, and it skips over string values (respecting
// backslash escapes) rather than searching through them.
//
// LIMITS, stated rather than discovered later:
//   - top-level object only; nested objects and arrays are skipped correctly
//     as values but cannot be read into
//   - escape sequences in KEY names are not decoded (the config schema's keys
//     are plain ASCII); they are decoded in string VALUES
//   - numbers are read with strtod, so the usual JSON number grammar works
//     including exponents
#pragma once

#include <stddef.h>

// Returns a pointer to the first character of the value for `key`, or nullptr
// if the document is malformed or the key is absent at the top level.
const char *jsonFindValue(const char *json, const char *key);

// Each returns false and leaves *out untouched when the key is missing or the
// value is not of the requested type. That distinction matters: the config
// write path keeps the current setting when a key is absent, and MUST NOT
// confuse "absent" with "present but unparseable".
bool jsonGetFloat(const char *json, const char *key, float *out);
bool jsonGetBool(const char *json, const char *key, bool *out);

// Copies a string value into `out`, decoding escapes, always NUL-terminating,
// and never writing more than outLen bytes total. Returns false if the key is
// absent or its value is not a string. A value too long for the buffer is
// truncated (on a UTF-8 character boundary) and still returns true.
bool jsonGetString(const char *json, const char *key, char *out, size_t outLen);
