#include "Json.h"

#include <string.h>
#include <stdlib.h>

static const char *skipWs(const char *p) {
  while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
  return p;
}

// `p` points at the opening quote. Returns a pointer just past the closing
// quote, or nullptr if the string is unterminated. Backslash escapes are
// stepped over as a unit, so an escaped quote does not end the string.
static const char *scanString(const char *p) {
  if (*p != '"') return nullptr;
  p++;
  while (*p) {
    if (*p == '\\') {
      if (!p[1]) return nullptr;   // trailing backslash: truncated document
      p += 2;
      continue;
    }
    if (*p == '"') return p + 1;
    p++;
  }
  return nullptr;
}

// Skips exactly one complete JSON value. Returns a pointer just past it, or
// nullptr if it is malformed.
static const char *scanValue(const char *p) {
  p = skipWs(p);
  if (!*p) return nullptr;

  if (*p == '"') return scanString(p);

  if (*p == '{' || *p == '[') {
    // Brace counting, but strings are consumed whole so that a '}' inside a
    // string value cannot close the object early. This is exactly the class of
    // mistake the old indexOf-based reader made everywhere.
    int depth = 0;
    while (*p) {
      if (*p == '"') {
        const char *e = scanString(p);
        if (!e) return nullptr;
        p = e;
        continue;
      }
      if (*p == '{' || *p == '[') depth++;
      else if (*p == '}' || *p == ']') {
        depth--;
        if (depth == 0) return p + 1;
        if (depth < 0) return nullptr;
      }
      p++;
    }
    return nullptr;   // unbalanced
  }

  // Number, true, false or null: runs until a structural character.
  const char *start = p;
  while (*p && *p != ',' && *p != '}' && *p != ']' &&
         *p != ' ' && *p != '\t' && *p != '\n' && *p != '\r') {
    p++;
  }
  return (p > start) ? p : nullptr;
}

const char *jsonFindValue(const char *json, const char *key) {
  if (!json || !key) return nullptr;

  const char *p = skipWs(json);
  if (*p != '{') return nullptr;
  p = skipWs(p + 1);
  if (*p == '}') return nullptr;   // empty object

  const size_t keyLen = strlen(key);

  for (;;) {
    p = skipWs(p);
    if (*p != '"') return nullptr;              // key must be a string

    const char *keyStart = p + 1;
    const char *keyEnd = scanString(p);         // just past the closing quote
    if (!keyEnd) return nullptr;
    const size_t thisLen = (size_t)(keyEnd - 1 - keyStart);

    p = skipWs(keyEnd);
    if (*p != ':') return nullptr;
    p = skipWs(p + 1);

    if (thisLen == keyLen && strncmp(keyStart, key, keyLen) == 0) return p;

    const char *after = scanValue(p);
    if (!after) return nullptr;
    p = skipWs(after);
    if (*p == ',') { p++; continue; }
    return nullptr;   // '}' reached, or malformed: the key is not here
  }
}

bool jsonGetFloat(const char *json, const char *key, float *out) {
  const char *v = jsonFindValue(json, key);
  if (!v || !out) return false;

  // Reject up front rather than letting strtod's leniency through: without
  // this, a value of `true` or `null` would parse as 0 and be written to the
  // config as a perfectly plausible-looking zero.
  if (*v != '-' && *v != '+' && *v != '.' && (*v < '0' || *v > '9')) return false;

  char *end = nullptr;
  const double d = strtod(v, &end);
  if (end == v) return false;
  if (d != d) return false;                       // NaN
  if (d > 3.0e38 || d < -3.0e38) return false;    // would overflow a float
  *out = (float)d;
  return true;
}

bool jsonGetBool(const char *json, const char *key, bool *out) {
  const char *v = jsonFindValue(json, key);
  if (!v || !out) return false;
  if (strncmp(v, "true", 4) == 0)  { *out = true;  return true; }
  if (strncmp(v, "false", 5) == 0) { *out = false; return true; }
  return false;
}

// Appends one Unicode code point to `out` as UTF-8. Returns the number of
// bytes written, or 0 if it would not fit (leaving the buffer untouched, so a
// truncation always lands on a character boundary rather than splitting a
// multi-byte sequence into something no UTF-8 reader will accept).
static size_t appendUtf8(char *out, size_t pos, size_t cap, unsigned long cp) {
  if (cp < 0x80) {
    if (pos + 1 > cap) return 0;
    out[pos] = (char)cp;
    return 1;
  }
  if (cp < 0x800) {
    if (pos + 2 > cap) return 0;
    out[pos]     = (char)(0xC0 | (cp >> 6));
    out[pos + 1] = (char)(0x80 | (cp & 0x3F));
    return 2;
  }
  if (cp < 0x10000) {
    if (pos + 3 > cap) return 0;
    out[pos]     = (char)(0xE0 | (cp >> 12));
    out[pos + 1] = (char)(0x80 | ((cp >> 6) & 0x3F));
    out[pos + 2] = (char)(0x80 | (cp & 0x3F));
    return 3;
  }
  if (pos + 4 > cap) return 0;
  out[pos]     = (char)(0xF0 | (cp >> 18));
  out[pos + 1] = (char)(0x80 | ((cp >> 12) & 0x3F));
  out[pos + 2] = (char)(0x80 | ((cp >> 6) & 0x3F));
  out[pos + 3] = (char)(0x80 | (cp & 0x3F));
  return 4;
}

// Reads exactly four hex digits. Returns false if they are not all hex.
static bool hex4(const char *p, unsigned long *out) {
  unsigned long v = 0;
  for (int i = 0; i < 4; i++) {
    const char c = p[i];
    v <<= 4;
    if (c >= '0' && c <= '9') v |= (unsigned long)(c - '0');
    else if (c >= 'a' && c <= 'f') v |= (unsigned long)(c - 'a' + 10);
    else if (c >= 'A' && c <= 'F') v |= (unsigned long)(c - 'A' + 10);
    else return false;
  }
  *out = v;
  return true;
}

bool jsonGetString(const char *json, const char *key, char *out, size_t outLen) {
  if (!out || outLen == 0) return false;
  const char *v = jsonFindValue(json, key);
  if (!v || *v != '"') return false;

  const size_t cap = outLen - 1;   // always leave room for the terminator
  size_t pos = 0;
  const char *p = v + 1;

  while (*p && *p != '"') {
    unsigned long cp;

    if (*p != '\\') {
      // Ordinary byte, including raw UTF-8 continuation bytes -- JSON.stringify
      // emits non-ASCII unescaped, so this is the path an emoji in the alias
      // actually takes.
      if (pos + 1 > cap) break;
      out[pos++] = *p++;
      continue;
    }

    p++;
    if (!*p) break;
    switch (*p) {
      case '"':  cp = '"';  p++; break;
      case '\\': cp = '\\'; p++; break;
      case '/':  cp = '/';  p++; break;
      case 'b':  cp = '\b'; p++; break;
      case 'f':  cp = '\f'; p++; break;
      case 'n':  cp = '\n'; p++; break;
      case 'r':  cp = '\r'; p++; break;
      case 't':  cp = '\t'; p++; break;
      case 'u': {
        if (!hex4(p + 1, &cp)) return false;
        p += 5;
        // Surrogate pair: anything outside the BMP arrives as two \u escapes.
        if (cp >= 0xD800 && cp <= 0xDBFF && p[0] == '\\' && p[1] == 'u') {
          unsigned long lo;
          if (hex4(p + 2, &lo) && lo >= 0xDC00 && lo <= 0xDFFF) {
            cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
            p += 6;
          }
        }
        // A lone surrogate is not a character. Substitute rather than emit
        // invalid UTF-8, which would make the whole alias unrenderable.
        if (cp >= 0xD800 && cp <= 0xDFFF) cp = 0xFFFD;
        break;
      }
      default: return false;   // not a JSON escape: the document is malformed
    }

    const size_t n = appendUtf8(out, pos, cap, cp);
    if (n == 0) break;         // no room: stop on a character boundary
    pos += n;
  }

  out[pos] = '\0';
  return true;
}
