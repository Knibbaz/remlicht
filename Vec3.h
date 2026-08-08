// Vec3 -- a 3-vector, and the handful of operations the brake math needs.
//
// PURE C++: no Arduino.h, no Wire, no FastLED. This header must stay
// host-compilable so the algorithm can be unit-tested on a laptop.
//
// This exists because the firmware used to carry about fifteen separate
// xxxX/xxxY/xxxZ triples as loose globals (gravX/gravY/gravZ, fwdX/fwdY/fwdZ,
// lockSumX/..., lockGravX/..., calOffX/...), and every geometric operation was
// written out three times by hand. That is not just verbose: a dot product
// spelled out inline is a place where one of the three terms can quietly say
// `Y` where it meant `Z`, and nothing in the type system objects.
#pragma once

#include <math.h>

struct Vec3 {
  float x = 0, y = 0, z = 0;

  Vec3() = default;
  Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

  Vec3 operator+(const Vec3 &o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
  Vec3 operator-(const Vec3 &o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
  Vec3 operator*(float s) const       { return Vec3(x * s, y * s, z * s); }
  Vec3 operator-() const              { return Vec3(-x, -y, -z); }

  Vec3 &operator+=(const Vec3 &o) { x += o.x; y += o.y; z += o.z; return *this; }
  Vec3 &operator-=(const Vec3 &o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
  Vec3 &operator*=(float s)       { x *= s;   y *= s;   z *= s;   return *this; }

  float dot(const Vec3 &o) const { return x * o.x + y * o.y + z * o.z; }

  Vec3 cross(const Vec3 &o) const {
    return Vec3(y * o.z - z * o.y,
                z * o.x - x * o.z,
                x * o.y - y * o.x);
  }

  // Squared length. Preferred over norm() wherever the value is only being
  // compared against a threshold or used as a divisor, since it skips a sqrt.
  float norm2() const { return x * x + y * y + z * z; }
  float norm() const  { return sqrtf(norm2()); }

  // The L1 norm (sum of absolute values). Used only by the sleep timer's
  // motion proxy, which wants "is this near 1 and holding still" cheaply and
  // does not need rotation-invariance. Everything in the tilt math must use
  // norm() instead -- see the note at KinematicsEngine::update().
  float normL1() const { return fabsf(x) + fabsf(y) + fabsf(z); }

  // Unit vector, or (0,0,0) if this is too short to have a direction.
  // Callers that cannot accept a zero vector must test with isZero() first;
  // returning zero rather than NaN is what keeps a degenerate case
  // recoverable instead of poisoning every later sample.
  Vec3 normalized(float eps = 1e-6f) const {
    float n = norm();
    return (n > eps) ? Vec3(x / n, y / n, z / n) : Vec3();
  }

  bool isZero(float eps = 1e-6f) const { return norm2() <= eps * eps; }

  // This vector with any component along `axis` removed, i.e. its projection
  // onto the plane perpendicular to `axis`. `axis` need not be a unit vector.
  // Used in two places that must agree exactly: keeping the learned travel
  // axis horizontal (perpendicular to gravity), and splitting a measured
  // acceleration into its vertical and horizontal parts.
  Vec3 rejectFrom(const Vec3 &axis) const {
    float a2 = axis.norm2();
    if (a2 <= 1e-12f) return *this;
    return *this - axis * (dot(axis) / a2);
  }

  // Angle to another vector, in degrees. Both must be non-zero.
  float angleDeg(const Vec3 &o) const {
    float d = norm() * o.norm();
    if (d <= 1e-12f) return 0.0f;
    float c = dot(o) / d;
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    return acosf(c) * 57.2957795f;
  }
};
