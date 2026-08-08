// ImuSensor -- hardware abstraction for the inertial sensor.
//
// The interface (ImuSample, ImuSensor) is PURE C++ and host-compilable, so the
// brake algorithm can be driven from a recorded ride or a synthetic fixture on
// a laptop. Only the concrete I2C driver needs Arduino, and it is compiled out
// entirely when ARDUINO is not defined.
//
// SAMPLES ARE RAW. What comes out of read() is what the silicon measured, in
// physical units (g and deg/s) but with NO bias or scale correction applied.
// That is deliberate and it is a change from how this firmware used to work:
// imuReadAccel()/imuReadGyro() used to subtract the calibration offsets inside
// the driver, which put a piece of the algorithm's state (the gyro bias, which
// the algorithm itself continuously re-estimates at rest) behind the hardware
// boundary. Correction now belongs to KinematicsEngine, which owns that state,
// and the driver's only job is to talk to the chip.
#pragma once

#include <stdint.h>

// One synchronous reading of the sensor.
//
// haveAccel/haveGyro record what this particular read actually obtained. They
// are not a static property of the part: an I2C error on one of the two
// transfers leaves the other still usable, and a build with cfg.compFilter off
// deliberately never asks for the gyro at all.
struct ImuSample {
  float ax = 0, ay = 0, az = 0;   // specific force, g, sensor frame, RAW
  float gx = 0, gy = 0, gz = 0;   // angular rate, deg/s, sensor frame, RAW
  bool  haveAccel = false;
  bool  haveGyro  = false;
};

enum ImuType : uint8_t { IMU_NONE, IMU_MPU6050, IMU_BMI160 };

// The seam. Anything that can produce ImuSamples can drive the brake
// algorithm: the real chip, a recorded ride replayed from CSV, or a fixture
// that synthesises an exact 0.3 g brake to assert against.
class ImuSensor {
public:
  virtual ~ImuSensor() {}

  // Fills `out` with one reading. Returns false if nothing at all could be
  // read, in which case the caller should skip the sample rather than treat it
  // as zeros -- a dropped I2C transfer is not a measurement of stillness.
  //
  // wantGyro is a cost control, not a capability query. Six more bytes over a
  // 100 kHz bus is roughly 0.9 ms, and the sample loop's whole budget is 10 ms,
  // so a build running accel-only (cfg.compFilter off) must not pay for a
  // reading it will discard. The old imuReadGyro() was simply not called in
  // that case; passing the flag down keeps that saving explicit now that one
  // read() fetches both.
  virtual bool read(ImuSample &out, bool wantGyro = true) = 0;

  // What kind of part is behind this, for the device-info characteristic.
  virtual ImuType type() const = 0;

  // Short lowercase tag: "mpu", "bmi160", "none". Goes straight into the
  // devinfo JSON, so it is part of the app-facing contract.
  virtual const char *name() const = 0;
};

#ifdef ARDUINO

// The real thing: MPU6050-family or BMI160 over I2C.
//
// One class covers both parts rather than two subclasses, because detection
// and the register map are the only differences and both are a handful of
// bytes. Splitting them would mean the sketch owning a pointer whose type is
// only decided at runtime, for no gain.
class I2cImuSensor : public ImuSensor {
public:
  // Probes for a supported part on both possible addresses of each family.
  // Returns true and latches the type/address on success. Safe to call
  // repeatedly: this is what the demo-mode recovery path uses to pick up a
  // sensor whose connector was loose at boot.
  bool detect();

  bool read(ImuSample &out, bool wantGyro = true) override;
  ImuType type() const override { return type_; }
  const char *name() const override;

  uint8_t address() const { return addr_; }

  // Prints every device that ACKs on the bus, plus the two ID registers that
  // distinguish the parts this firmware knows. Runs on the real bus with the
  // real pins, which is what a separate scanner sketch cannot tell you.
  static void busScan(int sdaPin, int sclPin);

private:
  bool detectMpu();
  bool detectBmi();

  ImuType type_ = IMU_NONE;
  uint8_t addr_ = 0;
  uint8_t whoAmI_ = 0;
};

#endif  // ARDUINO
