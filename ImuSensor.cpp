// I2C drivers for the MPU6050 family and the BMI160.
//
// Compiled out entirely on the host: the algorithm's tests drive an ImuSensor
// implementation of their own, and nothing here is part of the math.
#ifdef ARDUINO

#include "ImuSensor.h"
#include <Arduino.h>
#include <Wire.h>

// ---- MPU6050 registers ----
// Counts-to-g conversion: both chips output a signed 16-bit two's-complement
// count per axis, spanning the chip's configured full-scale range over the
// full int16 span [-32768, 32767]. For a full-scale range of +/-R g, that's
// LSB_PER_G = 32768 / R.
// The MPU here runs at its power-on-reset default full-scale range of +/-2g
// (ACCEL_CONFIG is never touched, so the default stands):
//   LSB_PER_G = 32768 / 2 = 16384.
#define MPU_ADDR              0x68
#define MPU_ADDR_ALT          0x69   // same part with AD0 tied high
#define MPU_REG_PWR_MGMT_1    0x6B
#define MPU_REG_ACCEL_XOUT_H  0x3B
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_GYRO_XOUT_H   0x43
#define MPU_REG_WHO_AM_I      0x75
#define MPU_REG_CONFIG        0x1A   // DLPF_CFG (gyro on all parts, accel on 6050)
#define MPU_REG_ACCEL_CONFIG2 0x1D   // A_DLPF_CFG -- MPU6500-family ONLY, see below
#define MPU_LSB_PER_G         16384.0f

// Gyro full-scale range: both chips are configured to +/-1000 deg/s below, so
// they share one scale factor, LSB_PER_DPS = 32768 / 1000 = 32.768 (the
// datasheets round this to 32.8). +/-1000 is chosen over the MPU's +/-250
// power-on default because a rider snapping their head around on a helmet
// mount clears 250 deg/s easily, and a saturated gyro corrupts the integrated
// tilt reference exactly when it is being trusted most.
#define GYRO_LSB_PER_DPS 32.8f

// ---- BMI160 registers ----
// detectBmi() explicitly sets ACC_RANGE = 0x05, which per the BMI160 datasheet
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

static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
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

bool I2cImuSensor::detectMpu() {
  // Probe BOTH addresses: AD0 low = 0x68, AD0 high = 0x69. Modules that pull
  // AD0 high, or leave it floating near VCC, sit at 0x69.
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
    addr_ = adr;
    whoAmI_ = who;
    type_ = IMU_MPU6050;
    return true;
  }
  return false;
}

bool I2cImuSensor::detectBmi() {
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
      // The data registers keep delivering samples taken at the reset default of
      // +/-2g for a few tens of ms. Read with the +/-4g scale they show 2 g at
      // rest, and the boot calibration rejects the pass as "unit was moving".
      delay(100);
      Serial.printf("BMI160 found at 0x%02X\n", adr);
      addr_ = adr;
      whoAmI_ = id;
      type_ = IMU_BMI160;
      return true;
    }
  }
  return false;
}

bool I2cImuSensor::detect() {
  if (detectMpu()) {
    Serial.println("IMU Detected: MPU6050");
    return true;
  }
  if (detectBmi()) {
    Serial.println("IMU Detected: BMI160");
    return true;
  }
  type_ = IMU_NONE;
  addr_ = 0;
  return false;
}

const char *I2cImuSensor::name() const {
  switch (type_) {
    case IMU_MPU6050: return "mpu";
    case IMU_BMI160:  return "bmi160";
    default:          return "none";
  }
}

bool I2cImuSensor::read(ImuSample &out, bool wantGyro) {
  uint8_t b[6];
  out.haveAccel = out.haveGyro = false;

  if (type_ == IMU_MPU6050) {
    if (i2cRead(addr_, MPU_REG_ACCEL_XOUT_H, b, 6)) {
      out.ax = (int16_t)(b[0] << 8 | b[1]) / MPU_LSB_PER_G;
      out.ay = (int16_t)(b[2] << 8 | b[3]) / MPU_LSB_PER_G;
      out.az = (int16_t)(b[4] << 8 | b[5]) / MPU_LSB_PER_G;
      out.haveAccel = true;
    }
    if (wantGyro && i2cRead(addr_, MPU_REG_GYRO_XOUT_H, b, 6)) {
      out.gx = (int16_t)(b[0] << 8 | b[1]) / GYRO_LSB_PER_DPS;
      out.gy = (int16_t)(b[2] << 8 | b[3]) / GYRO_LSB_PER_DPS;
      out.gz = (int16_t)(b[4] << 8 | b[5]) / GYRO_LSB_PER_DPS;
      out.haveGyro = true;
    }
  } else if (type_ == IMU_BMI160) {
    if (i2cRead(addr_, REG_DATA_ACC, b, 6)) {
      out.ax = (int16_t)(b[1] << 8 | b[0]) / ACC_LSB_PER_G;
      out.ay = (int16_t)(b[3] << 8 | b[2]) / ACC_LSB_PER_G;
      out.az = (int16_t)(b[5] << 8 | b[4]) / ACC_LSB_PER_G;
      out.haveAccel = true;
    }
    if (wantGyro && i2cRead(addr_, REG_DATA_GYR, b, 6)) {
      out.gx = (int16_t)(b[1] << 8 | b[0]) / GYRO_LSB_PER_DPS;
      out.gy = (int16_t)(b[3] << 8 | b[2]) / GYRO_LSB_PER_DPS;
      out.gz = (int16_t)(b[5] << 8 | b[4]) / GYRO_LSB_PER_DPS;
      out.haveGyro = true;
    }
  }

  return out.haveAccel || out.haveGyro;
}

// Prints every device that ACKs on the I2C bus, plus the two ID registers that
// distinguish the parts this firmware knows. Runs on the real bus, with the
// real pins and clock the firmware itself uses -- which a separate scanner
// sketch cannot tell you, because it proves nothing about THIS build's wiring.
// The distinction it buys you: an empty bus is a wiring or power fault, while
// an ACK with an unexpected ID is a chip this firmware does not yet accept.
void I2cImuSensor::busScan(int sdaPin, int sclPin) {
  Serial.printf("I2C scan on SDA=%d SCL=%d:\n", sdaPin, sclPin);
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

#endif  // ARDUINO
