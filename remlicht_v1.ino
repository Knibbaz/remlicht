/*
 * SMART BRAKE LIGHT - firmware v0.3.0
 * Knibbaz, July 2026
 *
 * Runs NOW on:   ESP-WROOM-32 + WS2812 LED ring + BMI160
 * Runs LATER on: ESP32-C3 + WS2812B strip 144/m + BMI160
 *
 * Without a BMI160 connected it automatically starts in DEMO mode.
 *
 * New in v0.3.0:
 *   - DEV_MODE compile flag. Set to 0 for production builds!
 *       DEV_MODE 1: firmware version in the BLE name ("Remlicht-A1B2 d0.3.0"),
 *                   rich telemetry (raw gravity estimate, free heap),
 *                   no pairing required for writes (fast iteration)
 *       DEV_MODE 0: clean name, lean telemetry, writes require bonding + PIN
 *
 * Required libraries: FastLED, NimBLE-Arduino 2.x
 * Partition scheme:   "Minimal SPIFFS (1.9MB APP with OTA)" (mandatory)
 */

#include <Arduino.h>
#include <Wire.h>
#include <FastLED.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPUpdate.h>
#include <esp_mac.h>

// ================== BUILD MODE ==================
#define DEV_MODE 1   // <-- 0 for production builds. Test at least once with 0 before release!

// ================== HARDWARE CONFIG ==================
// WROOM-32 (now):   LED_PIN 4, SDA 21, SCL 22, WAKE_PIN 33
// ESP32-C3 (later): LED_PIN 4, SDA 8,  SCL 9,  WAKE_PIN 3 (GPIO0-5 = wake-capable)
// NOTE: avoid GPIO12 for I2C on the WROOM-32: it is a bootstrap pin and a
// peripheral pulling it high during reset can prevent the board from booting.
// Safe alternatives: 21, 22, 25, 26, 27, 32, 33.
#define LED_PIN        4
#define NUM_LEDS       24      // <-- set to the number of leds on your ring (8/12/16/24)
#define I2C_SDA        21
#define I2C_SCL        22
#define BMI_INT1_PIN   33      // INT1 of the BMI160, required for wake-from-sleep

#define FW_VERSION     "0.3.0"
#define DEVICE_NAME    "Remlicht"   // prefix; full name becomes "Remlicht-XXXX"

// Pairing PIN. Hardcoded for the prototype.
// PRODUCTION: generate a unique PIN per unit, store it in NVS during
// factory flashing and print it on a sticker in the package.
#define PAIRING_PIN    482913

// Write properties: open in dev, bonded-only in production
#if DEV_MODE
  #define WRITE_PROPS (NIMBLE_PROPERTY::WRITE)
#else
  #define WRITE_PROPS (NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_ENC | NIMBLE_PROPERTY::WRITE_AUTHEN)
#endif

// ================== BLE UUIDs (the fixed contract with the app) ==================
// Generated once. NEVER change these: the app is built on them.
#define UUID_SERVICE   "8f1d0001-4b3a-4e6f-9c2d-7a5e1b8c3d40"
#define UUID_TELEMETRY "8f1d0002-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // notify (open)
#define UUID_CONFIG    "8f1d0003-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // read open, write per WRITE_PROPS
#define UUID_COMMAND   "8f1d0004-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // write per WRITE_PROPS
#define UUID_DEVINFO   "8f1d0005-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // read (open)

// ================== BMI160 registers (minimal driver, no library needed) ==================
#define BMI160_ADDR1   0x68
#define BMI160_ADDR2   0x69
#define REG_CHIPID     0x00    // should read 0xD1
#define REG_DATA_ACC   0x12    // 6 bytes: X L/H, Y L/H, Z L/H
#define REG_CMD        0x7E
#define CMD_SOFTRESET  0xB6
#define CMD_ACC_NORMAL 0x11
#define CMD_GYR_NORMAL 0x15
#define REG_ACC_RANGE  0x41
#define ACC_RANGE_4G   0x05    // +/-4g is plenty for braking
#define ACC_LSB_PER_G  8192.0f // at +/-4g

// ================== Settings (NVS) ==================
struct Config {
  uint8_t  profile;        // 0 = car, 1 = bike
  float    thresholdLight; // g at which the first leds turn on
  float    thresholdHard;  // g at which everything is lit
  uint8_t  brightness;     // 0-255
  uint16_t filterMs;       // low-pass filter on the brake value
  uint16_t sleepMin;       // minutes without motion until deep sleep
  bool     alwaysOn;       // opt-in: BLE reachable at rest (costs battery!)
  char     alias[24];      // user-facing display name, shown by the app
};
Config cfg;
Preferences prefs;

void configSave();  // forward declaration

void configDefaults(uint8_t profile) {
  cfg.profile = profile;
  if (profile == 0) { cfg.thresholdLight = 0.15f; cfg.thresholdHard = 0.50f; cfg.filterMs = 100; }
  else              { cfg.thresholdLight = 0.08f; cfg.thresholdHard = 0.25f; cfg.filterMs = 180; }
  cfg.brightness = 160;
  cfg.sleepMin = 5;
  cfg.alwaysOn = false;   // default OFF, user enables it consciously via the app
  strlcpy(cfg.alias, "", sizeof(cfg.alias));
}

void configLoad() {
  prefs.begin("remlicht", true);
  if (!prefs.isKey("prof")) { prefs.end(); configDefaults(1); configSave(); return; }
  cfg.profile        = prefs.getUChar("prof", 1);
  cfg.thresholdLight = prefs.getFloat("thLight", 0.08f);
  cfg.thresholdHard  = prefs.getFloat("thHard", 0.25f);
  cfg.brightness     = prefs.getUChar("bright", 160);
  cfg.filterMs       = prefs.getUShort("filt", 180);
  cfg.sleepMin       = prefs.getUShort("sleep", 5);
  cfg.alwaysOn       = prefs.getBool("always", false);
  prefs.getString("alias", cfg.alias, sizeof(cfg.alias));
  prefs.end();
}

void configSave() {
  prefs.begin("remlicht", false);
  prefs.putUChar("prof", cfg.profile);
  prefs.putFloat("thLight", cfg.thresholdLight);
  prefs.putFloat("thHard", cfg.thresholdHard);
  prefs.putUChar("bright", cfg.brightness);
  prefs.putUShort("filt", cfg.filterMs);
  prefs.putUShort("sleep", cfg.sleepMin);
  prefs.putBool("always", cfg.alwaysOn);
  prefs.putString("alias", cfg.alias);
  prefs.end();
}

// Calibration offsets, stored separately
float calOffX = 0, calOffY = 0, calOffZ = 0;
void calLoad() {
  prefs.begin("remcal", true);
  calOffX = prefs.getFloat("ox", 0); calOffY = prefs.getFloat("oy", 0); calOffZ = prefs.getFloat("oz", 0);
  prefs.end();
}
void calSave() {
  prefs.begin("remcal", false);
  prefs.putFloat("ox", calOffX); prefs.putFloat("oy", calOffY); prefs.putFloat("oz", calOffZ);
  prefs.end();
}

// ================== Global state ==================
CRGB leds[NUM_LEDS];
char deviceName[32];             // "Remlicht-XXXX" (+ " dX.Y.Z" in dev mode)
bool demoMode = false;           // true when no BMI160 was found
uint8_t bmiAddr = 0;
float brakeG = 0;                // current filtered brake force in g
float gravX = 0, gravY = 0, gravZ = 1.0f;   // low-pass estimate of gravity
uint32_t lastMotion = 0;         // millis() of last significant motion
bool otaRequested = false;
String otaSsid, otaPass, otaUrl;

NimBLECharacteristic *chTelemetry, *chConfig, *chDevInfo;

// ================== BMI160 helpers ==================
bool bmiWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(bmiAddr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool bmiRead(uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(bmiAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)bmiAddr, (int)len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

bool bmiInit() {
  for (uint8_t adr : {BMI160_ADDR1, BMI160_ADDR2}) {
    bmiAddr = adr;
    uint8_t id = 0;
    if (bmiRead(REG_CHIPID, &id, 1) && id == 0xD1) {
      bmiWrite(REG_CMD, CMD_SOFTRESET); delay(60);
      bmiWrite(REG_CMD, CMD_ACC_NORMAL); delay(5);
      bmiWrite(REG_CMD, CMD_GYR_NORMAL); delay(80);
      bmiWrite(REG_ACC_RANGE, ACC_RANGE_4G);
      Serial.printf("BMI160 found at 0x%02X\n", bmiAddr);
      return true;
    }
  }
  return false;
}

// Reads acceleration in g. Returns false on I2C error.
bool bmiReadAccel(float &ax, float &ay, float &az) {
  uint8_t b[6];
  if (!bmiRead(REG_DATA_ACC, b, 6)) return false;
  ax = (int16_t)(b[1] << 8 | b[0]) / ACC_LSB_PER_G - calOffX;
  ay = (int16_t)(b[3] << 8 | b[2]) / ACC_LSB_PER_G - calOffY;
  az = (int16_t)(b[5] << 8 | b[4]) / ACC_LSB_PER_G - calOffZ;
  return true;
}

// ================== Brake detection ==================
// Mounting convention v1: the sensor's X axis points in the direction of travel.
// Gravity is tracked with a slow low-pass filter and subtracted from the
// measurement. Standing still on a slope or tilting the housing therefore
// gives NO brake signal (tilt-proof).
void updateBrakeDetection(float dt) {
  float ax, ay, az;

  if (demoMode) {
    // Simulated brake wave: a braking event of varying force every 4 seconds
    float t = millis() / 1000.0f;
    float wave = fmodf(t, 4.0f);
    float force = 0.1f + 0.35f * (0.5f + 0.5f * sinf(t * 0.37f));
    float sim = (wave < 1.2f) ? force * sinf(wave / 1.2f * PI) : 0.0f;
    brakeG += (sim - brakeG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
    return;
  }

  if (!bmiReadAccel(ax, ay, az)) return;

  // track motion for the sleep logic
  float total = fabsf(ax) + fabsf(ay) + fabsf(az);
  if (fabsf(total - 1.0f) > 0.06f) lastMotion = millis();

  // slowly track gravity (time constant ~2 s)
  float aG = min(1.0f, dt / 2.0f);
  gravX += (ax - gravX) * aG;
  gravY += (ay - gravY) * aG;
  gravZ += (az - gravZ) * aG;

  // linear (gravity-free) acceleration
  float lx = ax - gravX;

  // braking = deceleration along the direction of travel (negative X)
  float raw = max(0.0f, -lx);

  // low-pass filter against bumps and vibration
  brakeG += (raw - brakeG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
}

// ================== LED rendering ==================
// Rising red bar: first leds turn on at thresholdLight,
// everything at full power at thresholdHard.
void updateLeds() {
  float f = 0;
  if (brakeG > cfg.thresholdLight)
    f = min(1.0f, (brakeG - cfg.thresholdLight) / (cfg.thresholdHard - cfg.thresholdLight));

  int lit = (int)roundf(f * NUM_LEDS);
  for (int i = 0; i < NUM_LEDS; i++) {
    if (i < lit) {
      uint8_t level = 90 + (uint8_t)(165 * f);   // brighter the harder you brake
      leds[i] = CRGB(level, 0, 0);
    } else {
      leds[i] = CRGB::Black;
    }
  }
  FastLED.setBrightness(cfg.brightness);
  FastLED.show();
}

// ================== BLE ==================
String configJson() {
  char b[260];
  snprintf(b, sizeof(b),
    "{\"profile\":%u,\"thLight\":%.2f,\"thHard\":%.2f,\"bright\":%u,\"filterMs\":%u,\"sleepMin\":%u,\"alwaysOn\":%s,\"alias\":\"%s\"}",
    cfg.profile, cfg.thresholdLight, cfg.thresholdHard, cfg.brightness, cfg.filterMs, cfg.sleepMin,
    cfg.alwaysOn ? "true" : "false", cfg.alias);
  return String(b);
}

// tiny json value parsers (v1, no library needed)
float jsonGetF(const String &s, const char *key, float def) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return def;
  i = s.indexOf(':', i);
  return s.substring(i + 1).toFloat();
}
bool jsonGetB(const String &s, const char *key, bool def) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return def;
  return s.indexOf("true", i) == s.indexOf(':', i) + 1;
}
// extracts a quoted string value: "alias":"My bike"
bool jsonGetS(const String &s, const char *key, char *out, size_t outLen) {
  int i = s.indexOf(String("\"") + key + "\"");
  if (i < 0) return false;
  i = s.indexOf(':', i);
  int q1 = s.indexOf('"', i + 1);
  int q2 = s.indexOf('"', q1 + 1);
  if (q1 < 0 || q2 < 0) return false;
  strlcpy(out, s.substring(q1 + 1, q2).c_str(), outLen);
  return true;
}

void runCalibration() {
  if (demoMode) return;
  // Vehicle must be stationary on level ground! Average 200 samples.
  float sx = 0, sy = 0, sz = 0; int n = 0;
  calOffX = calOffY = calOffZ = 0;
  for (int i = 0; i < 200; i++) {
    float ax, ay, az;
    if (bmiReadAccel(ax, ay, az)) { sx += ax; sy += ay; sz += az; n++; }
    delay(5);
  }
  if (n > 100) {
    // X and Y should be 0 at rest (sensor mounted with X forward, Z up)
    calOffX = sx / n;
    calOffY = sy / n;
    calOffZ = sz / n - 1.0f;   // Z should read exactly 1 g
    calSave();
    gravX = 0; gravY = 0; gravZ = 1.0f;
  }
}

// NimBLE 2.x callback signature: onWrite takes a NimBLEConnInfo reference
class CmdCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    Serial.println("CMD: " + v);
    if (v == "CAL")     runCalibration();
    if (v == "REBOOT")  ESP.restart();
    if (v == "FACTORY") { configDefaults(cfg.profile); configSave(); }
    if (v == "UNPAIR") {
      // Removes all bonds, e.g. when the light changes owner.
      // The next connection will require the pairing PIN again.
      NimBLEDevice::deleteAllBonds();
      Serial.println("All bonds removed");
    }
    // Format: OTA:ssid:password:http://ip:port/firmware.bin
    if (v.startsWith("OTA:")) {
      int p1 = v.indexOf(':', 4), p2 = v.indexOf(':', p1 + 1);
      if (p1 > 0 && p2 > 0) {
        otaSsid = v.substring(4, p1);
        otaPass = v.substring(p1 + 1, p2);
        otaUrl  = v.substring(p2 + 1);
        otaRequested = true;
      }
    }
  }
};

class CfgCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    cfg.profile        = (uint8_t)jsonGetF(v, "profile", cfg.profile);
    cfg.thresholdLight = jsonGetF(v, "thLight", cfg.thresholdLight);
    cfg.thresholdHard  = jsonGetF(v, "thHard",  cfg.thresholdHard);
    cfg.brightness     = (uint8_t)jsonGetF(v, "bright", cfg.brightness);
    cfg.filterMs       = (uint16_t)jsonGetF(v, "filterMs", cfg.filterMs);
    cfg.sleepMin       = (uint16_t)jsonGetF(v, "sleepMin", cfg.sleepMin);
    cfg.alwaysOn       = jsonGetB(v, "alwaysOn", cfg.alwaysOn);
    jsonGetS(v, "alias", cfg.alias, sizeof(cfg.alias));
    configSave();
    chConfig->setValue(configJson().c_str());
  }
};

void bleStart() {
  // Unique name per unit: prefix + last two MAC bytes, e.g. "Remlicht-A1B2".
  // This is the permanent "serial number" name; the user-facing alias
  // lives in the Config characteristic and can change freely.
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
#if DEV_MODE
  // Dev builds advertise the firmware version too: "Remlicht-A1B2 d0.3.0".
  // Keep the total under ~26 chars or it won't fit the advertisement.
  snprintf(deviceName, sizeof(deviceName), "%s-%02X%02X d%s",
           DEVICE_NAME, mac[4], mac[5], FW_VERSION);
#else
  snprintf(deviceName, sizeof(deviceName), "%s-%02X%02X",
           DEVICE_NAME, mac[4], mac[5]);
#endif

  NimBLEDevice::init(deviceName);

  // Security: bonding with a passkey known by the owner.
  // In DEV_MODE the write characteristics don't enforce it (fast iteration),
  // but the security stack stays configured so production behaviour is close.
  NimBLEDevice::setSecurityAuth(true, true, true);
  NimBLEDevice::setSecurityPasskey(PAIRING_PIN);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);

  NimBLEServer *srv = NimBLEDevice::createServer();
  NimBLEService *svc = srv->createService(UUID_SERVICE);

  // Telemetry: open. Anyone nearby may watch the brake values (harmless,
  // and convenient for demos), but cannot change anything.
  chTelemetry = svc->createCharacteristic(UUID_TELEMETRY, NIMBLE_PROPERTY::NOTIFY);

  // Config: reading is open, writing per WRITE_PROPS (bonded-only in production).
  chConfig = svc->createCharacteristic(UUID_CONFIG,
      NIMBLE_PROPERTY::READ | WRITE_PROPS);
  chConfig->setCallbacks(new CfgCallback());
  chConfig->setValue(configJson().c_str());

  // Commands: per WRITE_PROPS (bonded-only in production).
  NimBLECharacteristic *chCmd = svc->createCharacteristic(UUID_COMMAND, WRITE_PROPS);
  chCmd->setCallbacks(new CmdCallback());

  chDevInfo = svc->createCharacteristic(UUID_DEVINFO, NIMBLE_PROPERTY::READ);
  char info[160];
  snprintf(info, sizeof(info),
           "{\"fw\":\"%s\",\"hw\":\"proto-wroom32\",\"name\":\"%s\",\"dev\":%s,\"demo\":%s,\"gps\":false}",
           FW_VERSION, deviceName, DEV_MODE ? "true" : "false", demoMode ? "true" : "false");
  chDevInfo->setValue(info);

  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setName(deviceName);        // NimBLE 2.x: name must be set explicitly
  adv->addServiceUUID(UUID_SERVICE);
  adv->enableScanResponse(true);   // extra room so name + UUID both fit
  adv->start();
  Serial.printf("BLE active as '%s': connect with nRF Connect\n", deviceName);
}

// ================== OTA via phone hotspot ==================
void runOta() {
  otaRequested = false;
  fill_solid(leds, NUM_LEDS, CRGB(0, 0, 60)); FastLED.show();  // blue = update mode
  Serial.printf("OTA: connecting to %s ...\n", otaSsid.c_str());
  WiFi.begin(otaSsid.c_str(), otaPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("OTA: wifi failed");
    WiFi.disconnect(true); return;
  }
  Serial.println("OTA: fetching firmware from " + otaUrl);
  WiFiClient client;
  t_httpUpdate_return r = httpUpdate.update(client, otaUrl);
  // On success it reboots into the new OTA slot automatically.
  // If the new firmware fails to boot, the bootloader rolls back
  // to the previous slot: the unit can never brick itself.
  if (r != HTTP_UPDATE_OK) Serial.printf("OTA failed: %s\n", httpUpdate.getLastErrorString().c_str());
  WiFi.disconnect(true);
}

// ================== Sleep ==================
// v1 skeleton: deep sleep after cfg.sleepMin without motion, wake on INT1.
// Requires the BMI160 any-motion interrupt to be configured on INT1
// (registers 0x50-0x62). That part follows in phase 2; the wake wiring
// and this check belong here already.
void checkSleep() {
  if (demoMode || cfg.alwaysOn) return;
  if (millis() - lastMotion < cfg.sleepMin * 60000UL) return;

  Serial.println("No motion: entering deep sleep");
  fill_solid(leds, NUM_LEDS, CRGB::Black); FastLED.show();
  // TODO phase 2: enable BMI160 any-motion interrupt on INT1 and
  //               put the accelerometer in low-power mode.
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BMI_INT1_PIN, 1);
  esp_deep_sleep_start();
}

// ================== Setup & loop ==================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nSmart brake light " FW_VERSION);
#if DEV_MODE
  Serial.println("*** DEV_MODE build: not for release! ***");
#endif

  configLoad();
  calLoad();

  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(cfg.brightness);

  Wire.begin(I2C_SDA, I2C_SCL);
  pinMode(BMI_INT1_PIN, INPUT);

  if (!bmiInit()) {
    demoMode = true;
    Serial.println("No BMI160 found: DEMO mode active");
  }

  lastMotion = millis();
  bleStart();

  // short startup animation: red circle
  for (int i = 0; i < NUM_LEDS; i++) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    leds[i] = CRGB::Red; FastLED.show(); delay(25);
  }
}

uint32_t prevMicros = 0, prevTelemetry = 0;

void loop() {
  uint32_t now = micros();
  float dt = (now - prevMicros) / 1e6f;
  if (dt < 0.01f) return;        // ~100 Hz measurement loop
  prevMicros = now;

  updateBrakeDetection(dt);
  updateLeds();

  // telemetry 10x per second
  if (millis() - prevTelemetry > 100) {
    prevTelemetry = millis();
    char t[200];
#if DEV_MODE
    // Rich dev telemetry: gravity estimate per axis + free heap.
    // Flat and still on the desk this should read gx~0, gy~0, gz~1.00.
    snprintf(t, sizeof(t),
      "{\"g\":%.3f,\"braking\":%s,\"demo\":%s,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"heap\":%u}",
      brakeG, brakeG > cfg.thresholdLight ? "true" : "false",
      demoMode ? "true" : "false", gravX, gravY, gravZ, ESP.getFreeHeap());
#else
    snprintf(t, sizeof(t), "{\"g\":%.3f,\"braking\":%s,\"demo\":%s}",
      brakeG, brakeG > cfg.thresholdLight ? "true" : "false", demoMode ? "true" : "false");
#endif
    chTelemetry->setValue(t);
    chTelemetry->notify();
  }

  if (otaRequested) runOta();
  checkSleep();
}
