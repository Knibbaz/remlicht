/*
 * SLIM REMLICHT - firmware v0.1.0
 * Knibbaz, juli 2026
 *
 * Werkt NU op:  ESP-WROOM-32 + WS2812 LED-ring (8/12/16/24 leds)
 * Werkt STRAKS op: ESP32-C3 + WS2812B strip 144/m + BMI160
 *
 * Zonder aangesloten BMI160 start hij automatisch in DEMO-modus:
 * een gesimuleerde remgolf, zodat je de LED-ring en de complete
 * BLE-structuur nu al kunt testen met de nRF Connect app.
 *
 * Benodigde libraries (Library Manager):
 *   - FastLED
 *   - NimBLE-Arduino  (versie 1.4.x)
 *
 * Flashen: kies een partition scheme MET OTA, bijv.
 * "Minimal SPIFFS (1.9MB APP with OTA)". Dit is eenmalig en
 * verplicht voor de latere over-the-air updates.
 */

#include <Arduino.h>
#include <Wire.h>
#include <FastLED.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <HTTPUpdate.h>

// ================== HARDWARE CONFIG ==================
// WROOM-32 (nu):  LED_PIN 4,  SDA 21, SCL 22, WAKE_PIN 33
// ESP32-C3 (straks): LED_PIN 4, SDA 8,  SCL 9,  WAKE_PIN 3 (GPIO0-5 = wake-capable)
#define LED_PIN        4
#define NUM_LEDS       24      // <-- zet op het aantal leds van jouw ring (8/12/16/24)
#define I2C_SDA        21
#define I2C_SCL        22
#define BMI_INT1_PIN   33      // INT1 van de BMI160, nodig voor wakker worden

#define FW_VERSION     "0.1.0"
#define DEVICE_NAME    "Remlicht"

// ================== BLE UUID's (het vaste contract met de app) ==================
// Eenmalig gegenereerd. NOOIT meer wijzigen: de app bouwt hierop.
#define UUID_SERVICE   "8f1d0001-4b3a-4e6f-9c2d-7a5e1b8c3d40"
#define UUID_TELEMETRY "8f1d0002-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // notify
#define UUID_CONFIG    "8f1d0003-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // read/write
#define UUID_COMMAND   "8f1d0004-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // write
#define UUID_DEVINFO   "8f1d0005-4b3a-4e6f-9c2d-7a5e1b8c3d40"  // read

// ================== BMI160 registers (minimale eigen driver, geen library nodig) ==================
#define BMI160_ADDR1   0x68
#define BMI160_ADDR2   0x69
#define REG_CHIPID     0x00    // hoort 0xD1 te zijn
#define REG_DATA_ACC   0x12    // 6 bytes: X L/H, Y L/H, Z L/H
#define REG_CMD        0x7E
#define CMD_SOFTRESET  0xB6
#define CMD_ACC_NORMAL 0x11
#define CMD_GYR_NORMAL 0x15
#define REG_ACC_RANGE  0x41
#define ACC_RANGE_4G   0x05    // +/-4g is ruim genoeg voor remmen
#define ACC_LSB_PER_G  8192.0f // bij +/-4g

// ================== Instellingen (NVS) ==================
struct Config {
  uint8_t  profiel;        // 0 = auto, 1 = fiets
  float    drempelLicht;   // g waarbij eerste leds aangaan
  float    drempelHard;    // g waarbij alles brandt
  uint8_t  helderheid;     // 0-255
  uint16_t filterMs;       // laagdoorlaatfilter op de remwaarde
  uint16_t slaapMin;       // minuten zonder beweging tot deep sleep
  bool     altijdBereikbaar; // opt-in: BLE aan in rust (kost accu!)
};
Config cfg;
Preferences prefs;

void configDefaults(uint8_t profiel) {
  cfg.profiel = profiel;
  if (profiel == 0) { cfg.drempelLicht = 0.15f; cfg.drempelHard = 0.50f; cfg.filterMs = 100; }
  else              { cfg.drempelLicht = 0.08f; cfg.drempelHard = 0.25f; cfg.filterMs = 180; }
  cfg.helderheid = 160;
  cfg.slaapMin = 5;
  cfg.altijdBereikbaar = false;   // standaard UIT, bewust via app aanzetten
}

void configLaad() {
  prefs.begin("remlicht", true);
  if (!prefs.isKey("prof")) { prefs.end(); configDefaults(1); configBewaar(); return; }
  cfg.profiel        = prefs.getUChar("prof", 1);
  cfg.drempelLicht   = prefs.getFloat("dLicht", 0.08f);
  cfg.drempelHard    = prefs.getFloat("dHard", 0.25f);
  cfg.helderheid     = prefs.getUChar("helder", 160);
  cfg.filterMs       = prefs.getUShort("filt", 180);
  cfg.slaapMin       = prefs.getUShort("slaap", 5);
  cfg.altijdBereikbaar = prefs.getBool("altijd", false);
  prefs.end();
}

void configBewaar() {
  prefs.begin("remlicht", false);
  prefs.putUChar("prof", cfg.profiel);
  prefs.putFloat("dLicht", cfg.drempelLicht);
  prefs.putFloat("dHard", cfg.drempelHard);
  prefs.putUChar("helder", cfg.helderheid);
  prefs.putUShort("filt", cfg.filterMs);
  prefs.putUShort("slaap", cfg.slaapMin);
  prefs.putBool("altijd", cfg.altijdBereikbaar);
  prefs.end();
}

// Kalibratie-offsets apart bewaard
float calOffX = 0, calOffY = 0, calOffZ = 0;
void calLaad() {
  prefs.begin("remcal", true);
  calOffX = prefs.getFloat("ox", 0); calOffY = prefs.getFloat("oy", 0); calOffZ = prefs.getFloat("oz", 0);
  prefs.end();
}
void calBewaar() {
  prefs.begin("remcal", false);
  prefs.putFloat("ox", calOffX); prefs.putFloat("oy", calOffY); prefs.putFloat("oz", calOffZ);
  prefs.end();
}

// ================== Globale staat ==================
CRGB leds[NUM_LEDS];
bool demoModus = false;          // true als er geen BMI160 gevonden is
uint8_t bmiAddr = 0;
float remG = 0;                  // huidige gefilterde remkracht in g
float gravX = 0, gravY = 0, gravZ = 1.0f;   // laagdoorlaat-schatting van de zwaartekracht
uint32_t laatsteBeweging = 0;    // millis() van laatste significante beweging
bool otaGevraagd = false;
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
      Serial.printf("BMI160 gevonden op 0x%02X\n", bmiAddr);
      return true;
    }
  }
  return false;
}

// Leest acceleratie in g. Retourneert false bij I2C-fout.
bool bmiLeesAccel(float &ax, float &ay, float &az) {
  uint8_t b[6];
  if (!bmiRead(REG_DATA_ACC, b, 6)) return false;
  ax = (int16_t)(b[1] << 8 | b[0]) / ACC_LSB_PER_G - calOffX;
  ay = (int16_t)(b[3] << 8 | b[2]) / ACC_LSB_PER_G - calOffY;
  az = (int16_t)(b[5] << 8 | b[4]) / ACC_LSB_PER_G - calOffZ;
  return true;
}

// ================== Remdetectie ==================
// Montage-afspraak v1: X-as van de sensor wijst in de rijrichting.
// De zwaartekracht wordt met een traag laagdoorlaatfilter gevolgd en
// van de meting afgetrokken. Daardoor geeft stilstaan op een helling
// of het kantelen van het kastje GEEN rem-signaal (tilt-proof).
void updateRemdetectie(float dt) {
  float ax, ay, az;

  if (demoModus) {
    // Gesimuleerde remgolf: elke 4 seconden een remming van wisselende kracht
    float t = millis() / 1000.0f;
    float golf = fmodf(t, 4.0f);
    float kracht = 0.1f + 0.35f * (0.5f + 0.5f * sinf(t * 0.37f));
    float sim = (golf < 1.2f) ? kracht * sinf(golf / 1.2f * PI) : 0.0f;
    remG += (sim - remG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
    return;
  }

  if (!bmiLeesAccel(ax, ay, az)) return;

  // beweging bijhouden voor de slaapstand
  float totaal = fabsf(ax) + fabsf(ay) + fabsf(az);
  if (fabsf(totaal - 1.0f) > 0.06f) laatsteBeweging = millis();

  // zwaartekracht traag volgen (tijdconstante ~2 s)
  float aG = min(1.0f, dt / 2.0f);
  gravX += (ax - gravX) * aG;
  gravY += (ay - gravY) * aG;
  gravZ += (az - gravZ) * aG;

  // lineaire (zwaartekracht-vrije) acceleratie
  float lx = ax - gravX;

  // remmen = deceleratie langs de rijrichting (negatieve X)
  float ruw = max(0.0f, -lx);

  // laagdoorlaatfilter tegen hobbels en trillingen
  remG += (ruw - remG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
}

// ================== LED-weergave ==================
// Oplopende rode balk: bij drempelLicht gaan de eerste leds aan,
// bij drempelHard brandt alles op vol vermogen.
void updateLeds() {
  float f = 0;
  if (remG > cfg.drempelLicht)
    f = min(1.0f, (remG - cfg.drempelLicht) / (cfg.drempelHard - cfg.drempelLicht));

  int aan = (int)roundf(f * NUM_LEDS);
  for (int i = 0; i < NUM_LEDS; i++) {
    if (i < aan) {
      uint8_t fel = 90 + (uint8_t)(165 * f);   // feller naarmate harder geremd
      leds[i] = CRGB(fel, 0, 0);
    } else {
      leds[i] = CRGB::Black;
    }
  }
  FastLED.setBrightness(cfg.helderheid);
  FastLED.show();
}

// ================== BLE ==================
String configJson() {
  char b[200];
  snprintf(b, sizeof(b),
    "{\"profiel\":%u,\"dLicht\":%.2f,\"dHard\":%.2f,\"helder\":%u,\"filterMs\":%u,\"slaapMin\":%u,\"altijd\":%s}",
    cfg.profiel, cfg.drempelLicht, cfg.drempelHard, cfg.helderheid, cfg.filterMs, cfg.slaapMin,
    cfg.altijdBereikbaar ? "true" : "false");
  return String(b);
}

// heel simpele json-waarde-parser (v1, geen library nodig)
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

void doeKalibratie() {
  if (demoModus) return;
  // Voertuig stilzetten op vlakke ondergrond! 200 samples middelen.
  float sx = 0, sy = 0, sz = 0; int n = 0;
  calOffX = calOffY = calOffZ = 0;
  for (int i = 0; i < 200; i++) {
    float ax, ay, az;
    if (bmiLeesAccel(ax, ay, az)) { sx += ax; sy += ay; sz += az; n++; }
    delay(5);
  }
  if (n > 100) {
    // X en Y horen 0 te zijn in rust (sensor met X in rijrichting, Z omhoog)
    calOffX = sx / n;
    calOffY = sy / n;
    calOffZ = sz / n - 1.0f;   // Z hoort precies 1 g te zijn
    calBewaar();
    gravX = 0; gravY = 0; gravZ = 1.0f;
  }
}

class CmdCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    Serial.println("CMD: " + v);
    if (v == "CAL")     doeKalibratie();
    if (v == "REBOOT")  ESP.restart();
    if (v == "FACTORY") { configDefaults(cfg.profiel); configBewaar(); }
    // Formaat: OTA:ssid:wachtwoord:http://ip:poort/firmware.bin
    if (v.startsWith("OTA:")) {
      int p1 = v.indexOf(':', 4), p2 = v.indexOf(':', p1 + 1);
      if (p1 > 0 && p2 > 0) {
        otaSsid = v.substring(4, p1);
        otaPass = v.substring(p1 + 1, p2);
        otaUrl  = v.substring(p2 + 1);
        otaGevraagd = true;
      }
    }
  }
};

class CfgCallback : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &connInfo) override {
    String v = String(c->getValue().c_str());
    cfg.profiel      = (uint8_t)jsonGetF(v, "profiel", cfg.profiel);
    cfg.drempelLicht = jsonGetF(v, "dLicht", cfg.drempelLicht);
    cfg.drempelHard  = jsonGetF(v, "dHard",  cfg.drempelHard);
    cfg.helderheid   = (uint8_t)jsonGetF(v, "helder", cfg.helderheid);
    cfg.filterMs     = (uint16_t)jsonGetF(v, "filterMs", cfg.filterMs);
    cfg.slaapMin     = (uint16_t)jsonGetF(v, "slaapMin", cfg.slaapMin);
    cfg.altijdBereikbaar = jsonGetB(v, "altijd", cfg.altijdBereikbaar);
    configBewaar();
    chConfig->setValue(configJson().c_str());
  }
};

void bleStart() {
  NimBLEDevice::init(DEVICE_NAME);
  NimBLEServer *srv = NimBLEDevice::createServer();
  NimBLEService *svc = srv->createService(UUID_SERVICE);

  chTelemetry = svc->createCharacteristic(UUID_TELEMETRY, NIMBLE_PROPERTY::NOTIFY);
  chConfig    = svc->createCharacteristic(UUID_CONFIG, NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::WRITE);
  chConfig->setCallbacks(new CfgCallback());
  chConfig->setValue(configJson().c_str());

  NimBLECharacteristic *chCmd = svc->createCharacteristic(UUID_COMMAND, NIMBLE_PROPERTY::WRITE);
  chCmd->setCallbacks(new CmdCallback());

  chDevInfo = svc->createCharacteristic(UUID_DEVINFO, NIMBLE_PROPERTY::READ);
  char info[120];
  snprintf(info, sizeof(info), "{\"fw\":\"%s\",\"hw\":\"proto-wroom32\",\"demo\":%s,\"gps\":false}",
           FW_VERSION, demoModus ? "true" : "false");
  chDevInfo->setValue(info);

  svc->start();
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->setName(DEVICE_NAME);          // naam expliciet in de advertentie (nodig in 2.x)
  adv->addServiceUUID(UUID_SERVICE);
  adv->enableScanResponse(true);      // extra ruimte zodat naam + UUID beide passen
  adv->start();
  Serial.println("BLE actief: verbind met nRF Connect");
}

// ================== OTA via telefoonhotspot ==================
void doeOta() {
  otaGevraagd = false;
  fill_solid(leds, NUM_LEDS, CRGB(0, 0, 60)); FastLED.show();  // blauw = update-modus
  Serial.printf("OTA: verbinden met %s ...\n", otaSsid.c_str());
  WiFi.begin(otaSsid.c_str(), otaPass.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(200);
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("OTA: wifi mislukt");
    WiFi.disconnect(true); return;
  }
  Serial.println("OTA: firmware ophalen van " + otaUrl);
  WiFiClient client;
  t_httpUpdate_return r = httpUpdate.update(client, otaUrl);
  // Bij succes herstart hij vanzelf naar het nieuwe OTA-slot.
  // Mislukt de boot, dan valt de bootloader terug op het oude slot (rollback).
  if (r != HTTP_UPDATE_OK) Serial.printf("OTA mislukt: %s\n", httpUpdate.getLastErrorString().c_str());
  WiFi.disconnect(true);
}

// ================== Slaapstand ==================
// v1-skelet: deep sleep na cfg.slaapMin zonder beweging, wakker op INT1.
// Vereist dat de any-motion interrupt van de BMI160 op INT1 is geconfigureerd
// (registers 0x50-0x62). Dat stuk volgt in fase 2; de wake-bedrading en
// deze controle horen er nu al in.
void checkSlaap() {
  if (demoModus || cfg.altijdBereikbaar) return;
  if (millis() - laatsteBeweging < cfg.slaapMin * 60000UL) return;

  Serial.println("Geen beweging: deep sleep");
  fill_solid(leds, NUM_LEDS, CRGB::Black); FastLED.show();
  // TODO fase 2: BMI160 any-motion interrupt op INT1 activeren en
  //              accelerometer in low-power modus zetten.
  esp_sleep_enable_ext0_wakeup((gpio_num_t)BMI_INT1_PIN, 1);
  esp_deep_sleep_start();
}

// ================== Setup & loop ==================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nSlim remlicht " FW_VERSION);

  configLaad();
  calLaad();

  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);
  FastLED.setBrightness(cfg.helderheid);

  Wire.begin(I2C_SDA, I2C_SCL);
  pinMode(BMI_INT1_PIN, INPUT);

  if (!bmiInit()) {
    demoModus = true;
    Serial.println("Geen BMI160 gevonden: DEMO-modus actief");
  }

  laatsteBeweging = millis();
  bleStart();

  // korte opstart-animatie: rood rondje
  for (int i = 0; i < NUM_LEDS; i++) {
    fill_solid(leds, NUM_LEDS, CRGB::Black);
    leds[i] = CRGB::Red; FastLED.show(); delay(25);
  }
}

uint32_t vorigeMicros = 0, vorigeTelemetrie = 0;

void loop() {
  uint32_t nu = micros();
  float dt = (nu - vorigeMicros) / 1e6f;
  if (dt < 0.01f) return;        // ~100 Hz meetlus
  vorigeMicros = nu;

  updateRemdetectie(dt);
  updateLeds();

  // telemetrie 10x per seconde
  if (millis() - vorigeTelemetrie > 100) {
    vorigeTelemetrie = millis();
    char t[100];
    snprintf(t, sizeof(t), "{\"g\":%.3f,\"rem\":%s,\"demo\":%s}",
             remG, remG > cfg.drempelLicht ? "true" : "false", demoModus ? "true" : "false");
    chTelemetry->setValue(t);
    chTelemetry->notify();
  }

  if (otaGevraagd) doeOta();
  checkSlaap();
}
