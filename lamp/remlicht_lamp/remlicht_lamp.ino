/*
  Remlicht lamp (rear / helmet) - step 1
  ESP32-S3 + WS2812B. Receives the brake level from the CBU over ESP-NOW.

  Not yet in this step: deep sleep, pairing, encryption. Any CBU running this
  firmware nearby will drive this lamp.
*/
#include <FastLED.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "LampProtocol.h"

// ---- adjust to your hardware ----
#define LED_PIN   5
#define NUM_LEDS  8
#define TAIL_RED  40   // normal tail light, 0..255

CRGB leds[NUM_LEDS];

// Written by the receive callback (WiFi task), read by loop().
volatile uint8_t  rxLevel = 0;
volatile uint8_t  rxDemo  = 0;
volatile uint32_t rxAt    = 0;
volatile bool     rxSeen  = false;

void onReceive(const esp_now_recv_info_t *, const uint8_t *data, int len) {
  LampMsg m;
  if (len != sizeof(m)) return;
  memcpy(&m, data, sizeof(m));
  if (m.magic != LAMP_MAGIC) return;
  rxLevel = m.level;
  rxDemo  = m.demo;
  rxAt    = millis();
  rxSeen  = true;
}

void setup() {
  Serial.begin(115200);
  FastLED.addLeds<WS2812B, LED_PIN, GRB>(leds, NUM_LEDS);

  FastLED.setBrightness(60);      // of 255: easy on USB and battery

  WiFi.mode(WIFI_STA);
  esp_wifi_set_ps(WIFI_PS_NONE);  // a sleeping radio misses packets
  esp_wifi_set_channel(LAMP_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onReceive);
}

void loop() {
  // Read rxAt BEFORE millis(): the other order can underflow if a packet
  // arrives in between.
  const uint32_t at = rxAt;
  const bool linked = rxSeen && (millis() - at < LAMP_TIMEOUT_MS);

  if (!linked) {
    // Tail light plus one blinking yellow LED: "not connected to the CBU".
    fill_solid(leds, NUM_LEDS, CRGB(TAIL_RED, 0, 0));
    leds[0] = (millis() % 1000 < 100) ? CRGB(80, 60, 0) : CRGB(TAIL_RED, 0, 0);
  } else if (rxDemo) {
    const uint8_t v = rxLevel;
    fill_solid(leds, NUM_LEDS, CRGB(v, v, 0));  // yellow: not a measurement
  } else {
    const uint8_t v = TAIL_RED + (uint16_t)(255 - TAIL_RED) * rxLevel / 255;
    fill_solid(leds, NUM_LEDS, CRGB(v, 0, 0));
  }
  // Once a second, so the link can be checked in the serial monitor.
  static uint32_t printedAt = 0;
  if (millis() - printedAt >= 1000) {
    printedAt = millis();
    Serial.printf("linked %d  level %u  demo %u\n", linked, rxLevel, rxDemo);
  }

  FastLED.show();
  delay(5);
}
