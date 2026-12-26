// CBU side of the lamp radio link: ESP-NOW broadcast, next to BLE.
#pragma once
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "LampProtocol.h"

static const uint8_t LAMP_BROADCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Do not disable WiFi modem sleep here: BLE and WiFi share one radio and the
// coexistence layer requires it. It does not delay transmitting.
static inline void lampLinkBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // lamps are close; smaller current peaks
  esp_wifi_set_channel(LAMP_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed: lamps will not be driven");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, LAMP_BROADCAST, 6);
  peer.channel = LAMP_CHANNEL;
  esp_now_add_peer(&peer);
}

// Call every loop: sends at once on a change, otherwise every LAMP_REPEAT_MS.
static inline void lampLinkSend(uint8_t level, bool demo) {
  static LampMsg last = {};
  static uint32_t sentAt = 0;
  const LampMsg m = {LAMP_MAGIC, level, (uint8_t)demo};
  if (m.level == last.level && m.demo == last.demo &&
      millis() - sentAt < LAMP_REPEAT_MS) return;
  last = m;
  sentAt = millis();
  esp_now_send(LAMP_BROADCAST, (const uint8_t *)&m, sizeof(m));
}
