# 🚗 Ibiza Smart Mobility

**Ibiza Smart Mobility** is een open-source, IoT-gedreven voertuigplatform gebouwd met een ESP32. Het combineert adaptieve voertuigverlichting met gamified telematics en vormt de basis voor een privacy-vriendelijk carpool-netwerk.

Oorspronkelijk ontworpen voor een Seat Ibiza, maar toepasbaar op vrijwel elk voertuig.

---

## ✨ Features

### Het "Elastiek" Achterlicht
Een adaptief en sociaal achterlicht (WS2812 LEDs) dat vloeiend communiceert met achteropkomend verkeer. Het licht dimt bij optrekken en gloeit fel op bij uitrollen, zonder hinderlijk of illegaal te knipperen.

### Sensorfusie (GPS + Accelerometer)
Combineert een Ublox NEO-6M GPS (strategie & snelheid) met een MPU6050 accelerometer (reflexen & tunnels) voor boterzachte, schokvrije lichtanimaties.

### Eco-Coach & Gamification
Berekent live een **rij-score (0-100)** en bestraft hard remmen of agressief sturen.

### Bluetooth Low Energy (BLE)
Zendt live telemetrie-data (snelheid, G-krachten, score) uit naar een smartphone-app.

### Privacy-by-Design
Architectuur ontworpen om de eerste en laatste 2 kilometer van ritten te verbergen voor veilige, anonieme carpool-matching.

---

## 🛠️ Hardware Requirements (BOM)

Om deze module te bouwen, heb je de volgende componenten nodig:

- **Microcontroller:** ESP32 Development Board (met Wi-Fi & BLE)
- **Acceleratiemeter:** MPU6050 (I2C interface)
- **GPS Module:** Ublox NEO-6M (met antenne)
- **Verlichting:** WS2812(b) LED-ring of LED-strip
- **Voeding:** Zware 12V naar 5V Step-Down Buck Converter (min. 3 Ampère)
- **Beveiliging:** PC817 Optocoupler (of spanningsdeler) om het 12V remsignaal veilig te reduceren naar 3.3V voor de ESP32

---

## ⚡ Aansluitschema (Pinout)

| Component | ESP32 Pin | Opmerking |
|-----------|------------|------------|
| WS2812 LEDs | Pin 13 | Data in (DIN) van de LED-strip |
| 12V Rem-signaal | Pin 34 | ⚠️ **WAARSCHUWING:** Sluit 12V NOOIT direct aan! Gebruik een optocoupler! |
| GPS (TX) | Pin 16 | Naar de RX (Hardware Serial 2) van de ESP32 |
| GPS (RX) | Pin 17 | Naar de TX (Hardware Serial 2) van de ESP32 |
| MPU6050 (SDA) | Pin 21 | I2C Data |
| MPU6050 (SCL) | Pin 22 | I2C Clock |

---

## 💻 Software & Installatie

Dit project is geschreven in **C++** via de **Arduino IDE**.

### Benodigde Bibliotheken (Libraries)

Installeer de volgende libraries via de **Library Manager** in Arduino IDE:

- FastLED (voor de WS2812 verlichting)
- TinyGPSPlus (voor het parsen van de GPS NMEA-data)
- De standaard ESP32 board-libraries (inclusief BLE en Wire/I2C)

### Installatie-stappen

1. Clone deze repository of download de code.
2. Open `ibiza_smart_mobility.ino` in Arduino IDE.
3. Selecteer het juiste ESP32-board (bijv. `DOIT ESP32 DEVKIT V1`).
4. Pas indien nodig het aantal LEDs aan in de code:

```cpp
#define NUM_LEDS 12
```

5. Upload de code naar je ESP32.

---

## 📱 Bluetooth Data Lezen (Testen)

Je kunt de data direct uitlezen zonder zelf een app te bouwen:

1. Download de app **nRF Connect for Mobile** (iOS / Android).
2. Scan naar Bluetooth-apparaten en maak verbinding met **"Ibiza Eco Coach"**.
3. Abonneer je op de notificaties van de data-characteristic.

Je ontvangt nu elke seconde een JSON-pakket zoals:

```json
{
  "snelheid": 100.0,
  "score": 98,
  "g_kracht": 0.05
}
```

---

## ⚖️ Juridische Disclaimer

> **Let op:** De Nederlandse verkeerswetgeving (Regeling voertuigen Artikel 5.2.57) stelt zeer strenge eisen aan externe autoverlichting. Zelfbouw LED-strips beschikken niet over een geldig Europees E-keurmerk.

Hoewel dit systeem is ontworpen om de **geest van de wet** te respecteren (enkel rood licht, geen knipperen, geen ongebruikelijke vormen), blijft het gebruik op de openbare weg geheel op eigen risico.

Het wordt sterk aangeraden een **bypass-schakelaar** in te bouwen om het systeem uit te schakelen tijdens officiële APK-keuringen.

---

## ❤️ Gemaakt voor de makers, hackers en eco-drivers.