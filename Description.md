# Executive Summary: Project "Ibiza Smart Mobility"

## 1. De Visie: Van Gadget naar Smart Mobility Platform

Wat begon als een experimenteel bureau-project met een haperende ESP32 en een LED-ring, is geëvolueerd naar de blauwdruk voor een schaalbaar **Gamified Telematics & Smart Mobility Platform**.

Het systeem combineert goedkope in-car hardware met een smartphone-app via **Bluetooth Low Energy (BLE)**. Het doel:

- Verkeersveiligheid vergroten via adaptieve verlichting.
- Milieubewustzijn creëren via eco-coaching.
- Carpoolen stimuleren met volledige respect voor privacy.

---

## 2. Juridisch Kader: Navigeren door de "Grijze Zone"

De Nederlandse verkeerswetgeving (RDW) is bijzonder streng voor voertuigverlichting. Dit project is expliciet ontworpen om de intentie van de wet te respecteren, door de grenzen op te zoeken van wat technisch gedoogd wordt.

### Wat de wet verbiedt

#### Artikel 5.2.57 Regeling voertuigen
Een auto mag naar achteren uitsluitend:

- rood licht;
- oranje knipperlichten;
- witte achteruitrijlampen;

uitstralen.

Het Nederlandse stelsel is een **gesloten systeem**: alles wat niet expliciet is toegestaan, is in principe verboden.

#### Artikel 5 Wegenverkeerswet (Kapstokartikel)

Het is verboden om gevaar of hinder te veroorzaken. Matrixborden met cijfers of teksten (bijvoorbeeld een weergegeven snelheid) vormen een illegale afleiding voor achteropkomend verkeer.

#### Knipperen en vormverandering

Niet toegestaan:

- achterlichten die van vorm veranderen;
- een "vollopende" LED-balk;
- zelfbouw Emergency Stop Signals die agressief knipperen.

---

### Onze "Omdenk"-oplossing: De Grijze Zone

Het systeem communiceert uitsluitend via de **lichtintensiteit van een massief rood lichtvlak**.

#### Legaal trigger-signaal
Het systeem wordt fysiek overruled door het originele 12V-remlichtsignaal. Bij remmen brandt de LED-strip direct op 100%.

#### Altijd rood, altijd aan
Alle LEDs branden gedurende de volledige rit. Alleen de helderheid verandert.

#### Geen afleiding
Er worden geen cijfers, teksten of patronen weergegeven. Het licht communiceert uitsluitend via het onderbewustzijn.

> **Opmerking:** formeel ontbreekt een Europees E-keurmerk op de gebruikte LEDs. Juridisch maakt dit het systeem niet volledig conform de regelgeving.

---

## 3. De Hardware (In-Car Module)

Een compacte en onzichtbaar weggewerkte module, ontworpen met ruime veiligheidsmarges.

### Het brein

- ESP32 Development Board
- Wi-Fi
- Bluetooth Low Energy (BLE)

### Sensorfusie

#### Ublox NEO-6M GPS
- Meet absolute snelheid over de grond.
- Ongevoelig voor hobbels en trillingen.

#### MPU6050 Accelerometer
- Meet razendsnel G-krachten.
- Detecteert noodstops.
- Werkt als fallback in tunnels.

### Verlichting

- WS2812 LED-strip
- Instelbaar op massief rood.

### Power & Veiligheid

Een auto werkt op ongeveer **14,4V**, terwijl de ESP32 op **3,3V** werkt.

Daarom worden gebruikt:

- Zware Buck Converter voor de LED-voeding.
- PC817 Optocoupler of spanningsdeler voor veilige koppeling van het remsignaal.

---

## 4. Pijler 1: Het "Elastiek" Achterlicht (Veiligheid)

Het systeem simuleert een psychologisch "elastiek" tussen jouw voertuig en de achterligger.

### Gedragsvertaling

| Situatie | Helderheid | Boodschap |
|-----------|-------------|------------|
| Optrekken | 15% | "Ik rijd weg." |
| Constante snelheid | 40% | "Ik rijd constant." |
| Gas loslaten | 70% | "Let op, ik rol uit." |
| Remmen | 100% | "Ik rem." |

### Anti-Knipper Software

Om flikkeren te voorkomen wordt een smoothing-algoritme gebruikt:

```cpp
huidig = huidig * 0.95 + doel * 0.05;
```

Hierdoor ontstaat een vloeiende, luxueuze "ademhaling" van het achterlicht.

Daarnaast voorkomt een ingebouwde **dode zone** dat minieme snelheidsveranderingen zichtbaar worden.

---

## 5. Pijler 2: Gamification & Eco-Coach (Bewustwording)

Tijdens de rit verzamelt de ESP32 continu rijdata.

Via Bluetooth Low Energy wordt deze informatie gesynchroniseerd met de Companion App.

### De Rij-Score (0-100)

Het algoritme detecteert:

- Hard remmen → -2 punten
- Agressief optrekken → -2 punten
- Scherpe bochten → -3 punten

### De Psychologische Calculator

Mensen rijden vaak harder voor minimale tijdswinst.

Voorbeeld:

> Je reed vandaag 120 km/u in plaats van 100 km/u.  
> Dit bespaarde 3 minuten, maar kostte €1,20 extra brandstof.  
> Je betaalde effectief €24 per uur voor deze tijdswinst.

Het doel is direct gedragsverandering te stimuleren.

---

## 6. Pijler 3: Privacy-First Carpool Netwerk (Schaalbaarheid)

De verzamelde rijdata vormt de basis voor een decentraal carpoolplatform.

Privacy is vanaf de basis ingebouwd.

### De Weggooi-Truc (Privacy by Design)

Voordat data naar de cloud wordt verstuurd:

- eerste 2 km van de rit verwijderen;
- laatste 2 km van de rit verwijderen.

Daardoor kan het systeem niet bepalen waar iemand woont of werkt.

### Geanonimiseerde Segmenten (Map Matching)

De overgebleven GPS-data wordt op de wegenkaart geprojecteerd.

Voorbeeld:

> Bestuurder A en B rijden beide elke ochtend om 08:00 uur een traject van 40 km over de A1.

Hierdoor kunnen anonieme carpoolmatches worden gemaakt.

---

## 7. Businessmodel & Potentie

Het platform is geschikt als **B2B- en B2G-oplossing**.

### Autoverzekeraars

Voorbeelden:

- ANWB
- Univé

Mogelijkheden:

- premiekorting;
- vrijwillige datadeling;
- alternatief voor dure OBD2-dongles.

### Retail Partnerships

Bestuurders met een hoge eco-score kunnen automatisch beloningen ontvangen:

- gratis koffie;
- kortingen;
- loyaliteitsprogramma's.

Dit stimuleert extra bezoekers bij tankstations en wegrestaurants.

### Overheid & Rijkswaterstaat

Toepassingen:

- spitsmijden;
- CO₂-reductie;
- verkeersveiligheid;
- carpoolbevordering.

---

## 8. De Software: Blauwdruk van de Code

De ESP32 draait een speciaal ontworpen C++-programma dat:

- sensoren combineert (sensorfusie);
- de vloeiende lichtanimaties aanstuurt;
- de rijscore berekent;
- via BLE communiceert met de smartphone-app.

### Gebruikte libraries

```cpp
#include <Wire.h>
#include <FastLED.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
```

### Kernfunctionaliteiten

- GPS + accelerometer sensorfusie
- Adaptief achterlicht
- Anti-knipper smoothing
- Rijscore-algoritme
- JSON-telemetrie via BLE
- Real-time smartphone-integratie

---

# Conclusie

**Ibiza Smart Mobility** is meer dan een experimenteel LED-project.

Het is een schaalbaar smart mobility-platform dat:

- verkeersveiligheid vergroot;
- zuiniger rijgedrag stimuleert;
- privacyvriendelijk carpoolen mogelijk maakt;
- nieuwe kansen biedt voor verzekeraars, retail en overheden.

---

*Gemaakt voor makers, hackers, eco-drivers en de toekomst van slimme mobiliteit.*