# Stappenplan: "No IMU found" oplossen

Het bord staat in demo-mode: `imuDetect()` heeft niets herkend op de I2C-bus.
Alles wat het dan doet — de LED-puls, de `g`-waarde in de telemetrie — is een
synthetische golf en geen meting.

Werk dit van boven naar beneden af. Stap 1 en 2 vertellen je in welke tak je
zit; daarna hoef je maar één tak te doen.

---

## Stap 1 — Flash v0.4.0 met `DEV_MODE 1`

Zonder deze build krijg je de I2C-scan niet, en dan ben je aan het gokken.

```
remlicht_v1.ino regel 43:   #define DEV_MODE 1
Partitieschema:             Minimal SPIFFS (1.9MB APP with OTA)
```

### Of: gebruik `I2CScan/` in plaats daarvan

`I2CScan/I2CScan.ino` doet dezelfde scan als losse sketch, zonder libraries, en
print daarna live accelerometerwaarden zodat je het bord kunt kantelen en ziet
of ze meebewegen.

Het verschil met de scan in de firmware is de moeite waard als je vastloopt:
de firmware start óók FastLED, BLE en WiFi. Een LED-ring die inschakelt kan een
zwakke voeding laten inzakken, en dan lijkt de sensor stuk terwijl het de
voeding is. `I2CScan` raakt niets aan behalve de bus. Werkt het daar wél en in
de firmware niet, dan ligt het niet aan de sensor.

Zet `PIN_SDA`/`PIN_SCL` bovenin gelijk aan je firmware (nu 21 en 22).

## Stap 2 — Lees de scan uit de seriële monitor

Seriële monitor op **115200**, dan het bord resetten. Bij een mislukte detectie
print de firmware automatisch:

```
*** No IMU found on I2C. DEMO mode active: the 'g' value
*** in the telemetry is a SYNTHETIC WAVE, not a measurement,
*** and the LEDs run YELLOW instead of red to show it.
I2C scan on SDA=21 SCL=22:
  ...
```

Wat er onder `I2C scan` staat bepaalt alles. Drie mogelijke uitkomsten:

| Wat je ziet | Ga naar |
|---|---|
| `NOTHING ACKED` | **Tak A** — de bus is dood |
| Een adres met `-> unknown device` | **Tak B** — verkeerde of onbekende chip |
| Een adres met `(supported)` maar tóch demo | **Tak C** — initialisatie faalt |

Je kunt de scan altijd herhalen zonder reboot door via de monitor het commando
`SCAN` te sturen. Handig na het aandrukken van een connector.

---

## Tak A — Er ACKt niets

De ESP32 krijgt van niemand antwoord. In volgorde van hoe vaak het dít is:

**A1. Soldeer de headerpennen.**
Veruit de meest voorkomende oorzaak. Modules worden geleverd mét een strip
pennen, maar níet gesoldeerd. Erin gestoken zonder solderen maakt vaak geen
betrouwbaar contact. Kijk of er echt soldeer op de pads van VCC, GND, SDA en
SCL zit.

**A2. Controleer de voeding aan de módule.**
Meet met een multimeter tussen VCC en GND **op de module zelf**, niet op de
ESP32. Je moet 3.0–3.6 V zien op de chip.

Let op bij een GY-521-breakout: die heeft een eigen 3.3V-regelaar en hoort aan
**5V** te hangen. Voer je hem 3.3V, dan zit de regelaar in zijn dropout en is
het gedrag wisselvallig — precies het soort storing dat "soms" werkt.

**A3. Deel de massa.**
GND van de module moet aan GND van de ESP32. Zonder gemeenschappelijke massa
is er geen bus, ook al lijkt de bedrading compleet.

**A4. SDA en SCL niet verwisseld.**
De firmware verwacht **SDA op GPIO21, SCL op GPIO22** (`remlicht_v1.ino:53-54`).
Verwisseld levert altijd een dode bus op.

**A5. Pull-ups.**
De meeste breakouts hebben ze aan boord (meestal 4k7 naar VCC). Een kale chip
of een zelfgemaakt printje niet. Meet met de voeding aan: SDA en SCL horen in
rust hoog te zijn (~3.3 V). Lezen ze 0 V of zweven ze, zet dan 4k7 van SDA naar
3V3 en 4k7 van SCL naar 3V3.

**A6. De draden zelf.**
Doorverbinding meten van pen tot pen. Dupont-draadjes breken graag net binnen
de huls, waar je het niet ziet. Op een breadboard: verplaats de module een paar
rijen, contactveren slijten.

**A7. Ruil de module.**
Heb je een tweede module of een tweede ESP32, wissel er één. Dat scheidt in één
keer "kapot onderdeel" van "kapotte bedrading".

---

## Tak B — Er ACKt iets, maar met een onbekend ID

Goed nieuws: bus en voeding zijn in orde. Er zit alleen een chip die deze
firmware niet kent.

De scan print per adres het WHO_AM_I-register (0x75) en CHIPID (0x00). Wat de
firmware accepteert:

| ID | Chip | Status |
|---|---|---|
| WHO_AM_I `0x68` | MPU6050 | ondersteund |
| WHO_AM_I `0x70` | MPU6500 | ondersteund |
| WHO_AM_I `0x71` | MPU9250 | ondersteund |
| WHO_AM_I `0x72` | MPU6880 | ondersteund (sinds v0.5.0) |
| WHO_AM_I `0x73` | MPU9255 | ondersteund |
| CHIPID `0xD1` | BMI160 | ondersteund |
| WHO_AM_I `0xEA` | ICM-20948 | **niet** — andere registerindeling |
| CHIPID `0x8A` | BMI270 | **niet** — andere registerindeling |

Zie je `0xEA` of `0x8A`, dan heb je een nieuwere chip gekocht dan waar deze
firmware op gebouwd is. Die hebben een wezenlijk andere registerindeling en een
BMI270 heeft bovendien een configuratie-blob nodig bij het opstarten; dat is
een driver erbij schrijven, geen instelling.

Zie je iets anders, stuur me de scanregel — dan kijk ik of de chip
registercompatibel is en voeg ik hem toe.

---

## Tak C — Ondersteund ID, maar tóch demo

Zeldzaam. Betekent dat de identificatie lukte maar een schrijfactie erna
mislukte: bij de MPU de wake-write naar `PWR_MGMT_1`, bij de BMI160 de
soft-reset of de power-mode-commando's.

Meestal een marginale bus: te lange draden, ontbrekende pull-ups, of een te
zwakke voeding die inzakt zodra de chip aan gaat. Loop A2, A5 en A6 na.

---

## Stap 3 — Controleer dat het gelukt is

Drie dingen, in deze volgorde:

1. **De ring wordt rood.** De opstartanimatie draait geel bij demo-mode en rood
   zodra er een IMU is. Dat is je snelste controle, nog vóór je iets aankoppelt.
   Vindt de firmware de sensor later alsnog (losse connector die weer contact
   maakt), dan springt hij vanzelf uit demo-mode — `retryImuDetect()` probeert
   het elke 3 seconden.

2. **De seriële regel.** Je hoort `MPU-family IMU at 0x68 (WHO_AM_I 0x68)` of
   `BMI160 found at 0x68` te zien.

3. **De telemetrie beweegt.** Start `telemetry_monitor.py`. Die weigert nu te
   loggen op een demo-apparaat, dus als hij start ben je er. Kantel het bord en
   kijk of `ax`, `ay`, `az` meebewegen. Blijven ze exact op `0.00, 0.00, 1.00`
   staan, dan lees je nog steeds niets uit.

## Stap 4 — Kalibreren vóór je gaat rijden

Zet het bord stil, gemonteerd zoals hij gaat rijden, en stuur `CAL` via de
monitor. **Waterpas hoeft sinds v0.5.0 niet meer** — de firmware neemt de
gemeten zwaartekrachtrichting zoals hij is, in plaats van aan te nemen dat Z
omhoog wijst.

Dit is geen formaliteit. De gyro-bias gaat rechtstreeks de bevroren
kantelreferentie in: 2 °/s onopgemerkte bias levert na 8 seconden remmen zo'n
16° ≈ 0.27 g spookremkracht op. De seriële monitor print de gevonden bias,
zodat je ziet of het redelijk is.

Wat `CAL` sinds v0.5.0 print:

```
Gravity reference: 0.16 0.14 -1.03 (|a| = 1.054 g)
Gyro bias: 0.42 -0.11 0.30 deg/s
```

Wijkt `|a|` meer dan 0.08 g van 1.000 af, dan waarschuwt hij. Dat betekent óf
dat het voertuig niet stilstond, óf dat het meetbereik van de chip niet is wat
de firmware aanneemt.

Let op: `CAL` berekent **geen** accelerometer-offset meer, en zet een eerder
opgeslagen offset op nul. Uit één stilstaande houding is bias niet te scheiden
van zwaartekracht — je meet één vector en hebt er twee onbekende. v0.4.0 leek
dat wel te kunnen door aan te nemen dat het al wist waar de zwaartekracht zat
(X=0, Y=0, Z=+1) en het hele verschil op de bias te boeken. Met de module
Z-omlaag gemonteerd rekende die regel `calOffZ = -2.03` uit: een offset die het
bord in rust keurig 1 g laat lezen en bij elke andere stand `|a|` sloopt — en
daarmee de kantelverwerping, die er juist van afhangt dat `|a|` rotatie-invariant
is. Bias echt scheiden vereist een meting in zes standen.

## Stap 4b — De rijrichting laten leren

v0.5.0 gaat er niet meer van uit dat de X-as vooruit wijst. Hij leidt de
rijrichting af uit het rijden zelf en onthoudt hem.

Lees de `fwd`-waarde uit de devinfo-karakteristiek (of via
`telemetry_monitor.py`):

```json
"fwd":[0.00,1.00,0.00],"skew":-0.79
```

- `fwd` is de rijrichting in het assenstelsel van de sensor. Een vers apparaat
  staat op `[1,0,0]` — de oude X-vooruit-aanname als startgok.
- `skew` is het bewijs achter het téken. Duidelijk negatief (< −0.2) betekent
  dat hij de remrichting overtuigend gevonden heeft. Rond nul betekent: nog
  niet genoeg hard geremd.

Reken op **1 à 2 minuten rijden met een paar stevige remacties** voordat `fwd`
gaat staan. In offline replay convergeerde hij vanuit elke startoriëntatie
(inclusief precies achterstevoren) binnen 120 s gesimuleerd rijden.

Waarom het teken los van de as geleerd moet worden: uit de meetkunde van een
accelerometer volgt alleen de *lijn* waarlangs je rijdt, niet welke kant op —
`+fwd` en `−fwd` passen even goed op de data. Het teken komt uit een asymmetrie
van de fiets: je remt veel harder (0,3–0,6 g) dan je optrekt (0,1–0,2 g), dus de
zware staart van de verdeling ligt aan de remkant. Dat is wat `skew` meet.

Bochten zouden de as 90° kunnen verdraaien, want zijdelingse versnelling staat
er loodrecht op. Die worden verworpen met de gyroscoop: een bocht heeft
gierhoeksnelheid om de zwaartekrachtas, rechtuit remmen vrijwel niet. **Zonder
werkende gyro leert hij daarom niets** — `fwd` blijft dan op de opgeslagen
waarde staan.

Na een verbouwing: stuur `CAL`. Ligt de opgeslagen as niet meer horizontaal in
de nieuwe stand, dan gooit hij hem weg en leert opnieuw, en dat zegt hij ook:
`Travel axis no longer horizontal: relearning from scratch.`

## Stap 5 — Rit opnieuw opnemen

Zelfde profiel als je vorige poging: stilstaan, optrekken, stabiel rijden, in
fasen afremmen. Let in de CSV op `trust` en `frozen` — die laten zien of het
complementaire filter tijdens het remmen daadwerkelijk bevriest.

Nieuw sinds v0.5.0: kijk naar `lx`. Dat is de vertraging langs de gelééerde
rijrichting, dus dát is de grootheid die het remlicht aanstuurt — niet meer
`ax`. Tijdens een rem hoort `lx` duidelijk negatief te worden. Blijft `lx` bij
een echte rem rond nul terwijl je in de ruwe assen wél een sprong ziet, dan is
de rijrichting nog niet geleerd: controleer `fwd` en `skew` (stap 4b).

### Een sanity check die je zonder gereedschap kunt doen

Reken je remkracht na uit de natuurkunde en vergelijk. Remmen van 50 km/h naar
stilstand in 4,8 s is:

```
50 km/h = 13,89 m/s  ->  13,89 / 4,8 = 2,89 m/s^2 = 0,295 g
```

Wijkt de gemeten sprong daar meer dan ~15% van af, dan klopt de schaalfactor
niet en moet je het meetbereik van de chip nakijken (`ACCEL_CONFIG`), niet je
filterinstellingen.

---

## Terzijde: `WireScan/` doet niet wat de naam belooft

Die sketch scant de bus niet. Het is een BMI160-demo op de `BMI160Gen`-library
die alleen 0x68 probeert en bij mislukking in een oneindige lus blijft hangen,
zonder te vertellen wat er wél op de bus zit. Bovendien roept hij `Wire.begin()`
zonder pinnen aan, dus hij bewijst niets over jouw bedrading.

`I2CScan/` vervangt hem volledig — ook voor de BMI160. Je kunt `WireScan/`
weggooien; ik heb hem laten staan omdat het jouw bestand is.

**Waarom één scanner en niet één per chip:** een scanner is chip-onafhankelijk.
Hij vraagt niet "zit daar een MPU6050?" maar "wie antwoordt er, en wat zeggen
je ID-registers?" — en dat antwoord heb je juist nodig als er iets onverwachts
op de bus zit. Een sketch per chip kan per definitie niet vertellen dat je een
ándere chip te pakken hebt, wat precies de vraag is die je hier wilt
beantwoorden.
