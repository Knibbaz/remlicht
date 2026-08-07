# Rekenkundige/natuurkundige onderbouwing — remlicht_v1.ino

Dit document legt de berekeningen in `remlicht_v1.ino` uit met code-fragmenten
en uitgewerkte getallenvoorbeelden, zodat het onafhankelijk (wiskundig/
natuurkundig) te valideren is naast de fysieke testresultaten.

## 1. Van ruwe I2C-telling naar g

Beide IMU's leveren een signed 16-bit telling per as, die het volledige
meetbereik (`±R` g) afbeeldt op het volledige int16-bereik `[-32768, 32767]`:

```
LSB_PER_G = 32768 / R
```

```cpp
#define MPU_LSB_PER_G 16384.0f  // MPU6050 default range: +/-2g  -> 32768/2
#define ACC_LSB_PER_G 8192.0f   // BMI160 @ ACC_RANGE=0x05: +/-4g -> 32768/4

ax = (int16_t)(b[0] << 8 | b[1]) / MPU_LSB_PER_G - calOffX;
```

**Voorbeeld:** een MPU6050-telling van `16384` op de X-as →
`16384 / 16384.0 = 1.000 g` (precies 1 g, zoals verwacht bij stilstand met
X wijzend naar de zwaartekracht).

Een BMI160-telling van `8192` → `8192 / 8192.0 = 1.000 g` eveneens, ondanks
het andere schaalgetal — dat is precies waarom de twee chips elk hun eigen
`LSB_PER_G` nodig hebben.

Voor de gyroscoop geldt dezelfde redenering met °/s in plaats van g. Beide
chips worden expliciet op `±1000 °/s` gezet, dus ze delen één schaalgetal:

```cpp
#define GYRO_LSB_PER_DPS 32.8f   // 32768/1000 = 32.768, in de datasheets afgerond
```

`±1000` in plaats van de `±250` power-on-default van de MPU6050: een renner die
op een helmmontage zijn hoofd omdraait haalt 250 °/s moeiteloos, en een
verzadigde gyro bederft de geïntegreerde kantelreferentie (§4) precies op het
moment dat die het hardst nodig is.

## 2. Kalibratie (bias-only)

Aanname: voertuig stilstaand op vlakke ondergrond, sensor gemonteerd volgens
conventie (X naar voren, Z omhoog) → de ware gemiddelde meting zou exact
`(0, 0, 1)` g moeten zijn.

```cpp
calOffX = sx / n;          // sx = som van 200 samples op de X-as
calOffY = sy / n;
calOffZ = sz / n - 1.0f;   // Z moet exact 1 g zijn
```

Dit is simpelweg:

```
calOff = mean(ruwe_samples) - (0, 0, 1)
```

**Voorbeeld:** als de sensor 3° scheef gemonteerd zit (niet perfect vlak),
meet hij in rust bijvoorbeeld gemiddeld `ax ≈ sin(3°) ≈ 0.052 g` in plaats van
`0`. Na kalibratie wordt `calOffX = 0.052`, en elke volgende meting trekt dat
er automatisch weer vanaf:

```cpp
ax = ruwe_telling / LSB_PER_G - calOffX;   // corrigeert de vaste 0.052 g bias
```

**Beperking:** dit corrigeert alléén een constante bias/scheve montage, geen
schaalfout of as-onorthogonaliteit. Daarvoor is een volledige 6-oriëntatie-
kalibratie nodig, die deze firmware niet implementeert.

## 3. Discrete EMA als laagdoorlaatfilter

Alle drie de filters in het bestand (gravity-tracking, `brakeG`-filter,
demo-golf) gebruiken exact dezelfde recurrente betrekking:

```cpp
y += (x - y) * alpha;         // alpha = min(1, dt / tau)
```

Dit is de voorwaartse Euler-discretisatie van de continue eerste-orde
laagdoorlaat-DV:

```
dy/dt = (x - y) / tau
```

met tijdconstante `tau` (seconden) en afsnijfrequentie `f_c = 1 / (2π·tau)`.
De discretisatie is alleen een goede benadering als `dt << tau`.

**Voorbeeld — gravity-tracking (`tau = 2 s`):**

```cpp
float aG = min(1.0f, dt / 2.0f);
gravX += (ax - gravX) * aG;
```

Bij `dt = 0.01 s` (100 Hz loop): `alpha = 0.01/2.0 = 0.005`, dus
`dt/tau = 0.005` — ruim binnen het geldige regime (vuistregel: `dt/tau < 0.1`).

Na een stapverandering in oriëntatie (bijv. een plotselinge tilt) bereikt de
schatting:

| tijd na tilt | % van de weg naar nieuwe waarde |
|---|---|
| 1×tau = 2 s   | `1 - e⁻¹ ≈ 63%` |
| 2×tau = 4 s   | `1 - e⁻² ≈ 86%` |
| 3×tau = 6 s   | `1 - e⁻³ ≈ 95%` |

Dat is de vertraging die vanaf v0.4 primair door het complementaire filter (§4)
wordt opgevangen; de magnitude-gate (§6) blijft als vangnet erachter staan.

Let op: sinds v0.4 is de gravity-tracking geen kale EMA meer. De `alpha`
hierboven wordt geschaald met een vertrouwensfactor, en er zit een
gyro-integratiestap vóór — zie §4.

**Voorbeeld — `brakeG`-filter (`cfg.filterMs`, bijv. 180 ms):**

```cpp
brakeG += (raw - brakeG) * min(1.0f, dt * 1000.0f / cfg.filterMs);
```

`dt*1000/filterMs` is `dt(s)/tau(s)` omdat `filterMs` in milliseconden staat:
bij `dt=0.01s`, `filterMs=180` → `alpha = 10/180 ≈ 0.056`, `tau = 0.18 s`.

## 4. Complementair filter op de kantelreferentie

De EMA van §3 is op zichzelf een slechte kantelreferentie: de versnellingsmeter
kan zwaartekracht niet onderscheiden van welke andere specifieke kracht dan
ook, dus een remactie die langer duurt dan `tau` wordt gewoon *in* de
referentie opgenomen — en daarmee uit `lx` weggefilterd. Precies het signaal
dat je wilt meten verdwijnt.

De gyroscoop heeft de omgekeerde eigenschappen. Beide worden gecombineerd.

### 4.1 Gyro-propagatie

De zwaartekrachtreactie `ĝ` ligt vast in het inertiaalstelsel. Gezien vanuit
een lichaam dat met hoeksnelheid `ω` roteert, lijkt hij de andere kant op te
draaien:

```
dg/dt|_body = -(ω × g)
```

componentsgewijs, met `ω × g = (ω_y·g_z − ω_z·g_y, ω_z·g_x − ω_x·g_z, ω_x·g_y − ω_y·g_x)`:

```cpp
px = gravX - (ry * gravZ - rz * gravY) * dt;
py = gravY - (rz * gravX - rx * gravZ) * dt;
pz = gravZ - (rx * gravY - ry * gravX) * dt;
```

Dit is exact over korte tijdspannes en volledig ongevoelig voor lineaire
versnelling. Nadeel: de zero-rate bias `b` integreert tot een onbegrensde
hoekfout `b·t`.

**Hernormalisatie.** Een echte rotatie behoudt de lengte; voorwaartse Euler
niet — die blaast hem per stap op met `√(1 + |ω·dt|²)`. Bij 100 Hz en 300 °/s
is dat enkele procenten per seconde. Daarom wordt de vector teruggeschaald naar
zijn lengte *vóór* de rotatie (`n0/n1`), en niet naar 1.0 g: zo blijft een
schaalfout van de accelerometer buiten de lus.

### 4.2 De accel-gate (dynamische alpha)

De accelerometer mag de referentie alleen corrigeren als hij te vertrouwen is —
dus als er géén noemenswaardige lineaire versnelling in het monster zit. Twee
onafhankelijke schatters van `|a_lin|`, de grootste wint:

```
linVec = |a − grav|          eerste-orde gevoelig, maar leest eigen drift mee
linMag = √(2·(|a| − 1))      rotatie-invariant, maar pas tweede-orde gevoelig
lin    = max(linVec, linMag)
```

`linMag` volgt uit `|a| ≈ √(1 + |a_lin|²)` van §6. `linVec` is gevoelig genoeg
voor matig remmen (waar `linMag` nog in de ruis zit), `linMag` is immuun voor
een gedreven referentie en vuurt dus alsnog bij hard remmen. Daaruit het
gewicht:

```
trust = clamp(1 − (lin − GATE_LO) / (GATE_HI − GATE_LO), 0, 1)
alpha = min(1, dt/2) · trust
```

Met `GATE_LO = 0.05 g` (boven de ~0.02 g ruisvloer, onder `thresholdLight`
0.04–0.15 g) en `GATE_HI = 0.12 g`. Bij `trust = 1` is dit exact het gedrag van
v0.3; bij `trust = 0` staat de kantelreferentie stil op de gyro.

Zonder gyro wordt `trust` hard op 1 gezet — er is dan geen tweede bron, en
gaten in de enige referentie zouden hem voorgoed bevriezen.

### 4.3 De leak: bevriezing is begrensd

`linVec` leest drift als versnelling, wat zichzelf versterkt: hoe verder de
referentie afdwaalt, hoe harder de gate dicht blijft. Dat wordt begrensd in de
tijd. Na `cfg.freezeMs` bevroren te zijn geweest gaat de gate over een tweede
venster van dezelfde lengte weer open:

```
leak  = clamp((frozen_ms − freezeMs) / freezeMs, 0, 1)
trust = max(trust, leak)
```

Een restbias `b` levert na `t` seconden een hoekfout `b·t`, oftewel
`sin(b·t)` g aan spookremkracht. Bij de standaard 8 s en een bias onder
0.5 °/s: ~4° ≈ 0.07 g. Gemeten gedrag bij een aangehouden rem van 0.30 g
(host-simulatie, 100 Hz):

| t | brakeG (v0.3, accel-only) | brakeG (v0.4, comp) | trust |
|---|---|---|---|
| 1 s  | 0.198 | 0.293 | 0.00 |
| 3 s  | 0.073 | 0.294 | 0.00 |
| 6 s  | 0.016 | 0.294 | 0.00 |
| 8 s  | —     | 0.294 | 0.00 |
| 12 s | —     | 0.190 | 0.50 |
| 16 s | —     | 0.044 | 1.00 |

### 4.4 Gyro-biaskalibratie

`runCalibration()` middelt 200 gyro-monsters in stilstand; de ware hoeksnelheid
is daar exact 0, dus het gemiddelde *is* de offset. Daarnaast loopt er een
opportunistische correctie tijdens bedrijf: als `||a| − 1| < 0.03 g` én alle
assen onder 3 °/s liggen, staat het ding stil, en wordt `gyrOff` met een zeer
trage EMA (`tau ≈ 20 s`) naar de gemeten waarde geschoven. Bewust alleen in
RAM — niet naar NVS, om flash-slijtage bij elk stoplicht te vermijden.

## 5. Lineaire (zwaartekrachtvrije) versnelling

```cpp
float lx = ax - gravX;
```

Dit is `ax` hoogdoorlaat-gefilterd door zijn eigen laagdoorlaat-schatting
(de zwaartekracht) ervan af te trekken: `lx = ax - LP(ax)`. Zolang X met de
rijrichting samenvalt en `gravX` geconvergeerd is naar de huidige stand/helling,
isoleert dit de werkelijke kinematische versnelling.

## 6. Tilt-rejectie via de "magnitude gate"

**Fysisch model:** de accelerometer meet de specifieke-krachtvector

```
a = ĝ + a_lin
```

waarin `ĝ` de (eenheids-, 1g) zwaartekrachtreactie is in de huidige oriëntatie
van de sensor, en `a_lin` de werkelijke kinematische versnelling in het
inertiaalstelsel. Dan:

```
|a|² = |ĝ|² + 2(ĝ·a_lin) + |a_lin|² = 1 + 2(ĝ·a_lin) + |a_lin|²
```

Op vlakke grond, met remmen zuiver langs de (horizontale) rijrichting, staan
`ĝ` (verticaal) en `a_lin` (horizontaal) ~loodrecht op elkaar, dus het
kruisterm `2(ĝ·a_lin) ≈ 0`, en met `lx ≈ |a_lin|` (voor `lx ≥ 0`):

```
|a| ≈ √(1 + lx²)   ⟹   bump := |a| - 1 ≈ lx² / 2
```

(Taylorreeks `√(1+x) - 1 ≈ x/2` voor kleine `x`, hier `x = lx²`, fout `O(lx⁴)`.)

Pure **rotatie** (kantelen/hoofdbeweging) heeft `a_lin = 0`: dit herverdeelt
alleen de componenten van `ĝ` over `ax/ay/az` (dus `lx` kan flink uitslaan),
maar `|a|` blijft exact 1 (grootte is rotatie-invariant) — dus de bump die de
`lx`-formule voorspelt komt NIET terug in de daadwerkelijk gemeten `|a|`.

```cpp
float mag = sqrtf(ax * ax + ay * ay + az * az);
float actualBump   = max(0.0f, mag - 1.0f);
float expectedBump = max(1e-4f, 0.5f * lx * lx);
float confidence   = constrain(actualBump / expectedBump, 0.0f, 1.0f);
raw *= confidence;
```

**Getallenvoorbeeld 1 — echt hard remmen (`lx = -0.5g`):**

```
expectedBump = 0.5 * 0.5² = 0.125
werkelijke |a| = √(1 + 0.5²) = √1.25 ≈ 1.118  ⟹  actualBump ≈ 0.118
confidence = 0.118 / 0.125 ≈ 0.94   → bijna volledig rem-signaal doorgelaten
```

**Getallenvoorbeeld 2 — kantelen met dezelfde `lx = -0.5g`, maar géén echte kracht:**

```
expectedBump = 0.125   (zelfde als hierboven, want alleen van lx afhankelijk)
werkelijke |a| ≈ 1.000  (pure rotatie, magnitude blijft 1g) ⟹ actualBump ≈ 0
confidence = 0 / 0.125 = 0   → rem-signaal volledig onderdrukt
```

**Getallenvoorbeeld 3 — licht remmen (`lx = -0.04g`, typische fietsdrempel):**

```
expectedBump = 0.5 * 0.04² = 0.0008
werkelijke |a| = √(1 + 0.04²) ≈ 1.0008  ⟹  actualBump ≈ 0.0008
confidence ≈ 1.0 (mits sensorruis << 0.0008; bij ruis in dezelfde
  orde van grootte wordt de gate hier onbetrouwbaar — zie beperking hieronder)
```

**Belangrijk om te valideren:** bij kleine `lx` (licht remmen) is de verwachte
bump zo klein dat sensorruis er al snel overheen valt — de gate is dan niet
sterk discriminerend, maar grijpt ook niet storend in (confidence clipt vaak
toch naar 1 door ruis). Bij grote, snelle `lx`-uitslagen (zoals bij kantelen)
grijpt hij wél hard in. Dat is precies het gewenste gedrag: bescherm tegen
grote valse uitslagen, laat lichte remdetectie ongemoeid.

**Aanname om te valideren:** de orthogonaliteit van `ĝ` en `a_lin` geldt exact
alleen op vlakke grond met de remas horizontaal. Op een helling, of bij
zijwaartse/verticale versnellingen, is de kruisterm niet nul en krijgt de
`confidence`-schatting een (doorgaans kleine, teken-afhankelijke)
systematische bias.

## 7. Piek-hold met per-afname reset

```cpp
if (actualF >= holdF && actualF > 0) {
  holdF = actualF;
  holdTimer = millis();
}
else if (millis() - holdTimer > cfg.holdMs) {
  holdF = actualF;
  holdTimer = millis();
}
```

Geen filter — exacte `millis()`-vergelijkingen. `holdF` volgt `actualF`
onmiddellijk zolang die stijgt/gelijk blijft, en onthoudt het tijdstip van
die piek. Zodra `actualF` onder de vastgehouden piek zakt, blijft `holdF`
op de piekwaarde staan tot er `cfg.holdMs` (bijv. 1000 ms) verstreken is —
dan springt `holdF` naar de op dát moment geldende `actualF`, en begint de
timer opnieuw. Een geleidelijke afname geeft dus een "trap" van
`holdMs`-lange stappen, in plaats van één keer vasthouden gevolgd door
live meebewegen.

**Voorbeeld:** rem met kracht 0.8 gedurende 0.5 s, laat dan geleidelijk los
naar 0.3 over 3 seconden, met `holdMs = 1000`:

| t (s) | actualF | holdF | reden |
|---|---|---|---|
| 0.0–0.5 | 0.8 | 0.8 | stijgend/gelijk → volgt direct |
| 0.5–1.5 | dalend naar ~0.63 | 0.8 (vastgehouden) | binnen holdMs sinds piek |
| 1.5 | ~0.63 | 0.63 | holdMs verstreken → snap naar actuele waarde, timer reset |
| 1.5–2.5 | dalend naar ~0.47 | 0.63 (vastgehouden) | nieuwe hold-periode |
| 2.5 | ~0.47 | 0.47 | opnieuw snap + reset |
| ... | ... | ... | trapsgewijze afname totdat actualF stabiliseert op 0.3 |

## 8. Lineaire mappings (drempel → helderheid / LED-aantal)

```cpp
// brakeG (g) -> actualF (0..1), piecewise-linear, geclipt
actualF = clamp((brakeG - thresholdLight) / (thresholdHard - thresholdLight), 0, 1);

// Auto/Car-profiel: actualF (0..1) -> helderheid (90..255, 8-bit PWM)
uint8_t level = 90 + (uint8_t)(165 * holdF);

// Fiets-profiel: actualF (0..1) -> aantal aan LEDs (0..NUM_LEDS), afgerond
int lit = (int)roundf(holdF * NUM_LEDS);
```

**Voorbeeld (fietsprofiel, `thresholdLight=0.04`, `thresholdHard=0.15`,
`NUM_LEDS=12`):** bij `brakeG = 0.10 g`:

```
actualF = (0.10 - 0.04) / (0.15 - 0.04) = 0.06 / 0.11 ≈ 0.545
lit = round(0.545 * 12) = round(6.55) = 7 LEDs aan
```
