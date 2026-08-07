/*
  I2CScan - standalone IMU-diagnose voor het remlicht
  Knibbaz, augustus 2026

  Chip-onafhankelijk. Hij vraagt niet "zit daar een MPU6050?" maar "wie
  antwoordt er, en wat zeggen je ID-registers?" -- dus hij werkt net zo goed
  voor de MPU6050, de MPU6500/9250-klonen en de BMI160, en vertelt je bij een
  onbekende chip nog steeds precies wat hij aantrof.

  GEEN externe libraries nodig. Alleen Wire.h.

  Waarom dit naast de scan in de firmware zelf bestaat:
  de firmware start ook FastLED, BLE en WiFi. Een LED-ring die inschakelt kan
  een zwakke voeding laten inzakken, en dan lijkt de sensor stuk terwijl het de
  voeding is. Deze sketch raakt niets anders aan dan de I2C-bus, dus als het
  hier werkt en in de firmware niet, weet je dat het niet aan de sensor ligt.

  Gebruik:
    1. Zet PIN_SDA/PIN_SCL hieronder gelijk aan je firmware (nu 21 en 22)
    2. Uploaden, seriele monitor op 115200
    3. Lees de scan. Vindt hij een bekende chip, dan gaat hij daarna live
       waarden printen: kantel het bord en kijk of ze meebewegen.

  De uitkomsten en wat je ermee moet staan in DEBUG_IMU.md.
*/

#include <Wire.h>

// Moet overeenkomen met I2C_SDA / I2C_SCL in remlicht_v1.ino
#define PIN_SDA 21
#define PIN_SCL 22

// Registers. WHO_AM_I (0x75) is het MPU-familieregister, CHIPID (0x00) dat van
// de BMI160. Ze worden op elk gevonden adres allebei gelezen: welke van de twee
// een zinnig antwoord geeft, verraadt welke chip er zit.
#define REG_WHO_AM_I   0x75
#define REG_CHIPID     0x00
#define REG_PWR_MGMT_1 0x6B
#define REG_ACCEL_XOUT 0x3B
#define REG_BMI_CMD    0x7E
#define REG_BMI_ACC    0x12

enum Found { NONE, MPU_FAMILY, BMI160 };
Found found = NONE;
uint8_t foundAddr = 0;

bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, (int)len) != (int)len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
  return true;
}

// Dezelfde lijst die remlicht_v1.ino accepteert. De MPU6500/6880/9250/9255 zijn
// voor alles wat wij aanraken registercompatibel met de MPU6050.
bool mpuWhoAmIKnown(uint8_t who) {
  return who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x73;
}

const char *mpuName(uint8_t who) {
  switch (who) {
    case 0x68: return "MPU6050";
    case 0x70: return "MPU6500";
    case 0x71: return "MPU9250";
    case 0x72: return "MPU6880";
    case 0x73: return "MPU9255";
    default:   return "MPU-familie";
  }
}

void scan() {
  Serial.printf("\nI2C-scan op SDA=%d SCL=%d\n", PIN_SDA, PIN_SCL);
  Serial.println("-----------------------------------------------------------");
  int acks = 0;

  for (uint8_t adr = 0x08; adr < 0x78; adr++) {
    Wire.beginTransmission(adr);
    if (Wire.endTransmission() != 0) continue;
    acks++;

    uint8_t who = 0, chip = 0;
    bool haveWho  = i2cRead(adr, REG_WHO_AM_I, &who, 1);
    bool haveChip = i2cRead(adr, REG_CHIPID, &chip, 1);

    Serial.printf("0x%02X  WHO_AM_I=0x%02X  CHIPID=0x%02X  -> ",
                  adr, haveWho ? who : 0xFF, haveChip ? chip : 0xFF);

    if (haveWho && mpuWhoAmIKnown(who)) {
      Serial.printf("%s, ONDERSTEUND\n", mpuName(who));
      if (found == NONE) { found = MPU_FAMILY; foundAddr = adr; }
    } else if (haveChip && chip == 0xD1) {
      Serial.println("BMI160, ONDERSTEUND");
      if (found == NONE) { found = BMI160; foundAddr = adr; }
    } else if (haveWho && who == 0xEA) {
      Serial.println("ICM-20948 -- andere registerindeling, NIET ondersteund");
    } else if (haveChip && chip == 0x8A) {
      Serial.println("BMI270 -- andere registerindeling, NIET ondersteund");
    } else {
      Serial.println("onbekend apparaat");
    }
  }

  Serial.println("-----------------------------------------------------------");

  if (acks == 0) {
    Serial.println("NIEMAND ANTWOORDT. De bus is dood, niet per se de sensor.");
    Serial.println("Loop tak A van DEBUG_IMU.md af, in deze volgorde:");
    Serial.println("  1. zijn de headerpennen echt gesoldeerd?");
    Serial.println("  2. meet VCC-GND OP DE MODULE zelf (3.0-3.6V aan de chip)");
    Serial.println("     let op: een GY-521 hoort aan 5V, niet aan 3V3");
    Serial.println("  3. deelt de module massa met de ESP32?");
    Serial.println("  4. staan SDA en SCL niet omgewisseld?");
    Serial.println("  5. zijn SDA en SCL in rust hoog? zo niet: 4k7 naar 3V3");
  } else if (found == NONE) {
    Serial.println("Er antwoordt wel iets, maar geen chip die deze firmware kent.");
    Serial.println("Stuur de regel hierboven door, dan kijken we of hij past.");
  } else {
    Serial.printf("Bruikbare sensor op 0x%02X. Live uitlezing volgt.\n", foundAddr);
    Serial.println("Kantel het bord: de waarden horen mee te bewegen.");
    Serial.println("Blijven ze exact 0.00 / 0.00 / 1.00, dan lees je niets uit.\n");
  }
}

void initSensor() {
  if (found == MPU_FAMILY) {
    // SLEEP-bit wissen, interne oscillator. Zonder dit blijft alles 0.
    i2cWrite(foundAddr, REG_PWR_MGMT_1, 0x00);
    delay(50);
  } else if (found == BMI160) {
    i2cWrite(foundAddr, REG_BMI_CMD, 0xB6); delay(60); // soft reset
    i2cWrite(foundAddr, REG_BMI_CMD, 0x11); delay(50); // accel normal mode
  }
}

// Beide chips staan hier op hun standaardbereik van +/-2g na reset,
// dus 32768/2 = 16384 counts per g.
bool readAccel(float &ax, float &ay, float &az) {
  uint8_t b[6];
  if (found == MPU_FAMILY) {
    if (!i2cRead(foundAddr, REG_ACCEL_XOUT, b, 6)) return false;
    ax = (int16_t)(b[0] << 8 | b[1]) / 16384.0f;   // MPU: big-endian
    ay = (int16_t)(b[2] << 8 | b[3]) / 16384.0f;
    az = (int16_t)(b[4] << 8 | b[5]) / 16384.0f;
    return true;
  }
  if (found == BMI160) {
    if (!i2cRead(foundAddr, REG_BMI_ACC, b, 6)) return false;
    ax = (int16_t)(b[1] << 8 | b[0]) / 16384.0f;   // BMI: little-endian
    ay = (int16_t)(b[3] << 8 | b[2]) / 16384.0f;
    az = (int16_t)(b[5] << 8 | b[4]) / 16384.0f;
    return true;
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  delay(500);                    // even wachten tot de USB-monitor meeluistert
  Serial.println("\n\n=== I2CScan - IMU-diagnose remlicht ===");

  Wire.begin(PIN_SDA, PIN_SCL);
  scan();
  initSensor();
}

void loop() {
  if (found == NONE) {
    // Niets gevonden: elke 5 seconden opnieuw proberen, zodat je een connector
    // kunt aandrukken en meteen ziet of dat het was.
    delay(5000);
    Serial.println("\nOpnieuw scannen ...");
    scan();
    initSensor();
    return;
  }

  float ax, ay, az;
  if (readAccel(ax, ay, az)) {
    float mag = sqrtf(ax * ax + ay * ay + az * az);
    Serial.printf("ax=%+.2f  ay=%+.2f  az=%+.2f   |a|=%.2f g\n", ax, ay, az, mag);
  } else {
    Serial.println("Leesfout: de chip antwoordde wel op de scan maar levert nu niets.");
    Serial.println("Meestal een marginale bus: voeding, te lange draden of pull-ups.");
  }
  delay(200);
}
