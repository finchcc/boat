// Survival node: GNSS + water + LoRa

#include <Wire.h>
#include <SPI.h>
#include <LoRa.h>
#include <DFRobot_GNSS.h>

DFRobot_GNSS_I2C gnss(&Wire, 0x20);

// Sensor / LED
const int WATER_POWER = 7;
const int WATER_SIGNAL = A0;
const int LED_PIN = 8;

// Frekvens for mottaker på basestasjon
const long LORA_FREQ = 869525000;

// LoRa pins
const int LORA_SS = 10;
const int LORA_RST = 9;
const int LORA_DIO0 = 2;

// Timing
unsigned long lastWaterRead = 0;
unsigned long lastBlink = 0;
unsigned long lastSend = 0;

// Tilstand
int waterValue = 1023;
bool ledState = false;

// Intervaller
const unsigned long waterInterval = 3000;
const unsigned long ledOnTime = 80;
unsigned long ledOffTime = 3000;
const unsigned long sendInterval = 1000;

#define START_BYTE 0xAA
#define GROUP_ID 0x2A

#define NODE_SENSOR 0x03

#define TYPE_GPS_WATER 0x01
#define TYPE_WATER 0x02
#define TYPE_ACK 0x03

int readWater()
{
    digitalWrite(WATER_POWER, HIGH);
    delay(50);
    int value = analogRead(WATER_SIGNAL);
    digitalWrite(WATER_POWER, LOW);
    return value;
}

void writeI32(int32_t v)
{
    LoRa.write((uint8_t)(v & 0xFF));
    LoRa.write((uint8_t)((v >> 8) & 0xFF));
    LoRa.write((uint8_t)((v >> 16) & 0xFF));
    LoRa.write((uint8_t)((v >> 24) & 0xFF));
}

void writeI16(int16_t v)
{
    LoRa.write((uint8_t)(v & 0xFF));
    LoRa.write((uint8_t)((v >> 8) & 0xFF));
}

void sendLoRaPacket(uint8_t mode, uint8_t sats, double latDeg, double lonDeg, int alt, int water)
{
    // Desimalgrader:
    // 62.4681234 -> 624681234
    int32_t lat_i = (int32_t)(latDeg * 10000000.0);
    int32_t lon_i = (int32_t)(lonDeg * 10000000.0);

    int16_t alt_i = (int16_t)alt;
    int16_t water_i = (int16_t)water;

    LoRa.beginPacket();

    LoRa.write(START_BYTE);
    LoRa.write(GROUP_ID);
    LoRa.write(NODE_SENSOR);
    LoRa.write(TYPE_GPS_WATER);

    LoRa.write(mode);
    LoRa.write(sats);

    writeI32(lat_i);
    writeI32(lon_i);
    writeI16(alt_i);
    writeI16(water_i);

    LoRa.endPacket();

    Serial.print("LoRa sendt | mode=");
    Serial.print(mode);
    Serial.print(" sats=");
    Serial.print(sats);
    Serial.print(" latDeg=");
    Serial.print(latDeg, 7);
    Serial.print(" lonDeg=");
    Serial.print(lonDeg, 7);
    Serial.print(" alt=");
    Serial.print(alt);
    Serial.print(" water=");
    Serial.println(water);
}

void setup()
{
    Serial.begin(9600);
    Wire.begin();

    pinMode(LED_PIN, OUTPUT);
    pinMode(WATER_POWER, OUTPUT);
    digitalWrite(WATER_POWER, LOW);

    while (!gnss.begin())
    {
        Serial.println("Fant ikke GNSS...");
        delay(1000);
    }

    Serial.println("GNSS klar!");

    LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

    if (!LoRa.begin(LORA_FREQ))
    {
        Serial.println("LoRa start feilet!");
        while (1)
        {
        }
    }

    LoRa.setSyncWord(0xA7);
    LoRa.setSpreadingFactor(7);
    LoRa.setSignalBandwidth(125E3);
    LoRa.setCodingRate4(5);
    LoRa.enableCrc();
    LoRa.setTxPower(14);

    Serial.println("LoRa klar!");
}

void loop()
{
    unsigned long now = millis();

    // Les vann maks hver 3. sekund
    if (now - lastWaterRead >= waterInterval)
    {
        lastWaterRead = now;
        waterValue = readWater();

        if (waterValue < 350)
        {
            ledOffTime = 300;
        }
        else
        {
            ledOffTime = 3000;
        }

        Serial.print("Water: ");
        Serial.println(waterValue);
    }

    // Blink LED med korte pulser
    if (ledState && now - lastBlink >= ledOnTime)
    {
        ledState = false;
        digitalWrite(LED_PIN, LOW);
        lastBlink = now;
    }
    else if (!ledState && now - lastBlink >= ledOffTime)
    {
        ledState = true;
        digitalWrite(LED_PIN, HIGH);
        lastBlink = now;
    }

    int mode = gnss.getGnssMode();

    double latDeg = 0.0;
    double lonDeg = 0.0;
    int sats = 0;
    int alt = 0;

    if (mode != 0)
    {
        sLonLat_t lat = gnss.getLat();
        sLonLat_t lon = gnss.getLon();

        // VIKTIG:
        // latitude / lonitude kan være ddmm.mmmm-format, f.eks. 6228.xxxx.
        // latitudeDegree / lonitudeDegree er desimalgrader, f.eks. 62.47xxxx.
        latDeg = lat.latitudeDegree;
        lonDeg = lon.lonitudeDegree;

        sats = gnss.getNumSatUsed();
        alt = gnss.getAlt();

        Serial.print("Mode: ");
        Serial.print(mode);

        Serial.print("  Sats: ");
        Serial.print(sats);

        Serial.print("  LatDeg: ");
        Serial.print(latDeg, 7);

        Serial.print("  LonDeg: ");
        Serial.print(lonDeg, 7);

        Serial.print("  Alt: ");
        Serial.print(alt);

        Serial.print("  Water: ");
        Serial.println(waterValue);
    }
    else
    {
        Serial.print("Ingen GPS-fix enda... Water: ");
        Serial.println(waterValue);
    }

    if (now - lastSend >= sendInterval)
    {
        lastSend = now;

        sendLoRaPacket(
            (uint8_t)mode,
            (uint8_t)sats,
            latDeg,
            lonDeg,
            alt,
            waterValue);
    }
}