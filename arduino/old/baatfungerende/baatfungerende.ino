//// KODE SOM LIGGER PÅ BÅTEN 23.04.26
#include <SPI.h>
#include <LoRa.h>

// =========================
// LoRa pins
// =========================
const int LORA_SS   = 10;
const int LORA_RST  = 9;
const int LORA_DIO0 = 2;

// =========================
// Water sensor
// =========================
const int WATER_POWER_PIN  = 31;   // strøm til sensor
const int WATER_SIGNAL_PIN = A15;  // analogt signal

// =========================
// Radio / nettverk
// =========================
const long LORA_FREQ = 868E6;   // bruk 433E6 hvis systemet ditt er 433 MHz

#define START_BYTE   0xAA
#define GROUP_ID     0x2A

#define NODE_BASE      0x01
#define NODE_BOAT      0x02
#define NODE_SURVIVAL  0x03

#define TYPE_GPS_WATER   0x01
#define TYPE_WATER       0x02
#define TYPE_ACK         0x03
#define TYPE_CONTROL     0x10
#define TYPE_BOAT_STATUS 0x11

// =========================
// Lagring av siste kontroll
// =========================
uint8_t lastSeq = 0;
int8_t lastThrottle = 0;
int8_t lastRudder = 0;
uint8_t lastFlags = 0;
unsigned long lastControlReceived = 0;

// =========================
// Sensor / sending
// =========================
int waterValue = 1023;
unsigned long lastWaterRead = 0;
const unsigned long waterReadInterval = 1000;   // les vann hvert 1 sekund

unsigned long lastStatusSend = 0;
const unsigned long statusSendInterval = 500;   // send status til base hvert 500 ms

// =========================
// Hjelpefunksjoner
// =========================
bool readUInt8(uint8_t *buf, int len, int &idx, uint8_t &out) {
  if (idx + 1 > len) return false;
  out = buf[idx++];
  return true;
}

bool readInt8(uint8_t *buf, int len, int &idx, int8_t &out) {
  if (idx + 1 > len) return false;
  out = (int8_t)buf[idx++];
  return true;
}

// =========================
// Les water sensor
// Slår på sensor, venter kort, leser, slår av
// =========================
int readWaterSensor() {
  digitalWrite(WATER_POWER_PIN, HIGH);
  delay(50);
  int value = analogRead(WATER_SIGNAL_PIN);
  digitalWrite(WATER_POWER_PIN, LOW);
  return value;
}

// =========================
// Send båtstatus til base
// Format:
// [START][GROUP][NODE_BOAT][TYPE_BOAT_STATUS]
// [seq][mode][batteryMv u16][heading i16][motor i8][rudder i8]
// [lat i32][lon i32][alt i16][water i16]
// =========================
void sendBoatStatusPacket() {
  uint8_t mode = 1;          // dummy / kan byttes senere
  uint16_t batteryMv = 0;    // dummy
  int16_t headingDeg = 0;    // dummy
  int8_t motor = lastThrottle;
  int8_t rudder = lastRudder;
  int32_t lat_i = 0;         // dummy
  int32_t lon_i = 0;         // dummy
  int16_t alt = 0;           // dummy
  int16_t water_i = (int16_t)waterValue;

  LoRa.idle();
  LoRa.beginPacket();

  LoRa.write(START_BYTE);
  LoRa.write(GROUP_ID);
  LoRa.write(NODE_BOAT);
  LoRa.write(TYPE_BOAT_STATUS);

  LoRa.write(lastSeq);                           // seq
  LoRa.write(mode);                              // mode
  LoRa.write((uint8_t*)&batteryMv, sizeof(batteryMv));
  LoRa.write((uint8_t*)&headingDeg, sizeof(headingDeg));
  LoRa.write((uint8_t)motor);
  LoRa.write((uint8_t)rudder);
  LoRa.write((uint8_t*)&lat_i, sizeof(lat_i));
  LoRa.write((uint8_t*)&lon_i, sizeof(lon_i));
  LoRa.write((uint8_t*)&alt, sizeof(alt));
  LoRa.write((uint8_t*)&water_i, sizeof(water_i));

  LoRa.endPacket();
  LoRa.receive();

  Serial.print("[BOAT->BASE] Status sendt | seq=");
  Serial.print(lastSeq);
  Serial.print(" throttle=");
  Serial.print(motor);
  Serial.print(" rudder=");
  Serial.print(rudder);
  Serial.print(" water=");
  Serial.println(waterValue);
}

// =========================
// Parse kontrollpakke
// Format:
// [START][GROUP][NODE_BASE][TYPE_CONTROL]
// [dest][seq][throttle][rudder][flags]
// =========================
bool parseControlPacket(uint8_t *buf, int len, int rssi, float snr) {
  int idx = 4;

  uint8_t dest;
  uint8_t seq;
  int8_t throttle;
  int8_t rudder;
  uint8_t flags;

  if (!readUInt8(buf, len, idx, dest)) return false;
  if (!readUInt8(buf, len, idx, seq)) return false;
  if (!readInt8(buf, len, idx, throttle)) return false;
  if (!readInt8(buf, len, idx, rudder)) return false;
  if (!readUInt8(buf, len, idx, flags)) return false;

  if (dest != NODE_BOAT) {
    Serial.print("Kontrollpakke ignorert, feil destinasjon: ");
    Serial.println(dest);
    return false;
  }

  lastSeq = seq;
  lastThrottle = throttle;
  lastRudder = rudder;
  lastFlags = flags;
  lastControlReceived = millis();

  Serial.println("===== CONTROL FROM BASE =====");
  Serial.print("Seq      : "); Serial.println(lastSeq);
  Serial.print("Throttle : "); Serial.println(lastThrottle);
  Serial.print("Rudder   : "); Serial.println(lastRudder);
  Serial.print("Flags    : 0x"); Serial.println(lastFlags, HEX);
  Serial.print("RSSI     : "); Serial.println(rssi);
  Serial.print("SNR      : "); Serial.println(snr);
  Serial.println("=============================");

  return true;
}

// =========================
// Mottak
// =========================
void handleReceive() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  uint8_t buf[64];
  int len = 0;

  while (LoRa.available() && len < (int)sizeof(buf)) {
    buf[len++] = (uint8_t)LoRa.read();
  }

  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  if (len < 4) {
    Serial.println("Pakke for kort.");
    LoRa.receive();
    return;
  }

  if (buf[0] != START_BYTE) {
    Serial.println("Feil START_BYTE.");
    LoRa.receive();
    return;
  }

  if (buf[1] != GROUP_ID) {
    Serial.println("Feil GROUP_ID.");
    LoRa.receive();
    return;
  }

  uint8_t src  = buf[2];
  uint8_t type = buf[3];

  if (src == NODE_BASE && type == TYPE_CONTROL) {
    if (!parseControlPacket(buf, len, rssi, snr)) {
      Serial.println("Kunne ikke parse kontrollpakke.");
    }
  } else {
    Serial.print("Ukjent eller irrelevant pakke. Src=");
    Serial.print(src);
    Serial.print(" Type=0x");
    Serial.println(type, HEX);
  }

  LoRa.receive();
}

// =========================
// Setup
// =========================
void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  pinMode(WATER_POWER_PIN, OUTPUT);
  digitalWrite(WATER_POWER_PIN, LOW);

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa start feilet!");
    while (1) {}
  }

  // Må matche basestasjonen
  LoRa.setSyncWord(0xA7);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.setTxPower(14);

  Serial.println("Båt klar. Lytter etter kontroll fra base...");
  LoRa.receive();
}

// =========================
// Loop
// =========================
void loop() {
  unsigned long now = millis();

  handleReceive();

  // Les water sensor periodisk
  if (now - lastWaterRead >= waterReadInterval) {
    lastWaterRead = now;
    waterValue = readWaterSensor();

    Serial.print("Water sensor: ");
    Serial.println(waterValue);
  }

  // Send status til base periodisk
  if (now - lastStatusSend >= statusSendInterval) {
    lastStatusSend = now;
    sendBoatStatusPacket();
  }

  // Enkel timeout-status
  static unsigned long lastStatusPrint = 0;
  if (now - lastStatusPrint >= 1000) {
    lastStatusPrint = now;

    Serial.print("Siste kontroll mottatt for ");
    if (lastControlReceived == 0) {
      Serial.println("aldri");
    } else {
      Serial.print(now - lastControlReceived);
      Serial.println(" ms siden");
    }
  }
}