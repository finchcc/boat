///dET ER DENNE VI BRUKEERR


/// BASESTASJON MED PC-KONTROLLER VIA SERIAL
//Dene tror jeg sender kontroller, men får ikke sendt båt data.
/// PC Python sender: mA,mB,steer,sx,sy,gear
/// Arduino sender dette videre over LoRa til båten

#include <SPI.h>
#include <LoRa.h>

// =========================
// Pin-konfig
// =========================
const int LORA_SS   = 10;
const int LORA_RST  = 9;
const int LORA_DIO0 = 2;

// =========================
// Radio / nettverk
// =========================
const long LORA_FREQ = 868E6;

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
// Tidsstyring
// =========================
unsigned long lastControlSend = 0;
const unsigned long controlInterval = 100;   // 20 Hz kontrollsending

unsigned long lastSerialControl = 0;
const unsigned long serialFailsafeMs = 500; // Hvis PC/kontroller stopper

unsigned long lastBoatPacket = 0;
unsigned long lastSurvivalPacket = 0;

// =========================
// Kontrollverdier til båt
// =========================
int8_t motorA_cmd = 0;     // -100 .. 100
int8_t motorB_cmd = 0;     // -100 .. 100
int8_t steer_cmd  = 0;     // -100 .. 100
int8_t sx_cmd     = 0;     // -100 .. 100
int8_t sy_cmd     = 0;     // -100 .. 100
int8_t gear_cmd   = 0;     // 0 .. 100

uint8_t controlFlags = 0;
uint8_t controlSeq = 0;

// Bakoverkompatible/visuelle verdier
int8_t throttleCmd = 0;
int8_t rudderCmd   = 0;

// Serial input buffer
char serialLine[80];
uint8_t serialIndex = 0;

// =========================
// Lagring av siste data
// =========================
struct SurvivalData {
  uint8_t mode = 0;
  uint8_t sats = 0;
  double lat = 0.0;
  double lon = 0.0;
  int16_t alt = 0;
  int16_t water = 0;
  int rssi = 0;
  float snr = 0;
} survival;

struct BoatStatus {
  uint8_t seq = 0;
  uint8_t mode = 0;
  uint16_t batteryMv = 0;
  int16_t headingDeg = 0;
  int8_t motor = 0;
  int8_t rudder = 0;
  int32_t lat_i = 0;
  int32_t lon_i = 0;
  int16_t alt = 0;
  int rssi = 0;
  float snr = 0;
} boat;


// =========================
// Hjelpefunksjoner
// =========================
bool readInt16LE(uint8_t *buf, int len, int &idx, int16_t &out) {
  if (idx + 2 > len) return false;
  out = (int16_t)(buf[idx] | (buf[idx + 1] << 8));
  idx += 2;
  return true;
}

bool readUInt16LE(uint8_t *buf, int len, int &idx, uint16_t &out) {
  if (idx + 2 > len) return false;
  out = (uint16_t)(buf[idx] | (buf[idx + 1] << 8));
  idx += 2;
  return true;
}

bool readInt32LE(uint8_t *buf, int len, int &idx, int32_t &out) {
  if (idx + 4 > len) return false;
  out = (int32_t)(
      ((uint32_t)buf[idx]) |
      ((uint32_t)buf[idx + 1] << 8) |
      ((uint32_t)buf[idx + 2] << 16) |
      ((uint32_t)buf[idx + 3] << 24)
  );
  idx += 4;
  return true;
}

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

int8_t clampInt8Command(int value) {
  if (value > 100) return 100;
  if (value < -100) return -100;
  return (int8_t)value;
}

uint8_t clampGear(int value) {
  if (value > 100) return 100;
  if (value < 0) return 0;
  return (uint8_t)value;
}

void stopControlCommands() {
  motorA_cmd = 0;
  motorB_cmd = 0;
  steer_cmd = 0;
  sx_cmd = 0;
  sy_cmd = 0;
  gear_cmd = 0;
  throttleCmd = 0;
  rudderCmd = 0;

  // bit1 kan brukes som emergency/failsafe flagg
  controlFlags |= 0b00000010;
}


// =========================
// Send styringspakke til båt
//
// Format:
// [START][GROUP][NODE_BASE][TYPE_CONTROL]
// [dest][seq][mA][mB][steer][sx][sy][gear][flags]
// =========================
void sendControlPacket() {
  LoRa.idle();

  if (!LoRa.beginPacket()) {
    Serial.println("[LORA] beginPacket feilet");
    LoRa.receive();
    return;
  }

  LoRa.write(START_BYTE);
  LoRa.write(GROUP_ID);
  LoRa.write(NODE_BASE);
  LoRa.write(TYPE_CONTROL);

  LoRa.write(NODE_BOAT);
  LoRa.write(controlSeq);

  LoRa.write((uint8_t)motorA_cmd);
  LoRa.write((uint8_t)motorB_cmd);
  LoRa.write((uint8_t)steer_cmd);
  LoRa.write((uint8_t)sx_cmd);
  LoRa.write((uint8_t)sy_cmd);
  LoRa.write((uint8_t)gear_cmd);

  LoRa.write(controlFlags);

  LoRa.endPacket();     // blocking, vent til ferdig sendt
  LoRa.receive();       // tilbake til mottak

  controlSeq++;
}


// =========================
// Parse survivalpakke
// =========================
bool parseSurvivalPacket(uint8_t *buf, int len, int rssi, float snr) {
  int idx = 4;

  uint8_t mode, sats;
  int32_t lat_i, lon_i;
  int16_t alt_i, water_i;

  if (!readUInt8(buf, len, idx, mode)) return false;
  if (!readUInt8(buf, len, idx, sats)) return false;
  if (!readInt32LE(buf, len, idx, lat_i)) return false;
  if (!readInt32LE(buf, len, idx, lon_i)) return false;
  if (!readInt16LE(buf, len, idx, alt_i)) return false;
  if (!readInt16LE(buf, len, idx, water_i)) return false;

  survival.mode = mode;
  survival.sats = sats;
  survival.lat = ((double)lat_i) / 10000000.0;
  survival.lon = ((double)lon_i) / 10000000.0;
  survival.alt = alt_i;
  survival.water = water_i;
  survival.rssi = rssi;
  survival.snr = snr;

  lastSurvivalPacket = millis();

  return true;
}


// =========================
// Parse båtstatus
// =========================
bool parseBoatStatusPacket(uint8_t *buf, int len, int rssi, float snr) {
  int idx = 4;

  uint8_t seq, mode;
  uint16_t batteryMv;
  int16_t headingDeg, alt;
  int8_t motor, rudder;
  int32_t lat_i, lon_i;

  if (!readUInt8(buf, len, idx, seq)) return false;
  if (!readUInt8(buf, len, idx, mode)) return false;
  if (!readUInt16LE(buf, len, idx, batteryMv)) return false;
  if (!readInt16LE(buf, len, idx, headingDeg)) return false;
  if (!readInt8(buf, len, idx, motor)) return false;
  if (!readInt8(buf, len, idx, rudder)) return false;
  if (!readInt32LE(buf, len, idx, lat_i)) return false;
  if (!readInt32LE(buf, len, idx, lon_i)) return false;
  if (!readInt16LE(buf, len, idx, alt)) return false;

  boat.seq = seq;
  boat.mode = mode;
  boat.batteryMv = batteryMv;
  boat.headingDeg = headingDeg;
  boat.motor = motor;
  boat.rudder = rudder;
  boat.lat_i = lat_i;
  boat.lon_i = lon_i;
  boat.alt = alt;
  boat.rssi = rssi;
  boat.snr = snr;

  lastBoatPacket = millis();

  return true;
}


// =========================
// Felles mottak / parsing
// =========================
void handleReceive() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  uint8_t buf[64];
  int len = 0;

  while (LoRa.available() && len < (int)sizeof(buf)) {
    buf[len++] = (uint8_t)LoRa.read();
  }

  // Tøm resten hvis pakken var større enn bufferen
  while (LoRa.available()) {
    LoRa.read();
  }

  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  if (len < 4) {
    Serial.println("Pakke for kort.");
    LoRa.receive();
    return;
  }
/*
  if (buf[0] != START_BYTE) {
    Serial.println("Feil START_BYTE.");
    return;
  }*/

  if (buf[1] != GROUP_ID) {
    Serial.println("Feil GROUP_ID.");
    LoRa.receive();
    return;
  }

  uint8_t src  = buf[2];
  uint8_t type = buf[3];

  if (src == NODE_SURVIVAL && type == TYPE_GPS_WATER) {
    if (!parseSurvivalPacket(buf, len, rssi, snr)) {
      Serial.println("Klarte ikke parse survivalpakke.");
      LoRa.receive();
    }
    return;
  }

  if (src == NODE_BOAT && type == TYPE_BOAT_STATUS) {
    if (!parseBoatStatusPacket(buf, len, rssi, snr)) {
      Serial.println("Klarte ikke parse båtstatus.");
      LoRa.receive();
    }
    return;
  }

  if (src == NODE_BOAT && type == TYPE_ACK) {
    lastBoatPacket = millis();
    return;
  }
  LoRa.receive();

  Serial.print("Ukjent pakke. Src=");
  Serial.print(src);
  Serial.print(" Type=0x");
  Serial.println(type, HEX);
}


// =========================
// Parse kontroll-linje
//
// Forventet format:
// mA,mB,steer,sx,sy,gear
//
// Eksempel:
// 20,20,0,0,0,40
// =========================
bool parseControlLine(char *line) {
  int values[6];
  int valueIndex = 0;

  char *token = strtok(line, ",");

  while (token != NULL && valueIndex < 6) {
    values[valueIndex++] = atoi(token);
    token = strtok(NULL, ",");
  }

  if (valueIndex < 6) {
    Serial.println("[CTRL RX] Feil format. Bruk: mA,mB,steer,sx,sy,gear");
    return false;
  }

  motorA_cmd = clampInt8Command(values[0]);
  motorB_cmd = clampInt8Command(values[1]);
  steer_cmd  = clampInt8Command(values[2]);
  sx_cmd     = clampInt8Command(values[3]);
  sy_cmd     = clampInt8Command(values[4]);
  gear_cmd   = (int8_t)clampGear(values[5]);

  throttleCmd = clampInt8Command(((int)motorA_cmd + (int)motorB_cmd) / 2);
  rudderCmd = steer_cmd;

  // Normal kontrollpakke
  controlFlags = 0x00;

  lastSerialControl = millis();
  Serial.print("[CTRL RX OK] ");
  Serial.print("mA="); Serial.print(motorA_cmd);
  Serial.print(" mB="); Serial.print(motorB_cmd);
  Serial.print(" steer="); Serial.print(steer_cmd);
  Serial.print(" sx="); Serial.print(sx_cmd);
  Serial.print(" sy="); Serial.print(sy_cmd);
  Serial.print(" gear="); Serial.print(gear_cmd);
  Serial.print(" flags=0x"); Serial.println(controlFlags, HEX);

  return true;
}


// =========================
// Ikke-blokkerende Serial-lesing
// =========================
void updateControlInputs() {
  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      serialLine[serialIndex] = '\0';

      if (serialIndex > 0) {
        parseControlLine(serialLine);
      }

      serialIndex = 0;
      return;
    }

    if (serialIndex < sizeof(serialLine) - 1) {
      serialLine[serialIndex++] = c;
    } else {
      // Buffer full, kast linjen
      serialIndex = 0;
      Serial.println("[CTRL RX] Linje for lang, kaster.");
    }
  }
}


// =========================
// Setup
// =========================
void setup() {
  Serial.begin(115200);
  while (!Serial) {}

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa start feilet!");
    while (1) {}
  }

  LoRa.setTxPower(10);
  LoRa.setSyncWord(0xA7);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  LoRa.receive();

  Serial.println("Basestasjon LoRa klar.");
  Serial.println("Venter på kontrollerdata fra Python...");
  Serial.println("Format: mA,mB,steer,sx,sy,gear");
}


// =========================
// Loop
// =========================
void loop() {
  unsigned long now = millis();

  updateControlInputs();
  //handleReceive();

  // Failsafe hvis Python/kontroller/USB slutter å sende
  if (lastSerialControl == 0 || now - lastSerialControl > serialFailsafeMs) {
    stopControlCommands();
  }

  // Send kontrollpakke til båt
  if (now - lastControlSend >= controlInterval) {
    lastControlSend = now;
    sendControlPacket();
  }

  // Lett logging
  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 1000) {
    lastPrint = now;

    Serial.print("[STATUS] ");
    Serial.print("mA="); Serial.print(motorA_cmd);
    Serial.print(" mB="); Serial.print(motorB_cmd);
    Serial.print(" steer="); Serial.print(steer_cmd);
    Serial.print(" sx="); Serial.print(sx_cmd);
    Serial.print(" sy="); Serial.print(sy_cmd);
    Serial.print(" gear="); Serial.print(gear_cmd);
    Serial.print(" flags=0x"); Serial.print(controlFlags, HEX);

    Serial.print(" boat=");
    if (lastBoatPacket == 0) Serial.print("ingen");
    else Serial.print(now - lastBoatPacket);

    Serial.print(" survival=");
    if (lastSurvivalPacket == 0) Serial.println("ingen");
    else Serial.println(now - lastSurvivalPacket);
  }
}