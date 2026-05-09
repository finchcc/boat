/// BASESTASJON OPPDATERT 24.04.26 skal vel faktisk sende all data
/// Sender faktisk mA, mB, steer, sx, sy og gear til båten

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
const unsigned long controlInterval = 400;

unsigned long lastBoatPacket = 0;
unsigned long lastSurvivalPacket = 0;

// =========================
// Kontrollverdier til båt
// =========================
// Disse verdiene sendes faktisk over LoRa
int8_t motorA_cmd = 0;     // -100 .. 100
int8_t motorB_cmd = 0;     // -100 .. 100
int8_t steer_cmd  = 0;     // -100 .. 100
int8_t sx_cmd     = 0;     // -100 .. 100
int8_t sy_cmd     = 0;     // -100 .. 100
int8_t gear_cmd   = 0;     // f.eks. 0, 20, 40, 60, 80, 100

uint8_t controlFlags = 0;
uint8_t controlSeq = 0;

// Serial input buffer
char serialLine[80];
uint8_t serialIndex = 0;

// Bakoverkompatible/visuelle verdier
int8_t throttleCmd = 0;
int8_t rudderCmd   = 0;

// =========================
// Tilstand for basestasjon
// =========================
enum RadioState {
  RADIO_RX,
  RADIO_WAIT_AFTER_TX
};

RadioState radioState = RADIO_RX;
unsigned long txDoneAt = 0;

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

// =========================
// Start RX kontinuerlig
// =========================
void startReceive() {
  LoRa.receive();
  radioState = RADIO_RX;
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

  LoRa.beginPacket();

  // Header
  LoRa.write(START_BYTE);
  LoRa.write(GROUP_ID);
  LoRa.write(NODE_BASE);
  LoRa.write(TYPE_CONTROL);

  // Payload
  LoRa.write(NODE_BOAT);
  LoRa.write(controlSeq);

  LoRa.write((uint8_t)motorA_cmd);
  LoRa.write((uint8_t)motorB_cmd);
  LoRa.write((uint8_t)steer_cmd);
  LoRa.write((uint8_t)sx_cmd);
  LoRa.write((uint8_t)sy_cmd);
  LoRa.write((uint8_t)gear_cmd);

  LoRa.write(controlFlags);

  LoRa.endPacket();

  txDoneAt = millis();
  radioState = RADIO_WAIT_AFTER_TX;

  Serial.print("[BASE->BOAT] CTRL seq=");
  Serial.print(controlSeq);

  Serial.print(" mA=");
  Serial.print(motorA_cmd);

  Serial.print(" mB=");
  Serial.print(motorB_cmd);

  Serial.print(" steer=");
  Serial.print(steer_cmd);

  Serial.print(" sx=");
  Serial.print(sx_cmd);

  Serial.print(" sy=");
  Serial.print(sy_cmd);

  Serial.print(" gear=");
  Serial.print(gear_cmd);

  Serial.print(" flags=0x");
  Serial.println(controlFlags, HEX);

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

  Serial.println("===== SURVIVAL =====");
  Serial.print("Mode: ");  Serial.println(survival.mode);
  Serial.print("Sats: ");  Serial.println(survival.sats);
  Serial.print("Lat : ");  Serial.println(survival.lat, 7);
  Serial.print("Lon : ");  Serial.println(survival.lon, 7);
  Serial.print("Alt : ");  Serial.println(survival.alt);
  Serial.print("Water: "); Serial.println(survival.water);
  Serial.print("RSSI: ");  Serial.println(survival.rssi);
  Serial.print("SNR : ");  Serial.println(survival.snr);
  Serial.println("====================");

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

  Serial.println("======= BOAT =======");
  Serial.print("Seq     : "); Serial.println(boat.seq);
  Serial.print("Mode    : "); Serial.println(boat.mode);
  Serial.print("Battery : "); Serial.print(boat.batteryMv); Serial.println(" mV");
  Serial.print("Heading : "); Serial.println(boat.headingDeg);
  Serial.print("Motor   : "); Serial.println(boat.motor);
  Serial.print("Rudder  : "); Serial.println(boat.rudder);
  Serial.print("Lat     : "); Serial.println(((double)boat.lat_i) / 1000000.0, 6);
  Serial.print("Lon     : "); Serial.println(((double)boat.lon_i) / 1000000.0, 6);
  Serial.print("Alt     : "); Serial.println(boat.alt);
  Serial.print("RSSI    : "); Serial.println(boat.rssi);
  Serial.print("SNR     : "); Serial.println(boat.snr);
  Serial.println("====================");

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

  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  if (len < 4) {
    Serial.println("Pakke for kort.");
    return;
  }

  if (buf[0] != START_BYTE) {
    Serial.println("Feil START_BYTE.");
    return;
  }

  if (buf[1] != GROUP_ID) {
    Serial.println("Feil GROUP_ID.");
    return;
  }

  uint8_t src  = buf[2];
  uint8_t type = buf[3];

  if (src == NODE_SURVIVAL && type == TYPE_GPS_WATER) {
    if (!parseSurvivalPacket(buf, len, rssi, snr)) {
      Serial.println("Klarte ikke parse survivalpakke.");
    }
    return;
  }

  if (src == NODE_BOAT && type == TYPE_BOAT_STATUS) {
    if (!parseBoatStatusPacket(buf, len, rssi, snr)) {
      Serial.println("Klarte ikke parse båtstatus.");
    }
    return;
  }

  if (src == NODE_BOAT && type == TYPE_ACK) {
    Serial.print("[BOAT->BASE] ACK mottatt. RSSI=");
    Serial.print(rssi);
    Serial.print(" SNR=");
    Serial.println(snr);
    lastBoatPacket = millis();
    return;
  }

  Serial.print("Ukjent pakke. Src=");
  Serial.print(src);
  Serial.print(" Type=0x");
  Serial.println(type, HEX);
}

// =========================
// Les kontrollverdier fra Serial
//
// Forventet format:
// mA,mB,steer,sx,sy,gear
//
// Eksempel:
// 20,20,0,0,0,40
// =========================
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

  return true;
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
  Serial.println("Send Serial-format: mA,mB,steer,sx,sy,gear");
  Serial.println("Eksempel: 20,20,0,0,0,40");
}

// =========================
// Loop
// =========================
void loop() {
  unsigned long now = millis();

  updateControlInputs();
  handleReceive();

  if (now - lastControlSend >= controlInterval) {
    lastControlSend = now;
    sendControlPacket();
    startReceive();
  }

  static unsigned long lastPrint = 0;
  if (now - lastPrint >= 1000) {
    lastPrint = now;

    Serial.println("--- LINK STATUS ---");

    Serial.print("Siste båt-pakke: ");
    if (lastBoatPacket == 0) Serial.println("ingen");
    else Serial.println(now - lastBoatPacket);

    Serial.print("Siste survival-pakke: ");
    if (lastSurvivalPacket == 0) Serial.println("ingen");
    else Serial.println(now - lastSurvivalPacket);

    Serial.print("Aktiv kommando: ");
    Serial.print("mA="); Serial.print(motorA_cmd);
    Serial.print(" mB="); Serial.print(motorB_cmd);
    Serial.print(" steer="); Serial.print(steer_cmd);
    Serial.print(" sx="); Serial.print(sx_cmd);
    Serial.print(" sy="); Serial.print(sy_cmd);
    Serial.print(" gear="); Serial.println(gear_cmd);
  }
}