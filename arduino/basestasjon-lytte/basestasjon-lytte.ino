#include <SPI.h>
#include <LoRa.h>

// =========================
// LoRa pins
// =========================
const int LORA_SS   = 10;
const int LORA_RST  = 9;
const int LORA_DIO0 = 2;

// Frekvens for data FRA båt TIL basestasjon
const long LORA_FREQ = 869525000;

// =========================
// Nettverk
// =========================
#define START_BYTE 0xAA
#define GROUP_ID   0x2A

#define NODE_BOAT     0x02
#define NODE_SURVIVAL 0x03

#define TYPE_GPS_WATER   0x01
#define TYPE_ACK         0x03
#define TYPE_BOAT_STATUS 0x11

// =========================
// Lesefunksjoner, little endian
// =========================
uint8_t readU8(uint8_t *b, int len, int &i) {
  if (i + 1 > len) return 0;
  return b[i++];
}

int8_t readI8(uint8_t *b, int len, int &i) {
  if (i + 1 > len) return 0;
  return (int8_t)b[i++];
}

uint16_t readU16(uint8_t *b, int len, int &i) {
  if (i + 2 > len) return 0;

  uint16_t v = (uint16_t)(b[i] | (b[i + 1] << 8));
  i += 2;
  return v;
}

int16_t readI16(uint8_t *b, int len, int &i) {
  return (int16_t)readU16(b, len, i);
}

int32_t readI32(uint8_t *b, int len, int &i) {
  if (i + 4 > len) return 0;

  int32_t v = (int32_t)(
    ((uint32_t)b[i]) |
    ((uint32_t)b[i + 1] << 8) |
    ((uint32_t)b[i + 2] << 16) |
    ((uint32_t)b[i + 3] << 24)
  );

  i += 4;
  return v;
}

// =========================
// CSV header
// =========================
void printCsvHeader() {
  Serial.println("packet,millis,seq,mode,batteryMv,headingDeg,motor,rudder,lat,lon,alt,water,speedMS,courseDeg,sats,rollDeg,pitchDeg,yawDeg,rssi,snr");
}

// =========================
// Parse båtstatus
//
// [START][GROUP][NODE_BOAT][TYPE_BOAT_STATUS]
// [seq u8]
// [mode u8]
// [batteryMv u16]
// [headingDeg10 i16]
// [motor i8]
// [rudder i8]
// [lat_i i32]       grader * 10 000 000
// [lon_i i32]       grader * 10 000 000
// [alt_i i16]
// [water_i i16]
// [speedCmS u16]
// [courseDeg10 u16]
// [sats u8]
// [rollDeg10 i16]
// [pitchDeg10 i16]
// [yawDeg10 i16]
// =========================
void parseBoatStatus(uint8_t *buf, int len, int rssi, float snr) {
  const int expectedLen = 4 + 1 + 1 + 2 + 2 + 1 + 1 + 4 + 4 + 2 + 2 + 2 + 2 + 1 + 2 + 2 + 2;

  if (len < expectedLen) {
    Serial.print("ERROR,");
    Serial.print(millis());
    Serial.print(",BOAT_STATUS_TOO_SHORT,len=");
    Serial.print(len);
    Serial.print(",expected=");
    Serial.println(expectedLen);
    return;
  }

  int i = 4;

  uint8_t seq = readU8(buf, len, i);
  uint8_t mode = readU8(buf, len, i);

  uint16_t batteryMv = readU16(buf, len, i);
  int16_t headingDeg10 = readI16(buf, len, i);

  int8_t motor = readI8(buf, len, i);
  int8_t rudder = readI8(buf, len, i);

  int32_t lat_i = readI32(buf, len, i);
  int32_t lon_i = readI32(buf, len, i);

  int16_t alt = readI16(buf, len, i);
  int16_t water = readI16(buf, len, i);

  uint16_t speedCmS = readU16(buf, len, i);
  uint16_t courseDeg10 = readU16(buf, len, i);

  uint8_t sats = readU8(buf, len, i);

  int16_t rollDeg10 = readI16(buf, len, i);
  int16_t pitchDeg10 = readI16(buf, len, i);
  int16_t yawDeg10 = readI16(buf, len, i);

  double lat = lat_i / 10000000.0;
  double lon = lon_i / 10000000.0;

  float headingDeg = headingDeg10 / 10.0f;
  float speedMS = speedCmS / 100.0f;
  float courseDeg = courseDeg10 / 10.0f;

  float rollDeg = rollDeg10 / 10.0f;
  float pitchDeg = pitchDeg10 / 10.0f;
  float yawDeg = yawDeg10 / 10.0f;

  Serial.print("BOAT_STATUS,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(seq);
  Serial.print(",");
  Serial.print(mode);
  Serial.print(",");
  Serial.print(batteryMv);
  Serial.print(",");
  Serial.print(headingDeg, 1);
  Serial.print(",");
  Serial.print(motor);
  Serial.print(",");
  Serial.print(rudder);
  Serial.print(",");
  Serial.print(lat, 7);
  Serial.print(",");
  Serial.print(lon, 7);
  Serial.print(",");
  Serial.print(alt);
  Serial.print(",");
  Serial.print(water);
  Serial.print(",");
  Serial.print(speedMS, 2);
  Serial.print(",");
  Serial.print(courseDeg, 1);
  Serial.print(",");
  Serial.print(sats);
  Serial.print(",");
  Serial.print(rollDeg, 1);
  Serial.print(",");
  Serial.print(pitchDeg, 1);
  Serial.print(",");
  Serial.print(yawDeg, 1);
  Serial.print(",");
  Serial.print(rssi);
  Serial.print(",");
  Serial.println(snr, 2);
}

// =========================
// Survival-pakke, gammel
// CSV format:
// SURVIVAL,millis,mode,sats,lat,lon,alt,water,rssi,snr
// =========================
void parseSurvival(uint8_t *buf, int len, int rssi, float snr) {
  if (len < 16) {
    Serial.print("ERROR,");
    Serial.print(millis());
    Serial.println(",SURVIVAL_TOO_SHORT");
    return;
  }

  int i = 4;

  uint8_t mode = readU8(buf, len, i);
  uint8_t sats = readU8(buf, len, i);
  int32_t lat_i = readI32(buf, len, i);
  int32_t lon_i = readI32(buf, len, i);
  int16_t alt = readI16(buf, len, i);
  int16_t water = readI16(buf, len, i);

  double lat = lat_i / 10000000.0;
  double lon = lon_i / 10000000.0;

  Serial.print("SURVIVAL,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print(mode);
  Serial.print(",");
  Serial.print(sats);
  Serial.print(",");
  Serial.print(lat, 7);
  Serial.print(",");
  Serial.print(lon, 7);
  Serial.print(",");
  Serial.print(alt);
  Serial.print(",");
  Serial.print(water);
  Serial.print(",");
  Serial.print(rssi);
  Serial.print(",");
  Serial.println(snr, 2);
}

// =========================
// Mottak
// =========================
void handlePacket() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  uint8_t buf[80];
  int len = 0;

  while (LoRa.available() && len < (int)sizeof(buf)) {
    buf[len++] = (uint8_t)LoRa.read();
  }

  while (LoRa.available()) {
    LoRa.read();
  }

  int rssi = LoRa.packetRssi();
  float snr = LoRa.packetSnr();

  if (len < 4) {
    Serial.print("ERROR,");
    Serial.print(millis());
    Serial.println(",PACKET_TOO_SHORT");
    return;
  }

  if (buf[0] != START_BYTE) {
    Serial.print("ERROR,");
    Serial.print(millis());
    Serial.println(",BAD_START_BYTE");
    return;
  }

  if (buf[1] != GROUP_ID) {
    Serial.print("ERROR,");
    Serial.print(millis());
    Serial.println(",BAD_GROUP_ID");
    return;
  }

  uint8_t src = buf[2];
  uint8_t type = buf[3];

  if (src == NODE_BOAT && type == TYPE_BOAT_STATUS) {
    parseBoatStatus(buf, len, rssi, snr);
  }

  else if (src == NODE_SURVIVAL && type == TYPE_GPS_WATER) {
    parseSurvival(buf, len, rssi, snr);
  }

  else if (src == NODE_BOAT && type == TYPE_ACK) {
    Serial.print("ACK,");
    Serial.print(millis());
    Serial.print(",");
    Serial.print(rssi);
    Serial.print(",");
    Serial.println(snr, 2);
  }

  else {
    Serial.print("UNKNOWN,");
    Serial.print(millis());
    Serial.print(",");
    Serial.print(src);
    Serial.print(",");
    Serial.print(type);
    Serial.print(",");
    Serial.println(len);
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
    Serial.println("ERROR,0,LORA_START_FAILED");
    while (1) {}
  }

  LoRa.setSyncWord(0xA7);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();

  LoRa.receive();

  printCsvHeader();
}

// =========================
// Loop
// =========================
void loop() {
  handlePacket();
}