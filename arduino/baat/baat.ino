//nåværende kode på båten 08.05.26

#include <SPI.h>
#include <LoRa.h>
#include <Servo.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>
#include <DFRobot_GNSS.h>
#include <math.h>

// =========================
// LoRa pins
// =========================
const int LORA_SS   = 10;
const int LORA_RST  = 9;
const int LORA_DIO0 = 2;

// =========================
// Frekvenser
// =========================
// Båten lytter etter kontroll her:
const long LORA_RX_FREQ = 868000000;

// Båten sender status/data hit:
const long LORA_TX_FREQ = 869525000;

// =========================
// Motorer / servoer
// =========================
const int ESC_A_PIN   = 6;
const int ESC_B_PIN   = 7;
const int SERVO_A_PIN = 4;
const int SERVO_B_PIN = 3;

Servo escA;
Servo escB;
Servo servoA;
Servo servoB;

const int ESC_NEUTRAL_US = 1500;
const int ESC_MAX_US     = 2000;

const int SERVO_CENTER_US = 1500;
const int SERVO_MIN_US    = 1000;
const int SERVO_MAX_US    = 2000;

const int CONTROL_DEADBAND = 3;

int escA_us = ESC_NEUTRAL_US;
int escB_us = ESC_NEUTRAL_US;
int servoA_us = SERVO_CENTER_US;
int servoB_us = SERVO_CENTER_US;

// =========================
// Vannsensor
// =========================
// Sensoren er nå konstant koblet til strøm.
// Denne pinnen brukes derfor ikke lenger til å slå av/på sensor.
const int WATER_SIGNAL_PIN = A15;

int waterValue = 1023;

// =========================
// BNO085
// =========================
#define BNO08X_RESET -1

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

float roll = 0.0f;
float pitch = 0.0f;
float yaw = 0.0f;

// =========================
// GNSS
// =========================
DFRobot_GNSS_UART gnss(&Serial1, 9600);

double latitude  = 0.0;
double longitude = 0.0;
float speed      = 0.0f;
float course     = 0.0f;
float altitude   = 0.0f;
uint8_t sats     = 0;

// =========================
// Nettverk
// =========================
#define START_BYTE   0xAA
#define GROUP_ID     0x2A

#define NODE_BASE    0x01
#define NODE_BOAT    0x02

#define TYPE_CONTROL     0x10
#define TYPE_BOAT_STATUS 0x11

// =========================
// Kontroll
// =========================
uint8_t lastSeq = 0;

int8_t lastMotorA = 0;
int8_t lastMotorB = 0;
int8_t lastSteer  = 0;
int8_t lastSX     = 0;
int8_t lastSY     = 0;
int8_t lastGear   = 0;
uint8_t lastFlags = 0;

int8_t lastThrottle = 0;
int8_t lastRudder   = 0;

unsigned long lastControlReceived = 0;

// =========================
// Sending / failsafe
// =========================
unsigned long lastStatusSend = 0;

const unsigned long STATUS_SEND_INTERVAL_MS = 5000;
const unsigned long TX_ALLOWED_AFTER_CONTROL_MS = 300;
const unsigned long CONTROL_TIMEOUT_MS = 500;

bool failsafeActive = true;


///GNS STEPS FOR Å HINDRE ALT FORLANG BLOKKERING
unsigned long lastGNSSstep = 0;
const unsigned long GNSS_STEP_MS = 250;

enum GnssStep {
  GNSS_READ_LAT,
  GNSS_READ_LON,
  GNSS_READ_SOG,
  GNSS_READ_COG,
  GNSS_READ_ALT,
  GNSS_READ_SATS
};

GnssStep gnssStep = GNSS_READ_LAT;

void updateGNSS_nonBlockingStyle() {
  unsigned long now = millis();

  if (now - lastGNSSstep < GNSS_STEP_MS) return;
  lastGNSSstep = now;

  switch (gnssStep) {
    case GNSS_READ_LAT: {
      sLonLat_t lat = gnss.getLat();
      latitude = lat.latitudeDegree;
      gnssStep = GNSS_READ_LON;
      break;
    }

    case GNSS_READ_LON: {
      sLonLat_t lon = gnss.getLon();
      longitude = lon.lonitudeDegree;
      gnssStep = GNSS_READ_SOG;
      break;
    }

    case GNSS_READ_SOG:
      speed = gnss.getSog();
      gnssStep = GNSS_READ_COG;
      break;

    case GNSS_READ_COG:
      course = gnss.getCog();
      gnssStep = GNSS_READ_ALT;
      break;

    case GNSS_READ_ALT:
      altitude = gnss.getAlt();
      gnssStep = GNSS_READ_SATS;
      break;

    case GNSS_READ_SATS:
      sats = gnss.getNumSatUsed();
      gnssStep = GNSS_READ_LAT;
      break;
  }
}

// =========================
// Hjelpefunksjoner
// =========================
bool readU8(uint8_t *buf, int len, int &idx, uint8_t &out) {
  if (idx + 1 > len) return false;
  out = buf[idx++];
  return true;
}

bool readI8(uint8_t *buf, int len, int &idx, int8_t &out) {
  if (idx + 1 > len) return false;
  out = (int8_t)buf[idx++];
  return true;
}

int16_t clampI16(long v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return (int16_t)v;
}

uint16_t clampU16(long v) {
  if (v > 65535) return 65535;
  if (v < 0) return 0;
  return (uint16_t)v;
}

float normalize360(float a) {
  while (a < 0.0f) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  return a;
}

void writeU16(uint16_t v) {
  LoRa.write((uint8_t)(v & 0xFF));
  LoRa.write((uint8_t)(v >> 8));
}

void writeI16(int16_t v) {
  writeU16((uint16_t)v);
}

void writeI32(int32_t v) {
  LoRa.write((uint8_t)(v & 0xFF));
  LoRa.write((uint8_t)((v >> 8) & 0xFF));
  LoRa.write((uint8_t)((v >> 16) & 0xFF));
  LoRa.write((uint8_t)((v >> 24) & 0xFF));
}

// =========================
// IMU
// =========================
void quaternionToEuler(float x, float y, float z, float w,
                       float &rollDeg, float &pitchDeg, float &yawDeg) {
  float sinr_cosp = 2.0f * (w * x + y * z);
  float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  rollDeg = atan2(sinr_cosp, cosr_cosp) * 180.0f / PI;

  float sinp = 2.0f * (w * y - z * x);
  pitchDeg = (fabs(sinp) >= 1.0f) ? copysign(90.0f, sinp) : asin(sinp) * 180.0f / PI;

  float siny_cosp = 2.0f * (w * z + x * y);
  float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  yawDeg = atan2(siny_cosp, cosy_cosp) * 180.0f / PI;
}

void setReports() {
  bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);
}

void setupBNO085() {
  Wire.begin();
  Wire.setClock(400000);

  if (!bno08x.begin_I2C()) {
    Serial.println("ERROR: BNO08X_NOT_FOUND");
    while (1) {}
  }

  setReports();
  Serial.println("INFO: BNO08X_READY");
}

void updateIMUFast() {
  if (bno08x.wasReset()) {
    setReports();
  }

  while (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      quaternionToEuler(
        sensorValue.un.gameRotationVector.i,
        sensorValue.un.gameRotationVector.j,
        sensorValue.un.gameRotationVector.k,
        sensorValue.un.gameRotationVector.real,
        roll,
        pitch,
        yaw
      );
    }
  }
}

// =========================
// GNSS
// =========================
void setupGNSS() {
  Serial1.begin(9600);

  while (!gnss.begin()) {
    Serial.println("ERROR: GNSS_NOT_FOUND");
    delay(100);
  }

  gnss.enablePower();
  gnss.setGnss(eGPS_BeiDou_GLONASS);

  Serial.println("INFO: GNSS_READY");
}

void readGNSSOnce() {
  sLonLat_t lat = gnss.getLat();
  sLonLat_t lon = gnss.getLon();

  latitude  = lat.latitudeDegree;
  longitude = lon.lonitudeDegree;
  speed     = gnss.getSog();
  course    = gnss.getCog();
  altitude  = gnss.getAlt();
  sats      = gnss.getNumSatUsed();
}

// =========================
// Sensorlesing før sending
// =========================
void readSensorsForStatus() {
  updateIMUFast();

  // Vannsensoren er konstant på, så vi leser bare analogsignalet.
  waterValue = analogRead(WATER_SIGNAL_PIN);

  //readGNSSOnce();
}

// =========================
// Motor / servo
// =========================
void stopPropulsion() {
  escA_us = ESC_NEUTRAL_US;
  escB_us = ESC_NEUTRAL_US;
  servoA_us = SERVO_CENTER_US;
  servoB_us = SERVO_CENTER_US;

  escA.writeMicroseconds(escA_us);
  escB.writeMicroseconds(escB_us);
  servoA.writeMicroseconds(servoA_us);
  servoB.writeMicroseconds(servoB_us);
}

void updatePropulsionFromControl() {
  int mA = constrain((int)lastMotorA, 0, 100);
  int mB = constrain((int)lastMotorB, 0, 100);
  int steer = constrain((int)lastSteer, -100, 100);

  if (mA <= CONTROL_DEADBAND) mA = 0;
  if (mB <= CONTROL_DEADBAND) mB = 0;
  if (abs(steer) <= CONTROL_DEADBAND) steer = 0;

  escA_us = map(mA, 0, 100, ESC_NEUTRAL_US, ESC_MAX_US);
  escB_us = map(mB, 0, 100, ESC_NEUTRAL_US, ESC_MAX_US);

  servoA_us = map(steer, -100, 100, SERVO_MIN_US, SERVO_MAX_US);
  servoB_us = map(steer, -100, 100, SERVO_MIN_US, SERVO_MAX_US);

  escA.writeMicroseconds(escA_us);
  escB.writeMicroseconds(escB_us);
  servoA.writeMicroseconds(servoA_us);
  servoB.writeMicroseconds(servoB_us);
}

// =========================
// Kontrollpakke
// Format:
// [START][GROUP][NODE_BASE][TYPE_CONTROL]
// [dest][seq][mA][mB][steer][sx][sy][gear][flags]
// =========================
bool parseControlPacket(uint8_t *buf, int len) {
  int idx = 4;

  uint8_t dest, seq, flags;
  int8_t mA, mB, steer, sx, sy, gear;

  if (!readU8(buf, len, idx, dest)) return false;
  if (!readU8(buf, len, idx, seq)) return false;

  if (!readI8(buf, len, idx, mA)) return false;
  if (!readI8(buf, len, idx, mB)) return false;
  if (!readI8(buf, len, idx, steer)) return false;
  if (!readI8(buf, len, idx, sx)) return false;
  if (!readI8(buf, len, idx, sy)) return false;
  if (!readI8(buf, len, idx, gear)) return false;

  if (!readU8(buf, len, idx, flags)) return false;

  if (dest != NODE_BOAT) return false;

  lastSeq = seq;

  lastMotorA = constrain(mA, 0, 100);
  lastMotorB = constrain(mB, 0, 100);
  lastSteer  = constrain(steer, -100, 100);
  lastSX     = constrain(sx, -100, 100);
  lastSY     = constrain(sy, -100, 100);
  lastGear   = constrain(gear, 0, 100);
  lastFlags  = flags;

  lastThrottle = constrain(((int)lastMotorA + (int)lastMotorB) / 2, -100, 100);
  lastRudder = lastSteer;

  lastControlReceived = millis();
  failsafeActive = false;

  updatePropulsionFromControl();

  return true;
}

// =========================
// LoRa mottak
// =========================
void handleReceive() {
  int packetSize = LoRa.parsePacket();
  if (!packetSize) return;

  uint8_t buf[64];
  int len = 0;

  while (LoRa.available() && len < 64) {
    buf[len++] = (uint8_t)LoRa.read();
  }

  while (LoRa.available()) {
    LoRa.read();
  }

  if (len < 4) return;
  if (buf[0] != START_BYTE) return;
  if (buf[1] != GROUP_ID) return;

  uint8_t src  = buf[2];
  uint8_t type = buf[3];

  if (src == NODE_BASE && type == TYPE_CONTROL) {
    parseControlPacket(buf, len);
  }

  LoRa.receive();
}

// =========================
// Send status
// Viktig: kort TX-vindu.
// Bytter til TX-frekvens, sender, rett tilbake til RX-frekvens.
// =========================
void sendBoatStatusPacket() {
  Serial.print("TX STATUS millis=");
  Serial.println(millis());
  uint8_t mode = failsafeActive ? 2 : 1;
  uint16_t batteryMv = 0;

  float yaw360 = normalize360(yaw);

  int16_t headingDeg10 = clampI16((long)(yaw360 * 10.0f));
  int8_t motor = lastThrottle;
  int8_t rudder = lastRudder;

  int32_t lat_i = (int32_t)(latitude * 10000000.0);
  int32_t lon_i = (int32_t)(longitude * 10000000.0);

  int16_t alt_i = clampI16((long)altitude);
  int16_t water_i = clampI16(waterValue);

  uint16_t speedCmS = clampU16((long)(speed * 100.0f));
  uint16_t courseDeg10 = clampU16((long)(normalize360(course) * 10.0f));

  int16_t rollDeg10  = clampI16((long)(roll * 10.0f));
  int16_t pitchDeg10 = clampI16((long)(pitch * 10.0f));
  int16_t yawDeg10   = clampI16((long)(yaw360 * 10.0f));

  LoRa.idle();
  LoRa.setFrequency(LORA_TX_FREQ);

  LoRa.beginPacket();

  LoRa.write(START_BYTE);
  LoRa.write(GROUP_ID);
  LoRa.write(NODE_BOAT);
  LoRa.write(TYPE_BOAT_STATUS);

  LoRa.write(lastSeq);
  LoRa.write(mode);
  writeU16(batteryMv);
  writeI16(headingDeg10);
  LoRa.write((uint8_t)motor);
  LoRa.write((uint8_t)rudder);
  writeI32(lat_i);
  writeI32(lon_i);
  writeI16(alt_i);

  writeI16(water_i);
  writeU16(speedCmS);
  writeU16(courseDeg10);
  LoRa.write(sats);
  writeI16(rollDeg10);
  writeI16(pitchDeg10);
  writeI16(yawDeg10);

  LoRa.endPacket();

  LoRa.setFrequency(LORA_RX_FREQ);
  LoRa.receive();
}

// =========================
// Status-sending
// =========================
void updateStatusSending() {
  unsigned long now = millis();

  // Ikke send hvis det er mindre enn 5 sekunder siden forrige forsøk/sending
  if (now - lastStatusSend < STATUS_SEND_INTERVAL_MS) {
    return;
  }

  // Send bare hvis båten nettopp har mottatt styringsdata
  if (lastControlReceived == 0 ||
      now - lastControlReceived > TX_ALLOWED_AFTER_CONTROL_MS) {
    return;
  }

  // Reserver tidsluken FØR sensorlesing/sending.
  // Da kan ikke funksjonen spamme sending hvis noe tar tid eller feiler.
  Serial.println("pass1");
  readSensorsForStatus();
  Serial.println("done sensor");
  // Etter sensorlesing: sjekk igjen at styringsdata fortsatt er fersk
  lastStatusSend = millis();
 /* if (millis() - lastControlReceived > TX_ALLOWED_AFTER_CONTROL_MS) {
    return;
  }*/

  sendBoatStatusPacket();
  lastStatusSend = millis();
}

// =========================
// Failsafe
// =========================
void updateFailsafe() {
  unsigned long now = millis();

  if (lastControlReceived == 0 || now - lastControlReceived > CONTROL_TIMEOUT_MS) {
    if (!failsafeActive) {
      failsafeActive = true;
      lastMotorA = 0;
      lastMotorB = 0;
      lastSteer = 0;
      lastSX = 0;
      lastSY = 0;
      lastGear = 0;
      lastThrottle = 0;
      lastRudder = 0;
      lastFlags = 0;
      stopPropulsion();
    }
  }
}

// =========================
// Debug
// =========================
void printDebugStatus() {
  static unsigned long lastPrint = 0;
  unsigned long now = millis();

  if (now - lastPrint < 75) return;
  lastPrint = now;

  Serial.print("CTRL age=");
  if (lastControlReceived == 0) Serial.print("aldri");
  else Serial.print(now - lastControlReceived);

  Serial.print(" ms | mA=");
  Serial.print(lastMotorA);
  Serial.print(" mB=");
  Serial.print(lastMotorB);
  Serial.print(" steer=");
  Serial.print(lastSteer);
  Serial.print(" water=");
  Serial.print(waterValue);
  Serial.print(" sats=");
  Serial.print(sats);
  Serial.print(" yaw=");
  Serial.print(yaw);
  Serial.print(" failsafe=");
  Serial.println(failsafeActive ? "JA" : "NEI");
}

// =========================
// Setup
// =========================
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println("INFO: STARTING BOAT NODE");

  // Vannsensoren er koblet konstant til strøm.
  // Derfor trengs ingen WATER_POWER_PIN her.
  pinMode(WATER_SIGNAL_PIN, INPUT);

  escA.attach(ESC_A_PIN, 1000, 2000);
  escB.attach(ESC_B_PIN, 1000, 2000);
  servoA.attach(SERVO_A_PIN, 1000, 2000);
  servoB.attach(SERVO_B_PIN, 1000, 2000);

  stopPropulsion();
  delay(1000);

  setupBNO085();
  setupGNSS();

  LoRa.setPins(LORA_SS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_RX_FREQ)) {
    Serial.println("ERROR: LoRa start feilet!");
    while (1) {}
  }

  LoRa.setSyncWord(0xA7);
  LoRa.setSpreadingFactor(7);
  LoRa.setSignalBandwidth(125E3);
  LoRa.setCodingRate4(5);
  LoRa.enableCrc();
  LoRa.setTxPower(2);

  LoRa.receive();

  Serial.println("INFO: BOAT READY");
  Serial.println("RX: 868.000 MHz");
  Serial.println("TX: 869.525 MHz");
}

// =========================
// Loop
// =========================
void loop() {
  handleReceive();

  updateIMUFast();
  updateGNSS_nonBlockingStyle();
  updateFailsafe();

  handleReceive();

  updateStatusSending();

  handleReceive();

  printDebugStatus();
}