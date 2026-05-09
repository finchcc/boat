//// KODE SOM LIGGER PÅ BÅTEN 24.04.26
//// LoRa + vannsensor + BNO085 + GNSS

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
// Motorer / Azimut
// =========================
// ESC-er
const int ESC_A_PIN = 6;   // motor/ESC A
const int ESC_B_PIN = 7;   // motor/ESC B

// Servoer for azimut
const int SERVO_A_PIN = 4; // azimut servo A
const int SERVO_B_PIN = 3; // azimut servo B

Servo escA;
Servo escB;
Servo servoA;
Servo servoB;

// ESC-signal
// 1500 = stopp/nøytral, 2000 = full fremover.
// Negative kontrollerverdier ignoreres, altså revers = stopp.
const int ESC_NEUTRAL_US = 1500;
const int ESC_MAX_US     = 2000;

// Start eventuelt lavere for testing, f.eks. 1650.
// Når alt fungerer kan denne settes til 2000.
int ESC_MAX_SPEED_US = 2000;

// Servo-signal
// 1500 = midtstilling / stopp for kontinuerlig servo
// 1000 = maks ene vei, 2000 = maks andre vei
const int SERVO_CENTER_US = 1500;
const int SERVO_MIN_US    = 1000;
const int SERVO_MAX_US    = 2000;
const int SERVO_RANGE_US  = 500;

// Dersom servo B går motsatt vei, sett denne til true.
bool SERVO_B_REVERSED = false;

// Litt dødsone rundt 0 for å unngå små jitterverdier
const int CONTROL_DEADBAND = 3;

// Sist skrevne signaler, nyttig for debug/status
int escA_us = ESC_NEUTRAL_US;
int escB_us = ESC_NEUTRAL_US;
int servoA_us = SERVO_CENTER_US;
int servoB_us = SERVO_CENTER_US;

// =========================
// Water sensor
// =========================
const int WATER_POWER_PIN  = 31;   // strøm til sensor
const int WATER_SIGNAL_PIN = A15;  // analogt signal

// Ikke-blokkerende vannlesing
const unsigned long WATER_READ_INTERVAL_MS = 1000;
const unsigned long WATER_SETTLE_MS = 50;

int waterValue = 1023;
unsigned long lastWaterReadStart = 0;
unsigned long waterPowerOnTime = 0;
bool waterReadActive = false;

// =========================
// BNO085 IMU
// =========================
#define BNO08X_RESET -1

Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

float roll  = 0.0f;
float pitch = 0.0f;
float yaw   = 0.0f;

float qx = 0.0f;
float qy = 0.0f;
float qz = 0.0f;
float qw = 1.0f;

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

unsigned long lastGNSSstep = 0;
const unsigned long GNSS_STEP_MS = 250;  // ett GNSS-kall hvert 250 ms

enum GnssStep {
  GNSS_READ_LAT,
  GNSS_READ_LON,
  GNSS_READ_SOG,
  GNSS_READ_COG,
  GNSS_READ_ALT,
  GNSS_READ_SATS
};

GnssStep gnssStep = GNSS_READ_LAT;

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
// Lagring av siste kontroll fra base
// =========================
uint8_t lastSeq = 0;

// Råverdier som faktisk sendes fra basestasjon
int8_t lastMotorA = 0;
int8_t lastMotorB = 0;
int8_t lastSteer  = 0;
int8_t lastSX     = 0;
int8_t lastSY     = 0;
int8_t lastGear   = 0;

uint8_t lastFlags = 0;

// Avledede verdier, nyttig for eksisterende statuspakke/motorlogikk
int8_t lastThrottle = 0;
int8_t lastRudder   = 0;

unsigned long lastControlReceived = 0;

// =========================
// Sending
// =========================
unsigned long lastStatusSend = 0;
const unsigned long STATUS_SEND_INTERVAL_MS = 5000;

// =========================
// Debug
// =========================
unsigned long lastDebugPrint = 0;
const unsigned long DEBUG_PRINT_INTERVAL_MS = 10000;


///FAILSAFE
const unsigned long CONTROL_TIMEOUT_MS = 5000;
bool failsafeActive = false;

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

int16_t clampInt16(long value) {
  if (value > 32767) return 32767;
  if (value < -32768) return -32768;
  return (int16_t)value;
}

uint16_t clampUInt16(long value) {
  if (value > 65535) return 65535;
  if (value < 0) return 0;
  return (uint16_t)value;
}

float normalize360(float angle) {
  while (angle < 0.0f) angle += 360.0f;
  while (angle >= 360.0f) angle -= 360.0f;
  return angle;
}

// =========================
// Quaternion til Euler
// =========================
void quaternionToEuler(float x, float y, float z, float w,
                       float &rollDeg, float &pitchDeg, float &yawDeg) {
  float sinr_cosp = 2.0f * (w * x + y * z);
  float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  rollDeg = atan2(sinr_cosp, cosr_cosp) * 180.0f / PI;

  float sinp = 2.0f * (w * y - z * x);
  if (fabs(sinp) >= 1.0f) {
    pitchDeg = copysign(90.0f, sinp);
  } else {
    pitchDeg = asin(sinp) * 180.0f / PI;
  }

  float siny_cosp = 2.0f * (w * z + x * y);
  float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  yawDeg = atan2(siny_cosp, cosy_cosp) * 180.0f / PI;
}

// =========================
// BNO085 setup
// =========================
void setReports() {
  // 5000 us = 200 Hz internt fra IMU.
  // Loopen leser så ofte den klarer.
  if (!bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 10000)) {
    Serial.println("ERROR: GAME_ROTATION_VECTOR");
  }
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

// =========================
// GNSS setup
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

// =========================
// Oppdater IMU raskest mulig
// =========================
void updateIMU() {
  if (bno08x.wasReset()) {
    Serial.println("INFO: BNO08X_RESET");
    setReports();
  }

  while (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      qx = sensorValue.un.gameRotationVector.i;
      qy = sensorValue.un.gameRotationVector.j;
      qz = sensorValue.un.gameRotationVector.k;
      qw = sensorValue.un.gameRotationVector.real;

      quaternionToEuler(qx, qy, qz, qw, roll, pitch, yaw);
    }
  }
}

// =========================
// Oppdater GNSS uten å hente alt på en gang
// =========================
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
// Ikke-blokkerende vannsensor
// Starter lesing, venter 50 ms uten delay,
// leser analogverdi, og skrur av sensoren.
// =========================
void updateWaterSensor() {
  unsigned long now = millis();

  if (!waterReadActive && now - lastWaterReadStart >= WATER_READ_INTERVAL_MS) {
    lastWaterReadStart = now;
    waterPowerOnTime = now;
    waterReadActive = true;

    digitalWrite(WATER_POWER_PIN, HIGH);
  }

  if (waterReadActive && now - waterPowerOnTime >= WATER_SETTLE_MS) {
    waterValue = analogRead(WATER_SIGNAL_PIN);

    digitalWrite(WATER_POWER_PIN, LOW);
    waterReadActive = false;
  }
}

// =========================
// Send båtstatus til base
//
// Beholder starten av gammel pakke, men fyller inn ekte data.
// I tillegg legges ekstra IMU/GNSS-data bakerst.
//
// Format:
// [START][GROUP][NODE_BOAT][TYPE_BOAT_STATUS]
// [seq][mode][batteryMv u16][headingDeg10 i16][motor i8][rudder i8]
// [lat i32][lon i32][alt i16][water i16]
// [speedCmS u16][courseDeg10 u16][sats u8]
// [rollDeg10 i16][pitchDeg10 i16][yawDeg10 i16]
// =========================
void sendBoatStatusPacket() {
  uint8_t mode = 1;

  // Dummy til dere legger inn ekte batterimåling
  uint16_t batteryMv = 0;

  // Heading/yaw i tideler av en grad.
  // Eksempel: 123.4 grader sendes som 1234.
  float yaw360 = normalize360(yaw);
  int16_t headingDeg10 = clampInt16((long)(yaw360 * 10.0f));

  int8_t motor = lastThrottle;
  int8_t rudder = lastRudder;

  // Lat/lon sendes som grader * 1 000 000
  // Eksempel: 59.123456 sendes som 59123456
  int32_t lat_i = (int32_t)(latitude * 1000000.0);
  int32_t lon_i = (int32_t)(longitude * 1000000.0);

  // Høyde i meter
  int16_t alt_i = clampInt16((long)altitude);

  int16_t water_i = (int16_t)waterValue;

  // Ekstra data
  uint16_t speedCmS = clampUInt16((long)(speed * 100.0f));
  uint16_t courseDeg10 = clampUInt16((long)(normalize360(course) * 10.0f));

  int16_t rollDeg10  = clampInt16((long)(roll * 10.0f));
  int16_t pitchDeg10 = clampInt16((long)(pitch * 10.0f));
  int16_t yawDeg10   = clampInt16((long)(yaw360 * 10.0f));

  delay(random(10, 50));
  LoRa.beginPacket();

  LoRa.write(START_BYTE);
  LoRa.write(GROUP_ID);
  LoRa.write(NODE_BOAT);
  LoRa.write(TYPE_BOAT_STATUS);

  LoRa.write(lastSeq);
  LoRa.write(mode);
  LoRa.write((uint8_t*)&batteryMv, sizeof(batteryMv));
  LoRa.write((uint8_t*)&headingDeg10, sizeof(headingDeg10));
  LoRa.write((uint8_t)motor);
  LoRa.write((uint8_t)rudder);
  LoRa.write((uint8_t*)&lat_i, sizeof(lat_i));
  LoRa.write((uint8_t*)&lon_i, sizeof(lon_i));
  LoRa.write((uint8_t*)&alt_i, sizeof(alt_i));
  LoRa.write((uint8_t*)&water_i, sizeof(water_i));

  // Nye felt bakerst
  LoRa.write((uint8_t*)&speedCmS, sizeof(speedCmS));
  LoRa.write((uint8_t*)&courseDeg10, sizeof(courseDeg10));
  LoRa.write(sats);
  LoRa.write((uint8_t*)&rollDeg10, sizeof(rollDeg10));
  LoRa.write((uint8_t*)&pitchDeg10, sizeof(pitchDeg10));
  LoRa.write((uint8_t*)&yawDeg10, sizeof(yawDeg10));

  LoRa.endPacket(false);

  // Viktig: rett tilbake til RX-modus
  LoRa.receive();
}

// =========================
// Parse kontrollpakke fra oppdatert basestasjon
//
// Format:
// [START][GROUP][NODE_BASE][TYPE_CONTROL]
// [dest][seq][mA][mB][steer][sx][sy][gear][flags]
//
// Alle kontrollfelt er int8_t:
// mA, mB, steer, sx, sy, gear
// =========================
bool parseControlPacket(uint8_t *buf, int len, int rssi, float snr) {
  int idx = 4;

  uint8_t dest;
  uint8_t seq;

  int8_t motorA;
  int8_t motorB;
  int8_t steer;
  int8_t sx;
  int8_t sy;
  int8_t gear;

  uint8_t flags;

  if (!readUInt8(buf, len, idx, dest)) return false;
  if (!readUInt8(buf, len, idx, seq)) return false;

  if (!readInt8(buf, len, idx, motorA)) return false;
  if (!readInt8(buf, len, idx, motorB)) return false;
  if (!readInt8(buf, len, idx, steer)) return false;
  if (!readInt8(buf, len, idx, sx)) return false;
  if (!readInt8(buf, len, idx, sy)) return false;
  if (!readInt8(buf, len, idx, gear)) return false;

  if (!readUInt8(buf, len, idx, flags)) return false;

  if (dest != NODE_BOAT) {
    Serial.print("Kontrollpakke ignorert, feil destinasjon: ");
    Serial.println(dest);
    return false;
  }

  // Sikkerhet: begrens verdier
  motorA = constrain(motorA, 0, 100);
  motorB = constrain(motorB, 0, 100);
  steer  = constrain(steer,  -100, 100);
  sx     = constrain(sx,     -100, 100);
  sy     = constrain(sy,     -100, 100);
  gear   = constrain(gear,   -100, 100);

  lastSeq = seq;

  // Lagre rådata fra basestasjon
  lastMotorA = motorA;
  lastMotorB = motorB;
  lastSteer  = steer;
  lastSX     = sx;
  lastSY     = sy;
  lastGear   = gear;

  lastFlags = flags;

  // Avledede verdier for eksisterende kode/status
  lastThrottle = constrain(((int)lastMotorA + (int)lastMotorB) / 2, -100, 100);
  lastRudder   = lastSteer;

  lastControlReceived = millis();
/*må kommenteres ut i praktisk bruk*/
  Serial.println("===== CONTROL FROM BASE =====");
  Serial.print("Seq      : "); Serial.println(lastSeq);

  Serial.print("Motor A  : "); Serial.println(lastMotorA);
  Serial.print("Motor B  : "); Serial.println(lastMotorB);
  Serial.print("Steer    : "); Serial.println(lastSteer);
  Serial.print("SX       : "); Serial.println(lastSX);
  Serial.print("SY       : "); Serial.println(lastSY);
  Serial.print("Gear     : "); Serial.println(lastGear);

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
/*
  if (buf[0] != START_BYTE) {
    Serial.println("Feil START_BYTE.");
    LoRa.receive();
    return;
  }*/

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
      LoRa.receive();
    }
  } else {
    Serial.print("Ukjent eller irrelevant pakke. Src=");
    Serial.print(src);
    Serial.print(" Type=0x");
    Serial.println(type, HEX);
    LoRa.receive();
  }

  LoRa.receive();
}

// =========================
// Debug print
// =========================
void printDebugStatus() {
  unsigned long now = millis();

  if (now - lastDebugPrint < DEBUG_PRINT_INTERVAL_MS) return;
  lastDebugPrint = now;

  Serial.print("CTRL age: ");
  if (lastControlReceived == 0) {
    Serial.print("aldri");
  } else {
    Serial.print(now - lastControlReceived);
    Serial.print(" ms");
  }

  Serial.print(" | mA=");
  Serial.print(lastMotorA);

  Serial.print(" mB=");
  Serial.print(lastMotorB);

  Serial.print(" steer=");
  Serial.print(lastSteer);

  Serial.print(" sx=");
  Serial.print(lastSX);

  Serial.print(" sy=");
  Serial.print(lastSY);

  Serial.print(" gear=");
  Serial.print(lastGear);

  Serial.print(" throttle=");
  Serial.print(lastThrottle);

  Serial.print(" rudder=");
  Serial.println(lastRudder);

    Serial.print(" | escA_us=");
  Serial.print(escA_us);

  Serial.print(" escB_us=");
  Serial.print(escB_us);

  Serial.print(" servoA_us=");
  Serial.print(servoA_us);

  Serial.print(" servoB_us=");
  Serial.println(servoB_us);
}

// =========================
// Motor-/servohjelp
// =========================
// =========================
// Motor-/servohjelp
// =========================
////// feil her!!
int motorCommandToEscUs(int8_t motorCmd) {
  // Kontroller: -100..100
  // ESC: 1500 = stopp, 2000 = maks fremover
  // Negative verdier skal IKKE gi revers, de blir stopp.

  int cmd = constrain((int)motorCmd, -100, 100);

  if (cmd <= CONTROL_DEADBAND) {
    return ESC_NEUTRAL_US;
  }

  cmd = constrain(cmd, 0, 100);

  long us = ESC_NEUTRAL_US + ((long)cmd * (ESC_MAX_SPEED_US - ESC_NEUTRAL_US)) / 100;

  return constrain((int)us, ESC_NEUTRAL_US, ESC_MAX_US);
}

int steerCommandToServoUs(int8_t steerCmd, bool reversed) {
  // Kontroller: -100..100
  // Servo: 1000..2000, med 1500 som midt/stopp

  int steer = constrain((int)steerCmd, -100, 100);

  if (abs(steer) <= CONTROL_DEADBAND) {
    return SERVO_CENTER_US;
  }

  if (reversed) steer = -steer;

  long us = SERVO_CENTER_US + ((long)steer * SERVO_RANGE_US) / 100;

  return constrain((int)us, SERVO_MIN_US, SERVO_MAX_US);
}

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

void setupPropulsion() {
  //escA.attach(ESC_A_PIN, 1000, 2000);
  //escB.attach(ESC_B_PIN, 1000, 2000);
  //servoA.attach(SERVO_A_PIN, 1000, 2000);
  //servoB.attach(SERVO_B_PIN, 1000, 2000);

  // Viktig: gi ESC-ene nøytral/stopp ved oppstart
  stopPropulsion();

  Serial.println("INFO: ESC/servo neutral - arming");
  delay(3000);

  stopPropulsion();
  Serial.println("INFO: PROPULSION_READY");
}

void updatePropulsionFromControl() {
  escA_us = map(lastMotorA, 0, 100, 1500, 2000);
  escB_us = map(lastMotorB, 0, 100, 1500, 2000);

  servoA_us = map(lastSteer, -100, 100, 1000, 2000);
  servoB_us = map(lastSteer, -100, 100, 1000, 2000);

  escA.writeMicroseconds(escA_us);
  escB.writeMicroseconds(escB_us);
  servoA.writeMicroseconds(servoA_us);
  servoB.writeMicroseconds(servoB_us);

  Serial.print("WRITE: mA=");
  Serial.print(lastMotorA);
  Serial.print(" escA=");
  Serial.print(escA_us);

  Serial.print(" | mB=");
  Serial.print(lastMotorB);
  Serial.print(" escB=");
  Serial.print(escB_us);

  Serial.print(" | steer=");
  Serial.print(lastSteer);
  Serial.print(" servoA=");
  Serial.print(servoA_us);
  Serial.print(" servoB=");
  Serial.println(servoB_us);
}

// =========================
// Setup
// =========================
void setup() {
  Serial.begin(115200);
  delay(300);

  Serial.println("INFO: STARTING BOAT NODE");

  pinMode(WATER_POWER_PIN, OUTPUT);
  digitalWrite(WATER_POWER_PIN, LOW);

    // Motorer og azimut-servoer
  escA.attach(ESC_A_PIN, 1000, 2000);
  escB.attach(ESC_B_PIN, 1000, 2000);
  servoA.attach(SERVO_A_PIN, 1000, 2000);
  servoB.attach(SERVO_B_PIN, 1000, 2000);
/*
  escA.writeMicroseconds(1500);
  delay(3000); // nøytral/armering

  escA.writeMicroseconds(1600); // sakte frem
  delay(2000);

  escA.writeMicroseconds(1750); // raskere frem
  delay(2000);

  escA.writeMicroseconds(1500); // stopp
  delay(2000);

  escB.writeMicroseconds(1500);
  delay(3000); // nøytral/armering

  escB.writeMicroseconds(1600); // sakte frem
  delay(2000);

  escB.writeMicroseconds(1750); // raskere frem
  delay(2000);

  escB.writeMicroseconds(1500); // stopp
  delay(2000);

  servoA.writeMicroseconds(1000);  // roter venstre
  delay(1000);
  servoA.writeMicroseconds(1500);  // stopp
  delay(500);
  servoA.writeMicroseconds(2000);  // roter høyre
  delay(1000);
  servoA.writeMicroseconds(1500);  // stopp

  servoB.writeMicroseconds(1000);  // roter venstre
  delay(400);
  servoB.writeMicroseconds(1500);  // stopp
  delay(1000);
  servoB.writeMicroseconds(2000);  // roter høyre
  delay(1000);
  servoB.writeMicroseconds(1500);  // stopp
*/
  // Start alltid trygt
  stopPropulsion();

  // Litt tid så ESC-ene får se stopp/min-signal ved oppstart
  delay(1000);

  setupBNO085();
  setupGNSS();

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
  LoRa.setTxPower(2);

  Serial.println("Båt klar. Lytter etter kontroll fra base...");
  LoRa.receive();
}

// =========================
// Loop
// =========================
void loop() {
  unsigned long now = millis();

  // Viktigst: radio først
  handleReceive();

  // Sensorer
  //updateGNSS_nonBlockingStyle();
  //updateWaterSensor();

  // Radio igjen etter sensorer
  //handleReceive();
/*
  // FAILSAFE
  if (lastControlReceived == 0 || (now - lastControlReceived > CONTROL_TIMEOUT_MS)) {
    if (!failsafeActive) {
      Serial.println("!!! FAILSAFE AKTIVERT - STOPPER MOTOR !!!");
      failsafeActive = true;
    }

    lastMotorA = 0;
    lastMotorB = 0;
    lastSteer = 0;
    lastSX = 0;
    lastSY = 0;
    lastGear = 0;

    lastThrottle = 0;
    lastRudder = 0;
    lastFlags = 0;
  } else {
    if (failsafeActive) {
      Serial.println("Failsafe deaktivert - signal tilbake");
      failsafeActive = false;
    }
  }

    // Oppdater ESC-er og azimut-servoer etter at failsafe er vurdert
  
/**/
  // Send status til base
  updatePropulsionFromControl();
  /*if (now - lastStatusSend >= STATUS_SEND_INTERVAL_MS) {
    lastStatusSend = now;
    sendBoatStatusPacket();
  }*/

  handleReceive();

  printDebugStatus();


  delay(20);
}