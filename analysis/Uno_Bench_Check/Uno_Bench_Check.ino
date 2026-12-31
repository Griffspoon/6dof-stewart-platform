// Stewart platform | electrical checkout only | Arduino Uno R3 (ATmega328P)
// Remove ALL rods and clear horns before enabling the external servo supply.
// Use current Arduino AVR Boards + Arduino Servo. Serial Monitor: 115200 baud.
// 1..6 = select & center one, + or - = brief jog, C = center all, X = pulses off.
// X is NOT a power disconnect. Switch off the servo supply before rewiring.
#include <Wire.h>
#include <Servo.h>

const uint8_t pins[6] = {9, 3, 5, 11, 6, 10};  // S1..S6 in MATLAB order
const uint8_t imu = 0x68;
const int centerUs = 1500;
Servo motor[6];
int selected = -1;
bool ready = false, jogging = false;
unsigned long lastSample = 0, lastReport = 0, jogStart = 0;

void silence() {
  for (uint8_t i = 0; i < 6; ++i) {
    if (motor[i].attached()) motor[i].detach();
    digitalWrite(pins[i], LOW);
    pinMode(pins[i], OUTPUT);
  }
  selected = -1;
  jogging = false;
}

void fault() {
  silence();
  ready = false;
  Serial.println(F("IMU FAIL. Switch servo power OFF. Check 0x68, wiring and reset."));
}

bool readBlock(uint8_t reg, uint8_t *dst, uint8_t n) {
  Wire.beginTransmission(imu);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imu, n) != n) return false;
  for (uint8_t j = 0; j < n; ++j) dst[j] = Wire.read();
  return !Wire.getWireTimeoutFlag();
}

bool writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(imu);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0 && !Wire.getWireTimeoutFlag();
}

int16_t signedWord(const uint8_t *d) {
  return (int16_t)(((uint16_t)d[0] << 8) | d[1]);
}

bool sample(bool report) {
  uint8_t data[14];
  if (!readBlock(0x3B, data, 14)) return false;
  bool allZero = true, allOnes = true;
  for (uint8_t i = 0; i < 14; ++i) {
    if (data[i] != 0) allZero = false;
    if (data[i] != 255) allOnes = false;
  }
  if (allZero || allOnes) return false;
  if (report) {
    Serial.print(F("A[g] XYZ"));
    for (uint8_t k = 0; k < 6; k += 2) {
      Serial.print(' ');
      Serial.print(signedWord(data + k) / 16384.0, 2);
    }
    Serial.print(F("  G[deg/s] XYZ"));
    for (uint8_t k = 8; k < 14; k += 2) {
      Serial.print(' ');
      Serial.print(signedWord(data + k) / 131.0, 1);
    }
    Serial.println();
  }
  return true;
}

void setup() {
  silence();
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(100000UL);
  Wire.setWireTimeout(25000UL, true);
  delay(150);
  uint8_t who = 0;
  if (!readBlock(0x75, &who, 1) || who != 0x68 ||
      !writeReg(0x6B, 0x01) || !writeReg(0x6C, 0) ||
      !writeReg(0x1B, 0) || !writeReg(0x1C, 0)) {
    fault();
    return;
  }
  delay(150);
  if (!sample(true)) { fault(); return; }
  ready = true;
  Serial.println(F("IMU OK 0x68. Rods OFF. 1-6 select, +/- jog, C all center, X pulses off."));
}

void centerMotor(uint8_t i) {
  // Set pulse before re-attaching so a prior jog cannot replay on selection.
  motor[i].writeMicroseconds(centerUs);
  motor[i].attach(pins[i]);
  motor[i].writeMicroseconds(centerUs);
}

void loop() {
  if (!ready) return;
  unsigned long now = millis();
  if (jogging && now - jogStart >= 800UL) {
    motor[selected].writeMicroseconds(centerUs);
    jogging = false;
    Serial.println(F("Center 1500 us"));
  }
  if (now - lastSample >= 100UL) {
    lastSample = now;
    bool report = now - lastReport >= 1000UL;
    if (report) lastReport = now;
    if (!sample(report)) { fault(); return; }
  }
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'x' || c == 'X') {
    silence();
    Serial.println(F("Pulses OFF. Switch off external power."));
  } else if (c >= '1' && c <= '6') {
    silence();
    selected = c - '1';
    centerMotor(selected);
    Serial.print(F("1500 us on S")); Serial.println(c);
  } else if (c == 'c' || c == 'C') {
    silence();
    for (uint8_t i = 0; i < 6; ++i) centerMotor(i);
    Serial.println(F("S1-S6 at 1500 us"));
  } else if ((c == '+' || c == '-') && selected >= 0 && !jogging) {
    int us = centerUs + (c == '+' ? 40 : -40);
    motor[selected].writeMicroseconds(us);
    jogStart = millis();
    jogging = true;
    Serial.print(F("Jog us ")); Serial.println(us);
  }
}
