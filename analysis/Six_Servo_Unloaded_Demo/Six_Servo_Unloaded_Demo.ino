// Six SER0046 unloaded synchronized motion demonstration.
// Uno R3: same signal pins as Stewart_Platform_Uno. Do NOT attach rods or platform.
// Upload with external servo power OFF. Serial Monitor: 115200 baud, New Line.
// CENTER attaches one servo at a time. DEMO performs one small, slow cycle.
// OFF stops pulses immediately; switch external PSU OFF if anything is wrong.
#include <Servo.h>
#include <string.h>
#include <ctype.h>

const byte N = 6;
const byte pins[N] = {9, 3, 5, 11, 6, 10};
const int CENTER_US = 1500;
const int AMPLITUDE = 60;
const int STEP_US = 4;
const unsigned long STEP_MS = 100;
const unsigned long CENTER_MS = 1000;
const unsigned long DWELL_MS = 400;
Servo motor[N];

enum State { DISABLED, CENTERING, READY, DEMO };
State state = DISABLED;
byte nextServo = 0;
byte segment = 0;
const int targets[] = {CENTER_US + AMPLITUDE, CENTER_US - AMPLITUDE, CENTER_US};
int pulse = CENTER_US;
unsigned long last = 0;
bool dwell = false;
char line[24];
byte used = 0;
bool overflow = false;

void off() {
  for (byte i = 0; i < N; ++i) {
    if (motor[i].attached()) motor[i].detach();
    digitalWrite(pins[i], LOW);
    pinMode(pins[i], OUTPUT);
  }
  state = DISABLED;
  nextServo = 0;
  dwell = false;
}

void allWrite(int us) {
  for (byte i = 0; i < N; ++i) motor[i].writeMicroseconds(us);
}

void help() {
  Serial.println(F("CENTER | DEMO | OFF | STATUS | HELP"));
  Serial.println(F("Rods/platform OFF. Clear horns. PSU OFF during upload."));
}

void command(const char *s) {
  if (!strcmp(s, "OFF")) {
    off();
    Serial.println(F("Pulses OFF. Disable PSU to remove power."));
  } else if (!strcmp(s, "HELP")) {
    help();
  } else if (!strcmp(s, "STATUS")) {
    switch (state) {
      case DISABLED: Serial.println(F("OFF")); break;
      case CENTERING: Serial.println(F("CENTERING")); break;
      case READY: Serial.println(F("READY, all centered")); break;
      case DEMO: Serial.println(F("DEMO running")); break;
    }
  } else if (!strcmp(s, "CENTER")) {
    if (state != DISABLED) {
      Serial.println(F("Send OFF first."));
      return;
    }
    nextServo = 0;
    pulse = CENTER_US;
    last = millis() - CENTER_MS;
    state = CENTERING;
    Serial.println(F("Centering one servo per second..."));
  } else if (!strcmp(s, "DEMO")) {
    if (state != READY) {
      Serial.println(F("CENTER first, wait until READY."));
      return;
    }
    segment = 0;
    pulse = CENTER_US;
    last = millis();
    dwell = false;
    state = DEMO;
    Serial.println(F("Moving all six: 1500 -> 1560 -> 1440 -> 1500 us."));
  } else {
    Serial.println(F("Unknown command. Type HELP."));
  }
}

void setup() {
  off();
  Serial.begin(115200);
  Serial.println(F("Six-servo unloaded demo | outputs OFF"));
  help();
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (overflow) Serial.println(F("Line too long; ignored."));
      else if (used) {
        line[used] = '\0';
        command(line);
      }
      used = 0;
      overflow = false;
    } else if (!overflow) {
      if (used < sizeof(line) - 1) line[used++] = toupper((unsigned char)c);
      else overflow = true;
    }
  }

  unsigned long now = millis();
  if (state == CENTERING && now - last >= CENTER_MS) {
    last = now;
    if (nextServo == N) {
      state = READY;
      Serial.println(F("READY: all centered. Send DEMO."));
    } else {
      byte i = nextServo++;
      motor[i].writeMicroseconds(CENTER_US);
      motor[i].attach(pins[i], 500, 2500);
      motor[i].writeMicroseconds(CENTER_US);
      Serial.print(F("Centered S")); Serial.println(i + 1);
    }
  } else if (state == DEMO) {
    if (dwell) {
      if (now - last < DWELL_MS) return;
      last = now;
      dwell = false;
      if (++segment >= sizeof(targets) / sizeof(targets[0])) {
        state = READY;
        Serial.println(F("DONE, all holding center. DEMO to repeat or OFF."));
      }
    } else if (now - last >= STEP_MS) {
      last = now;
      int target = targets[segment];
      if (pulse < target) pulse = min(pulse + STEP_US, target);
      else if (pulse > target) pulse = max(pulse - STEP_US, target);
      allWrite(pulse);
      if (pulse == target) dwell = true;
    }
  }
}
