// ANVIL SUMO match firmware: Arduino Nano, IBT-4 x2, MPU6050, JS200XF, MZ80 x2, QTR1A x4
//
// MOTORS ARE LOCKED OFF until MOTORS_ENABLED is set to true. Before doing that:
//  1. calibrate every sensor using the serial output (115200 baud)
//  2. check IBT-4 direction with the wheels off the ground and MAX_DUTY = 60
//
// Never power the Nano from USB and the buck converter at the same time.
#include <Arduino.h>
#include <Wire.h>
#include "heading_lqr.h"
#include "brain.h"

// ---- Settings -------------------------------------------------------------
const bool MOTORS_ENABLED = false;
const uint8_t MAX_DUTY = 60;           // 0-250. Raise only after the first tests
const uint16_t START_DELAY_MS = 5000;  // check your competition rules
const bool FLIP_LEFT = false, FLIP_RIGHT = false;  // if a wheel runs backwards
const float GYRO_SIGN = 1;             // yaw must read positive turning left
const float BATTERY_V = 11.1;

const uint8_t LEFT_IN1 = 9, LEFT_IN2 = 10, RIGHT_IN1 = 3, RIGHT_IN2 = 11;
const uint8_t BUTTON = 8;              // to GND: press = start, press again = stop
const uint8_t IR_PIN[3] = {2, 4, 7};   // front JS200XF, left MZ80, right MZ80
const bool IR_ACTIVE_LOW[3] = {false, true, true};  // confirm in the serial output
const uint8_t EDGE_PIN[4] = {A0, A1, A2, A3};       // FL, FR, RL, RR
const uint16_t EDGE_THRESHOLD[4] = {500, 500, 500, 500};  // white reads lower

// ---- Motors ---------------------------------------------------------------
void setupPwm() {
  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  // 7.8 kHz fast PWM on timers 1 and 2. Timer 0 (millis) is untouched.
  TCCR1A = _BV(WGM10);              TCCR1B = _BV(WGM12) | _BV(CS11);
  TCCR2A = _BV(WGM21) | _BV(WGM20); TCCR2B = _BV(CS21);
}

void motor(uint8_t in1, uint8_t in2, bool flip, float volts) {
  if (flip) volts = -volts;
  int duty = (int)(volts * 255.0f / BATTERY_V);
  if (!MOTORS_ENABLED) duty = 0;
  duty = constrain(duty, -(int)MAX_DUTY, (int)MAX_DUTY);
  // Switch the inactive side off first
  if (duty >= 0) { analogWrite(in2, 0); analogWrite(in1, duty); }
  else           { analogWrite(in1, 0); analogWrite(in2, -duty); }
}

void drive(float left, float right) {
  motor(LEFT_IN1, LEFT_IN2, FLIP_LEFT, left);
  motor(RIGHT_IN1, RIGHT_IN2, FLIP_RIGHT, right);
}

// ---- Gyro -----------------------------------------------------------------
const uint8_t MPU = 0x68;
float gyroBias = 0, heading = 0, yawRate = 0;

bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readGyro(float& radPerS) {
  Wire.beginTransmission(MPU);
  Wire.write((uint8_t)0x47);  // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)2) != 2) return false;
  const uint8_t hi = Wire.read(), lo = Wire.read();
  const int16_t raw = (int16_t)(((uint16_t)hi << 8) | lo);
  radPerS = GYRO_SIGN * raw * (0.0174533f / 16.4f);  // +/-2000 deg/s range
  return true;
}

bool setupGyro() {
  return mpuWrite(0x6B, 0x01) && mpuWrite(0x1A, 0x02) && mpuWrite(0x1B, 0x18);
}

// The robot must stand still. Fails if it was moved.
bool calibrateGyro() {
  float sum = 0, lo = 1e9, hi = -1e9, w;
  for (int i = 0; i < 400; i++) {
    if (!readGyro(w)) return false;
    sum += w; lo = min(lo, w); hi = max(hi, w);
    delay(2);
  }
  gyroBias = sum / 400;
  return hi - lo < 0.15f;
}

// ---- Main -----------------------------------------------------------------
enum RunState : uint8_t { IDLE, COUNTDOWN, RUNNING, FAULT };
RunState state = IDLE;
uint32_t stateSince = 0;
anvil::Brain brain;

void setState(RunState s) { state = s; stateSince = millis(); drive(0, 0); }

bool buttonPressed() {
  static bool stable = false, last = false;
  static uint32_t changed = 0;
  const bool now = digitalRead(BUTTON) == LOW;
  if (now != last) { last = now; changed = millis(); }
  if (millis() - changed > 25 && now != stable) { stable = now; return stable; }
  return false;
}

anvil::Inputs readSensors(bool print) {
  bool ir[3], edge[4];
  for (uint8_t i = 0; i < 3; i++) {
    const int raw = digitalRead(IR_PIN[i]);
    ir[i] = (raw == LOW) == IR_ACTIVE_LOW[i];
    if (print) { Serial.print(raw); Serial.print(ir[i] ? F("* ") : F("  ")); }
  }
  if (print) Serial.print(F("| "));
  for (uint8_t i = 0; i < 4; i++) {
    const uint16_t raw = analogRead(EDGE_PIN[i]);
    edge[i] = raw < EDGE_THRESHOLD[i];
    if (print) { Serial.print(raw); Serial.print(edge[i] ? F("* ") : F("  ")); }
  }
  return {ir[0], ir[1], ir[2], edge[0], edge[1], edge[2], edge[3]};
}

void setup() {
  setupPwm();
  drive(0, 0);
  pinMode(BUTTON, INPUT_PULLUP);
  pinMode(IR_PIN[0], INPUT);
  pinMode(IR_PIN[1], INPUT_PULLUP);  // MZ80 is open collector
  pinMode(IR_PIN[2], INPUT_PULLUP);
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);   // a loose gyro wire must not freeze the robot
#endif
  if (!setupGyro()) { Serial.println(F("FAULT: MPU6050 not found")); setState(FAULT); }
  Serial.println(MOTORS_ENABLED ? F("MOTORS ENABLED") : F("Motors locked off"));
  Serial.println(F("state mode | IR F L R | edge FL FR RL RR | heading deg | L R volts   (* = seen)"));
}

void loop() {
  static uint32_t lastUs = micros();
  const uint32_t us = micros();
  if (us - lastUs < 5000) return;    // 200 Hz
  const float dt = (us - lastUs) * 1e-6f;
  lastUs = us;
  const uint32_t now = millis();

  float w;
  if (readGyro(w)) { yawRate = w - gyroBias; heading += yawRate * dt; }
  else if (state != FAULT) { setState(FAULT); Serial.println(F("FAULT: gyro lost")); }

  // Print only while waiting: serial output would slow the match loop.
  static uint32_t lastPrint = 0;
  const bool print = (state == IDLE || !MOTORS_ENABLED) && now - lastPrint >= 200;
  if (print) {
    lastPrint = now;
    Serial.print(state); Serial.print(F(" | "));
  }
  const anvil::Inputs in = readSensors(print);

  if (buttonPressed()) {
    if (state == IDLE) setState(COUNTDOWN);
    else if (state != FAULT) setState(IDLE);
  }

  anvil::Wheels out = {0, 0};
  if (state == COUNTDOWN && now - stateSince >= START_DELAY_MS - 1000) {
    const bool ok = calibrateGyro();  // takes about 0.9 s
    while (millis() - stateSince < START_DELAY_MS) {}
    if (ok) {
      heading = 0;
      setState(RUNNING);
      brain.start(heading, millis());
    } else {
      setState(IDLE);
      Serial.println(F("Robot moved during gyro calibration. Press start again."));
    }
    lastUs = micros();
    return;
  }
  if (state == RUNNING) {
    const anvil::Target t = brain.step(in, heading, now);
    if (t.mode != anvil::M_LIFTED)
      out = anvil::headingLqr(t.driveVolts, t.heading, t.rate, heading, yawRate,
                              t.steerLimit);
    drive(out.left, out.right);
    if (print) { Serial.print(F("| mode ")); Serial.print(t.mode); }
  }
  if (print) {
    Serial.print(F(" | ")); Serial.print(heading * 57.3f, 1);
    Serial.print(F(" | ")); Serial.print(out.left, 1);
    Serial.print(' ');      Serial.println(out.right, 1);
  }
}
