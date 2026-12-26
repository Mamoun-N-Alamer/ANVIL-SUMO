// ANVIL Nano commissioning sketch. Native Arduino C++ (ATmega328P).
// READ-ONLY: no motor driver pins are configured or driven.
// Keep motor power disconnected. Verify actual sensor interface voltages and
// polarity before wiring. The provisional pin assignments can be changed here.
#include <Arduino.h>
#include "strategy.h"

const uint8_t IR_PIN[3] = {2, 4, 7};  // Front, left, right
const uint8_t EDGE_PIN[4] = {A0, A1, A2, A3}; // FL, FR, RL, RR
// Example only: verify each module's output polarity with the raw readings.
const bool IR_ACTIVE_LOW[3] = {true, true, true};
const uint16_t EDGE_THRESHOLD[4] = {500, 500, 500, 500};
const bool EDGE_WHITE_IS_LOW[4] = {true, true, true, true};
// Set true only after checking every sensor on actual black/white surfaces
// and with/without an opponent. Still diagnostic-only even when true.
const bool SENSORS_CALIBRATED = false;
const unsigned long SAMPLE_MS = 50;

static void printState(anvil::State s) {
  switch (s) {
    case anvil::WAIT_SENSORS: Serial.print(F("WAIT_SENSORS")); break;
    case anvil::EDGE_STOP: Serial.print(F("EDGE_STOP")); break;
    case anvil::AVOID_FRONT: Serial.print(F("AVOID_FRONT")); break;
    case anvil::AVOID_REAR: Serial.print(F("AVOID_REAR")); break;
    case anvil::PUSH: Serial.print(F("PUSH")); break;
    case anvil::ALIGN: Serial.print(F("ALIGN")); break;
    case anvil::SEARCH: Serial.print(F("SEARCH")); break;
  }
}

void setup() {
  // Do not connect unverified sensor outputs to the Nano. INPUT does not
  // supply a pull-up; open-collector outputs require an appropriate, verified
  // pull-up and signal voltage. The actual wiring is not yet finalized.
  for (uint8_t i = 0; i < 3; ++i) pinMode(IR_PIN[i], INPUT);
  for (uint8_t i = 0; i < 4; ++i) pinMode(EDGE_PIN[i], INPUT);
  Serial.begin(115200);
  Serial.println(F("ANVIL Nano diagnostic | MOTOR OUTPUTS NOT IMPLEMENTED"));
  Serial.println(F("ir F,L,R | edge FL,FR,RL,RR | state | v_mm_s | yaw_mrad_s"));
}

void loop() {
  static unsigned long previous = 0;
  const unsigned long now = millis();
  if (now - previous < SAMPLE_MS) return;
  previous = now;

  bool ir[3], edge[4];
  anvil::Inputs inputs = {};
  inputs.valid = SENSORS_CALIBRATED;
  Serial.print(F("IR:"));
  for (uint8_t i = 0; i < 3; ++i) {
    const int raw = digitalRead(IR_PIN[i]);
    ir[i] = IR_ACTIVE_LOW[i] ? (raw == LOW) : (raw == HIGH);
    Serial.print(' ');
    Serial.print(raw);
  }
  Serial.print(F(" | QTR:"));
  for (uint8_t i = 0; i < 4; ++i) {
    const uint16_t raw = analogRead(EDGE_PIN[i]);
    edge[i] = EDGE_WHITE_IS_LOW[i] ? raw <= EDGE_THRESHOLD[i] : raw >= EDGE_THRESHOLD[i];
    Serial.print(' ');
    Serial.print(raw);
  }
  inputs.irFront = ir[0];
  inputs.irLeft = ir[1];
  inputs.irRight = ir[2];
  inputs.edgeFrontLeft = edge[0];
  inputs.edgeFrontRight = edge[1];
  inputs.edgeRearLeft = edge[2];
  inputs.edgeRearRight = edge[3];
  const anvil::Command cmd = anvil::chooseCommand(inputs);

  Serial.print(F(" | "));
  printState(cmd.state);
  Serial.print(F(" | "));
  Serial.print(cmd.linearMmPerS);
  Serial.print(F(" | "));
  Serial.println(cmd.yawMradPerS);
}
