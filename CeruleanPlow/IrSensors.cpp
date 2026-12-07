#include <Arduino.h>
#include "IrSensors.h"
#include "Config.h"

void IrSensors::begin() {
  pinMode(PIN_IR_L, INPUT);
  pinMode(PIN_IR_R, INPUT);
  clearSince_ = millis();
}

void IrSensors::update() {
  bool rl = digitalRead(PIN_IR_L) == LOW;  // VMA330 output is active LOW
  bool rr = digitalRead(PIN_IR_R) == LOW;
  // Assert after IR_ASSERT_SAMPLES consecutive LOW samples; release at once,
  // the 1 s "clear" requirement (R6) is applied through clearMs().
  nl_ = rl ? (nl_ < 255 ? nl_ + 1 : 255) : 0;
  nr_ = rr ? (nr_ < 255 ? nr_ + 1 : 255) : 0;
  l_ = nl_ >= cfg::IR_ASSERT_SAMPLES;
  r_ = nr_ >= cfg::IR_ASSERT_SAMPLES;
  if (l_ || r_) clearSince_ = 0;
  else if (!clearSince_) clearSince_ = millis();
}

uint32_t IrSensors::clearMs() const { return clearSince_ ? millis() - clearSince_ : 0; }
