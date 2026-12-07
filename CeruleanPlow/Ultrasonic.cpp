#include <Arduino.h>
#include "Ultrasonic.h"
#include "Config.h"

namespace {
const uint8_t MAX_US = 2;
Ultrasonic* inst[MAX_US] = {nullptr, nullptr};
uint8_t count = 0, turn = 0, slot = 0;
bool favour0 = false;
uint32_t lastAnyTrigMs = 0;

void isr0() { inst[0]->onEcho(); }
void isr1() { inst[1]->onEcho(); }

float median3(float a, float b, float c) {
  return a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
}
}  // namespace

void Ultrasonic::begin(uint8_t trigPin, uint8_t echoPin) {
  if (count >= MAX_US) return;
  trig_ = trigPin;
  echo_ = echoPin;
  id_ = count;
  inst[count++] = this;
  pinMode(trig_, OUTPUT);
  digitalWrite(trig_, LOW);
  pinMode(echo_, INPUT);
  attachInterrupt(digitalPinToInterrupt(echo_), id_ == 0 ? isr0 : isr1, CHANGE);
}

void Ultrasonic::onEcho() {
  uint32_t now = micros();
  if (digitalRead(echo_)) { riseUs_ = now; rose_ = true; }
  else if (rose_ && !fell_) { widthUs_ = now - riseUs_; fell_ = true; }
}

void Ultrasonic::push(float cm) {
  hist_[idx_] = cm;
  idx_ = (idx_ + 1) % 3;
  if (n_ < 3) n_++;
  if (n_ == 3) {
    last_.value = median3(hist_[0], hist_[1], hist_[2]);
    last_.err = Err::OK;
    last_.tMs = millis();
  }
}

void Ultrasonic::evaluate() {
  noInterrupts();
  bool r = rose_, f = fell_; uint32_t w = widthUs_;
  interrupts();
  if (!r) {
    if (++noEcho_ >= 3) { last_.err = Err::NO_ECHO; n_ = 0; }
    return;
  }
  noEcho_ = 0;
  if (!f || w > 25000) push(cfg::FAR_CM);   // no target in range
  else {
    float cm = w * 0.01715f;                 // 343 m/s round trip
    if (cm >= 2.0f) push(cm);                // < 2 cm is near-field junk
  }
}

void Ultrasonic::update() {
  const uint32_t now = millis();
  // 1) Read out this sensor's last ping once its echo window has passed.
  if (pending_ && now - lastTrigMs_ >= cfg::US_GAP_MS) { evaluate(); pending_ = false; }

  // 2) Fire only on this sensor's turn, and never within US_GAP_MS of any ping.
  if (turn != id_ || now - lastAnyTrigMs < cfg::US_GAP_MS) return;
  noInterrupts(); rose_ = fell_ = false; interrupts();
  digitalWrite(trig_, HIGH);
  delayMicroseconds(10);                     // the only busy-wait in the module
  digitalWrite(trig_, LOW);
  lastTrigMs_ = lastAnyTrigMs = millis();
  pending_ = true;
  if (favour0 && count > 1) turn = (++slot % 5 == 0) ? 1 : 0;
  else turn = (id_ + 1) % count;
}

void Ultrasonic::favourFirst(bool on) { favour0 = on; }

Reading<float> Ultrasonic::rangeCm() const {
  Reading<float> r = last_;
  if (r.err == Err::OK && millis() - r.tMs > 300) r.err = Err::TIMEOUT;
  return r;
}
