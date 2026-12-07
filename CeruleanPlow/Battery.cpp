#include "Battery.h"

namespace {
float vf = 0;
uint32_t lowSince = 0;
float sampleVolts() {
  analogRead(PIN_VBAT);  // discard: settles the Due ADC after the line-sensor pins
  return analogRead(PIN_VBAT) * (3.3f / 4095.0f) / cfg::VBAT_K;
}
}  // namespace

namespace Battery {
void begin() {
  analogReadResolution(12);
  vf = sampleVolts();
}
void update() {
  vf += 0.05f * (sampleVolts() - vf);  // EMA, tau ~0.4 s at 50 Hz
  if (vf >= cfg::VBAT_CRIT) lowSince = 0;
  else if (lowSince == 0) lowSince = millis();
}
float volts() { return vf; }
Level level() {
  if (lowSince && millis() - lowSince >= cfg::VBAT_CRIT_MS) return CRITICAL;
  return vf < cfg::VBAT_WARN ? WARN : GOOD;
}
}  // namespace Battery
