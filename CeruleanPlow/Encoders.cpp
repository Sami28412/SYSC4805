#include "Encoders.h"
#include <math.h>

namespace {
struct Ch { volatile uint32_t count = 0, lastUs = 0, periodUs = 0; };
Ch chL, chR;
volatile int8_t signL = 0, signR = 0;
volatile uint32_t yawTicks = 0;
uint32_t yawZero = 0;
bool encoderFault = false;

struct Progress {
  uint32_t count = 0, since = 0;
  bool active = false;
};
Progress progressL, progressR;
void checkProgress(Progress& p, uint32_t count, float applied) {
  if (!cfg::ENCODER_ODOMETRY) return;  // timed motion: encoders are telemetry only
  const uint32_t now = millis();
  if (!p.active || applied < 3.0f || count != p.count) p.since = now;
  p.count = count;
  p.active = applied >= 3.0f;
  if (p.active && now - p.since >= cfg::ENCODER_STALL_MS) encoderFault = true;
}

inline void edge(Ch& c, int8_t yawStep) {
  uint32_t now = micros();
  uint32_t dt = now - c.lastUs;
  if (dt < cfg::ENC_LOCKOUT_US) return;  // residual bounce after hardware filter
  c.periodUs = dt;
  c.lastUs = now;
  c.count++;
  yawTicks += yawStep;
}
void isrL() { edge(chL, -signL); }
void isrR() { edge(chR, signR); }

void snapshot(const Ch& c, uint32_t& n, uint32_t& last, uint32_t& per) {
  noInterrupts(); n = c.count; last = c.lastUs; per = c.periodUs; interrupts();
}
}  // namespace

namespace Encoders {
void setDirections(int left, int right) {
  if (left) signL = left;
  if (right) signR = right;
}
float headingDeg() {
  return static_cast<int32_t>(yawTicks - yawZero) * cfg::DEG_PER_PULSE;
}
void zeroHeading() { yawZero = yawTicks; }
void setHeadingDeg(float deg) {
  yawZero = yawTicks - static_cast<uint32_t>(static_cast<int32_t>(lroundf(deg / cfg::DEG_PER_PULSE)));
}
bool stalled() { return encoderFault; }
void monitor(float left, float right) {
  checkProgress(progressL, count(true), fabsf(left));
  checkProgress(progressR, count(false), fabsf(right));
}
void begin() {
  pinMode(PIN_ENC_L, INPUT);
  pinMode(PIN_ENC_R, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrL, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), isrR, RISING);
}

uint32_t count(bool left) {
  uint32_t n, l, p; snapshot(left ? chL : chR, n, l, p); return n;
}

uint32_t msSincePulse(bool left) {
  uint32_t n, l, p; snapshot(left ? chL : chR, n, l, p);
  return (micros() - l) / 1000;
}

float speedCmS(bool left) {
  uint32_t n, l, p; snapshot(left ? chL : chR, n, l, p);
  uint32_t sinceUs = micros() - l;
  if (p == 0 || sinceUs > cfg::ENC_STALE_MS * 1000UL) return 0.0f;
  // If the wheel is slowing, the open interval bounds the speed from above.
  uint32_t T = sinceUs > p ? sinceUs : p;
  return cfg::CM_PER_PULSE * 1e6f / (float)T;
}
}  // namespace Encoders
