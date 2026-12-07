#include "Drive.h"
#include "Encoders.h"
#include <math.h>

namespace {
const uint8_t kPwmL[] = {PIN_PWM_RL, PIN_PWM_FL}, kDirL[] = {PIN_DIR_RL, PIN_DIR_FL};
const uint8_t kPwmR[] = {PIN_PWM_RR, PIN_PWM_FR}, kDirR[] = {PIN_DIR_RR, PIN_DIR_FR};

uint8_t duty(float v, float scale, bool pivot) {
  float a = fabsf(v);
  if (a < 0.5f) return 0;
  float aboveDeadband = cfg::PWM_PER_CMS * a;
  if (pivot) {
    // Ramp into the loaded pivot duty and retain speed taper near the target.
    const float fraction = fminf(1.0f, a / cfg::V_TURN_MIN);
    aboveDeadband = fraction * (cfg::PIVOT_PWM_AT_MIN - cfg::PWM_DEADBAND)
                  + cfg::PWM_PER_CMS * fmaxf(0.0f, a - cfg::V_TURN_MIN);
  }
  float d = cfg::PWM_DEADBAND + aboveDeadband * scale;
  return d > 255.0f ? 255 : (uint8_t)d;
}
float clampCap(float v) { return fmaxf(-cfg::V_MAX, fminf(cfg::V_MAX, v)); }
float approach(float cur, float tgt, float step) {
  return cur < tgt ? fminf(cur + step, tgt) : fmaxf(cur - step, tgt);
}
}  // namespace

void Drive::begin() {
  for (int i = 0; i < 2; i++) {
    analogWrite(kPwmL[i], 0); analogWrite(kPwmR[i], 0);
    pinMode(kDirL[i], OUTPUT); pinMode(kDirR[i], OUTPUT);
  }
  stop();
}

Err Drive::setVelocity(float l, float r) {
  if (isnan(l) || isnan(r)) { stop(); return Err::BAD_ARG; }
  Err e = (fabsf(l) > cfg::V_MAX || fabsf(r) > cfg::V_MAX) ? Err::OUT_OF_RANGE : Err::OK;
  tgtL_ = clampCap(l);
  tgtR_ = clampCap(r);
  return e;
}

void Drive::stop() {
  tgtL_ = tgtR_ = cmdL_ = cmdR_ = 0;
  write(0, 0);
  Encoders::monitor(0, 0);
}

void Drive::update(float measL, float measR, float dtS) {
  // R2 safety net. It used to latch at 50 % for the rest of the run, so one
  // noise spike on an encoder line (or one fast pivot) left the robot too weak
  // to turn. Now: only with trusted encoders, never during a pivot (the body
  // is not translating), and it recovers once the reading is back under V_TRIP.
  // In timed mode the cap is the duty cap alone (V_MAX -> 125/255).
  const bool pivoting = tgtL_ * tgtR_ < 0;
  if (cfg::ENCODER_ODOMETRY && !pivoting &&
      (fabsf(measL) > cfg::V_TRIP || fabsf(measR) > cfg::V_TRIP))
    scale_ = fmaxf(0.5f, scale_ * 0.9f);
  else
    scale_ = fminf(1.0f, scale_ + 0.01f);
  float step = cfg::ACCEL * dtS;
  // A direction reversal must pass through zero (ramp handles it).
  cmdL_ = approach(cmdL_, tgtL_, step);
  cmdR_ = approach(cmdR_, tgtR_, step);
  Encoders::monitor(cmdL_, cmdR_);
  if (Encoders::stalled()) { stop(); return; }
  write(cmdL_, cmdR_);
}

void Drive::write(float vL, float vR) {
  const bool pivot = vL * vR < 0 && tgtL_ * tgtR_ < 0;
  Encoders::setDirections((vL >= 0.5f) - (vL <= -0.5f), (vR >= 0.5f) - (vR <= -0.5f));
  for (int i = 0; i < 2; i++) {
    digitalWrite(kDirL[i], vL >= 0 ? cfg::DIR_FWD_LEFT : !cfg::DIR_FWD_LEFT);
    digitalWrite(kDirR[i], vR >= 0 ? cfg::DIR_FWD_RIGHT : !cfg::DIR_FWD_RIGHT);
    analogWrite(kPwmL[i], duty(vL, scale_, pivot));
    analogWrite(kPwmR[i], duty(vR, scale_, pivot));
  }
}
