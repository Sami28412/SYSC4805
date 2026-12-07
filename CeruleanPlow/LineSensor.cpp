#include <Arduino.h>
#include <math.h>
#include "LineSensor.h"
#include "Config.h"

namespace {
inline uint16_t tapeLevel(uint16_t raw) { return cfg::LINE_BLACK_HIGH ? raw : 4095 - raw; }
inline float room(float base) { float r = cfg::LINE_DARK_COUNTS - base; return r > 0 ? r : 0; }
}

void LineSensor::begin(uint8_t pinL, uint8_t pinC, uint8_t pinR) {
  pins_[0] = pinL; pins_[1] = pinC; pins_[2] = pinR;
  analogReadResolution(12);
  update();
}

void LineSensor::setDriving(bool forward) {
  if (forward && !driving_) driveSince_ = millis();
  driving_ = forward;
}

uint16_t LineSensor::thresholdOn(uint8_t i) const {
  if (i >= 3) return 0;
  if (!calibrated_ || cfg::LINE_MODE == 0) return cfg::LINE_TH_ON;
  if (cfg::LINE_MODE == 1) return (uint16_t)(base_[i] + cfg::LINE_ON_FRAC * room(base_[i]));
  if (cfg::LINE_MODE == 3) return (uint16_t)fmaxf(cfg::LINE_TH_ON, base_[i] + cfg::LINE_FLOOR_MARGIN);
  return (uint16_t)(base_[i] + margin_[i]);
}

void LineSensor::update() {
  const uint32_t now = millis();
  const uint32_t dt = now - lastMs_;
  lastMs_ = now;
  // Armed = allowed to report tape. In the mission: only while driving forward,
  // after the start-up transient, and once the moving floor level is learned.
  const bool settled = driving_ && now - driveSince_ >= cfg::LINE_ARM_MS;
  const bool learning = calibrated_ && !learned_ && driving_;
  if (learning) {
    learnMs_ += dt;
    if (learnMs_ >= learnTarget_) {
      learned_ = true;
      // Mode 2 without a calibrated margin: margin from this channel's noise.
      for (int i = 0; i < 3; i++) {
        // Floor = average over the second half of the learn; noise = how far
        // above that average the smoothed level ever went.
        if (learnN_) {
          const float mean = learnSum_[i] / learnN_;
          base_[i] = mean;
          maxDev_[i] = learnMax_[i] - mean;
        }
        if (marginSet_[i]) continue;
        float m = cfg::LINE_NOISE_K * maxDev_[i];
        if (m < cfg::LINE_MARGIN_MIN) m = cfg::LINE_MARGIN_MIN;
        if (m > cfg::LINE_MARGIN_MAX) m = cfg::LINE_MARGIN_MAX;
        margin_[i] = (uint16_t)m;
      }
    }
  }
  const bool armed = !calibrated_ || (learned_ && settled);

  uint8_t m = 0;
  for (int i = 0; i < 3; i++) {
    analogRead(pins_[i]);                       // throw-away: ADC carry-over from the last pin
    uint32_t sum = 0;
    for (int k = 0; k < 4; k++) sum += analogRead(pins_[i]);
    raw_[i] = sum / 4;
    const float v = tapeLevel(raw_[i]);
    filt_[i] = seeded_ ? filt_[i] + 0.3f * (v - filt_[i]) : v;
    if (filt_[i] > peak_[i]) peak_[i] = (uint16_t)filt_[i];

    float onLvl = cfg::LINE_TH_ON, offLvl = cfg::LINE_TH_OFF;
    if (calibrated_) {
      // Floor level: learned fast during the first forward run, then followed
      // slowly (about 1 s) while armed and clearly not on tape.
      if (learning) {
        base_[i] += 0.1f * (filt_[i] - base_[i]);
        // noise: measured in the second half, once the floor estimate has settled
        if (learnMs_ * 2 >= learnTarget_) {
          learnSum_[i] += filt_[i];
          if (filt_[i] > learnMax_[i]) learnMax_[i] = filt_[i];
          if (i == 2) learnN_++;
        }
      }
      if (cfg::LINE_MODE == 1) {
        onLvl  = base_[i] + cfg::LINE_ON_FRAC  * room(base_[i]);
        offLvl = base_[i] + cfg::LINE_OFF_FRAC * room(base_[i]);
      } else if (cfg::LINE_MODE == 2) {
        onLvl  = base_[i] + margin_[i];
        offLvl = base_[i] + margin_[i] / 2;
      } else if (cfg::LINE_MODE == 3) {
        onLvl  = fmaxf(cfg::LINE_TH_ON,  base_[i] + cfg::LINE_FLOOR_MARGIN);
        offLvl = fmaxf(cfg::LINE_TH_OFF, base_[i] + cfg::LINE_FLOOR_MARGIN / 2);
      }
      if (armed && !on_[i] && filt_[i] < offLvl) base_[i] += 0.01f * (filt_[i] - base_[i]);
    }
    if (!armed) { on_[i] = false; run_[i] = 0; continue; }
    if (filt_[i] > onLvl) { if (run_[i] < 255) run_[i]++; }
    else run_[i] = 0;
    if (run_[i] >= 3) on_[i] = true;            // 3 samples in a row (30 ms)
    else if (filt_[i] < offLvl) on_[i] = false;
    if (on_[i]) m |= 1 << i;
  }
  seeded_ = true;
  mask_ = m & ~ignore_;

  for (int i = 0; i < 3; i++) {
    if (mask_ & (1 << i)) { if (!activeSince_[i]) activeSince_[i] = now; }
    else activeSince_[i] = 0;
  }
  if (mask_ && !latched_) {
    latched_ = true;
    bool l = mask_ & 1, rgt = mask_ & 4;
    first_ = (l && !rgt) ? -1 : (rgt && !l) ? 1 : 0;
  }
}

bool LineSensor::baselineOk() const { return floorBad() == 0; }

uint8_t LineSensor::floorBad() const {
  uint8_t bad = 0;
  // Mode 2 only leaves out a channel that sees nothing at all (lifted / unplugged):
  // a high but steady reading just means a high floor level, which is learned.
  const uint16_t lim = cfg::LINE_MODE >= 2 ? cfg::LINE_DEAD_COUNTS : cfg::LINE_TH_ON;
  for (int i = 0; i < 3; i++)
    if (filt_[i] >= lim) bad |= 1 << i;
  return bad;
}

void LineSensor::calibrateFloor() {
  for (int i = 0; i < 3; i++) {
    base_[i] = filt_[i]; on_[i] = false; run_[i] = 0;
    maxDev_[i] = 0; learnSum_[i] = 0; learnMax_[i] = 0;
  }
  learnN_ = 0;
  learnTarget_ = cfg::LINE_LEARN_MS;
  calibrated_ = true;
  learned_ = false;
  learnMs_ = 0;
  mask_ = 0;
}

uint16_t LineSensor::takePeak(uint8_t i) {
  if (i >= 3) return 0;
  const uint16_t p = peak_[i];
  peak_[i] = 0;
  return p;
}

Err LineSensor::health() const {
  uint32_t now = millis();
  for (uint32_t t : activeSince_)
    if (t && now - t > 3000) return Err::STUCK;
  return Err::OK;
}

void LineSensor::relearn() {
  if (!calibrated_) return;
  learned_ = false;
  learnMs_ = 0;
  learnTarget_ = cfg::LINE_RELEARN_MS;
  for (int i = 0; i < 3; i++) { learnSum_[i] = 0; learnMax_[i] = 0; on_[i] = false; run_[i] = 0; }
  learnN_ = 0;
  mask_ = 0;
}
