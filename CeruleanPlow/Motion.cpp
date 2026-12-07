#include <Arduino.h>
#include <math.h>
#include "Motion.h"
#include "Encoders.h"

namespace {
float clampf(float v, float lim) { return fmaxf(-lim, fminf(lim, v)); }
}

float Motion::pulsesDone() const {
  return 0.5f * ((Encoders::count(true) - encBaseL_) + (Encoders::count(false) - encBaseR_));
}

float Motion::heading() const {
  return cfg::ENCODER_ODOMETRY ? Encoders::headingDeg() : est_;
}

void Motion::integrate(float dtS) {
  if (!drive_) return;
  const float v = 0.5f * (drive_->cmdLeft() + drive_->cmdRight()) * odoScale_;
  if (fabsf(v) < 0.05f) return;
  const float h = heading() * 0.0174532925f;
  x_ += v * dtS * cosf(h);
  y_ += v * dtS * sinf(h);
}

void Motion::rotateTrack(float ox, float oy, float deg) {
  const float a = deg * 0.0174532925f, c = cosf(a), s = sinf(a);
  const float dx = x_ - ox, dy = y_ - oy;
  x_ = ox + c * dx - s * dy;
  y_ = oy + s * dx + c * dy;
}

void Motion::setHeading(float deg) {
  settle();
  est_ = deg;
  Encoders::setHeadingDeg(deg);
}

// Timed mode: a pivot that is interrupted (pause, stop, new command) has still
// turned the robot part of the way. Add that part to the estimate.
void Motion::settle() {
  if (cfg::ENCODER_ODOMETRY || mode_ != TURN || paused_) return;
  // The first PIVOT_START_MS of a pivot is the ramp-up that turnTo() pays
  // for, not rotation: do not count it as degrees already turned.
  const int32_t elS = (int32_t)(millis() - startMs_);
  if (elS <= 0) { startMs_ = millis(); return; }     // still in the standstill pause: not turned yet
  const uint32_t el = (uint32_t)elS;
  const uint32_t turning = el > cfg::PIVOT_START_MS ? el - cfg::PIVOT_START_MS : 0;
  float done = turnDir_ * pivotRate() * turning * 1e-3f;
  const float rem = tgtHdg_ - est_;
  if (fabsf(done) > fabsf(rem)) done = rem;
  est_ += done;
  startMs_ = millis();
}

// STEP_PAUSE_MS of standstill before a move that starts from rest, reverses
// the direction of travel, or turns: the robot settles (and the sensors with
// it) before it does something different. Moving on in the same direction
// (sweep -> push over the tape) does not pause.
bool Motion::needsPause(float newSpeed) const {
  const float c = 0.5f * (drive_->cmdLeft() + drive_->cmdRight());
  const bool still = fabsf(drive_->cmdLeft()) < 0.5f && fabsf(drive_->cmdRight()) < 0.5f;
  return still || c * newSpeed < 0 || mode_ == TURN;
}

void Motion::hold(float hdg, float speed) {
  if (mode_ != HOLD) startMs_ = millis() + (needsPause(speed) ? cfg::STEP_PAUSE_MS : 0);
  settle();
  mode_ = HOLD; paused_ = skip_ = false; tgtHdg_ = hdg; speed_ = speed;
}

void Motion::straight(float hdg, float distCm, float speed) {
  settle();
  const float v = distCm < 0 ? -fabsf(speed) : fabsf(speed);
  const bool wait = needsPause(v);
  mode_ = STRAIGHT; paused_ = skip_ = false; tgtHdg_ = hdg;
  speed_ = v;
  pulsesLeft_ = fabsf(distCm) / cfg::CM_PER_PULSE;
  encBaseL_ = Encoders::count(true);
  encBaseR_ = Encoders::count(false);
  startMs_ = millis() + (wait ? cfg::STEP_PAUSE_MS : 0);
  leftMs_ = (uint32_t)(1000.0f * fabsf(distCm) / (fabsf(speed) * odoScale_));
  limitMs_ = 1000 + (uint32_t)(3000.0f * fabsf(distCm) / fabsf(speed));  // stall guard
}

void Motion::turnTo(float hdg) {
  settle();
  mode_ = TURN; paused_ = skip_ = false; tgtHdg_ = hdg;
  startMs_ = millis() + cfg::STEP_PAUSE_MS;   // always stop and settle before turning
  limitMs_ = 6000;
  if (!cfg::ENCODER_ODOMETRY) {
    const float d = hdg - est_;
    turnDir_ = d >= 0 ? 1 : -1;
    leftMs_ = fabsf(d) < 1.0f ? 0
            : (uint32_t)(1000.0f * fabsf(d) / pivotRate()) + cfg::PIVOT_START_MS;
    limitMs_ = leftMs_ + 1000;
  }
}

void Motion::stop() { settle(); mode_ = IDLE; paused_ = skip_ = false; drive_->stop(); }

void Motion::pause() {
  if (paused_) return;
  if (mode_ == STRAIGHT) pulsesLeft_ -= pulsesDone();
  settle();
  const int32_t elS = (int32_t)(millis() - startMs_);
  const uint32_t el = elS > 0 ? (uint32_t)elS : 0;   // 0 for a pivot: settle() restarted it
  if (mode_ == TURN && !cfg::ENCODER_ODOMETRY)
    leftMs_ = (uint32_t)(1000.0f * fabsf(tgtHdg_ - est_) / pivotRate()) + cfg::PIVOT_START_MS;
  else
    leftMs_ = el >= leftMs_ ? 0 : leftMs_ - el;
  paused_ = true;
  drive_->stop();
}

void Motion::resume() {
  if (!paused_) return;
  paused_ = false;
  encBaseL_ = Encoders::count(true);
  encBaseR_ = Encoders::count(false);
  startMs_ = millis();
}

void Motion::skipRest() {
  settle();
  paused_ = false;
  skip_ = true;
  drive_->stop();
}

MotionResult Motion::update() {
  if (skip_) { skip_ = false; mode_ = IDLE; return MotionResult::DONE; }
  if (mode_ == IDLE || paused_) return MotionResult::BUSY;
  if ((int32_t)(millis() - startMs_) < 0) { drive_->stop(); return MotionResult::BUSY; }  // standstill pause

  // ---------------- TIMED: no encoder in the loop ----------------
  if (!cfg::ENCODER_ODOMETRY) {
    const uint32_t el = millis() - startMs_;
    if (mode_ == TURN) {
      if (el >= leftMs_) {
        drive_->stop(); est_ = tgtHdg_; mode_ = IDLE; return MotionResult::DONE;
      }
      // V_TURN_MIN maps to exactly PIVOT_PWM_AT_MIN in Drive: one fixed pivot
      // duty, so one calibration constant (PIVOT_DEG_PER_S) describes it.
      const float v = cfg::V_TURN_MIN;
      if (turnDir_ > 0) drive_->setVelocity(-v, v);   // CCW
      else              drive_->setVelocity(v, -v);
      return MotionResult::BUSY;
    }
    if (mode_ == STRAIGHT && el >= leftMs_) {
      drive_->stop(); mode_ = IDLE; return MotionResult::DONE;
    }
    const float c = speed_ * cfg::STEER_TRIM;         // same sense forward and reverse
    drive_->setVelocity(speed_ - c, speed_ + c);
    return MotionResult::BUSY;
  }

  // ---------------- ENCODERS: previous behaviour ----------------
  if (Encoders::stalled()) { drive_->stop(); return MotionResult::FAILED; }
  float err = tgtHdg_ - Encoders::headingDeg();  // unwrapped: no wrap needed

  if (mode_ != HOLD && millis() - startMs_ > limitMs_) {
    drive_->stop(); mode_ = IDLE; return MotionResult::FAILED;  // stalled / blocked
  }

  if (mode_ == TURN) {
    if (fabsf(err) <= cfg::TURN_TOL_DEG) {
      drive_->stop(); mode_ = IDLE; return MotionResult::DONE;
    }
    float v = fmaxf(cfg::V_TURN_MIN, fminf(cfg::V_TURN, cfg::KP_TURN * fabsf(err)));
    if (err > 0) drive_->setVelocity(-v, v);   // CCW
    else         drive_->setVelocity(v, -v);
    return MotionResult::BUSY;
  }

  if (mode_ == STRAIGHT && pulsesDone() >= pulsesLeft_) {
    drive_->stop(); mode_ = IDLE; return MotionResult::DONE;
  }
  // HOLD / STRAIGHT: P heading correction, limited to half the forward speed.
  // Yaw rate depends on (vR - vL) only, so the same sign works in reverse.
  float c = clampf(cfg::KP_HEADING * err, 0.5f * fabsf(speed_));
  drive_->setVelocity(speed_ - c, speed_ + c);
  return MotionResult::BUSY;
}
