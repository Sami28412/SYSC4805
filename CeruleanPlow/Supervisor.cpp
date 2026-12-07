#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include "Supervisor.h"
#include "Battery.h"
#include "Config.h"

static_assert(
    avoidlogic::AVOID_CM == cfg::AVOID_CM &&
    avoidlogic::CLEAR_CM == cfg::CLEAR_CM,
    "AvoidLogic thresholds out of sync with Config.h");

void Supervisor::begin(Drive* d, Motion* m, Planner* p, Avoid* a,
                       const Sensors& s, bool wdtBoot) {
  drive_ = d;
  mo_ = m;
  pl_ = p;
  av_ = a;
  s_ = s;

  if (wdtBoot) fault("WDT_RESET");
  else enter(State::IDLE);
}

uint32_t Supervisor::runMs() const {
  return runStartMs_ ? millis() - runStartMs_ : 0;
}

void Supervisor::fault(const char* why) {
  why_ = why;
  mo_->stop();
  drive_->stop();
  st_ = State::FAULT;
}

bool Supervisor::rearBlocked() const {
  if (!s_.usRear) return false;

  const Reading<float> r = s_.usRear->rangeCm();
  return r.ok() && r.value < cfg::REAR_STOP_CM;
}

uint8_t Supervisor::line6() const {
  const uint8_t m1 = s_.line->mask(), m2 = s_.line2 ? s_.line2->mask() : 0;
  return LINE_MOD1_IS_LEFT ? (m1 | (m2 << 3)) : (m2 | (m1 << 3));
}

uint8_t Supervisor::tape() const {
  const uint8_t m = line6();
  return ((m & 0x07) ? 1 : 0) | ((m & 0x38) ? 2 : 0);
}

void Supervisor::startReverse() {
  sub_ = 1;
  backUp(pushHdg_);
}

// Stop dead (no forward ramp-down creeping further over the tape), then back
// away a real REVERSE_CM: the timed move also pays for the ramp up from 0.
void Supervisor::backUp(float hdg) {
  mo_->stop();
  mo_->straight(hdg, -(cfg::REVERSE_CM + cfg::REVERSE_RAMP_CM), cfg::V_SLOW);
}

namespace {
constexpr float kDegToRad = 0.0174532925f;
void printPose(Motion* m) {
  Serial.print(" x="); Serial.print(m->x(), 1);
  Serial.print(" y="); Serial.print(m->y(), 1);
  Serial.print(" hdg="); Serial.print(m->heading(), 1);
}
}

void Supervisor::newLane() {
  laneX0_ = mo_->x();
  laneY0_ = mo_->y();
  sideHits_ = 0;
  lastSide_ = 0;
  pivotLane_ = false;
  Serial.print("LANE ");
  Serial.print(pl_->lanes());
  Serial.print(" start");
  printPose(mo_);
  Serial.print(" laneY=");
  Serial.print(pl_->laneY(), 1);
  Serial.print(" pass=");
  Serial.println(pl_->pass());
}

// The sensor bar is SENSOR_AHEAD_CM in front of the centre. At first contact
// it sits on the tape's inner edge, so that is the edge coordinate. The first
// time each end is met it is LEARNED; every later time x is RESET to it, which
// throws away the distance error built up over the lane.
void Supervisor::tapeEdgeX(float contactX) {
  const float c = cosf(pl_->laneHeading() * kDegToRad);
  const float sensorX = contactX + cfg::SENSOR_AHEAD_CM * c;
  bool& ok = c > 0 ? edgeFarOk_ : edgeNearOk_;
  float& edge = c > 0 ? edgeFar_ : edgeNear_;
  Serial.print(c > 0 ? "EDGE far " : "EDGE near ");
  const float lane = hypotf(contactX - laneX0_, contactY_ - laneY0_);
  if (!ok && lane < cfg::EDGE_MIN_CM) {
    Serial.print("NOT learned: only ");
    Serial.print(lane, 0);
    Serial.println(" cm into the lane (false tape?)");
    return;
  }
  if (ok && fabsf(sensorX - edge) > cfg::EDGE_MAX_JUMP_CM) {
    Serial.print("NOT reset: pose would jump ");
    Serial.print(sensorX - edge, 1);
    Serial.println(" cm (false tape?)");
    return;
  }
  if (!ok) {
    ok = true;
    edge = sensorX;
    Serial.print("learned at x=");
    Serial.println(edge, 1);
  } else {
    Serial.print("reset, pose was off by ");
    Serial.print(sensorX - edge, 1);
    Serial.println(" cm");
    mo_->setX(mo_->x() - (sensorX - edge));   // the robot has moved on since contact
  }
}

bool Supervisor::tapeEdgeY() {
  const float sn = sinf(mo_->heading() * kDegToRad);
  const float sensorY = mo_->y() + cfg::SENSOR_AHEAD_CM * sn;
  Serial.print("EDGE side ");
  // The start lane hugs one edge, so the far side is at least EDGE_MIN_CM away.
  if (fabsf(sensorY) < cfg::EDGE_MIN_CM) {
    Serial.print("ignored: y=");
    Serial.print(sensorY, 1);
    Serial.println(" is too close to the start lane (false tape?)");
    return false;
  }
  if (edgeYOk_ && fabsf(sensorY - edgeY_) > cfg::EDGE_MAX_JUMP_CM) {
    Serial.print("ignored: pose would jump ");
    Serial.print(sensorY - edgeY_, 1);
    Serial.println(" cm (false tape?)");
    return false;
  }
  if (!edgeYOk_) {
    edgeYOk_ = true;
    edgeY_ = sensorY;
    Serial.print("learned at y=");
    Serial.println(edgeY_, 1);
  } else {
    Serial.print("reset, pose was off by ");
    Serial.print(sensorY - edgeY_, 1);
    Serial.println(" cm");
    mo_->setY(edgeY_ - cfg::SENSOR_AHEAD_CM * sn);
  }
  return true;
}

float Supervisor::overrun() const {
  const float c = cosf(pl_->laneHeading() * kDegToRad);
  const float sensorX = mo_->x() + cfg::SENSOR_AHEAD_CM * c;
  if (c > 0.5f && edgeFarOk_) return sensorX - edgeFar_ - cfg::EDGE_OVERRUN_CM;
  if (c < -0.5f && edgeNearOk_) return edgeNear_ - sensorX - cfg::EDGE_OVERRUN_CM;
  return hypotf(mo_->x() - laneX0_, mo_->y() - laneY0_) - cfg::LANE_MAX_CM;
}

// After a detour: how far (cm) the robot is LEFT of its lane line (robot frame).
float Supervisor::offLine() const {
  return (pl_->laneY() - mo_->y()) * cosf(pl_->laneHeading() * kDegToRad);
}

// Angle back onto the lane line: 45 deg toward it, drive, square up. Returns
// false if already within REJOIN_TOL_CM.
bool Supervisor::startRejoin() {
  const float d = offLine();
  if (fabsf(d) < cfg::REJOIN_TOL_CM) return false;
  rejoinSide_ = d > 0 ? 1 : -1;
  rejoinCm_ = fabsf(d) * 1.41421356f;
  Serial.print("REJOIN lane: ");
  Serial.print(fabsf(d), 1);
  Serial.println(rejoinSide_ > 0 ? " cm to the LEFT" : " cm to the RIGHT");
  rejoin_ = 1;
  mo_->turnTo(pl_->laneHeading() + rejoinSide_ * 45.0f);
  return true;
}

// Only trusted for a lane that came straight out of a U-turn with nothing in
// between: then the heading error is (mostly) how far that U-turn's two
// pivots over- or under-rotated, so the real pivot rate follows from it.
void Supervisor::learnPivot(float err) {
  if (!cleanLane_ || !uturnDir_ || cfg::PIVOT_LEARN_GAIN <= 0) return;
  cleanLane_ = false;   // one lesson per lane
  const float ratio = 1.0f + uturnDir_ * err / 180.0f;
  mo_->setPivotScale(mo_->pivotScale() * (1.0f + cfg::PIVOT_LEARN_GAIN * (ratio - 1.0f)));
  Serial.print("PIVOT learn: last U-turn off by ");
  Serial.print(uturnDir_ * err, 1);
  Serial.print(" deg -> pivot rate x");
  Serial.println(mo_->pivotScale(), 3);
}

// At the tape, after the push: which boundary is it? Decided from WHICH line
// sensors saw it, plus where the pose says the robot is, then printed:
//   * both modules saw it                      -> END of the lane (U-turn)
//   * one side only, near a known end edge     -> END (arrived at an angle)
//   * one module working only, no end edge known yet, far enough into the lane
//                                              -> END
//   * otherwise                                -> SIDE tape on the side that saw it
//                                                 (step away from it)
void Supervisor::decideBoundary() {
  const float c = cosf(pushHdg_ * kDegToRad);
  const bool known = c > 0 ? edgeFarOk_ : edgeNearOk_;
  const float edge = c > 0 ? edgeFar_ : edgeNear_;
  const float sensorX = contactX_ + cfg::SENSOR_AHEAD_CM * c;
  const float lane = hypotf(contactX_ - laneX0_, contactY_ - laneY0_);
  const char* why;
  bool end;
  // Where could a SIDE tape on that side be? Toward the start side: only
  // while the robot is still near the start lane. Toward the open arena:
  // only near the far side (known, or at least EDGE_MIN_CM out).
  const int8_t side = seenTape_ & 1 ? 1 : -1;
  const float dirY = side * cosf(mo_->heading() * kDegToRad);   // +1: that side faces +y
  const bool towardStart = dirY * pl_->arenaSide() < 0;
  const float y = contactY_;
  const bool sidePossible = towardStart
      ? fabsf(y) < cfg::SIDE_ZONE_CM
      : (edgeYOk_ ? fabsf(y - edgeY_) < cfg::SIDE_ZONE_CM : fabsf(y) >= cfg::EDGE_MIN_CM);
  // The near end is just behind the start corner: until it has been seen,
  // assume it is NEAR_EDGE_GUESS_CM behind the start.
  const bool knownOrGuess = known || c < 0;
  const float edgeX = known ? edge : -cfg::NEAR_EDGE_GUESS_CM;
  if (seenTape_ == 3)                                                   { end = true;  why = "both sides saw it"; }
  else if (knownOrGuess && fabsf(sensorX - edgeX) < cfg::END_ZONE_CM)   { end = true;  why = "one side, but at the end edge"; }
  else if (!sidePossible)                                              { end = true;  why = "one side, but no side tape can be there"; }
  else if (!squareOk_ && !known && lane >= cfg::EDGE_MIN_CM)             { end = true;  why = "one module working, far enough into the lane"; }
  else                                                                 { end = false; why = "one side only, next to a side edge"; }
  sideTape_ = end ? 0 : (seenTape_ & 1 ? 1 : -1);
  Serial.print("BOUNDARY six(L->R)=");
  Serial.print(firstSix_);
  Serial.print(end ? ": END of lane (" : (sideTape_ > 0 ? ": SIDE tape LEFT (" : ": SIDE tape RIGHT ("));
  Serial.print(why);
  Serial.println(")");
  note(end ? "TAPE_END" : (sideTape_ > 0 ? "TAPE_L" : "TAPE_R"), 0, 0);
  if (end && !edgeDone_) { edgeDone_ = true; tapeEdgeX(contactX_); }
  if (!end) {
    if (cleanLane_) pivotLane_ = true;   // can still learn from a 2nd side hit
    cleanLane_ = false;
  }
  startReverse();   // stop dead, pause, reverse REVERSE_CM; then U-turn or side step
}

float Supervisor::shiftCm() const {
  float d = fabsf(pl_->nextLaneY() - mo_->y());
  if (d < cfg::SHIFT_MIN_CM) d = cfg::SHIFT_MIN_CM;
  if (d > 2.0f * cfg::LANE_PITCH_CM) d = 2.0f * cfg::LANE_PITCH_CM;
  return d;
}

// Front ultrasonic with the robot's OWN echo taken out. The 2026-12-03 logs
// show the front sensor reporting a steady ~26-34 cm with nothing there (an
// echo off the plow or the floor): the reading stayed the same while the robot
// drove or backed up, and every such reading started an "obstacle". Once that
// steady echo has been identified (phantomCm_), readings within PHANTOM_BAND_CM
// of it are reported as "nothing in range". A real obstacle closer than that
// still shows (the sensor reports the nearest echo).
Reading<float> Supervisor::front() const {
  Reading<float> u = s_.us->rangeCm();
  if (u.ok() && phantomOk_ && fabsf(u.value - phantomCm_) <= cfg::PHANTOM_BAND_CM) u.value = cfg::FAR_CM;
  return u;
}

void Supervisor::setPhantom(float cm, const char* how) {
  phantomCm_ = cm;
  phantomOk_ = true;
  Serial.print("FRONT US own echo at ");
  Serial.print(cm, 1);
  Serial.print(" cm (");
  Serial.print(how);
  Serial.print("): readings ");
  Serial.print(cm - cfg::PHANTOM_BAND_CM, 0);
  Serial.print("-");
  Serial.print(cm + cfg::PHANTOM_BAND_CM, 0);
  Serial.println(" cm now ignored");
  note("ECHO", (int)cm, 0);
}

void Supervisor::note(const char* what, int value, int limit) {
  if (limit) snprintf(note_, sizeof(note_), "%s%d<%d", what, value, limit);
  else if (value) snprintf(note_, sizeof(note_), "%s%d", what, value);
  else snprintf(note_, sizeof(note_), "%s", what);
}

ObsInputs Supervisor::obs() const {
  // The ToF sensor has been removed from the robot (2026-11-26): the front
  // ultrasonic is the only range sensor, the two IR sensors the close guard.
  const Reading<float> u = front();
  const bool irOk = cfg::IR_IN_AVOID && (int32_t)(irMuteUntil_ - millis()) <= 0;
  return {0.0f, false, u.value, u.ok(),
          irOk && s_.ir->left(), irOk && s_.ir->right()};
}

void Supervisor::enter(State s) {
  st_ = s;
  // E_STOP is a pause: the interrupted state continues from the SAME sub-step
  // when it resumes. (Resetting it here made a paused reverse or U-turn start
  // again from its first step - the repeated U_TURN loops in the arena log.)
  if (s != State::E_STOP) sub_ = 0;
  enteredMs_ = millis();
  if (s != State::BOUNDARY_PUSH) irBackoff_ = false;

  switch (s) {
    case State::IDLE:
      mo_->stop();
      break;

    case State::SWEEP:
      echoN_ = 0;
      s_.line->clearLatch();
      // Re-learn each line channel's floor level at the start of every forward
      // run (the floor level moved by several hundred counts during one run).
      s_.line->relearn();
      if (s_.line2) s_.line2->relearn();
      rangeN_ = 0;
      mo_->hold(pl_->laneHeading(), cfg::V_CRUISE);
      break;

    case State::BOUNDARY_PUSH:
      sideTape_ = 0;
      edgeDone_ = virtualBoundary_;
      if (virtualBoundary_) {
        // Obstacle treated as the end of the lane: no tape, just back away.
        pushHdg_ = mo_->targetHeading();
        startReverse();
        break;
      }
      // Real tape. sub 0: keep going (slowly) so the cubes clear the tape and
      // the OTHER side's line module gets its chance to see it; tick() ends
      // this early once both sides have. sub 1: reverse. sub 2: side nudge.
      pushHdg_ = pl_->laneHeading();
      seenTape_ = firstTape_;
      tapeMs_ = millis();
      // Both sides at once = arrived square to the tape: heading IS the lane.
      if (seenTape_ == 3 && squareOk_ && cfg::SQUARE_CORRECT) mo_->setHeading(pushHdg_);
      mo_->straight(pushHdg_, cfg::SQUARE_MAX_CM, cfg::V_SLOW);
      break;

    case State::U_TURN: {
      // The rotations are worked out from the heading ESTIMATE (corrected by
      // the tape squaring), not assumed to be 90 deg, and the shift length
      // from the dead-reckoned y to the next lane's y.
      const float rot1 = pl_->shiftHeading() - mo_->heading();
      const float rot2 = pl_->nextLaneHeading() - pl_->shiftHeading();
      uturnDir_ = (pl_->nextLaneHeading() - pl_->laneHeading()) > 0 ? 1 : -1;
      shiftTapeIgnored_ = false;
      Serial.print("UTURN at");
      printPose(mo_);
      Serial.print(" -> rotate ");
      Serial.print(rot1, 1);
      Serial.print(", shift ");
      Serial.print(shiftCm(), 1);
      Serial.print(" cm to laneY=");
      Serial.print(pl_->nextLaneY(), 1);
      Serial.print(", rotate ");
      Serial.println(rot2, 1);
      mo_->turnTo(pl_->shiftHeading());
      break;
    }

    case State::AVOID:
      cleanLane_ = pivotLane_ = false;   // a detour spoils the U-turn -> squaring comparison
      rejoin_ = 0;
      // STOP and read for CONFIRM_MS before deciding anything (tick()).
      mo_->stop();
      confirming_ = false;
      probe_ = avoidByIr_ ? 0 : 1;   // an IR stop while driving forward is already the confirmation
      probeT_ = millis();
      rawN_ = 0;
      if (avoidByIr_) {
        avoidByIr_ = false;
        const int side = avoidlogic::chooseSide(pl_->sweptSide(), pl_->lanes(), false, false);
        Serial.print("OBSTACLE (IR): detour to the ");
        Serial.println(side > 0 ? "LEFT" : "RIGHT");
        av_->start(pl_->laneHeading(), side, 10.0f);   // IR range: about 10 cm
      }
      confirmMs_ = millis();
      nearN_ = validN_ = 0;
      nearSum_ = 0;
      lastUsMs_ = 0;
      break;

    case State::E_STOP:
      mo_->pause();
      break;

    case State::DONE:
    case State::FAULT:
      mo_->stop();
      drive_->stop();
      break;

    case State::CALIBRATE:
      break;
  }
}

void Supervisor::tick() {
  const bool running =
      st_ == State::SWEEP || st_ == State::BOUNDARY_PUSH ||
      st_ == State::U_TURN || st_ == State::AVOID ||
      st_ == State::E_STOP;

  const ObsInputs in = obs();

  if (running) {
    if (Encoders::stalled()) return fault("ENCODER_STALL");
    if (Battery::level() == Battery::CRITICAL) return fault("BATTERY");
    // (LINE_STUCK is no longer a fault: a robot paused on the tape tripped it.
    // The line sensors only report while driving forward now.)
  }

  Ultrasonic::favourFirst(!mo_->reversing());   // front reads 4x out of 5 unless backing up
  travel_ += hypotf(mo_->x() - lastTX_, mo_->y() - lastTY_);   // distance driven, for own-echo detection
  lastTX_ = mo_->x(); lastTY_ = mo_->y();
  const bool rearNear = rearBlocked();
  if (rearNear) {
    rearClearSince_ = 0;
  } else if (!rearClearSince_) {
    rearClearSince_ = millis();
  }

  if (running && st_ != State::E_STOP) {
    // While backing away from something the IR still sees, the IR must not
    // stop the reverse (the rear ultrasonic still guards it).
    // The IR is only believed while the robot drives FORWARD and has been
    // doing so for IR_BLANK_MS. The 2026-12-03 logs show "IR stop" right
    // after nearly every stop or pivot (the modules misread whenever the
    // motors start or stop), and those stops broke up every manoeuvre.
    // Forward is also the only way the robot can run into what the IR sees.
    const uint32_t nowMs = millis();
    const bool fwd = drive_->cmdLeft() > 3.0f && drive_->cmdRight() > 3.0f;
    if (fwd && !wasMoving_) moveStartMs_ = nowMs;
    wasMoving_ = fwd;
    const bool irMuted = (int32_t)(irMuteUntil_ - nowMs) > 0;
    irFwd_ = s_.ir->any() && fwd && nowMs - moveStartMs_ >= cfg::IR_BLANK_MS && !irMuted;
    // Pushing cubes over the tape: the IR sees the cubes, not an obstacle.
    const bool irStops = irFwd_ && st_ != State::BOUNDARY_PUSH && st_ != State::AVOID && st_ != State::U_TURN;
    if (irStops) {
      if (nowMs - irWinMs_ > cfg::IR_STORM_MS) { irWinMs_ = nowMs; irCount_ = 0; }
      if (++irCount_ >= cfg::IR_STORM_COUNT) {
        irMuteUntil_ = nowMs + cfg::IR_MUTE_MS;
        irCount_ = 0;
        Serial.println("IR ignored for 20 s: it keeps stopping the robot");
      }
      Serial.print("STOP: IR left=");
      Serial.print(s_.ir->left() ? "BLOCKED" : "clear");
      Serial.print(" right=");
      Serial.print(s_.ir->right() ? "BLOCKED" : "clear");
      Serial.print(" (low for 100 ms while driving forward ");
      Serial.print((nowMs - moveStartMs_) / 1000.0f, 1);
      Serial.println(" s)");
      note(s_.ir->left() ? (s_.ir->right() ? "IR_LR" : "IR_L") : "IR_R", 0, 0);
      resume_ = st_;
      rearHold_ = false;
      enter(State::E_STOP);
      return;
    } else if (mo_->reversing() && rearNear) {
      {
        const Reading<float> r = s_.usRear->rangeCm();
        Serial.print("STOP: rear US ");
        Serial.print(r.value, 1);
        Serial.print(" cm < ");
        Serial.print(cfg::REAR_STOP_CM, 0);
        Serial.println(" cm while reversing");
        note("REAR", (int)r.value, (int)cfg::REAR_STOP_CM);
      }
      resume_ = st_;
      rearHold_ = true;
      enter(State::E_STOP);
    }
  }

  if (running && runMs() >= cfg::RUN_LIMIT_MS) {
    enter(State::DONE);
    return;
  }

  MotionResult r = MotionResult::BUSY;

  switch (st_) {
    case State::IDLE:
      if (digitalRead(PIN_START) == LOW) {
        pl_->begin(digitalRead(PIN_SIDE) == LOW, cfg::LANE_PITCH_CM);
        runStartMs_ = millis();
        mo_->setHeading(0.0f);
        enter(State::CALIBRATE);
      }
      return;

    case State::CALIBRATE: {
      // Give the operator time to take their hand away: a hand at the start
      // button is in front of the IR and range sensors.
      if (millis() - enteredMs_ < cfg::START_DELAY_MS || s_.ir->any()) return;
      if (!in.tofOk && !in.usOk && millis() - enteredMs_ < cfg::START_DELAY_MS + 2000) return;

      // The robot is on bare floor here. A line channel that already reads
      // "tape" cannot be trusted, so it is left out for this run instead of
      // stopping the robot. Only if ALL SIX are bad is it a fault.
      const uint8_t b1 = s_.line->floorBad();
      const uint8_t b2 = s_.line2 ? s_.line2->floorBad() : 7;
      s_.line->ignore(b1);
      if (s_.line2) s_.line2->ignore(b2);
      Serial.print("CAL line floor raw m1=");
      for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line->rawValue(i)); Serial.print(i < 2 ? '/' : ' '); }
      Serial.print("m2=");
      for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line2 ? s_.line2->rawValue(i) : 0); Serial.print(i < 2 ? '/' : ' '); }
      Serial.print("ignored m1=");
      Serial.print(b1);
      Serial.print(" m2=");
      Serial.print(b2);
      s_.line->calibrateFloor();
      if (s_.line2) s_.line2->calibrateFloor();
      Serial.print(" on-above m1=");
      for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line->thresholdOn(i)); Serial.print(i < 2 ? '/' : ' '); }
      Serial.print("m2=");
      for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line2 ? s_.line2->thresholdOn(i) : 0); Serial.print(i < 2 ? '/' : '\n'); }
      if (b1 == 7 && b2 == 7) return fault("LINE_BASELINE");
      squareOk_ = b1 != 7 && b2 != 7;   // need one live channel on each side

      if (!in.tofOk && !in.usOk) return fault("NO_RANGE_SENSOR");
      // Start corner = pose origin. Edges are learned as the tape is met.
      mo_->setPose(0.0f, 0.0f);
      edgeFarOk_ = edgeNearOk_ = edgeYOk_ = false;
      lineShown_ = earlyTapeShown_ = false;
      enter(State::SWEEP);
      newLane();
      return;
    }

    case State::SWEEP:
      // Slow down when something is within SLOW_CM (or the range is unknown),
      // so the stop at AVOID_CM is short and on time.
      // Slow down only when something within SLOW_CM is actually getting
      // closer. The front ultrasonic often reports a steady 34-52 cm with
      // nothing there (an echo off the plow or the floor, 2026-12-03 log): a
      // real obstacle's range drops as the robot drives at it, that echo does not.
      {
        // Own-echo detection: the RAW range stays within 3 cm over 10 cm of
        // driving -> it is not out there in front, it moves with the robot.
        const Reading<float> raw = s_.us->rangeCm();
        if (raw.ok() && raw.tMs != echoUsMs_ && raw.value < 100.0f) {
          echoUsMs_ = raw.tMs;
          echoR_[echoIdx_] = raw.value;
          echoS_[echoIdx_] = travel_;
          echoIdx_ = (echoIdx_ + 1) % 10;
          if (echoN_ < 10) echoN_++;
          if (echoN_ == 10) {
            float lo = 999, hi = 0, sum = 0;
            for (int k = 0; k < 10; k++) { lo = fminf(lo, echoR_[k]); hi = fmaxf(hi, echoR_[k]); sum += echoR_[k]; }
            const float span = echoS_[(echoIdx_ + 9) % 10] - echoS_[echoIdx_];
            const float mean = sum / 10;
            if (span >= 10.0f && hi - lo <= 3.0f && (!phantomOk_ || fabsf(mean - phantomCm_) > cfg::PHANTOM_BAND_CM))
              setPhantom(mean, "steady while driving 10 cm");
          }
        }
        const Reading<float> u = front();
        if (u.ok() && u.tMs != slowUsMs_) {
          slowUsMs_ = u.tMs;
          rangeHist_[rangeIdx_] = u.value;
          rangeIdx_ = (rangeIdx_ + 1) % 8;
          if (rangeN_ < 8) rangeN_++;
        }
        bool closing = false;
        if (rangeN_ == 8) {
          const float now = rangeHist_[(rangeIdx_ + 7) % 8], then = rangeHist_[rangeIdx_];
          closing = now < cfg::SLOW_CM && then - now > 3.0f;   // ~0.3 s of readings
        }
        mo_->hold(pl_->laneHeading(), (!in.usOk || closing) ? cfg::V_SLOW : cfg::V_CRUISE);
      }

      // Any of the six channels ends the forward sweep. Which SIDE saw it
      // first is remembered: BOUNDARY_PUSH uses it to work out the angle.
      if (!lineShown_ && s_.line->learned()) {
        lineShown_ = true;
        Serial.print("LINE learned floor/on m1=");
        for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line->floorLevel(i)); Serial.print('/'); Serial.print(s_.line->thresholdOn(i)); Serial.print(' '); }
        Serial.print("m2=");
        for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line2 ? s_.line2->floorLevel(i) : 0); Serial.print('/'); Serial.print(s_.line2 ? s_.line2->thresholdOn(i) : 0); Serial.print(' '); }
        Serial.println();
      }
      // Started in a corner: the side tape is right beside the robot. Nothing in
      // the first LANE0_IGNORE_CM of the run can be the far end.
      if (tape() && pl_->lanes() == 0 &&
          hypotf(mo_->x() - laneX0_, mo_->y() - laneY0_) < cfg::LANE0_IGNORE_CM) {
        if (!earlyTapeShown_) { earlyTapeShown_ = true; Serial.println("TAPE ignored: too close to the start corner"); }
      } else if (tape()) {
        virtualBoundary_ = false;
        firstTape_ = tape();
        Serial.print("TAPE six(L->R)=");
        Serial.print(line6());
        Serial.print(" level m1=");
        for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line->level(i)); Serial.print(i < 2 ? '/' : ' '); }
        Serial.print("m2=");
        for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line2 ? s_.line2->level(i) : 0); Serial.print(i < 2 ? '/' : ' '); }
        Serial.print("tape at >= m1=");
        for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line->thresholdOn(i)); Serial.print(i < 2 ? '/' : ' '); }
        Serial.print("m2=");
        for (uint8_t i = 0; i < 3; i++) { Serial.print(s_.line2 ? s_.line2->thresholdOn(i) : 0); Serial.print(i < 2 ? '/' : '\n'); }
        contactX_ = mo_->x();   // committed as an END edge once both sides confirm
        firstSix_ = line6();
        contactY_ = mo_->y();
        enter(State::BOUNDARY_PUSH);
        return;
      }

      // Backstop for a MISSED tape: the pose says the sensors are already past
      // where this edge was seen before (or the first lane ran LANE_MAX_CM).
      // Treat it as the lane end: back away and U-turn, no push.
      if (overrun() > 0.0f) {
        Serial.print("NO TAPE but pose says past the edge:");
        printPose(mo_);
        Serial.println(" -> lane end");
        virtualBoundary_ = true;
        enter(State::BOUNDARY_PUSH);
        return;
      }

      if (avoidlogic::classify(in) == ObsAction::AVOID) {
        Serial.print("AVOID? front US ");
        Serial.print(in.usCm, 1);
        Serial.print(" cm < ");
        Serial.print(cfg::AVOID_CM, 0);
        Serial.println(" cm -> stop, back up to check it is real");
        note("US", (int)in.usCm, (int)cfg::AVOID_CM);
        enter(State::AVOID);
        return;
      }

      r = mo_->update();
      break;

    case State::BOUNDARY_PUSH:
      if (sub_ == 0) {
        const uint8_t t = tape();
        const float pushed = cfg::V_SLOW * (millis() - tapeMs_) * 1e-3f;  // cm since first hit
        if (squareOk_ && seenTape_ != 3 && (seenTape_ | t) == 3) {
          // The second side has just reached the tape. The distance driven
          // since the first side did, over the gap between the two modules,
          // is the angle the robot arrived at.
          float deg = atan2f(pushed, cfg::LINE_SIDE_GAP_CM) * 57.2957795f;
          if (deg > cfg::SQUARE_MAX_DEG) deg = cfg::SQUARE_MAX_DEG;
          if (deg < cfg::SQUARE_MIN_DEG) deg = 0.0f;   // within timing noise: square enough
          // LEFT first = nose pointing to the RIGHT of square (CW, negative).
          const float trueHdg = pushHdg_ + (firstTape_ == 1 ? -deg : deg);
          // A lane straight out of a U-turn arrives off by (mostly) how much
          // that U-turn over/under-rotated: learn the real pivot rate from it.
          // Learning the pivot RATE from it is kept (small, gradual, no turn of
          // its own); re-aiming the robot from one reading is not.
          if (deg > 0.0f && deg <= 10.0f) learnPivot(trueHdg - mo_->heading());
          if (cfg::SQUARE_CORRECT) {
            // The same error bent the whole lane: move the track sideways too.
            mo_->rotateTrack(laneX0_, laneY0_, (trueHdg - mo_->heading()) * cfg::SQUARE_Y_GAIN);
            mo_->setHeading(trueHdg);
          }
          Serial.print("SQUARE first=");
          Serial.print(firstTape_ == 1 ? 'L' : 'R');
          Serial.print(" off by deg=");
          Serial.println(deg, 1);
        }
        seenTape_ |= t;
        // Both sides on the tape = it is the END of the lane (a side boundary
        // only ever shows on one side): learn or re-reference x from it.
        if (!edgeDone_ && seenTape_ == 3) {
          edgeDone_ = true;
          tapeEdgeX(contactX_);
        }
        if (seenTape_ == 3 && pushed >= cfg::PUSH_EXTRA_CM) { decideBoundary(); return; }
        // Only one module working: waiting for "the other side" is pointless.
        if (!squareOk_ && pushed >= cfg::PUSH_EXTRA_CM) { decideBoundary(); return; }
      }
      if (sub_ == 3 && tape()) {   // ran into tape while side-stepping: end the lane
        Serial.println("TAPE during side step -> lane end");
        virtualBoundary_ = true;
        enter(State::BOUNDARY_PUSH);
        return;
      }
      r = mo_->update();
      if (r == MotionResult::DONE) {
        if (sub_ == 0) {
          decideBoundary();   // pushed SQUARE_MAX_CM: decide end or side from what was seen
        } else if (sub_ == 1) {
          if (sideTape_) {
            // Side boundary: step SIDESTEP_CM away from it and carry on parallel.
            Serial.print(sideTape_ > 0 ? "SIDE tape LEFT: step right" : "SIDE tape RIGHT: step left");
            // Same side again in this lane: after stepping SIDESTEP_CM away the
            // robot drifted back onto it over the distance driven in between,
            // so its heading is off by atan(step / that distance). Measured,
            // not guessed: one false tape cannot do this.
            const float along = (contactX_ - laneX0_) * cosf(pushHdg_ * kDegToRad) +
                                (contactY_ - laneY0_) * sinf(pushHdg_ * kDegToRad);
            sideFix_ = 0.0f;
            if (lastSide_ == sideTape_ && along - lastSideAlong_ > 10.0f) {
              sideFix_ = atan2f(cfg::SIDESTEP_CM, along - lastSideAlong_) / kDegToRad;
              if (sideFix_ > cfg::SQUARE_MAX_DEG) sideFix_ = cfg::SQUARE_MAX_DEG;
              Serial.print(", heading was off ");
              Serial.print(sideFix_, 1);
              Serial.print(" deg");
              if (pivotLane_) { pivotLane_ = false; cleanLane_ = true; learnPivot(sideTape_ * sideFix_); }
            }
            Serial.println();
            lastSide_ = sideTape_;
            lastSideAlong_ = along;
            mo_->turnTo(pushHdg_ - sideTape_ * cfg::SIDESTEP_DEG);
            sub_ = 2;
          } else {
            enter(State::U_TURN);
          }
        } else if (sub_ == 2) {
          mo_->straight(mo_->targetHeading(),
                        cfg::SIDESTEP_CM / sinf(cfg::SIDESTEP_DEG * kDegToRad), cfg::V_SLOW);
          sub_ = 3;
        } else if (sub_ == 3) {
          // Tape on the LEFT = nose was CCW of the lane by sideFix_: say so, so
          // squaring up to the lane heading also takes that error out.
          if (sideFix_ > 0) mo_->setHeading(mo_->heading() + sideTape_ * sideFix_);
          mo_->turnTo(pushHdg_);
          sub_ = 4;
        } else {
          pl_->setLaneY(mo_->y());   // this lane now runs here
          enter(State::SWEEP);
        }
        return;
      }
      break;

    case State::U_TURN:
      // The sideways shift drives forward: never into something in the way.
      // Cut the shift short and turn into the next lane from here.
      if (sub_ == 1 && (avoidlogic::classify(in) == ObsAction::AVOID || irFwd_)) mo_->skipRest();

      // During the sideways shift, any of the six channels means side tape.
      if (sub_ == 1 && tape() && !shiftTapeIgnored_) {
        // Simple, predictable rule (2026-11-26): at the side tape, back off,
        // turn into the next lane as usual, and from then on step the lanes
        // back the other way. (The old rule rotated the whole lane pattern 90
        // degrees and drove a 'long shift', which with timed turns and noisy
        // sensors left the robot not knowing where it was in the sweep.)
        if (!tapeEdgeY()) {          // implausible: carry on with the shift
          shiftTapeIgnored_ = true;
        } else {
          sub_ = 4;
          sideHit_ = true;
          backUp(mo_->targetHeading());
          return;
        }
      }

      r = mo_->update();
      if (r == MotionResult::DONE) {
        switch (sub_) {
          case 0:
            s_.line->clearLatch();
            mo_->straight(pl_->shiftHeading(),
                          pl_->longShift() ? 400.0f : shiftCm(),
                          cfg::V_SHIFT);
            sub_ = 1;
            break;

          case 1:
          case 4:
            mo_->turnTo(pl_->nextLaneHeading());
            sub_ = 2;
            break;

          case 2:
            pl_->laneDone();
            if (sideHit_) {
              // Far side reached: this lane starts where the robot really is,
              // and the return pass steps back interleaved half a pitch.
              pl_->setLaneY(mo_->y());
              pl_->reverseShift();
              sideHit_ = false;
              Serial.println("SIDE reached: return pass, half-pitch offset");
            }
            enter(State::SWEEP);
            newLane();
            cleanLane_ = true;
            break;

          case 3:
            mo_->turnTo(pl_->laneHeading());
            sub_ = 5;
            break;

          default:
            enter(State::SWEEP);
            break;
        }
        return;
      }
      break;

    case State::AVOID: {
      if (probe_) {
        // Is it real? Read at rest, back up PROBE_CM, read again. A real
        // obstacle is now ~PROBE_CM further away; the robot's own echo is not.
        const Reading<float> u = s_.us->rangeCm();     // RAW: the own echo must show here
        const bool fresh = u.tMs != lastUsMs_;
        if (fresh) lastUsMs_ = u.tMs;
        if (probe_ == 2) {
          if (mo_->update() == MotionResult::DONE) { probe_ = 3; probeT_ = millis(); rawN_ = 0; }
          return;
        }
        if (fresh && u.ok() && rawN_ < 16) raw_[rawN_++] = u.value;
        if (millis() - probeT_ < cfg::PROBE_READ_MS) return;
        float med = -1;
        if (rawN_) {
          for (int i = 1; i < rawN_; i++) { float k = raw_[i]; int j = i - 1; while (j >= 0 && raw_[j] > k) { raw_[j + 1] = raw_[j]; j--; } raw_[j + 1] = k; }
          med = raw_[rawN_ / 2];
        }
        if (probe_ == 1) {
          probeR0_ = med;
          if (med < 0 || med > cfg::AVOID_CM + 10.0f) {
            Serial.print("AVOID check: front US now ");
            Serial.print(med, 1);
            Serial.println(" cm at rest -> nothing there, carry on");
            probe_ = 0;
            enter(State::SWEEP);
            return;
          }
          probeX_ = mo_->x(); probeY_ = mo_->y();
          mo_->straight(pl_->laneHeading(), -cfg::PROBE_CM, cfg::V_SLOW);
          probe_ = 2;
          return;
        }
        // probe_ == 3: compare
        probe_ = 0;
        const float backed = hypotf(mo_->x() - probeX_, mo_->y() - probeY_);
        const float d = med - probeR0_;
        const bool real = med > 0 && d >= 0.5f * backed && d <= 1.8f * backed + 2.0f;
        Serial.print("AVOID check: backed ");
        Serial.print(backed, 1);
        Serial.print(" cm, front US ");
        Serial.print(probeR0_, 1);
        Serial.print(" -> ");
        Serial.print(med, 1);
        Serial.print(" cm (");
        Serial.print(d >= 0 ? "+" : "");
        Serial.print(d, 1);
        Serial.print(")");
        if (real) {
          const int side = avoidlogic::chooseSide(pl_->sweptSide(), pl_->lanes(), in.irL, in.irR);
          Serial.print(": REAL obstacle -> detour to the ");
          Serial.println(side > 0 ? "LEFT" : "RIGHT");
          note("OBST", (int)med, 0);
          av_->start(pl_->laneHeading(), side, med);
        } else {
          Serial.println(": did not move with the robot -> its own echo");
          setPhantom(probeR0_, "did not change when backing up");
          enter(State::SWEEP);
        }
        return;
      }
      if (confirming_) {
        // Standing still: count the fresh front readings that say "near".
        const Reading<float> u = s_.us->rangeCm();
        if (u.ok() && u.tMs != lastUsMs_) {
          lastUsMs_ = u.tMs;
          validN_++;
          if (u.value < cfg::AVOID_CM) { nearN_++; nearSum_ += u.value; }
        }
        if (millis() - confirmMs_ < cfg::CONFIRM_MS) return;
        confirming_ = false;
        if (nearN_ >= 2 && 2 * nearN_ >= validN_) {
          const int side = avoidlogic::chooseSide(pl_->sweptSide(), pl_->lanes(), in.irL, in.irR);
          Serial.print("OBSTACLE confirmed (");
          Serial.print(nearN_); Serial.print('/'); Serial.print(validN_);
          Serial.print(" readings near): detour to the ");
          Serial.println(side > 0 ? "LEFT" : "RIGHT");
          av_->start(pl_->laneHeading(), side, nearSum_ / nearN_);
        } else {
          Serial.print("OBSTACLE not confirmed (");
          Serial.print(nearN_); Serial.print('/'); Serial.print(validN_);
          Serial.println(" readings near): carry on");
          enter(State::SWEEP);
        }
        return;
      }
      if (rejoin_) {
        // Detour done: angling back onto the lane line (see startRejoin()).
        if (tape() || irFwd_) { rejoin_ = 0; virtualBoundary_ = true; enter(State::BOUNDARY_PUSH); return; }
        if (mo_->update() != MotionResult::DONE) return;
        if (rejoin_ == 1) { mo_->straight(mo_->targetHeading(), rejoinCm_, cfg::V_SLOW); rejoin_ = 2; }
        else if (rejoin_ == 2) { mo_->turnTo(pl_->laneHeading()); rejoin_ = 3; }
        else { rejoin_ = 0; enter(State::SWEEP); }
        return;
      }
      if (irFwd_) {
        Serial.print("DETOUR stopped: IR left=");
        Serial.print(s_.ir->left() ? "BLOCKED" : "clear");
        Serial.print(" right=");
        Serial.print(s_.ir->right() ? "BLOCKED" : "clear");
        Serial.println(" while driving forward -> give up, back off, next lane");
        note("IR_DETOUR", 0, 0);
      }
      const AvoidResult a = (tape() || irFwd_)
          ? AvoidResult::GIVE_UP
          : av_->update(*mo_, in);

      if (a == AvoidResult::DONE) {
        // The box-step should end on the lane line; if the pose says it did
        // not (a leg was cut short, a pause...), get back onto it first.
        if (!startRejoin()) enter(State::SWEEP);
      } else if (a == AvoidResult::GIVE_UP) {
        virtualBoundary_ = true;
        enter(State::BOUNDARY_PUSH);
      }
      return;
    }

    case State::E_STOP: {
      const uint32_t waited = millis() - enteredMs_;
      const bool irClear = s_.ir->clearMs() >= cfg::IR_CLEAR_MS;
      const bool rearClear =
          !rearHold_ ||
          (rearClearSince_ && millis() - rearClearSince_ >= cfg::IR_CLEAR_MS);

      // A held front IR signal keeps the motors stopped, but not for ever:
      // after ESTOP_AVOID_MS the object is not going away (a fixed box), so
      // back away from it and take the next lane, as for any blocked lane.
      if (!irClear) {
        if (!rearHold_ && waited > cfg::ESTOP_AVOID_MS) {
          // The stop came from the IR while driving forward (the only time it
          // is believed), and it has not cleared: something low or close is
          // there that the ultrasonic may not see. Detour round it.
          {
            const Reading<float> u = front();
            Serial.print("IR still BLOCKED after 3 s (left=");
            Serial.print(s_.ir->left() ? "BLOCKED" : "clear");
            Serial.print(" right=");
            Serial.print(s_.ir->right() ? "BLOCKED" : "clear");
            Serial.print(", front US ");
            Serial.print(u.ok() ? u.value : -1.0f, 1);
            Serial.println(" cm): obstacle -> detour");
          }
          avoidByIr_ = true;
          enter(State::AVOID);
        }
        return;
      }

      if (rearHold_ && !rearClear && waited <= cfg::ESTOP_AVOID_MS) return;   // still something behind
      Serial.print("STOP over after ");
      Serial.print(waited / 1000.0f, 1);
      Serial.print(" s: ");
      if (!rearHold_) Serial.println("IR left and right clear -> carry on");
      else if (rearClear) Serial.println("rear US clear -> carry on");
      else Serial.println("rear still blocked after 3 s -> skip the rest of the back-up");
      tapeMs_ += waited;   // a pause is not distance driven (tape squaring)
      if (rearHold_) {
        st_ = resume_;
        rearHold_ = false;
        if (rearClear) mo_->resume();
        else mo_->skipRest();
      } else if (resume_ == State::SWEEP) {
        // Front IR interrupted a sweep and has now cleared (something passed
        // by): carry on. A thing still in the way is caught by the range
        // sensors (AVOID) or, if the IR stays blocked, by the back-off above.
        enter(State::SWEEP);
      } else {
        st_ = resume_;
        mo_->resume();
        if (st_ == State::AVOID && confirming_) { confirmMs_ = millis(); nearN_ = validN_ = 0; nearSum_ = 0; }
      }
      return;
    }

    case State::DONE:
    case State::FAULT:
      drive_->stop();
      return;
  }

  if (r == MotionResult::FAILED) fault("STALL");
}