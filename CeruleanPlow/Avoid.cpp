#include <Arduino.h>
#include "Avoid.h"
#include "Config.h"

void Avoid::start(float laneHeading, int side, float obstacleCm) {
  lane_ = laneHeading;
  passCm_ = obstacleCm + cfg::AVOID_REVERSE_CM + cfg::DETOUR_BOX_CM + cfg::ROBOT_LEN_CM;
  side_ = side;
  triedOther_ = false;
  started_ = false;
  step_ = REVERSE;
  nearTicks_ = 0;
}

void Avoid::enter(Step s, Motion& m) {
  step_ = s;
  t0_ = millis();
  const float out = lane_ + 90.0f * side_;
  switch (s) {
    case REVERSE:   m.straight(lane_, -cfg::AVOID_REVERSE_CM, cfg::V_AVOID); break;
    case TURN_OUT:  m.turnTo(out); break;
    case SIDE_OUT:  m.straight(out, cfg::DETOUR_SIDE_CM, cfg::V_AVOID); break;
    case TURN_BACK: m.turnTo(lane_); break;
    case PASS:      m.straight(lane_, passCm_, cfg::V_AVOID); break;
    case TURN_IN:   m.turnTo(lane_ - 90.0f * side_); break;
    case SIDE_IN:   m.straight(lane_ - 90.0f * side_, cfg::DETOUR_SIDE_CM, cfg::V_AVOID); break;
    case TURN_LANE: m.turnTo(lane_); break;
    case CHECK_OUT: case CHECK_PASS: m.stop(); blockedTicks_ = 0; break;  // settle, take fresh readings
  }
}

AvoidResult Avoid::update(Motion& m, const ObsInputs& in) {
  if (!started_) { started_ = true; enter(REVERSE, m); }

  if (step_ == CHECK_OUT || step_ == CHECK_PASS) {
    // Stand still and look for CHECK_MS (several fresh pings), not one reading:
    // clear only if no tick in that time said "not clear".
    if (millis() - t0_ < 150) return AvoidResult::BUSY;      // let the robot settle first
    if (!avoidlogic::frontClear(in)) blockedTicks_++;
    if (millis() - t0_ < 150 + cfg::CHECK_MS) return AvoidResult::BUSY;
    Serial.print(step_ == CHECK_OUT ? "DETOUR check (side): front US " : "DETOUR check (pass): front US ");
    Serial.print(in.usOk ? in.usCm : -1.0f, 1);
    Serial.print(" cm, need > ");
    Serial.print(avoidlogic::CLEAR_CM, 0);
    Serial.println(blockedTicks_ == 0 ? " for 0.6 s -> clear" : " for 0.6 s -> BLOCKED");
    if (blockedTicks_ == 0) {
      enter(step_ == CHECK_OUT ? SIDE_OUT : PASS, m);
      return AvoidResult::BUSY;
    }
    if (step_ == CHECK_OUT && !triedOther_) {
      triedOther_ = true; side_ = -side_;
      enter(TURN_OUT, m);
      return AvoidResult::BUSY;
    }
    Serial.println("DETOUR: both sides blocked -> give up, back off, next lane");
    m.stop();
    return AvoidResult::GIVE_UP;
  }

  // Something new ahead while moving forward on a detour leg -> give up. One
  // odd echo is not enough: it must read near for NEAR_TICKS control ticks in a
  // row (two or more fresh pings).
  const bool leg = step_ == SIDE_OUT || step_ == PASS || step_ == SIDE_IN;
  nearTicks_ = (leg && avoidlogic::classify(in) == ObsAction::AVOID) ? nearTicks_ + 1 : 0;
  if (nearTicks_ >= 5) {
    Serial.print("DETOUR stopped: front US ");
    Serial.print(in.usCm, 1);
    Serial.print(" cm < ");
    Serial.print(avoidlogic::AVOID_CM, 0);
    Serial.println(" cm on a detour leg -> give up, back off, next lane");
    m.stop();
    return AvoidResult::GIVE_UP;
  }

  MotionResult r = m.update();
  if (r == MotionResult::FAILED) return AvoidResult::GIVE_UP;
  if (r == MotionResult::BUSY) return AvoidResult::BUSY;
  switch (step_) {  // DONE: next leg
    case REVERSE:   enter(TURN_OUT, m); break;
    case TURN_OUT:  enter(CHECK_OUT, m); break;
    case SIDE_OUT:  enter(TURN_BACK, m); break;
    case TURN_BACK: enter(CHECK_PASS, m); break;
    case PASS:      enter(TURN_IN, m); break;
    case TURN_IN:   enter(SIDE_IN, m); break;
    case SIDE_IN:   enter(TURN_LANE, m); break;
    case TURN_LANE: return AvoidResult::DONE;
    default: break;
  }
  return AvoidResult::BUSY;
}
