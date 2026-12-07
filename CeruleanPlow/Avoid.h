// Avoid.h — box-step detour executor for the AVOID state (SK, U12).
//   reverse -> turn 90° to side -> [clear?] side-step -> turn back to lane
//   -> [clear?] pass -> turn 90° in -> side-step back -> turn to lane -> DONE
// Blocked on the first side: try the other side once. Blocked again, or blocked
// while passing: GIVE_UP (supervisor treats the obstacle as a virtual boundary).
#pragma once
#include "AvoidLogic.h"
#include "Motion.h"

enum class AvoidResult : uint8_t { BUSY, DONE, GIVE_UP };

class Avoid {
 public:
  // obstacleCm: how far ahead it was when the robot stopped (sets the pass length)
  void start(float laneHeading, int side, float obstacleCm);
  AvoidResult update(Motion& m, const ObsInputs& in);

 private:
  enum Step : uint8_t { REVERSE, TURN_OUT, CHECK_OUT, SIDE_OUT, TURN_BACK, CHECK_PASS,
                        PASS, TURN_IN, SIDE_IN, TURN_LANE };
  void enter(Step s, Motion& m);
  Step step_ = REVERSE;
  float lane_ = 0, passCm_ = 80;
  int side_ = 1;
  bool triedOther_ = false, started_ = false;
  uint32_t t0_ = 0;
  uint8_t nearTicks_ = 0;
  uint16_t blockedTicks_ = 0;     // CHECK: ticks that did not read clear
};
