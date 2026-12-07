// Planner.h — boustrophedon lane sequencer (OB, U11). Pure C++ (no Arduino
// calls) so it is unit-tested on a PC: see tests/host_tests.cpp.
//
// Headings are absolute, unwrapped degrees (CCW +), 0 = start heading.
// One U-turn = turnTo(shiftHeading) -> straight(shift) -> turnTo(nextLaneHeading).
//
// End-band fix: with a front plow, every lane starts with the robot's body in
// the end band, so in each lane strip one ~25 cm end band is never pushed out
// (~9 % of the arena, found in the U11 simulation). When the side tape ends a
// pass, the next pass runs at 90°: its first lane runs along one end band, then
// a single LONG shift (until tape) jumps to the opposite edge to clear the other
// end band, after which normal pitch shifts resume back across the arena.
#pragma once

class Planner {
 public:
  // Lanes also have a target y (cm, y = left of the first lane, start lane y = 0):
  // lane k sits k pitches away from the start edge. The supervisor drives each
  // shift by (nextLaneY - dead-reckoned y), so spacing errors do not add up.
  void begin(bool firstShiftLeft, float pitchCm = 16.0f) {
    lane_ = 0.0f;
    shift_ = firstShiftLeft ? 90.0f : -90.0f;
    lanes_ = 0;
    pass_ = 1;
    longShift_ = false;
    pitch_ = pitchCm;
    step_ = firstShiftLeft ? 1 : -1;
    side0_ = step_;
    laneY_ = 0.0f;
    half_ = false;
  }
  float laneY() const { return laneY_; }
  // +1: the arena lies to +y (left of the first lane), -1: to -y.
  int arenaSide() const { return side0_; }
  float nextLaneY() const { return laneY_ + step_ * pitch_ * (half_ ? 0.5f : 1.0f); }
  // The lane actually started somewhere else (side tape cut the shift short).
  void setLaneY(float y) { laneY_ = y; }
  float laneHeading() const { return lane_; }
  float shiftHeading() const { return shift_; }
  float nextLaneHeading() const { return lane_ + 2.0f * (shift_ - lane_); }
  // true: drive the shift until the tape (the supervisor reverses, then turns)
  bool longShift() const { return longShift_; }
  // Side the swept area lies on, relative to the current lane (+1 left / -1 right).
  int sweptSide() const { return (shift_ - lane_) > 0 ? -1 : 1; }

  void laneDone() {           // U-turn finished
    laneY_ = nextLaneY();
    half_ = false;
    lane_ = nextLaneHeading();
    lanes_++;
    if (longShift_) {         // now at the far edge: shift back the other way
      longShift_ = false;
      shift_ = lane_ + wrap180(shift_ + 180.0f - lane_);
    }
  }
  // Called while facing shiftHeading() at the side tape (normal shift only).
  void sideBoundary() {
    float oldLane = lane_;
    lane_ = shift_ + 180.0f;
    shift_ = oldLane + 180.0f;
    lanes_++;
    pass_++;
    longShift_ = true;
  }
  // Side tape met during a lane shift (simple mode): the next lanes step back
  // the other way across the arena. Lane direction itself is unchanged.
  // The return pass is offset HALF a pitch, so it runs down the middle of the
  // overlaps of the first pass instead of repeating its lanes exactly.
  void reverseShift() {
    shift_ = 2.0f * lane_ - shift_;
    longShift_ = false;
    step_ = -step_;
    half_ = true;
    pass_++;
  }
  int lanes() const { return lanes_; }
  int pass() const { return pass_; }

 private:
  static float wrap180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
  }
  float lane_ = 0.0f, shift_ = 90.0f;
  int lanes_ = 0, pass_ = 1;
  bool longShift_ = false;
  float pitch_ = 16.0f, laneY_ = 0.0f;
  int step_ = 1;          // +1: lanes step to +y (left of the first lane)
  int side0_ = 1;
  bool half_ = false;     // next shift is half a pitch (start of a return pass)
};
