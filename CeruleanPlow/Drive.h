// Drive.h — motor driver handler (AF, U1). Commands are in cm/s, capped at V_MAX.
#pragma once
#include "Config.h"
#include "Health.h"

class Drive {
 public:
  void begin();
  // Sets target wheel speeds (+ = forward). Out-of-cap values are clamped and
  // reported as OUT_OF_RANGE; NaN stops the robot and returns BAD_ARG.
  Err setVelocity(float leftCmS, float rightCmS);
  void stop();  // immediate, no ramp
  // 50 Hz: ramps toward target; derates if encoders measure > V_TRIP.
  void update(float measLeftCmS, float measRightCmS, float dtS);
  float cmdLeft() const { return cmdL_; }
  float cmdRight() const { return cmdR_; }
  bool derated() const { return scale_ < 1.0f; }

 private:
  void write(float vL, float vR);
  float tgtL_ = 0, tgtR_ = 0, cmdL_ = 0, cmdR_ = 0, scale_ = 1.0f;
};
