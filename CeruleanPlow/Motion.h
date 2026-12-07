// Motion.h — non-blocking motion primitives (NN, U10).
//
// Two ways of deciding a move is finished, chosen by ODOMETRY_ENCODERS in
// Config.h:
//   TIMED (default)  pivots run for |angle| / PIVOT_DEG_PER_S, distances for
//                    |distance| / speed. Motion keeps its own heading estimate,
//                    corrected at every lane end by the tape (setHeading()).
//   ENCODERS         encoder heading + encoder pulse distances, as before.
#pragma once
#include "Drive.h"
#include "Encoders.h"

enum class MotionResult : uint8_t { BUSY, DONE, FAILED };

class Motion {
 public:
  void begin(Drive* d) { drive_ = d; }
  void hold(float headingDeg, float speedCmS);                 // continuous (SWEEP)
  void straight(float headingDeg, float distCm, float speed);  // dist < 0 = reverse
  void turnTo(float headingDeg);                               // in place
  void stop();
  void pause();   // E_STOP: halt, remember what was in progress
  void resume();  // continue the remaining part of the primitive
  void skipRest(); // give up the paused primitive: next update() returns DONE
  MotionResult update();  // call at 50 Hz
  float targetHeading() const { return tgtHdg_; }
  float heading() const;           // best estimate of where the robot points
  void setHeading(float deg);      // re-reference (start button, tape squaring)
  bool reversing() const { return mode_ == STRAIGHT && speed_ < 0 && !paused_; }

  // Dead reckoning (robot centre, cm; x along the first lane, y to the left).
  // integrate() is called once per 20 ms control slot, after drive.update():
  // it advances the pose by the commanded wheel speeds along heading().
  // In-place pivots (left = -right) do not move the centre.
  void integrate(float dtS);
  float x() const { return x_; }
  float y() const { return y_; }
  void setPose(float x, float y) { x_ = x; y_ = y; }
  void setX(float x) { x_ = x; }
  void setY(float y) { y_ = y; }
  // Rotate the path driven since (ox, oy) by deg about that point: used when
  // the tape shows the heading estimate was wrong for the whole lane.
  void rotateTrack(float ox, float oy, float deg);
  // Timed pivots: real rate = PIVOT_DEG_PER_S x pivotScale (learned on the run).
  float pivotScale() const { return pivotScale_; }
  void setPivotScale(float k) { pivotScale_ = k < 0.5f ? 0.5f : k > 1.6f ? 1.6f : k; }
  // Real distance / modelled distance (PWM_PER_CMS). Timed straight moves are
  // stretched by it so they cover the distance asked for, and the pose uses it.
  float odoScale() const { return odoScale_; }
  void setOdoScale(float k) { odoScale_ = k < 0.5f ? 0.5f : k > 1.6f ? 1.6f : k; }

 private:
  enum Mode : uint8_t { IDLE, HOLD, STRAIGHT, TURN };
  float pulsesDone() const;
  void settle();                   // timed: bank the part of a pivot already done
  bool needsPause(float newSpeed) const;
  Drive* drive_ = nullptr;
  Mode mode_ = IDLE;
  bool paused_ = false, skip_ = false;
  float tgtHdg_ = 0, speed_ = 0, pulsesLeft_ = 0;
  float est_ = 0;                  // timed: heading estimate, degrees CCW +
  float x_ = 0, y_ = 0;            // dead-reckoned position of the robot centre, cm
  float pivotScale_ = 1.0f;
  float odoScale_ = cfg::ODO_SCALE;
  float pivotRate() const { return cfg::PIVOT_DEG_PER_S * pivotScale_; }
  int8_t turnDir_ = 1;             // timed: +1 CCW, -1 CW
  uint32_t leftMs_ = 0;            // timed: run time still owed by this primitive
  uint32_t encBaseL_ = 0, encBaseR_ = 0, startMs_ = 0, limitMs_ = 0;
};
