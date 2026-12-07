// LineSensor.h — 3-channel downward line follower for the boundary tape (OB, U3).
// DFRobotShop Rover Line Follower: analog QRE1113 outputs.
//
// Arena log 2026-11-26: with the motors running every channel reads 250-450
// counts HIGHER than at rest (motor noise on the analog lines), which is about
// as big as the tape signal itself. A threshold taken at rest therefore fired
// on bare floor the moment the robot moved. So:
//   * each sample is an average of several ADC reads, then smoothed (~30 ms);
//   * each channel has its OWN floor level, learned WHILE DRIVING FORWARD
//     (first LINE_LEARN_MS of forward motion after the start, robot on bare
//     floor), then tracked slowly;
//   * tape = the channel has risen LINE_ON_FRAC of the way from that floor
//     level toward LINE_DARK_COUNTS, for 3 samples in a row;
//   * detection is armed only while driving forward (setDriving), because
//     reversing and pivoting shift the readings by a different amount.
// Before calibrateFloor() (bring-up tests) the fixed LINE_TH_ON/OFF pair is used.
// LINE_MODE (Config.h) picks how the on-level is set once calibrated; mode 2
// (default) = learned floor + a per-channel margin.
#pragma once
#include "Health.h"

class LineSensor {
 public:
  void begin(uint8_t pinL, uint8_t pinC, uint8_t pinR);
  void update();                    // call at 100 Hz
  void setDriving(bool forward);    // call before update(): both sides commanded forward
  bool onLine() const { return mask_ != 0; }
  uint8_t mask() const { return mask_; }    // bit0 L, bit1 C, bit2 R (debounced)
  int8_t firstSide() const { return first_; }
  void clearLatch() { first_ = 0; latched_ = false; }
  bool baselineOk() const;
  uint8_t floorBad() const;         // channels at tape level (fixed LINE_TH_ON) right now
  void ignore(uint8_t bits) { ignore_ = bits & 7; }
  uint8_t ignored() const { return ignore_; }
  void calibrateFloor();            // at rest on bare floor; starts the moving-floor learn
  void relearn();                   // learn the floor again over the next LINE_RELEARN_MS of forward driving
  bool learned() const { return learned_; }
  uint16_t thresholdOn(uint8_t i) const;
  uint16_t level(uint8_t i) const { return i < 3 ? (uint16_t)filt_[i] : 0; }   // smoothed
  uint16_t floorLevel(uint8_t i) const { return i < 3 ? (uint16_t)base_[i] : 0; }
  Err health() const;               // STUCK if a channel stays active > 3 s
  uint16_t rawValue(uint8_t i) const { return i < 3 ? raw_[i] : 0; }  // 0–4095
  uint16_t takePeak(uint8_t i);     // highest smoothed level since the last call
  // LINE_MODE 2: "tape" = learned floor + margin. A margin set here (from the
  // calibration run) is kept; otherwise it is worked out from the noise while
  // learning.
  void setMargin(uint8_t i, uint16_t m) { if (i < 3 && m) { margin_[i] = m; marginSet_[i] = true; } }
  uint16_t margin(uint8_t i) const { return i < 3 ? margin_[i] : 0; }

 private:
  uint8_t pins_[3] = {0, 0, 0};
  uint16_t raw_[3] = {0, 0, 0}, peak_[3] = {0, 0, 0};
  float filt_[3] = {0, 0, 0}, base_[3] = {0, 0, 0};
  bool on_[3] = {false, false, false};
  uint8_t run_[3] = {0, 0, 0};      // consecutive samples above the on level
  uint8_t mask_ = 0, ignore_ = 0;
  int8_t first_ = 0;
  bool latched_ = false, seeded_ = false, calibrated_ = false, learned_ = false;
  bool driving_ = false;
  uint32_t driveSince_ = 0, learnMs_ = 0, lastMs_ = 0;
  uint32_t activeSince_[3] = {0, 0, 0};
  uint16_t margin_[3] = {200, 200, 200};   // replaced when learned (mode 2)
  bool marginSet_[3] = {false, false, false};
  float maxDev_[3] = {0, 0, 0};     // biggest rise above the floor while learning
  float learnSum_[3] = {0, 0, 0}, learnMax_[3] = {0, 0, 0};
  uint32_t learnN_ = 0;
  uint32_t learnTarget_ = 1000;     // ms of forward driving this learn needs
};
