// Ultrasonic.h — HC-SR04-class sensors, interrupt-timed echo (SK, U4).
// Never blocks on the echo (pulseIn() did, Lab 2 §2.4.1). Median of 3.
// No target (echo > 25 ms, Lab 2 saw ~33 ms timeouts) -> FAR_CM with Err::OK.
// Echo never rising (unplugged / dead) -> Err::NO_ECHO.
// Up to 2 instances (front, rear). They ping in turn, US_GAP_MS apart, so one
// sensor never hears the other's burst; each sensor pings every ~80 ms.
#pragma once
#include "Health.h"

class Ultrasonic {
 public:
  void begin(uint8_t trigPin, uint8_t echoPin);
  void update();                    // call at 50 Hz for every instance
  Reading<float> rangeCm() const;   // TIMEOUT if nothing valid for 300 ms
  void onEcho();                    // ISR use only
  // true: the FIRST sensor (front) gets 4 pings out of 5 instead of every other
  // one (a fresh front range every ~40 ms instead of ~80 ms). The supervisor
  // turns it off while reversing, when the rear sensor matters.
  static void favourFirst(bool on);

 private:
  void evaluate();
  void push(float cm);
  uint8_t trig_ = 0, echo_ = 0, id_ = 0;
  volatile uint32_t riseUs_ = 0, widthUs_ = 0;
  volatile bool rose_ = false, fell_ = false;
  bool pending_ = false;
  float hist_[3] = {0, 0, 0};
  uint8_t n_ = 0, idx_ = 0, noEcho_ = 0;
  uint32_t lastTrigMs_ = 0;
  Reading<float> last_;
};
