// IrSensors.h — two VMA330 digital IR obstacle sensors, front corners (OB, U7).
// Mount >= 40 mm above the floor, angled ~20° outward, so loose cubes do not trigger.
#pragma once
#include <stdint.h>

class IrSensors {
 public:
  void begin();
  void update();                       // call at 100 Hz
  bool left() const { return l_; }
  bool right() const { return r_; }
  bool any() const { return l_ || r_; }
  uint32_t clearMs() const;            // time both have been clear (0 while active)

 private:
  bool l_ = false, r_ = false;
  uint8_t nl_ = 0, nr_ = 0;   // consecutive LOW samples
  uint32_t clearSince_ = 0;
};
