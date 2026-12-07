// StatusLed.h — RGB status LED on the Due (AF, U9). One colour at a time, so a
// single 220 Ω resistor on the LED's common leg is enough. Each state has its
// own colour + pattern (solid / 1 Hz blink / 4 Hz blink).
#pragma once
#include "States.h"

namespace StatusLed {
void begin();
void update(State s);  // call every loop tick; blinking is timed from millis()
}
