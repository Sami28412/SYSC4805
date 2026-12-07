#include <Arduino.h>
#include "StatusLed.h"
#include "Config.h"

namespace {
enum Colour : int8_t { OFF = -1, RED = 0, GREEN = 1, BLUE = 2 };
struct Look { Colour c; uint8_t hz; };  // hz 0 = solid

// Same order as State in States.h.
const Look kLook[] = {
  {GREEN, 1},  // IDLE           green, slow blink
  {BLUE,  1},  // CALIBRATE      blue,  slow blink
  {GREEN, 0},  // SWEEP          green, solid
  {GREEN, 4},  // BOUNDARY_PUSH  green, fast blink
  {BLUE,  0},  // U_TURN         blue,  solid
  {BLUE,  4},  // AVOID          blue,  fast blink
  {RED,   4},  // E_STOP         red,   fast blink
  {RED,   1},  // DONE           red,   slow blink
  {RED,   0},  // FAULT          red,   solid
};
const uint8_t kPins[3] = {PIN_LED_R, PIN_LED_G, PIN_LED_B};

void show(Colour c) {
  for (int i = 0; i < 3; i++) {
    bool on = (i == c);
    digitalWrite(kPins[i], (on != cfg::LED_COMMON_ANODE) ? HIGH : LOW);
  }
}
}  // namespace

namespace StatusLed {
void begin() {
  for (uint8_t p : kPins) pinMode(p, OUTPUT);
  show(OFF);
}

void update(State s) {
  const Look& l = kLook[static_cast<uint8_t>(s)];
  bool lit = l.hz == 0 || ((millis() * 2UL * l.hz / 1000UL) % 2 == 0);  // 50 % blink
  show(lit ? l.c : OFF);
}
}  // namespace StatusLed
