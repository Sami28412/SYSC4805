// BringUp.h — integration / bring-up harness (whole team, Labs 9–11).
//
// Purpose: drive the REAL modules from a serial command line so each one can be
// exercised and MEASURED on its own, and so the layers can be brought up in
// order (sensor -> actuator -> primitive -> mission) instead of flashing the
// full statechart and guessing which layer is wrong.
//
// It adds no control logic of its own. Every test calls the same handler the
// mission firmware calls, on the same instance, so a number measured here is
// valid for the mission build. The two exceptions are deliberate and marked
// RAW in BringUp.cpp: the open-loop duty tests write the motor pins directly,
// because their job is to measure PWM_DEADBAND / PWM_PER_CMS / V_TURN_MIN —
// the constants Drive's feed-forward is built out of. Measuring those through
// Drive would be circular.
//
// Enable: set TEST_MODE to 1 in Config.h (or build with -DTEST_MODE=1), reflash,
// open the serial monitor at 115200, send '?'.
//
// Non-blocking throughout. tick() is called from the 20 ms control slot of the
// main loop, so the watchdog keeps being fed during every test, and '0' aborts
// any test within one tick.
#pragma once

#include "Drive.h"
#include "Motion.h"
#include "Encoders.h"
#include "Ultrasonic.h"
#include "LineSensor.h"
#include "IrSensors.h"
#include "Planner.h"

// Everything the harness may touch. Pointers, not copies: the tests run against
// the same objects the mission firmware uses.
struct TestCtx {
  Drive* drive;
  Motion* motion;
  Ultrasonic* us;      // front
  Ultrasonic* usRear;  // rear (may be nullptr)
  LineSensor* line;    // front, behind the plow
  LineSensor* line2;   // second module (may be nullptr)
  IrSensors* ir;
  Planner* planner;
};

namespace BringUp {

void begin(const TestCtx& ctx);

// Feed one character from Serial. Non-blocking; numeric arguments ('v120') are
// accumulated across calls and committed on the next non-digit.
void handleChar(char c);

// Call once per 20 ms control slot, AFTER the sensor updates and AFTER
// StatusLed::update(), BEFORE drive.update(). Returns true while a test is
// running, so the caller knows not to let the statechart touch Drive.
bool tick();

// Call from the 10 ms (100 Hz) slot right after the line sensors update.
// Only the line calibration run ('C') uses it.
void fast();

bool busy();              // a test is running
bool rawPwm();            // a test is writing the motor pins directly:
                          //   caller must NOT call drive.update() this tick
bool ownsLed();           // the LED test is driving the RGB pins
bool telemetryOn();       // 'q' toggles the main loop's 500 ms telemetry line
bool missionReleased();   // 'M' hands control to Supervisor::tick() (I4/I5)

void abort(const char* why);

}  // namespace BringUp
