#include <Arduino.h>
#include <math.h>
#include "BringUp.h"
#include "Config.h"
#include "Encoders.h"
#include "Battery.h"
#include "StatusLed.h"
#include "States.h"
#include "LineCal.h"
#include "OdoCal.h"

// ---------------------------------------------------------------------------
// Internal state
// ---------------------------------------------------------------------------
namespace {

TestCtx c;
bool inited = false;

enum class T : uint8_t {
  NONE, STREAM, ENC, LINE, RANGE, IR, BATT, LED,
  DEADBAND, VEL, SPEEDCAL, SPINMIN, TURN, STRAIGHT, REAR, I1, I2, LINECAL, ODOCAL, AUTOCAL
};
bool autoOdo = false;      // AUTOCAL: line part done, odometry part running

T test = T::NONE;
uint8_t step = 0;           // per-test sub-step
uint32_t t0 = 0;            // ms at (re)start of the current sub-step
uint32_t tPrint = 0;        // last periodic print
uint32_t limitMs = 0;       // hard timeout for the whole test (0 = none)
uint32_t tStart = 0;        // ms the test began

bool raw = false;           // a test is writing PWM pins directly
bool ledOwned = false;
bool telemetry = false;     // off by default in TEST_MODE: tests print enough
bool released = false;      // 'M': let the Supervisor run

uint8_t argFor = 0;         // pending command awaiting a numeric argument
uint32_t argVal = 0;
bool argSeen = false;

// scratch
uint32_t baseL = 0, baseR = 0;
float h0 = 0;
uint16_t duty = 0;
uint16_t floorMax[3] = {0, 0, 0};
uint16_t tapeMin[3] = {4095, 4095, 4095};
LineSensor* lineTarget = nullptr;   // which module 'l' / 'L' is calibrating
const char* lineLabel = "LINE";
float driftStart = 0;

// ---------------------------------------------------------------------------
// RAW motor access. Used ONLY by the open-loop duty tests, whose purpose is to
// measure the constants Drive's feed-forward depends on. Everything else drives
// through Drive/Motion.
// ---------------------------------------------------------------------------
const uint8_t kPwm[4]  = {PIN_PWM_FR, PIN_PWM_RR, PIN_PWM_RL, PIN_PWM_FL};
const uint8_t kDir[4]  = {PIN_DIR_FR, PIN_DIR_RR, PIN_DIR_RL, PIN_DIR_FL};
const bool    kIsLeft[4] = {false, false, true, true};

inline uint8_t invert(uint8_t level) { return level == HIGH ? LOW : HIGH; }

void rawDutyLR(uint16_t dL, uint16_t dR, bool fwdL, bool fwdR) {
  Encoders::setDirections(dL ? (fwdL ? 1 : -1) : 0, dR ? (fwdR ? 1 : -1) : 0);
  for (uint8_t i = 0; i < 4; i++) {
    const bool left = kIsLeft[i];
    const uint8_t fwdLevel = left ? cfg::DIR_FWD_LEFT : cfg::DIR_FWD_RIGHT;
    const bool fwd = left ? fwdL : fwdR;
    digitalWrite(kDir[i], fwd ? fwdLevel : invert(fwdLevel));
    uint16_t d = left ? dL : dR;
    if (d > 255) d = 255;
    analogWrite(kPwm[i], d);
  }
}

void rawDuty(uint16_t d, bool fwd) { rawDutyLR(d, d, fwd, fwd); }

void rawOff() { rawDutyLR(0, 0, true, true); }

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
uint32_t sinceStep() { return millis() - t0; }
void nextStep() { step++; t0 = millis(); }

void snapEnc() { baseL = Encoders::count(true); baseR = Encoders::count(false); }

float cmSince(bool left) {
  const uint32_t n = Encoders::count(left) - (left ? baseL : baseR);
  return n * cfg::CM_PER_PULSE;
}

// cm/s measured from the pulse count over a known window (more robust than
// Encoders::speedCmS() at low speed, where single-pulse timing is coarse).
float measCmS(bool left, uint32_t windowMs) {
  return windowMs ? cmSince(left) * 1000.0f / windowMs : 0.0f;
}

float heading() {
  return c.motion->heading();
}

void printReading(const char* name, const Reading<float>& r) {
  Serial.print(name);
  Serial.print('=');
  if (r.ok()) Serial.print(r.value, 1);
  else Serial.print(errStr(r.err));
  Serial.print(' ');
}

inline uint16_t tapeLevelOf(uint16_t rawAdc) {
  return cfg::LINE_BLACK_HIGH ? rawAdc : (uint16_t)(4095 - rawAdc);
}

void stopAll() {
  LineCal::stop();
  OdoCal::stop();
  if (raw) { rawOff(); raw = false; }
  if (c.motion) c.motion->stop();
  if (c.drive) c.drive->stop();
  ledOwned = false;
}

void finish(const char* what) {
  stopAll();
  Serial.print("--- END ");
  Serial.print(what);
  Serial.print(" after ");
  Serial.print(millis() - tStart);
  Serial.println(" ms");
  test = T::NONE;
}

void start(T t, const char* banner, uint32_t hardLimitMs) {
  stopAll();
  test = t;
  step = 0;
  t0 = tStart = millis();
  tPrint = 0;
  limitMs = hardLimitMs;
  Serial.print("--- BEGIN ");
  Serial.println(banner);
}

void help() {
  Serial.println();
  Serial.println("=== Cerulean bring-up harness (TEST_MODE) ===");
  Serial.println("  ?  this help          0  ABORT any test, motors off");
  Serial.println("  q  toggle the 500 ms telemetry line (off by default here)");
  Serial.println();
  Serial.println("-- L1 sensors (no motion, safe on the bench) --");
  Serial.println("  s  stream every sensor at 5 Hz until '0'");
  Serial.println("  e  encoder count/distance readout, 30 s (push the robot by hand)");
  Serial.println("  l  LINE 1 (A3/A2/A1) threshold calibration: 8 s floor, 8 s tape");
  Serial.println("  L  LINE 2 (A6/A5/A4) same calibration on the second module");
  Serial.println("     -> each prints a LINE_TH_ON / LINE_TH_OFF suggestion; one");
  Serial.println("        global pair must suit both, so compare them");
  Serial.println("  n  range sensors (front US / rear US) side by side, 20 s");
  Serial.println("  r  IR obstacle sensors + clearMs, 20 s");
  Serial.println("  b  battery volts + level, 10 s");
  Serial.println("  g  LED: walk all 9 states, 1.5 s each (checks the colour table)");
  Serial.println("  i  show encoder heading estimate");
  Serial.println();
  Serial.println("-- L2 drive: WHEELS OFF THE GROUND unless noted --");
  Serial.println("  p  RAW duty ramp 0..150 -> first duty that turns a wheel");
  Serial.println("     => PWM_DEADBAND              (run ON THE ARENA FLOOR, loaded)");
  Serial.println("  k  RAW duty sweep 50..200 -> speed table for the linear fit");
  Serial.println("     => PWM_PER_CMS               (run ON THE ARENA FLOOR, loaded)");
  Serial.println("  o  RAW in-place spin ramp -> lowest duty that actually rotates");
  Serial.println("     => PIVOT_PWM_AT_MIN          (watch chassis, send 0 to stop)");
  Serial.println("  v<n> RAW duty <n> forward for 3 s, prints both wheel speeds");
  Serial.println();
  Serial.println("-- L3 motion primitives (floor, clear 2.5 m ahead) --");
  Serial.println("  d  Motion::straight 100 cm  -> encoder vs tape measure, heading drift");
  Serial.println("  j  Motion::turnTo +90 then back -> turn error, time  => KP_TURN");
  Serial.println("  3  reverse 40 cm with the REAR ultrasonic guard armed");
  Serial.println();
  Serial.println("-- L4 integration --");
  Serial.println("  1  I1: straight 200 cm, then turn 180 deg");
  Serial.println("  2  I2: one full Planner U-turn cycle (turn, shift, turn)");
  Serial.println("  C  LINE CALIBRATION RUN: drives across a tape forward and back at");
  Serial.println("     8/10/12/15 cm/s and 0/+20/-20 deg, then prints the best");
  Serial.println("     per-channel line margins (applied at once). 'n' = next angle.");
  Serial.println("  O  ODOMETRY + PIVOT RATE: facing a box 60-100 cm away, drives toward");
  Serial.println("     it and back, then spins both ways -> ODO_SCALE, PIVOT_DEG_PER_S");
  Serial.println("  A  ALL CALIBRATION: C then O, one after the other. Results are applied");
  Serial.println("     at once: send M and press START to run the mission with them.");
  Serial.println("  M  hand control to the Supervisor statechart (I4/I5), press START");
  Serial.println("  X  hang the loop on purpose -> U5 watchdog reset into FAULT");
  Serial.println();
}

// ---------------------------------------------------------------------------
// Per-test tick bodies
// ---------------------------------------------------------------------------

void tickStream() {
  if (millis() - tPrint < 200) return;
  tPrint = millis();
  Reading<float> u = c.us->rangeCm();
  printReading("us", u);
  if (c.usRear) { Reading<float> ur = c.usRear->rangeCm(); printReading("usR", ur); }
  Serial.print("L1=");
  Serial.print(c.line->mask());
  Serial.print('(');
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(c.line->rawValue(i));
    if (i < 2) Serial.print('/');
  }
  Serial.print(") ");
  if (c.line2) {
    Serial.print("L2=");
    Serial.print(c.line2->mask());
    Serial.print('(');
    for (uint8_t i = 0; i < 3; i++) {
      Serial.print(c.line2->rawValue(i));
      if (i < 2) Serial.print('/');
    }
    Serial.print(") ");
  }
  Serial.print("ir=");
  Serial.print(c.ir->left());
  Serial.print(c.ir->right());
  Serial.print(" encL=");
  Serial.print(Encoders::count(true));
  Serial.print(" encR=");
  Serial.print(Encoders::count(false));
  Serial.print(" vL=");
  Serial.print(Encoders::speedCmS(true), 1);
  Serial.print(" vR=");
  Serial.print(Encoders::speedCmS(false), 1);
  Serial.print(" hdg=");
  Serial.print(heading(), 1);
  Serial.print(" vbat=");
  Serial.println(Battery::volts(), 2);
}

void tickEnc() {
  if (millis() - tPrint >= 500) {
    tPrint = millis();
    Serial.print("encL=");
    Serial.print(Encoders::count(true) - baseL);
    Serial.print(" (");
    Serial.print(cmSince(true), 1);
    Serial.print(" cm)  encR=");
    Serial.print(Encoders::count(false) - baseR);
    Serial.print(" (");
    Serial.print(cmSince(false), 1);
    Serial.print(" cm)  gapL=");
    Serial.print(Encoders::msSincePulse(true));
    Serial.print(" gapR=");
    Serial.println(Encoders::msSincePulse(false));
  }
  if (sinceStep() >= 30000) {
    const uint32_t nL = Encoders::count(true) - baseL, nR = Encoders::count(false) - baseR;
    Serial.print("U1: pulses L=");
    Serial.print(nL);
    Serial.print(" R=");
    Serial.println(nR);
    Serial.print("     if you pushed exactly 100 cm, CM_PER_PULSE = ");
    if (nL) Serial.print(100.0f / nL, 3);
    Serial.print(" (L) / ");
    if (nR) Serial.print(100.0f / nR, 3);
    Serial.print(" (R); Config.h has ");
    Serial.println(cfg::CM_PER_PULSE, 3);
    Serial.println("     a big L/R mismatch on a straight push = one channel is");
    Serial.println("     double-counting: that is the RC + 74HC14 conditioning job.");
    finish("ENC");
  }
}

// Two phases so the gap between floor and tape is measured, not guessed.
void tickLine() {
  for (uint8_t i = 0; i < 3; i++) {
    const uint16_t v = tapeLevelOf(lineTarget->rawValue(i));
    if (step == 0) { if (v > floorMax[i]) floorMax[i] = v; }
    else           { if (v < tapeMin[i]) tapeMin[i] = v; }
  }
  if (millis() - tPrint >= 1000) {
    tPrint = millis();
    Serial.print(lineLabel);
    Serial.print(step == 0 ? "  FLOOR " : "  TAPE  ");
    Serial.print((8000 - (long)sinceStep()) / 1000);
    Serial.print("s  raw=");
    for (uint8_t i = 0; i < 3; i++) {
      Serial.print(lineTarget->rawValue(i));
      if (i < 2) Serial.print('/');
    }
    Serial.print("  mask=");
    Serial.println(lineTarget->mask());
  }
  if (sinceStep() < 8000) return;

  if (step == 0) {
    Serial.println(">>> Now put the BOUNDARY TAPE under all three sensors. 8 s.");
    nextStep();
    tPrint = 0;
    return;
  }

  uint16_t fMax = 0, tMin = 4095;
  for (uint8_t i = 0; i < 3; i++) {
    if (floorMax[i] > fMax) fMax = floorMax[i];
    if (tapeMin[i] < tMin) tMin = tapeMin[i];
  }
  Serial.print(lineLabel);
  Serial.print(": worst floor level = ");
  Serial.print(fMax);
  Serial.print(", worst tape level = ");
  Serial.println(tMin);
  if (tMin <= fMax + 200) {
    Serial.println("U3: FAIL - floor and tape overlap. No threshold can separate them.");
    Serial.println("    Lower the sensor (3–5 mm), shade it from room light, and");
    Serial.println("    re-run. Do NOT pick a threshold from these numbers.");
  } else {
    const uint16_t on = tMin - (tMin - fMax) / 3;
    const uint16_t off = fMax + (tMin - fMax) / 3;
    Serial.print("U3: suggested for THIS module:  LINE_TH_ON = ");
    Serial.print(on);
    Serial.print(" ;  LINE_TH_OFF = ");
    Serial.println(off);
    Serial.print("    margin = ");
    Serial.print(tMin - fMax);
    Serial.println(" counts (want > 400 for the real arena floor)");
    Serial.println("    LINE_TH_ON/OFF are GLOBAL: run 'l' and 'L' and check one");
    Serial.println("    pair suits both modules. If the two suggestions are far");
    Serial.println("    apart, the modules sit at different heights -- shim them,");
    Serial.println("    do not average the thresholds.");
  }
  finish(lineLabel);
}

void tickRange() {
  if (millis() - tPrint >= 250) {
    tPrint = millis();
    Reading<float> u = c.us->rangeCm();
    printReading("usFront", u);
    if (c.usRear) { Reading<float> ur = c.usRear->rangeCm(); printReading("usRear", ur); }
    Serial.println();
  }
  if (sinceStep() >= 20000) {
    Serial.println("U4/U6: hold a flat target at 20/30/40/60/100 cm and check both");
    Serial.println("       columns. Disagreement > 5 cm at 30 cm matters: AVOID_CM");
    Serial.println("       fires on whichever sensor reads nearer (AvoidLogic).");
    Serial.println("       usRear must read the real gap behind the plow: REAR_STOP_CM.");
    finish("RANGE");
  }
}

void tickIr() {
  if (millis() - tPrint >= 250) {
    tPrint = millis();
    Serial.print("irL=");
    Serial.print(c.ir->left());
    Serial.print(" irR=");
    Serial.print(c.ir->right());
    Serial.print(" any=");
    Serial.print(c.ir->any());
    Serial.print(" clearMs=");
    Serial.println(c.ir->clearMs());
  }
  if (sinceStep() >= 20000) {
    Serial.println("U7: pass a hand at 10–15 cm (must trigger) and put a 2 cm cube on");
    Serial.println("    the floor in front (must NOT trigger). clearMs must climb past");
    Serial.println("    IR_CLEAR_MS = 1000 before E_STOP will resume.");
    finish("IR");
  }
}

void tickBatt() {
  if (millis() - tPrint >= 500) {
    tPrint = millis();
    const Battery::Level l = Battery::level();
    Serial.print("vbat=");
    Serial.print(Battery::volts(), 3);
    Serial.print(" V  level=");
    Serial.println(l == Battery::GOOD ? "GOOD" : l == Battery::WARN ? "WARN" : "CRITICAL");
  }
  if (sinceStep() >= 10000) {
    Serial.print("U1: compare against a DMM on the pack. Divider K = ");
    Serial.print(cfg::VBAT_K, 4);
    Serial.println(", so a steady offset means the fitted resistors are not");
    Serial.println("    2.7k+2.2k / 2.2k. Noise > 0.2 V means the 10 uF across the");
    Serial.println("    bottom resistor is still missing (Lab 4 saw 0.47 V).");
    finish("BATT");
  }
}

void tickLed() {
  ledOwned = true;
  if (step > 8) {
    Serial.println("U9: each state must show the colour in the StatusLed.cpp table.");
    Serial.println("    All three colours dark = LED_COMMON_ANODE is wrong.");
    finish("LED");
    return;
  }
  StatusLed::update(static_cast<State>(step));
  if (sinceStep() >= 1500) {
    nextStep();
    if (step <= 8) {
      Serial.print("  -> ");
      Serial.println(stateStr(static_cast<State>(step)));
    }
  }
}

// RAW: find the lowest duty that produces any wheel movement.
void tickDeadband() {
  raw = true;
  if (step == 0) {                      // set duty, let it settle
    rawDuty(duty, true);
    if (sinceStep() < 250) return;
    snapEnc();
    nextStep();
    return;
  }
  if (sinceStep() < 500) return;        // measure window
  const uint32_t nL = Encoders::count(true) - baseL, nR = Encoders::count(false) - baseR;
  Serial.print("  duty=");
  Serial.print(duty);
  Serial.print("  pulsesL=");
  Serial.print(nL);
  Serial.print(" pulsesR=");
  Serial.println(nR);
  if (nL >= 2 && nR >= 2) {
    Serial.print("U1: both sides turn from duty ");
    Serial.println(duty);
    Serial.print("    => PWM_DEADBAND = ");
    Serial.print(duty);
    Serial.print("  (Config.h currently ");
    Serial.print(cfg::PWM_DEADBAND, 0);
    Serial.println(")");
    Serial.println("    Must be measured LOADED, on the arena floor. A value taken");
    Serial.println("    with the wheels in the air will stall the robot on carpet.");
    finish("DEADBAND");
    return;
  }
  duty += 5;
  if (duty > 150) {
    Serial.println("U1: no movement up to duty 150. Check DIR polarity, the 10k");
    Serial.println("    pull-downs, the driver supply, and that the pack is charged.");
    finish("DEADBAND");
    return;
  }
  step = 0;
  t0 = millis();
}

// RAW: duty -> speed table for the PWM_PER_CMS fit.
void tickSpeedCal() {
  raw = true;
  if (step == 0) {
    rawDuty(duty, true);
    if (sinceStep() < 500) return;
    snapEnc();
    nextStep();
    return;
  }
  if (sinceStep() < 1000) return;
  Serial.print("  duty=");
  Serial.print(duty);
  Serial.print("  vL=");
  Serial.print(measCmS(true, 1000), 1);
  Serial.print(" cm/s  vR=");
  Serial.print(measCmS(false, 1000), 1);
  Serial.println(" cm/s");
  duty += 15;
  if (duty > 200) {
    Serial.println("U1: fit duty = DEADBAND + PWM_PER_CMS * v over the rows above.");
    Serial.println("    x-intercept => PWM_DEADBAND, 1/slope => PWM_PER_CMS.");
    Serial.println("    Fit the two sides separately: if the slopes differ by more");
    Serial.println("    than ~10 % the robot will curve on every straight, and");
    Serial.println("    Motion's heading term will be fighting it the whole run.");
    finish("SPEEDCAL");
    return;
  }
  step = 0;
  t0 = millis();
}

// RAW: in-place spin ramp -> lowest duty that actually rotates (V_TURN_MIN).
void tickSpinMin() {
  raw = true;
  if (step == 0) {
    rawDutyLR(duty, duty, false, true);   // left back, right forward = spin
    if (sinceStep() < 300) return;
    snapEnc();
    driftStart = heading();
    nextStep();
    return;
  }
  if (sinceStep() < 700) return;
  const float dps = (heading() - driftStart) * 1000.0f / 700.0f;
  const float wheel = (measCmS(true, 700) + measCmS(false, 700)) * 0.5f;
  Serial.print("  duty=");
  Serial.print(duty);
  Serial.print("  encoder rotation=");
  Serial.print(dps, 1);
  Serial.print(" deg/s  wheel=");
  Serial.print(wheel, 1);
  Serial.println(" cm/s");
  Serial.println("  Watch the chassis. Send 0 when it physically pivots; record the duty.");
  duty += 10;
  if (duty > 200) { Serial.println("U10: sweep finished at 200. Use the visually observed pivot duty."); finish("SPINMIN"); return; }
  step = 0;
  t0 = millis();
}

void tickVel() {
  raw = true;
  if (step == 0) {
    rawDuty(duty, true);
    if (sinceStep() < 1000) return;
    snapEnc();
    nextStep();
    return;
  }
  if (sinceStep() < 2000) return;
  Serial.print("duty=");
  Serial.print(duty);
  Serial.print(" -> vL=");
  Serial.print(measCmS(true, 2000), 1);
  Serial.print(" vR=");
  Serial.print(measCmS(false, 2000), 1);
  Serial.println(" cm/s");
  finish("VEL");
}

void tickStraight() {
  if (step == 0) {
    h0 = heading();
    snapEnc();
    c.motion->setPose(0.0f, 0.0f);
    c.motion->straight(h0, 100.0f, cfg::V_SLOW);
    nextStep();
    return;
  }
  const MotionResult r = c.motion->update();
  if (millis() - tPrint >= 500) {
    tPrint = millis();
    Serial.print("  encL=");
    Serial.print(cmSince(true), 1);
    Serial.print(" cm encR=");
    Serial.print(cmSince(false), 1);
    Serial.print(" cm hdgErr=");
    Serial.println(heading() - h0, 1);
  }
  if (r == MotionResult::BUSY) return;
  Serial.print(r == MotionResult::DONE ? "U10: DONE" : "U10: FAILED (stall)");
  Serial.print("  encL=");
  Serial.print(cmSince(true), 1);
  Serial.print(" cm  encR=");
  Serial.print(cmSince(false), 1);
  Serial.print(" cm  final heading error=");
  Serial.print(heading() - h0, 1);
  Serial.println(" deg");
  Serial.println("     Tape-measure the real distance. real cm / encoder cm is the");
  Serial.println("     CM_PER_PULSE correction; apply it before trusting LANE_PITCH_CM,");
  Serial.println("     REVERSE_CM or PUSH_EXTRA_CM.");
  Serial.print("     Dead reckoning says ");
  Serial.print(c.motion->x(), 1);
  Serial.println(" cm: ODO_SCALE = (tape-measured cm / that number) x current ODO_SCALE.");
  finish("STRAIGHT");
}

void tickTurn() {
  if (step == 0) {
    h0 = heading();
    c.motion->turnTo(h0 + 90.0f);
    Serial.print("  target ");
    Serial.println(h0 + 90.0f, 1);
    nextStep();
    return;
  }
  if (step == 2) {
    if (sinceStep() < 4000) return;  // allow a chassis-angle measurement at rest
    c.motion->turnTo(h0);
    nextStep();
    return;
  }
  const MotionResult r = c.motion->update();
  if (millis() - tPrint >= 400) {
    tPrint = millis();
    Serial.print("  hdg=");
    Serial.print(heading(), 1);
    Serial.print(" err=");
    Serial.println(heading() - c.motion->targetHeading(), 1);
  }
  if (r == MotionResult::BUSY) return;
  Serial.print(r == MotionResult::DONE ? "  leg DONE" : "  leg FAILED");
  Serial.print(" err=");
  Serial.print(heading() - c.motion->targetHeading(), 2);
  Serial.print(" deg in ");
  Serial.print(sinceStep());
  Serial.println(" ms");
  if (r == MotionResult::FAILED) { finish("TURN"); return; }
  if (step == 1) {
    Serial.print("Encoder turn (deg): ");
    Serial.println(heading() - h0, 2);
    Serial.println("Measure chassis angle now; return starts in 4 s.");
    nextStep();
    return;
  }
  Serial.print("U10: returned to ");
  Serial.print(heading(), 1);
  Serial.print(" vs start ");
  Serial.print(h0, 1);
  Serial.println(" deg");
  Serial.println("Compare each encoder angle with the measured floor angle.");
  finish("TURN");
}

void tickRear() {
  if (step == 0) {
    if (!c.usRear) { Serial.println("No rear sensor configured."); finish("REAR"); return; }
    h0 = heading();
    snapEnc();
    c.motion->straight(h0, -40.0f, cfg::V_SLOW);
    Serial.println("  reversing 40 cm; put an obstacle behind the robot mid-move.");
    nextStep();
    return;
  }
  const Reading<float> ur = c.usRear->rangeCm();
  if (millis() - tPrint >= 250) {
    tPrint = millis();
    Serial.print("  rear=");
    if (ur.ok()) Serial.print(ur.value, 1);
    else Serial.print(errStr(ur.err));
    Serial.print("  reversing=");
    Serial.print(c.motion->reversing());
    Serial.print("  enc=");
    Serial.println(cmSince(true), 1);
  }
  // The guard the Supervisor applies (priority 2), exercised here on its own.
  if (c.motion->reversing() && ur.ok() && ur.value < cfg::REAR_STOP_CM) {
    Serial.print("U4: REAR GUARD fired at ");
    Serial.print(ur.value, 1);
    Serial.print(" cm (REAR_STOP_CM = ");
    Serial.print(cfg::REAR_STOP_CM, 1);
    Serial.println(")");
    Serial.println("    Check the stopping distance: at V_SLOW the robot keeps moving");
    Serial.println("    for one tick plus the ramp. If it touches the obstacle, raise");
    Serial.println("    REAR_STOP_CM rather than lowering V_SLOW.");
    finish("REAR");
    return;
  }
  const MotionResult r = c.motion->update();
  if (r != MotionResult::BUSY) {
    Serial.println("U4: rear test ended without triggering the rear guard.");
    finish("REAR");
  }
}

void tickI1() {
  if (step == 0) {
    h0 = heading();
    snapEnc();
    c.motion->straight(h0, 200.0f, cfg::V_CRUISE);
    Serial.println("  I1 leg 1: 200 cm straight at V_CRUISE");
    nextStep();
    return;
  }
  const MotionResult r = c.motion->update();
  if (millis() - tPrint >= 500) {
    tPrint = millis();
    Serial.print("  step=");
    Serial.print(step);
    Serial.print(" enc=");
    Serial.print(cmSince(true), 1);
    Serial.print(" cm hdgErr=");
    Serial.println(heading() - c.motion->targetHeading(), 1);
  }
  if (r == MotionResult::BUSY) return;
  if (r == MotionResult::FAILED) { Serial.println("I1: FAILED (stall)"); finish("I1"); return; }
  if (step == 1) {
    Serial.print("  leg 1 done: encL=");
    Serial.print(cmSince(true), 1);
    Serial.print(" cm, heading error=");
    Serial.print(heading() - h0, 1);
    Serial.println(" deg");
    c.motion->turnTo(h0 + 180.0f);
    Serial.println("  I1 leg 2: turn 180 deg");
    nextStep();
    return;
  }
  Serial.print("I1: PASS/FAIL — final heading ");
  Serial.print(heading(), 1);
  Serial.print(" vs target ");
  Serial.print(h0 + 180.0f, 1);
  Serial.print(" (err ");
  Serial.print(heading() - (h0 + 180.0f), 1);
  Serial.println(" deg)");
  Serial.println("    This is the whole dead-reckoning chain in one move: encoder");
  Serial.println("    distance + encoder heading + Drive feed-forward. Everything above");
  Serial.println("    L3 assumes it holds to a few cm and a few degrees.");
  finish("I1");
}

void tickI2() {
  if (step == 0) {
    c.planner->begin(true);               // first shift to the left
    c.motion->setHeading(0.0f);
    h0 = heading();
    snapEnc();
    c.motion->turnTo(c.planner->shiftHeading());
    Serial.print("  I2 step 1: turnTo shiftHeading ");
    Serial.println(c.planner->shiftHeading(), 1);
    nextStep();
    return;
  }
  const MotionResult r = c.motion->update();
  if (millis() - tPrint >= 500) {
    tPrint = millis();
    Serial.print("  step=");
    Serial.print(step);
    Serial.print(" hdg=");
    Serial.print(heading(), 1);
    Serial.print(" tgt=");
    Serial.print(c.motion->targetHeading(), 1);
    Serial.print(" enc=");
    Serial.println(cmSince(true), 1);
  }
  if (r == MotionResult::BUSY) return;
  if (r == MotionResult::FAILED) { Serial.println("I2: FAILED (stall)"); finish("I2"); return; }
  switch (step) {
    case 1:
      Serial.print("  turn 1 err=");
      Serial.println(heading() - c.motion->targetHeading(), 1);
      snapEnc();
      c.line->clearLatch();
      c.motion->straight(c.planner->shiftHeading(), cfg::LANE_PITCH_CM, cfg::V_SHIFT);
      Serial.print("  I2 step 2: shift ");
      Serial.print(cfg::LANE_PITCH_CM, 1);
      Serial.println(" cm");
      nextStep();
      return;
    case 2:
      Serial.print("  shift done, enc=");
      Serial.print(cmSince(true), 1);
      Serial.println(" cm");
      c.motion->turnTo(c.planner->nextLaneHeading());
      Serial.print("  I2 step 3: turnTo nextLaneHeading ");
      Serial.println(c.planner->nextLaneHeading(), 1);
      nextStep();
      return;
    default:
      c.planner->laneDone();
      Serial.print("I2: cycle complete. heading=");
      Serial.print(heading(), 1);
      Serial.print(" planner laneHeading=");
      Serial.print(c.planner->laneHeading(), 1);
      Serial.print(" lanes=");
      Serial.println(c.planner->lanes());
      Serial.println("    Measure the sideways offset between the two lane centres.");
      Serial.println("    It must be LANE_PITCH_CM within ~2 cm, or coverage drifts:");
      Serial.println("    too small wastes the run, too large leaves unplowed strips.");
      finish("I2");
      return;
  }
}

}  // namespace

// ---------------------------------------------------------------------------
// Public interface
// ---------------------------------------------------------------------------
namespace BringUp {

void begin(const TestCtx& ctx) {
  c = ctx;
  inited = true;
  Serial.println();
  Serial.println("TEST_MODE active: the statechart is NOT running. '?' for commands.");
}

void abort(const char* why) {
  stopAll();
  if (test != T::NONE) {
    Serial.print("!!! ABORT (");
    Serial.print(why);
    Serial.println(")");
  }
  test = T::NONE;
}

bool busy() { return test != T::NONE; }
bool rawPwm() { return raw; }
bool ownsLed() { return ledOwned; }
bool telemetryOn() { return telemetry; }
bool missionReleased() { return released; }

void handleChar(char ch) {
  if (!inited) return;

  // numeric argument accumulation ('v' '1' '2' '0' '\n')
  if (argFor) {
    if (ch >= '0' && ch <= '9') {
      argVal = argVal * 10 + (uint32_t)(ch - '0');
      argSeen = true;
      return;
    }
    const uint8_t cmd = argFor;
    const uint32_t v = argVal;
    const bool seen = argSeen;
    argFor = 0;
    argVal = 0;
    argSeen = false;
    if (cmd == 'v' && seen) {
      duty = (uint16_t)(v > 255 ? 255 : v);
      start(T::VEL, "VEL (RAW duty, 3 s)", 6000);
      return;
    }
    if (ch == '\r' || ch == '\n') return;   // nothing else to do with the delimiter
    // fall through: treat ch as a fresh command
  }

  if (ch == '\r' || ch == '\n' || ch == ' ') return;

  if (ch == '0') { abort("operator"); return; }

  if ((test == T::LINECAL || test == T::ODOCAL || test == T::AUTOCAL) && (ch == 'n' || ch == 'N')) {
    LineCal::onChar(ch);
    OdoCal::onChar(ch);
    return;
  }

  if (busy() && ch != '?' && ch != 'q') {
    Serial.println("A test is running. '0' aborts it first.");
    return;
  }

  switch (ch) {
    case '?': help(); return;
    case 'q':
      telemetry = !telemetry;
      Serial.print("telemetry ");
      Serial.println(telemetry ? "ON" : "OFF");
      return;
    case 'M':
      released = true;
      telemetry = true;
      Serial.println("Statechart RELEASED. Press the START button. '0' does not stop it;");
      Serial.println("reset the board to come back to the harness.");
      return;
    case 'X':
      Serial.println("U5: hanging loop, expect WDT reset into FAULT");
      stopAll();
      for (;;) {}

    case 's': start(T::STREAM, "STREAM (all sensors, '0' to stop)", 0); return;
    case 'e': start(T::ENC, "ENC (30 s; push the robot 100 cm by hand)", 35000);
              snapEnc(); return;
    case 'l':
    case 'L': {
      LineSensor* tgt = (ch == 'l') ? c.line : c.line2;
      if (!tgt) { Serial.println("No second line sensor configured."); return; }
      lineTarget = tgt;
      lineLabel = (ch == 'l') ? "LINE1" : "LINE2";
      start(T::LINE, (ch == 'l') ? "LINE 1 (front, A3/A2/A1) calibration"
                                 : "LINE 2 (A6/A5/A4) calibration", 25000);
      for (uint8_t i = 0; i < 3; i++) { floorMax[i] = 0; tapeMin[i] = 4095; }
      Serial.println(">>> Hold THIS module's 3 sensors over BARE FLOOR. 8 s.");
      return;
    }
    case 'n': start(T::RANGE, "RANGE (front US / rear US, 20 s)", 25000); return;
    case 'r': start(T::IR, "IR (20 s)", 25000); return;
    case 'b': start(T::BATT, "BATTERY (10 s)", 15000); return;
    case 'g':
      start(T::LED, "LED state walk", 20000);
      Serial.print("  -> ");
      Serial.println(stateStr(State::IDLE));
      return;
    case 'i':
      Serial.print("Encoder heading estimate (deg): ");
      Serial.println(heading(), 1);
      return;

    case 'p':
      duty = 0;
      start(T::DEADBAND, "RAW duty ramp -> PWM_DEADBAND", 40000);
      return;
    case 'k':
      duty = 50;
      start(T::SPEEDCAL, "RAW duty sweep -> PWM_PER_CMS", 40000);
      return;
    case 'o':
      duty = 40;
      start(T::SPINMIN, "RAW spin ramp -> PIVOT_PWM_AT_MIN", 40000);
      return;
    case 'v':
      argFor = 'v';
      argVal = 0;
      argSeen = false;
      return;

    case 'd': start(T::STRAIGHT, "Motion::straight 100 cm", 20000); return;
    case 'j': start(T::TURN, "Motion::turnTo +90 / back", 25000); return;
    case '3': start(T::REAR, "reverse 40 cm with rear guard", 20000); return;

    case '1': start(T::I1, "I1: 200 cm straight + 180 deg turn", 45000); return;
    case '2': start(T::I2, "I2: one Planner U-turn cycle", 40000); return;
    case 'C':
      start(T::LINECAL, "LINE CALIBRATION RUN ('0' aborts)", 0);
      LineCal::start(c.motion, c.line, c.line2);
      return;
    case 'O':
      start(T::ODOCAL, "ODOMETRY + PIVOT CALIBRATION ('0' aborts)", 0);
      OdoCal::start(c.motion, c.us);
      return;
    case 'A':
      start(T::AUTOCAL, "ALL CALIBRATION: line run, then odometry + pivot ('0' aborts)", 0);
      autoOdo = false;
      LineCal::start(c.motion, c.line, c.line2);
      return;

    default:
      Serial.print("Unknown command '");
      Serial.print(ch);
      Serial.println("'. '?' for help.");
      return;
  }
}

void fast() {
  if (inited && (test == T::LINECAL || (test == T::AUTOCAL && !autoOdo))) LineCal::sample();
}

bool tick() {
  if (!inited || test == T::NONE) return false;

  if (limitMs && millis() - tStart > limitMs) { abort("hard time limit"); return false; }

  // Any test that moves the robot yields to the IR sensors, exactly as the
  // statechart does. A bring-up harness that ignores them is how robots get
  // driven into people's shins.
  // (Not the calibration runs: the IR modules read "blocked" whenever the
  // motors stop, which would abort them at every pause. Stay with the robot.)
  if (test >= T::DEADBAND && test < T::LINECAL && c.ir->any()) { abort("IR obstacle"); return true; }

  switch (test) {
    case T::STREAM:    tickStream(); break;
    case T::ENC:       tickEnc(); break;
    case T::LINE:      tickLine(); break;
    case T::RANGE:     tickRange(); break;
    case T::IR:        tickIr(); break;
    case T::BATT:      tickBatt(); break;
    case T::LED:       tickLed(); break;
    case T::DEADBAND:  tickDeadband(); break;
    case T::VEL:       tickVel(); break;
    case T::SPEEDCAL:  tickSpeedCal(); break;
    case T::SPINMIN:   tickSpinMin(); break;
    case T::TURN:      tickTurn(); break;
    case T::STRAIGHT:  tickStraight(); break;
    case T::REAR:      tickRear(); break;
    case T::I1:        tickI1(); break;
    case T::I2:        tickI2(); break;
    case T::LINECAL:   if (!LineCal::tick()) finish("LINE CALIBRATION"); break;
    case T::ODOCAL:    if (!OdoCal::tick()) finish("ODOMETRY CALIBRATION"); break;
    case T::AUTOCAL:
      if (!autoOdo) {
        if (!LineCal::tick()) { autoOdo = true; OdoCal::start(c.motion, c.us); }
      } else if (!OdoCal::tick()) {
        finish("ALL CALIBRATION");
      }
      break;
    case T::NONE:      break;
  }
  return test != T::NONE;
}

}  // namespace BringUp
