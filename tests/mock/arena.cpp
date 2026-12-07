// Arena simulation: runs the REAL firmware (TEST_MODE 0, timed motion) against
// a simple physical model of the robot in a taped rectangle, for a full 290 s
// mission, and reports what the coverage logic did.
//
//   g++ -std=c++11 -DMOCK_SERIAL_STDOUT -Imock -I../CeruleanPlow (continued)
//       ../CeruleanPlow/*.cpp -x c++ ../CeruleanPlow/CeruleanPlow.ino mock/arena.cpp
//   ./a.out [speedError] [pivotError] [driftDegPerS]     e.g. ./a.out 1.06 0.95 0.3
//
// The model is deliberately imperfect: the real wheel speed differs from what
// the firmware assumes (speedError), pivots turn more/less (pivotError) and
// straight runs drift. It proves the LOGIC copes with that; it says nothing
// about the real robot's numbers.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "Motion.h"
#include "Supervisor.h"

uint32_t ms = 100;
uint32_t usExtra = 0;
void (*irq[128])();
int digital[128], adc[128], pwm[128];
Reset reset;
Reset* RSTC = &reset;
Port Serial;
void setup(); void loop();
extern Supervisor sup;

namespace {
// Arena: inner edge of the tape, robot centre starts at (0,0) facing +x.
double X0 = -15, X1 = 225, Y0 = -15, Y1 = 185;   // Y0 can be moved in (env START_GAP): corner start
const double TAPE = 4.8;
bool realSense = false;   // env REAL=1: module 1 high floor / low contrast + motor lift (arena log 2026-12-03)
double rx = 0, ry = 0, rh = 0;                  // TRUE pose (cm, deg)
double speedErr = 1.0, pivotErr = 1.0, drift = 0.0;
double worstOut = 0;                            // worst wheel excursion past the tape's OUTER edge
const double CELL = 2.0;
const double SENS_AHEAD = 10.0;   // where the line sensors REALLY are (cm ahead of the centre)
const int NX = (int)((X1 - X0) / CELL), NY = (int)((Y1 - Y0) / CELL);
std::vector<char> swept(NX * NY, 0);

bool onTape(double x, double y) {
  const bool insideOuter = x > X0 - TAPE && x < X1 + TAPE && y > Y0 - TAPE && y < Y1 + TAPE;
  const bool insideInner = x > X0 && x < X1 && y > Y0 && y < Y1;
  return insideOuter && !insideInner;
}
double outside(double x, double y) {           // distance past the OUTER tape edge (<=0 inside)
  double d = -1e9;
  d = std::max(d, (X0 - TAPE) - x); d = std::max(d, x - (X1 + TAPE));
  d = std::max(d, (Y0 - TAPE) - y); d = std::max(d, y - (Y1 + TAPE));
  return d;
}
void world(double fwd, double lat, double& x, double& y) {   // robot frame -> world
  const double a = rh * M_PI / 180;
  x = rx + fwd * cos(a) - lat * sin(a);
  y = ry + fwd * sin(a) + lat * cos(a);
}
int wheel(int pwmPin, int dirPin, uint8_t fwdLevel) {
  return (digital[dirPin] == fwdLevel ? 1 : -1) * pwm[pwmPin];
}
double speedOf(int duty) {                      // what the motors really do
  const int a = std::abs(duty);
  if (a <= 45) return 0;
  return (duty > 0 ? 1 : -1) * (a - cfg::PWM_DEADBAND) / cfg::PWM_PER_CMS * speedErr;
}

void physics(double dt) {
  const int dl = wheel(PIN_PWM_RL, PIN_DIR_RL, cfg::DIR_FWD_LEFT);
  const int dr = wheel(PIN_PWM_RR, PIN_DIR_RR, cfg::DIR_FWD_RIGHT);
  if ((dl > 0 && dr < 0) || (dl < 0 && dr > 0)) {       // pivot in place
    const double f = std::min(1.0, (std::abs(dr) - cfg::PWM_DEADBAND) /
                                   (double)(cfg::PIVOT_PWM_AT_MIN - cfg::PWM_DEADBAND));
    rh += (dr > 0 ? 1 : -1) * cfg::PIVOT_DEG_PER_S * pivotErr * std::max(0.0, f) * dt;
  } else {
    const double v = 0.5 * (speedOf(dl) + speedOf(dr));
    rx += v * dt * cos(rh * M_PI / 180);
    ry += v * dt * sin(rh * M_PI / 180);
    if (std::fabs(v) > 0.5) rh += drift * dt;
  }
  // Line sensors: two modules 10 cm ahead, centred 5 cm left / right of the axis.
  const int pins[6] = {PIN_LINE_L, PIN_LINE_C, PIN_LINE_R, PIN_LINE2_L, PIN_LINE2_C, PIN_LINE2_R};
  const double lat[6] = {6.5, 5, 3.5, -3.5, -5, -6.5};   // module 1 on the LEFT
  for (int i = 0; i < 6; i++) {
    double x, y; world(SENS_AHEAD, lat[i], x, y);
    int level = (onTape(x, y) ? 3000 : 1800) + (rand() % 200 - 100);
    if (realSense) {
      // Module 1 (i < 3): floor ~2450, tape ~2800, small noise. Module 2: floor
      // ~1800 with big noise, tape ~2650. Both lifted ~120 when the motors run.
      const int duty = std::max(std::abs(dl), std::abs(dr));
      const int lift = duty > 45 ? 120 : 0;
      level = i < 3 ? (onTape(x, y) ? 2800 : 2450) + lift + (rand() % 100 - 50)
                    : (onTape(x, y) ? 2650 : 1800) + lift + (rand() % 400 - 200);
    }
#if TEST_MODE
    // Calibration sim: motor noise lifts every channel with duty (arena log
    // 2026-12-03: ~1650 stopped, ~2450 at 12 cm/s, ~2700 at 15 cm/s).
    const int duty = std::max(std::abs(dl), std::abs(dr));
    const int lift = duty > 45 ? std::min(1300, 21 * (duty - 45)) : 0;
    level = (onTape(x, y) ? 2950 : 1650) + lift / (onTape(x, y) ? 3 : 1) + (rand() % 120 - 60);
#endif
    adc[pins[i]] = level;
  }
  // Wheels: front axle 4 cm behind the sensors, rear axle 9 cm behind centre, track 22 cm.
  const double wf[2] = {SENS_AHEAD - 4, -9}, wl[2] = {11, -11};
  for (double f : wf) for (double l : wl) {
    double x, y; world(f, l, x, y);
    worstOut = std::max(worstOut, outside(x, y));
  }
  // Plow: 22 cm wide, 13 cm ahead of the centre. Mark the cells it sweeps.
  for (double l = -11; l <= 11; l += 1) {
    double x, y; world(13, l, x, y);
    const int i = (int)((x - X0) / CELL), j = (int)((y - Y0) / CELL);
    if (i >= 0 && i < NX && j >= 0 && j < NY) swept[j * NX + i] = 1;
  }
}

double coverage() {
  int n = 0;
  for (char c : swept) n += c;
  return 100.0 * n / swept.size();
}

// Front ultrasonic. Mission sim: nothing in range. Calibration sim: a
// box (when placed) seen within +/-15 deg of straight ahead, else no echo.
bool boxOn = false, lowBox = false;
double boxX = 0, boxY = 0;
double frontRange() {
  if (!boxOn || lowBox) return -1;   // nothing in range: no echo -> "far"
  double sx, sy; world(12, 0, sx, sy);
  const double dx = boxX - sx, dy = boxY - sy;
  double off = atan2(dy, dx) * 180 / M_PI - rh;
  while (off > 180) off -= 360;
  while (off < -180) off += 360;
  return std::fabs(off) <= 15 ? std::sqrt(dx * dx + dy * dy) - 10 : -1;   // box face 10 cm in front of its centre
}
// Mission sim obstacle (env BOX="x,y"): a 20 x 20 cm box. LOWBOX=1: too low
// for the ultrasonic (only the IR sees it). IRNOISE=1: both IR modules misread
// "blocked" for 300 ms whenever the motors stop (as on the real robot).
bool irNoise = false;
int contactTicks = 0;
uint32_t stoppedAt = 0; bool wasDriving = false;
void irModel() {
  if (!boxOn) { digital[PIN_IR_L] = digital[PIN_IR_R] = HIGH; }
  else {
    for (int k = 0; k < 2; k++) {
      double sx, sy; world(13, k == 0 ? 8 : -8, sx, sy);
      const double dx = boxX - sx, dy = boxY - sy;
      double off = atan2(dy, dx) * 180 / M_PI - rh;
      while (off > 180) off -= 360;
      while (off < -180) off += 360;
      const bool see = std::fabs(off) < 25 && std::sqrt(dx * dx + dy * dy) - 10 < 15;
      digital[k == 0 ? PIN_IR_L : PIN_IR_R] = see ? LOW : HIGH;
    }
    // body contact: robot ~26 x 22, box 20 x 20 -> centres closer than ~21 cm
    if (std::hypot(boxX - rx, boxY - ry) < 21) {
      if (getenv("CONTACT") && contactTicks % 50 == 0) printf("CONTACT t=%u robot %.1f,%.1f h=%.1f\n", (unsigned)ms, rx, ry, rh);
      contactTicks++;
    }
  }
  if (irNoise) {
    const bool driving = pwm[PIN_PWM_RL] > 0 || pwm[PIN_PWM_RR] > 0;
    if (wasDriving && !driving) stoppedAt = ms;
    wasDriving = driving;
    if (!driving && ms - stoppedAt < 300) digital[PIN_IR_L] = LOW;
  }
}

double ownEcho = 0;
void tick() {
  const uint32_t start = ms;
  irModel();
  double r = frontRange();
  if (ownEcho > 0) {   // the sensor also hears its own plow / the floor (+/- 1 cm)
    const double e = ownEcho + (rand() % 21 - 10) * 0.1;
    if (r <= 0 || e < r) r = e;
  }
  digital[PIN_US_ECHO] = HIGH; irq[PIN_US_ECHO]();
  if (r > 0) {
    usExtra += (uint32_t)(r / 0.01715);
    ms += usExtra / 1000; usExtra %= 1000;
    digital[PIN_US_ECHO] = LOW; irq[PIN_US_ECHO]();
  } else {
    digital[PIN_US_ECHO] = LOW;    // echo never comes back: reads as "far"
  }
  usExtra = 0;
  ms = start + 10;
  physics(0.010);
  loop();
  if (getenv("TRUEPOSE") && ms % (getenv("FINE") ? 100 : 500) == 0) printf("TRUE %u x=%.1f y=%.1f h=%.1f\n", (unsigned)ms, rx, ry, rh);
}
}  // namespace

#if TEST_MODE
#include "BringUp.h"
#include "LineCal.h"
#include "OdoCal.h"
#include "Motion.h"
extern Motion motion;
// Calibration sim: sensors 20 cm before the far tape, square to it. The
// "operator" puts the robot back there whenever the run waits for 'n'.
int main(int argc, char** argv) {
  if (argc > 1) speedErr = atof(argv[1]);
  if (argc > 2) pivotErr = atof(argv[2]);
  srand(1);
  for (auto& v : digital) v = HIGH;
  for (auto& v : adc) v = 1800;
  adc[PIN_VBAT] = 3000;
  setup();
  for (int i = 0; i < 4; i++) tick();
  BringUp::handleChar('A');   // line run, then odometry + pivot
  int blocks = 0;
  while (ms < 900000) {
    if (LineCal::waiting()) {
      rx = X1 - SENS_AHEAD - cfg::CAL_START_CM; ry = 90; rh = 0;
      BringUp::handleChar('n');
      blocks++;
    }
    if (OdoCal::waiting()) {   // operator: face a box 80 cm away, open floor around
      rx = 40; ry = 90; rh = 0; boxOn = true; boxX = 40 + 12 + 80 + 10; boxY = 90;
      BringUp::handleChar('n');
    }
    tick();
    if (!BringUp::busy()) break;
  }
  printf("CALSIM blocks=%d finished=%d at %u ms; model speedErr=%.2f pivotErr=%.2f -> measured ODO_SCALE %.3f, pivot %.1f deg/s (true %.1f)\n",
         blocks, !BringUp::busy(), (unsigned)ms, speedErr, pivotErr, motion.odoScale(),
         cfg::PIVOT_DEG_PER_S * motion.pivotScale(), cfg::PIVOT_DEG_PER_S * pivotErr);
  return 0;
}
#else
int main(int argc, char** argv) {
  if (getenv("REAL")) realSense = true;
  if (getenv("BOX")) { boxOn = true; sscanf(getenv("BOX"), "%lf,%lf", &boxX, &boxY); }
  if (getenv("LOWBOX")) lowBox = true;
  if (getenv("IRNOISE")) irNoise = true;
  if (getenv("OWNECHO")) ownEcho = atof(getenv("OWNECHO"));
  if (getenv("START_GAP")) Y0 = -atof(getenv("START_GAP"));
  if (argc > 1) speedErr = atof(argv[1]);
  if (argc > 2) pivotErr = atof(argv[2]);
  if (argc > 3) drift = atof(argv[3]);
  srand(1);
  for (auto& v : digital) v = HIGH;
  for (auto& v : adc) v = 1800;
  adc[PIN_VBAT] = 3000;
  digital[PIN_SIDE] = LOW;                      // arena is to the LEFT of the first lane
  setup();
  if (getenv("CALIBRATED")) {   // as if bring-up 'O' had measured the robot (within ~1 %)
    extern Motion motion;
    motion.setOdoScale(speedErr * 0.99); motion.setPivotScale(pivotErr * 1.01);
  }
  for (int i = 0; i < 4; i++) tick();
  digital[PIN_START] = LOW; for (int i = 0; i < 5; i++) tick(); digital[PIN_START] = HIGH;
  double cov240 = 0;
  uint32_t avoidTicks = 0;
  while (sup.state() != State::DONE && sup.state() != State::FAULT && ms < 300000) {
    tick();
    if (sup.state() == State::AVOID) avoidTicks++;
    if (!cov240 && sup.runMs() >= 240000) cov240 = coverage();
  }
  printf("\nSIM speedErr=%.2f pivotErr=%.2f drift=%.2f deg/s: end state %s %s\n",
         speedErr, pivotErr, drift, stateStr(sup.state()), sup.faultReason());
  printf("SIM coverage %.1f%% at 240 s, %.1f%% at end; worst wheel %.1f cm past the tape\n",
         cov240, coverage(), worstOut);
  if (ownEcho > 0) printf("SIM own echo at %.0f cm: %.1f s in AVOID\n", ownEcho, avoidTicks * 0.01);
  if (boxOn) printf("SIM box at %.0f,%.0f%s: in contact for %.1f s\n", boxX, boxY, lowBox ? " (low)" : "", contactTicks * 0.01);
  return sup.state() == State::FAULT ? 1 : 0;
}
#endif
