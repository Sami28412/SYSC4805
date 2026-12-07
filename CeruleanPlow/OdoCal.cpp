#include <Arduino.h>
#include <math.h>
#include "OdoCal.h"
#include "Config.h"

namespace {

Motion* mo = nullptr;
Ultrasonic* us = nullptr;
bool active = false, go = false, prompted = false;

enum Ph : uint8_t { OC_WAIT, OC_REST0, OC_FWD, OC_REST1, OC_BACK, OC_REST2, OC_SPIN, OC_REPORT };
Ph ph = OC_WAIT;
uint32_t t0 = 0, lastT = 0;
float h0 = 0, r0 = 0, r1 = 0, r2 = 0, startX = 0, startY = 0, pFwd = 0, pBack = 0, legCm = 0;
float fwdRatio = 0, backRatio = 0, spinRate[2] = {0, 0};
int spinDir = 0;      // 0 = CCW leg, 1 = CW leg
bool failed = false;

// Range samples at rest -> median.
float rs[60];
int nrs = 0;

// Spin: windows where the box is in the beam.
bool inWin = false;
int outRun = 0;
uint32_t winStart = 0, winLast = 0;
float centres[12];
int nCent = 0;
bool startWin = true;   // the robot starts facing the box: that first window is not a full pass

float median(float* v, int n) {
  for (int i = 1; i < n; i++) { float k = v[i]; int j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; } v[j + 1] = k; }
  return n ? v[n / 2] : -1.0f;
}

void collect() {
  const Reading<float> r = us->rangeCm();
  if (r.ok() && r.tMs != lastT && r.value < cfg::FAR_CM - 1.0f && nrs < 60) { rs[nrs++] = r.value; lastT = r.tMs; }
}

float pose() { return hypotf(mo->x() - startX, mo->y() - startY); }

void fail(const char* why) {
  Serial.print("!!! ODO CAL stopped: ");
  Serial.println(why);
  failed = true;
  mo->stop();
  ph = OC_REPORT;
}

void startRest(Ph p) { ph = p; t0 = millis(); nrs = 0; }

void startSpin() {
  inWin = true;          // facing the box now
  startWin = true;
  outRun = 0;
  nCent = 0;
  winStart = winLast = millis();
  h0 = mo->heading();
  mo->turnTo(h0 + (spinDir == 0 ? cfg::CAL_SPIN_DEG : -cfg::CAL_SPIN_DEG));
  ph = OC_SPIN;
}

// Called for every new range sample while spinning.
void spinSample(float range, uint32_t t) {
  const bool box = range < cfg::FAR_CM - 1.0f && fabsf(range - r2) < cfg::CAL_BOX_TOL_CM;
  if (box) {
    if (!inWin) { inWin = true; winStart = t; }
    winLast = t;
    outRun = 0;
  } else if (inWin && ++outRun >= 3) {     // 3 misses in a row: the box has gone by
    inWin = false;
    if (!startWin && nCent < 12) centres[nCent++] = 0.5f * (winStart + winLast);
    startWin = false;
  }
}

// One full turn = the median gap between consecutive sightings (close to the
// expected time; another object at the same range would give a shorter gap).
float spinPeriod() {
  if (nCent < 2) return 0;
  const float expect = 360000.0f / (cfg::PIVOT_DEG_PER_S * mo->pivotScale());
  float gaps[11]; int n = 0;
  for (int i = 1; i < nCent; i++) {
    const float g = centres[i] - centres[i - 1];
    if (g > 0.5f * expect && g < 1.8f * expect) gaps[n++] = g;
  }
  return n ? median(gaps, n) : 0;
}

void report() {
  Serial.println();
  Serial.println("===== ODOMETRY / PIVOT CALIBRATION RESULT =====");
  if (fwdRatio > 0 || backRatio > 0) {
    Serial.print("Distance: forward real/estimated = "); Serial.print(fwdRatio, 3);
    Serial.print(", back = "); Serial.println(backRatio, 3);
    float f = fwdRatio > 0 && backRatio > 0 ? 0.5f * (fwdRatio + backRatio) : (fwdRatio > 0 ? fwdRatio : backRatio);
    if (f > 0.5f && f < 1.6f) {
      mo->setOdoScale(mo->odoScale() * f);
      Serial.print("  -> ODO_SCALE now "); Serial.println(mo->odoScale(), 3);
    } else {
      Serial.println("  -> out of range, NOT applied (box moved? robot slipped?)");
    }
  }
  if (spinRate[0] > 0 || spinRate[1] > 0) {
    Serial.print("Pivot: CCW "); Serial.print(spinRate[0], 1);
    Serial.print(" deg/s, CW "); Serial.print(spinRate[1], 1); Serial.println(" deg/s");
    const float rate = spinRate[0] > 0 && spinRate[1] > 0 ? 0.5f * (spinRate[0] + spinRate[1])
                                                           : (spinRate[0] > 0 ? spinRate[0] : spinRate[1]);
    mo->setPivotScale(rate / cfg::PIVOT_DEG_PER_S);
    Serial.print("  -> pivot rate now "); Serial.print(cfg::PIVOT_DEG_PER_S * mo->pivotScale(), 1);
    Serial.println(" deg/s");
  }
  Serial.println("----- replace these lines in Config.h -----");
  Serial.print("constexpr float ODO_SCALE = "); Serial.print(mo->odoScale(), 3); Serial.println("f;");
  Serial.print("constexpr float PIVOT_DEG_PER_S = "); Serial.print(cfg::PIVOT_DEG_PER_S * mo->pivotScale(), 1); Serial.println("f;");
  Serial.println("-------------------------------");
  Serial.println("Applied now: send 'M' then press START to run the mission with these values.");
}

}  // namespace

namespace OdoCal {

void start(Motion* m, Ultrasonic* front) {
  mo = m; us = front;
  active = true; go = false; prompted = false; failed = false;
  fwdRatio = backRatio = 0; spinRate[0] = spinRate[1] = 0; spinDir = 0;
  ph = OC_WAIT;
}

void stop() { active = false; }
bool waiting() { return active && ph == OC_WAIT; }
void onChar(char c) { if (c == 'n' || c == 'N') go = true; }

bool tick() {
  if (!active) return false;
  switch (ph) {
    case OC_WAIT:
      if (!prompted) {
        prompted = true; go = false;
        Serial.println(">>> ODO/PIVOT: face a box or wall 60-100 cm away, ~50 cm clear behind,");
        Serial.println("    nothing else within ~1 m around. Send 'n' or press START.");
      }
      if (go || digitalRead(PIN_START) == LOW) { go = false; h0 = mo->heading(); startRest(OC_REST0); }
      return true;

    case OC_REST0:
      collect();
      if (millis() - t0 < 2000) return true;
      r0 = median(rs, nrs);
      Serial.print("  range at start "); Serial.print(r0, 1); Serial.print(" cm ("); Serial.print(nrs); Serial.println(" readings)");
      if (nrs < 5 || r0 < 40.0f || r0 > 150.0f) { fail("need a box 40-150 cm straight ahead"); return true; }
      legCm = r0 - 25.0f < cfg::CAL_ODO_CM ? r0 - 25.0f : cfg::CAL_ODO_CM;
      startX = mo->x(); startY = mo->y();
      mo->straight(h0, legCm, cfg::V_CRUISE);
      ph = OC_FWD;
      return true;

    case OC_FWD:
      if (mo->update() == MotionResult::BUSY) return true;
      pFwd = pose();
      startRest(OC_REST1);
      return true;

    case OC_REST1:
      collect();
      if (millis() - t0 < 1500) return true;
      r1 = median(rs, nrs);
      if (nrs >= 5 && pFwd > 5.0f) fwdRatio = (r0 - r1) / pFwd;
      Serial.print("  forward: thinks "); Serial.print(pFwd, 1); Serial.print(" cm, range says ");
      Serial.print(r0 - r1, 1); Serial.println(" cm");
      startX = mo->x(); startY = mo->y();
      mo->straight(h0, -legCm, cfg::V_CRUISE);
      ph = OC_BACK;
      return true;

    case OC_BACK:
      if (mo->update() == MotionResult::BUSY) return true;
      pBack = pose();
      startRest(OC_REST2);
      return true;

    case OC_REST2:
      collect();
      if (millis() - t0 < 1500) return true;
      r2 = median(rs, nrs);
      if (nrs >= 5 && pBack > 5.0f) backRatio = (r2 - r1) / pBack;
      Serial.print("  back:    thinks "); Serial.print(pBack, 1); Serial.print(" cm, range says ");
      Serial.print(r2 - r1, 1); Serial.println(" cm");
      if (nrs < 5) { fail("lost the box"); return true; }
      lastT = 0;
      startSpin();
      return true;

    case OC_SPIN: {
      const Reading<float> r = us->rangeCm();
      if (r.tMs != lastT) { lastT = r.tMs; spinSample(r.ok() ? r.value : cfg::FAR_CM, r.tMs); }
      if (mo->update() == MotionResult::BUSY) return true;
      const float T = spinPeriod();
      Serial.print(spinDir == 0 ? "  spin CCW: " : "  spin CW: ");
      Serial.print(nCent); Serial.print(" sightings");
      if (T > 0) {
        spinRate[spinDir] = 360000.0f / T;
        Serial.print(", one turn "); Serial.print(T / 1000.0f, 2); Serial.print(" s = ");
        Serial.print(spinRate[spinDir], 1); Serial.println(" deg/s");
      } else {
        Serial.println(" - not enough to time a turn (box too far / too narrow, or something else nearby)");
      }
      if (spinDir == 0) { spinDir = 1; startSpin(); return true; }
      ph = OC_REPORT;
      return true;
    }

    case OC_REPORT:
      report();
      active = false;
      return false;
  }
  return true;
}

}  // namespace OdoCal
