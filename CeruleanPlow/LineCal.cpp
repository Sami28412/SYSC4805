#include <Arduino.h>
#include <math.h>
#include "LineCal.h"
#include "LineCalMath.h"
#include "Config.h"

using linecal::CH;
using linecal::Leg;

namespace {

const float kSpeeds[] = {8.0f, 10.0f, 12.0f, 15.0f};   // cm/s (power rail fails near 20)
const float kAngles[] = {0.0f, 20.0f, -20.0f};         // approach angle off square, deg
constexpr int NS = sizeof(kSpeeds) / sizeof(kSpeeds[0]);
constexpr int NA = sizeof(kAngles) / sizeof(kAngles[0]);
constexpr int NLEG = NS * NA * 2;
constexpr int MAXS = 900;                               // 9 s per leg at 100 Hz

uint16_t trace[MAXS][CH];
int nSamp = 0;
bool rec = false;
Leg legs[NLEG];
int nLeg = 0;
uint32_t restSum[CH];
int restN = 0;
uint16_t restAvg[CH];

Motion* mo = nullptr;
LineSensor* mod[2] = {nullptr, nullptr};
bool active = false, go = false, prompted = false;

enum Ph : uint8_t { PH_WAIT, PH_TURN, PH_REST, PH_FWD, PH_PAUSE, PH_BACK, PH_TURNBACK, PH_REPORT };
Ph ph = PH_WAIT;
int ai = 0, si = 0;
float h0 = 0;
uint32_t t0 = 0;

const char* chName(int c) {
  // Physical position: L/R module from LINE_MOD1_IS_LEFT, then its L/C/R channel.
  static const char* const left[] = {"L-l", "L-c", "L-r", "R-l", "R-c", "R-r"};
  static const char* const right[] = {"R-l", "R-c", "R-r", "L-l", "L-c", "L-r"};
  return LINE_MOD1_IS_LEFT ? left[c] : right[c];
}

uint16_t level(int c) {
  LineSensor* m = mod[c / 3];
  return m ? m->level(c % 3) : 0;
}

float legCm(float angle) {
  return (cfg::CAL_START_CM + cfg::TAPE_W_CM + cfg::CAL_PAST_CM) / cosf(angle * 0.0174532925f);
}

void startLeg(bool fwd) {
  nSamp = 0;
  rec = true;
  const float a = kAngles[ai];
  mo->straight(h0 + a, fwd ? legCm(a) : -legCm(a), kSpeeds[si]);
  ph = fwd ? PH_FWD : PH_BACK;
}

void finishLeg(bool fwd) {
  rec = false;
  if (nLeg >= NLEG) return;
  Leg& l = legs[nLeg];
  l.speed = kSpeeds[si];
  l.angle = kAngles[ai];
  l.fwd = fwd;
  const int arm = cfg::LINE_ARM_MS / cfg::FAST_MS;
  for (int c = 0; c < CH; c++)
    l.ch[c] = linecal::analyse(&trace[0][c], CH, nSamp, arm, 30, restAvg[c], cfg::CAL_MIN_BUMP);
  // CSV row: LEG,n,angle,speed,dir, then per channel rest/floorMean/floorHold/tapeHold/saw
  Serial.print("LEG,"); Serial.print(nLeg); Serial.print(',');
  Serial.print(l.angle, 0); Serial.print(','); Serial.print(l.speed, 0); Serial.print(',');
  Serial.print(fwd ? "fwd" : "back");
  for (int c = 0; c < CH; c++) {
    const linecal::ChanStats& s = l.ch[c];
    Serial.print(','); Serial.print(s.rest);
    Serial.print(','); Serial.print(s.floorMean);
    Serial.print(','); Serial.print(s.floorHold);
    Serial.print(','); Serial.print(s.tapeHold);
    Serial.print(','); Serial.print(s.sawTape ? 1 : 0);
  }
  Serial.println();
  // One human line: worst floor vs weakest tape over the channels that saw it.
  uint16_t fl = 0, tp = 4095;
  for (int c = 0; c < CH; c++) {
    if (l.ch[c].floorHold > fl) fl = l.ch[c].floorHold;
    if (l.ch[c].sawTape && l.ch[c].tapeHold < tp) tp = l.ch[c].tapeHold;
  }
  Serial.print("  "); Serial.print(fwd ? "forward " : "back    ");
  Serial.print(l.speed, 0); Serial.print(" cm/s at "); Serial.print(l.angle, 0);
  Serial.print(" deg: floor up to "); Serial.print(fl);
  if (tp == 4095) Serial.println(", NO channel saw the tape (robot placed wrong?)");
  else { Serial.print(", tape down to "); Serial.print(tp);
         Serial.print(" -> gap "); Serial.println((int)tp - (int)fl); }
  nLeg++;
}

void printFixed(const char* label, const linecal::Fixed& f) {
  Serial.print(label);
  if (f.minTape == 4095) { Serial.println("no data"); return; }
  Serial.print("floor max "); Serial.print(f.maxFloor);
  Serial.print(", tape min "); Serial.print(f.minTape);
  Serial.print(", margin "); Serial.print(f.margin);
  Serial.println(f.ok ? "" : "  << no single level works");
}

void report() {
  const uint8_t live = linecal::liveChannels(legs, nLeg);
  Serial.println();
  Serial.println("===== LINE CALIBRATION RESULT (forward legs = what the mission uses) =====");
  Serial.print("Motor lift on bare floor (moving level - resting level), per speed:");
  for (int s = 0; s < NS; s++) {
    long sum = 0; int n = 0;
    for (int i = 0; i < nLeg; i++)
      if (legs[i].fwd && legs[i].speed == kSpeeds[s])
        for (int c = 0; c < CH; c++) if (live & (1 << c)) { sum += (long)legs[i].ch[c].floorMean - legs[i].ch[c].rest; n++; }
    Serial.print("  "); Serial.print(kSpeeds[s], 0); Serial.print(" cm/s: ");
    Serial.print(n ? sum / n : 0);
  }
  Serial.println();
  for (int c = 0; c < CH; c++)
    if (!(live & (1 << c))) {
      Serial.print("Channel "); Serial.print(chName(c));
      Serial.println(" did NOT see the tape on most legs: left out (check wiring / height).");
    }

  Serial.println("Fixed level, by speed:");
  int bestS = -1; int16_t bestM = -32768;
  for (int s = 0; s < NS; s++) {
    const linecal::Fixed f = linecal::fixedLevel(legs, nLeg, live, true, kSpeeds[s]);
    Serial.print("  "); Serial.print(kSpeeds[s], 0); Serial.print(" cm/s: ");
    printFixed("", f);
    if (f.minTape != 4095 && f.margin >= bestM) { bestM = f.margin; bestS = s; }
  }
  Serial.println("Fixed level, by approach angle (all speeds):");
  static Leg sub[NLEG];   // the legs at one angle
  for (int a = 0; a < NA; a++) {
    int k = 0;
    for (int i = 0; i < nLeg; i++) if (legs[i].angle == kAngles[a]) sub[k++] = legs[i];
    Serial.print("  "); Serial.print(kAngles[a], 0); Serial.print(" deg: ");
    printFixed("", linecal::fixedLevel(sub, k, live, true, -1.0f));
  }

  const linecal::Fixed fAll = linecal::fixedLevel(legs, nLeg, live, true, -1.0f);
  const linecal::Relative rAll = linecal::relativeLevel(legs, nLeg, live, true, -1.0f, cfg::LINE_DARK_COUNTS);
  const linecal::Fixed fBack = linecal::fixedLevel(legs, nLeg, live, false, -1.0f);
  printFixed("All speeds, FIXED level: ", fAll);
  Serial.print("All speeds, RELATIVE (floor + frac x (dark - floor)): frac must be between ");
  Serial.print(rAll.fracFloor, 3); Serial.print(" and "); Serial.print(rAll.fracTape, 3);
  Serial.print(", margin "); Serial.println(rAll.margin);
  printFixed("Forward AND backward legs, fixed (info only): ", fBack);
  if (fAll.limFloorLeg >= 0) {
    Serial.print("Limiting floor: channel "); Serial.print(chName(fAll.limFloorCh));
    Serial.print(" at "); Serial.print(legs[fAll.limFloorLeg].speed, 0); Serial.print(" cm/s, ");
    Serial.print(legs[fAll.limFloorLeg].angle, 0); Serial.println(" deg");
  }
  if (fAll.limTapeLeg >= 0) {
    Serial.print("Weakest tape:   channel "); Serial.print(chName(fAll.limTapeCh));
    Serial.print(" at "); Serial.print(legs[fAll.limTapeLeg].speed, 0); Serial.print(" cm/s, ");
    Serial.print(legs[fAll.limTapeLeg].angle, 0); Serial.println(" deg");
  }

  // Per-channel margins for LINE_MODE 2, at the mission's cruise speed.
  float cruise = kSpeeds[0];
  for (int k = 0; k < NS; k++) if (fabsf(kSpeeds[k] - cfg::V_CRUISE) < fabsf(cruise - cfg::V_CRUISE)) cruise = kSpeeds[k];
  const linecal::Margins mg = linecal::channelMargins(legs, nLeg, cruise);
  Serial.print("Per-channel margins at "); Serial.print(cruise, 0); Serial.println(" cm/s (LINE_MODE 2):");
  for (int c = 0; c < CH; c++) {
    Serial.print("  "); Serial.print(chName(c)); Serial.print(": margin "); Serial.print(mg.m[c]);
    if (!mg.m[c]) Serial.println("  (never saw the tape: learned from noise instead)");
    else if (mg.room[c] <= 0) Serial.println("  << tape and floor OVERLAP on this channel: lower the module to ~3 mm / check its wiring");
    else { Serial.print("  (+/- "); Serial.print(mg.room[c]); Serial.println(" counts to spare)"); }
    if (mg.m[c] && mod[c / 3]) mod[c / 3]->setMargin(c % 3, mg.m[c]);   // applied now
  }

  Serial.println();
  Serial.println("----- replace this line in Config.h -----");
  Serial.print("constexpr uint16_t LINE_MARGIN_CAL[6] = {");
  for (int c = 0; c < CH; c++) { Serial.print(mg.m[c]); Serial.print(c < CH - 1 ? ", " : "};\n"); }
  Serial.println("// (alternatives, if you switch LINE_MODE:)");
  if (!fAll.ok && !rAll.ok) {
    Serial.println("// Neither mode separates tape from floor at every speed tested.");
    if (bestS >= 0) {
      const linecal::Fixed fb = linecal::fixedLevel(legs, nLeg, live, true, kSpeeds[bestS]);
      Serial.print("// Best speed: "); Serial.print(kSpeeds[bestS], 0);
      Serial.println(" cm/s. If you run the sweep AND the lane shift at that speed:");
      Serial.print("//   constexpr float V_CRUISE = "); Serial.print(kSpeeds[bestS], 1); Serial.println("f;");
      Serial.println("//   constexpr float V_SHIFT  = V_CRUISE;");
      Serial.println("// LINE_MODE 0:");
      Serial.print("//   constexpr uint16_t LINE_TH_ON  = "); Serial.print(fb.on); Serial.println(";");
      Serial.print("//   constexpr uint16_t LINE_TH_OFF = "); Serial.print(fb.off); Serial.println(";");
      if (!fb.ok) Serial.println("// Still overlapping even at that speed: fix the motor/sensor grounding first.");
    }
  } else if (fAll.margin >= rAll.margin) {
    Serial.print("// FIXED wins: margin "); Serial.print(fAll.margin);
    Serial.print(" vs relative "); Serial.println(rAll.margin);
    Serial.println("// LINE_MODE 0:");
    Serial.print("//   constexpr uint16_t LINE_TH_ON  = "); Serial.print(fAll.on); Serial.println(";");
    Serial.print("//   constexpr uint16_t LINE_TH_OFF = "); Serial.print(fAll.off); Serial.println(";");
  } else {
    Serial.print("// RELATIVE wins: margin "); Serial.print(rAll.margin);
    Serial.print(" vs fixed "); Serial.println(fAll.margin);
    Serial.println("// LINE_MODE 1 assumes the floor level at the speed in use is learned: keep V_SHIFT = V_CRUISE.");
    Serial.print("//   constexpr float LINE_ON_FRAC  = "); Serial.print(rAll.frac, 3); Serial.println("f;");
    Serial.print("//   constexpr float LINE_OFF_FRAC = "); Serial.print(rAll.offFrac, 3); Serial.println("f;");
  }
  if (bestS >= 0) {
    Serial.print("// Speed with the clearest tape signal: "); Serial.print(kSpeeds[bestS], 0);
    Serial.println(" cm/s (bigger margin = fewer misses and false tapes).");
  }
  Serial.println("-------------------------------");
  Serial.println("Margins applied now: send 'M' then press START to run the mission with them.");
}

}  // namespace

namespace LineCal {

void start(Motion* m, LineSensor* m1, LineSensor* m2) {
  mo = m; mod[0] = m1; mod[1] = m2;
  nLeg = 0; ai = 0; si = 0; rec = false; go = false; prompted = false;
  ph = PH_WAIT;
  active = true;
}

void stop() { active = false; rec = false; }

bool waiting() { return active && ph == PH_WAIT; }

void onChar(char c) { if (c == 'n' || c == 'N') go = true; }

void sample() {
  if (!active) return;
  if (ph == PH_REST) {
    for (int c = 0; c < CH; c++) restSum[c] += level(c);
    restN++;
  }
  if (rec && nSamp < MAXS) {
    for (int c = 0; c < CH; c++) trace[nSamp][c] = level(c);
    nSamp++;
  }
}

bool tick() {
  if (!active) return false;
  MotionResult r;
  switch (ph) {
    case PH_WAIT:
      if (!prompted) {
        prompted = true;
        go = false;   // an 'n' sent earlier must not skip the re-squaring
        Serial.print(">>> Angle block "); Serial.print(ai + 1); Serial.print('/'); Serial.print(NA);
        Serial.print(" ("); Serial.print(kAngles[ai], 0); Serial.println(" deg off square).");
        Serial.print("    Square the robot to the tape, sensors ");
        Serial.print(cfg::CAL_START_CM, 0);
        Serial.println(" cm before its inner edge, clear floor beyond. Send 'n' or press START.");
      }
      if (go || digitalRead(PIN_START) == LOW) {
        go = false; prompted = false;
        h0 = mo->heading();
        if (kAngles[ai] != 0.0f) { mo->turnTo(h0 + kAngles[ai]); ph = PH_TURN; }
        else { ph = PH_REST; t0 = millis(); restN = 0; for (int c = 0; c < CH; c++) restSum[c] = 0; }
      }
      return true;

    case PH_TURN:
      if (mo->update() == MotionResult::BUSY) return true;
      ph = PH_REST; t0 = millis(); restN = 0;
      for (int c = 0; c < CH; c++) restSum[c] = 0;
      return true;

    case PH_REST:
      if (millis() - t0 < 1000) return true;
      for (int c = 0; c < CH; c++) restAvg[c] = restN ? restSum[c] / restN : 0;
      startLeg(true);
      return true;

    case PH_FWD:
    case PH_BACK:
      r = mo->update();
      if (r == MotionResult::BUSY) return true;
      finishLeg(ph == PH_FWD);
      if (ph == PH_FWD) { ph = PH_PAUSE; t0 = millis(); return true; }
      if (++si < NS) {
        ph = PH_REST; t0 = millis(); restN = 0;
        for (int c = 0; c < CH; c++) restSum[c] = 0;
      } else if (kAngles[ai] != 0.0f) {
        mo->turnTo(h0); ph = PH_TURNBACK;
      } else {
        ph = PH_TURNBACK;   // nothing to undo
      }
      return true;

    case PH_PAUSE:
      if (millis() - t0 < 700) return true;
      startLeg(false);
      return true;

    case PH_TURNBACK:
      if (kAngles[ai] != 0.0f && mo->update() == MotionResult::BUSY) return true;
      si = 0;
      if (++ai < NA) { ph = PH_WAIT; return true; }
      ph = PH_REPORT;
      return true;

    case PH_REPORT:
      report();
      active = false;
      return false;
  }
  return true;
}

}  // namespace LineCal
