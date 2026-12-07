// LineCalMath.h — the number crunching behind the line-threshold calibration
// run (bring-up command 'C', see LineCal.cpp). Pure C++, no Arduino calls, so
// it is unit-tested on a PC (tests/host_tests.cpp).
//
// One LEG = the robot driving straight across the tape once (forward or
// backward, at one speed and one approach angle) while every channel's
// SMOOTHED level (LineSensor::level, the value the mission thresholds) is
// recorded at 100 Hz. For each channel a leg is boiled down to:
//   rest       level with the motors OFF just before the leg
//   floorMean  average level on bare floor while moving
//   floorHold  highest level the floor HELD for 3 samples in a row
//   tapeHold   highest level the tape HELD for 3 samples in a row
// "Held for 3 samples" is exactly what the mission needs to call it tape
// (LineSensor: 3 samples in a row above the on-level), so:
//   a threshold works on a leg  <=>  floorHold < threshold < tapeHold.
#pragma once
#include <stdint.h>

namespace linecal {

constexpr int CH = 6;          // module 1 L,C,R then module 2 L,C,R
constexpr int HOLD_N = 3;      // samples in a row, as in LineSensor::update()

struct ChanStats {
  uint16_t rest = 0, floorMean = 0, floorHold = 0, tapeHold = 0;
  bool sawTape = false;
};

struct Leg {
  float speed = 0, angle = 0;
  bool fwd = true;
  ChanStats ch[CH];
};

// Highest value held by n consecutive samples of v[a..b) (stride = channels).
inline uint16_t holdN(const uint16_t* v, int stride, int a, int b, int n) {
  uint16_t best = 0;
  for (int i = a; i + n <= b; i++) {
    uint16_t m = 0xFFFF;
    for (int k = 0; k < n; k++) { const uint16_t x = v[(i + k) * stride]; if (x < m) m = x; }
    if (m > best) best = m;
  }
  return best;
}

// One channel of one leg. trace points at that channel's first sample,
// consecutive samples are `stride` apart. The first `arm` samples are skipped
// (the mission ignores the sensors for LINE_ARM_MS after the wheels start).
// `guard` samples either side of the tape are counted as neither floor nor tape.
inline ChanStats analyse(const uint16_t* trace, int stride, int count, int arm,
                         int guard, uint16_t rest, uint16_t minBump) {
  ChanStats s;
  s.rest = rest;
  if (count - arm < 30) return s;                // leg too short to say anything
  // Floor reference: the first 20 samples after arming (well before the tape).
  uint32_t sum = 0;
  for (int i = arm; i < arm + 20; i++) sum += trace[i * stride];
  const uint16_t floor0 = (uint16_t)(sum / 20);
  int p = arm;
  for (int i = arm; i < count; i++) if (trace[i * stride] > trace[p * stride]) p = i;
  const uint16_t peak = trace[p * stride];
  if (peak < floor0 + minBump) {                 // never rose: no tape under this channel
    s.floorMean = floor0;
    s.floorHold = holdN(trace, stride, arm, count, HOLD_N);
    s.tapeHold = s.floorHold;
    return s;
  }
  s.sawTape = true;
  // Tape region: the run of samples around the peak above half-way.
  const uint16_t half = floor0 + (peak - floor0) / 2;
  int a = p, b = p;
  while (a > arm && trace[(a - 1) * stride] > half) a--;
  while (b + 1 < count && trace[(b + 1) * stride] > half) b++;
  s.tapeHold = holdN(trace, stride, a, b + 1, HOLD_N);
  // Floor: everything else, minus the guard band.
  const int fa = a - guard, fb = b + 1 + guard;
  uint16_t h1 = fa > arm ? holdN(trace, stride, arm, fa, HOLD_N) : 0;
  uint16_t h2 = fb < count ? holdN(trace, stride, fb, count, HOLD_N) : 0;
  s.floorHold = h1 > h2 ? h1 : h2;
  sum = 0;
  int n = 0;
  for (int i = arm; i < count; i++) {
    if (i >= fa && i < fb) continue;
    sum += trace[i * stride];
    n++;
  }
  s.floorMean = n ? (uint16_t)(sum / n) : floor0;
  return s;
}

// Which channels are usable: saw the tape on at least half the forward legs.
inline uint8_t liveChannels(const Leg* legs, int n) {
  uint8_t mask = 0;
  for (int c = 0; c < CH; c++) {
    int fwd = 0, saw = 0;
    for (int i = 0; i < n; i++) if (legs[i].fwd) { fwd++; if (legs[i].ch[c].sawTape) saw++; }
    if (fwd && 2 * saw >= fwd) mask |= 1 << c;
  }
  return mask;
}

// Filter for which legs count: forward only, and one speed or all (speed < 0).
inline bool use(const Leg& l, bool fwdOnly, float speed) {
  if (fwdOnly && !l.fwd) return false;
  return speed < 0 || (l.speed > speed - 0.01f && l.speed < speed + 0.01f);
}

// ---- Mode 1: one fixed level for every channel (LINE_RELATIVE = false) ----
struct Fixed {
  bool ok = false;           // a level exists that works on every counted leg
  int16_t margin = 0;        // counts from the level to the nearest failure (< 0: none works)
  uint16_t on = 0, off = 0;  // suggested LINE_TH_ON / LINE_TH_OFF
  uint16_t maxFloor = 0, minTape = 4095;
  int limFloorLeg = -1, limFloorCh = -1, limTapeLeg = -1, limTapeCh = -1;
};

inline Fixed fixedLevel(const Leg* legs, int n, uint8_t live, bool fwdOnly, float speed) {
  Fixed f;
  int used = 0;
  for (int i = 0; i < n; i++) {
    if (!use(legs[i], fwdOnly, speed)) continue;
    for (int c = 0; c < CH; c++) {
      if (!(live & (1 << c))) continue;
      const ChanStats& s = legs[i].ch[c];
      used++;
      if (s.floorHold > f.maxFloor) { f.maxFloor = s.floorHold; f.limFloorLeg = i; f.limFloorCh = c; }
      if (s.sawTape && s.tapeHold < f.minTape) { f.minTape = s.tapeHold; f.limTapeLeg = i; f.limTapeCh = c; }
    }
  }
  if (!used || f.minTape == 4095) return f;
  f.margin = (int16_t)(((int)f.minTape - (int)f.maxFloor) / 2);
  f.ok = f.margin > 0;
  f.on = (uint16_t)(((int)f.minTape + (int)f.maxFloor) / 2);
  // Release half-way between the floor and the on-level.
  f.off = (uint16_t)(((int)f.on + (int)f.maxFloor) / 2);
  return f;
}

// ---- Mode 2: each channel relative to its own moving floor (LINE_RELATIVE = true) ----
// on = floor + frac * (dark - floor). The mission learns each channel's floor
// while cruising, so the leg's own floorMean stands in for it here.
struct Relative {
  bool ok = false;
  int16_t margin = 0;        // worst-case counts, comparable with Fixed::margin
  float frac = 0, offFrac = 0;
  float fracFloor = 0, fracTape = 1;   // the frac must lie between these two
};

inline Relative relativeLevel(const Leg* legs, int n, uint8_t live, bool fwdOnly,
                              float speed, float dark) {
  Relative r;
  bool any = false;
  for (int pass = 0; pass < 2; pass++) {
    int16_t worst = 32767;
    for (int i = 0; i < n; i++) {
      if (!use(legs[i], fwdOnly, speed)) continue;
      for (int c = 0; c < CH; c++) {
        if (!(live & (1 << c))) continue;
        const ChanStats& s = legs[i].ch[c];
        const float room = dark - s.floorMean;
        if (room <= 1.0f) continue;
        if (pass == 0) {
          const float ff = (s.floorHold - (float)s.floorMean) / room;
          if (ff > r.fracFloor) r.fracFloor = ff;
          if (s.sawTape) {
            const float ft = (s.tapeHold - (float)s.floorMean) / room;
            if (ft < r.fracTape) r.fracTape = ft;
            any = true;
          }
        } else {
          const float on = s.floorMean + r.frac * room;
          int16_t m = (int16_t)(on - s.floorHold);
          if (s.sawTape) { const int16_t mt = (int16_t)(s.tapeHold - on); if (mt < m) m = mt; }
          if (m < worst) worst = m;
        }
      }
    }
    if (pass == 0) {
      if (!any) return r;
      r.frac = 0.5f * (r.fracFloor + r.fracTape);
      r.offFrac = 0.5f * r.frac;
    } else {
      r.margin = worst == 32767 ? 0 : worst;
      r.ok = r.margin > 0;
    }
  }
  return r;
}

// ---- Mode 2 (LINE_MODE 2, the default): a margin per channel ----
// The mission learns each channel's floor while driving and calls it tape at
// floor + margin. From the forward legs at the cruise speed: the margin must be
// above how far the floor rises over its average (floorHold - floorMean) and
// below how far the tape does (tapeHold - floorMean); take the middle.
struct Margins {
  uint16_t m[CH] = {0, 0, 0, 0, 0, 0};
  int16_t room[CH] = {0, 0, 0, 0, 0, 0};   // half the gap; <= 0: the channel cannot tell tape from floor
};

inline Margins channelMargins(const Leg* legs, int n, float speed) {
  Margins out;
  for (int c = 0; c < CH; c++) {
    int lo = 0, hi = 32767; bool any = false;
    for (int i = 0; i < n; i++) {
      if (!use(legs[i], true, speed)) continue;
      const ChanStats& s = legs[i].ch[c];
      const int fl = (int)s.floorHold - (int)s.floorMean;
      if (fl > lo) lo = fl;
      if (s.sawTape) { const int tp = (int)s.tapeHold - (int)s.floorMean; if (tp < hi) hi = tp; any = true; }
    }
    if (!any) continue;
    out.room[c] = (int16_t)((hi - lo) / 2);
    out.m[c] = (uint16_t)(hi > lo ? (lo + hi) / 2 : lo + 30);
  }
  return out;
}

}  // namespace linecal
