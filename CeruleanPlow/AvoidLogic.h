// AvoidLogic.h — obstacle decision rules (SK, U12). Pure functions so the
// 10 recorded bench scenarios can be replayed on a PC (tests/host_tests.cpp).
#pragma once

struct ObsInputs {
  float tofCm; bool tofOk;
  float usCm;  bool usOk;
  bool irL, irR;
};

enum class ObsAction : unsigned char { NONE, AVOID, ESTOP };

namespace avoidlogic {
constexpr float AVOID_CM = 30.0f, CLEAR_CM = 40.0f;

// Nearest valid range; -1 if neither range sensor is valid.
inline float nearestCm(const ObsInputs& in) {
  float d = -1.0f;
  if (in.tofOk) d = in.tofCm;
  if (in.usOk && (d < 0 || in.usCm < d)) d = in.usCm;
  return d;
}

// Priority: IR (imminent, possibly moving) > range < 30 cm > nothing.
inline ObsAction classify(const ObsInputs& in) {
  if (in.irL || in.irR) return ObsAction::ESTOP;
  float d = nearestCm(in);
  return (d >= 0 && d < AVOID_CM) ? ObsAction::AVOID : ObsAction::NONE;
}

// Clear only if at least one range sensor is valid and every valid one
// reads beyond CLEAR_CM — an invalid sensor never counts as "clear".
inline bool frontClear(const ObsInputs& in) {
  if (in.irL || in.irR || (!in.tofOk && !in.usOk)) return false;
  return (!in.tofOk || in.tofCm > CLEAR_CM) && (!in.usOk || in.usCm > CLEAR_CM);
}

// Detour side (+1 left, -1 right). Documented rule:
//  1) prefer the already-swept side (known to be inside the arena, no cubes);
//     on the first lane there is none, so use the lane-shift side;
//  2) if the corner IR on the preferred side is active, use the other side.
inline int chooseSide(int sweptSide, int lanesDone, bool irL, bool irR) {
  int s = lanesDone == 0 ? -sweptSide : sweptSide;
  if (s > 0 && irL && !irR) s = -1;
  if (s < 0 && irR && !irL) s = 1;
  return s;
}
}  // namespace avoidlogic
