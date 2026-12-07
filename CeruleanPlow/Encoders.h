// Encoders.h — single-channel slotted encoders, rear-left and front-right (AF, U1).
// No direction info: callers know the sign from the commanded direction.
#pragma once
#include "Config.h"

namespace Encoders {
void begin();
// Single-channel sensors: latch applied motor polarity; coast retains its last sign.
void setDirections(int left, int right);
float headingDeg();
void zeroHeading();
void setHeadingDeg(float deg);   // re-reference (tape squaring)
void monitor(float appliedLeft, float appliedRight);
bool stalled();
uint32_t count(bool left);          // total accepted pulses since boot
float speedCmS(bool left);          // unsigned; 0 if no pulse within ENC_STALE_MS
uint32_t msSincePulse(bool left);
}
