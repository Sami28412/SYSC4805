// Battery.h — pack voltage via Lab 4 divider on A0 (AF). Filtered, persistent
// CRITICAL required before reporting, because Lab 4 saw ~0.47 V of read noise.
#pragma once
#include "Config.h"

namespace Battery {
enum Level : uint8_t { GOOD, WARN, CRITICAL };
void begin();
void update();     // call at 50 Hz
float volts();
Level level();     // CRITICAL only after VBAT_CRIT_MS below threshold
}
