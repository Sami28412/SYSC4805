// Watchdog.h — SAM3X8E hardware watchdog (AF, U5, R12).
// The WDT mode register is write-once after reset: start() may be called once.
#pragma once
#include <stdint.h>

namespace WatchdogTimer {
bool lastResetWasWatchdog();  // true if this boot was caused by a WDT reset
void start(uint32_t timeoutMs);
void feed();
}
