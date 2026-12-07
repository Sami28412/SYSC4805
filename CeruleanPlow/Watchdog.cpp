#include <Arduino.h>
#include "Watchdog.h"

// The Due core's default watchdogSetup() DISABLES the WDT (and the register is
// write-once), so it must be overridden. The WDT stays at its reset default
// (~16 s) until WatchdogTimer::start() writes the real timeout.
void watchdogSetup(void) {}

namespace WatchdogTimer {
bool lastResetWasWatchdog() {
  uint32_t type = (RSTC->RSTC_SR & RSTC_SR_RSTTYP_Msk) >> RSTC_SR_RSTTYP_Pos;
  return type == 2;  // 2 = watchdog reset (SAM3X datasheet, RSTC_SR.RSTTYP)
}
void start(uint32_t timeoutMs) { watchdogEnable(timeoutMs); }
void feed() { watchdogReset(); }
}  // namespace WatchdogTimer
