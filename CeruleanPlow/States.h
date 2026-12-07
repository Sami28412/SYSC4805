// States.h — statechart states (proposal §2.2). The LED colour for each state is
// in StatusLed.cpp, so keep that table in the same order as this list.
#pragma once
#include <stdint.h>

enum class State : uint8_t {
  IDLE = 0, CALIBRATE, SWEEP, BOUNDARY_PUSH, U_TURN, AVOID, E_STOP, DONE, FAULT
};

inline const char* stateStr(State s) {
  static const char* const names[] = {"IDLE", "CALIBRATE", "SWEEP", "BOUNDARY_PUSH",
                                      "U_TURN", "AVOID", "E_STOP", "DONE", "FAULT"};
  return names[static_cast<uint8_t>(s)];
}
