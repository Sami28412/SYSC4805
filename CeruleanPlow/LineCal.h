// LineCal.h — automatic line-threshold calibration run (bring-up command 'C',
// TEST_MODE 1). It is a side tool: the mission never calls it.
//
// Set-up: robot on the ARENA FLOOR, square to a straight piece of boundary
// tape, line sensors CAL_START_CM (20 cm) in front of the tape's inner edge,
// at least 30 cm of clear floor beyond the tape. Plow fitted, normal battery.
//
// What it does, for each approach angle (0, +20, -20 deg) and each speed
// (8, 10, 12, 15 cm/s): 1 s at rest, drive FORWARD across the tape, stop, drive
// BACK across it to the start. Every leg records all six smoothed line levels
// at 100 Hz and is summarised (LineCalMath.h). Between angles it waits for 'n'
// (or the START button) so you can square the robot up again.
//
// At the end it prints, for the mission's forward-only detection:
//   * the best single fixed level (LINE_TH_ON / OFF) and its safety margin,
//   * the best floor-relative fraction (LINE_ON_FRAC) and its margin,
//   * which of the two to use, the margin at each speed and each angle, and
//     which speed separates tape from floor best,
// as Config.h lines ready to paste. Each leg is also printed as a CSV row
// ("LEG,...") for a spreadsheet.
#pragma once
#include "Motion.h"
#include "LineSensor.h"

namespace LineCal {
void start(Motion* m, LineSensor* mod1, LineSensor* mod2);
void sample();          // 100 Hz, after the line sensors update
bool tick();            // 50 Hz; returns false once the run is finished
void onChar(char c);    // 'n' = continue after re-squaring the robot
void stop();
bool waiting();         // waiting for the operator between angle blocks
}
