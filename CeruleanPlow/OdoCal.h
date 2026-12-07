// OdoCal.h — measures ODO_SCALE and PIVOT_DEG_PER_S by itself (bring-up 'O',
// TEST_MODE 1). A side tool: the mission never calls it.
//
// Set-up: robot on the arena floor facing a flat box or wall 60-100 cm away,
// roughly square to it, with ~50 cm clear behind and nothing else within about
// 1 m around it at that same distance (it spins on the spot).
//
//  1. Distance: reads the range to the box at rest, drives CAL_ODO_CM toward it,
//     stops, reads it again, drives back, reads again. Real distance (range
//     change) / distance the robot thinks it drove = the ODO_SCALE correction.
//  2. Pivot rate: spins CAL_SPIN_DEG on the spot one way, then back the other
//     way, logging the range. The box comes past once per full turn; the time
//     between two sightings is one 360 deg turn -> real degrees per second.
//
// The results are applied straight away (send 'M' to run the mission with them
// without reflashing) and printed as Config.h lines to make them permanent.
#pragma once
#include "Motion.h"
#include "Ultrasonic.h"

namespace OdoCal {
void start(Motion* m, Ultrasonic* front);
bool tick();            // 50 Hz; false once finished
void onChar(char c);    // 'n' = start (after placing the robot)
bool waiting();
void stop();
}
