#!/bin/sh
set -eu
cd "$(dirname "$0")"
tmpdir=$(mktemp -d)
trap 'rm -rf "$tmpdir"' EXIT
for odo in 0 1; do
  for mode in 0 1; do
    g++ -std=c++11 -Wall -Wextra -DTEST_MODE="$mode" -DODOMETRY_ENCODERS="$odo" -Imock -I../CeruleanPlow ../CeruleanPlow/*.cpp -x c++ ../CeruleanPlow/CeruleanPlow.ino mock/main.cpp -o "$tmpdir/check"
    "$tmpdir/check"
  done
done
# Arena simulation: full 290 s mission against a robot model with errors
# (wheel speed, pivot rate, drift). Prints coverage; fails only on a FAULT.
g++ -std=c++11 -O1 -DMOCK_SERIAL_STDOUT -Imock -I../CeruleanPlow ../CeruleanPlow/*.cpp -x c++ ../CeruleanPlow/CeruleanPlow.ino mock/arena.cpp -o "$tmpdir/arena"
for model in "1 1 0" "1.05 0.95 0.2" "0.95 1.1 -0.2"; do "$tmpdir/arena" $model | grep "^SIM"; done
# Obstacles: a box the ultrasonic sees, and a low one only the IR sees, with
# the IR misreading at every stop (as on the robot).
BOX=100,0 IRNOISE=1 "$tmpdir/arena" 1 1 0 | grep "^SIM box"
BOX=100,0 LOWBOX=1 IRNOISE=1 "$tmpdir/arena" 1 1 0 | grep "^SIM box"
# The front ultrasonic hearing its own plow at ~27 cm (2026-12-03 logs): the
# robot must learn to ignore it, not sit in AVOID, and still avoid a real box.
OWNECHO=27 "$tmpdir/arena" 1 1 0 | grep -E "^SIM (own|coverage)"
OWNECHO=27 BOX=100,0 IRNOISE=1 "$tmpdir/arena" 1 1 0 | grep -E "^SIM (own|box)"
# Line calibration run ('C') against the same model with motor noise.
g++ -std=c++11 -O1 -DTEST_MODE=1 -DMOCK_SERIAL_STDOUT -Imock -I../CeruleanPlow ../CeruleanPlow/*.cpp -x c++ ../CeruleanPlow/CeruleanPlow.ino mock/arena.cpp -o "$tmpdir/calsim"
"$tmpdir/calsim" 1.08 0.9 | grep -E "^----- replace|^constexpr|^CALSIM|^  spin|^  forward|^  back:"
g++ -std=c++11 -I../CeruleanPlow host_tests.cpp -o "$tmpdir/planner"
"$tmpdir/planner"
