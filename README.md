# Team Cerulean firmware — v15 (2026-12-03): "always in AVOID" fixed, stop messages say which sensor and what value

## Why it was always in AVOID

The front ultrasonic was hearing **its own echo**: a steady 26-34 cm with nothing in front (the plow or the floor reflecting the beam). In the log it read 25.8-27.9 cm while the robot backed up 14 cm, and 34.4 cm without change while driving forward. A real box gets ~14 cm further away when you back up 14 cm. This reading stayed the same. Every time it dipped under 30 cm the robot stopped, and the v14 standing check "confirmed" it (13/13 readings near, because the echo really is always there), so it detoured again and again.

**Hardware fix (do this too):** tilt the front ultrasonic up 5-10 deg, or move it forward so the plow is not in its cone (~15 deg either side). Check with the robot on the floor, nothing in front: telemetry column `frontUS` should read 200 (no echo), not 26-34.

## What v15 does

1. **Back-up check instead of the standing check.** Under 30 cm the robot stops, reads 0.3 s, backs up 6 cm and reads again.
   * The range grew by about the distance backed -> **real obstacle** -> detour.
   * The range did not change -> **its own echo** -> that distance (+/- 3 cm) is ignored from then on, and the sweep carries on.
   The whole check takes ~1.7 s and happens once. After that the echo no longer stops it.
2. **The own echo is also spotted while sweeping**: a reading under 1 m that stays within 3 cm over 10 cm of driving cannot be in front of the robot, so its distance is ignored.
3. A real obstacle is still seen inside the ignored band's range: the sensor reports the nearest echo, so a box closer than the echo shows up (the arena sim with a 27 cm own echo still detours round the box with no contact; it triggered at 23.7 cm).

## New messages: which sensor, what value, what threshold

| Message | Meaning |
|---|---|
| `AVOID? front US 27.4 cm < 30 cm -> stop, back up to check it is real` | front ultrasonic under `AVOID_CM` |
| `AVOID check: backed 4.8 cm, front US 22.7 -> 26.4 cm (+3.7): REAL obstacle -> detour to the LEFT` | range moved with the robot |
| `AVOID check: backed 4.8 cm, front US 27.0 -> 26.8 cm (-0.2): did not move with the robot -> its own echo` | ignored from now on |
| `AVOID check: front US now 45.0 cm at rest -> nothing there, carry on` | one odd reading |
| `FRONT US own echo at 27.0 cm (...): readings 24-30 cm now ignored` | the band that is filtered out |
| `STOP: IR left=clear right=BLOCKED (low for 100 ms while driving forward 5.8 s)` | IR stop while sweeping |
| `IR still BLOCKED after 3 s (left=.. right=.., front US 200.0 cm): obstacle -> detour` | IR obstacle the ultrasonic may not see |
| `STOP over after 1.2 s: IR left and right clear -> carry on` | the stop ended |
| `STOP: rear US 9.5 cm < 15 cm while reversing` | rear ultrasonic |
| `DETOUR check (side): front US 51.4 cm, need > 40 for 0.6 s -> clear / BLOCKED` | each detour check |
| `DETOUR stopped: front US 18.0 cm < 30 cm on a detour leg -> give up, back off, next lane` | detour abandoned |
| `DETOUR stopped: IR left=BLOCKED right=clear while driving forward -> ...` | detour abandoned by IR |
| `TAPE six(L->R)=.. level m1=a/b/c m2=d/e/f tape at >= m1=.. m2=..` | line levels vs threshold (as before) |

**Telemetry has one more column at the end: `note`**, the last stop / avoid reason in short form: `US27<30`, `OBST22`, `ECHO27`, `IR_L`, `IR_R`, `IR_LR`, `IR_DETOUR`, `REAR9<15`, `TAPE_END`, `TAPE_L`, `TAPE_R`.

Config.h: `PROBE_CM` (6), `PROBE_READ_MS` (300), `PHANTOM_BAND_CM` (3).

Tests (`sh tests/run.sh`): the mock mission now models a box whose range changes as the robot moves, and a fixed own echo at 27 cm; the arena sim has `OWNECHO=27`: 1.6 s in AVOID for the whole mission (coverage 89 % vs 90 % without it), and with a box as well, no contact.

---

# v14 (2026-12-03, after the 21:00 log)

What the log showed and what changed:

1. **Ran into the box during the detour.** The pass leg was always 45 cm. The robot stopped about 30 cm from the box, backed off 15 cm, stepped sideways, drove 45 cm and stepped back in, right in front of the box and closer than the ultrasonic's 2 cm minimum, so it drove into it. The pass length is now worked out each time: range at the stop + back-off + 30 cm (box depth) + 26 cm (robot length). Side step 35 cm.
2. **IR stops after every stop and pivot.** The IR is now believed only while driving forward (and 0.6 s after starting to), which is the only time the robot can run into what it sees. While forward:
   * sweeping: pause (moving obstacle); still blocked after 3 s -> detour (no ultrasonic needed: it may be too low for it);
   * on a detour leg or getting back onto the lane: stop and give up the detour (back off, U-turn);
   * on a lane shift: cut the shift short.
3. **"Side tape" after a second of driving.** Lane 1 of the log met the start-end tape at an angle, saw it on the left module only, called it a side tape and side-stepped six times. A one-sided tape is now only a side tape if a side edge can actually be there (toward the start side only within 30 cm of the start lane; toward the open arena only near the far side). The start end is assumed 20 cm behind the start until it has been seen. Everything else is the end of the lane.
4. **Turns after the tape.** The first lane printed "off by 15 deg" and the next U-turn turned 105 deg. The left/right timing at the tape no longer re-aims the robot (`SQUARE_CORRECT = false`); it only fine-tunes the pivot rate (when under 10 deg).
5. **False tape when the whole floor reading rose to ~2150** (lane 5). LINE_MODE 3: tape = above 2100 AND at least 300 above that channel's floor, which is re-learned at the start of every forward run. On a normal floor that is exactly "above 2100".
6. **Always crawling at 10 cm/s.** The front ultrasonic reported a steady 34-52 cm with nothing there (an echo off the plow or floor). The sweep now only slows down when a reading under 60 cm is actually getting closer. Worth checking the sensor is not seeing the plow: tilt it up slightly.
7. **Pivots were ~2 deg long** with the pause before each turn: the ramp allowance is now derived from the drive ramp (67 ms instead of 100).

# v13 (2026-12-03 night)

Built on v12 (line level 2100 kept). Changes:

1. **Stops and pauses before every turn.** Motion holds the robot still for `STEP_PAUSE_MS` (400 ms) before every turn, every start from rest and every change from forward to reverse. At the tape: push, stop, pause, reverse 15 cm, pause, then turn.
2. **The boundary decision is made from the line sensors and printed.** After the push it prints `BOUNDARY six(L->R)=<which channels> : END of lane (why)` or `: SIDE tape LEFT/RIGHT (why)`:
   * both modules saw it -> end of lane -> U-turn;
   * one side only, within 30 cm of a known end edge -> end (arrived at an angle);
   * one module working only (the other left out at START), no end known yet, at least 60 cm into the lane -> end;
   * otherwise -> side tape on the side that saw it -> step 6 cm away from it.
3. **No unexplained turns.** The IR "blocked for 3 s -> back off and U-turn" rule now needs the ultrasonic to agree (< 30 cm); if it does not, the IR is ignored for 20 s and the robot carries on. Tape-squaring corrections are capped at 15 deg (was 25). Every turn the robot makes is preceded by a log line saying why (`UTURN`, `BOUNDARY ... SIDE`, `OBSTACLE confirmed`, `REJOIN`).
4. **Front ultrasonic reads more, and the robot stops for obstacles.**
   * The front sensor gets 4 pings out of 5 (a fresh range about every 40 ms); the rear only gets the rest, and every slot while reversing.
   * Within 60 cm (`SLOW_CM`), or if the range is unknown, the sweep slows to 10 cm/s.
   * Within 30 cm it **stops** and reads for 600 ms (`CONFIRM_MS`). Detour only if most fresh readings agree (`OBSTACLE confirmed (n/m readings near)`); otherwise `not confirmed: carry on`.
   * Each detour check stands still and must read clear for 600 ms (`CHECK_MS`); a detour leg is only abandoned after 5 near ticks in a row, not one odd echo.
5. **Detour (v7 box-step) slower and steadier:** legs at `V_AVOID` 8 cm/s, back-off 15 cm, a pause before each of its four turns.

# v12 (2026-12-03): fixed line level 2100

v12 = v11 with one change in Config.h: `LINE_MODE = 0`, `LINE_TH_ON = 2100`, `LINE_TH_OFF = 2000`. Every line channel calls anything above 2100 black tape (after 3 samples in a row, 30 ms), and lets go below 2000. At START, a channel already reading above 2100 on the floor is left out for that run (`CAL line floor ... ignored`); if all six are, the robot stops with LINE_BASELINE. To go back to the per-channel thresholds, set `LINE_MODE = 2`.

# v11 (2026-12-03 evening), after the corner-start test log

What the 2026-12-03 log showed, and what v11 does about it:

* **False tape right after the start (and all run long).** Module 1 read ~2550 on bare floor, module 2 ~1800, and the single fixed level 2600 sat inside module 1's noise. When the motors started every channel jumped (one run: all six to ~3850), so it "saw" the far edge 15 cm after the start, learned the arena as 15 cm long and every later lane was cut short ("NO TAPE but pose says past the edge").
  * **Per-channel thresholds (LINE_MODE 2, default):** each channel learns its own floor level while driving for the first second, and its own noise; tape = floor + margin (3 x noise, 120-600 counts, or the margin measured by the calibration run).
  * Tape in the first 20 cm after START is ignored (corner start: the side tape is right beside the robot).
  * An end edge is only learned if it is at least 60 cm into the lane; a side edge only if it is at least 60 cm from the start lane; a later tape that would move the pose by more than 40 cm is obeyed (stop, back off) but not used to reset the pose.
* **"Goes straight, then right, avoids to the right always."** v10 answered every one-sided tape by turning away by a growing angle and re-setting its position from an assumed edge, so false tapes kept turning it right. Now a side tape means: back up, **side-step 6 cm away** (45 deg out, drive, 45 deg back) and carry on parallel. Its heading belief is only corrected when the same side is hit twice in a lane (the distance between the two hits measures the angle).
* **Does not get back on its line after an obstacle.** The IR modules read "blocked" whenever the motors stop, so every detour check failed and the robot gave up and U-turned. The detour checks now use the ultrasonic only (`IR_IN_AVOID = false`; the IR still pauses the robot), the box-step returns to the lane, and if the dead-reckoned position says it ended off its line it angles back onto it (`REJOIN lane: ...`).
* **Backs away further:** `REVERSE_CM` 15 cm (real travel, after a full stop).

## Calibration is automatic: nothing to calculate by hand

Set `TEST_MODE 1` in Config.h, flash, open the Serial Monitor (115200, "Newline"), send `A` and follow the prompts:

1. **Line run** (3 short blocks): put the robot square to a straight tape, sensors 20 cm before it, clear floor beyond; send `n`. It drives across the tape forward and back at 4 speeds, then asks you to square it up again for +20 deg and -20 deg (`n` each time). It works out a margin for every line channel and tells you if a channel cannot tell tape from floor.
2. **Odometry + pivot** : put the robot facing a box or wall 60-100 cm away, nothing else within ~1 m; send `n`. It drives toward the box and back (ultrasonic range change vs its own estimate = `ODO_SCALE`), then spins 3 turns each way and times one full turn between two sightings of the box (= `PIVOT_DEG_PER_S`).

The results are **applied immediately**: send `M`, press START, and the mission runs with them (telemetry switches on). To keep them, replace the printed lines in Config.h (`LINE_MARGIN_CAL`, `ODO_SCALE`, `PIVOT_DEG_PER_S`), set `TEST_MODE 0` and reflash. `C` or `O` run just one part. `0` aborts at any time.

Without any calibration the robot still runs: line margins are learned from noise at every start and the pivot rate is nudged at every lane end, but the odometry/pivot run makes the lanes much straighter (arena simulation with 8-15 % speed/pivot errors: 36-71 % coverage at 240 s uncalibrated, 89-91 % after `O`).

## Hardware worth fixing (from the same log)

* **Module 1 (left line module) has little contrast**: ~2550 on floor vs ~2800 on tape (module 2: ~1800 vs ~2650). Lower it to ~3 mm like module 2 (and check it is not tilted). The `A` run prints the margin per channel so you can see the difference.
* **Battery** dropped to 6.6-7 V in several runs; the motor driver needs 7 V+. Charge before testing.
* **IR sensors** read "blocked" (`11`) almost every time the motors stopped, and line readings fell to 500-1200 at the same moments: still the motor/sensor grounding (separate thick motor ground to the battery, sensor grounds to the Due GND, 0.1 uF across each motor).
* The rear ultrasonic sometimes reads 6-10 cm behind the robot with nothing there, which pauses the reverse ("REAR stop").

---

# Previous notes (v10)

# Team Cerulean firmware — v10 (2026-12-03), built on v7

v10 starts again from v7 (the v8/v9 experiments are dropped).

1. **Backs away a real 8 cm.** After any tape the robot stops dead, then reverses `REVERSE_CM` (8 cm) of actual travel before it turns. v7 asked for 8 cm but its timer also covered the motor ramp through zero, so it only backed up ~3 cm and the turn swung the plow over the tape.
2. **Lawnmower coverage from the start corner, with dead reckoning.** The robot keeps a position estimate (x along the first lane, y toward the arena side chosen by the switch on D53, origin = robot centre at START) from the commanded wheel speeds and its heading estimate, and re-references it at the boundary:
   * end tape: the first time each end is met its position is learned, every later time x is reset to it (`EDGE far/near ... reset, pose was off by N cm`);
   * side tape in a lane shift: learns / resets y, then the return pass runs back across the arena offset half a pitch, down the middle of the first pass's overlaps;
   * tape squaring also corrects the sideways drift of the lane (`SQUARE_Y_GAIN`).
3. **Rotation angles are calculated, not assumed.** Each U-turn prints `UTURN at x y hdg -> rotate A, shift D cm to laneY=Y, rotate B`: A is worked out from the corrected heading estimate, D from the estimated y to the next lane's y (so spacing errors do not add up). A side tape in a lane turns away by the heading error worked out from how far the robot drifted (`SIDE tape ... heading off N deg`), not v7's fixed 50 deg. The pivot rate itself is learned on the run (`PIVOT learn ... pivot rate x1.04`) from how far each U-turn over/under-rotated.
4. **Missed-tape backstop.** If the pose says the sensors are already `EDGE_OVERRUN_CM` past a learned edge (or the first lane ran `LANE_MAX_CM`) with no tape, the lane ends anyway: `NO TAPE but pose says past the edge`.
5. **Line calibration run (TEST_MODE 1, command `C`).** Drives across a tape forward and back at 8/10/12/15 cm/s and at 0/+20/-20 deg, records all six line channels at 100 Hz, and prints the best fixed level, the best floor-relative fraction, the margin at each speed and angle, the speed with the clearest signal, and Config.h lines to paste. Each leg is also printed as a `LEG,...` CSV row.

Telemetry now has two more columns right after heading: **x, y** (cm).

## Measure before the next arena run

| Config.h | How |
|---|---|
| `PIVOT_DEG_PER_S` | bring-up `j`, as before (the run also learns it, but start close) |
| `ODO_SCALE` | bring-up `d`: tape-measure the real distance, it prints the dead-reckoned one |
| `SENSOR_AHEAD_CM` | ruler: centre between the wheels -> line sensor bar |
| `START_EDGE_CM` | at the start position: robot centre -> inner edge of the side tape next to it |
| `LANE_MAX_CM` | arena length along the first lane + 10 cm |
| `LINE_TH_ON/OFF` or `LINE_ON_FRAC` | bring-up `C` (below) |

## Line calibration run (`C`)

1. `TEST_MODE 1`, flash, Serial Monitor 115200.
2. Robot on the arena floor, square to a straight piece of tape, line sensors 20 cm before its inner edge, 30 cm clear beyond it.
3. Send `C`, then `n` (or press START). It does 8 legs, then asks you to square it up again for the +20 deg block, then the -20 deg block.
4. Paste the printed `----- paste into Config.h -----` lines. `0` aborts at any time.

## Tests on a PC

`sh tests/run.sh` (needs g++): unit tests, the mock mission scenarios, the full-mission **arena simulation** (`tests/mock/arena.cpp`: a robot model with wheel-speed, pivot and drift errors in a 240 x 200 cm taped rectangle; prints coverage and the worst wheel excursion past the tape) and a simulated calibration run. In the arena simulation v10 covers 70-90 % at 240 s where v7 covered 30-70 % on the same models, with no wheel more than 1.5 cm past the tape. It is a model, not the robot.

---

# Previous notes (v7)

# Team Cerulean firmware — timed-motion build v2 (2026-11-26, after first arena log)

v7: side-boundary turn 50 deg, pivot ramp compensation, reverse 8 cm, side tape in a lane shift now just reverses the stepping direction.

v6: V_CRUISE back to 12 (power rail collapsed at 20).

v5: IR ignored for 600 ms after the wheels start, 100 ms debounce, muted 20 s if it stops the robot 3 times in 12 s; gentler ramp.

v4: ToF/I2C code removed (telemetry has one column fewer: the ToF column is gone); V_CRUISE 20; push distance from LINE_BEHIND_PLOW_CM = 3.

v3: fixed line level 2600 on the smoothed reading (floor-relative rule off), squaring window 4 cm.

v2: line floor level is learned while driving and tape is only reported while driving forward; IR needs 6 samples; ToF is left alone after 3 bus failures; E_STOP resumes at the same sub-step; LINE_STUCK is no longer a fault; a cleared IR stop resumes the sweep.

Open CeruleanPlow/CeruleanPlow.ino. Arduino Due (SAM core); no extra libraries (the ToF sensor and I2C were removed in v4). TEST_MODE=0 runs the mission on the start button.

## What changed in this build

1. **Motion is timed, not encoder-driven** (`ODOMETRY_ENCODERS 0` in Config.h). A pivot runs for angle / `PIVOT_DEG_PER_S` at the fixed duty `PIVOT_PWM_AT_MIN`; a distance runs for distance / speed. The encoders are still read and printed but cannot end a move, cut motor power or raise a fault. Set `ODOMETRY_ENCODERS 1` to get the previous encoder behaviour back.
2. **Line detection is per channel.** At CALIBRATE (robot on bare floor) each of the six channels records its own floor reading and counts as "on tape" once it has risen `LINE_ON_FRAC` (20 %) of the way toward `LINE_DARK_COUNTS` (3800). A channel that already reads above 2400 on bare floor is left out for that run.
3. **Left and right are used.** `LINE_MOD1_IS_LEFT` says which module is on which side. At a lane end the distance driven between the first side and the second side meeting the tape gives the arrival angle, and the next turn is corrected by it. If only one side ever sees tape (within `SQUARE_MAX_CM`), it is a side boundary: the robot reverses and pivots `SIDE_NUDGE_DEG` away from that side.
4. **Obstacles.** AVOID reverses `AVOID_REVERSE_CM` (10 cm) before pivoting. An IR sensor that stays blocked for 3 s no longer freezes the robot: it backs away and takes the next lane. The sideways lane shift stops early if something is within 30 cm.
5. **Start.** The robot waits `START_DELAY_MS` (1.5 s) after the button, and for the IR sensors to be clear, before moving.
6. The overspeed derate no longer latches, and is off in timed mode.

## Tune on the arena floor, in this order

1. **Which module is left.** Slide black tape under the LEFT side only. The first mask column of the telemetry must change. If the second changes, set `LINE_MOD1_IS_LEFT = false`.
2. **Line sensitivity.** The serial log prints one `CAL line floor raw ...` line at start with the six floor readings and the six "on-above" thresholds. The six raw columns of the telemetry show each channel's peak over the last 500 ms: drive across the tape and compare. Misses -> lower `LINE_ON_FRAC`; false tape on bare floor -> raise it.
3. **Pivot.** Watch one U-turn (or TEST_MODE 1, command `j`). New `PIVOT_DEG_PER_S` = old x (angle actually turned / 90). If the chassis does not rotate at all, raise `PIVOT_PWM_AT_MIN`.
4. **Straight drift.** Set `STEER_TRIM` (positive if it drifts right).
5. **Module gap.** Measure centre-to-centre distance of the two line modules into `LINE_SIDE_GAP_CM`.

Host check: `sh tests/run.sh` (needs g++) builds both motion modes against mock peripherals and prints a state/wheel trace for tape, obstacle and IR scenarios. It does not prove anything about the physical robot.

---

# Previous notes (apply to ODOMETRY_ENCODERS = 1)

Extract the ZIP and open CeruleanPlow/CeruleanPlow.ino. Use Arduino Due (SAM core) and the Pololu VL53L1X library. The default TEST_MODE=0 runs the mission on the start button. Wire1 serves the ToF. The start button on D52 zeros wheel heading and the switch on D53 selects the first shift direction. Start aligned with an arena edge on bare floor. CALIBRATE now checks the front line baseline and awaits a valid front range (up to 2 seconds). Generation of the first encoder pulses requires motion.

The drive uses PWM 5/7/6/9 and direction 22/23/24/25 in FR/RR/RL/FL order. Encoder inputs are rear-left A7 and front-right D3. Pulses measure unsigned distance. Applied motor polarity supplies the sign, including when reversing or pivoting. An unpowered wheel coasting retains its last direction. Heading in radians is (signed right distance minus signed left distance) divided by effective track width. A commanded side with no pulses for 900 ms at or above 3 cm/s latches ENCODER_STALL during mission operation. A reset clears the latch. The telemetry heading column contains encoder-estimated degrees relative to Start.

## Measure before judging navigation accuracy

1. Set TEST_MODE to 1 in Config.h, upload, and use Serial Monitor at 115200. Command e displays both raw encoder counts. Rotate each corresponding wheel separately and confirm the expected channel advances. Use d on a clear floor to check a measured 100 cm straight run.
2. EFFECTIVE_TRACK_CM starts at 18 cm as an estimate. Use j on the actual floor with the blade fitted. Mark the chassis heading. The robot pivots toward 90 degrees, prints its encoder angle, pauses four seconds for an independent angle measurement, then pivots back. Record the magnitude of the actual rotation using a floor reference or overhead video. Repeat both directions. Refine the value with new track = old track × encoder angle / actual angle. For example, 18 cm × 90° / 75° = 21.6 cm.
3. Reflash with the fitted width and check several consecutive lane changes (command 2 exercises one). Check the reverse distance and lateral offset with tape. Variation with wheel slip, uneven traction and plow load limits absolute accuracy. One wheel pulse represents about 2.04 cm. At the initial width this is about 6.5 degrees of differential heading. Verify the team's turn and drift targets on the physical floor.
4. Restore TEST_MODE to 0 for the autonomous run. In diagnostic mode, M releases the supervisor to wait for the start button. The front/rear ultrasonic sensors, ToF, IR guards, line sensors, battery monitor, watchdog and mission deadline are retained.

Run sh tests/run.sh with g++ to compile and exercise both code paths against simulated Arduino peripherals and run the project planner/avoidance tests. These host checks do not build a Due binary or measure physical stopping distance.

## Pivot power revision

PIVOT_PWM_AT_MIN in Config.h is currently 180/255 at the minimum commanded pivot speed. In TEST_MODE=1, send o on a clear floor at 115200 baud. Watch the chassis and send 0 when the body starts to pivot; record the duty printed for that step. Use that loaded duty to tune PIVOT_PWM_AT_MIN. Command j exercises both directions through the actual motion controller. For autonomous operation upload with TEST_MODE=0.
