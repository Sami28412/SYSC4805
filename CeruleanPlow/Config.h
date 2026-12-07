// Config.h — single source of truth for pins and tunables (whole team).
// Every value marked MEASURE must be replaced with a bench/arena measurement
// during the owner's unit test (U1–U12) before integration.
#pragma once
#include <Arduino.h>

// Bring-up / integration harness (BringUp.h). 1 = serial test commands, the
// statechart stays parked until you send 'M'. MUST be 0 for the graded demo.
#ifndef TEST_MODE
#define TEST_MODE 0
#endif

// How Motion decides a turn / a distance is finished.
//   0 = TIMED (default since 2026-11-26): pivots and distances run for a
//       calibrated time. The wheel encoders are NOT used for control, so a
//       noisy or dead encoder can no longer end a turn early, fake a heading,
//       cut motor power or latch a stall fault.
//   1 = ENCODERS: the previous behaviour (encoder heading + pulse distances).
//       Only switch back once the encoder lines are clean (RC + 74HC14) and
//       bring-up command 'e' shows NO counts while the wheels are held still
//       with the motors powered.
#ifndef ODOMETRY_ENCODERS
#define ODOMETRY_ENCODERS 0
#endif

// ---------------- Pin map: Arduino Due (3.3 V logic) ----------------
// Drive — updated wiring (2026-11-12). PWM = enable (hardware PWM, 1 kHz), DIR = digital.
// HW: 10 kΩ pull-down on each PWM pin so motors stay OFF while the Due is in reset.
constexpr uint8_t PIN_PWM_FR = 5, PIN_DIR_FR = 22;  // M1 front-right
constexpr uint8_t PIN_PWM_RR = 7, PIN_DIR_RR = 23;  // M2 rear-right
constexpr uint8_t PIN_PWM_RL = 6, PIN_DIR_RL = 24;  // M3 rear-left
constexpr uint8_t PIN_PWM_FL = 9, PIN_DIR_FL = 25;  // M4 front-left

// FD04A Rev2.0 control labels: M1 PWM/DIR 2/1; M2 4/3; M3 6/5; M4 8/7.
// Due PWM order FR, RR, RL, FL: {5, 7, 6, 9}; DIR: {22, 23, 24, 25}.
// Driver labels are not Arduino pin numbers. D8 is no longer a motor PWM output.

// Wheel encoders — Lab 3 (rear-left A7 = TIOA1, front-right D3 = TIOA7).
// HW: 1 kΩ/100 nF RC + 2× 74HC14 @3.3 V on each line (Lab 3 Q8) before use.
constexpr uint8_t PIN_ENC_L = A7, PIN_ENC_R = 3;

// Ultrasonic — moved from Lab 2's D2/D3/A7 because D3 and A7 are now encoders.
// Powered at 3.3 V as in Lab 2 (ECHO stays 3.3 V). If run at 5 V, divide ECHO.
constexpr uint8_t PIN_US_TRIG = 2, PIN_US_ECHO = 4;
// Rear-facing ultrasonic (guards every reverse move). Same supply rules as above.
constexpr uint8_t PIN_US2_TRIG = 32, PIN_US2_ECHO = 33;

// Line follower: DFRobotShop Rover Line Follower (3 × QRE1113, ANALOG outputs).
// Powered from the 3.3 V rail so its outputs can never exceed 3.3 V.
// Bench test (paper under the robot's left side moved the A3 channel), so the
// sensor wired to A3 is physically LEFT and A1 is RIGHT.
constexpr uint8_t PIN_LINE_L = A3, PIN_LINE_C = A2, PIN_LINE_R = A1;
// Second line-follower module (same part). OUT1=A6, OUT2=A5, OUT3=A4.
// L/C/R below ASSUMES this module is wired and faces the same way as the first
// (OUT1 = the end that reads physically LEFT). VERIFY IT the way sensor 1 was
// verified: slide paper under one side only and watch which channel moves in
// telemetry. If OUT1 turns out to be on the right, swap PIN_LINE2_L and
// PIN_LINE2_R here -- do not "fix" it in LineSensor.cpp.
constexpr uint8_t PIN_LINE2_L = A6, PIN_LINE2_C = A5, PIN_LINE2_R = A4;
// Both modules sit under the front, behind the plow, one on each side, angled
// outward. true = module 1 (A3/A2/A1) is on the robot's LEFT and module 2
// (A6/A5/A4) on its RIGHT, as seen from behind the robot looking forward.
// VERIFY: slide black tape under the LEFT side only and watch telemetry. The
// FIRST mask column (module 1) must change. If the second one changes, set false.
constexpr bool LINE_MOD1_IS_LEFT = true;

// Digital IR obstacle (VMA330 ×2), module powered from 3.3 V, active LOW.
constexpr uint8_t PIN_IR_L = 26, PIN_IR_R = 27;

// Operator inputs (INPUT_PULLUP, switch to GND).
constexpr uint8_t PIN_START = 52;   // start push-button
constexpr uint8_t PIN_SIDE  = 53;   // toggle: LOW = first lane shift to the LEFT

// RGB status LED, driven directly by the Due (no Nano). ONE 220 Ω resistor on the
// LED's common (longest) leg; only one colour is ever lit, so one resistor is enough.
constexpr uint8_t PIN_LED_R = 10, PIN_LED_G = 11, PIN_LED_B = 12;

// Analogue
constexpr uint8_t PIN_VBAT = A0;    // divider: 2.7 kΩ + 2.2 kΩ in series (top) / 2.2 kΩ (bottom)


// ---------------- Tunables ----------------
namespace cfg {
// Timing
constexpr uint32_t FAST_MS      = 10;      // line / IR sampling (100 Hz)
constexpr uint32_t LOOP_MS      = 20;      // control loop (50 Hz, R14 needs <= 50 ms)
constexpr uint32_t RUN_LIMIT_MS = 290000;  // R9
constexpr uint32_t WDT_MS       = 500;     // R12

// Speeds (cm/s). Kit motor reaches ~53 cm/s unloaded at 100 % duty (Lab 3, AD2),
// so the cap MUST be enforced in firmware, not by "low duty".
constexpr float V_MAX    = 25.0f;  // command cap (R2)
constexpr float V_TRIP   = 28.0f;  // measured overspeed -> derate
// SWEEP. 12 was too slow to cover the arena in 290 s. 20 -> duty 109/255,
// which is at most ~23 cm/s even with the wheels unloaded (53 cm/s at 255).
// Back to 12 (duty 83) on 2026-11-26 21:20: at 20 the sensor power rail
// collapsed as soon as the motors were driven (arena log 5). Raise again only
// once the power wiring holds up.
constexpr float V_CRUISE = 12.0f;
constexpr float V_SLOW   = 10.0f;  // push / reverse / degraded
constexpr float V_SHIFT  = 15.0f;  // lane shift
constexpr float V_TURN   = 14.0f;  // max wheel speed during in-place turns
constexpr float V_TURN_MIN = 7.0f; // MEASURE: lowest speed that still rotates (skid steer)
// Standstill before every turn, every start from rest and every change from
// forward to reverse (Motion). 2026-12-03: "it doesn't pause to turn".
constexpr uint32_t STEP_PAUSE_MS = 400;
constexpr float V_AVOID  = 8.0f;   // obstacle detour legs: slower, so the turns stay accurate
constexpr float ACCEL    = 40.0f;  // cm/s^2 ramp limit (gentler start = smaller current surge)

// PWM feed-forward: duty = DEADBAND + GAIN*|v|  (MEASURE loaded on arena floor, U1)
constexpr float PWM_DEADBAND = 45.0f;  // 0–255
constexpr float PWM_PER_CMS  = 3.2f;
// Trial duty at V_TURN_MIN on the loaded floor (8-bit PWM, before derating).
constexpr uint8_t PIVOT_PWM_AT_MIN = 180;
static_assert(PIVOT_PWM_AT_MIN >= PWM_DEADBAND, "pivot calibration below deadband");
constexpr uint8_t DIR_FWD_LEFT  = LOW;
constexpr uint8_t DIR_FWD_RIGHT = HIGH;

// Encoders
constexpr float WHEEL_CIRC_CM = 20.4204f;          // 65 mm wheel (Lab 3)
constexpr int   ENC_PPR       = 10;
constexpr float CM_PER_PULSE  = WHEEL_CIRC_CM / ENC_PPR;  // 2.04 cm
// Bench test showed 140–250 cm/s spikes from edge bursts (no RC+Schmitt filter yet).
// 30 ms ignores the bursts; still measures up to 2.04 cm / 30 ms = 68 cm/s (cap is 25).
constexpr uint32_t ENC_LOCKOUT_US = 30000;
constexpr uint32_t ENC_STALE_MS   = 400;    // no pulse -> speed 0

// Heading control
constexpr float KP_HEADING   = 0.6f;   // (cm/s) per degree
constexpr float KP_TURN      = 0.35f;  // (cm/s) per degree
// Initial skid-steer estimate; calibrate under load on the arena floor.
constexpr float EFFECTIVE_TRACK_CM = 18.0f;
static_assert(EFFECTIVE_TRACK_CM > 0, "Turning track must be positive");
constexpr float DEG_PER_PULSE = CM_PER_PULSE * 57.2957795f / EFFECTIVE_TRACK_CM;
constexpr float TURN_TOL_DEG = DEG_PER_PULSE;  // half a two-wheel tick
constexpr uint32_t ENCODER_STALL_MS = 900;

// ---- Timed motion (ODOMETRY_ENCODERS == 0) ----
constexpr bool ENCODER_ODOMETRY = ODOMETRY_ENCODERS != 0;
// MEASURE: how fast the chassis really rotates in a pivot at PIVOT_PWM_AT_MIN
// on the arena floor with the plow on. Tune with bring-up 'j' (or just watch a
// U-turn): new value = old value x (angle actually turned / 90).
//   turned too far  -> raise it;  turned too little -> lower it.
constexpr float PIVOT_DEG_PER_S = 90.0f;   // measured by bring-up 'O' (or 'A')
// Every pivot starts from rest and spends its first moments ramping up, so a
// short pivot (the 220 ms side nudge) hardly turned at all. This is added to
// every timed pivot to pay for the ramp.
// = the time lost ramping from 0 to the pivot speed at ACCEL (half the ramp
// time), less one control period (see below). Was a guessed 100 ms; with the standstill pause before every turn
// that over-turned ~2 deg per pivot in the arena simulation.
// The drive ramps in 20 ms steps and the turn ends on the first control tick
// past its time, which together take about one control period back off.
constexpr uint32_t PIVOT_START_MS = (uint32_t)(500.0f * V_TURN_MIN / ACCEL) - LOOP_MS;
// Straight-line trim, fraction of speed added to the RIGHT side and removed
// from the LEFT. Robot drifts RIGHT on a straight -> make it positive (e.g.
// 0.05); drifts LEFT -> negative. 0 = both sides get the same duty.
constexpr float STEER_TRIM = 0.0f;

// Geometry — MEASURE all of these on the built robot
constexpr float LANE_PITCH_CM   = 16.0f;  // 22 cm plow -> 6 cm overlap; best in U11 sim
constexpr float TAPE_W_CM       = 4.8f;   // arena tape width
constexpr float CUBE_CM         = 2.0f;
// MEASURE. Photo of the fitted plow: the modules sit right behind it (~3 cm),
// not 6, so the old value stopped the push before the cubes cleared the tape.
constexpr float LINE_BEHIND_PLOW_CM = 3.0f;   // plow front edge -> line sensor
constexpr float LINE_AHEAD_WHEEL_CM = 4.0f;   // line sensor -> front wheel contact
// Push so the cube in front of the plow fully clears the tape's outer edge:
constexpr float PUSH_EXTRA_CM = TAPE_W_CM + CUBE_CM + 1.0f - LINE_BEHIND_PLOW_CM;
// Wheel overshoot past the tape's outer edge at end of push (must stay < 5 cm):
constexpr float WHEEL_OVERSHOOT_CM = PUSH_EXTRA_CM - LINE_AHEAD_WHEEL_CM - TAPE_W_CM;
static_assert(WHEEL_OVERSHOOT_CM < 3.0f, "Push would put wheels >3 cm past tape");
// Clearance before every in-place turn after tape: a REAL 8 cm. The robot now
// stops dead first, and the motor ramp from 0 is added to the timed move
// (v7 asked for 8 cm but the timer also covered the forward->reverse ramp, so
// it only backed up ~3 cm and the turn swung the plow over the tape).
constexpr float REVERSE_CM = 15.0f;   // 2026-12-03: 8 was not enough to turn clear of the tape
constexpr float REVERSE_RAMP_CM = V_SLOW * V_SLOW / (2.0f * ACCEL);  // 1.25 cm lost ramping up

// ---- Dead reckoning + systematic (lawnmower) coverage from the start corner ----
// Pose frame: origin = robot centre at START, x along the first lane, y to the
// LEFT (heading +90). Position is integrated from the commanded wheel speeds,
// so it is only as good as PWM_PER_CMS: it is re-referenced at every tape.
constexpr float ODO_SCALE = 1.0f;          // real cm / modelled cm: measured by bring-up 'O' (or 'A')
constexpr float SENSOR_AHEAD_CM = 10.0f;   // MEASURE: turning centre -> line sensor bar
// Missed-tape backstop. First lane each way (edge not learned yet): give up
// after LANE_MAX_CM. Once an edge is learned: give up EDGE_OVERRUN_CM past it.
constexpr float LANE_MAX_CM = 300.0f;      // MEASURE: arena length along the first lane + ~10
constexpr float EDGE_OVERRUN_CM = 12.0f;   // wheels are ~4 cm behind the sensors: stays < 5 cm out
// Squaring: the arrival angle measured at the tape also says how far the lane
// drifted sideways. 0.5 = assume the heading error built up evenly along the lane.
constexpr float SQUARE_Y_GAIN = 0.5f;
constexpr float SHIFT_MIN_CM = 4.0f;       // shortest lane shift the pose may ask for

// ---- Odometry / pivot-rate calibration (bring-up command 'O', TEST_MODE 1) ----
// Robot faces a box or wall 60-100 cm away. It drives toward it and back and
// compares the ultrasonic range change with its own distance estimate
// (-> ODO_SCALE), then spins on the spot and times how long one full turn takes
// between two sightings of the box (-> PIVOT_DEG_PER_S).
constexpr float CAL_ODO_CM   = 35.0f;      // drive this far toward the box (less if it is closer)
constexpr float CAL_BOX_TOL_CM = 12.0f;    // a range within this of the start range = "the box"
constexpr float CAL_SPIN_DEG = 1080.0f;    // spin this far each way (3 turns)

// ---- Line-threshold calibration run (bring-up command 'C', TEST_MODE 1) ----
constexpr float CAL_START_CM = 20.0f;      // robot placed with the sensors this far before the tape
constexpr float CAL_PAST_CM  = 12.0f;      // drive this far past the tape's far edge
constexpr uint16_t CAL_MIN_BUMP = 150;     // a channel must rise this much to count as "saw tape"

// Tape squaring. The left and right line modules rarely meet the end tape at
// the same instant; the distance driven between the two hits gives the angle
// the robot arrived at, and that corrects the heading estimate every lane.
constexpr float LINE_SIDE_GAP_CM = 10.0f;  // MEASURE: left module centre -> right module centre
constexpr float SQUARE_MAX_CM    = 5.0f;   // keep going this far for the second side, then give up
static_assert(SQUARE_MAX_CM - LINE_AHEAD_WHEEL_CM - TAPE_W_CM < 3.0f, "Squaring would put wheels past tape");
constexpr float SQUARE_MAX_DEG   = 15.0f;  // largest correction believed from one crossing (was 25)
// Smallest angle believed from one crossing. One 20 ms control tick at V_SLOW
// is 0.2 cm = 1.1 deg over the 10 cm module gap, so anything this small is
// timing noise; "correcting" it every lane walked the pose sideways in the
// arena simulation (tests/mock/arena.cpp).
constexpr float SQUARE_MIN_DEG   = 2.0f;
// false = the left/right timing at the tape is only printed, never used to
// re-aim the robot. 2026-12-03 log: "off by 15 deg" on the first lane (which
// started straight) made the next U-turn turn 105 deg. Turn back on only once
// both modules read the tape reliably.
constexpr bool SQUARE_CORRECT = false;
// Only ONE side ever saw tape in the middle of a lane: a SIDE boundary. The
// robot backs up REVERSE_CM, side-steps SIDESTEP_CM away from it (pivot
// SIDESTEP_DEG away, drive, pivot back to the lane heading) and carries on
// PARALLEL to the lane, which is moved over by that much. Its heading belief is
// never rewritten. (v10 turned away by a growing angle and re-set y from an
// assumed edge: on false tapes it kept turning right, arena log 2026-12-03.)
constexpr float SIDESTEP_CM  = 6.0f;
constexpr float SIDESTEP_DEG = 45.0f;
// After an obstacle detour, if the pose says the robot ended up more than
// REJOIN_TOL_CM off its lane line, it angles back onto the line (45 deg in,
// drive, square up) before carrying on.
constexpr float REJOIN_TOL_CM = 5.0f;
// Sanity limits on the tape (false tapes must not wreck the map):
//   * the first EDGE_MIN_CM of the first lane, and of the first lane shift,
//     cannot be an arena edge (the robot starts in a corner, arena >= ~1.5 m);
//   * a learned edge that the pose is suddenly > EDGE_MAX_JUMP_CM away from is
//     believed to be a false tape: it is still obeyed (stop, back off) but the
//     pose is not reset from it.
constexpr float LANE0_IGNORE_CM   = 20.0f; // tape this soon after START is ignored (corner start)
constexpr float EDGE_MIN_CM       = 60.0f;
constexpr float EDGE_MAX_JUMP_CM  = 40.0f;
// A tape seen by one side only, within this of a learned end edge, is that end
// (the robot arrived at an angle), not a side tape.
constexpr float END_ZONE_CM       = 30.0f;
// A one-sided tape is only a SIDE tape if a side edge can be there: toward the
// start side only within SIDE_ZONE_CM of the start lane, toward the open arena
// only near the far side. Otherwise it is the end of the lane, met at an angle.
constexpr float SIDE_ZONE_CM      = 30.0f;
constexpr float NEAR_EDGE_GUESS_CM = 20.0f;  // sensors -> start-end tape, robot started in the corner
// The IR sensors read "blocked" whenever the motors stop (arena logs
// 2026-12-03), which made every obstacle-detour check fail. false = the detour
// checks and side choice use the ultrasonic only; the IR still pauses the robot.
constexpr bool IR_IN_AVOID = false;
// Pivot rate learned on the run: after a clean lane, the tape squaring says how
// far the last U-turn over/under-rotated, and the pivot rate is nudged by
// PIVOT_LEARN_GAIN of that. 0 = off. Clamped to 0.5-1.6 x PIVOT_DEG_PER_S.
constexpr float PIVOT_LEARN_GAIN = 0.5f;

// Line follower thresholds, 12-bit ADC counts (0–4095 = 0–3.3 V). MEASURE (U3):
// read the raw L/C/R values in telemetry over bare floor and over tape, then set
// ON a bit below the tape reading and OFF a bit above the floor reading.
constexpr bool     LINE_BLACK_HIGH = true;   // QRE1113: dark tape -> HIGH voltage
// Arena measurement 2026-11-26 (robot on the real floor, plow fitted): floor
// reads below 2400, black tape reads above 2400 -- but a single 2400 threshold
// for all six channels still missed the tape some of the time.
//
// So the mission no longer uses one number. At CALIBRATE each channel records
// its OWN floor reading and is "on tape" once it has risen LINE_ON_FRAC of the
// way from that floor reading toward LINE_DARK_COUNTS (what a channel reads
// with nothing reflecting; bench: ~3800). Example: floor 1500 -> on above 1960;
// floor 2200 -> on above 2520.
//   Misses the tape         -> lower LINE_ON_FRAC (0.15).
//   Sees tape on bare floor -> raise it (0.30).
// Tune from telemetry: the six raw columns now show each channel's PEAK over
// the last 500 ms, so drive across the tape and read what each channel reached.
constexpr float LINE_DARK_COUNTS = 3800.0f;
constexpr float LINE_ON_FRAC  = 0.20f;
constexpr float LINE_OFF_FRAC = 0.10f;
// The floor level is learned while DRIVING (motor noise lifts every channel by
// 250-450 counts): the first LINE_LEARN_MS of forward motion after the start
// must be on bare floor. After any later start of forward motion the line
// sensors are ignored for LINE_ARM_MS while the readings settle.
constexpr uint32_t LINE_LEARN_MS = 1000;   // also measures each channel's noise (mode 2)
constexpr uint32_t LINE_ARM_MS   = 300;
// Fixed pair: used by the bring-up tests before any floor calibration, and at
// CALIBRATE as the sanity limit (a channel reading above LINE_TH_ON on bare
// floor is left out of the run).
constexpr uint16_t LINE_TH_ON  = 2100;       // 2026-12-03: anything above 2100 = black tape
constexpr uint16_t LINE_TH_OFF = 2000;       // below this = off tape again (hysteresis)
// Arena log 2 (2026-11-26, smoothed levels, motors running):
//   bare floor: left module up to ~2450, right module 1200-2400 (very noisy)
//   on tape:    2700-3000 on both modules
// The floor-relative rule put the right module's threshold near 1750-2100,
// inside its own noise, so it saw 'tape' in the middle of the arena. The two
// ranges above separate cleanly with ONE fixed level, so that is used again:
// false = fixed LINE_TH_ON/OFF on the smoothed level; true = floor-relative.
//   Still sees tape mid-arena -> raise LINE_TH_ON (2700). Misses tape -> lower (2550).
// 0 = one fixed LINE_TH_ON/OFF for every channel.
// 1 = floor + LINE_ON_FRAC x (dark - floor), per channel.
// 2 = AUTO (default): each channel's floor level is learned while driving at the
//     start, and "tape" = floor + that channel's margin. The margin comes from
//     the calibration run ('C'/'A', LINE_MARGIN_CAL below) or, if that is 0, from
//     the channel's own noise while learning: LINE_NOISE_K x the biggest rise
//     above its floor, kept between LINE_MARGIN_MIN and LINE_MARGIN_MAX.
//     Arena log 2026-12-03: module 1 sat at ~2550 on bare floor and module 2 at
//     ~1800, so no single level (2600) worked for both.
// 3 = 2100 rule with a floor guard (default): tape = above LINE_TH_ON (2100)
//     AND at least LINE_FLOOR_MARGIN above that channel's own floor level,
//     re-learned at the start of every forward run. On a normal floor
//     (~1300-1800) that is exactly "above 2100"; when the whole floor reading
//     drifts up to ~2150 (2026-12-03 log, lane 5) it stops false tapes.
constexpr uint8_t LINE_MODE = 3;
constexpr uint16_t LINE_FLOOR_MARGIN = 300;
constexpr uint32_t LINE_RELEARN_MS = 500;    // floor re-learn at each SWEEP start
constexpr float    LINE_NOISE_K    = 3.0f;
constexpr uint16_t LINE_MARGIN_MIN = 120;
constexpr uint16_t LINE_MARGIN_MAX = 600;
constexpr uint16_t LINE_DEAD_COUNTS = 3950;  // at rest above this = no reflection at all: channel left out
// Per-channel margins from the calibration run (module 1 L,C,R, module 2 L,C,R).
// 0 = learn from noise at the start of every run. Paste the line 'C'/'A' prints.
constexpr uint16_t LINE_MARGIN_CAL[6] = {0, 0, 0, 0, 0, 0};

// Obstacles
constexpr float AVOID_CM   = 30.0f;  // R5
constexpr float CLEAR_CM   = 40.0f;  // hysteresis
constexpr float FAR_CM     = 200.0f; // reported when sensor sees no target
constexpr uint32_t IR_CLEAR_MS    = 1000;  // R6
// Samples in a row (10 ms each) an IR output must be LOW before it counts.
// 2 let motor noise through (the module's HIGH is only ~2.7 V): the arena log
// showed E_STOPs with nothing in front of the robot.
constexpr uint8_t IR_ASSERT_SAMPLES = 10;
// Arena log 4: every time the motors STARTED, an IR output dipped long enough
// to count, so the robot went SWEEP -> E_STOP -> SWEEP -> E_STOP and never
// moved. The IR is therefore not believed for IR_BLANK_MS after the wheels
// start turning. And if it still stops the robot IR_STORM_COUNT times within
// IR_STORM_MS, it is ignored for IR_MUTE_MS (the ultrasonic still guards).
constexpr uint32_t IR_BLANK_MS = 600;
constexpr uint8_t  IR_STORM_COUNT = 3;
constexpr uint32_t IR_STORM_MS = 12000;
constexpr uint32_t IR_MUTE_MS  = 20000;
constexpr uint32_t ESTOP_AVOID_MS = 3000;  // static object -> AVOID (proposal had 5 s)
constexpr float REAR_STOP_CM = 15.0f;      // reversing: pause if rear sensor reads closer
constexpr uint32_t US_GAP_MS = 40;         // min time between any two ultrasonic pings
constexpr float AVOID_REVERSE_CM = 15.0f;  // back away before pivoting round an obstacle (same as the tape)
constexpr uint32_t START_DELAY_MS = 1500;  // hands clear of the sensors after the start button
// Obstacles: read more before acting (2026-12-03: "it doesn't stop").
//   * The front ultrasonic now gets 4 pings out of 5 (rear only while reversing).
//   * Something within SLOW_CM: the sweep slows to V_SLOW.
//   * Within AVOID_CM: the robot STOPS and reads for CONFIRM_MS. Only if most
//     fresh readings say < AVOID_CM does it start the detour; otherwise it
//     carries on (it was an odd echo, or something that moved away).
//   * Each detour check stands still and must read clear for CHECK_MS.
constexpr float SLOW_CM = 60.0f;
// Before a detour the robot checks the obstacle is real: reads PROBE_READ_MS
// at rest, backs up PROBE_CM, reads again. Real: the range grew by about
// PROBE_CM. The robot's own echo (plow / floor, a steady 26-34 cm in the
// 2026-12-03 logs, which kept it in AVOID): it did not. That echo distance is
// then ignored (+/- PHANTOM_BAND_CM); it is also learned while sweeping, from
// a reading that stays the same over 10 cm of driving.
constexpr float PROBE_CM = 6.0f;
constexpr uint32_t PROBE_READ_MS = 300;
constexpr float PHANTOM_BAND_CM = 3.0f;
constexpr uint32_t CONFIRM_MS = 600;
constexpr uint32_t CHECK_MS = 600;
// Detour (box-step). Side step: box half-width (~15) + robot half-width (11)
// + margin. Pass: worked out each time from how far away the obstacle was when
// the robot stopped, so the robot is fully past it before it steps back:
//   range + AVOID_REVERSE_CM + DETOUR_BOX_CM (box depth, guess) + ROBOT_LEN_CM.
// (v13 always passed 45 cm: it stepped back in right in front of the box and,
// with the box closer than the ultrasonic's 2 cm minimum, drove into it.)
constexpr float DETOUR_SIDE_CM = 35.0f;
constexpr float DETOUR_BOX_CM  = 30.0f;
constexpr float ROBOT_LEN_CM   = 26.0f;

// Status LED: false = common cathode (longest leg to ground),
//             true  = common anode   (longest leg to 3.3 V).
constexpr bool LED_COMMON_ANODE = false;

// Battery (Lab 4)
// Divider resistors as fitted. A0 must stay < 3.3 V: 8.4 V * K must be < 3.3.
constexpr float VBAT_R_TOP    = 2700.0f + 2200.0f;  // battery -> A0
constexpr float VBAT_R_BOTTOM = 2200.0f;            // A0 -> ground
constexpr float VBAT_K       = VBAT_R_BOTTOM / (VBAT_R_TOP + VBAT_R_BOTTOM);  // 0.31
static_assert(8.4f * VBAT_K < 3.3f, "Battery divider would put more than 3.3 V on A0");
constexpr float VBAT_WARN    = 7.2f;
constexpr float VBAT_CRIT    = 6.6f;
constexpr uint32_t VBAT_CRIT_MS = 2000;  // must persist (motor sag / noise)
}  // namespace cfg
