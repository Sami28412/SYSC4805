#pragma once

#include "States.h"
#include "Drive.h"
#include "Motion.h"
#include "Planner.h"
#include "Avoid.h"
#include "Encoders.h"
#include "Ultrasonic.h"
#include "LineSensor.h"
#include "IrSensors.h"

struct Sensors {
  Ultrasonic* us;
  LineSensor* line;
  IrSensors* ir;
  Ultrasonic* usRear;
  LineSensor* line2;
};

class Supervisor {
 public:
  // All six line channels, physical left to right: bits 0-2 left module
  // (L,C,R), bits 3-5 right module (L,C,R). For telemetry / debugging.
  uint8_t line6() const;
  void begin(Drive* d, Motion* m, Planner* p, Avoid* a,
             const Sensors& s, bool wdtBoot);

  void tick();
  State state() const { return st_; }
  const char* faultReason() const { return why_; }
  const char* lastNote() const { return note_; }   // last stop / avoid trigger, for telemetry
  uint32_t runMs() const;

 private:
  void enter(State s);
  void fault(const char* why);
  ObsInputs obs() const;
  Reading<float> front() const;     // front ultrasonic, own echo removed
  void setPhantom(float cm, const char* how);
  void note(const char* what, int value, int limit);
  bool rearBlocked() const;
  // Which side of the front sees tape: bit0 = LEFT module, bit1 = RIGHT module.
  uint8_t tape() const;
  void startReverse();
  void backUp(float hdg);     // stop dead, then reverse a real REVERSE_CM
  // Dead reckoning / coverage helpers
  void newLane();             // remember where this lane started
  void tapeEdgeX(float contactX);  // end tape confirmed: learn this edge, or reset x to it
  bool tapeEdgeY();           // side tape in a lane shift: learn / reset y (false = implausible, ignored)
  float overrun() const;      // > 0: the pose says the tape should have been seen by now
  float shiftCm() const;      // length of the next lane shift, from the pose
  void decideBoundary();      // at the tape: end of lane or side tape, from the sensors + pose
  float offLine() const;      // cm the robot is LEFT of its lane line
  bool startRejoin();         // after a detour: angle back onto the lane line
  void learnPivot(float errDeg);      // heading error (CCW +) found after a clean U-turn

  Drive* drive_;
  Motion* mo_;
  Planner* pl_;
  Avoid* av_;
  Sensors s_;

  State st_ = State::IDLE;
  State resume_ = State::SWEEP;
  uint8_t sub_ = 0;

  bool virtualBoundary_ = false;
  bool rearHold_ = false;
  uint32_t rearClearSince_ = 0;

  float pushHdg_ = 0;
  uint8_t firstTape_ = 0;     // side(s) that met the tape first (tape() bits)
  uint8_t seenTape_ = 0;      // side(s) that have met it so far in this push
  uint32_t tapeMs_ = 0;       // when the first side met it
  int8_t sideTape_ = 0;       // +1 tape only on the left, -1 only on the right
  bool squareOk_ = true;      // both modules usable -> left/right timing is valid
  bool irBackoff_ = false;    // backing away from an object the IR still sees
  bool wasMoving_ = false;
  bool sideHit_ = false;      // this U-turn's shift ran into the side tape
  uint32_t moveStartMs_ = 0;  // when the wheels last started turning
  uint32_t irWinMs_ = 0, irMuteUntil_ = 0;
  uint8_t irCount_ = 0;       // IR stops inside the current storm window
  uint32_t enteredMs_ = 0;
  uint32_t runStartMs_ = 0;
  const char* why_ = "";

  // Arena edges learned from the tape (sensor-bar position at first contact).
  bool edgeFarOk_ = false, edgeNearOk_ = false, edgeYOk_ = false;
  float edgeFar_ = 0, edgeNear_ = 0, edgeY_ = 0;
  float laneX0_ = 0, laneY0_ = 0;   // pose where the current lane started
  float contactX_ = 0, contactY_ = 0;  // pose when the tape was first touched
  uint8_t rejoin_ = 0;              // 1 angle in, 2 drive, 3 square up
  int8_t rejoinSide_ = 0;
  float rejoinCm_ = 0;
  bool shiftTapeIgnored_ = false;   // this lane shift saw an implausible side tape
  int8_t lastSide_ = 0;             // side of the last side tape in this lane
  float lastSideAlong_ = 0;         // how far along the lane it was
  float sideFix_ = 0;               // heading error worked out from two side hits
  bool pivotLane_ = false;          // clean lane whose only event so far is a side hit
  bool lineShown_ = false, earlyTapeShown_ = false;
  uint8_t firstSix_ = 0;            // which of the six line channels saw the tape first
  bool confirming_ = false;         // AVOID: stopped, reading before deciding
  bool avoidByIr_ = false;          // AVOID started by a forward IR stop: no ultrasonic confirm
  bool irFwd_ = false;              // IR sees something while driving forward (believed)
  uint32_t confirmMs_ = 0;
  float nearSum_ = 0;               // sum of the "near" ranges while confirming
  // Front ultrasonic own echo (see front()) and the back-up check.
  bool phantomOk_ = false;
  float phantomCm_ = 0;
  float echoR_[10] = {0}, echoS_[10] = {0};
  uint8_t echoIdx_ = 0, echoN_ = 0;
  uint32_t echoUsMs_ = 0;
  float travel_ = 0, lastTX_ = 0, lastTY_ = 0;   // distance driven (any direction)
  uint8_t probe_ = 0;               // AVOID check: 1 read, 2 back up, 3 read again
  uint32_t probeT_ = 0;
  float raw_[16] = {0};
  uint8_t rawN_ = 0;
  float probeR0_ = 0, probeX_ = 0, probeY_ = 0;
  char note_[24] = "";
  float rangeHist_[8] = {0};        // last front ranges (approach detection)
  uint8_t rangeIdx_ = 0, rangeN_ = 0;
  uint32_t slowUsMs_ = 0;
  uint8_t nearN_ = 0, validN_ = 0;
  uint32_t lastUsMs_ = 0;
  uint8_t sideHits_ = 0;            // side tapes met in this lane
  bool cleanLane_ = false;          // lane straight out of a U-turn, nothing else: pivot learning
  int8_t uturnDir_ = 0;             // +1 last U-turn was CCW, -1 CW
  bool edgeDone_ = true;            // this push has already used its tape for x
};