// Host check: builds the real firmware sources against mock peripherals and
// walks the mission through tape, obstacle and IR scenarios.
#include <initializer_list>
#include "Motion.h"
#include <cassert>
#include <cstdio>
uint32_t ms=100;
uint32_t usExtra=0;
void (*irq[128])();
int digital[128],adc[128],pwm[128];
#include <cmath>
int mockUsMs=3;   // front ultrasonic echo width: 3 ms = 51 cm (clear), 1 ms = 17 cm
// A box in the arena (pose based: its range changes as the robot moves) and a
// constant "own echo" (plow / floor reflection that moves with the robot).
float boxX=0, boxY=0; bool boxOn=false;
float ownEchoCm=0;
Reset reset;
Reset* RSTC=&reset;
Port Serial;
void setup(); void loop();
extern Drive drive;
extern Motion motion;
#include "Supervisor.h"
extern Supervisor sup;

static int wheelL(){ return (digital[PIN_DIR_RL]==cfg::DIR_FWD_LEFT ? 1 : -1) * pwm[PIN_PWM_RL]; }
static int wheelR(){ return (digital[PIN_DIR_RR]==cfg::DIR_FWD_RIGHT ? 1 : -1) * pwm[PIN_PWM_RR]; }
static float echoCm(){
  float r = mockUsMs * 17.15f;
  if (boxOn) {
    const float dx = boxX - motion.x(), dy = boxY - motion.y();
    const float h = motion.heading() * 3.14159265f / 180.0f;
    const float along = dx * cosf(h) + dy * sinf(h), across = -dx * sinf(h) + dy * cosf(h);
    if (along > 0 && fabsf(across) < 12.0f && along < r) r = along;
  }
  if (ownEchoCm > 0 && ownEchoCm < r) r = ownEchoCm;
  return r;
}
static void tick(){
  // every tick, play an echo on the front ultrasonic (the handler keeps the first one after its ping)
  const uint32_t t0 = ms;
  const uint32_t w = (uint32_t)(echoCm() / 0.01715f);   // echo width in us
  usExtra = 0;
  digital[PIN_US_ECHO]=HIGH; irq[PIN_US_ECHO]();
  ms += w / 1000; usExtra = w % 1000;
  digital[PIN_US_ECHO]=LOW; irq[PIN_US_ECHO]();
  usExtra = 0; ms = t0 + 10; loop(); }
static void step(uint32_t dur){ const uint32_t end=ms+dur; while(ms<end) tick(); }
static const char* what(){ int l=wheelL(), r=wheelR();
  return l==0&&r==0 ? "stopped" : l>0&&r>0 ? "forward" : l<0&&r<0 ? "REVERSE" : l<0 ? "PIVOT-LEFT" : "PIVOT-RIGHT"; }
// Run until `dur` ms pass, printing every change of state / wheel action.
static void trace(const char* label, uint32_t dur){
  printf("--- %s\n", label);
  State ps=sup.state(); const char* pw=what(); uint32_t t0=ms, tc=ms;
  const uint32_t end=ms+dur; while(ms<end){ tick();
    if(sup.state()!=ps || what()!=pw){
      printf("  %5u ms  %-13s %-11s (lasted %u ms)\n", (unsigned)(tc-t0), stateStr(ps), pw, (unsigned)(ms-tc));
      ps=sup.state(); pw=what(); tc=ms; } }
  printf("  %5u ms  %-13s %-11s  hdg=%.1f\n", (unsigned)(tc-t0), stateStr(ps), pw, motion.heading());
}
static void tapeLeft(int v){ for(int p : {PIN_LINE_L,PIN_LINE_C,PIN_LINE_R}) adc[p]=v; }
static void tapeRight(int v){ for(int p : {PIN_LINE2_L,PIN_LINE2_C,PIN_LINE2_R}) adc[p]=v; }

int main(){
  for(auto& v:digital)v=HIGH;
  for(auto& v:adc)v=1800;            // bare floor on every line channel
  adc[PIN_VBAT]=3000;
  setup();
#if TEST_MODE
  for(int i=0;i<10;i++){ms+=20;loop();}
  assert(sup.state()==State::IDLE);
#else
  step(40);
  digital[PIN_START]=LOW; step(20); assert(sup.state()==State::CALIBRATE);
  digital[PIN_START]=HIGH;
  step(cfg::START_DELAY_MS-100); assert(sup.state()==State::CALIBRATE);   // hands-clear delay
  step(300); assert(sup.state()==State::SWEEP);
#endif
  drive.stop();
  // Pivot duty: V_TURN in both directions.
  const int pivotDuty=(int)(cfg::PIVOT_PWM_AT_MIN + cfg::PWM_PER_CMS*(cfg::V_TURN-cfg::V_TURN_MIN));
  for(int direction : {1,-1}){
    drive.setVelocity(-direction*cfg::V_TURN, direction*cfg::V_TURN);
    for(int i=0;i<25;i++) drive.update(0,0,0.02f);
    for(int pin : {5,7,6,9}) assert(pwm[pin]==pivotDuty);
    drive.stop();
    for(int pin : {5,7,6,9}) assert(pwm[pin]==0);
  }
  drive.setVelocity(10,10);
  drive.update(0,0,0.3f);
  assert(pwm[5]==77);
  // A speed spike must not leave the drive weak for the rest of the run.
  for(int i=0;i<20;i++) drive.update(60,60,0.02f);
  for(int i=0;i<200;i++) drive.update(10,10,0.02f);
  assert(pwm[5]==77 && !drive.derated());
  drive.stop();

  if(cfg::ENCODER_ODOMETRY){
    Encoders::zeroHeading();
    auto pulse=[](int pin){ms+=40;irq[pin]();};
    Encoders::setDirections(1,1); pulse(PIN_ENC_L);pulse(PIN_ENC_R);
    assert(Encoders::headingDeg()==0);
    Encoders::setDirections(-1,-1);pulse(PIN_ENC_L);pulse(PIN_ENC_R);
    assert(Encoders::headingDeg()==0);
    for(int dir : {1,-1}){
      Encoders::zeroHeading();motion.turnTo(dir*90);
      for(int i=0;i<6;i++){
        assert(motion.update()==MotionResult::BUSY);
        drive.update(0,0,0.1f);
        pulse(PIN_ENC_L);pulse(PIN_ENC_R);
      }
      motion.pause();ms+=7000;motion.resume();
      while(fabsf(Encoders::headingDeg()-dir*90)>cfg::TURN_TOL_DEG){
        assert(motion.update()==MotionResult::BUSY);
        drive.update(0,0,0.1f);pulse(PIN_ENC_L);pulse(PIN_ENC_R);
      }
      assert(motion.update()==MotionResult::DONE);
    }
    Encoders::monitor(10,10);
    for(int i=0;i<25;i++){pulse(PIN_ENC_L);Encoders::monitor(10,10);}
    assert(Encoders::stalled());
#if !TEST_MODE
    loop(); assert(sup.state()==State::FAULT);
#endif
    printf("encoder-mode checks passed (TEST_MODE=%d)\n", TEST_MODE);
    return 0;
  }

  // ---- timed mode: a pivot takes angle / PIVOT_DEG_PER_S, with or without a pause
  for(int dir : {1,-1}){
    motion.setHeading(0); motion.turnTo(dir*90.0f);
    uint32_t t0=ms; int n=0;
    while(motion.update()==MotionResult::BUSY){ drive.update(0,0,0.02f); ms+=20;
      if(++n==20){ motion.pause(); assert(wheelL()==0); ms+=5000; t0+=5000; motion.resume(); }
      assert(n<1000); }
    const float took=(ms-t0)*1e-3f, want=90.0f/cfg::PIVOT_DEG_PER_S + 2*cfg::PIVOT_START_MS*1e-3f + cfg::STEP_PAUSE_MS*1e-3f;  // started twice (pause) + standstill before the turn
    assert(fabsf(took-want)<0.1f && motion.heading()==dir*90.0f);
  }
  // no encoder pulses at all must NOT be a fault in timed mode
  for(int i=0;i<100;i++){ ms+=20; Encoders::monitor(10,10); }
  assert(!Encoders::stalled());
  printf("timed-mode unit checks passed (TEST_MODE=%d)\n", TEST_MODE);

#if !TEST_MODE
  assert(sup.state()==State::SWEEP);
  trace("cruise on bare floor", 3000);
  assert(wheelL()>0 && wheelR()>0);

  // 1) End of lane, LEFT module reaches the tape 150 ms (1.5 cm) before the right.
  tapeLeft(3000); step(150); tapeRight(3000);
  trace("lane end: left side meets tape first, then right", 600);
  tapeLeft(1800); tapeRight(1800);
  trace("...reverse, U-turn, next lane", 6000);
  assert(sup.state()==State::SWEEP);

  // 2) Side boundary: only the RIGHT module ever sees tape.
  tapeRight(3000);
  trace("side tape on the RIGHT only", 900);
  tapeRight(1800);
  trace("...reverse, step LEFT away from it, carry on", 6000);
  assert(sup.state()==State::SWEEP);

  // 3) A box 17 cm ahead: the back-up check must call it real and detour.
  { const float h = motion.heading() * 3.14159265f / 180.0f;
    boxX = motion.x() + 17 * cosf(h); boxY = motion.y() + 17 * sinf(h); boxOn = true; }
  trace("box at 17 cm", 1900);
  assert(sup.state()==State::AVOID);
  trace("...box-step round it", 45000);
  boxOn = false;
  assert(sup.state()==State::SWEEP);

  // 3b) The sensor sees its own plow at a steady 27 cm: must not stay in AVOID.
  ownEchoCm = 27;
  trace("own echo at 27 cm (moves with the robot)", 8000);
  assert(sup.state()==State::SWEEP || sup.state()==State::BOUNDARY_PUSH || sup.state()==State::U_TURN);
  ownEchoCm = 0;

  // 4) Something sits in front of an IR sensor and never leaves.
  digital[PIN_IR_L]=LOW;
  trace("IR blocked and staying blocked", 5000);
  digital[PIN_IR_L]=HIGH;
  trace("...IR clear", 6000);
  assert(sup.state()!=State::FAULT && sup.state()!=State::E_STOP);
  printf("mission scenarios passed, no FAULT (%s)\n", sup.faultReason());
#endif
}
