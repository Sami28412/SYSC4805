#include "Config.h"
#include "Drive.h"
#include "Encoders.h"
#include "Watchdog.h"
#include "Battery.h"
#include "StatusLed.h"
#include "Ultrasonic.h"
#include "LineSensor.h"
#include "IrSensors.h"
#include "Motion.h"
#include "Planner.h"
#include "Avoid.h"
#include "Supervisor.h"
#include "BringUp.h"

Drive drive;
Ultrasonic us;
Ultrasonic usRear;
LineSensor line;
LineSensor line2;
IrSensors ir;
Motion motion;
Planner planner;
Avoid avoid;
Supervisor sup;

static uint32_t maxGapMs = 0;

void setup() {
  drive.begin();
  Serial.begin(115200);

  const bool wdtBoot = WatchdogTimer::lastResetWasWatchdog();
  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_SIDE, INPUT_PULLUP);

  Encoders::begin();
  Battery::begin();
  StatusLed::begin();

  line.begin(PIN_LINE_L, PIN_LINE_C, PIN_LINE_R);
  line2.begin(PIN_LINE2_L, PIN_LINE2_C, PIN_LINE2_R);
  for (uint8_t i = 0; i < 3; i++) {            // margins from a calibration run, if pasted in
    line.setMargin(i, cfg::LINE_MARGIN_CAL[i]);
    line2.setMargin(i, cfg::LINE_MARGIN_CAL[3 + i]);
  }
  ir.begin();

  us.begin(PIN_US_TRIG, PIN_US_ECHO);
  usRear.begin(PIN_US2_TRIG, PIN_US2_ECHO);

  Serial.print(cfg::ENCODER_ODOMETRY ? "BOOT odometry=encoders" : "BOOT odometry=timed");
  Serial.print(" wdtReset=");
  Serial.println(wdtBoot);

  motion.begin(&drive);

  sup.begin(&drive, &motion, &planner, &avoid,
            Sensors{&us, &line, &ir, &usRear, &line2},
            wdtBoot);

#if TEST_MODE
  BringUp::begin(TestCtx{&drive, &motion, &us, &usRear,
                         &line, &line2, &ir, &planner});
#endif

  WatchdogTimer::start(cfg::WDT_MS);
}

static void telemetry() {
  const Reading<float> u = us.rangeCm();
  const Reading<float> ur = usRear.rangeCm();

  Serial.print(sup.runMs());                Serial.print(',');
  Serial.print(stateStr(sup.state()));      Serial.print(',');
  Serial.print(motion.heading(), 1);        Serial.print(',');
  Serial.print(motion.x(), 1);              Serial.print(',');   // dead-reckoned pose
  Serial.print(motion.y(), 1);              Serial.print(',');
  Serial.print(u.ok() ? u.value : -1, 1);   Serial.print(',');
  Serial.print(ur.ok() ? ur.value : -1, 1); Serial.print(',');

  Serial.print(line.mask());                Serial.print(',');
  Serial.print(line.takePeak(0));           Serial.print('/');   // peak since last line
  Serial.print(line.takePeak(1));           Serial.print('/');
  Serial.print(line.takePeak(2));           Serial.print(',');

  Serial.print(line2.mask());               Serial.print(',');
  Serial.print(line2.takePeak(0));          Serial.print('/');
  Serial.print(line2.takePeak(1));          Serial.print('/');
  Serial.print(line2.takePeak(2));          Serial.print(',');

  Serial.print(ir.left());
  Serial.print(ir.right());                 Serial.print(',');
  Serial.print(Encoders::speedCmS(true), 1);  Serial.print(',');
  Serial.print(Encoders::speedCmS(false), 1); Serial.print(',');
  Serial.print(Battery::volts(), 2);        Serial.print(',');
  Serial.print(maxGapMs);                   Serial.print(',');
  Serial.print(sup.faultReason());          Serial.print(',');
  Serial.println(sup.lastNote());           // last stop / avoid trigger, e.g. US27<30, IR_R, REAR9<15, ECHO26

  maxGapMs = 0;
}

void loop() {
  static uint32_t tFast = 0;
  static uint32_t tCtl = 0;
  static uint32_t tLog = 0;
  const uint32_t now = millis();

  if (now - tFast >= cfg::FAST_MS) {
    tFast = now;
    const bool fwd = drive.cmdLeft() > 3.0f && drive.cmdRight() > 3.0f;
    line.setDriving(fwd);
    line2.setDriving(fwd);
    line.update();
    line2.update();
    ir.update();
#if TEST_MODE
    BringUp::fast();   // 100 Hz hook: the line calibration run records here
#endif
  }

  if (now - tCtl >= cfg::LOOP_MS) {
    const uint32_t gap = now - tCtl;
    tCtl = now;
    if (gap > maxGapMs) maxGapMs = gap;

    us.update();
    usRear.update();
    Battery::update();

#if TEST_MODE
    if (!BringUp::ownsLed()) StatusLed::update(sup.state());

    const bool testing = BringUp::tick();
    if (BringUp::missionReleased() && !testing) sup.tick();

    if (!BringUp::rawPwm()) {
      drive.update(Encoders::speedCmS(true),
                   Encoders::speedCmS(false),
                   gap * 1e-3f);
    }
    motion.integrate(gap * 1e-3f);
#else
    sup.tick();
    drive.update(Encoders::speedCmS(true),
                 Encoders::speedCmS(false),
                 gap * 1e-3f);
    motion.integrate(gap * 1e-3f);
    StatusLed::update(sup.state());
#endif

    WatchdogTimer::feed();
  }

#if TEST_MODE
  if (now - tLog >= 500 && BringUp::telemetryOn()) {
    tLog = now;
    telemetry();
  }

  while (Serial.available()) {
    BringUp::handleChar((char)Serial.read());
  }
#else
  if (now - tLog >= 500) {
    tLog = now;
    telemetry();
  }

  if (Serial.available() && Serial.read() == 'X') {
    Serial.println("U5: hanging loop, expect WDT reset into FAULT");
    for (;;) {}
  }
#endif
}