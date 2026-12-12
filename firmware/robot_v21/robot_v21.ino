/*
  LLM Robot Car V2.1, ESP32 firmware. Stage 06: speed control, motion commands, scaled Tier 0, reporting.

  Modes (docs/protocol.md): boots to IDLE and sends HELLO proto=1 to the Pi.
    IDLE    motors off, waiting
    REMOTE  Pi commands; Tier 0 and the heartbeat watchdog active (500 ms without a valid UART2 line: stop, IDLE)
    AUTO    step 07b obstacle avoidance, unchanged. Only an explicit MODE AUTO enters it
  Commands are the same on USB, UART2 (the Pi) and the WiFi log (nc robotcar.local 23). End each with Enter.
  Replies go back on the port the command came from. Only UART2 lines feed the watchdog (see BENCH_HB_ANY_PORT).
  Stage 06a: VEL is speed controlled per side (feedforward + PI on the encoders), EVT STALL, ST reports measured
  wheel speeds. Stages 06c, 6d, 6e (fw 2.1.2-s06cde; 2.1.1: ARC radius from 300 mm; 2.1.2: slow-wheel STALL): DRIVE, TURN, ARC, UNTIL on the same speed control, with
  timeouts (EVT TIMEOUT); DOCK lowers Tier 0 for one creep command; POSE RESET / SET; encoder pose in ST; in
  REMOTE, Tier 0 scales with speed (150 mm plus stopping distance, two frames in a row above 150 mm).
  Stage 04 (fw 2.2.0-imu): LSM6DSOX gyro on the ToF's I2C bus, read by its own task on core 0 (imu.cpp); the pose
  heading comes from it while it is healthy (IMU ON / OFF / ZERO); boot I2C scan; loop and ToF timing in ST.
  fw 2.2.1: EVT TIER0 min=. fw 2.3.0-wheels: wheel sets A and B (WHEELS A|B, WHEELS CAL), saved in flash; speeds,
  speed control, pose and the scaled Tier 0 use the active set's ticks/mm; DRIVE, TURN, ARC and UNTIL refused
  (REJ uncalibrated) until the set has a measured ticks/mm (wheels.cpp).

  Cores: the control loop (this loop(), 50 Hz) runs on core 1. The ToF task, the IMU task (gyro every 5 ms), the
  comm task (all three ports in, UART2 out) and the log task (USB and WiFi out, flash files, WiFi, wireless
  upload) run on core 0. Only the ToF and IMU tasks use the I2C bus; the control loop never waits on it.

  fw 2.4.8: R_IN2 on GPIO 33 (was 14, pulled up in reset and boot), motor pins LOW first in setup(), a timer
  interrupt and the task watchdog stop the motors when loop() stalls (failsafe), the reset reason in NVS (boot).
  Files: config.h (all tunables and pins), failsafe (loop stall stop), boot (reset reasons), commands (protocol, modes, watchdog), motion (VEL, DRIVE, TURN, ARC,
  UNTIL, speed control, DOCK), pose (encoder or gyro heading), imu (gyro, I2C scan), timing, comm (line input, UART2),
  auto_mode (step 07b), motors (Tier 0), tof, encoders, wheels (wheel sets), netlog (log, WiFi, OTA, flash).
  Needs secrets.h in this folder (WIFI_SSID, WIFI_PASS, OTA_PASSWORD), gitignored. Copy secrets.h.example.
*/
#include "config.h"
#include "netlog.h"
#include "comm.h"
#include "tof.h"
#include "motors.h"
#include "encoders.h"
#include "auto_mode.h"
#include "commands.h"
#include "motion.h"
#include "pose.h"
#include "imu.h"
#include "timing.h"
#include "wheels.h"
#include "failsafe.h"
#include "boot.h"

void setup() {
  // fw 2.4.8: the motor pins first, before anything that takes time. GPIO 14 was R_IN2 until 2.4.8 and is pulled up
  // during reset and boot (the right side ran at full power with no firmware running, 2026-12-06): now a spare,
  // driven LOW so a wire left on it does nothing. Then all four driver inputs LOW (coast).
  digitalWrite(OLD_R_IN2_PIN, LOW); pinMode(OLD_R_IN2_PIN, OUTPUT); digitalWrite(OLD_R_IN2_PIN, LOW);
  motorsBegin();
  bootRecord();                       // fw 2.4.8: the reset reason into NVS at once (boot.h)
  Serial.begin(115200);
  delay(300);
  logTaskStart();                     // starts first so boot text is captured
  Out.printf("robot_v21 fw %s, protocol v%d\n", FW_VERSION, PROTO_VERSION);
  bootReport();                       // "==== BOOT <n>, reset reason <r> (<name>); earlier boots ... ===="

  encodersBegin();
  wheelsBegin();                      // fw 2.3.0: the wheel set and its ticks/mm, before anything reads the encoders
  i2cScan();                          // stage 04: every I2C address that answers (boot log and ST i2c=)
  imuBegin();                         // before the ToF task, so its setup has the bus to itself
  tofBegin();
  netBegin();
  tofTaskStart();
  imuTaskStart();
  commBegin();
  printHelp();
  commandsBegin();                    // IDLE, HELLO
  failsafeBegin();                    // fw 2.4.8: the timer interrupt and the loop watchdog (failsafe.h), from here on
}

void loop() {
  static uint32_t lastControl = 0;
  uint32_t now = millis();
  if (now - lastControl < CONTROL_PERIOD_MS) return;
  uint32_t gap = now - lastControl;
  lastControl = now;
  failsafeBeat();                     // fw 2.4.8: a control cycle runs (failsafe interrupt, task watchdog)
  if (failsafeTripped()) commandsFailsafe(now);   // fw 2.4.8: pins were forced LOW: EVT 0 FAILSAFE, IDLE, pins back
  uint32_t t0us = micros();

  tofUpdate(now);
  speedUpdate(now);                   // measured wheel speeds for VEL's speed control and ST (stage 06a)
  commandsInput(now);
  commandsWatchdog(now);

  int left = 0, right = 0;
  uint16_t hardMm = HARD_STOP_MM, scaledMm = HARD_STOP_MM;  // AUTO: step 07b's fixed Tier 0
  if (otaBusy)                 { left = right = 0; }      // wireless upload in progress: hold still
  else if (mode == MODE_AUTO)  autoStep(left, right);
  else                         remoteStep(now, left, right, hardMm, scaledMm);   // scaled with speed (stage 6d)
  bool brake = (left == 0 && right == 0) && brakeHeld(now);
  Tier0 t0 = driveMotors(left, right, brake, hardMm, scaledMm);   // Tier 0 inside, unconditionally, in every mode
  if (t0 == T0_STALE)     state = STALE_STOP;
  else if (t0 == T0_NEAR) state = TIER0_VETO;
  commandsAfterDrive(now, t0, hardMm, scaledMm);
  poseUpdate();                       // encoder pose, every mode (stage 6e)

  tofStream(now);
  imuEvents(now);                     // EVT 0 IMU when its state changes
  autoPrintService(now);
  timingCycle(now, micros() - t0us, gap);
}
