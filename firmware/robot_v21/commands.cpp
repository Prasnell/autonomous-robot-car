#include "commands.h"
#include "config.h"
#include "comm.h"
#include "netlog.h"
#include "tof.h"
#include "encoders.h"
#include "auto_mode.h"
#include "motion.h"
#include "pose.h"
#include "imu.h"
#include "timing.h"
#include "wheels.h"
#include "motors.h"
#include "failsafe.h"
#include "boot.h"
#include <stdarg.h>

Mode mode = MODE_IDLE;
static const char *modeNames[] = { "IDLE", "REMOTE", "AUTO" };

static uint32_t lastHbMs = 0;         // receive time of the last line that fed the watchdog
static bool dockArmed = false;        // DOCK ON: the next motion command runs with the DOCK Tier 0 threshold

// One protocol line to one port. Lines to the Pi are also copied into the log.
void sendLine(uint8_t port, const char *fmt, ...) {
  char buf[LINE_MAX_CHARS + 8];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  sendTo(port, buf);
  if (port == PORT_PI && LOG_PI_TRAFFIC) Out.printf("PI> %s\n", buf);
}

static void sendHello() {
  // fw 2.4.6: t0x the active set's Tier 0 extra mm, slide its slide after the wheels lock (mm at 100 mm/s), so the Pi
  // mirrors the thresholds of the firmware it talks to (pi/robot/wheels.py)
  // fw 2.4.8: rst the reason for this boot (boot.h), boot the boots recorded in NVS
  sendLine(PORT_PI, "HELLO proto=%d fw=%s mode=%s wheels=%c tpd=%.3f ycal=%d t0lat=%d gscale=%.4f t0x=%d slide=%.1f "
           "rst=%s boot=%lu",
           PROTO_VERSION, FW_VERSION, modeNames[mode], wheelSetName(wheelSet()), ticksPerDegActive(),
           yawCalibrated() ? 1 : 0, TIER0_LATENCY_MS, imuScale(), wheelTier0ExtraMm(), wheelSlideMm(100),
           bootReasonName(), (unsigned long)bootCount());
}

static bool feedsHeartbeat(uint8_t port) { return port == PORT_PI || BENCH_HB_ANY_PORT; }

static bool parseLong(const char *s, long &out) {
  char *end;
  out = strtol(s, &end, 10);
  return end != s && *end == '\0';
}

static bool parseFloat(const char *s, float &out) {
  char *end;
  out = strtof(s, &end);
  return end != s && *end == '\0' && isfinite(out);
}

static void disarmDock(uint32_t now, const char *why) {
  if (!dockArmed) return;
  dockArmed = false;
  Out.printf("[%lu] DOCK off (%s)\n", (unsigned long)now, why);
}

// ---------------- Modes ----------------
static void setMode(Mode m, uint32_t now, const char *why) {
  motionCancel(now);
  disarmDock(now, "mode change");
  if (mode == MODE_AUTO && m != MODE_AUTO) autoLeave();
  Mode old = mode;
  mode = m;
  if (m == MODE_REMOTE) lastHbMs = now;
  brakeFor(now);
  Out.printf("[%lu] MODE %s -> %s (%s)\n", (unsigned long)now, modeNames[old], modeNames[m], why);
  if (m == MODE_AUTO) autoEnter();    // also resumes a paused AUTO
  sendHello();
}

void commandsBegin() {
  mode = MODE_IDLE;
  Out.printf("[%lu] MODE IDLE at boot. Waiting for <seq> MODE REMOTE or <seq> MODE AUTO\n", (unsigned long)millis());
  sendHello();
}

// STOP and BRAKE: always preempt, in every mode. The mode does not change; in AUTO they pause driving.
static void stopAll(uint32_t now, bool brake, const char *why) {
  motionCancel(now);
  disarmDock(now, why);
  if (brake) brakeFor(now); else brakeRelease(now);
  if (mode == MODE_AUTO) autoStopCmd(why);
}

// ---------------- Command dispatch ----------------
static void sendStatus(uint8_t port, uint32_t now) {
  // Pose from the encoders (stage 6e; 6b validates it). vl and vr are the measured wheel speeds (stage 06a).
  // dock: 1 while DOCK is armed or the command in flight uses it. t0: the Tier 0 threshold in force now (stage 6d).
  uint16_t hard, scaled;
  if (mode == MODE_REMOTE) motionTier0(hard, scaled); else hard = scaled = HARD_STOP_MM;
  int8_t pr = motionPreset();
  // Stage 04: he / hg the encoder and gyro headings (one decimal, same frame as h), hs the one h uses now, imu the
  // IMU state, imuon IMU ON / OFF, gz the bias-corrected turn rate, gb the gyro bias (deg/s), i2c the boot scan,
  // then the timing of the last full TIMING_WINDOW_MS window (timing.h) and the IMU's failed and clipped samples.
  // fw 2.3.0: wheels the set on the car, tpm its ticks/mm, wcal 1 if measured, el / er the rear left and rear right
  // encoder counts, forward positive (for the wheel trial's ticks/mm and slip). fw 2.3.1: tpd the active set's
  // encoder ticks per degree of pivot, ycal 1 if that set has a yaw calibration. fw 2.4.3: gs the gyro scale (IMU SCALE).
  // fw 2.4.5: pl / pr the PWM written this cycle (signed, + forward, 0 braking), il / ir the speed control integral.
  const TimingReport &tm = timingLast();
  sendLine(port, "ST ms=%lu mode=%s cmd=%u x=%ld y=%ld h=%ld vl=%d vr=%d preset=%s dock=%d t0=%u "
           "he=%.1f hg=%.1f hs=%s imu=%s imuon=%d gz=%.1f gb=%.3f i2c=%s "
           "lpm=%lu lpx=%lu lgx=%lu tam=%lu tax=%lu trm=%lu trx=%lu tfx=%lu irx=%lu irn=%lu ifl=%lu isat=%lu "
           "wheels=%c tpm=%.3f wcal=%d el=%ld er=%ld tpd=%.3f ycal=%d gs=%.4f pl=%d pr=%d il=%d ir=%d",
           (unsigned long)now, modeNames[mode], motionSeq(), lroundf(poseX), lroundf(poseY), lroundf(poseH),
           (int)lroundf(rlSpeed), (int)lroundf(rrSpeed), pr == P_NONE ? "none" : presetNames[pr],
           (dockArmed || motionDock()) ? 1 : 0, max(hard, scaled),
           encH, gyroH, poseUsesGyro() ? "gyro" : "enc", imuStateNames[imuState()], imuOn ? 1 : 0, imuRate(),
           imuBias(), i2cFound(),
           (unsigned long)tm.lpm, (unsigned long)tm.lpx, (unsigned long)tm.lgx, (unsigned long)tm.tam,
           (unsigned long)tm.tax, (unsigned long)tm.trm, (unsigned long)tm.trx, (unsigned long)tm.tfx,
           (unsigned long)tm.irx, (unsigned long)tm.irn, (unsigned long)imuFails(), (unsigned long)imuSaturated(),
           wheelSetName(wheelSet()), ticksPerMm(), wheelsCalibrated() ? 1 : 0, (long)rlTicks(), (long)rrTicks(),
           ticksPerDegActive(), yawCalibrated() ? 1 : 0, imuScale(), cmdL, cmdR, motionITermL(), motionITermR());
}

static void sendGrid(uint8_t port, uint32_t now) {
  char buf[LINE_MAX_CHARS + 8];
  int n = snprintf(buf, sizeof(buf), "GRID ms=%lu ", (unsigned long)now);
  for (uint8_t i = 0; i < 64; i++) n += snprintf(buf + n, sizeof(buf) - n, i ? ",%u" : "%u", lastFrame[i]);
  sendLine(port, "%s", buf);
}

static bool isMotionVerb(const char *v) {
  return !strcasecmp(v, "VEL") || !strcasecmp(v, "DRIVE") || !strcasecmp(v, "TURN") || !strcasecmp(v, "ARC") ||
         !strcasecmp(v, "UNTIL");
}

// VEL, DRIVE, TURN, ARC, UNTIL. Checks in this order: arguments (bad_args), mode, DOCK (dock_needs_creep),
// backward cap, yaw calibration (no_cal: DRIVE, TURN, ARC and UNTIL measure on the encoders and need their signs),
// wheel set (uncalibrated: the same four measure their distance or angle in ticks/mm, fw 2.3.0; TURN and ARC also
// need the set's yaw calibration in ticks/deg, fw 2.3.1, unless the gyro is ready to end them, fw 2.4.0).
// An armed DOCK is used up by the next motion command whether it is accepted or not.
static void handleMotion(uint8_t p, uint16_t seq, const char *verb, int na, char **arg, uint32_t now) {
  bool dock = dockArmed;
  if (mode == MODE_REMOTE) disarmDock(now, "used by the next motion command");
  MotionReq r = {};
  r.seq = seq; r.port = p; r.preset = P_NONE; r.dock = dock;
  bool ok = false, backward = false;
  long x = 0, y = 0, z = 0;
  if (!strcasecmp(verb, "VEL")) {
    r.kind = MK_VEL;
    ok = na == 3 && parseLong(arg[0], x) && parseLong(arg[1], y) && parseLong(arg[2], z) && z >= 1 && z <= VEL_MAX_MS;
    if (ok) {
      r.a = constrain(x, -SPEED_FAST_MM_S, SPEED_FAST_MM_S);
      r.b = constrain(y, -SPEED_FAST_MM_S, SPEED_FAST_MM_S);
      r.c = z;
      backward = -(r.a + r.b) * 0.5f * r.c / 1000.0f > BACKWARD_CAP_MM;
    }
  } else if (!strcasecmp(verb, "DRIVE")) {
    r.kind = MK_DRIVE;
    ok = na == 2 && parseLong(arg[0], x) && x != 0 && x <= DRIVE_MAX_MM && (r.preset = presetParse(arg[1])) != P_NONE;
    if (ok) { r.a = x; backward = x < -BACKWARD_CAP_MM; }
  } else if (!strcasecmp(verb, "TURN")) {
    r.kind = MK_TURN;
    ok = na == 2 && parseLong(arg[0], x) && x != 0 && labs(x) <= TURN_MAX_DEG && (r.preset = presetParse(arg[1])) != P_NONE;
    r.a = x;
  } else if (!strcasecmp(verb, "ARC")) {
    r.kind = MK_ARC;
    ok = na == 3 && parseLong(arg[0], x) && x >= ARC_MIN_RADIUS_MM && x <= ARC_MAX_RADIUS_MM && parseLong(arg[1], y)
         && y != 0 && labs(y) <= TURN_MAX_DEG && (r.preset = presetParse(arg[2])) != P_NONE;
    r.a = x; r.b = y;
  } else {
    r.kind = MK_UNTIL;
    ok = na == 3 && parseLong(arg[0], x) && x >= UNTIL_MIN_MM && x <= UNTIL_MAX_MM
         && (r.preset = presetParse(arg[1])) != P_NONE && parseLong(arg[2], z) && z >= 1 && z <= DRIVE_MAX_MM;
    r.a = x; r.c = z;
  }
  if (!ok)                                { sendLine(p, "REJ %u bad_args", seq); return; }
  if (mode != MODE_REMOTE)                { sendLine(p, "REJ %u mode", seq); return; }
  if (dock && (r.preset != P_CREEP || !((r.kind == MK_DRIVE && r.a > 0) || r.kind == MK_UNTIL)))
                                          { sendLine(p, "REJ %u dock_needs_creep", seq); return; }
  if (backward)                           { sendLine(p, "REJ %u backward_cap", seq); return; }
  if (r.kind != MK_VEL && !encSignsKnown()) { sendLine(p, "REJ %u no_cal", seq); return; }
  if (r.kind != MK_VEL && !wheelsCalibrated()) { sendLine(p, "REJ %u uncalibrated", seq); return; }
  if ((r.kind == MK_TURN || r.kind == MK_ARC) && !yawCalibrated() && !motionGyroReady())   // fw 2.4.0: the gyro
                                          { sendLine(p, "REJ %u uncalibrated", seq); return; }   // ends them instead
  sendLine(p, "ACK %u", seq);
  motionStart(now, r);                    // a new command cancels the one in flight
}

// "<seq> <VERB> [args]". s is modified (split into tokens).
static void handleCommand(const InLine &in, char *s, uint32_t now) {
  char *tok[8]; int nt = 0; bool tooMany = false;
  char *save = NULL;
  for (char *t = strtok_r(s, " \t", &save); t; t = strtok_r(NULL, " \t", &save)) {
    if (nt < 8) tok[nt++] = t; else tooMany = true;
  }
  long seqL;
  if (!parseLong(tok[0], seqL) || seqL < 1 || seqL > 65535) {
    Out.printf("[%lu] %s: line dropped, no valid sequence ID (1 to 65535)\n", (unsigned long)now, portName(in.port));
    return;
  }
  uint16_t seq = (uint16_t)seqL;
  if (feedsHeartbeat(in.port)) lastHbMs = in.ms;   // any line with a readable sequence ID counts as a heartbeat
  uint8_t p = in.port;
  if (in.overflow || tooMany) { sendLine(p, "REJ %u bad_args", seq); return; }
  if (nt < 2)                 { sendLine(p, "REJ %u bad_verb", seq); return; }
  const char *verb = tok[1];
  int na = nt - 2;
  char **arg = tok + 2;

  if (!strcasecmp(verb, "MODE")) {
    Mode m;
    if (na != 1)                          { sendLine(p, "REJ %u bad_args", seq); return; }
    if (!strcasecmp(arg[0], "REMOTE"))    m = MODE_REMOTE;
    else if (!strcasecmp(arg[0], "AUTO")) m = MODE_AUTO;
    else if (!strcasecmp(arg[0], "IDLE")) m = MODE_IDLE;
    else                                  { sendLine(p, "REJ %u bad_args", seq); return; }
    sendLine(p, "ACK %u", seq);
    char why[32]; snprintf(why, sizeof(why), "cmd %u from %s", seq, portName(p));
    setMode(m, now, why);
    return;
  }
  if (isMotionVerb(verb)) { handleMotion(p, seq, verb, na, arg, now); return; }
  if (!strcasecmp(verb, "STOP") || !strcasecmp(verb, "BRAKE")) {
    if (na != 0)                          { sendLine(p, "REJ %u bad_args", seq); return; }
    bool brake = !strcasecmp(verb, "BRAKE");
    sendLine(p, "ACK %u", seq);
    stopAll(now, brake, brake ? "BRAKE command" : "STOP command");
    return;
  }
  if (!strcasecmp(verb, "DOCK")) {
    // DOCK ON: the next motion command, DRIVE forward or UNTIL at creep, has Tier 0 at DOCK_HARD_STOP_MM.
    bool on = na == 1 && !strcasecmp(arg[0], "ON");
    if (na != 1 || (!on && strcasecmp(arg[0], "OFF"))) { sendLine(p, "REJ %u bad_args", seq); return; }
    if (mode != MODE_REMOTE)              { sendLine(p, "REJ %u mode", seq); return; }
    sendLine(p, "ACK %u", seq);
    if (on) { dockArmed = true; Out.printf("[%lu] DOCK armed for the next motion command\n", (unsigned long)now); }
    else    disarmDock(now, "DOCK OFF");
    return;
  }
  if (!strcasecmp(verb, "POSE")) {
    // Works in every mode, like STATUS: it moves nothing.
    long x, y, h;
    if (na == 1 && !strcasecmp(arg[0], "RESET")) {
      sendLine(p, "ACK %u", seq);
      poseReset();
    } else if (na == 4 && !strcasecmp(arg[0], "SET") && parseLong(arg[1], x) && parseLong(arg[2], y) && parseLong(arg[3], h)
               && labs(x) <= 100000 && labs(y) <= 100000 && labs(h) <= 3600) {
      sendLine(p, "ACK %u", seq);
      poseSet(x, y, h);
    } else { sendLine(p, "REJ %u bad_args", seq); return; }
    Out.printf("[%lu] POSE now x=%.0f y=%.0f h=%.1f\n", (unsigned long)now, poseX, poseY, poseH);
    return;
  }
  if (!strcasecmp(verb, "IMU")) {
    // Stage 04. Every mode, like POSE: nothing moves. ON / OFF: the pose heading from the gyro (when healthy) or
    // the encoders. ZERO: the gyro heading (ST hg) to 0, the pose stays. POLL OFF / ON: stop and restart all IMU
    // traffic on the I2C bus (2.1.3's bus, for the timing comparison); the pose uses the encoders meanwhile.
    // fw 2.4.3: IMU SCALE <f>, the gyro scale factor, IMU_SCALE_MIN to IMU_SCALE_MAX (else bad_args), saved in flash
    // and used at once. It changes the heading's units under a running command, so not while one runs (busy) and not
    // in AUTO (mode), like WHEELS YAW.
    if (na == 2 && !strcasecmp(arg[0], "SCALE")) {
      float f = 0;
      if (!parseFloat(arg[1], f) || !(f >= IMU_SCALE_MIN && f <= IMU_SCALE_MAX)) {
        sendLine(p, "REJ %u bad_args", seq); return;
      }
      if (mode == MODE_AUTO)              { sendLine(p, "REJ %u mode", seq); return; }
      if (motionActive())                 { sendLine(p, "REJ %u busy", seq); return; }
      if (!imuSetScale(f))                { sendLine(p, "REJ %u bad_args", seq); return; }
      sendLine(p, "ACK %u", seq);
      return;
    }
    bool two = na == 2 && !strcasecmp(arg[0], "POLL");
    const char *a = na == 1 ? arg[0] : two ? arg[1] : "";
    bool on = !strcasecmp(a, "ON"), off = !strcasecmp(a, "OFF"), zero = na == 1 && !strcasecmp(a, "ZERO");
    if (!(na == 1 || two) || !(on || off || zero)) { sendLine(p, "REJ %u bad_args", seq); return; }
    sendLine(p, "ACK %u", seq);
    if (two)       imuPoll(on);
    else if (zero) gyroZero();
    else           imuOn = on;
    Out.printf("[%lu] IMU %s%s: heading %s, imu=%s\n", (unsigned long)now, two ? "POLL " : "", a,
               imuOn ? "from the gyro when healthy" : "from the encoders", imuStateNames[imuState()]);
    return;
  }
  if (!strcasecmp(verb, "FAILSAFE")) {
    // fw 2.4.8, bench check: FAILSAFE TEST <ms> stalls loop() on purpose for ms (1 to 3000) and moves nothing itself.
    // Over FAILSAFE_STALL_MS the failsafe interrupt forces the motor pins LOW, then EVT 0 FAILSAFE and IDLE; over
    // LOOP_WDT_MS the task watchdog reboots the ESP32 (HELLO rst=task_wdt). Every mode, every port.
    long ms = 0;
    if (na != 2 || strcasecmp(arg[0], "TEST") || !parseLong(arg[1], ms) || ms < 1 || ms > 3000) {
      sendLine(p, "REJ %u bad_args", seq); return;
    }
    sendLine(p, "ACK %u", seq);
    Out.printf("[%lu] FAILSAFE TEST: stalling loop() for %ld ms\n", (unsigned long)now, ms);
    uint32_t t0 = millis();
    while (millis() - t0 < (uint32_t)ms) { }     // no beat, no watchdog feed: that is the test
    return;
  }
  if (!strcasecmp(verb, "WHEELS")) {
    // fw 2.3.0. WHEELS A|B (fw 2.4.5: |C): the set on the car now, saved in flash. WHEELS CAL <A|B> <ticks/mm>: save a measured
    // value for that set (0 forgets it); outside WHEEL_CAL_MIN_FRAC to WHEEL_CAL_MAX_FRAC of the diameter estimate is
    // bad_args. fw 2.3.1: WHEELS YAW <A|B> <ticks/deg>, the same for the set's yaw calibration (YAW_CAL_*_FRAC of
    // its estimate; no_cal while there is no saved "car" calibration, which also holds the encoder signs).
    // All change the units under a running command, so not while one runs (busy) and not in AUTO (mode).
    int s = -1; float val = 0;
    bool cal = na == 3 && !strcasecmp(arg[0], "CAL"), yaw = na == 3 && !strcasecmp(arg[0], "YAW");
    if (na == 1) s = wheelSetParse(arg[0]);
    else if ((cal || yaw) && parseFloat(arg[2], val)) s = wheelSetParse(arg[1]);
    if (s < 0)                            { sendLine(p, "REJ %u bad_args", seq); return; }
    if (mode == MODE_AUTO)                { sendLine(p, "REJ %u mode", seq); return; }
    if (motionActive())                   { sendLine(p, "REJ %u busy", seq); return; }
    if (yaw && !encSignsKnown())          { sendLine(p, "REJ %u no_cal", seq); return; }
    if (cal || yaw) {
      if (!(cal ? wheelSaveTpm((WheelSet)s, val) : wheelSaveYaw((WheelSet)s, val))) {
        sendLine(p, "REJ %u bad_args", seq); return;
      }
      sendLine(p, "ACK %u", seq);
    } else {
      sendLine(p, "ACK %u", seq);
      wheelSetActive((WheelSet)s);
    }
    return;
  }
  if (!strcasecmp(verb, "STATUS")) {
    if (na != 0)                          { sendLine(p, "REJ %u bad_args", seq); return; }
    sendLine(p, "ACK %u", seq);
    sendStatus(p, now);
    return;
  }
  if (!strcasecmp(verb, "GRID")) {
    if (na != 0)                          { sendLine(p, "REJ %u bad_args", seq); return; }
    sendLine(p, "ACK %u", seq);
    sendGrid(p, now);
    return;
  }
  sendLine(p, "REJ %u bad_verb", seq);
}

static void handleLine(InLine &in, uint32_t now) {
  char *s = in.text;
  while (*s == ' ' || *s == '\t') s++;
  size_t n = strlen(s);
  while (n && (s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = '\0';
  if (n == 0 && !in.overflow) return;

  if (!strcasecmp(s, "HB")) { if (feedsHeartbeat(in.port)) lastHbMs = in.ms; return; }

  if (in.port == PORT_PI) { if (LOG_PI_TRAFFIC) Out.printf("PI< %s\n", s); }
  else                    { char echo[LINE_MAX_CHARS + 8]; snprintf(echo, sizeof(echo), "> %s", s); sendTo(in.port, echo); }

  if (isdigit((unsigned char)s[0])) { handleCommand(in, s, now); return; }
  if (in.port == PORT_PI) { Out.printf("[%lu] PI: line dropped, no sequence ID\n", (unsigned long)now); return; }
  if (in.overflow || !autoConsole(s, mode == MODE_AUTO))
    sendLine(in.port, "unknown command (h + Enter for help)");
}

void commandsInput(uint32_t now) {
  static InLine in;                   // 400+ bytes: kept off the loop task's stack
  while (commPopLine(in)) handleLine(in, now);
}

void commandsWatchdog(uint32_t now) {
  if (mode != MODE_REMOTE) return;
  int32_t gap = (int32_t)(now - lastHbMs);   // signed: a line received after `now` was taken is not a trip
  if (gap <= WATCHDOG_MS) return;
  motionCancel(now);
  sendLine(PORT_PI, "EVT 0 WATCHDOG ms=%lu", (unsigned long)now);
  Out.printf("[%lu] WATCHDOG: no heartbeat from the Pi for %ld ms. Motors stopped, IDLE until a new MODE REMOTE\n",
             (unsigned long)now, (long)gap);
  setMode(MODE_IDLE, now, "watchdog");
}

// fw 2.4.8: the failsafe interrupt found loop() stalled for FAILSAFE_STALL_MS and forced the motor pins LOW (failsafe.h).
// The loop runs again: the pins go back on the PWM unit at 0, the command in flight is cancelled, the Pi hears
// EVT 0 FAILSAFE, and the car drops to IDLE (a new MODE REMOTE is needed, as after the watchdog).
void commandsFailsafe(uint32_t now) {
  uint32_t stall = failsafeStallMs();
  failsafeRecover();
  sendLine(PORT_PI, "EVT 0 FAILSAFE ms=%lu stall=%lu trips=%lu", (unsigned long)now, (unsigned long)stall,
           (unsigned long)failsafeTrips());
  Out.printf("[%lu] FAILSAFE: loop() did not run for %lu ms, the motor pins were forced LOW. IDLE until a new MODE "
             "REMOTE\n", (unsigned long)now, (unsigned long)stall);
  if (mode != MODE_IDLE) setMode(MODE_IDLE, now, "failsafe");
  else motionCancel(now);
}

void remoteStep(uint32_t now, int &left, int &right, uint16_t &hardMm, uint16_t &scaledMm) {
  state = (mode == MODE_REMOTE) ? REMOTE_ST : IDLE_ST;
  if (mode == MODE_REMOTE) {
    motionStep(now, left, right);
    motionTier0(hardMm, scaledMm);
  } else {
    left = right = 0;
    hardMm = scaledMm = HARD_STOP_MM;
  }
}

void commandsAfterDrive(uint32_t now, Tier0 t0, uint16_t hardMm, uint16_t scaledMm) {
  motionAfterDrive(now, t0, hardMm, scaledMm);
}

// EVT 0 IMU on every IMU state change after boot (the boot state is in the boot log and ST imu=). ok=1 only
// for state ok. While it is not ok the pose heading comes from the encoders.
void imuEvents(uint32_t now) {
  static bool first = true;
  static ImuState last = IMU_NONE;
  ImuState s = imuState();
  if (first) { first = false; last = s; return; }
  if (s == last) return;
  last = s;
  sendLine(PORT_PI, "EVT 0 IMU ok=%d state=%s why=%s ms=%lu", s == IMU_OK ? 1 : 0, imuStateNames[s], imuWhy(),
           (unsigned long)now);
  Out.printf("[%lu] IMU now %s (%s): pose heading from the %s\n", (unsigned long)now, imuStateNames[s], imuWhy(),
             s == IMU_OK && imuOn ? "gyro" : "encoders");
}

void tofStream(uint32_t now) {
  static uint32_t last = 0;
  if (mode != MODE_REMOTE || now - last < TOF_STREAM_MS) return;
  last = now;
  if (frameAgeMs > STALE_FRAME_MS) return;   // no fresh frame: the Pi notices the gap
  char buf[80];
  snprintf(buf, sizeof(buf), "TOF ms=%lu l=%u c=%u r=%u", (unsigned long)now,
           colRangeMin(TOF_L_COL_FIRST, TOF_L_COL_LAST), centerClear, colRangeMin(TOF_R_COL_FIRST, TOF_R_COL_LAST));
  sendTo(PORT_PI, buf);
}
