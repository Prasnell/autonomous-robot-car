#include "motion.h"
#include "config.h"
#include "commands.h"
#include "comm.h"
#include "encoders.h"
#include "tof.h"
#include "netlog.h"
#include "wheels.h"
#include "imu.h"
#include "pose.h"

const char *presetNames[] = { "creep", "slow", "med", "fast" };
static const int16_t presetMmS[] = { SPEED_CREEP_MM_S, SPEED_SLOW_MM_S, SPEED_MED_MM_S, SPEED_FAST_MM_S };
static const char *kindNames[] = { "VEL", "DRIVE", "TURN", "ARC", "UNTIL" };
// Heading source of the command in flight (fw 2.4.0, EVT hs=): the gyro, the encoders, or lost (started on the
// gyro, the IMU went bad or IMU OFF came mid-move, finished on the encoders from the gyro's last heading).
enum HeadSrc : uint8_t { HS_ENC = 0, HS_GYRO, HS_LOST };
static const char *srcNames[] = { "enc", "gyro", "lost" };

bool motionGyroReady() { return imuHealthy() && imuOn; }

int8_t presetParse(const char *s) {
  for (int8_t i = 0; i <= P_FAST; i++) if (!strcasecmp(s, presetNames[i])) return i;
  return P_NONE;
}

int presetSpeed(int8_t p) { return (p >= 0 && p <= P_FAST) ? presetMmS[p] : 0; }

static uint32_t brakeUntil = 0;       // active brake until then, when nothing asks the motors to move
void brakeFor(uint32_t now, uint32_t ms) { brakeUntil = now + ms; }
bool brakeHeld(uint32_t now) { return (int32_t)(brakeUntil - now) > 0; }
void brakeRelease(uint32_t now) { brakeUntil = now; }

// The command in flight.
struct Motion {
  bool       active;
  bool       settling;                // braked at the end, EVT DONE after SETTLE_MS
  bool       dock;
  MotionKind kind;
  uint16_t   seq;
  uint8_t    port;
  int8_t     preset;
  long       a, b, c;                 // as in MotionReq
  uint32_t   startMs, limitMs;        // limitMs: VEL's duration, the timeout for the others
  uint32_t   settleMs;
  int32_t    l0, r0;                  // rlTicks() / rrTicks() at the start
  int        tgtL, tgtR;              // per-side target this cycle, mm/s (for Tier 0 and the log)
  float      ratio;                   // ARC: inner / outer wheel speed
  uint8_t    untilFrames;             // UNTIL: frames in a row under the trigger distance
  uint32_t   untilSeen;               // frameCount last looked at
  const char *why;                    // UNTIL's EVT DONE: tof or max
  HeadSrc    src;                     // fw 2.4.0: where the move's heading comes from
  double     yaw0;                    // imuYaw() at the start
  float      gyroDeg, encDeg;         // the move's heading change on the gyro, and the encoders' then (last good cycle)
  float      degAtLoss, encAtLoss;    // HS_LOST: the heading when the gyro went, and the encoder degrees then
  float      holdI;                   // DRIVE / UNTIL heading hold on the gyro: integral of the error, deg x s
  float      capMm;                   // TURN / ARC on the gyro: wheel travel cap (TIMEOUT), 0 = none
  bool       capDiff;                 // fw 2.4.6, ARC on a set that turns less while moving: the cap is on half the
                                      // wheels' travel difference (the encoder yaw), not on the outer wheel's travel
};
static Motion mo = {};

// Per-side speed controller and stall tracker (stage 06a). Kept across a command that replaces another in the
// same direction, so refreshing a VEL every 250 ms neither bumps the integral nor restarts the stall timer.
struct SideCtl {
  float    integ;                     // integral of the speed error, mm
  int8_t   dir;                       // sign of the target last cycle, 0 = not driving
  bool     moving;                    // turning in the commanded direction: the running minimum PWM applies
  uint32_t slowSince;                 // since when the wheel has been below SPD_MOVING_MM_S
  int32_t  stallMark;                 // ticks at the last sign of progress...
  uint32_t stallMarkMs;               // ...and when
  uint32_t startMs;                   // when this direction started from rest
  uint32_t fastMs;                    // last time the wheel ran at STALL_SLOW_FRAC of target or more (or was in grace)
  int32_t  startTicks;                // fw 2.4.7 kick: ticks when this direction started (or the kick restarted)
  bool     kicked;                    // ...the wheel has turned wheelKickMm() since: the start floor is over
  uint32_t kickMs;                    // ...when
  bool     seeded;                    // ...the PI's integral set for a smooth hand-over after KICK_HOLD_MS
  bool     useKick;                   // ...decided once at the start: a soft move at creep on a set with a kick
};
static SideCtl ctlL = {}, ctlR = {};
static uint32_t lastCtlMs = 0;

// Wheel travel per degree of pivot (3.06 mm from 7.006 ticks/deg on set A), and the effective half-track it implies
// (175 mm, wider than the chassis because skid-steer wheels slip sideways). From the active set's yaw calibration
// (wheels.h, fw 2.3.1), so a set that scrubs more has a wider effective half-track.
static float mmPerDeg()    { return mmPerDegWheel(); }
static float halfTrackMm() { return mmPerDeg() * RAD_TO_DEG; }
// fw 2.4.6: the half-track that turns ARC's wheel speeds into its body turn rate while moving: the pivot half-track over
// the set's moving-turn factor (WHEEL_MOVE_TURN_*: C 0.40, so 248 mm at 1.71 ticks/mm; A and B 1, the half-track).
static float halfTrackMoveMm() { return halfTrackMm() / wheelMoveTurn(); }

static void measured(int32_t &dL, int32_t &dR, float &dist, float &deg) {
  dL = rlTicks() - mo.l0; dR = rrTicks() - mo.r0;
  dist = (dL + dR) * 0.5f / ticksPerMm();
  deg  = ticksPerDeg > 0 ? (dR - dL) * 0.5f / ticksPerDegActive() : 0;   // counter-clockwise positive
}

// Follows the heading source once per cycle (and at the EVT). encDeg: measured()'s encoder degrees now.
static void trackSource(uint32_t now, float encDeg) {
  if (mo.src != HS_GYRO) return;
  if (motionGyroReady()) { mo.gyroDeg = (float)(imuYaw() - mo.yaw0); mo.encDeg = encDeg; return; }
  mo.src = HS_LOST;
  mo.degAtLoss = mo.gyroDeg; mo.encAtLoss = mo.encDeg;
  Out.printf("[%lu] %s %u: gyro lost (imu=%s, IMU %s) at %.1f deg: finishing on the encoders\n", (unsigned long)now,
             kindNames[mo.kind], mo.seq, imuStateNames[imuState()], imuOn ? "ON" : "OFF", mo.degAtLoss);
}

// The move's heading change, counter-clockwise positive, from its source.
// fw 2.4.6: ARC on the encoders counts the set's moving-turn share of the encoder yaw (1 on A and B).
static float moveDeg(float encDeg) {
  float f = mo.kind == MK_ARC ? wheelMoveTurn() : 1.0f;
  if (mo.src == HS_GYRO) return mo.gyroDeg;
  if (mo.src == HS_LOST) return mo.degAtLoss + f * (encDeg - mo.encAtLoss);
  return f * encDeg;
}

// Ends the command in flight with its one EVT. kind: DONE, CANCELLED, STALL, TIMEOUT or TIER0.
static void finish(uint32_t now, const char *kind, Tier0 t0 = T0_OK, uint16_t t0Mm = 0) {
  if (!mo.active) return;
  mo.active = false;
  int32_t dL, dR; float distF, degF;
  measured(dL, dR, distF, degF);
  trackSource(now, degF);
  // deg: the move's heading change from its source (fw 2.4.0); de: the encoders' degrees, always (yaw calibration)
  int dist = (int)lroundf(distF), deg = (int)lroundf(moveDeg(degF)), de = (int)lroundf(degF);
  char tail[40];
  snprintf(tail, sizeof(tail), "hs=%s de=%d", srcNames[mo.src], de);
  if (t0 != T0_OK)
    sendLine(mo.port, "EVT %u TIER0 dist=%d deg=%d center=%u ms=%lu why=%s t0=%u min=%u %s", mo.seq, dist, deg,
             centerClear, (unsigned long)now, t0 == T0_STALE ? "stale" : "near", t0Mm, minFiltered, tail);
  else if (mo.kind == MK_UNTIL && !strcmp(kind, "DONE"))
    sendLine(mo.port, "EVT %u DONE dist=%d deg=%d ms=%lu why=%s %s", mo.seq, dist, deg, (unsigned long)now,
             mo.why ? mo.why : "max", tail);
  else
    sendLine(mo.port, "EVT %u %s dist=%d deg=%d ms=%lu %s", mo.seq, kind, dist, deg, (unsigned long)now, tail);
  uint32_t ran = now - mo.startMs;
  Out.printf("[%lu] %s %u %s after %lu ms | ticks RL=%ld RR=%ld | %.0f ticks/s mean | dist=%d mm deg=%d (%s) de=%d\n",
             (unsigned long)now, kindNames[mo.kind], mo.seq, t0 != T0_OK ? "TIER0" : kind, (unsigned long)ran,
             (long)dL, (long)dR, ran ? (labs(dL) + labs(dR)) * 500.0f / ran : 0.0f, dist, deg, srcNames[mo.src], de);
}

static void settle(uint32_t now, const char *why) {
  mo.settling = true;
  mo.settleMs = now;
  mo.tgtL = mo.tgtR = 0;
  brakeFor(now, SETTLE_MS);
  Out.printf("[%lu] %s %u: braking (%s)\n", (unsigned long)now, kindNames[mo.kind], mo.seq, why);
}

uint32_t motionTimeoutMs(const MotionReq &r) {
  float v = presetSpeed(r.preset), path = 0;
  if (v <= 0) return 0;
  switch (r.kind) {
    case MK_DRIVE: path = labs(r.a); break;
    case MK_TURN:  path = labs(r.a) * mmPerDeg(); break;
    case MK_ARC:   path = labs(r.b) * DEG_TO_RAD * (r.a + halfTrackMoveMm()); break;    // outer wheel
    case MK_UNTIL: path = r.c; break;
    default:       return 0;
  }
  float ms = path / v * 1000.0f * MOTION_TIMEOUT_FACTOR + MOTION_TIMEOUT_EXTRA_MS;
  return (uint32_t)min(ms, (float)MOTION_TIMEOUT_MAX_MS);
}

void motionCancel(uint32_t now) {
  if (!mo.active) return;
  finish(now, mo.settling ? "DONE" : "CANCELLED");   // a command that is only settling has finished its move
}

void motionStart(uint32_t now, const MotionReq &r) {
  motionCancel(now);                  // a new command cancels the one in flight
  mo = Motion{};
  mo.active = true; mo.kind = r.kind; mo.seq = r.seq; mo.port = r.port; mo.preset = r.preset; mo.dock = r.dock;
  mo.a = r.a; mo.b = r.b; mo.c = r.c;
  mo.startMs = now;
  mo.limitMs = r.kind == MK_VEL ? (uint32_t)r.c : motionTimeoutMs(r);
  mo.l0 = rlTicks(); mo.r0 = rrTicks();
  mo.untilSeen = frameCount;
  if (r.kind == MK_ARC) { float h = halfTrackMoveMm(); mo.ratio = max(0.0f, (r.a - h) / (r.a + h)); }
  mo.src = motionGyroReady() ? HS_GYRO : HS_ENC;
  mo.yaw0 = mo.src == HS_GYRO ? imuYaw() : 0;
  if (mo.src == HS_GYRO && r.kind == MK_TURN)
    mo.capMm = labs(r.a) * mmPerDeg() * GYRO_CAP_FRAC + GYRO_CAP_EXTRA_MM;
  // fw 2.4.6: on a set that turns less while moving (set C), the inner wheel may run faster than ARC asks (it cannot
  // go under the running floor), so the outer wheel's travel says little about the turn: cap on half the wheels'
  // travel difference instead, the encoder yaw in mm, GYRO_CAP_FRAC x what the angle needs at the moving half-track.
  // A and B (factor 1): the outer wheel, as before.
  mo.capDiff = r.kind == MK_ARC && wheelMoveTurn() < 1.0f;
  if (mo.src == HS_GYRO && r.kind == MK_ARC)
    mo.capMm = labs(r.b) * DEG_TO_RAD * (mo.capDiff ? halfTrackMoveMm() : r.a + halfTrackMm()) * GYRO_CAP_FRAC
               + GYRO_CAP_EXTRA_MM;
  if (r.kind == MK_VEL)
    Out.printf("[%lu] VEL %u from %s: L=%ld R=%ld mm/s -> PWM L=%d R=%d for %ld ms\n", (unsigned long)now, r.seq,
               portName(r.port), r.a, r.b, velToPwm((int)lroundf(tableMmS(r.a))), velToPwm((int)lroundf(tableMmS(r.b))), r.c);
  else
    Out.printf("[%lu] %s %u from %s: %ld %ld %ld %s, timeout %lu ms, Tier 0 at %d mm%s\n", (unsigned long)now,
               kindNames[r.kind], r.seq, portName(r.port), r.a, r.b, r.c, presetNames[r.preset],
               (unsigned long)mo.limitMs, (r.dock ? DOCK_HARD_STOP_MM : HARD_STOP_MM) + wheelTier0ExtraMm(),
               r.dock ? " (DOCK)" : "");
  if (r.kind != MK_VEL)
    Out.printf("[%lu] %s %u: heading from the %s%s\n", (unsigned long)now, kindNames[r.kind], r.seq,
               mo.src == HS_GYRO ? "gyro" : "encoders", mo.capMm > 0 ? ", wheel travel cap set" : "");
}

bool motionActive()    { return mo.active; }
uint16_t motionSeq()   { return mo.active ? mo.seq : 0; }
int8_t motionPreset()  { return mo.active ? mo.preset : P_NONE; }
bool motionDock()      { return mo.active && mo.dock; }
// fw 2.4.5: the speed control's integral term per side, in PWM (ST il / ir): near +-SPD_I_MAX_PWM the feedforward is off
int motionITermL() { return (int)lroundf(constrain(SPD_KI * ctlL.integ, -(float)SPD_I_MAX_PWM, (float)SPD_I_MAX_PWM)); }
int motionITermR() { return (int)lroundf(constrain(SPD_KI * ctlR.integ, -(float)SPD_I_MAX_PWM, (float)SPD_I_MAX_PWM)); }

// One side: signed target mm/s -> signed PWM. Feedforward from the stage 02 table plus PI on the measured speed,
// clamped to [minimum, VEL_PWM_MAX] in the commanded direction; the PI never reverses a wheel. The minimum is
// WHEEL_MIN_SPEED from rest and WHEEL_RUN_MIN_PWM once the wheel turns. The integral stops growing while the
// output is clamped in the direction the error pushes (anti-windup). Also tracks progress for STALL.
// fw 2.4.7: soft (DRIVE and UNTIL) on a set with a kick (wheelKickMm() > 0, set C): the start kick ends on the
// encoder count, then the running floor for KICK_HOLD_MS, then the PI from there (config.h WHEEL_KICK_*_MM).
static int ctlStep(SideCtl &c, int target, float meas, int32_t ticks, uint32_t now, float dt, bool &stalled,
                   bool soft = false) {
  int8_t dir = target > 0 ? 1 : (target < 0 ? -1 : 0);
  if (dir == 0) { c = SideCtl{}; return 0; }
  if (dir != c.dir) {                 // starting from rest, or reversing
    c = SideCtl{};
    c.dir = dir; c.slowSince = now; c.stallMark = ticks; c.stallMarkMs = now;
    c.startMs = now; c.fastMs = now; c.startTicks = ticks;
    c.useKick = soft && encSignsKnown() && wheelKickMm() > 0 && abs(target) <= KICK_MAX_MM_S;
  }
  float tgt = fabsf((float)target), v = dir * meas;    // speed in the commanded direction
  float kickMm = c.useKick ? wheelKickMm() : 0.0f;
  if (kickMm > 0 && !c.kicked && dir * (ticks - c.startTicks) >= kickMm * ticksPerMm()) {
    c.kicked = true; c.kickMs = now; c.seeded = false;
  }
  bool hold = kickMm > 0 && c.kicked && now - c.kickMs < KICK_HOLD_MS;   // the estimate still holds pre-start edges
  if (hold || v >= SPD_MOVING_MM_S)            { c.moving = true; c.slowSince = now; }
  else if (now - c.slowSince > SPD_STOPPED_MS) {
    if (c.moving && kickMm > 0) { c.kicked = false; c.startTicks = ticks; }   // slowed to a stop: kick again
    c.moving = false;
  }

  int32_t progress = encSignsKnown() ? dir * (ticks - c.stallMark) : abs(ticks - c.stallMark);
  if (progress >= STALL_MIN_TICKS)        { c.stallMark = ticks; c.stallMarkMs = now; }
  else if (now - c.stallMarkMs > STALL_MS) stalled = true;
  float vDir = encSignsKnown() ? v : fabsf(meas);
  if (now - c.startMs < STALL_GRACE_MS || vDir >= STALL_SLOW_FRAC * tgt) c.fastMs = now;
  else if (now - c.fastMs > STALL_SLOW_MS)                               stalled = true;

  int extra = wheelPwmExtra();       // fw 2.4.5: the active set's PWM offset (0 on A and B)
  if (!SPEED_CONTROL || !encSignsKnown()) {
    int p = velToPwm((int)lroundf(tableMmS((float)target)));
    return p + dir * extra;
  }
  float err = tgt - v;
  float ff = tablePwm(tableMmS(tgt)) + extra;
  float runLo = WHEEL_RUN_MIN_PWM + wheelRunPwmExtra();   // fw 2.4.6: own running floor
  if (kickMm > 0) {
    if (!c.kicked) { c.integ = 0; return dir * (int)lroundf(max(ff, (float)(WHEEL_MIN_SPEED + extra))); }   // the kick
    if (hold)      { c.integ = 0; return dir * (int)lroundf(runLo); }
    if (!c.seeded) {                  // the PI takes over where the running floor left the wheel
      c.seeded = true;
      c.integ = constrain((runLo - ff - SPD_KP * err) / SPD_KI, -SPD_I_MAX_PWM / SPD_KI, SPD_I_MAX_PWM / SPD_KI);
    }
  }
  float integ = c.integ + err * dt;
  float iTerm = constrain(SPD_KI * integ, -(float)SPD_I_MAX_PWM, (float)SPD_I_MAX_PWM);
  float out = ff + SPD_KP * err + iTerm;
  float lo = c.moving ? runLo : WHEEL_MIN_SPEED + extra;
  bool pushHi = out > VEL_PWM_MAX && err > 0, pushLo = out < lo && err < 0;
  if (!pushHi && !pushLo) c.integ = constrain(integ, -SPD_I_MAX_PWM / SPD_KI, SPD_I_MAX_PWM / SPD_KI);
  return dir * (int)lroundf(constrain(out, lo, (float)VEL_PWM_MAX));
}

// Slowing down near the end: between creep and the preset.
static int ramp(int v, float remMm) {
  return (int)lroundf(constrain(remMm * DECEL_PER_S, (float)SPEED_CREEP_MM_S, (float)v));
}

static float trackCorr(float driftMm, int speed) {
  float lim = DRIVE_TRACK_MAX_FRAC * abs(speed);
  return constrain(DRIVE_TRACK_GAIN * driftMm, -lim, lim);
}

// Both sides at s (signed), corrected so the car keeps its start heading h = 0 (deg, from moveDeg). A positive
// correction speeds the right side up against the left, which turns the car left in either direction of travel.
// Gyro: PI on the heading (HOLD_*). Encoders (and lost): the stage 06c trim, the two sides travelling the same
// distance, written as a heading: (left - right) / 2 mm = -h x wheel travel per degree.
static void straight(int s, float h, float dt) {
  float corr;
  if (mo.src == HS_GYRO) {
    float lim = HOLD_MAX_FRAC * abs(s);
    if (HOLD_KI > 0) mo.holdI = constrain(mo.holdI + h * dt, -lim / HOLD_KI, lim / HOLD_KI);   // anti-windup
    corr = constrain(-(HOLD_KP * h + HOLD_KI * mo.holdI), -lim, lim);
  } else {
    corr = trackCorr(-h * mmPerDeg(), s);
  }
  mo.tgtL = (int)lroundf(s - corr);
  mo.tgtR = (int)lroundf(s + corr);
}

// TURN and ARC: degrees still to go under which to brake. Gyro: the body's turn rate over the coast; the coast
// takes coast mm / wheel speed seconds at a uniform slow-down, so the gyro needs no wheel travel per degree.
// fw 2.4.1: the speed in that time is at least the coast table's slowest point (COAST_MM_S[0], 132 mm/s), so the
// coast time is at most about 45 ms (38 to 45 ms over the table). 2.4.0 divided by the measured speed: at motor start
// the estimate can read 1 to 2 mm/s for one window (a stray encoder edge a few seconds before sets its time base,
// encoders.cpp estimate()), coast / speed came out at seconds, and TURN -90 slow braked after 4 deg
// (run 20261031-090200-s06floor: EVT deg=-7 de=-8 hs=gyro).
static float coastDeg(float spd) {
  if (mo.src == HS_GYRO) {
    float v = max(spd, (float)COAST_MM_S[0]);
    return fabsf(imuRate()) * (coastMm(v) / v + GYRO_LATENCY_MS / 1000.0f);
  }
  return coastMm(spd) / (mo.kind == MK_TURN ? mmPerDeg() : DEG_TO_RAD * (mo.a + halfTrackMoveMm()));
}

// A gyro TURN or ARC whose wheels have gone GYRO_CAP_FRAC x as far as the angle needs: EVT TIMEOUT (never spins on).
static bool capReached(uint32_t now, int32_t dL, int32_t dR, int dir, float h) {
  if (mo.capMm <= 0) return false;
  float mm = mo.kind == MK_TURN ? (labs(dL) + labs(dR)) * 0.5f / ticksPerMm()
           : mo.capDiff ? labs(dR - dL) * 0.5f / ticksPerMm()            // ARC on set C: half the difference
                        : labs(dir > 0 ? dR : dL) / ticksPerMm();        // ARC: the outer wheel
  if (mm < mo.capMm) return false;
  Out.printf("[%lu] %s %u: TIMEOUT, wheel travel %.0f mm reached the cap %.0f mm before the gyro angle (%.1f deg)\n",
             (unsigned long)now, kindNames[mo.kind], mo.seq, mm, mo.capMm, h);
  return true;
}

void motionStep(uint32_t now, int &left, int &right) {
  left = right = 0;
  float dt = lastCtlMs ? (now - lastCtlMs) / 1000.0f : CONTROL_PERIOD_MS / 1000.0f;
  lastCtlMs = now;
  if (mo.active && mo.settling && now - mo.settleMs >= SETTLE_MS) finish(now, "DONE");
  if (!mo.active || mo.settling) { ctlL = SideCtl{}; ctlR = SideCtl{}; return; }

  int32_t dL, dR; float dist, deg;
  measured(dL, dR, dist, deg);
  trackSource(now, deg);
  float h = moveDeg(deg);
  uint32_t ran = now - mo.startMs;
  int v = presetSpeed(mo.preset);
  float spd = max(fabsf(rlSpeed), fabsf(rrSpeed));

  if (mo.kind == MK_VEL) {
    if (ran >= mo.limitMs) { finish(now, "DONE"); brakeFor(now); return; }
    if (mo.a + mo.b < 0 && backwardCapTravelMm(fabsf(dist)) >= BACKWARD_CAP_MM) {
      Out.printf("[%lu] VEL %u: backward cap %d mm reached on the encoders\n", (unsigned long)now, mo.seq, BACKWARD_CAP_MM);
      finish(now, "DONE"); brakeFor(now); return;
    }
    mo.tgtL = (int)mo.a; mo.tgtR = (int)mo.b;
  } else if (ran >= mo.limitMs) {
    Out.printf("[%lu] %s %u: TIMEOUT after %lu ms\n", (unsigned long)now, kindNames[mo.kind], mo.seq, (unsigned long)ran);
    finish(now, "TIMEOUT"); brakeFor(now); return;
  } else if (mo.kind == MK_DRIVE) {
    int dir = mo.a > 0 ? 1 : -1;
    float rem = labs(mo.a) - dir * dist;
    if (dir < 0 && backwardCapTravelMm(-dist) >= BACKWARD_CAP_MM) { settle(now, "backward cap reached on the encoders"); return; }
    int s = ramp(v, rem);
    // fw 2.4.7: the slide forward only; on set C the stop speed is the lower of the ramp's and the measured
    float stopV = wheelStopOnCommand() ? min(spd, (float)s) : spd;
    if (rem <= wheelStopDirMm(stopV, dir)) { settle(now, "distance reached"); return; }
    straight(dir * s, h, dt);
  } else if (mo.kind == MK_UNTIL) {
    if (frameCount != mo.untilSeen) {
      mo.untilSeen = frameCount;
      float trig = mo.a + wheelStopMm(spd) + spd * UNTIL_LATENCY_MS / 1000.0f;   // fw 2.4.6: with the set's slide
      mo.untilFrames = centerClear < trig ? mo.untilFrames + 1 : 0;
    }
    if (mo.untilFrames >= UNTIL_CONFIRM_FRAMES) { mo.why = "tof"; settle(now, "ToF center reached"); return; }
    float rem = mo.c - dist;
    int s = ramp(v, min(rem, max((float)centerClear - mo.a, 0.0f)));
    float stopV = wheelStopOnCommand() ? min(spd, (float)s) : spd;   // fw 2.4.7 (the ToF trigger above: measured)
    if (rem <= wheelStopMm(stopV)) { mo.why = "max"; settle(now, "max distance reached"); return; }
    straight(s, h, dt);
  } else if (mo.kind == MK_TURN) {
    int dir = mo.a > 0 ? 1 : -1;      // positive: left, counter-clockwise
    float remDeg = labs(mo.a) - dir * h;
    if (capReached(now, dL, dR, dir, h)) { finish(now, "TIMEOUT"); brakeFor(now); return; }
    if (remDeg <= coastDeg(spd)) { settle(now, "angle reached"); return; }
    int s = ramp(v, remDeg * mmPerDeg());
    float corr = trackCorr((dL + dR) * 0.5f / ticksPerMm(), s);    // net forward drift: both sides back a little
    mo.tgtL = (int)lroundf(-dir * s - corr);
    mo.tgtR = (int)lroundf(dir * s - corr);
  } else {                            // MK_ARC
    int dir = mo.b > 0 ? 1 : -1;
    float remDeg = labs(mo.b) - dir * h;
    if (capReached(now, dL, dR, dir, h)) { finish(now, "TIMEOUT"); brakeFor(now); return; }
    if (remDeg <= coastDeg(spd)) { settle(now, "angle reached"); return; }
    int outer = ramp(v, remDeg * DEG_TO_RAD * (mo.a + halfTrackMoveMm()));   // outer wheel
    int inner = (int)lroundf(outer * mo.ratio);
    mo.tgtL = dir > 0 ? inner : outer;
    mo.tgtR = dir > 0 ? outer : inner;
  }

  bool stalled = false;
  bool soft = mo.kind == MK_DRIVE || mo.kind == MK_UNTIL;   // fw 2.4.7: the set's start kick (set C)
  left  = ctlStep(ctlL, mo.tgtL, rlSpeed, rlTicks(), now, dt, stalled, soft);
  right = ctlStep(ctlR, mo.tgtR, rrSpeed, rrTicks(), now, dt, stalled, soft);
  if (stalled) {
    Out.printf("[%lu] %s %u: STALL, a commanded wheel moved under %d ticks in %d ms or ran under %.0f%% of target "
               "for %d ms (RL %.0f of %d, RR %.0f of %d mm/s)\n", (unsigned long)now, kindNames[mo.kind], mo.seq,
               STALL_MIN_TICKS, STALL_MS, STALL_SLOW_FRAC * 100, STALL_SLOW_MS, rlSpeed, mo.tgtL, rrSpeed, mo.tgtR);
    finish(now, "STALL");
    brakeFor(now);
    left = right = 0;
  }
}

// fw 2.4.6: every REMOTE threshold (hard, scaled, DOCK) gets the set's extra mm (WHEEL_T0_EXTRA_*: C 9, A and B 0), so
// each set stops with the same gap at its front tyres; the scaled one also carries the set's slide (wheelStopMm).
void motionTier0(uint16_t &hardMm, uint16_t &scaledMm) {
  bool dock = mo.active && mo.dock;
  hardMm = (dock ? DOCK_HARD_STOP_MM : HARD_STOP_MM) + wheelTier0ExtraMm();
  float fwd = tier0SpeedMmS(max(rlSpeed, rrSpeed));    // uncalibrated wheel set: as if faster (wheels.h)
  if (mo.active && !mo.settling) fwd = max(fwd, (float)max(mo.tgtL, mo.tgtR));
  scaledMm = dock ? hardMm : tier0ScaledMm(fwd, hardMm);
}

void motionAfterDrive(uint32_t now, Tier0 t0, uint16_t hardMm, uint16_t scaledMm) {
  if (t0 == T0_OK || !mo.active || mo.settling) return;
  finish(now, "TIER0", t0, minFiltered < hardMm ? hardMm : scaledMm);
  brakeFor(now);
}
