// AUTO mode: step 07b (firmware/reference/step07b_shorter_turns), unchanged logic and tunables.
// What moved: the ToF hand-off is in tof.cpp, motor output and Tier 0 in motors.cpp, encoders and the saved yaw
// calibration in encoders.cpp, logging and WiFi in netlog.cpp. The single-letter commands are now typed as lines
// (letter + Enter) and are read by commands.cpp, which calls autoConsole().
#include "auto_mode.h"
#include "config.h"
#include "netlog.h"
#include "tof.h"
#include "motors.h"
#include "encoders.h"

enum EscPhase { ESC_REVERSE, ESC_TURN, ESC_FORWARD };
struct EscMem {            // one remembered escalation, for loop detection
  uint32_t t;
  uint8_t  l, c, r;        // left / center / right clearance in 200 mm buckets
  int8_t   dir;            // -1 left, +1 right
  float    hdg;            // heading (degrees, from the encoders) when it started
  bool     hdgValid;
};

// ---------------- States ----------------
const char *stateName[] = { "FORWARD", "STEER_L", "STEER_R", "PIVOT_L", "PIVOT_R",
                            "BACK_OFF", "STUCK", "TIER0_VETO", "STALE_STOP",
                            "ESCALATE", "PAUSED", "IDLE", "REMOTE" };
State state = IDLE_ST;
int   lastPrintedState = -1;
bool  tie = false;
uint32_t backoffStartMs = 0;

// ---------------- Tier 1: avoidance decision (same as step 04) ----------------
void tier1Decide(int &left, int &right) {
  uint32_t now = millis();
  tie = (centerClear < SLOW_ZONE_MM) && (abs((int)leftClear - (int)rightClear) < TIE_DELTA_MM);

  bool tooClose = minFiltered < HARD_STOP_MM;
  bool stillBacking = (state == BACK_OFF) && (minFiltered < BACKOFF_EXIT_MM);

  if (state == STUCK && tooClose) { left = right = 0; return; }
  if (tooClose || stillBacking) {
    if (state != BACK_OFF) backoffStartMs = now;
    if (now - backoffStartMs <= MAX_BACKOFF_MS) { state = BACK_OFF; left = right = -REVERSE_SPEED; return; }
    if (tooClose) { state = STUCK; left = right = 0; return; }
    state = FORWARD;
  }
  if (state == STUCK) state = FORWARD;

  bool pivoting = (state == PIVOT_LEFT || state == PIVOT_RIGHT);
  if (centerClear < PIVOT_MM || (pivoting && centerClear < PIVOT_EXIT_MM)) {
    if (!pivoting) state = (rightClear > leftClear) ? PIVOT_RIGHT : PIVOT_LEFT;
    if (state == PIVOT_RIGHT) { left =  PIVOT_SPEED; right = -PIVOT_SPEED; }
    else                      { left = -PIVOT_SPEED; right =  PIVOT_SPEED; }
    return;
  }

  float speedScale = (float)((int)centerClear - PIVOT_MM) / (CLEAR_MM - PIVOT_MM);
  speedScale = constrain(speedScale, MIN_SPEED_SCALE, 1.0f);
  float speed = BASE_SPEED * speedScale;

  uint16_t nearestSide = min(leftClear, rightClear);
  float w = (float)(CLEAR_MM - (int)nearestSide) / (CLEAR_MM - SLOW_ZONE_MM);
  w = constrain(w, 0.0f, 1.0f);
  float turn = w * STEER_GAIN * ((float)rightClear - leftClear) / ((float)rightClear + leftClear);
  turn = constrain(turn, -1.0f, 1.0f);

  left  = (int)(speed * (1.0f + turn));
  right = (int)(speed * (1.0f - turn));
  if (left  > 0 && left  < WHEEL_MIN_SPEED) left  = WHEEL_MIN_SPEED;
  if (right > 0 && right < WHEEL_MIN_SPEED) right = WHEEL_MIN_SPEED;
  state = (turn > 0.1f) ? STEER_RIGHT : (turn < -0.1f) ? STEER_LEFT : FORWARD;
}

// ================== Escalation (local) ==================

// Oscillation + repeated-stop tracking (small fixed ring buffers of timestamps)
uint32_t flipTimes[8]; uint8_t flipHead = 0, flipN = 0;
uint32_t stopTimes[8]; uint8_t stopHead = 0, stopN = 0;
int lastLateralSign = 0;   // -1 left, +1 right, 0 none yet
uint32_t lastTurnMs = 0;

void recordFlipIfAny(State rawState, uint32_t now) {
  int sign = 0;
  if (rawState == STEER_LEFT || rawState == PIVOT_LEFT)  sign = -1;
  if (rawState == STEER_RIGHT || rawState == PIVOT_RIGHT) sign = 1;
  if (sign != 0) {
    if (lastLateralSign != 0 && sign != lastLateralSign) {
      flipTimes[flipHead] = now; flipHead = (flipHead + 1) % 8; if (flipN < 8) flipN++;
    }
    lastLateralSign = sign;
    lastTurnMs = now;
  }
}
uint8_t countWithin(uint32_t *buf, uint8_t n, uint32_t now, uint32_t windowMs) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < n; i++) if (now - buf[i] <= windowMs) c++;
  return c;
}
void recordHardStopIfAny(bool hardStopNow, uint32_t now) {
  static bool wasHardStop = false;
  if (hardStopNow && !wasHardStop) {
    stopTimes[stopHead] = now; stopHead = (stopHead + 1) % 8; if (stopN < 8) stopN++;
  }
  wasHardStop = hardStopNow;
}

float angleDiff(float a, float b) { return fabsf(remainderf(a - b, 360.0f)); }

float randf(float lo, float hi) { return lo + ((esp_random() % 10001) / 10000.0f) * (hi - lo); }

// Action names: type 0 = turn_*, 1 = reverse_then_*, 2 = turn_around_*;  dir -1 = left, +1 = right
int actionType(const char *a) {
  if (strncmp(a, "reverse_then", 12) == 0) return 1;
  if (strncmp(a, "turn_around", 11) == 0)  return 2;
  return 0;
}
void composeAction(char *out, int type, int dir) {
  const char *side = dir < 0 ? "left" : "right";
  if (type == 1)      sprintf(out, "reverse_then_%s", side);
  else if (type == 2) sprintf(out, "turn_around_%s", side);
  else                sprintf(out, "turn_%s", side);
}

// Memory of the last few escalations (coarse picture of the scene, heading, and which way we went)
EscMem  escMem[6]; uint8_t escMemHead = 0, escMemN = 0;
uint8_t bucket200(uint16_t v) { return (uint8_t)min((int)(v / 200), 20); }

void rememberScene(uint32_t now, int dir) {
  EscMem &m = escMem[escMemHead];
  m.t = now; m.l = bucket200(leftClear); m.c = bucket200(centerClear); m.r = bucket200(rightClear);
  m.dir = (int8_t)dir;
  m.hdgValid = headingValid(); m.hdg = headingDeg();
  escMemHead = (escMemHead + 1) % 6; if (escMemN < 6) escMemN++;
}

// How many earlier escalations (inside LOOP_WINDOW_MS) saw about the same scene? "Same" means the
// distances match AND, when the yaw calibration exists, the car faces about the same way.
// Also reports which way the newest similar one turned.
// Many escalations in a short time (thrash) count as one repeat even when the scenes differ.
uint8_t sceneRepeats(uint32_t now, int8_t *lastDir) {
  uint8_t l = bucket200(leftClear), c = bucket200(centerClear), r = bucket200(rightClear);
  bool hv = headingValid(); float h = headingDeg();
  uint8_t sim = 0, recent = 0; uint32_t newest = 0; *lastDir = 0;
  for (uint8_t i = 0; i < escMemN; i++) {
    const EscMem &m = escMem[i];
    if (now - m.t > LOOP_WINDOW_MS) continue;
    recent++;
    bool sameDist = abs((int)l - m.l) <= 1 && abs((int)c - m.c) <= 1 && abs((int)r - m.r) <= 1;
    bool sameWay  = !(hv && m.hdgValid) || angleDiff(h, m.hdg) <= SCENE_HEADING_TOL_DEG;
    if (sameDist && sameWay) {
      sim++;
      if (m.t >= newest) { newest = m.t; *lastDir = m.dir; }
    }
  }
  if (recent + 1 >= THRASH_COUNT && sim < 1) {
    sim = 1;
    // thrash: flip relative to the newest escalation, whatever scene it saw
    for (uint8_t i = 0; i < escMemN; i++) if (now - escMem[i].t <= LOOP_WINDOW_MS && escMem[i].t >= newest) { newest = escMem[i].t; *lastDir = escMem[i].dir; }
  }
  return sim;
}

// The roomier side by the outer columns; a genuine tie (within RANDOM_TIE_MM) is broken at random.
int roomierDir() {
  uint16_t leftFar  = max(colMin[0], colMin[1]);
  uint16_t rightFar = max(colMin[6], colMin[7]);
  if (abs((int)leftFar - (int)rightFar) < RANDOM_TIE_MM) return (esp_random() & 1) ? 1 : -1;
  return (rightFar > leftFar) ? 1 : -1;
}

// Override the chosen maneuver when this scene keeps coming back.
//   repeats == 1: if it is the same direction as last time, go the other way.
//   repeats >= 2: turn around, toward the roomier side (random if it is a tie).
void applyLoopBreaker(char *action, char *commit, uint8_t repeats, int8_t lastDir) {
  if (repeats == 0) return;
  int type = actionType(action);
  int dir = strstr(action, "left") ? -1 : 1;
  char before[24]; strcpy(before, action);
  if (repeats == 1) {
    if (dir == lastDir) dir = -dir;
  } else {
    type = 2; dir = roomierDir(); strcpy(commit, "long");
  }
  composeAction(action, type, dir);
  if (strcmp(before, action) != 0)
    Out.printf("[%lu] LOOP breaker: scene repeats=%u, %s -> %s\n", (unsigned long)millis(), repeats, before, action);
}

// Side guard: a pivot swings the front corners sideways, toward the side we turn to. If the outer columns
// on that side are close and the other side is clearer, turn the other way.
void applySideGuard(char *action, int type) {
  int dir = strstr(action, "left") ? -1 : 1;
  uint16_t toward = (dir > 0) ? min(colMin[6], colMin[7]) : min(colMin[0], colMin[1]);
  uint16_t other  = (dir > 0) ? min(colMin[0], colMin[1]) : min(colMin[6], colMin[7]);
  if (toward < SIDE_TURN_MIN_MM && other > toward) {
    char before[24]; strcpy(before, action);
    composeAction(action, type, -dir);
    Out.printf("[%lu] SIDE guard: %u mm on the %s side, %s -> %s\n", (unsigned long)millis(), toward, dir > 0 ? "right" : "left", before, action);
  }
}

// Minimum and maximum turn angle for this maneuver, with random jitter.
void pickAngles(int type, const char *commit, uint8_t repeats, float &minDeg, float &maxDeg) {
  float base = !strcmp(commit, "short") ? 60.0f : !strcmp(commit, "long") ? 130.0f : 90.0f;
  if (type == 2) base = TURN_AROUND_BASE_DEG;
  base *= randf(0.75f, 1.25f);
  if (repeats == 1) base += 30.0f;
  minDeg = constrain(base, 45.0f, 200.0f);
  maxDeg = min(minDeg + TURN_EXTRA_MAX_DEG, 300.0f);
}

// Local decision: roomier side by the outer columns (random on a tie), reverse first if something is
// already inside the back-off distance or all three zones are tight.
void localDecision(char *actionOut, char *commitOut) {
  int dir = roomierDir();
  bool boxed = (leftClear < BOX_CLEAR_MM) && (centerClear < BOX_CLEAR_MM) && (rightClear < BOX_CLEAR_MM);
  int type = (minFiltered < BACKOFF_EXIT_MM || boxed) ? 1 : 0;   // a pivot this close would be vetoed anyway
  composeAction(actionOut, type, dir);
  strcpy(commitOut, "medium");
}

uint32_t commitMsFor(const char *commit) {
  if (!strcmp(commit, "short")) return COMMIT_SHORT_MS;
  if (!strcmp(commit, "long"))  return COMMIT_LONG_MS;
  return COMMIT_MEDIUM_MS;
}

// Escalation runtime state
bool     escActive = false;
char     escAction[24] = "";
EscPhase escPhase = ESC_TURN;
int      escDir = 1;                  // -1 left, +1 right
uint32_t escRevUntil = 0, escRevMaxUntil = 0, escFwdUntil = 0;
uint32_t escTurnStartMs = 0, escLastTick = 0, escPivotMs = 0, escMinMs = 0, escMaxMs = 0;
float    escMinDeg = 0, escMaxDeg = 0, escTurned = 0;
int32_t  escL0 = 0, escR0 = 0;
bool     escUseYaw = false, escNudging = false;
uint32_t escBackBudgetMs = 0;
uint8_t  escRepeats = 0;
uint8_t  pendingRepeats = 0; int8_t pendingLastDir = 0;   // computed when the trigger fires, used when the maneuver starts
uint32_t cooldownUntil = 0;
uint32_t triggerSinceMs = 0;
char     triggerReason[24] = "";

bool isLeftAction(const char *a) { return strstr(a, "left") != NULL; }

void beginTurnPhase(uint32_t now) {
  escPhase = ESC_TURN;
  escTurnStartMs = now; escPivotMs = 0; escTurned = 0;
  escL0 = lfCount; escR0 = rfCount;
  escBackBudgetMs = BACK_NUDGE_BUDGET_MS; escNudging = false;
}

void startEscalation(const char *actionIn, const char *commitIn, uint32_t now) {
  char action[24], commit[8];
  strncpy(action, actionIn, sizeof(action) - 1); action[sizeof(action) - 1] = '\0';
  strncpy(commit, commitIn, sizeof(commit) - 1); commit[sizeof(commit) - 1] = '\0';
  applyLoopBreaker(action, commit, pendingRepeats, pendingLastDir);
  applySideGuard(action, actionType(action));
  int type = actionType(action);
  escDir = isLeftAction(action) ? -1 : 1;
  escRepeats = pendingRepeats;
  rememberScene(now, escDir);
  strcpy(escAction, action);

  pickAngles(type, commit, escRepeats, escMinDeg, escMaxDeg);
  uint32_t baseMs = commitMsFor(commit);                  // timed mode: used when there is no yaw calibration
  if (type == 2 && baseMs < 2000) baseMs = 2000;
  escMinMs = (uint32_t)(baseMs * randf(0.75f, 1.25f) * (escRepeats == 1 ? 1.3f : 1.0f));
  escMaxMs = min(escMinMs + (uint32_t)TURN_FALLBACK_EXTRA_MS, (uint32_t)TURN_MAX_MS);
  escUseYaw = ticksPerDeg > 0;
  escLastTick = now;

  // Something inside the back-off distance: a pivot would be vetoed by Tier 0, so back out first.
  bool revFirst = (type == 1) || (minFiltered < BACKOFF_EXIT_MM);
  if (revFirst) {
    escPhase = ESC_REVERSE;
    escRevUntil = now + (type == 1 ? REVERSE_PHASE_MS : 0);
    escRevMaxUntil = now + MAX_REVERSE_MS;
  } else {
    beginTurnPhase(now);
  }
  if (escUseYaw) Out.printf("[%lu] ESC start: %s/%s | repeats=%u | turn %.0f-%.0f deg (encoders) | reverse_first=%d | hdg=%.0f\n",
                               (unsigned long)now, action, commit, escRepeats, escMinDeg, escMaxDeg, (int)revFirst, headingDeg());
  else           Out.printf("[%lu] ESC start: %s/%s | repeats=%u | turn %lu-%lu ms (TIMED, not calibrated) | reverse_first=%d\n",
                               (unsigned long)now, action, commit, escRepeats, (unsigned long)escMinMs, (unsigned long)escMaxMs, (int)revFirst);
  escActive = true;
  state = ESCALATING;
}

void finishEscalation(const char *outcome, const char *why, uint32_t now) {
  char turnedTxt[16];
  if (escUseYaw) snprintf(turnedTxt, sizeof(turnedTxt), "%.0f deg", escTurned); else strcpy(turnedTxt, "timed");
  Out.printf("[%lu] ESC done: %s -> %s | turned=%s | end=%s | scene_repeats=%u\n",
                (unsigned long)now, escAction, outcome, turnedTxt, why, escRepeats);
  escActive = false;
  cooldownUntil = now + COOLDOWN_MS;
}

// detect a trigger condition from this cycle's fresh (pre-override) Tier 1 read
bool detectTrigger(State rawState, uint32_t now, char *reasonOut) {
  bool boxedIn = (leftClear < BOX_CLEAR_MM) && (centerClear < BOX_CLEAR_MM) && (rightClear < BOX_CLEAR_MM);
  bool oscillating = countWithin(flipTimes, flipN, now, FLIP_WINDOW_MS) >= FLIP_LIMIT;
  bool repeatedStops = countWithin(stopTimes, stopN, now, STOP_WINDOW_MS) >= STOP_LIMIT;

  bool cooling = now < cooldownUntil;
  if (boxedIn)             { strcpy(reasonOut, "boxed_in"); return true; }               // bypasses cooldown
  if (cooling)              return false;
  if (tie)                  { strcpy(reasonOut, "tie"); return true; }
  if (oscillating)           { strcpy(reasonOut, "oscillation"); return true; }
  if (repeatedStops)         { strcpy(reasonOut, "repeated_stops"); return true; }
  return false;
}

void tier2Escalate(int &left, int &right, State rawState) {
  uint32_t now = millis();
  bool hardStopNow = minFiltered < HARD_STOP_MM;
  recordHardStopIfAny(hardStopNow, now);
  recordFlipIfAny(rawState, now);

  // 1. Already escalating: reverse (if needed) -> turn until open -> drive forward.
  if (escActive) {
    uint32_t dt = now - escLastTick; escLastTick = now;
    if (dt > 100) dt = 100;

    if (escPhase == ESC_REVERSE) {
      bool timeDone = now >= escRevUntil;
      bool clearDone = minFiltered >= BACKOFF_EXIT_MM;
      if ((timeDone && clearDone) || now >= escRevMaxUntil) beginTurnPhase(now);
      else { left = right = -REVERSE_SPEED; state = ESCALATING; return; }
    }

    if (escPhase == ESC_TURN) {
      uint32_t elapsed = now - escTurnStartMs;
      if (escUseYaw) {
        escTurned = escDir * yawDegSince(escL0, escR0);
        // encoders silent after a second of real pivoting: they are not counting, fall back to timed mode
        if (escPivotMs >= 1000 && abs(lfCount - escL0) < ENC_MIN_TICKS_ALIVE && abs(rfCount - escR0) < ENC_MIN_TICKS_ALIVE) {
          escUseYaw = false;
          Out.printf("[%lu] ESC: encoders not counting, switching to timed turn\n", (unsigned long)now);
        }
      }
      bool minDone = escUseYaw ? (escTurned >= escMinDeg) : (escPivotMs >= escMinMs);
      bool maxHit  = (elapsed >= TURN_MAX_MS) || (escUseYaw ? (escTurned >= escMaxDeg) : (escPivotMs >= escMaxMs));
      uint16_t needClear = TURN_CLEAR_MM;                       // timed mode keeps the old fixed rule
      if (escUseYaw) {
        float over = constrain((escTurned - escMinDeg) / TURN_RELAX_DEG, 0.0f, 1.0f);
        needClear = (uint16_t)(TURN_CLEAR_START_MM - over * (TURN_CLEAR_START_MM - TURN_CLEAR_END_MM));
      }
      bool open    = centerClear >= needClear;
      if ((minDone && open) || (maxHit && centerClear >= PIVOT_EXIT_MM)) {
        escPhase = ESC_FORWARD; escFwdUntil = now + FORWARD_COMMIT_MS;
        if (escUseYaw) Out.printf("[%lu] ESC turn complete: %.0f deg, center=%u mm, need=%u mm\n", (unsigned long)now, escTurned, centerClear, needClear);
        else           Out.printf("[%lu] ESC turn complete: %lu ms pivoting, center=%u mm\n", (unsigned long)now, (unsigned long)escPivotMs, centerClear);
      } else if (maxHit) {
        finishEscalation("no_clear", "turn_cap", now);
        return;
      } else {
        // A pivot has one wheel going forward, so Tier 0 would veto it. When something comes
        // inside the hard-stop distance, nudge backwards (limited budget) instead of sitting braked.
        if (hardStopNow) escNudging = true;
        if (escNudging && minFiltered >= BACKOFF_EXIT_MM) escNudging = false;
        if (escNudging) {
          if (escBackBudgetMs <= dt) { finishEscalation("hard_stop", "no_room_to_turn", now); return; }
          escBackBudgetMs -= dt;
          left = right = -REVERSE_SPEED; state = ESCALATING;
          return;
        }
        escPivotMs += dt;
        int l = (escDir > 0) ? PIVOT_SPEED : -PIVOT_SPEED;   // right turn = left wheel forward
        left = l; right = -l; state = ESCALATING;
        return;
      }
    }

    // ESC_FORWARD: Tier 1's own steering drives (it already steers away from walls), but normal
    // escalation triggers stay off until this window ends, so it cannot turn straight back.
    bool blocked = hardStopNow || rawState == PIVOT_LEFT || rawState == PIVOT_RIGHT || rawState == BACK_OFF || rawState == STUCK;
    if (blocked)                    finishEscalation("blocked_ahead", "forward_blocked", now);
    else if (now >= escFwdUntil)    finishEscalation("cleared", "ok", now);
    else                            state = ESCALATING;   // keep Tier 1's left/right
    return;
  }

  // 2. Not escalating: check for a new trigger.
  char reason[24];
  if (detectTrigger(rawState, now, reason)) {
    if (strcmp(reason, triggerReason) != 0) { strcpy(triggerReason, reason); triggerSinceMs = now; }
    if (now - triggerSinceMs >= TRIGGER_DEBOUNCE_MS) {
      pendingRepeats = sceneRepeats(now, &pendingLastDir);
      triggerReason[0] = '\0';
      char action[24], commit[8];
      localDecision(action, commit);
      if (headingValid())
        Out.printf("[%lu] LOCAL decision: trigger=%s L=%u C=%u R=%u -> %s/%s | repeats=%u | hdg=%.0f\n", (unsigned long)now, reason,
                      leftClear, centerClear, rightClear, action, commit, pendingRepeats, headingDeg());
      else
        Out.printf("[%lu] LOCAL decision: trigger=%s L=%u C=%u R=%u -> %s/%s | repeats=%u\n", (unsigned long)now, reason,
                      leftClear, centerClear, rightClear, action, commit, pendingRepeats);
      startEscalation(action, commit, now);
      left = right = 0;   // this cycle still holds; the maneuver starts next cycle
      return;
    }
  } else {
    triggerReason[0] = '\0';
  }
  // no trigger: leave Tier 1's left/right/state alone
}

// ---------------- Serial output ----------------
uint8_t  printMode = PRINT_MODE_DEFAULT;
bool     printCols = PRINT_COLS;
const uint16_t streamRates[] = { 250, 1000, 2000 };
uint8_t  streamRateIdx = 1;
const char *modeName[] = { "QUIET (snapshots only)", "EVENTS (state changes)", "STREAM" };

void printStatus();

void printHelp() {
  Out.println("---- protocol commands (docs/protocol.md), any port, end with Enter ----");
  Out.println(" <seq> MODE REMOTE|AUTO|IDLE    <seq> STOP    <seq> BRAKE    <seq> STATUS    <seq> GRID");
  Out.println(" <seq> VEL <left_mm_s> <right_mm_s> <ms>   REMOTE only, speed controlled per side (stage 06a)");
  Out.println(" <seq> IMU ON|OFF|ZERO    <seq> IMU POLL ON|OFF   gyro heading on / off, zero it, bench: stop IMU reads");
  Out.println(" <seq> WHEELS A|B    <seq> WHEELS CAL A|B <ticks_per_mm>   wheel set on the car / save its measured ticks/mm");
  Out.println(" <seq> WHEELS YAW A|B <ticks_per_deg>   save a set's yaw calibration (TURN and ARC need it)");
  Out.println(" HB   heartbeat (counts only from the Pi UART unless BENCH_HB_ANY_PORT is 1)");
  Out.println("---- console commands (USB and WiFi), letter + Enter ----");
  Out.println(" s  snapshot: one status line + the filtered grid (Y7 side marked)");
  Out.println(" m  cycle print mode: quiet -> events -> stream");
  Out.println(" r  cycle stream rate: 250 / 1000 / 2000 ms");
  Out.println(" c  toggle column minimums on each line");
  Out.println(" e  encoder counts + yaw calibration status");
  Out.println(" p  AUTO only: pause / resume driving (sensor, WiFi and logging keep running)");
  Out.println(" k  AUTO only: calibration spin: starts spinning right in place; k again to stop");
  Out.println(" a<deg>+Enter  after a k spin, tell the car how far it really turned, e.g. a720");
  Out.println(" d  dump the log files stored on the board (oldest first)");
  Out.println(" l  list stored log files, flash use, limits, clock status");
  Out.println(" x  erase all stored log files");
  Out.println(" h  this help");
  Out.print(" now: "); Out.print(modeName[printMode]);
  Out.print(", stream every "); Out.print(streamRates[streamRateIdx]); Out.println(" ms");
}

void printSnapshot() {
  Out.println("==== snapshot ====");
  printStatus();
  for (uint8_t row = 0; row < 8; row++) {
    char line[80];
    int n = snprintf(line, sizeof(line), "  Y%u:", row);
    for (uint8_t col = 0; col < 8; col++) {
      uint8_t src = SWAP_LR ? (7 - col) : col;
      n += snprintf(line + n, sizeof(line) - n, " %4u", lastFrame[row * 8 + src]);
    }
    if (row >= 8 - IGNORE_BOTTOM_ROWS) snprintf(line + n, sizeof(line) - n, "   (ignored)");
    Out.println(line);
  }
  Out.println("       <- car's left          car's right ->");
}

// ---- p: pause / resume driving ----
bool paused = false;
void cancelEscalation() { escActive = false; triggerReason[0] = '\0'; }
void setPaused(bool on, const char *why) {
  if (on) cancelEscalation();
  paused = on;
  Out.printf("%s (%s)%s\n", on ? "PAUSED, motors stopped" : "DRIVING", why, on ? ". Type p + Enter to drive." : "");
}

// ---- yaw calibration: spin right with k, stop with k, then tell the car the true angle with a<deg> ----
bool     calActive = false;
bool     calHaveData = false;
uint32_t calStartMs = 0;
int32_t  calL0 = 0, calR0 = 0, calRawL = 0, calRawR = 0;

void calStop(const char *why) {
  calActive = false;
  if (!paused) setPaused(true, "after calibration spin");
  calRawL = lfCount - calL0; calRawR = rfCount - calR0;
  calHaveData = true;
  Out.printf("Calibration spin stopped (%s). Raw encoder ticks: left=%ld right=%ld\n", why, (long)calRawL, (long)calRawR);
  Out.println("Now type a<degrees> and Enter, e.g. a720 if it made exactly 2 full turns.");
}


void calApply(float deg) {
  if (!calHaveData)                      { Out.println("No spin recorded. Press k, let it spin, press k again first."); return; }
  if (deg < 30)                          { Out.println("Angle too small (need at least 30 degrees). Not saved."); return; }
  if (labs(calRawL) < CAL_MIN_TICKS || labs(calRawR) < CAL_MIN_TICKS) {
    Out.printf("A wheel gave almost no ticks (left=%ld right=%ld). Check encoder wiring. Not saved.\n", (long)calRawL, (long)calRawR);
    return;
  }
  saveCalibration(((float)labs(calRawL) + (float)labs(calRawR)) * 0.5f / deg,
                  (calRawL >= 0) ? 1 : -1, (calRawR <= 0) ? 1 : -1);
  escMemN = 0; escMemHead = 0;   // headings from the old calibration are not comparable
  float ratio = (float)labs(calRawL) / (float)labs(calRawR);
  Out.printf("left/right tick ratio %.2f\n", ratio);
  if (ratio < 0.6f || ratio > 1.67f) Out.println("Warning: the two wheels counted very differently. One encoder may be wrong.");
}

// ---- DRIVE diagnostics: one line per second while the car is moving ----
// fwd/steer/pivot/esc = share of the control cycles in that state. A car that holds a straight line shows a high
// fwd share and wheel speeds L and R that match; drift on a floor shows as unequal wheel speeds with fwd high.
// yaw = turn rate from the encoders (positive = turning right), needs the yaw calibration.
void driveLog(uint32_t now) {
  if (DRIVE_LOG_MS <= 0) return;
  static uint32_t lastMs = 0; static int32_t l0 = 0, r0 = 0; static float h0 = 0;
  static uint16_t nAll = 0, nFwd = 0, nSteer = 0, nPivot = 0, nEsc = 0; static bool moved = false;
  nAll++;
  switch (state) {
    case FORWARD: nFwd++; break;
    case STEER_LEFT: case STEER_RIGHT: nSteer++; break;
    case PIVOT_LEFT: case PIVOT_RIGHT: nPivot++; break;
    case ESCALATING: nEsc++; break;
    default: break;
  }
  if (cmdL != 0 || cmdR != 0) moved = true;
  if (lastMs == 0) { lastMs = now; l0 = lfCount; r0 = rfCount; h0 = headingDeg(); nAll = nFwd = nSteer = nPivot = nEsc = 0; return; }
  if (now - lastMs < (uint32_t)DRIVE_LOG_MS) return;
  float dt = (now - lastMs) / 1000.0f;
  if (moved && nAll > 0) {
    float wl = (float)(encSignL * (lfCount - l0)) / dt;
    float wr = (float)(encSignR * (rfCount - r0)) / dt;
    char yawTxt[24];
    if (headingValid()) snprintf(yawTxt, sizeof(yawTxt), "%.1f deg/s hdg=%.0f", (headingDeg() - h0) / dt, headingDeg());
    else                snprintf(yawTxt, sizeof(yawTxt), "n/a (not calibrated)");
    Out.printf("DRIVE %lu | fwd=%u%% steer=%u%% pivot=%u%% esc=%u%% | wheel ticks/s L=%.0f R=%.0f | yaw=%s | cmd L=%d R=%d C=%u\n",
               (unsigned long)now, 100u * nFwd / nAll, 100u * nSteer / nAll, 100u * nPivot / nAll, 100u * nEsc / nAll,
               wl, wr, yawTxt, cmdL, cmdR, centerClear);
  }
  lastMs = now; l0 = lfCount; r0 = rfCount; h0 = headingDeg();
  nAll = nFwd = nSteer = nPivot = nEsc = 0; moved = false;
}

void printEncoders() {
  Out.printf("encoders: LF=%ld RF=%ld | ", (long)lfCount, (long)rfCount);
  if (ticksPerDeg > 0) Out.printf("calibrated: %.3f ticks/deg, signs L=%d R=%d (turns use encoders)\n", ticksPerDeg, encSignL, encSignR);
  else                 Out.println("NOT calibrated (turns use timed mode). Use k, count full turns, k again, then a<degrees> (for example a720).");
}

void printStatus() {
  char line[220];
  snprintf(line, sizeof(line),
           "%7lu %-10s L=%4u C=%4u R=%4u min=%4u | cmd L=%4d R=%4d | age=%3lums fails=%lu%s%s",
           (unsigned long)millis(), stateName[state], leftClear, centerClear, rightClear, minFiltered,
           cmdL, cmdR, (unsigned long)frameAgeMs, (unsigned long)readFails,
           tie ? "  TIE" : "", escActive ? (String("  esc=") + escAction).c_str() : "");
  Out.println(line);
  if (printCols) {
    Out.print("        cols:");
    for (uint8_t c = 0; c < 8; c++) { Out.print(' '); Out.print(colMin[c]); }
    Out.println();
  }
}

// ================== V2.1 glue ==================

void autoEnter() {
  cancelEscalation(); calActive = false; paused = false;
  Out.println("AUTO: step 07b driving. p + Enter pauses, any STOP or BRAKE pauses too");
}

void autoLeave() {
  if (calActive) calStop("mode change");
  cancelEscalation();
}

// Step 07b's loop() body, minus the parts that now live elsewhere (OTA hold, Tier 0, serial, printing).
void autoStep(int &left, int &right) {
  left = right = 0;
  if (calActive) {
    // calibration spin: bypasses Tier 1/2 but still goes through driveMotors (Tier 0 and stale-frame stop)
    if (millis() - calStartMs > CAL_MAX_MS) calStop("time limit");
    else { left = PIVOT_SPEED; right = -PIVOT_SPEED; state = ESCALATING; }
  } else if (paused) {
    state = PAUSED;
  } else if (frameAgeMs <= STALE_FRAME_MS) {
    tier1Decide(left, right);        // Tier 1 always computes a fresh candidate first
    State rawState = state;          // capture it before Tier 2 might override `state`
    tier2Escalate(left, right, rawState); // may start or continue an escalation maneuver
  }
}

void autoStopCmd(const char *why) {
  if (calActive) calStop(why);
  else if (!paused) setPaused(true, why);
}

void autoPrintService(uint32_t now) {
  static uint32_t lastPrint = 0;
  driveLog(now);
  bool print = false;
  if (printMode == 1) print = ((int)state != lastPrintedState) && (now - lastPrint >= EVENT_MIN_GAP_MS);
  if (printMode == 2) print = (now - lastPrint >= streamRates[streamRateIdx]);
  if (print) { printStatus(); lastPrintedState = state; lastPrint = now; }
}

// Step 07b's handleSerial(), one command per line. p and k only in AUTO (they drive the car).
bool autoConsole(const char *line, bool inAuto) {
  char ch = line[0];
  if (ch == 'a' || ch == 'A') {
    const char *num = line + 1;
    if (*num == '\0') { Out.println("Type a<degrees> and Enter, e.g. a720"); return true; }
    if (strspn(num, " 0123456789.") != strlen(num)) return false;
    calApply(atof(num));
    return true;
  }
  if (line[1] != '\0') return false;
  switch (ch) {
    case 'p': case 'P':
      if (!inAuto) Out.println("p works in AUTO only. Type <seq> MODE AUTO first.");
      else if (calActive) Out.println("Calibration running; it ends paused.");
      else setPaused(!paused, "p command");
      break;
    case 'e': case 'E': printEncoders(); break;
    case 'd': case 'D': dumpReq = true; Out.println("dumping stored logs (oldest first)..."); break;
    case 'l': case 'L': listReq = true; break;
    case 'x': case 'X': clearReq = true; break;
    case 'k': case 'K':
      if (calActive) calStop("stopped by you");
      else if (!inAuto) Out.println("k works in AUTO only. Type <seq> MODE AUTO first.");
      else { cancelEscalation(); calL0 = lfCount; calR0 = rfCount; calStartMs = millis(); calActive = true;
             Out.println("Calibration spin started (turning right). Mark the heading, count full turns, k again to stop. Needs 300+ mm of free space around the car."); }
      break;
    case 's': case 'S': printSnapshot(); break;
    case 'm': case 'M': printMode = (printMode + 1) % 3; Out.print("mode: "); Out.println(modeName[printMode]); break;
    case 'r': case 'R': streamRateIdx = (streamRateIdx + 1) % 3; Out.print("stream every "); Out.print(streamRates[streamRateIdx]); Out.println(" ms"); break;
    case 'c': case 'C': printCols = !printCols; Out.println(printCols ? "cols: on" : "cols: off"); break;
    case 'h': case 'H': case '?': printHelp(); break;
    default: return false;
  }
  return true;
}
