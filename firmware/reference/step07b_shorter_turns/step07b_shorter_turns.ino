/*
  V2 Phase 1 - Step 07b: step 07 with shorter escalation turns (for side by side comparison with step 07)

  ONLY the turn-ending rule changed from step 07. Everything else (decisions, loop breaker, side guard,
  speeds, DRIVE log) is identical, so a log from 07 and a log from 07b differ only by this rule.
    - Step 07 ended a turn when turned >= minimum AND center clear >= 1000 mm, cap = minimum + 120 degrees.
      That made 150-230 degree turns out of a 90 degree base angle.
    - Step 07b relaxes the clear requirement as the turn goes on: TURN_CLEAR_START_MM (800) at the minimum
      angle, falling linearly to TURN_CLEAR_END_MM (500) after TURN_RELAX_DEG (45) more degrees. The cap is
      minimum + TURN_EXTRA_MAX_DEG (70). The 45 degree floor on the minimum is unchanged.
    - Timed mode (no yaw calibration) still uses the old fixed 1000 mm rule.
    - The ESC turn complete line now prints need=<mm>, the clear distance that was required at that angle.

  --- Step 07 header follows ---
  V2 Phase 1 - Step 07: local-only obstacle avoidance with encoders (Jev removed)

  Built from step 06 after the local-only road test. What changed:
    1. Jev is gone: no Jev task, no TLS, no API key, no ArduinoJson, no keepalive traffic. WiFi stays for
       the live log (nc robotcar.local 23), wireless upload and flash logs. Every escalation is decided locally.
    2. Heading-aware loop detection. The car integrates its heading from the encoders. A scene only counts as
       "seen before" when the distances match AND the car is facing roughly the same way (SCENE_HEADING_TOL_DEG).
       In step 06 every flat wall at 40 cm looked identical, so the loop breaker fired constantly and
       forced 200-300 degree turn-arounds (11 of 17 escalations in the road test).
    3. Gentler loop breaker. Many escalations in a short time (thrash) now only flips the direction. A real
       repeat of the same scene (twice) still forces a turn-around, but toward the roomier side, not at random,
       and the turn-around minimum angle is lower (the sensor rule ends the turn once the path is open anyway).
    4. Side guard. Before a turn the car checks the outer columns on the side it is about to swing toward.
       If something is within SIDE_TURN_MIN_MM there and the other side is clearer, it turns the other way.
    5. Speeds: BASE_SPEED 230, MIN_SPEED_SCALE 0.85 (from the road test).
    6. The z auto-calibration was removed (it failed on the real car, see the project issues log). Calibrate with
       k, count full turns against a mark, k again, then a<degrees> (for example a720). The saved value carries over
       from step 06; no need to calibrate again.

  Tier 0 (reflex stop inside driveMotors) and Tier 1 (zone steering) are unchanged.

  Diagnostics added after the first carpet test (no change to driving): a DRIVE line once per second while the
  car is moving, showing the share of time spent in each state, front wheel speeds (ticks/s, forward = positive),
  yaw rate and heading. See DRIVE_LOG_MS. Use it to tell steering wobble from motor drift on a given floor.

  ---- Step 06 notes that still apply ----
  Escalation maneuver: reverse first only when something is inside the back-off distance (or the action is
  reverse_then_*), then pivot until at least a minimum angle has been turned AND the center is clear to
  TURN_CLEAR_MM (caps on angle and time), then drive forward FORWARD_COMMIT_MS before steering can turn back.
  Turn angles come from the front encoders once calibrated; until then turns are timed.
  Logging: Out.print copies text into a RAM ring; a separate task sends it to USB, one WiFi (telnet) client
  and rotating flash files. Commands: d dump, l list, x erase. Wireless upload: Tools > Port > robotcar.
  WiFi name and password are read from jev_secrets.h (WIFI_SSID, WIFI_PASS, OTA_PASSWORD; copy jev_secrets.h.example). The API key
  line in that file is no longer used and can be deleted.
*/
#include "DFRobot_MatrixLidar.h"
#include <WiFi.h>
#include <Preferences.h>     // saves the yaw calibration on the board
#include <ArduinoOTA.h>      // wireless uploads
#include <LittleFS.h>        // rotating log files on the board
#include <time.h>
#include "jev_secrets.h"     // WIFI_SSID, WIFI_PASS, OTA_PASSWORD. The API key in it is no longer used
#ifndef OTA_PASSWORD
#error "OTA_PASSWORD is not defined: add  #define OTA_PASSWORD \"your own password\"  to jev_secrets.h (copy jev_secrets.h.example). There is no default."
#endif

// ---------------- Tunables (unchanged from step 04 unless noted) ----------------
#define TOF_ADDR            0x33
#define IGNORE_BOTTOM_ROWS  1
#define SWAP_LR             false
#define ZERO_MEANS_FAR      true

#define HARD_STOP_MM        150
#define BACKOFF_EXIT_MM     220
#define PIVOT_MM            300
#define PIVOT_EXIT_MM       400
#define SLOW_ZONE_MM        500
#define CLEAR_MM            800
#define TIE_DELTA_MM        100

#define BASE_SPEED          230
#define MIN_SPEED_SCALE     0.85f
#define PIVOT_SPEED         190
#define REVERSE_SPEED       180
#define WHEEL_MIN_SPEED     165
#define MAX_BACKOFF_MS      600
#define STEER_GAIN          1.0f

#define CONTROL_PERIOD_MS   20
#define STALE_FRAME_MS      250
#define PRINT_MODE_DEFAULT  1
#define EVENT_MIN_GAP_MS    150
#define PRINT_COLS          false

#define DRY_RUN             false

// ---------------- Escalation triggers and timers (from the wiring plan, now local-only) ----------------
#define FLIP_LIMIT          3      // steer-direction changes...
#define FLIP_WINDOW_MS      3000   // ...within this window -> oscillation trigger
#define BOX_CLEAR_MM        400    // left, center, and right all under this -> boxed-in trigger
#define STOP_LIMIT          2      // Tier 0 hard stops...
#define STOP_WINDOW_MS      10000  // ...within this window -> repeated-stops trigger
#define TRIGGER_DEBOUNCE_MS 300    // a trigger condition must hold this long before firing
#define WIFI_POWER_SAVE_OFF 1      // 1 = keep the WiFi radio awake (default ESP32 power save adds latency)
#define COMMIT_SHORT_MS     800    // timed-mode turn lengths (used until the yaw calibration exists)
#define COMMIT_MEDIUM_MS    1500
#define COMMIT_LONG_MS      2500
#define COOLDOWN_MS         2000   // no new escalation right after one ends, except boxed-in
#define REVERSE_PHASE_MS    400    // blind-reverse portion of reverse_then_* actions

// ---------------- Step 06 / 07 tunables ----------------
#define TURN_CLEAR_MM       1000   // an escalation turn ends once the center is clear to this distance...
#define TURN_MAX_MS         4500   // ...or after this long, whatever happens
#define TURN_FALLBACK_EXTRA_MS 1500 // timed mode (no yaw calibration): extra time allowed beyond the commit time
#define FORWARD_COMMIT_MS   1200   // drive straight after the turn before Tier 1 can steer again
#define MAX_REVERSE_MS      800    // cap on blind reverse (no rear sensor)
#define BACK_NUDGE_BUDGET_MS 800   // total reverse nudges allowed during one turn when something gets too close
#define LOOP_WINDOW_MS      45000  // scenes seen again within this window count as a loop
#define THRASH_COUNT        5      // this many escalations inside the window flips the direction (step 07: no longer forces a turn-around)
#define RANDOM_TIE_MM       150    // sides within this of each other are a genuine tie, pick at random
#define ENC_MIN_TICKS_ALIVE 5      // fewer ticks than this after 1 s of turning means the encoders are not counting
#define CAL_MAX_MS          20000  // calibration spin stops itself after this long
#define CAL_MIN_TICKS       20     // calibration rejects a spin where a wheel produced fewer ticks than this
// Step 07
#define SCENE_HEADING_TOL_DEG 60.0f // same scene needs the car to face within this many degrees of the earlier visit
#define SIDE_TURN_MIN_MM    250    // outer columns on the side we would swing toward closer than this: turn the other way
#define TURN_AROUND_BASE_DEG 140.0f // was 170 in step 06
// Step 07b
#define TURN_CLEAR_START_MM 800    // center clear needed once the minimum angle is reached
#define TURN_CLEAR_END_MM   500    // ...falling to this after TURN_RELAX_DEG more degrees
#define TURN_RELAX_DEG      45.0f
#define TURN_EXTRA_MAX_DEG  70.0f  // cap = minimum + this (step 07: 120)
#define DRIVE_LOG_MS        1000   // once-per-second DRIVE diagnostics line while moving. 0 = off

// ---------------- Step 06b tunables: logging and wireless ----------------
#define NET_HOSTNAME        "robotcar"  // nc robotcar.local 23   and the network port name in the Arduino IDE
#define NET_LOG_PORT        23
#define LOG_RING_BYTES      8192    // RAM buffer between loop() and the log task; text is dropped (and counted) if it ever fills
#define LOG_TO_FLASH        1
#define LOG_FILE_BYTES      49152   // start a new log file after this many bytes
#define LOG_FILES           8       // keep at most this many files (oldest deleted first)
#define LOG_KEEP_HOURS      6       // delete files created longer ago than this (needs the clock from the internet)
#define LOG_MAX_FLASH_FRACTION 0.8f // never let logs plus a new file take more than this share of the flash partition
#define LOG_STAGE_BYTES     6144    // text waits in RAM and is written to flash in batches
#define LOG_FLUSH_IDLE_MS   1500    // write a batch once the car has been stopped this long...
#define LOG_FLUSH_MAX_MS    120000  // ...or after this long even while driving (a flash write can stall the CPU briefly)
#define LOG_EXPIRE_CHECK_MS 60000

// ---------------- Pins (wiring plan section 04) ----------------
#define L_IN1 25
#define L_IN2 26
#define R_IN1 27
#define R_IN2 14
#define PWM_FREQ 20000
#define PWM_BITS 8
#define R_SIDE_INVERTED     1

#define FAR_MM 4000

// Front-wheel encoders (wiring plan section 04). Same ISR pattern as the step 03 bench sketch.
#define ENC_LF_A 34
#define ENC_LF_B 35
#define ENC_RF_A 36
#define ENC_RF_B 39
volatile int32_t lfCount = 0, rfCount = 0;
// (the interrupt handlers lfA_isr / rfA_isr are defined below the types, see "Encoder interrupts")

// ---------------- Types ----------------
// These MUST stay above the first function in the file. The Arduino IDE auto-generates
// a prototype for every function and puts them all at the top, so any function that
// takes one of these types in its signature fails to compile if the type is defined
// further down ("'State' was not declared in this scope").
enum State { FORWARD, STEER_LEFT, STEER_RIGHT, PIVOT_LEFT, PIVOT_RIGHT,
             BACK_OFF, STUCK, TIER0_VETO, STALE_STOP, ESCALATING, PAUSED };
enum EscPhase { ESC_REVERSE, ESC_TURN, ESC_FORWARD };
struct EscMem {            // one remembered escalation, for loop detection
  uint32_t t;
  uint8_t  l, c, r;        // left / center / right clearance in 200 mm buckets
  int8_t   dir;            // -1 left, +1 right
  float    hdg;            // heading (degrees, from the encoders) when it started
  bool     hdgValid;
};

// ---------------- Encoder interrupts ----------------
// Kept below the types on purpose: this is the first function in the file, and the Arduino IDE
// puts its auto-generated prototypes right before the first function.
void IRAM_ATTR lfA_isr() { lfCount += digitalRead(ENC_LF_B) ? -1 : 1; }
void IRAM_ATTR rfA_isr() { rfCount += digitalRead(ENC_RF_B) ? -1 : 1; }

// ---------------- Log output ----------------
// Out.print/println/printf only copy text into a RAM ring buffer, so the control loop is never
// slowed by USB, WiFi or flash. logTask (below) empties the ring to all three.
portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t  logRing[LOG_RING_BYTES];
volatile uint32_t logHead = 0, logTail = 0;     // ever-increasing; position in the ring = value % size
volatile uint32_t logDropped = 0;

class LogOut : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *b, size_t n) override {
    portENTER_CRITICAL(&logMux);
    if (LOG_RING_BYTES - (logHead - logTail) >= n) {
      for (size_t i = 0; i < n; i++) logRing[(logHead + i) % LOG_RING_BYTES] = b[i];
      logHead += n;
    } else {
      logDropped += n;
    }
    portEXIT_CRITICAL(&logMux);
    return n;
  }
};
LogOut Out;

size_t logRead(uint8_t *dst, size_t maxN) {
  portENTER_CRITICAL(&logMux);
  size_t avail = logHead - logTail;
  size_t n = avail < maxN ? avail : maxN;
  for (size_t i = 0; i < n; i++) dst[i] = logRing[(logTail + i) % LOG_RING_BYTES];
  logTail += n;
  portEXIT_CRITICAL(&logMux);
  return n;
}

// ---------------- Sensor task -> control loop hand-off ----------------
DFRobot_MatrixLidar_I2C tof(TOF_ADDR);
portMUX_TYPE frameMux = portMUX_INITIALIZER_UNLOCKED;
uint16_t sharedBuf[64];
volatile uint32_t frameMs = 0;
volatile uint32_t frameSeq = 0;
volatile uint32_t readDurMs = 0;
volatile uint32_t readFails = 0;

void sensorTask(void *) {
  uint16_t local[64];
  for (;;) {
    uint32_t t0 = millis();
    if (tof.getAllData(local) == 0) {
      uint32_t now = millis();
      portENTER_CRITICAL(&frameMux);
      memcpy(sharedBuf, local, sizeof(local));
      frameMs = now;
      readDurMs = now - t0;
      frameSeq++;
      portEXIT_CRITICAL(&frameMux);
    } else {
      readFails++;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ---------------- Perception (filtered grid) ----------------
uint16_t colMin[8];
uint16_t lastFrame[64];
uint16_t minFiltered = 0, leftClear = 0, centerClear = 0, rightClear = 0;
uint8_t  zeroCount = 0;

void processFrame(const uint16_t *buf) {
  memcpy(lastFrame, buf, sizeof(lastFrame));
  zeroCount = 0;
  for (uint8_t c = 0; c < 8; c++) colMin[c] = FAR_MM;

  for (uint8_t row = 0; row < 8 - IGNORE_BOTTOM_ROWS; row++) {
    for (uint8_t col = 0; col < 8; col++) {
      uint16_t v = buf[row * 8 + col];
      if (v == 0) { zeroCount++; v = ZERO_MEANS_FAR ? FAR_MM : 0; }
      if (v > FAR_MM) v = FAR_MM;
      uint8_t c = SWAP_LR ? (7 - col) : col;
      if (v < colMin[c]) colMin[c] = v;
    }
  }

  uint32_t lSum = 0, rSum = 0;
  centerClear = minFiltered = FAR_MM;
  for (uint8_t c = 0; c < 8; c++) {
    if (c <= 3) lSum += colMin[c]; else rSum += colMin[c];
    if (c >= 2 && c <= 5 && colMin[c] < centerClear) centerClear = colMin[c];
    if (colMin[c] < minFiltered) minFiltered = colMin[c];
  }
  leftClear  = lSum / 4;
  rightClear = rSum / 4;
}

// ---------------- States ----------------
const char *stateName[] = { "FORWARD", "STEER_L", "STEER_R", "PIVOT_L", "PIVOT_R",
                            "BACK_OFF", "STUCK", "TIER0_VETO", "STALE_STOP",
                            "ESCALATE", "PAUSED" };
State state = STALE_STOP;
int   lastPrintedState = -1;
int   cmdL = 0, cmdR = 0;
bool  tie = false;
uint32_t backoffStartMs = 0;
uint32_t frameAgeMs = 0;

// ---------------- Motor output ----------------
void setSide(uint8_t in1, uint8_t in2, int speed, bool brake) {
  if (DRY_RUN) return;
  speed = constrain(speed, -255, 255);
  if (brake)          { ledcWrite(in1, 255);    ledcWrite(in2, 255); }
  else if (speed > 0) { ledcWrite(in1, speed);  ledcWrite(in2, 0); }
  else if (speed < 0) { ledcWrite(in1, 0);      ledcWrite(in2, -speed); }
  else                { ledcWrite(in1, 0);      ledcWrite(in2, 0); }
}

// Tier 0 lives HERE. Every motor command -- Tier 1's or Tier 2's -- passes through it.
void driveMotors(int left, int right) {
  bool brake = false;
  if (frameAgeMs > STALE_FRAME_MS) {
    left = right = 0; brake = true; state = STALE_STOP;
  } else if (minFiltered < HARD_STOP_MM && (left > 0 || right > 0)) {
    left = right = 0; brake = true; state = TIER0_VETO;
  }
  cmdL = constrain(left, -255, 255);
  cmdR = constrain(right, -255, 255);
  setSide(L_IN1, L_IN2, cmdL, brake);
  setSide(R_IN1, R_IN2, R_SIDE_INVERTED ? -cmdR : cmdR, brake);
}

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

// ---------------- Helpers: yaw, heading, randomness, scene memory ----------------
Preferences prefs;
float  ticksPerDeg = 0;          // 0 = not calibrated yet (turns then use timed mode)
int8_t encSignL = 1, encSignR = 1;   // set by calibration: makes "wheel forward" count positive

// Yaw since the baselines, in degrees, positive = turned right. Skid-steer wheels slip, so
// ticksPerDeg is measured on the real floor (k and a commands) instead of calculated.
float yawDegSince(int32_t l0, int32_t r0) {
  if (ticksPerDeg <= 0) return 0;
  float fl = (float)(encSignL * (lfCount - l0));
  float fr = (float)(encSignR * (rfCount - r0));
  return ((fl - fr) * 0.5f) / ticksPerDeg;
}

// Heading since boot, degrees, positive = right. Drifts slowly (slip, arcs), which is fine for telling
// "facing the same way" from "facing somewhere else" over a 45 s window.
float headingDeg() { return yawDegSince(0, 0); }
bool  headingValid() { return ticksPerDeg > 0; }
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

bool wifiReady = false;

// ================== Logging, WiFi log server, OTA, flash files (all on the log task) ==================
WiFiServer logServer(NET_LOG_PORT);
WiFiClient logClient;
volatile bool otaBusy = false;                         // set during a wireless upload; loop() holds the motors
volatile bool dumpReq = false, listReq = false, clearReq = false;
uint8_t netIn[64]; volatile uint8_t netInHead = 0, netInTail = 0;   // bytes typed over WiFi -> loop()
bool netStarted = false, timeSynced = false, forceRotate = false;

struct LogFileInfo { char name[40]; uint32_t seq; uint32_t epoch; uint32_t size; };
LogFileInfo logFiles[24]; uint8_t logFileN = 0;        // sorted oldest first
bool     flashOk = false;
char     curName[40] = ""; uint32_t curSeq = 0, curSize = 0;
uint8_t  stage[LOG_STAGE_BYTES]; size_t stageLen = 0;
uint32_t lastFlushMs = 0, lastExpireMs = 0;

bool inAvail() { return Serial.available() || netInHead != netInTail; }
char inRead() {
  if (Serial.available()) return (char)Serial.read();
  char c = (char)netIn[netInTail]; netInTail = (netInTail + 1) % sizeof(netIn); return c;
}

void scanLogs() {
  logFileN = 0;
  File root = LittleFS.open("/");
  if (!root) return;
  File f = root.openNextFile();
  while (f && logFileN < 24) {
    const char *nm = f.name(); const char *base = strrchr(nm, '/'); base = base ? base + 1 : nm;
    unsigned long sq = 0, ep = 0;
    if (!f.isDirectory() && sscanf(base, "L%lu_%lu.txt", &sq, &ep) == 2) {
      LogFileInfo &i = logFiles[logFileN++];
      snprintf(i.name, sizeof(i.name), "/%s", base);
      i.seq = sq; i.epoch = ep; i.size = f.size();
    }
    f = root.openNextFile();
  }
  for (uint8_t a = 1; a < logFileN; a++)               // insertion sort by sequence number
    for (uint8_t b = a; b > 0 && logFiles[b].seq < logFiles[b - 1].seq; b--) { LogFileInfo t = logFiles[b]; logFiles[b] = logFiles[b - 1]; logFiles[b - 1] = t; }
}

void removeLogAt(uint8_t idx, const char *why) {
  Out.printf("LOGS: deleting %s (%s)\n", logFiles[idx].name, why);
  LittleFS.remove(logFiles[idx].name);
  for (uint8_t i = idx; i + 1 < logFileN; i++) logFiles[i] = logFiles[i + 1];
  logFileN--;
}

// Delete files older than LOG_KEEP_HOURS. Needs the clock; files created before the clock was set have no age.
void expireOldLogs() {
  if (!flashOk || !timeSynced) return;
  scanLogs();
  time_t now = time(nullptr);
  for (int i = (int)logFileN - 1; i >= 0; i--)
    if (logFiles[i].epoch > 0 && strcmp(logFiles[i].name, curName) != 0 && (now - (time_t)logFiles[i].epoch) > (time_t)LOG_KEEP_HOURS * 3600)
      removeLogAt(i, "older than LOG_KEEP_HOURS");
}

// Make room for one more file: age limit, file-count limit, flash-share limit. Oldest goes first.
void makeRoomForNewFile() {
  expireOldLogs();
  scanLogs();
  while (logFileN > 0 && (logFileN >= LOG_FILES ||
         (float)LittleFS.usedBytes() + LOG_FILE_BYTES > LOG_MAX_FLASH_FRACTION * (float)LittleFS.totalBytes()))
    removeLogAt(0, logFileN >= LOG_FILES ? "file count limit" : "flash space limit");
}

void openNewLogFile() {
  makeRoomForNewFile();
  uint32_t maxSeq = curSeq;
  for (uint8_t i = 0; i < logFileN; i++) if (logFiles[i].seq > maxSeq) maxSeq = logFiles[i].seq;
  curSeq = maxSeq + 1;
  uint32_t ep = timeSynced ? (uint32_t)time(nullptr) : 0;
  snprintf(curName, sizeof(curName), "/L%06lu_%010lu.txt", (unsigned long)curSeq, (unsigned long)ep);
  curSize = 0;
}

void flushStage() {
  if (stageLen == 0) return;
  if (!flashOk) { stageLen = 0; return; }
  if (curName[0] == '\0' || forceRotate || curSize + stageLen > LOG_FILE_BYTES) { openNewLogFile(); forceRotate = false; }
  File f = LittleFS.open(curName, FILE_APPEND);
  if (f) {
    size_t w = f.write(stage, stageLen);
    f.close();
    curSize += w;
    if (w < stageLen) { scanLogs(); if (logFileN > 1) removeLogAt(0, "flash full"); }   // out of space: drop the oldest
  }
  stageLen = 0; lastFlushMs = millis();
}

void stageAdd(const uint8_t *b, size_t n) {
  if (!flashOk) return;
  if (stageLen + n > LOG_STAGE_BYTES) flushStage();   // forced flush, may briefly stall the CPU
  memcpy(stage + stageLen, b, n); stageLen += n;
}

// Flash writes can stall the CPU for tens of ms, so they wait for the car to be stopped when they can.
void flashService(uint32_t now) {
  if (stageLen == 0) return;
  bool stopped = (cmdL == 0 && cmdR == 0);
  bool idleDue = stopped && (now - lastFlushMs > LOG_FLUSH_IDLE_MS);
  bool nearlyFull = stageLen > (LOG_STAGE_BYTES * 3) / 4;
  bool oldData = (now - lastFlushMs) > LOG_FLUSH_MAX_MS;
  if (idleDue || nearlyFull || oldData) flushStage();
}

void emitDirect(const uint8_t *b, size_t n) {          // straight to USB and WiFi, bypassing ring and flash
  Serial.write(b, n);
  if (logClient && logClient.connected()) logClient.write(b, n);
}

void doList() {
  scanLogs();
  Out.printf("LOGS: %u files | flash %lu of %lu bytes used | limits: %d files, %d h, %.0f%% of flash | clock %s | live text dropped so far: %lu\n",
             logFileN, (unsigned long)LittleFS.usedBytes(), (unsigned long)LittleFS.totalBytes(), LOG_FILES, LOG_KEEP_HOURS,
             LOG_MAX_FLASH_FRACTION * 100.0f, timeSynced ? "set" : "NOT set (age limit inactive)", (unsigned long)logDropped);
  for (uint8_t i = 0; i < logFileN; i++)
    Out.printf("  %s  %lu bytes  created %s\n", logFiles[i].name, (unsigned long)logFiles[i].size,
               logFiles[i].epoch ? "(epoch in name)" : "(clock was not set)");
}

void doDump() {
  flushStage();
  scanLogs();
  char hdr[80];
  uint8_t buf[256];
  for (uint8_t i = 0; i < logFileN; i++) {
    int hn = snprintf(hdr, sizeof(hdr), "\n---- %s (%lu bytes) ----\n", logFiles[i].name, (unsigned long)logFiles[i].size);
    emitDirect((const uint8_t *)hdr, hn);
    File f = LittleFS.open(logFiles[i].name, FILE_READ);
    if (!f) continue;
    size_t n;
    while ((n = f.read(buf, sizeof(buf))) > 0) { emitDirect(buf, n); vTaskDelay(1); }
    f.close();
  }
  const char *end = "\n---- end of stored logs ----\n";
  emitDirect((const uint8_t *)end, strlen(end));
}

void doClear() {
  scanLogs();
  while (logFileN > 0) removeLogAt(0, "erase command");
  curName[0] = '\0'; stageLen = 0;
  Out.println("LOGS: all stored logs erased");
}

void netService() {
  bool up = (WiFi.status() == WL_CONNECTED);
  wifiReady = up;
  if (!up) return;
  if (!netStarted) {
    logServer.begin();
    logServer.setNoDelay(true);
    ArduinoOTA.setHostname(NET_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { otaBusy = true; Out.println("OTA upload starting, motors held"); });
    ArduinoOTA.onEnd([]() { Out.println("OTA upload done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t e) { otaBusy = false; Out.printf("OTA error %d\n", (int)e); });
    ArduinoOTA.begin();
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    netStarted = true;
    Out.printf("NET: log server %s port %d | OTA host %s.local | commands work over this connection\n",
               WiFi.localIP().toString().c_str(), NET_LOG_PORT, NET_HOSTNAME);
  }
  ArduinoOTA.handle();

  WiFiClient nc = logServer.accept();                  // a new connection replaces the old one
  if (nc) {
    logClient.stop(); logClient = nc; logClient.setNoDelay(true);
    Out.println("NET: log client connected. Type h for the command list");
  }
  if (logClient && logClient.connected()) {
    static uint8_t skip = 0;
    while (logClient.available()) {
      int ch = logClient.read();
      if (ch < 0) break;
      if (skip) { skip--; continue; }
      if (ch == 0xFF) { skip = 2; continue; }          // telnet option negotiation: ignore
      uint8_t nh = (netInHead + 1) % sizeof(netIn);
      if (nh != netInTail) { netIn[netInHead] = (uint8_t)ch; netInHead = nh; }
    }
  }
  if (!timeSynced && time(nullptr) > 1700000000) {
    timeSynced = true; forceRotate = true;             // next flash write starts a file whose name carries the real time
    Out.printf("TIME: clock set (epoch %lu) at uptime %lu ms\n", (unsigned long)time(nullptr), (unsigned long)millis());
  }
}

void logTask(void *) {
  if (LOG_TO_FLASH) {
    flashOk = LittleFS.begin(true);                    // true = format the partition if it has never been used
    if (flashOk) {
      scanLogs();
      for (uint8_t i = 0; i < logFileN; i++) if (logFiles[i].seq > curSeq) curSeq = logFiles[i].seq;
      Out.printf("LOGS: flash ready, %u stored files, %lu of %lu bytes used\n", logFileN,
                 (unsigned long)LittleFS.usedBytes(), (unsigned long)LittleFS.totalBytes());
    } else {
      Out.println("LOGS: flash filesystem failed to start, no flash logging this run");
    }
  }
  uint8_t chunk[256];
  for (;;) {
    uint32_t now = millis();
    netService();
    if (dumpReq)  { dumpReq = false;  doDump(); }
    if (listReq)  { listReq = false;  doList(); }
    if (clearReq) { clearReq = false; doClear(); }
    if (logDropped) { uint32_t d = logDropped; logDropped = 0; Out.printf("[log: %lu bytes of text were dropped, buffer was full]\n", (unsigned long)d); }
    size_t n;
    while ((n = logRead(chunk, sizeof(chunk))) > 0) {
      Serial.write(chunk, n);
      if (logClient && logClient.connected()) logClient.write(chunk, n);
      stageAdd(chunk, n);
    }
    flashService(now);
    if (now - lastExpireMs > LOG_EXPIRE_CHECK_MS) { lastExpireMs = now; expireOldLogs(); }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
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
  Out.println("---- commands ----");
  Out.println(" s  snapshot: one status line + the filtered grid (Y7 side marked)");
  Out.println(" m  cycle print mode: quiet -> events -> stream");
  Out.println(" r  cycle stream rate: 250 / 1000 / 2000 ms");
  Out.println(" c  toggle column minimums on each line");
  Out.println(" e  encoder counts + yaw calibration status");
  Out.println(" p  pause / resume driving (sensor, WiFi and logging keep running)");
  Out.println(" k  calibration spin: starts spinning right in place; press k again to stop");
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

void saveCalibration(float tpd, int8_t sl, int8_t sr) {
  ticksPerDeg = tpd; encSignL = sl; encSignR = sr;
  prefs.putFloat("tpd", ticksPerDeg); prefs.putChar("sl", encSignL); prefs.putChar("sr", encSignR);
  Out.printf("Calibration saved: %.3f ticks per degree, signs L=%d R=%d. Turns now use the encoders.\n", ticksPerDeg, encSignL, encSignR);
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

void handleSerial() {
  static bool inA = false; static char num[12]; static uint8_t numLen = 0; static uint32_t lastNumMs = 0;
  // a<degrees> with no newline sent: accept it after 1.5 s of silence
  if (inA && numLen > 0 && millis() - lastNumMs > 1500) { num[numLen] = 0; calApply(atof(num)); inA = false; numLen = 0; }
  while (inAvail()) {
    char ch = inRead();
    if (inA) {
      if ((ch >= '0' && ch <= '9') || ch == '.') { if (numLen < sizeof(num) - 1) num[numLen++] = ch; lastNumMs = millis(); continue; }
      if (ch == '\n' || ch == '\r') { if (numLen > 0) { num[numLen] = 0; calApply(atof(num)); } inA = false; numLen = 0; continue; }
      inA = false; numLen = 0;   // anything else cancels, and is handled as a normal command below
    }
    switch (ch) {
      case 'p': case 'P':
        if (calActive) Out.println("Calibration running; it ends paused.");
        else setPaused(!paused, "p command");
        break;
      case 'a': case 'A': inA = true; numLen = 0; lastNumMs = millis(); break;
      case 'e': case 'E': printEncoders(); break;
      case 'd': case 'D': dumpReq = true; Out.println("dumping stored logs (oldest first)..."); break;
      case 'l': case 'L': listReq = true; break;
      case 'x': case 'X': clearReq = true; break;
      case 'k': case 'K':
        if (calActive) calStop("stopped by you");
        else { cancelEscalation(); calL0 = lfCount; calR0 = rfCount; calStartMs = millis(); calActive = true;
               Out.println("Calibration spin started (turning right). Mark the heading, count full turns, press k to stop. Needs 300+ mm of free space around the car."); }
        break;
      case 's': case 'S': printSnapshot(); break;
      case 'm': case 'M': printMode = (printMode + 1) % 3; Out.print("mode: "); Out.println(modeName[printMode]); break;
      case 'r': case 'R': streamRateIdx = (streamRateIdx + 1) % 3; Out.print("stream every "); Out.print(streamRates[streamRateIdx]); Out.println(" ms"); break;
      case 'c': case 'C': printCols = !printCols; Out.println(printCols ? "cols: on" : "cols: off"); break;
      case 'h': case 'H': case '?': printHelp(); break;
      default: break;
    }
  }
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

// ---------------- Setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(300);
  xTaskCreatePinnedToCore(logTask, "log", 10240, NULL, 1, NULL, 0);   // starts first so boot text is captured
  Out.println("Step 07b (shorter turns) LIVE + local-only escalation + heading-aware loop detection + WiFi log server + OTA");
  Out.printf("==== BOOT, reset reason %d ====\n", (int)esp_reset_reason());

  pinMode(ENC_LF_A, INPUT); pinMode(ENC_LF_B, INPUT);
  pinMode(ENC_RF_A, INPUT); pinMode(ENC_RF_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_LF_A), lfA_isr, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RF_A), rfA_isr, RISING);
  prefs.begin("car", false);
  ticksPerDeg = prefs.getFloat("tpd", 0);
  encSignL = prefs.getChar("sl", 1);
  encSignR = prefs.getChar("sr", 1);
  Out.println(ticksPerDeg > 0 ? "yaw calibration loaded (turns use encoders)" : "yaw NOT calibrated (turns use timed mode); use k, then a<degrees> to calibrate");

  ledcAttach(L_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(L_IN2, PWM_FREQ, PWM_BITS);
  ledcAttach(R_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(R_IN2, PWM_FREQ, PWM_BITS);
  setSide(L_IN1, L_IN2, 0, true);
  setSide(R_IN1, R_IN2, 0, true);

  while (tof.begin() != 0) { Out.println("begin error, retrying"); delay(500); }
  Out.println("begin success");
  while (tof.setRangingMode(eMatrix_8X8) != 0) { Out.println("init error, retrying"); delay(1000); }
  Out.println("init success (the library pauses ~5 s here)");

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(NET_HOSTNAME);
  WiFi.setSleep(!WIFI_POWER_SAVE_OFF);   // false = radio never sleeps between packets
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Out.print("connecting to WiFi");
  uint32_t wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 10000) { Out.print('.'); delay(300); }
  wifiReady = (WiFi.status() == WL_CONNECTED);
  if (wifiReady) Out.println("\nWiFi connected (logging and wireless upload only)");
  else           Out.println("\nWiFi NOT connected yet; it keeps retrying in the background. Driving does not depend on it");
  xTaskCreatePinnedToCore(sensorTask, "tof", 4096, NULL, 1, NULL, 0);
  printHelp();
}

void loop() {
  static uint32_t lastControl = 0, lastPrint = 0, lastSeq = 0;
  uint32_t now = millis();
  if (now - lastControl < CONTROL_PERIOD_MS) return;
  lastControl = now;

  uint16_t buf[64];
  uint32_t seq, fMs;
  portENTER_CRITICAL(&frameMux);
  seq = frameSeq; fMs = frameMs;
  if (seq != lastSeq) memcpy(buf, sharedBuf, sizeof(buf));
  portEXIT_CRITICAL(&frameMux);

  if (seq != lastSeq) { processFrame(buf); lastSeq = seq; }
  frameAgeMs = (fMs == 0) ? 0xFFFFFFFF : now - fMs;

  int left = 0, right = 0;
  if (otaBusy) {
    left = right = 0;                // wireless upload in progress: hold still
  } else if (calActive) {
    // calibration spin: bypasses Tier 1/2 but still goes through driveMotors (Tier 0 and stale-frame stop)
    if (millis() - calStartMs > CAL_MAX_MS) calStop("time limit");
    else { left = PIVOT_SPEED; right = -PIVOT_SPEED; state = ESCALATING; }
  } else if (paused) {
    left = right = 0; state = PAUSED;
  } else if (frameAgeMs <= STALE_FRAME_MS) {
    tier1Decide(left, right);        // Tier 1 always computes a fresh candidate first
    State rawState = state;          // capture it before Tier 2 might override `state`
    tier2Escalate(left, right, rawState); // may start or continue an escalation maneuver
  }
  driveMotors(left, right);          // Tier 0 inside, unconditionally, on whatever came out above

  handleSerial();
  driveLog(now);
  bool print = false;
  if (printMode == 1) print = ((int)state != lastPrintedState) && (now - lastPrint >= EVENT_MIN_GAP_MS);
  if (printMode == 2) print = (now - lastPrint >= streamRates[streamRateIdx]);
  if (print) { printStatus(); lastPrintedState = state; lastPrint = now; }
}
