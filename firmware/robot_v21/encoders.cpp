#include "encoders.h"
#include "config.h"
#include "netlog.h"
#include "wheels.h"
#include <Preferences.h>

volatile int32_t lfCount = 0, rfCount = 0;
static volatile uint32_t lfEdgeUs = 0, rfEdgeUs = 0;   // time of the latest counted edge (stage 06a speed estimate)
static portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;
void IRAM_ATTR lfA_isr() { lfCount += digitalRead(ENC_LF_B) ? -1 : 1; lfEdgeUs = micros(); }
void IRAM_ATTR rfA_isr() { rfCount += digitalRead(ENC_RF_B) ? -1 : 1; rfEdgeUs = micros(); }

static Preferences prefs;
float  ticksPerDeg = 0;
int8_t encSignL = 1, encSignR = 1;

void encodersBegin() {
  pinMode(ENC_LF_A, INPUT); pinMode(ENC_LF_B, INPUT);
  pinMode(ENC_RF_A, INPUT); pinMode(ENC_RF_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_LF_A), lfA_isr, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RF_A), rfA_isr, RISING);
  prefs.begin("car", false);
  ticksPerDeg = prefs.getFloat("tpd", 0);
  encSignL = prefs.getChar("sl", 1);
  encSignR = prefs.getChar("sr", 1);
  if (ticksPerDeg > 0) Out.printf("yaw calibration loaded: %.3f ticks/deg, signs L=%d R=%d (turns use encoders)\n", ticksPerDeg, encSignL, encSignR);
  else Out.println("yaw NOT calibrated (turns use timed mode); in AUTO use k, then a<degrees> to calibrate");
}

void saveCalibration(float tpd, int8_t sl, int8_t sr) {
  ticksPerDeg = tpd; encSignL = sl; encSignR = sr;
  prefs.putFloat("tpd", ticksPerDeg); prefs.putChar("sl", encSignL); prefs.putChar("sr", encSignR);
  Out.printf("Calibration saved: %.3f ticks per degree, signs L=%d R=%d. Turns now use the encoders.\n", ticksPerDeg, encSignL, encSignR);
}

// Yaw since the baselines, in degrees, positive = turned right. Skid-steer wheels slip, so
// ticksPerDeg is measured on the real floor (k and a commands) instead of calculated.
float yawDegSince(int32_t l0, int32_t r0) {
  if (ticksPerDeg <= 0) return 0;
  float fl = (float)(encSignL * (lfCount - l0));
  float fr = (float)(encSignR * (rfCount - r0));
  return ((fl - fr) * 0.5f) / ticksPerDeg;
}

// Heading since boot, degrees, positive = right. Drifts slowly (slip, arcs).
float headingDeg() { return yawDegSince(0, 0); }
bool  headingValid() { return ticksPerDeg > 0; }

// Reporting only (VEL's EVT dist). Uses the saved signs, so check the sign wheels-up: forward VEL must give dist > 0.
float travelMmSince(int32_t l0, int32_t r0) {
  float fl = (float)(encSignL * (lfCount - l0));
  float fr = (float)(encSignR * (rfCount - r0));
  return ENC_FWD_SIGN * (fl + fr) * 0.5f / ticksPerMm();
}

// ---------------- Real names and wheel speed (stage 06a) ----------------
// RL is step 07b's "RF" counter (GPIO 36/39), RR is its "LF" counter (GPIO 34/35).
bool encSignsKnown() { return ticksPerDeg > 0; }
static int8_t rlSign() { return ENC_FWD_SIGN * encSignR; }
static int8_t rrSign() { return ENC_FWD_SIGN * encSignL; }
int32_t rlTicks() { return rlSign() * rfCount; }
int32_t rrTicks() { return rrSign() * lfCount; }

float rlSpeed = 0, rrSpeed = 0;

// Speed from edge timing: ticks counted between two snapshots SPEED_WINDOW_LOOPS cycles apart, divided by
// the time between the last edge before each snapshot. At creep (about 300 ticks/s) a 20 ms cycle holds
// only about 6 ticks, so counting ticks per cycle would be 15% noisy; timing the edges over about 80 ms
// is both smoother and less delayed than a longer counting window. A cycle whose tick count jumps by more
// than ENC_GLITCH_TICKS against the cycle before is electrical noise at motor start (stage 02 saw 10 to 28
// ticks in 20 ms, then back): the estimate holds until that cycle has left the window.
struct SpeedEst {
  int32_t  cnt[SPEED_WINDOW_LOOPS + 1];
  uint32_t edge[SPEED_WINDOW_LOOPS + 1];
  uint8_t  head, filled, hold;
  int32_t  lastDelta;
  float    v;
};
static SpeedEst estL = {}, estR = {};

static float estimate(SpeedEst &e, int32_t c, uint32_t edgeUs, uint32_t nowUs) {
  const uint8_t N = SPEED_WINDOW_LOOPS + 1;
  uint8_t prev = (e.head + N - 1) % N;
  int32_t delta = e.filled ? c - e.cnt[prev] : 0;
  if (e.filled && abs(delta - e.lastDelta) > ENC_GLITCH_TICKS) e.hold = SPEED_WINDOW_LOOPS + 1;
  e.lastDelta = delta;
  e.cnt[e.head] = c; e.edge[e.head] = edgeUs;
  uint8_t oldest = (e.head + 1) % N;
  e.head = oldest;
  if (e.filled < N) { e.filled++; return e.v = 0; }
  if (e.hold) { e.hold--; return e.v; }
  int32_t ticks = c - e.cnt[oldest];
  uint32_t dtUs = edgeUs - e.edge[oldest];
  if (ticks != 0 && dtUs > 0) {
    e.v = ticks / ticksPerMm() * 1e6f / dtUs;
  } else {
    // No edge in the window: the wheel is at most one tick per (time since the last edge).
    uint32_t since = nowUs - edgeUs;
    if (since > SPEED_ZERO_MS * 1000UL) e.v = 0;
    else {
      float bound = 1e6f / ticksPerMm() / since;
      if (fabsf(e.v) > bound) e.v = e.v > 0 ? bound : -bound;
    }
  }
  return e.v;
}

void speedUpdate(uint32_t now) {
  (void)now;
  int32_t l, r; uint32_t le, re;
  portENTER_CRITICAL(&encMux);
  l = rfCount; r = lfCount; le = rfEdgeUs; re = lfEdgeUs;   // RL = "RF" counter, RR = "LF" counter
  portEXIT_CRITICAL(&encMux);
  uint32_t nowUs = micros();
  if (!encSignsKnown()) { rlSpeed = rrSpeed = 0; return; }
  rlSpeed = estimate(estL, rlSign() * l, le, nowUs);
  rrSpeed = estimate(estR, rrSign() * r, re, nowUs);
}
