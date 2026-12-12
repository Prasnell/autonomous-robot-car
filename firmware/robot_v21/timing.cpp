#include "timing.h"
#include "config.h"
#include "imu.h"

struct Acc { uint32_t n; uint64_t sum; uint32_t max; };
static Acc body = {}, age = {}, rd = {};
static uint32_t gapMax = 0, frameGapMax = 0, windowStart = 0;
static TimingReport last = {};

static void add(Acc &a, uint32_t v) { a.n++; a.sum += v; if (v > a.max) a.max = v; }
static uint32_t meanOf(const Acc &a) { return a.n ? (uint32_t)(a.sum / a.n) : 0; }

void timingTofAge(uint32_t ageMs) { if (ageMs != 0xFFFFFFFF) add(age, ageMs); }

void timingTofFrame(uint32_t readMs, uint32_t intervalMs) {
  add(rd, readMs);
  if (intervalMs > frameGapMax) frameGapMax = intervalMs;
}

void timingCycle(uint32_t now, uint32_t bodyUs, uint32_t gapMs) {
  if (windowStart == 0) { windowStart = now; return; }       // the first cycle has no gap to measure
  add(body, bodyUs);
  if (gapMs > gapMax) gapMax = gapMs;
  if (now - windowStart < TIMING_WINDOW_MS) return;
  last.lpm = meanOf(body); last.lpx = body.max; last.lgx = gapMax;
  last.tam = meanOf(age);  last.tax = age.max;
  last.trm = meanOf(rd);   last.trx = rd.max;  last.tfx = frameGapMax;
  imuTakeStats(last.irx, last.irn);
  last.full = true;
  body = age = rd = Acc{};
  gapMax = frameGapMax = 0;
  windowStart = now;
}

const TimingReport &timingLast() { return last; }
