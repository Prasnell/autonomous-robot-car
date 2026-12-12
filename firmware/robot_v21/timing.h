// Loop time, ToF data age and I2C read times (stage 04), over TIMING_WINDOW_MS windows. ST reports the last full
// window, so 2.1.3's bus (IMU POLL OFF) and 2.2.0's (IMU POLL ON) can be compared on the same firmware.
// Control loop only (core 1); the IMU task's read times come in through imuTakeStats().
#pragma once
#include <Arduino.h>

struct TimingReport {
  uint32_t lpm, lpx;   // loop body (sensors, commands, Tier 0, motors, pose): mean and max, us
  uint32_t lgx;        // longest gap between two control cycles, ms (20 when on time)
  uint32_t tam, tax;   // ToF frame age seen by the control loop each cycle (what Tier 0 and the stale check use), ms
  uint32_t trm, trx;   // ToF frame read (getAllData, its polls included): mean and max, ms
  uint32_t tfx;        // longest gap between two ToF frames, ms
  uint32_t irx, irn;   // IMU: longest read, us, and reads in the window (200 Hz: 1000 in 5 s)
  bool     full;       // a whole window has been measured
};

void timingCycle(uint32_t now, uint32_t bodyUs, uint32_t gapMs);  // once per control cycle, after the body
void timingTofAge(uint32_t ageMs);                                // once per control cycle
void timingTofFrame(uint32_t readMs, uint32_t intervalMs);         // each new ToF frame
const TimingReport &timingLast();
