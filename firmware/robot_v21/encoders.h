// Encoders and the saved yaw calibration.
// AUTO (step 07b) keeps its own names and math unchanged: lfCount / rfCount, encSignL / encSignR, yawDegSince,
// headingDeg. Those names are wrong (CLAUDE.md): "LF" (GPIO 34/35) is the rear right motor, "RF" (GPIO 36/39)
// the rear left. New code (stage 06a on) uses the real names below: RL and RR, forward counts up.
#pragma once
#include <Arduino.h>

extern volatile int32_t lfCount, rfCount;
extern float  ticksPerDeg;            // 0 = not calibrated yet (AUTO turns then use timed mode)
extern int8_t encSignL, encSignR;     // set by calibration

void encodersBegin();                 // interrupts, and the calibration saved in Preferences ("car": tpd, sl, sr)
void saveCalibration(float tpd, int8_t sl, int8_t sr);
float yawDegSince(int32_t l0, int32_t r0);    // degrees, positive = turned right; 0 if not calibrated
float headingDeg();
bool  headingValid();
float travelMmSince(int32_t l0, int32_t r0);  // forward mm (negative = backward), mean of both counters

// ---- Real names, forward positive (stage 06a) ----
// The forward sign of each counter comes from the saved calibration, which stage 05 confirmed wheels-up
// (VEL dist and deg signs): the calibration spin assumes the wrong labels, so it leaves both counters
// reading negative going forward, and ENC_FWD_SIGN undoes that. Without a saved calibration the signs
// are unknown: encSignsKnown() is false and VEL runs open loop, as in stage 05.
bool    encSignsKnown();
int32_t rlTicks();                    // rear left, forward positive
int32_t rrTicks();                    // rear right, forward positive
void    speedUpdate(uint32_t now);    // once per control cycle: refresh rlSpeed / rrSpeed
extern float rlSpeed, rrSpeed;        // measured wheel speed, mm/s, forward positive (0 if signs unknown)
