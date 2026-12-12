// The motion command in flight (stages 06a, 06c, 6d), on the control loop, core 1: VEL, DRIVE, TURN, ARC, UNTIL.
// One at a time: starting one cancels the one before. Each ends with exactly one EVT (docs/protocol.md):
// DONE, CANCELLED, TIER0, STALL or TIMEOUT. DRIVE, TURN, ARC and UNTIL brake near the end, then settle for
// SETTLE_MS so EVT DONE includes the coast. VEL ends at once, as in stage 05.
// fw 2.4.0: a command that starts while the IMU is healthy and IMU ON takes its heading from the gyro: TURN and ARC
// end on the gyro angle (capped on wheel travel, EVT TIMEOUT), DRIVE and UNTIL hold the start heading. If the gyro
// goes mid-move the command finishes on the encoders from the gyro's last heading (EVT hs=lost). Distance, Tier 0,
// STOP, BRAKE, the backward cap and the watchdog are unchanged.
#pragma once
#include <Arduino.h>
#include "motors.h"

enum MotionKind : uint8_t { MK_VEL = 0, MK_DRIVE, MK_TURN, MK_ARC, MK_UNTIL };
enum Preset : int8_t { P_NONE = -1, P_CREEP = 0, P_SLOW, P_MED, P_FAST };

extern const char *presetNames[];     // creep, slow, med, fast
int8_t presetParse(const char *s);    // P_NONE if unknown (case-insensitive)
int    presetSpeed(int8_t p);         // mm/s

struct MotionReq {
  MotionKind kind;
  uint16_t seq;
  uint8_t  port;                      // the EVT goes back where the command came from
  int8_t   preset;                    // P_NONE for VEL
  bool     dock;                      // DOCK ON was armed for this command: Tier 0 at DOCK_HARD_STOP_MM
  long     a, b, c;                   // VEL: left, right, ms. DRIVE: mm. TURN: deg. ARC: radius, deg. UNTIL: center, max
};

void motionStart(uint32_t now, const MotionReq &r);   // cancels the one in flight first
void motionCancel(uint32_t now);      // EVT CANCELLED (or DONE if it was only settling). No-op if none
bool motionActive();
uint16_t motionSeq();                 // 0 if none
int8_t motionPreset();                // P_NONE if none or VEL
bool motionDock();                    // the command in flight runs with the DOCK threshold
int motionITermL();                   // fw 2.4.5: speed control integral term, PWM (ST il / ir; 0 when idle)
int motionITermR();
bool motionGyroReady();               // fw 2.4.0: the IMU is healthy and IMU ON, so a new command uses the gyro heading
uint32_t motionTimeoutMs(const MotionReq &r);   // DRIVE, TURN, ARC, UNTIL; 0 for VEL

void motionStep(uint32_t now, int &left, int &right);  // REMOTE: per-side PWM request before Tier 0
void motionTier0(uint16_t &hardMm, uint16_t &scaledMm);  // REMOTE: Tier 0 thresholds for this cycle
void motionAfterDrive(uint32_t now, Tier0 t0, uint16_t hardMm, uint16_t scaledMm);   // ends the command Tier 0 stopped

void brakeFor(uint32_t now, uint32_t ms = BRAKE_HOLD_MS);
bool brakeHeld(uint32_t now);         // active brake requested (BRAKE, end of a command, Tier 0, watchdog, mode change)
void brakeRelease(uint32_t now);      // STOP: coast instead
