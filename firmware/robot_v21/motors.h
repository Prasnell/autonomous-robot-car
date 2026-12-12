// Motor output. Tier 0 lives in driveMotors: every motor write in every mode passes through it.
#pragma once
#include <Arduino.h>
#include "config.h"

enum Tier0 : uint8_t { T0_OK = 0, T0_STALE, T0_NEAR };

extern int cmdL, cmdR;                // PWM actually written this cycle (logical sign: + = forward)

void motorsBegin();                  // fw 2.4.8: first in setup(): all four inputs LOW (coast), then the PWM at 0
void motorsReattach();               // fw 2.4.8: the pins back on the PWM unit, at 0, after a failsafe trip
// Tier 0 inside: a stale ToF frame brakes everything; an obstacle brakes any command with a wheel going forward:
// under hardMm on one frame, or under scaledMm on TIER0_CONFIRM_FRAMES frames in a row (stage 6d; scaledMm equal
// to hardMm turns that off). Returns which one fired, if any. brake = active brake instead of a PWM command.
Tier0 driveMotors(int left, int right, bool brake, uint16_t hardMm = HARD_STOP_MM, uint16_t scaledMm = HARD_STOP_MM);
uint16_t tier0ScaledMm(float fwdMmS, uint16_t hardMm); // hardMm + the stop distance (wheelStopMm) + latency travel
float coastMm(float mmS);             // stage 02 coast after brake at this speed
int velToPwm(int mmS);                // open loop (stage 05): signed mm/s -> signed PWM from the stage 02 table
float tablePwm(float mmS);            // the stage 02 table alone: PWM magnitude for |mm/s|, no minimum (feedforward)
