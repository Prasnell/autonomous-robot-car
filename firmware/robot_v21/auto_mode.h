// AUTO mode: step 07b's obstacle avoidance, unchanged (Tier 1 zone steering, local escalation, loop breaker,
// side guard, shorter turns, yaw calibration spin, pause, DRIVE diagnostics line).
#pragma once
#include <Arduino.h>

// The two last states are new in V2.1 and only shown while not in AUTO.
enum State { FORWARD, STEER_LEFT, STEER_RIGHT, PIVOT_LEFT, PIVOT_RIGHT,
             BACK_OFF, STUCK, TIER0_VETO, STALE_STOP, ESCALATING, PAUSED, IDLE_ST, REMOTE_ST };
extern State state;

void autoEnter();                         // MODE AUTO: start driving (not paused)
void autoLeave();                         // leaving AUTO: end any escalation or calibration spin
void autoStep(int &left, int &right);     // one control cycle of step 07b (before Tier 0)
void autoStopCmd(const char *why);        // STOP / BRAKE in AUTO: pause, the mode stays AUTO
void autoPrintService(uint32_t now);      // event / stream status lines and the DRIVE line, every cycle, all modes
bool autoConsole(const char *line, bool inAuto);   // step 07b's single-letter commands as lines; false if unknown
void printHelp();
