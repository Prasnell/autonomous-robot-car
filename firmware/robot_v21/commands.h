// Protocol v1 (docs/protocol.md) on the control loop, core 1: modes, command parser, heartbeat watchdog,
// STOP, BRAKE, DOCK, POSE, IMU, STATUS, GRID, TOF stream. The motion commands themselves run in motion.cpp.
#pragma once
#include <Arduino.h>
#include "motors.h"

enum Mode : uint8_t { MODE_IDLE = 0, MODE_REMOTE, MODE_AUTO };
extern Mode mode;

void commandsBegin();                 // boot: IDLE, HELLO to the Pi
void commandsInput(uint32_t now);     // every received line since the last cycle
void commandsWatchdog(uint32_t now);  // REMOTE: heartbeat lost -> stop, EVT 0 WATCHDOG, IDLE
void commandsFailsafe(uint32_t now);  // fw 2.4.8: after a failsafe trip: pins back, EVT 0 FAILSAFE, IDLE
// REMOTE and IDLE: motor request before Tier 0, and the Tier 0 thresholds for this cycle (stage 6d)
void remoteStep(uint32_t now, int &left, int &right, uint16_t &hardMm, uint16_t &scaledMm);
void commandsAfterDrive(uint32_t now, Tier0 t0, uint16_t hardMm, uint16_t scaledMm);  // ends a command Tier 0 stopped
void tofStream(uint32_t now);         // REMOTE: TOF line to the Pi
void imuEvents(uint32_t now);         // stage 04: EVT 0 IMU when the IMU state changes
void sendLine(uint8_t port, const char *fmt, ...);   // one protocol line to one port; Pi lines also go to the log
