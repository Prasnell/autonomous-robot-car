// fw 2.4.8: motor failsafe below the control loop. A hardware-timer interrupt on core 0 forces the four motor pins
// LOW (both drivers coast) when loop() on core 1 has not run for FAILSAFE_STALL_MS, and the task watchdog reboots
// the ESP32 when it has not run for LOOP_WDT_MS (forcing the pins LOW first). Neither depends on the loop, the
// PWM unit or the Pi. A reset leaves the motor inputs to the drivers' own pull-downs (R_IN2 is off GPIO 14 for this).
#pragma once
#include <Arduino.h>

void failsafeBegin();                  // end of setup(): starts the timer interrupt (on core 0) and the loop watchdog
void failsafeBeat();                   // every control cycle: the loop is alive (also feeds the task watchdog)
bool failsafeTripped();                // the interrupt forced the pins LOW: the loop must report it and recover
uint32_t failsafeStallMs();            // how long the loop had been silent when it tripped
void failsafeRecover();                // pins back on the PWM unit at 0, the interrupt armed again
uint32_t failsafeTrips();              // trips since boot
void failsafeForceOff();               // the four motor pins LOW at the register level; in IRAM, safe in any interrupt
