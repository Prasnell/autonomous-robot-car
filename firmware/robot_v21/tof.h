// ToF sensor task (core 0) and the filtered grid the control loop uses. Step 07b's code.
#pragma once
#include <Arduino.h>

extern uint16_t colMin[8];
extern uint16_t lastFrame[64];        // raw grid, no bottom-row filter
extern uint16_t minFiltered, leftClear, centerClear, rightClear;
extern uint8_t  zeroCount;
extern uint32_t frameAgeMs;           // 0xFFFFFFFF until the first frame
extern uint32_t frameCount;           // frames processed since boot (Tier 0 and UNTIL count frames in a row)
extern volatile uint32_t readFails;

void tofBegin();                      // blocks until the sensor answers, as step 07b does
void tofTaskStart();
void tofUpdate(uint32_t now);         // control loop: take a new frame if there is one, refresh frameAgeMs
uint16_t colRangeMin(uint8_t first, uint8_t last);
