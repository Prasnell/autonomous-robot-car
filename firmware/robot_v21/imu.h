// IMU (stage 04): LSM6DSOX gyro on the ToF's I2C bus, read by its own task on core 0. Gives the gyro heading
// the pose uses when healthy (pose.cpp), and the boot I2C scan.
// Bus sharing: the IMU goes through the ESP32 I2C HAL, which locks the bus for each transaction (Wire uses the
// same lock underneath), and never through Wire's shared receive buffer, which the ToF library reads from.
// Each IMU read is one 2-byte transaction (register address, repeated start, the up axis only), about 0.5 ms
// at 100 kHz: that is the longest a ToF transaction can wait for it. The control loop (core 1) never touches
// the bus; it reads the IMU's results under a spinlock.
#pragma once
#include <Arduino.h>

enum ImuState : uint8_t {
  IMU_NONE = 0,   // not found (or IMU_ENABLE 0); tried again every IMU_RETRY_MS
  IMU_INIT,       // found, measuring the boot bias (needs the car still)
  IMU_OK,         // healthy: the gyro heading is valid
  IMU_BAD,        // was found, now failing (reads, config, mount); tried again every IMU_RETRY_MS
  IMU_PAUSED      // IMU POLL OFF: no IMU traffic on the bus (bench timing comparison with 2.1.3)
};
extern const char *imuStateNames[];

void i2cScan();                       // boot, before the ToF: prints every address that answers
const char *i2cFound();               // "0x33,0x6A", or "none"
void imuBegin();                      // boot, before the ToF task: find the chip, configure it, check the mounting
void imuTaskStart();                  // after tofTaskStart()

ImuState imuState();
const char *imuWhy();                 // reason for the latest state change (EVT 0 IMU why=)
bool   imuHealthy();                  // state OK
double imuYaw();                      // deg, unwrapped, counter-clockwise positive, since boot. Only changes matter
float  imuRate();                     // deg/s about the up axis, bias removed
float  imuBias();                     // deg/s
uint8_t imuAddr();                    // 0 until found
uint32_t imuFails();                  // failed reads since boot
uint32_t imuSaturated();              // samples at the end of the range since boot (heading lost on those)
void   imuPoll(bool on);              // IMU POLL ON / OFF
void   imuTakeStats(uint32_t &maxUs, uint32_t &n);   // longest read and read count since the last call
float  imuScale();                    // fw 2.4.3: the saved gyro scale factor (IMU SCALE), IMU_SCALE_DEFAULT if none
bool   imuSetScale(float s);          // IMU SCALE <f>: false (nothing saved) outside IMU_SCALE_MIN to IMU_SCALE_MAX
