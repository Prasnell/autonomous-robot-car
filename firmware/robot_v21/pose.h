// Pose (stage 06c/06e, gyro heading from stage 04): what POSE RESET / POSE SET change and ST reports.
// Home frame (docs/protocol.md): x forward from the start heading, y to the left, heading counter-clockwise positive.
// Distance always comes from the rear encoders. Heading changes come from the gyro while the IMU is healthy and
// IMU ON, from the encoders otherwise. Both headings are also kept on their own, in the same frame, for ST.
#pragma once
#include <Arduino.h>

extern float poseX, poseY, poseH;     // mm, mm, degrees in (-180, 180]: the pose in use
extern float encH, gyroH;             // degrees: the encoder heading and the gyro heading (ST he and hg)
extern bool  imuOn;                   // IMU ON / IMU OFF (boot: IMU_HEADING)
void poseUpdate();                    // once per control cycle, after speedUpdate()
void poseReset();                     // 0, 0, 0 (the home spot); both headings too
void poseSet(float x, float y, float h);
void gyroZero();                      // IMU ZERO: the gyro heading to 0. The pose does not move
bool poseUsesGyro();                  // the heading source of the latest cycle (ST hs)
