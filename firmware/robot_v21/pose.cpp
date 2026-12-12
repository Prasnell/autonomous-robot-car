#include "pose.h"
#include "config.h"
#include "encoders.h"
#include "imu.h"
#include "wheels.h"

float poseX = 0, poseY = 0, poseH = 0;
float encH = 0, gyroH = 0;
bool  imuOn = IMU_HEADING;
static int32_t lastL = 0, lastR = 0;
static bool started = false;
static double lastYaw = 0;
static bool yawStarted = false;       // lastYaw is from a healthy cycle: the change since then is a real turn
static bool usedGyro = false;

// fw 2.4.8: bounded. The old while loops never ended on an infinite heading, or on one so large (about 1e10) that
// subtracting 360 no longer changed it, and that would hang loop(). fmodf is exact and always ends; a non-finite
// value keeps `keep` (the heading before this update).
static uint32_t nonFinite = 0;          // non-finite headings refused since boot
static float wrapDeg(float h, float keep = 0.0f) {
  if (!isfinite(h)) { nonFinite++; return isfinite(keep) ? keep : 0.0f; }
  h = fmodf(h, 360.0f);                 // (-360, 360)
  if (h > 180.0f) h -= 360.0f;
  else if (h <= -180.0f) h += 360.0f;
  return h;
}

// Midpoint integration: the distance of this cycle is laid along the heading halfway through the turn.
// Encoder heading: without a yaw calibration it cannot be measured, so it holds. Gyro heading: the change of the
// IMU's integrated yaw since the last cycle, only across two healthy cycles (an outage is not a turn).
// Switching source (IMU ON / OFF, the IMU going bad or coming back) never moves the pose: only changes are used.
void poseUpdate() {
  int32_t l = rlTicks(), r = rrTicks();
  bool healthy = imuHealthy();
  double yaw = healthy ? imuYaw() : 0;
  bool gyroOk = healthy && yawStarted;
  float dhGyro = gyroOk ? (float)(yaw - lastYaw) : 0.0f;
  lastYaw = yaw; yawStarted = healthy;
  if (!started) { lastL = l; lastR = r; started = true; return; }
  int32_t dL = l - lastL, dR = r - lastR;
  lastL = l; lastR = r;
  float ds = (dL + dR) * 0.5f / ticksPerMm();          // the active wheel set (fw 2.3.0)
  float dhEnc = ticksPerDeg > 0 ? (dR - dL) * 0.5f / ticksPerDegActive() : 0.0f;
  if (!isfinite(dhEnc))  { dhEnc = 0.0f;  nonFinite++; }   // fw 2.4.8: never let a bad step poison the pose
  if (!isfinite(dhGyro)) { dhGyro = 0.0f; nonFinite++; }
  if (!isfinite(ds))     { ds = 0.0f;     nonFinite++; }
  encH = wrapDeg(encH + dhEnc, encH);
  if (gyroOk) gyroH = wrapDeg(gyroH + dhGyro, gyroH);
  usedGyro = gyroOk && imuOn;
  float dh = usedGyro ? dhGyro : dhEnc;
  float mid = (poseH + dh * 0.5f) * DEG_TO_RAD;
  poseX += ds * cosf(mid);
  poseY += ds * sinf(mid);
  poseH = wrapDeg(poseH + dh, poseH);
}

void poseReset() { poseX = poseY = poseH = encH = gyroH = 0; }
void poseSet(float x, float y, float h) { poseX = x; poseY = y; poseH = encH = gyroH = wrapDeg(h, poseH); }
void gyroZero() { gyroH = 0; }
bool poseUsesGyro() { return usedGyro; }
