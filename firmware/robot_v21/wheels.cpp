#include "wheels.h"
#include "config.h"
#include "encoders.h"
#include "netlog.h"
#include "motors.h"
#include <Preferences.h>

static Preferences wprefs;
static WheelSet active = WS_A;
static float saved[WS_N] = { 0, 0, 0 };          // measured ticks/mm, 0 = none saved
static const char *KEYS[WS_N] = { "tA", "tB", "tC" };
static float yawSaved[WS_N] = { 0, 0, 0 };       // measured ticks/deg, 0 = none saved
static const char *YAW_KEYS[WS_N] = { "dA", "dB", "dC" };

char wheelSetName(WheelSet s) { return s == WS_C ? 'C' : s == WS_B ? 'B' : 'A'; }

int wheelSetParse(const char *s) {
  if (!strcasecmp(s, "A")) return WS_A;
  if (!strcasecmp(s, "B")) return WS_B;
  if (!strcasecmp(s, "C")) return WS_C;
  return -1;
}

float wheelDiameterMm(WheelSet s) {
  return s == WS_C ? WHEEL_C_DIAMETER_MM : s == WS_B ? WHEEL_B_DIAMETER_MM : WHEEL_A_DIAMETER_MM;
}
float wheelEstimateTpm(WheelSet s) {
  return s == WS_C ? WHEEL_C_TPM_SEED : WHEEL_A_TICKS_PER_MM * WHEEL_A_DIAMETER_MM / wheelDiameterMm(s);
}
float wheelTpm(WheelSet s) { return saved[s] > 0 ? saved[s] : wheelEstimateTpm(s); }
bool  wheelCalibrated(WheelSet s) { return s == WS_A || saved[s] > 0; }
WheelSet wheelSet() { return active; }
float ticksPerMm() { return wheelTpm(active); }
bool  wheelsCalibrated() { return wheelCalibrated(active); }

float wheelYawTpd(WheelSet s) { return yawSaved[s] > 0 ? yawSaved[s] : s == WS_A ? ticksPerDeg : 0; }
float wheelYawEstimate(WheelSet s) {
  if (s == WS_C) return wheelTpm(s) * WHEEL_C_HALF_TRACK_MM * DEG_TO_RAD;   // pivots about the rear axle
  return ticksPerDeg * wheelTpm(s) / wheelTpm(WS_A);
}
bool  wheelYawCalibrated(WheelSet s) { return wheelYawTpd(s) > 0; }
bool  yawCalibrated() { return wheelYawCalibrated(active); }
float ticksPerDegActive() { return yawCalibrated() ? wheelYawTpd(active) : wheelYawEstimate(active); }
float mmPerDegWheel() { return ticksPerDegActive() / ticksPerMm(); }

float tier0SpeedMmS(float v) { return wheelsCalibrated() ? v : v / WHEEL_UNCAL_MARGIN; }
float backwardCapTravelMm(float mm) { return wheelsCalibrated() ? mm : mm / WHEEL_UNCAL_MARGIN; }
float tableMmS(float mmS) { return mmS * ticksPerMm() / wheelTpm(WS_A); }
int   wheelPwmExtra() {
  return active == WS_C ? WHEEL_PWM_EXTRA_C : active == WS_B ? WHEEL_PWM_EXTRA_B : WHEEL_PWM_EXTRA_A;
}
int   wheelRunPwmExtra() {
  return active == WS_C ? WHEEL_RUN_PWM_EXTRA_C : active == WS_B ? WHEEL_RUN_PWM_EXTRA_B : WHEEL_RUN_PWM_EXTRA_A;
}
float wheelSlideMm(float mmS) {
  float k = active == WS_C ? WHEEL_SLIDE_C_MM : active == WS_B ? WHEEL_SLIDE_B_MM : WHEEL_SLIDE_A_MM;
  float v = fabsf(mmS) / 100.0f;
  return k * v * v;
}
float wheelStopMm(float mmS) { return coastMm(mmS) + wheelSlideMm(mmS); }
float wheelStopDirMm(float mmS, int dir) { return dir < 0 ? coastMm(mmS) : wheelStopMm(mmS); }
bool  wheelStopOnCommand() {
  return active == WS_C ? WHEEL_STOP_CMD_C : active == WS_B ? WHEEL_STOP_CMD_B : WHEEL_STOP_CMD_A;
}
float wheelKickMm() {
  return active == WS_C ? WHEEL_KICK_C_MM : active == WS_B ? WHEEL_KICK_B_MM : WHEEL_KICK_A_MM;
}
int   wheelTier0ExtraMm() {
  return active == WS_C ? WHEEL_T0_EXTRA_C_MM : active == WS_B ? WHEEL_T0_EXTRA_B_MM : WHEEL_T0_EXTRA_A_MM;
}
float wheelMoveTurn() {
  return active == WS_C ? WHEEL_MOVE_TURN_C : active == WS_B ? WHEEL_MOVE_TURN_B : WHEEL_MOVE_TURN_A;
}

static void report(const char *what) {
  Out.printf("wheels %s: set %c (%.1f mm), %.3f ticks/mm, %s; %.3f ticks/deg, %s; PWM extra %d, running floor %+d; "
             "slide %.1f mm at 100 mm/s (forward); Tier 0 %+d mm; moving turn %.2f; stop on %s speed; kick %.0f mm\n",
             what,
             wheelSetName(active), wheelDiameterMm(active), ticksPerMm(),
             wheelsCalibrated() ? "calibrated" : "UNCALIBRATED: DRIVE, TURN, ARC and UNTIL refused", ticksPerDegActive(),
             yawCalibrated() ? "yaw calibrated" : "NO YAW CALIBRATION: TURN and ARC refused", wheelPwmExtra(),
             wheelRunPwmExtra(), wheelSlideMm(100), wheelTier0ExtraMm(), wheelMoveTurn(),
             wheelStopOnCommand() ? "the lower of commanded and measured" : "measured", wheelKickMm());
}

void wheelsBegin() {
  wprefs.begin("wheels", false);
  uint8_t s = wprefs.getUChar("set", WS_A);
  active = s < WS_N ? (WheelSet)s : WS_A;
  for (uint8_t s = 0; s < WS_N; s++) {
    saved[s] = wprefs.getFloat(KEYS[s], 0);
    yawSaved[s] = wprefs.getFloat(YAW_KEYS[s], 0);
  }
  report("loaded");
}

void wheelSetActive(WheelSet s) {
  active = s;
  wprefs.putUChar("set", s);
  report("now");
}

bool wheelSaveTpm(WheelSet s, float tpm) {
  float est = wheelEstimateTpm(s);
  if (tpm != 0 && (tpm < est * WHEEL_CAL_MIN_FRAC || tpm > est * WHEEL_CAL_MAX_FRAC)) return false;
  saved[s] = tpm;
  wprefs.putFloat(KEYS[s], tpm);
  Out.printf("wheels: set %c ticks/mm %s\n", wheelSetName(s), tpm > 0 ? "saved" : "forgotten (back to the default)");
  report("now");
  return true;
}

// The range is wider than for ticks/mm: soft tyres scrub more in a pivot, so a set's measured value can be well above
// the estimate. The yaw calibration does not touch Tier 0 or the backward cap.
bool wheelSaveYaw(WheelSet s, float tpd) {
  float est = wheelYawEstimate(s);
  if (tpd != 0 && (est <= 0 || tpd < est * YAW_CAL_MIN_FRAC || tpd > est * YAW_CAL_MAX_FRAC)) return false;
  yawSaved[s] = tpd;
  wprefs.putFloat(YAW_KEYS[s], tpd);
  Out.printf("wheels: set %c ticks/deg %s\n", wheelSetName(s), tpd > 0 ? "saved" : "forgotten");
  report("now");
  return true;
}
