#include "motors.h"
#include "config.h"
#include "tof.h"
#include "wheels.h"

int cmdL = 0, cmdR = 0;

static void setSide(uint8_t in1, uint8_t in2, int speed, bool brake) {
  if (DRY_RUN) return;
  speed = constrain(speed, -255, 255);
  if (brake)          { ledcWrite(in1, 255);    ledcWrite(in2, 255); }
  else if (speed > 0) { ledcWrite(in1, speed);  ledcWrite(in2, 0); }
  else if (speed < 0) { ledcWrite(in1, 0);      ledcWrite(in2, -speed); }
  else                { ledcWrite(in1, 0);      ledcWrite(in2, 0); }
}

Tier0 driveMotors(int left, int right, bool brake, uint16_t hardMm, uint16_t scaledMm) {
  static uint32_t seenFrame = 0;
  static uint8_t nearFrames = 0;      // frames in a row under scaledMm
  if (frameCount != seenFrame) {
    seenFrame = frameCount;
    nearFrames = minFiltered < scaledMm ? (uint8_t)min(nearFrames + 1, 100) : 0;
  }
  bool fwd = left > 0 || right > 0;
  Tier0 fired = T0_OK;
  if (frameAgeMs > STALE_FRAME_MS) {
    left = right = 0; brake = true; fired = T0_STALE;
  } else if (fwd && (minFiltered < hardMm || (scaledMm > hardMm && nearFrames >= TIER0_CONFIRM_FRAMES))) {
    left = right = 0; brake = true; fired = T0_NEAR;
  }
  if (brake) left = right = 0;
  cmdL = constrain(left, -255, 255);
  cmdR = constrain(right, -255, 255);
  setSide(L_IN1, L_IN2, cmdL, brake);
  setSide(R_IN1, R_IN2, R_SIDE_INVERTED ? -cmdR : cmdR, brake);
  return fired;
}

static float interpTable(float x, const int16_t *xs, const uint8_t *ys, uint8_t n) {
  if (x <= xs[0]) return ys[0];
  for (uint8_t i = 1; i < n; i++)
    if (x <= xs[i]) return ys[i - 1] + (x - xs[i - 1]) / (xs[i] - xs[i - 1]) * (ys[i] - ys[i - 1]);
  return ys[n - 1];
}

float coastMm(float mmS) { return interpTable(fabsf(mmS), COAST_MM_S, COAST_MM, COAST_N); }

// fw 2.4.6: from the hard threshold in force (HARD_STOP_MM plus the set's extra) and the set's stop distance (the coast
// table plus its slide; A and B: the coast table alone, as before).
uint16_t tier0ScaledMm(float fwdMmS, uint16_t hardMm) {
  if (fwdMmS <= 0) return hardMm;
  float v = min(fwdMmS, (float)SPEED_FAST_MM_S);
  return (uint16_t)lroundf(hardMm + wheelStopMm(v) + v * TIER0_LATENCY_MS / 1000.0f);
}

float tablePwm(float mmS) {
  float v = min(fabsf(mmS), (float)SPEED_FAST_MM_S);
  if (v <= VEL_TABLE_MM_S[0]) return VEL_TABLE_PWM[0];
  for (uint8_t i = 1; i < VEL_TABLE_N; i++) {
    if (v <= VEL_TABLE_MM_S[i]) {
      float f = (v - VEL_TABLE_MM_S[i - 1]) / (VEL_TABLE_MM_S[i] - VEL_TABLE_MM_S[i - 1]);
      return VEL_TABLE_PWM[i - 1] + f * (VEL_TABLE_PWM[i] - VEL_TABLE_PWM[i - 1]);
    }
  }
  return VEL_TABLE_PWM[VEL_TABLE_N - 1];
}

int velToPwm(int mmS) {
  if (mmS == 0) return 0;
  int sign = mmS < 0 ? -1 : 1;
  int p = (int)lroundf(tablePwm(mmS));
  p = constrain(p, WHEEL_MIN_SPEED, (int)VEL_TABLE_PWM[VEL_TABLE_N - 1]);
  return sign * p;
}

static const uint8_t MOTOR_PINS[4] = { L_IN1, L_IN2, R_IN1, R_IN2 };

// fw 2.4.8: first thing in setup(). Each pin is driven LOW as a plain output before the PWM unit takes it, and the
// PWM starts at 0: both drivers coast (IN1 = IN2 = LOW). Until 2.4.7 this ran after the boot log and braked.
void motorsBegin() {
  for (uint8_t pin : MOTOR_PINS) { digitalWrite(pin, LOW); pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  for (uint8_t pin : MOTOR_PINS) { ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
  cmdL = cmdR = 0;
}

// fw 2.4.8: after the failsafe interrupt took the pins off the PWM unit (failsafe.cpp): give them back, at 0.
void motorsReattach() {
  for (uint8_t pin : MOTOR_PINS) { ledcDetach(pin); digitalWrite(pin, LOW); pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
  for (uint8_t pin : MOTOR_PINS) { ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
  cmdL = cmdR = 0;
}
