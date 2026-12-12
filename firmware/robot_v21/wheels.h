// Wheel sets (fw 2.3.0): which wheels are on the car, and the encoder units that follow from them.
// fw 2.3.1: a yaw calibration (encoder ticks per degree of pivot) per set, measured against the gyro by the wheel
// trial. Set A keeps the saved yaw calibration ("car" tpd, 7.006) unless a value is saved for it; set B has none
// until one is saved, and TURN and ARC refuse (REJ uncalibrated) on a set without one, unless the gyro is ready to
// end them (fw 2.4.0). Set A: the hard wheels, about 67.5 mm, ticks/mm measured in stage 02 (2.29). Set B: 75 mm soft
// wheels, 73.5 mm loaded (fw 2.4.0), ticks/mm estimated from the diameters (2.29 x dA / dB) and marked uncalibrated until a measured value is saved. The active
// set and any measured ticks/mm are kept in Preferences ("wheels": set, tA, tB), apart from the yaw calibration
// ("car": tpd, sl, sr), and the yaw per set as dA, dB. AUTO (step 07b) does not use any of this.
// fw 2.4.5: set C, REV DUO 90 mm with omni fronts: ticks/mm seeded at WHEEL_C_TPM_SEED (uncalibrated until WHEELS CAL C),
// yaw estimate from the rear track (WHEEL_C_HALF_TRACK_MM), saved as tC / dC, and WHEEL_PWM_EXTRA_* per set.
#pragma once
#include <Arduino.h>

enum WheelSet : uint8_t { WS_A = 0, WS_B = 1, WS_C = 2, WS_N = 3 };

void     wheelsBegin();                    // loads the saved set and values, before anything reads the encoders
WheelSet wheelSet();                       // the set on the car now
char     wheelSetName(WheelSet s);         // 'A', 'B' or 'C'
int      wheelSetParse(const char *s);     // WS_A, WS_B, WS_C, or -1
float    wheelDiameterMm(WheelSet s);
float    wheelEstimateTpm(WheelSet s);     // A, B: from the diameters, against set A's stage 02 value; C: WHEEL_C_TPM_SEED
float    wheelTpm(WheelSet s);             // the saved measured value, or the default (A: 2.29, B: the estimate)
bool     wheelCalibrated(WheelSet s);      // A: always (stage 02); B, C: once a measured value is saved
float    ticksPerMm();                     // active set
bool     wheelsCalibrated();               // active set
void     wheelSetActive(WheelSet s);       // saves it
bool     wheelSaveTpm(WheelSet s, float tpm);   // false if outside the sanity range; 0 forgets the saved value

// Encoder ticks per degree of pivot (fw 2.3.1), the same definition as the yaw calibration: half the difference of
// the two sides' ticks per degree the body turns. Per set: the saved value, else for set A the "car" tpd. A set with
// neither has no yaw calibration (TURN and ARC refused); its ticks per degree for the pose and EVT deg is then the
// estimate, set A's yaw calibration scaled by the ticks/mm ratio (set A's wheel travel per degree).
float    wheelYawTpd(WheelSet s);          // 0 = no yaw calibration for that set
float    wheelYawEstimate(WheelSet s);     // C: from the rear track (WHEEL_C_HALF_TRACK_MM)
bool     wheelYawCalibrated(WheelSet s);
bool     wheelSaveYaw(WheelSet s, float tpd);   // false if outside the sanity range; 0 forgets the saved value
float    ticksPerDegActive();              // active set: the calibration, else the estimate
bool     yawCalibrated();                  // active set
float    mmPerDegWheel();                  // wheel travel per degree of pivot on the active set, mm

// Never weaken Tier 0 or the backward cap on a guess: on an uncalibrated set the measured speed for the scaled
// Tier 0 is divided by WHEEL_UNCAL_MARGIN and the backward travel is too, as if each tick were up to
// 1 / WHEEL_UNCAL_MARGIN times longer than the estimate says.
float    tier0SpeedMmS(float measuredMmS);
float    backwardCapTravelMm(float measuredMm);

// The stage 02 speed table was measured on set A: the feedforward looks a speed up as the set A speed with the
// same wheel turn rate.
float    tableMmS(float mmS);
int      wheelPwmExtra();                  // active set: WHEEL_PWM_EXTRA_A / _B / _C (fw 2.4.5)
// fw 2.4.6, all for the active set (config.h): the running PWM floor's offset (WHEEL_RUN_PWM_EXTRA_*), the slide after
// the wheels lock at this speed (WHEEL_SLIDE_*_MM x (v / 100)^2), the stop distance after a brake (the coast table plus
// that slide: DRIVE and UNTIL's lead, Tier 0's scaled threshold), Tier 0's extra mm (WHEEL_T0_EXTRA_*_MM) and the
// share of the encoder yaw the body turns while moving (WHEEL_MOVE_TURN_*: ARC).
int      wheelRunPwmExtra();
float    wheelSlideMm(float mmS);
float    wheelStopMm(float mmS);           // forward: the coast table + the set's slide
float    wheelStopDirMm(float mmS, int dir);   // fw 2.4.7: backward (dir < 0) the coast table alone
bool     wheelStopOnCommand();             // fw 2.4.7: WHEEL_STOP_CMD_* for the active set
float    wheelKickMm();                    // fw 2.4.7: WHEEL_KICK_*_MM for the active set (0: the old start)
int      wheelTier0ExtraMm();
float    wheelMoveTurn();
