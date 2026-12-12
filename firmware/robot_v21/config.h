// robot_v21: every tunable and pin in one place.
// The AUTO block is step 07b's list, unchanged (firmware/reference/step07b_shorter_turns).
#pragma once
#include <Arduino.h>

#define FW_VERSION          "2.4.8-pinfix" // 2.4.8 (2026-12-06): safety: R_IN2 moved from GPIO 14 to 33 (14 is pulled up
                                          // during reset and boot, so the right side ran full forward with no firmware
                                          // running: runs 20261206-090000-demo, -090200-s06floor); motor pins LOW first
                                          // thing in setup(); a timer interrupt forces the motor pins LOW if loop() stalls
                                          // (failsafe.cpp, EVT 0 FAILSAFE); task watchdog on loop(); reset reason in NVS
                                          // at boot, HELLO rst= boot=; wrapDeg() guarded. Motion unchanged
                                          // 2.4.7 (2026-12-05, night): set C: the slide in forward stops only, the stop
                                          // allowance from the lower of commanded and measured speed, a start kick that
                                          // ends on the encoders (WHEEL_KICK_*_MM); A and B unchanged
                                          // 2.4.6 (2026-12-05): set C stops: a slide after the wheels lock in the stop
                                          // distance (DRIVE, UNTIL, Tier 0), Tier 0 per set at the tyres, its own
                                          // running PWM floor, ARC with a moving-turn factor; HELLO t0x= slide=
                                          // 2.4.5 (2026-12-04): wheel set C (REV DUO 90 mm, omni front), its yaw estimate from
                                          // the rear track, a PWM offset per set (WHEEL_PWM_EXTRA_*), ST pl pr il ir
                                          // 2.4.4 (2026-11-15): 2.4.3 with Tier 0 latency back to 150 ms (2.4.2 not adopted,
                                          // docs/tier0_retune.md); HELLO t0lat=150 stays
                                          // 2.4.3 (2026-11-15): IMU SCALE, a saved gyro scale factor (imu.cpp), HELLO gscale=, ST gs=
                                          // 2.4.2 (2026-11-01): Tier 0 latency 150 -> 340 ms (docs/tier0_retune.md), HELLO t0lat=
                                          // 2.4.1 (2026-10-31): a gyro TURN / ARC no longer brakes at motor start (motion.cpp coastDeg)
#define PROTO_VERSION       1

// ---------------- Pins (wiring plan section 04, CLAUDE.md) ----------------
#define L_IN1 25
#define L_IN2 26
#define R_IN1 27
#define R_IN2 33                   // fw 2.4.8: was 14. Needs no pull-up at reset and no boot role (32 / 33 qualify)
#define OLD_R_IN2_PIN 14           // fw 2.4.8: spare. Driven LOW first thing in setup(), so a wire left on it is harmless.
                                   // Never a motor input again: it is pulled up during reset and boot (JTAG MTMS)
#define PWM_FREQ 20000
#define PWM_BITS 8
#define R_SIDE_INVERTED     1      // right side runs backward for the same command: flipped at the final motor write

// Encoders: AUTO (step 07b) keeps these names, which are wrong (CLAUDE.md, encoder note): "LF" (GPIO 34/35) is
// the rear right motor (RR), "RF" (GPIO 36/39) is the rear left (RL). New code uses rlTicks() / rrTicks().
#define ENC_LF_A 34
#define ENC_LF_B 35
#define ENC_RF_A 36
#define ENC_RF_B 39

#define PI_RX_PIN           16     // UART2 RX, from Pi header pin 8
#define PI_TX_PIN           17     // UART2 TX, to Pi header pin 10
#define PI_BAUD             115200
#define PI_RX_BUF_BYTES     1024   // about 90 ms of traffic at 115200, covers a flash write stall

// ---------------- Protocol, modes, watchdog (docs/protocol.md) ----------------
#define LINE_MAX_CHARS      400
#define WATCHDOG_MS         500    // REMOTE: this long without a valid line from UART2 stops the car and drops to IDLE
#define BENCH_HB_ANY_PORT   0      // 1 = USB and WiFi lines feed the watchdog too (bench tests without the Pi). Keep 0
#define LOG_PI_TRAFFIC      1      // copy Pi commands and replies (not HB, not TOF) into the log as "PI< " / "PI> "
#define TOF_STREAM_MS       100    // TOF line to the Pi in REMOTE
#define BRAKE_HOLD_MS       300    // active brake after BRAKE, a finished VEL, a Tier 0 stop, a watchdog stop or a mode change
#define CMD_QUEUE_DEPTH     16     // received lines waiting for the control loop
#define TX_QUEUE_DEPTH      16     // replies waiting for a port

// TOF line: left / center / right minimum over these columns (after the bottom-row filter).
// Center is step 07b's centerClear (columns 2 to 5).
#define TOF_L_COL_FIRST     0
#define TOF_L_COL_LAST      3
#define TOF_R_COL_FIRST     4
#define TOF_R_COL_LAST      7

// ---------------- VEL (stage 05 open loop; stage 06a adds per-side speed control below) ----------------
#define VEL_MAX_MS          3000   // longest single VEL. Longer is REJ bad_args
#define SPEED_FAST_MM_S     555    // fast preset: speeds are clamped to this
#define BACKWARD_CAP_MM     150    // per command, ESP32 enforced (REJ before, and checked on the encoders while running)
#define TICKS_PER_MM        2.29f  // stage 02, hardwood, wheel set A. Motion code uses ticksPerMm() (wheels.h), AUTO none
// ---------------- Wheel sets (fw 2.3.0, wheels.cpp) ----------------
// WHEELS A|B|C picks the set (saved in flash); WHEELS CAL <set> <ticks/mm> saves a measured value for one, WHEELS YAW
// <set> <ticks/deg> its yaw calibration (fw 2.3.1). Diameters here
// only seed set B's estimate and the sanity range; the Pi's heights come from pi/config/wheels.yaml.
#define WHEEL_A_DIAMETER_MM 67.5f  // hard wheels, tape removed (2026-10-29, to be measured)
#define WHEEL_B_DIAMETER_MM 73.5f  // soft rubber, foam-stuffed, loaded: axle height x 2 (2026-10-30, fw 2.4.0; 75 unloaded)
// Set C (fw 2.4.5, fitted 2026-12-04): REV DUO 90 mm, omni wheels on the front, traction on the rear (the encoders).
#define WHEEL_C_DIAMETER_MM 90.0f  // loaded, measured on the floor 2026-12-04
#define WHEEL_C_TPM_SEED    1.684f // set C's estimate until WHEELS CAL C saves a measured value: set B's measured
                                   // 2.062 x 73.5 / 90 (set B's wheels are the nearest in kind). Uncalibrated until then
#define WHEEL_C_HALF_TRACK_MM 100.0f // the yaw estimate's half-track: rear track 200 mm (tyre centres, 2026-12-04) / 2.
                                   // Omni fronts barely scrub, so set C pivots about the rear axle on the rear tyres:
                                   // estimate = ticks/mm x this x pi / 180 (2.94 at 1.684). A and B keep set A's
                                   // yaw calibration scaled by ticks/mm (175 mm effective). WHEELS YAW C overrides it
#define WHEEL_A_TICKS_PER_MM TICKS_PER_MM
#define WHEEL_CAL_MIN_FRAC  0.80f  // WHEELS CAL accepts 0.80 to 1.25 x the diameter estimate; outside that the
#define WHEEL_CAL_MAX_FRAC  1.25f  // measurement went wrong (REJ bad_args), and a wrong value would skew Tier 0
#define WHEEL_UNCAL_MARGIN  0.85f  // uncalibrated set: Tier 0 speed and backward travel / this (wheels.h)
#define YAW_CAL_MIN_FRAC    0.60f  // WHEELS YAW accepts 0.60 to 1.50 x the estimate (set A's yaw calibration scaled
#define YAW_CAL_MAX_FRAC    1.50f  // by ticks/mm). fw 2.4.0: was 0.80. Measured against the gyro 2026-10-30: A 0.86
                                   // (creep) to 0.96 (slow), B 0.77 (creep) to 0.90 (slow) x the estimate
#define ENC_FWD_SIGN        (-1)   // with step 07b's saved signs both counters read negative going forward (CLAUDE.md)

// Stage 02 straight runs on hardwood (docs/measurements.md): steady mm/s at each PWM.
// mm/s to PWM interpolates this table; any nonzero speed gets at least WHEEL_MIN_SPEED.
static const int16_t VEL_TABLE_MM_S[] = { 132, 162, 190, 219, 246, 275, 418, 556 };
static const uint8_t VEL_TABLE_PWM[]  = { 160, 165, 170, 175, 180, 185, 210, 235 };
#define VEL_TABLE_N         8

// ---------------- Speed control for VEL (stage 06a) ----------------
// Per side: PWM = feedforward from the table above + Kp * error + Ki * integral, error = target - measured mm/s.
// Plant gain from the table: about 5.7 mm/s per PWM step, so Kp 0.10 is a loop gain of about 0.6.
#define SPEED_CONTROL       1      // 0 = VEL open loop as in stage 05
#define SPD_KP              0.10f  // PWM per mm/s of error
#define SPD_KI              0.60f  // PWM per (mm/s x s): integral time Kp/Ki = 0.17 s
#define SPD_I_MAX_PWM       40     // the integral term never adds or removes more than this
#define VEL_PWM_MAX         255    // headroom above the fast preset's 235 for load and a sagging battery
#define WHEEL_RUN_MIN_PWM   150    // lowest PWM once a wheel is turning. Starting from rest still needs
                                   // WHEEL_MIN_SPEED (165); 165 alone gives 162 mm/s, too fast for creep (130)
// fw 2.4.5: PWM added per wheel set to the speed control's feedforward and to both floors above (REMOTE motion only;
// AUTO keeps WHEEL_MIN_SPEED as step 07b). The table and floors were measured on set A; B ran on them unchanged.
// Set C's 90 mm wheels push at the floor about 0.82 x set B's for the same PWM (73.5 / 90), so the same wheel
// turn rate needs more torque. 8 is a first guess, inside the integral's +-SPD_I_MAX_PWM authority either way: the
// floor calibration sets it from ST pl / pr / il / ir (a steady il near +SPD_I_MAX_PWM means the feedforward is short).
#define WHEEL_PWM_EXTRA_A   0      // set A: the table's own set
#define WHEEL_PWM_EXTRA_B   0      // set B: ran on the table unchanged (2026-10-30 on)
#define WHEEL_PWM_EXTRA_C   8      // set C: first guess, the floor calibration sets it
// fw 2.4.6: the running floor (WHEEL_RUN_MIN_PWM, once a wheel turns) has its own offset per set, apart from the
// feedforward and the start floor above. Set C rolls freely: on 2.4.5 its running floor of 150 + 8 held creep at 154 to
// 157 mm/s against 130 with the integral pinned negative (run 20261205-090100-s06floor: pl 158, il -7 to -8), and at
// the end of a DRIVE or UNTIL the car could not slow below about 200 mm/s. 146 leaves the PI room to settle creep near
// 152. The creep spin's loaded side ran at 158 to 173 on the PI (trial 20261205-090000-trialC), above either floor.
#define WHEEL_RUN_PWM_EXTRA_A 0
#define WHEEL_RUN_PWM_EXTRA_B 0
#define WHEEL_RUN_PWM_EXTRA_C (-4)
// fw 2.4.6: set C slides on after its wheels lock under the brake: the encoders stop, the body does not. ToF against
// encoders (runs 20261205-090000-trialC t4_brake, 20261205-090100-s06floor f_until and f_tier0): about 13 mm from 170
// mm/s, 20 to 33 from 220, 87 from 440, near v squared. The stop distance after a brake (DRIVE and UNTIL's lead,
// Tier 0's scaled threshold) is the coast table plus WHEEL_SLIDE_*_MM x (v / 100 mm/s)^2. TURN in place does not slide
// (0.0 deg error on set C) and keeps the coast table alone. A and B: 0, as before.
#define WHEEL_SLIDE_A_MM    0.0f
#define WHEEL_SLIDE_B_MM    0.0f
#define WHEEL_SLIDE_C_MM    5.0f   // mm of slide at 100 mm/s: 8 at creep, 38 at slow, 88 at med, 154 at fast
// fw 2.4.7: set C stops and starts. Run 20261205-090200-demo: five creep back-ups of 50 to 130 mm ended EVT DONE 16 to
// 53 mm short. The start (below) ran them at 200 to 330 mm/s, and at those speeds the slide allowance braked 30 to 50
// mm early for a slide a backward move does not make (the ToF moved with the encoders and stayed put after the EVT).
// The slide is in forward stops only (DRIVE forward, UNTIL, Tier 0): a backward DRIVE stops on the coast table alone
// (wheelStopDirMm). Sets A and B have no slide, so nothing changes for them.
// The stop allowance of a DRIVE and of UNTIL's maximum distance is sized from the lower of the speed the ramp commands
// and the measured one, on the sets marked 1. UNTIL's ToF trigger and Tier 0 keep the measured speed: an obstacle stop
// never assumes it goes slower than the encoders say.
#define WHEEL_STOP_CMD_A    0
#define WHEEL_STOP_CMD_B    0
#define WHEEL_STOP_CMD_C    1
// Start kick, DRIVE and UNTIL from rest, on a set with WHEEL_KICK_*_MM over 0: the start floor (WHEEL_MIN_SPEED + the
// PWM extra, no PI push on top) until the wheel has turned this far in the commanded direction on its encoder count
// (not the speed estimate, which reads near 0 for one window after a start: its oldest edge is from before it), then
// the running floor alone for KICK_HOLD_MS while the estimate fills with edges since the start, then the PI with its
// integral set so the output carries on from the running floor. 0 (sets A and B, and 2.4.6 on C): the start floor
// until the estimate passes SPD_MOVING_MM_S, the PI throughout; on set C that reached 184 PWM and 220 to 330 mm/s in a
// 50 to 130 mm creep move. VEL, TURN and ARC, and DRIVE and UNTIL starting above creep, keep the old start. pi/sim/fake_esp32.py models both.
#define WHEEL_KICK_A_MM     0.0f
#define WHEEL_KICK_B_MM     0.0f
#define WHEEL_KICK_C_MM     3.0f   // 5 ticks at 1.71 ticks/mm; on the fake 3 mm peaks at 125 to 129 mm/s, 5 mm at 165
#define KICK_HOLD_MS        ((SPEED_WINDOW_LOOPS + 1) * CONTROL_PERIOD_MS)   // 100 ms
#define KICK_MAX_MM_S       (SPEED_CREEP_MM_S + 30)   // the kick only for a move that starts at creep (target up to
                                                      // this, decided once at the start): slow and faster keep the old start
// fw 2.4.6: Tier 0 per set, judged at the front tyres: in REMOTE the hard, scaled and DOCK thresholds get this much
// more, the set's ToF setback over set B's (pi/config/wheels.yaml tof_setback_mm: C 59, B 50), so each set stops with
// the same gap at the tyres. AUTO keeps step 07b's 150.
#define WHEEL_T0_EXTRA_A_MM 0
#define WHEEL_T0_EXTRA_B_MM 0
#define WHEEL_T0_EXTRA_C_MM 9
// fw 2.4.6: turning while moving. A pivot turns the body as the yaw calibration says; with both wheels going forward
// set C's omni fronts slide sideways and it turns only this much of it: ARC 500 -90 slow turned 51 deg on the gyro for
// 130 deg of encoder yaw (0.39; the tape said 56, 0.43), run 20261205-090100-s06floor. ARC sets its wheel speeds, its
// wheel travel cap and its timeout on the half-track / this (pi/config/wheels.yaml moving_turn_factor, the same
// number for follow_path). A and B: 1, as before.
#define WHEEL_MOVE_TURN_A   1.0f
#define WHEEL_MOVE_TURN_B   1.0f
#define WHEEL_MOVE_TURN_C   0.40f
#define SPD_MOVING_MM_S     30     // a wheel counts as turning above this (in the commanded direction)...
#define SPD_STOPPED_MS      200    // ...and as stopped again after this long below it
#define SPEED_WINDOW_LOOPS  4      // speed estimate spans 4 control cycles (80 ms) of encoder edges
#define SPEED_ZERO_MS       200    // no edge for this long: speed reads 0 (slower than 1 tick per 200 ms)
#define ENC_GLITCH_TICKS    12     // a per-cycle tick count that jumps by more than this is noise (13 m/s^2)
#define STALL_MS            500    // a commanded wheel that moves fewer than STALL_MIN_TICKS forward...
#define STALL_MIN_TICKS     3      // ...in this long stops the VEL with EVT STALL (wrong direction counts as none)
// Second STALL rule (2.1.2): a wheel held by hand or dragging still creeps a few ticks, so it also stalls when it runs
// under STALL_SLOW_FRAC of its target for STALL_SLOW_MS, counted from STALL_GRACE_MS after it starts from rest.
// Bench run 20261023-090000-s06, wheels up: free wheels passed 25% of target 120 to 200 ms after the start and never
// fell below 79% of it after; the held right wheel read 0 to 3 mm/s at a 130 mm/s target.
#define STALL_SLOW_FRAC     0.25f
#define STALL_SLOW_MS       500
#define STALL_GRACE_MS      300

// ---------------- Motion commands (stage 06c): DRIVE, TURN, ARC, UNTIL ----------------
// Presets (docs/protocol.md, stage 02). DRIVE and UNTIL: both wheels at the preset. TURN: each wheel at the preset,
// opposite directions. ARC: the outer wheel at the preset, the inner one slower, so no wheel exceeds it.
#define SPEED_CREEP_MM_S    130
#define SPEED_SLOW_MM_S     275
#define SPEED_MED_MM_S      420
// Per-command limits (protocol.md left them TBD until after stage 6). Outside them: REJ bad_args.
#define DRIVE_MAX_MM        3000   // DRIVE forward and UNTIL max_mm. Backward stays BACKWARD_CAP_MM (REJ backward_cap)
#define TURN_MAX_DEG        360    // TURN and ARC
#define ARC_MIN_RADIUS_MM   300    // decided 2026-10-22. Tighter arcs put the inner wheel under the speed controller's
                                   // minimum (effective half-track 175 mm from 7.006 ticks/deg), so they come out wider
#define ARC_MAX_RADIUS_MM   5000
#define UNTIL_MIN_MM        20     // ToF minimum range
#define UNTIL_MAX_MM        2000
// Slowing down near the end: target = remaining mm x DECEL_PER_S, between creep and the preset
// (fast starts slowing about 185 mm out). The motors brake once the remaining distance is under the stage 02 coast
// for the measured speed, then the command settles for BRAKE_HOLD_MS and EVT DONE reports the distance with the coast.
#define DECEL_PER_S         3.0f
#define SETTLE_MS           300
// Coast after brake (stage 02, hardwood): mm at each steady speed. Interpolated, held flat outside.
static const int16_t COAST_MM_S[] = { 132, 162, 190, 219, 246, 275, 418, 556 };
static const uint8_t COAST_MM[]   = {   5,   6,   8,   9,  10,  12,  18,  25 };
#define COAST_N             8
// Straight DRIVE and UNTIL, and TURN in place: each side's target is corrected by this many mm/s per mm the two
// sides have drifted apart (DRIVE: left minus right travel; TURN: net forward travel), at most DRIVE_TRACK_MAX_FRAC
// of the target. 0 = off.
#define DRIVE_TRACK_GAIN    2.0f
#define DRIVE_TRACK_MAX_FRAC 0.2f
// Timeout: path length at the preset speed, times this, plus this, at most this. EVT TIMEOUT and brake.
#define MOTION_TIMEOUT_FACTOR 2.0f
#define MOTION_TIMEOUT_EXTRA_MS 1500
#define MOTION_TIMEOUT_MAX_MS 20000
// Gyro-based motion (fw 2.4.0). Used while the IMU is healthy and IMU ON when the command starts.
// TURN and ARC end on the gyro heading instead of the encoder yaw calibration: they brake once the degrees left are
// under the coast, which on the gyro is the turn rate x (coast mm / wheel speed + GYRO_LATENCY_MS), the wheel speed at
// least COAST_MM_S[0] (fw 2.4.1: the speed estimate at motor start made the coast seconds long). A gyro move that
// has not reached its angle once a wheel has travelled GYRO_CAP_FRAC x the expected travel (the set's wheel travel
// per degree, + GYRO_CAP_EXTRA_MM) ends with EVT TIMEOUT: wheels up, or a stuck gyro, never spins on.
#define GYRO_LATENCY_MS     8      // a gyro sample is at most 5 ms old (IMU task) plus 2.4 ms (416 Hz)
#define GYRO_CAP_FRAC       1.5f
#define GYRO_CAP_EXTRA_MM   30
// DRIVE and UNTIL hold their start heading on the gyro: per-side targets -/+ (Kp x error + Ki x integral), error the
// heading change since the start (deg), at most HOLD_MAX_FRAC of the speed. Kp 6 mm/s per degree is the encoder
// trim above (2 mm/s per mm) at set A's 3.06 mm of wheel travel per degree; the integral (time constant 1 s) takes
// out a steady pull to one side (2026-10-30: set B 6 to 9 deg/m at slow; +4.5 deg/m after the washers, 2026-10-31), which P alone would leave as an offset.
#define HOLD_KP             6.0f   // mm/s per degree
#define HOLD_KI             6.0f   // mm/s per (degree x s)
#define HOLD_MAX_FRAC       0.10f
// UNTIL stops when the ToF center reads under center_mm + coast + speed x UNTIL_LATENCY_MS for UNTIL_CONFIRM_FRAMES
// frames in a row (stage 02 saw single-frame dips to 400 to 900 mm with nothing there).
#define UNTIL_CONFIRM_FRAMES 2
#define UNTIL_LATENCY_MS    70     // one more frame at about 15 fps

// ---------------- Tier 0 scaled with speed (stage 6d, REMOTE only) ----------------
// Threshold = HARD_STOP_MM + coast(v) + v x TIER0_LATENCY_MS, v = the fastest forward wheel (commanded or measured).
// The thresholds per preset: docs/protocol.md. Under HARD_STOP_MM one frame fires it, as in step 07. Between
// HARD_STOP_MM and the scaled threshold it needs TIER0_CONFIRM_FRAMES frames in a row (single-frame ToF dips).
// AUTO keeps step 07b's fixed HARD_STOP_MM. The rule itself is unchanged: any command with a wheel going forward.
#define TIER0_LATENCY_MS    150    // two frames at about 15 fps (one to confirm) plus one control cycle. 2.4.2's 340 (the
                                   // measured detection delay, docs/tier0_retune.md) was not adopted: 2026-11-15, two days
                                   // of mapping and joystick driving on 2.4.1 at 150 without a problem. 2.4.4 on: 150
#define TIER0_CONFIRM_FRAMES 2
// DOCK ON: the next motion command only, DRIVE forward or UNTIL at creep, stops at this instead (one frame, no scaling).
// On the ToF, whose face is 50 mm behind the front tyres (measured 2026-10-24): 80 fires with the tyres 30 mm from
// the face, so it is a backstop before contact. Docking targets are UNTIL stand-off + 50, so 100 to 150 (2.1.3).
#define DOCK_HARD_STOP_MM   80     // was 40 (2.1.2), set for a 5 mm setback; creep coast is 5 mm

// ---------------- IMU (stage 04, fw 2.2.0): LSM6DSOX gyro on the ToF's I2C bus ----------------
// Adafruit 4438 on GPIO 21 / 22 with the ToF. Address found at boot (0x6A or 0x6B, WHO_AM_I 0x6C), never assumed.
// The gyro heading feeds the pose when the IMU is healthy and IMU ON; the encoder heading otherwise. AUTO keeps
// step 07b's encoder heading, unchanged. No magnetometer.
#define IMU_ENABLE          1      // 0 = never touch the IMU (the I2C bus exactly as in 2.1.3)
#define IMU_HEADING         1      // at boot: 1 = IMU ON (pose heading from the gyro when healthy), 0 = IMU OFF
// Mounting: which board axis points to the car's front, left and up, and whether it points that way (+1) or the
// opposite way (-1). Axes 0 = X, 1 = Y, 2 = Z. As mounted 2026-10-29: flat on the box floor, chip side up,
// X arrow to the front, Y to the left, Z up. Heading uses the up axis; a left (counter-clockwise from above)
// turn is positive, which with Z up is the gyro's own positive direction (right-hand rule).
// The boot check reads the accelerometer once: about +1 g on the up axis and under 0.3 g on the other two, or
// the IMU is marked bad (why=mount), so a wrong setting here can never turn the heading backwards.
#define IMU_FWD_AXIS        0
#define IMU_FWD_SIGN        1
#define IMU_LEFT_AXIS       1
#define IMU_LEFT_SIGN       1
#define IMU_UP_AXIS         2
#define IMU_UP_SIGN         1
// Range and rate. The fastest spin is TURN at fast: 555 mm/s per wheel x 2.29 ticks/mm / 7.006 ticks/deg = 181
// deg/s, so plan for 200. 250 dps would leave 25% for bumps and wheel-slip jerks, and a clipped sample is heading
// lost for good; 500 dps leaves 2.5 times and still resolves 0.0175 deg/s per count. Output rate 416 Hz, read
// every 5 ms (200 Hz): each read gets a sample at most 2.4 ms old, and nothing between reads is lost to aliasing
// of the car's own motion (its turn rate changes over tenths of a second).
#define IMU_GYRO_CTRL2      0x64   // CTRL2_G: ODR 416 Hz (0110), 500 dps (01), not 125 dps
#define IMU_GYRO_DPS_PER_LSB 0.0175f
#define IMU_ACCEL_CTRL1     0x40   // CTRL1_XL: 104 Hz, +/-2 g; only read for the boot mounting check
#define IMU_G_PER_LSB       0.000061f
#define IMU_PERIOD_MS       5      // gyro read period (IMU task, core 0)
#define IMU_I2C_TIMEOUT_MS  10     // one IMU transaction gives up after this (Wire's own default is 50)
#define IMU_TASK_PRIO       3      // above the ToF (1) and comm (2) tasks: reads land on time. Each read holds the
                                   // bus for one 2-byte transaction (about 0.5 ms at 100 kHz), so a ToF transfer
                                   // that wants the bus at that moment waits at most that long
// Bias (deg/s at rest). Boot: averaged over IMU_BIAS_BOOT_MS while the encoders are still and the samples are
// quiet (standard deviation under IMU_STILL_STD_DPS); the heading is not used until then (imu=init).
// Afterwards: whenever the encoders have shown no tick for IMU_STILL_MS, each IMU_BIAS_WIN_MS window that is quiet
// and within IMU_BIAS_STEP_MAX_DPS of the bias moves the bias IMU_BIAS_GAIN of the way (time constant 5 s of
// stillness). The step limit keeps a car turned slowly by hand, with its wheels still, from being taken as bias.
#define IMU_BIAS_BOOT_MS    2000
#define IMU_STILL_MS        500
#define IMU_BIAS_WIN_MS     500
#define IMU_BIAS_GAIN       0.1f
#define IMU_BIAS_STEP_MAX_DPS 0.5f
#define IMU_STILL_STD_DPS   0.5f   // LSM6DSOX rate noise is about 0.05 deg/s rms at this bandwidth; a hand on
                                   // the car or a motor spinning down is well above this
#define IMU_BIAS_MAX_DPS    10.0f  // a boot bias beyond this is a fault, not a bias (datasheet zero-rate level +/-1)
// Health: this many failed reads in a row (25 ms) marks the IMU bad: the pose falls back to the encoders, EVT 0
// IMU goes to the Pi and the car keeps running. A bad or missing IMU is tried again every IMU_RETRY_MS.
// Every IMU_CHECK_MS the gyro's CTRL2_G is read back: a chip that reset itself (brown-out) reads 0 there.
#define IMU_FAIL_LIMIT      5
#define IMU_RETRY_MS        2000
#define IMU_CHECK_MS        1000
// fw 2.4.3: IMU SCALE <f> multiplies the bias-corrected gyro rate before it is integrated (heading and ST gz), saved
// in flash (namespace "imu", key "gs"). Only a measured value goes in (docs/gyro_scale_ball_range_test_sheet.md):
// the chip's scale error is under 1% in the datasheet, so anything outside this range is a typo, not a calibration.
#define IMU_SCALE_DEFAULT   1.000f
#define IMU_SCALE_MIN       0.95f
#define IMU_SCALE_MAX       1.05f
#define TIMING_WINDOW_MS    5000   // loop time and ToF age statistics: ST reports the last full window

// ---------------- AUTO: step 07b tunables, unchanged ----------------
#define TOF_ADDR            0x33
#define IGNORE_BOTTOM_ROWS  1
#define SWAP_LR             false
#define ZERO_MEANS_FAR      true

#define HARD_STOP_MM        150    // Tier 0, all modes
#define BACKOFF_EXIT_MM     220
#define PIVOT_MM            300
#define PIVOT_EXIT_MM       400
#define SLOW_ZONE_MM        500
#define CLEAR_MM            800
#define TIE_DELTA_MM        100

#define BASE_SPEED          230
#define MIN_SPEED_SCALE     0.85f
#define PIVOT_SPEED         190
#define REVERSE_SPEED       180
#define WHEEL_MIN_SPEED     165
#define MAX_BACKOFF_MS      600
#define STEER_GAIN          1.0f

#define CONTROL_PERIOD_MS   20
// fw 2.4.8 failsafe (failsafe.cpp). A timer interrupt on core 0 checks every FAILSAFE_TICK_MS that loop() is still
// running; after FAILSAFE_STALL_MS without one it forces the four motor pins LOW (coast) in the GPIO matrix, past
// the PWM unit. The loop, when it runs again, reports EVT 0 FAILSAFE and drops to IDLE. LOOP_WDT_MS: the task
// watchdog on loop(); a hang this long forces the pins LOW and reboots the ESP32 (reset reason task_wdt).
#define FAILSAFE_TICK_MS    10     // the failsafe interrupt checks loop() this often
#define FAILSAFE_STALL_MS   100    // loop() silent this long: motor pins forced LOW, then EVT 0 FAILSAFE and IDLE
#define LOOP_WDT_MS         1000   // loop() silent this long: the task watchdog forces the pins LOW and reboots
#define BOOT_HISTORY        16     // reset reasons kept in NVS ("boot" namespace), newest last (boot.cpp)
#define STALE_FRAME_MS      250    // Tier 0, all modes
#define PRINT_MODE_DEFAULT  1
#define EVENT_MIN_GAP_MS    150
#define PRINT_COLS          false

#define DRY_RUN             false

#define FLIP_LIMIT          3      // steer-direction changes...
#define FLIP_WINDOW_MS      3000   // ...within this window -> oscillation trigger
#define BOX_CLEAR_MM        400    // left, center, and right all under this -> boxed-in trigger
#define STOP_LIMIT          2      // Tier 0 hard stops...
#define STOP_WINDOW_MS      10000  // ...within this window -> repeated-stops trigger
#define TRIGGER_DEBOUNCE_MS 300    // a trigger condition must hold this long before firing
#define WIFI_POWER_SAVE_OFF 1      // 1 = keep the WiFi radio awake (default ESP32 power save adds latency)
#define COMMIT_SHORT_MS     800    // timed-mode turn lengths (used until the yaw calibration exists)
#define COMMIT_MEDIUM_MS    1500
#define COMMIT_LONG_MS      2500
#define COOLDOWN_MS         2000   // no new escalation right after one ends, except boxed-in
#define REVERSE_PHASE_MS    400    // blind-reverse portion of reverse_then_* actions

#define TURN_CLEAR_MM       1000   // timed mode: an escalation turn ends once the center is clear to this distance...
#define TURN_MAX_MS         4500   // ...or after this long, whatever happens
#define TURN_FALLBACK_EXTRA_MS 1500 // timed mode (no yaw calibration): extra time allowed beyond the commit time
#define FORWARD_COMMIT_MS   1200   // drive straight after the turn before Tier 1 can steer again
#define MAX_REVERSE_MS      800    // cap on blind reverse (no rear sensor)
#define BACK_NUDGE_BUDGET_MS 800   // total reverse nudges allowed during one turn when something gets too close
#define LOOP_WINDOW_MS      45000  // scenes seen again within this window count as a loop
#define THRASH_COUNT        5      // this many escalations inside the window flips the direction
#define RANDOM_TIE_MM       150    // sides within this of each other are a genuine tie, pick at random
#define ENC_MIN_TICKS_ALIVE 5      // fewer ticks than this after 1 s of turning means the encoders are not counting
#define CAL_MAX_MS          20000  // calibration spin stops itself after this long
#define CAL_MIN_TICKS       20     // calibration rejects a spin where a wheel produced fewer ticks than this
#define SCENE_HEADING_TOL_DEG 60.0f // same scene needs the car to face within this many degrees of the earlier visit
#define SIDE_TURN_MIN_MM    250    // outer columns on the side we would swing toward closer than this: turn the other way
#define TURN_AROUND_BASE_DEG 140.0f
#define TURN_CLEAR_START_MM 800    // step 07b: center clear needed once the minimum angle is reached...
#define TURN_CLEAR_END_MM   500    // ...falling to this after TURN_RELAX_DEG more degrees
#define TURN_RELAX_DEG      45.0f
#define TURN_EXTRA_MAX_DEG  70.0f  // cap = minimum + this
#define DRIVE_LOG_MS        1000   // once-per-second DRIVE diagnostics line while moving. 0 = off

#define FAR_MM 4000

// ---------------- Logging and wireless (step 07b) ----------------
#define NET_HOSTNAME        "robotcar"  // nc robotcar.local 23   and the network port name in the Arduino IDE
#define NET_LOG_PORT        23
#define NET_IN_BYTES        512     // bytes typed over WiFi, waiting for the comm task
#define LOG_RING_BYTES      8192    // RAM buffer between the control loop and the log task; text is dropped (and counted) if it fills
#define LOG_TO_FLASH        1
#define LOG_FILE_BYTES      49152   // start a new log file after this many bytes
#define LOG_FILES           8       // keep at most this many files (oldest deleted first)
#define LOG_KEEP_HOURS      6       // delete files created longer ago than this (needs the clock from the internet)
#define LOG_MAX_FLASH_FRACTION 0.8f // never let logs plus a new file take more than this share of the flash partition
#define LOG_STAGE_BYTES     6144    // text waits in RAM and is written to flash in batches
#define LOG_FLUSH_IDLE_MS   1500    // write a batch once the car has been stopped this long...
#define LOG_FLUSH_MAX_MS    120000  // ...or after this long even while driving (a flash write can stall the CPU briefly)
#define LOG_EXPIRE_CHECK_MS 60000
