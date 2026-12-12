#!/usr/bin/env python3
"""Fake ESP32: what firmware/robot_v21 (stage 06, stage 04 IMU, fw 2.4.1-gyro) does today, on a pseudo-terminal.

Covers: HELLO at boot and on every mode change, MODE IDLE / REMOTE / AUTO, the 500 ms heartbeat
watchdog (UART lines only), VEL, DRIVE, TURN, ARC and UNTIL (motion.cpp: same limits, REJ reasons,
ramp-down, settle, timeouts, track correction) on the firmware's per-side speed controller (feedforward
+ PI, same code and constants) driving a simple motor model, integer encoder ticks with edge-timed speed
estimates, EVT STALL / TIMEOUT / CANCELLED / DONE / TIER0, DOCK, POSE RESET / SET, the encoder pose
and the other ST fields, the backward cap (REJ before, encoders while running), STOP, BRAKE, STATUS,
GRID, the TOF stream every 100 ms in REMOTE, and Tier 0 from a scripted scene: a stale ToF frame, or,
while a wheel goes forward, anything under 150 mm (40 with DOCK) on one frame or under the speed-scaled
threshold on two frames in a row.
Motor model per side: first-order lag (80 ms) toward the stage 02 table speed for the PWM, times a
per-side gain (left 2% strong, as stage 02 saw); needs PWM 155 to start and stops below 140; a
scripted wheel stall holds a side at 0. Replies, their order and their timing follow the firmware:
  - one control tick every 20 ms (CONTROL_PERIOD_MS): ToF update, queued lines, watchdog, VEL, Tier 0,
    TIER0 EVT, TOF stream, in that order, as in robot_v21.ino loop()
  - lines are timestamped when their newline arrives (the comm task); the watchdog uses that time
  - output is paced at 115200 baud, about 11.5 bytes per ms
IMU (stage 04, imu.cpp): found at 0x6A (imu=False: none), imu=init until the encoders have been still
IMU_STILL_MS + IMU_BIAS_BOOT_MS, then ok; the gyro turns with the body: with the encoders' turn (not with
Scene(on_stand=True), wheels up on a stand) plus scripted hand turns, times gyro_scale, plus gyro_bias_dps of
drift. Scripted read failures (Scene imu_fails) make it bad after IMU_FAIL_LIMIT reads and ok again on the
next retry after they end, each change with EVT 0 IMU. The pose heading comes from the gyro while it is ok and
IMU ON; ST he / hg / hs / imu / imuon / gz / gb / i2c and the timing fields (fixed numbers, plus imu_cost while
the IMU is polled); IMU ON / OFF / ZERO / POLL ON / OFF. fw 2.4.3: IMU SCALE <f> (0.95 to 1.05, flash key gs)
multiplies the gyro turn on top of gyro_scale (the chip's own error); HELLO gscale=, ST gs=. fw 2.4.4: HELLO t0lat=150
(TIER0_LATENCY_MS, the same 150 ms the fake's Tier 0 timing was written for; 2.4.2's 340 was not adopted).
Wheel sets (fw 2.3.0, wheels.cpp): WHEELS A|B (fw 2.4.5: |C, with its PWM extra and ST pl pr il ir) and WHEELS CAL in a flash dict that a new FakeEsp32 can be given (a
reboot); HELLO wheels=, ST wheels / tpm / wcal / el / er; units, feedforward and the scaled Tier 0 from the active
set; REJ uncalibrated. Physically, `mounted` is the set on the car, with TRUE_TPM ticks per mm (B's differs from
its estimate), and Scene(slip=) makes the body turn less than the wheels say. fw 2.3.1: WHEELS YAW, a yaw calibration
per set (flash dA, dB; set A falls back to TICKS_PER_DEG), HELLO / ST tpd and ycal, TURN and ARC REJ uncalibrated on
a set without one. Scene(wobble=) gives each wheel a once-per-turn speed ripple (an out-of-round tyre).
fw 2.4.0 (motion.cpp): a command that starts with the IMU ok and IMU ON takes its heading from the gyro: TURN and ARC
end on the gyro angle (wheel travel cap, EVT TIMEOUT), DRIVE and UNTIL hold the start heading (PI), the gyro going
mid-move finishes on the encoders (hs=lost); EVT hs= de=; TURN / ARC accepted without a yaw calibration while the
gyro is ready. Scene(drift=) turns the body by that many degrees per metre of travel while the encoders say
straight (a misaligned wheel), so the heading hold has something to correct.
Not covered (not in robot_v21 yet, or not needed by the Pi): AUTO driving (MODE AUTO is accepted, the
car stays still), the USB and WiFi consoles, encoder noise at motor start, the gyro's bias tracking (gb is
fixed), coasting on the floor (the motor model stops with the same lag whether the wheels are up or down).

Run it on its own (prints the device to give link_test.py or robotd with --port):
  python3 pi/sim/fake_esp32.py --link /tmp/fake_esp32
  python3 pi/sim/fake_esp32.py --obstacle 20:25:100 --stall 40:41 --wheel-stall 60:70:L
"""

import argparse
import json
import math
import os
import pty
import queue
import re
import select
import sys
import threading
import time
import tty
from pathlib import Path

# ---- robot_v21 config.h values ----
CONTROL_PERIOD_MS = 20
WATCHDOG_MS = 500
TOF_STREAM_MS = 100
STALE_FRAME_MS = 250
HARD_STOP_MM = 150
BRAKE_HOLD_MS = 300
VEL_MAX_MS = 3000
SPEED_FAST_MM_S = 555
BACKWARD_CAP_MM = 150
TICKS_PER_MM = 2.29            # stage 02, wheel set A (WHEEL_A_TICKS_PER_MM)
TICKS_PER_DEG = 7.006           # saved yaw calibration (real EVTs report deg, so it is set), measured on set A
WHEEL_DIAMETER_MM = {"A": 67.5, "B": 73.5, "C": 90.0}      # B: loaded, fw 2.4.0 (75 unloaded); C: fw 2.4.5, loaded
WHEEL_C_TPM_SEED = 1.684      # fw 2.4.5: set C's estimate (set B's measured 2.062 x 73.5 / 90), not from the diameters
WHEEL_C_HALF_TRACK_MM = 100.0  # fw 2.4.5: set C's yaw estimate pivots about the rear axle (rear track 200 / 2)
WHEEL_PWM_EXTRA = {"A": 0, "B": 0, "C": 8}      # fw 2.4.5: added to the feedforward and the start floor
# fw 2.4.6 (config.h): per set, the running PWM floor's own offset, the slide after the wheels lock (mm at 100 mm/s,
# times (v / 100)^2, in the stop distance), Tier 0's extra mm in REMOTE, the share of the encoder yaw the body turns while
# moving (ARC). Sets absent: 0, 0, 0, 1 (A and B, as before).
WHEEL_RUN_PWM_EXTRA = {"C": -4}
WHEEL_SLIDE_MM = {"C": 5.0}
WHEEL_T0_EXTRA_MM = {"C": 9}
WHEEL_MOVE_TURN = {"C": 0.40}
# fw 2.4.7 (config.h): set C's stop allowance from the lower of commanded and measured speed (DRIVE, UNTIL's maximum),
# and its start kick (DRIVE and UNTIL from rest): the start floor until the wheel has turned this many mm on the
# encoders, the running floor for KICK_HOLD_MS, then the PI from there. Sets absent: 0 (A and B, the old start).
WHEEL_STOP_CMD = {"C": 1}
WHEEL_KICK_MM = {"C": 3.0}
WHEEL_CAL_MIN_FRAC, WHEEL_CAL_MAX_FRAC = 0.80, 1.25
YAW_CAL_MIN_FRAC, YAW_CAL_MAX_FRAC = 0.60, 1.50      # WHEELS YAW against the yaw estimate (fw 2.4.0; 0.80 in 2.3.1)
WHEEL_UNCAL_MARGIN = 0.85
# The wheels really on the fake car: true ticks per mm. B's differs from the diameter estimate (2.061) on purpose,
# as a squashed soft tyre would, so the wheel trial has something to measure.
TRUE_TPM = {"A": 2.29, "B": 2.10, "C": 1.70}
# Set C's body really pivots about the rear axle: wheel travel per degree from this effective half-track (a little over
# half the 200 mm rear track, the omni rollers drag), not set A's 175 mm. Other sets: mm_per_deg() (set A's).
TRUE_HALF_TRACK_MM = {"C": 104.0}
TICKS_PER_TURN = 2.29 * math.pi * 67.5   # encoder ticks per wheel turn (motor and gearbox): a wheel turn is this / tpm
LINE_MAX_CHARS = 400
CMD_QUEUE_DEPTH = 16
TX_QUEUE_DEPTH = 16
WHEEL_MIN_SPEED = 165
FAR_MM = 4000
IGNORE_BOTTOM_ROWS = 1
VEL_TABLE_MM_S = [132, 162, 190, 219, 246, 275, 418, 556]
VEL_TABLE_PWM = [160, 165, 170, 175, 180, 185, 210, 235]
# Speed control (config.h, stage 06a)
SPEED_CONTROL = True
SPD_KP = 0.10
SPD_KI = 0.60
SPD_I_MAX_PWM = 40
VEL_PWM_MAX = 255
WHEEL_RUN_MIN_PWM = 150
SPD_MOVING_MM_S = 30
SPD_STOPPED_MS = 200
SPEED_WINDOW_LOOPS = 4
KICK_HOLD_MS = (SPEED_WINDOW_LOOPS + 1) * CONTROL_PERIOD_MS   # fw 2.4.7
KICK_MAX_MM_S = 130 + 30                                       # fw 2.4.7: SPEED_CREEP_MM_S + 30, the kick at creep only
SPEED_ZERO_MS = 200
ENC_GLITCH_TICKS = 12
STALL_MS = 500
STALL_MIN_TICKS = 3
STALL_SLOW_FRAC = 0.25
STALL_SLOW_MS = 500
STALL_GRACE_MS = 300
# Motion commands (stage 06c) and Tier 0 (stage 6d)
PRESETS = {"creep": 130, "slow": 275, "med": 420, "fast": 555}
DRIVE_MAX_MM = 3000
TURN_MAX_DEG = 360
ARC_MIN_RADIUS_MM = 300
ARC_MAX_RADIUS_MM = 5000
UNTIL_MIN_MM = 20
UNTIL_MAX_MM = 2000
DECEL_PER_S = 3.0
SETTLE_MS = 300
COAST_MM_S = [132, 162, 190, 219, 246, 275, 418, 556]
COAST_MM = [5, 6, 8, 9, 10, 12, 18, 25]
DRIVE_TRACK_GAIN = 2.0
DRIVE_TRACK_MAX_FRAC = 0.2
MOTION_TIMEOUT_FACTOR = 2.0
MOTION_TIMEOUT_EXTRA_MS = 1500
MOTION_TIMEOUT_MAX_MS = 20000
UNTIL_CONFIRM_FRAMES = 2
UNTIL_LATENCY_MS = 70
TIER0_LATENCY_MS = 150
TIER0_CONFIRM_FRAMES = 2
DOCK_HARD_STOP_MM = 80
# Gyro-based motion (fw 2.4.0)
GYRO_LATENCY_MS = 8
GYRO_CAP_FRAC = 1.5
GYRO_CAP_EXTRA_MM = 30
HOLD_KP = 6.0
HOLD_KI = 6.0
HOLD_MAX_FRAC = 0.10
# IMU (stage 04)
IMU_PERIOD_MS = 5
IMU_FAIL_LIMIT = 5
IMU_RETRY_MS = 2000
IMU_STILL_MS = 500
IMU_BIAS_BOOT_MS = 2000
IMU_HEADING = True
IMU_ADDR = "0x6A"
IMU_SCALE_DEFAULT, IMU_SCALE_MIN, IMU_SCALE_MAX = 1.0, 0.95, 1.05   # fw 2.4.3 IMU SCALE (config.h)
TIMING_WINDOW_MS = 5000
# Timing fields in ST (timing.h): the fake has no real loop or bus, so fixed numbers in the range robot_v21 is expected
# to show, with IMU_COST added while the IMU is polled. Tests set imu_cost to make the IMU look expensive.
TIMING_BASE = {"lpm": 850, "lpx": 2300, "lgx": 21, "tam": 42, "tax": 92, "trm": 68, "trx": 84, "tfx": 88}
IMU_COST = {"lpm": 15, "lpx": 60, "lgx": 0, "tam": 1, "tax": 2, "trm": 1, "trx": 2, "tfx": 2}
IMU_READ_US = 560
FW = "2.4.1-gyro-fake"
FAILSAFE_STALL_MS = 100         # fw 2.4.8 config.h (failsafe.cpp)
LOOP_WDT_MS = 1000
FAKE_REBOOT_S = 2.0             # the fake's boot after a watchdog reboot (the real one takes about 13 s with WiFi)
MODES = ("IDLE", "REMOTE", "AUTO")


def interp(x, xs, ys):
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x <= xs[i]:
            f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
            return ys[i - 1] + f * (ys[i] - ys[i - 1])
    return ys[-1]


def vel_to_pwm(mm_s):
    """motors.cpp velToPwm: signed mm/s to signed PWM from the stage 02 table."""
    if mm_s == 0:
        return 0
    sign = -1 if mm_s < 0 else 1
    v = min(abs(mm_s), SPEED_FAST_MM_S)
    p = int(round(interp(v, VEL_TABLE_MM_S, VEL_TABLE_PWM) if v > VEL_TABLE_MM_S[0] else VEL_TABLE_PWM[0]))
    return sign * max(WHEEL_MIN_SPEED, min(p, VEL_TABLE_PWM[-1]))


def table_pwm(mm_s):
    """motors.cpp tablePwm: PWM magnitude for |mm/s| from the stage 02 table, no minimum."""
    v = min(abs(mm_s), SPEED_FAST_MM_S)
    return VEL_TABLE_PWM[0] if v <= VEL_TABLE_MM_S[0] else interp(v, VEL_TABLE_MM_S, VEL_TABLE_PWM)


def pwm_to_speed(pwm, scale):
    """Steady wheel speed for a PWM: the stage 02 table, extended below PWM 160 at its first slope."""
    a = abs(pwm)
    if a == 0:
        return 0.0
    v = interp(a, VEL_TABLE_PWM, VEL_TABLE_MM_S) if a >= VEL_TABLE_PWM[0] else \
        max(0.0, VEL_TABLE_MM_S[0] + (a - VEL_TABLE_PWM[0]) * 6.0)
    return (1 if pwm > 0 else -1) * v * scale


class Wheel:
    """One side: motor model, integer encoder ticks with the time of the latest edge, and the firmware's
    edge-timed speed estimate (encoders.cpp estimate())."""
    TAU_S = 0.08
    START_PWM = 155
    STOP_PWM = 140

    def __init__(self, gain=1.0):
        self.gain = gain
        self.v = 0.0                     # true speed, mm/s
        self.pos = 0.0                   # true travel, mm
        self.tpos = 0.0                  # encoder position, ticks (true travel times the true ticks/mm, integrated)
        self.ticks = 0
        self.edge_us = 0
        self.held = None                 # scripted stall: None, or the fraction of normal speed left (0 = still)
        self.wobble = 0.0                # once-per-turn speed ripple, a fraction of the speed (Scene wobble)
        self.turn_mm = 1.0               # true travel per wheel turn
        n = SPEED_WINDOW_LOOPS + 1
        self.cnt, self.edge = [0] * n, [0] * n
        self.head = self.filled = self.hold = 0
        self.last_delta = 0
        self.est = 0.0

    def step(self, pwm, dt, t_us, scale, tpm=TICKS_PER_MM):
        """tpm: true ticks/mm of the wheels on the car. The table speed is set A's: the same PWM turns the wheel at
        the same rate, so a set with fewer ticks per mm (bigger wheels) goes faster in mm/s."""
        target = pwm_to_speed(pwm, scale * self.gain * TICKS_PER_MM / tpm)
        if (abs(self.v) < 1 and abs(pwm) < self.START_PWM) or abs(pwm) < self.STOP_PWM:
            target = 0.0
        if self.held is not None:
            target *= self.held
        self.v += (target - self.v) * min(1.0, dt / self.TAU_S)
        if self.held == 0:
            self.v = 0.0
        old = self.tpos
        v = self.v * (1 + self.wobble * math.sin(2 * math.pi * self.pos / self.turn_mm))
        self.pos += v * dt
        self.tpos += v * dt * tpm
        ticks = math.floor(self.tpos)
        if ticks != self.ticks and self.tpos != old:
            # the latest edge crossed: going forward at tick `ticks`, going backward at `ticks + 1`
            edge_pos = ticks if ticks > self.ticks else ticks + 1
            frac = min(1.0, max(0.0, (edge_pos - old) / (self.tpos - old)))
            self.edge_us = int(t_us - (1 - frac) * dt * 1e6)
            self.ticks = ticks

    def estimate(self, now_us, tpm=TICKS_PER_MM):
        """tpm: the firmware's ticks/mm for the active set (wheels.cpp ticksPerMm)."""
        n = SPEED_WINDOW_LOOPS + 1
        prev = (self.head + n - 1) % n
        delta = self.ticks - self.cnt[prev] if self.filled else 0
        if self.filled and abs(delta - self.last_delta) > ENC_GLITCH_TICKS:
            self.hold = SPEED_WINDOW_LOOPS + 1
        self.last_delta = delta
        self.cnt[self.head], self.edge[self.head] = self.ticks, self.edge_us
        oldest = (self.head + 1) % n
        self.head = oldest
        if self.filled < n:
            self.filled += 1
            self.est = 0.0
            return self.est
        if self.hold:
            self.hold -= 1
            return self.est
        ticks = self.ticks - self.cnt[oldest]
        dt_us = self.edge_us - self.edge[oldest]
        if ticks != 0 and dt_us > 0:
            self.est = ticks / tpm * 1e6 / dt_us
        else:
            since = now_us - self.edge_us
            if since > SPEED_ZERO_MS * 1000:
                self.est = 0.0
            elif since > 0:
                bound = 1e6 / tpm / since
                if abs(self.est) > bound:
                    self.est = bound if self.est > 0 else -bound
        return self.est


class SideCtl:
    """commands.cpp ctlStep: feedforward + PI per side, minimum PWM from rest / running, stall tracker."""

    def __init__(self):
        self.reset()

    def i_pwm(self):
        """motion.cpp motionITermL / R (fw 2.4.5): the integral term in PWM, ST il / ir."""
        return int(round(max(-SPD_I_MAX_PWM, min(SPD_I_MAX_PWM, SPD_KI * self.integ))))

    def reset(self):
        self.integ, self.dir, self.moving, self.slow_since = 0.0, 0, False, 0
        self.stall_mark = self.stall_mark_ms = 0
        self.start_ms = self.fast_ms = 0
        self.start_ticks, self.kicked, self.kick_ms, self.seeded, self.use_kick = 0, False, 0, False, False

    def step(self, target, meas, ticks, now, dt, speed_control=True, ff_scale=1.0, extra=0, run_extra=None,
             kick_ticks=0.0):
        """Returns (signed pwm, stalled). ff_scale: wheels.cpp tableMmS, the feedforward looks the speed up as set A's.
        extra: the active set's PWM offset (fw 2.4.5 wheelPwmExtra), on the feedforward and the start floor;
        run_extra: the running floor's (fw 2.4.6 wheelRunPwmExtra; None: extra, as before). kick_ticks: fw 2.4.7's
        start kick in encoder ticks (DRIVE and UNTIL on set C), 0 for the old start."""
        d = 1 if target > 0 else (-1 if target < 0 else 0)
        if d == 0:
            self.reset()
            return 0, False
        if d != self.dir:
            self.reset()
            self.dir, self.slow_since, self.stall_mark, self.stall_mark_ms = d, now, ticks, now
            self.start_ms = self.fast_ms = now
            self.start_ticks = ticks
            self.use_kick = kick_ticks > 0 and abs(target) <= KICK_MAX_MM_S
        if not self.use_kick:
            kick_ticks = 0.0
        tgt, v = abs(target), d * meas
        if kick_ticks > 0 and not self.kicked and d * (ticks - self.start_ticks) >= kick_ticks:
            self.kicked, self.kick_ms, self.seeded = True, now, False
        hold = kick_ticks > 0 and self.kicked and now - self.kick_ms < KICK_HOLD_MS
        if hold or v >= SPD_MOVING_MM_S:
            self.moving, self.slow_since = True, now
        elif now - self.slow_since > SPD_STOPPED_MS:
            if self.moving and kick_ticks > 0:
                self.kicked, self.start_ticks = False, ticks
            self.moving = False
        stalled = False
        if d * (ticks - self.stall_mark) >= STALL_MIN_TICKS:
            self.stall_mark, self.stall_mark_ms = ticks, now
        elif now - self.stall_mark_ms > STALL_MS:
            stalled = True
        if now - self.start_ms < STALL_GRACE_MS or v >= STALL_SLOW_FRAC * tgt:
            self.fast_ms = now
        elif now - self.fast_ms > STALL_SLOW_MS:
            stalled = True
        if not speed_control:
            return vel_to_pwm(round(target * ff_scale)) + d * extra, stalled
        err = tgt - v
        ff = table_pwm(tgt * ff_scale) + extra
        run_lo = WHEEL_RUN_MIN_PWM + (extra if run_extra is None else run_extra)
        lim = SPD_I_MAX_PWM / SPD_KI
        if kick_ticks > 0:
            if not self.kicked:
                self.integ = 0.0
                return d * int(round(max(ff, WHEEL_MIN_SPEED + extra))), stalled
            if hold:
                self.integ = 0.0
                return d * int(round(run_lo)), stalled
            if not self.seeded:
                self.seeded = True
                self.integ = max(-lim, min(lim, (run_lo - ff - SPD_KP * err) / SPD_KI))
        integ = self.integ + err * dt
        i_term = max(-SPD_I_MAX_PWM, min(SPD_I_MAX_PWM, SPD_KI * integ))
        out = ff + SPD_KP * err + i_term
        lo = run_lo if self.moving else WHEEL_MIN_SPEED + extra
        push_hi, push_lo = out > VEL_PWM_MAX and err > 0, out < lo and err < 0
        if not push_hi and not push_lo:
            lim = SPD_I_MAX_PWM / SPD_KI
            self.integ = max(-lim, min(lim, integ))
        return d * int(round(max(lo, min(VEL_PWM_MAX, out)))), stalled


def coast_mm(mm_s):
    return interp(abs(mm_s), COAST_MM_S, COAST_MM)


def slide_mm(mm_s, ws=None):
    """wheels.cpp wheelSlideMm (fw 2.4.6): the set's slide after the wheels lock at this speed."""
    return WHEEL_SLIDE_MM.get(ws, 0.0) * (abs(mm_s) / 100) ** 2


def stop_mm(mm_s, ws=None):
    """wheels.cpp wheelStopMm (fw 2.4.6): the coast table plus the set's slide."""
    return coast_mm(mm_s) + slide_mm(mm_s, ws)


def stop_dir_mm(mm_s, d, ws=None):
    """wheels.cpp wheelStopDirMm (fw 2.4.7): the slide in forward stops only."""
    return coast_mm(mm_s) if d < 0 else stop_mm(mm_s, ws)


def tier0_scaled_mm(fwd, hard=HARD_STOP_MM, ws=None):
    """motors.cpp tier0ScaledMm (fw 2.4.6: from the hard threshold in force, with the set's slide)."""
    if fwd <= 0:
        return hard
    v = min(fwd, SPEED_FAST_MM_S)
    return round(hard + stop_mm(v, ws) + v * TIER0_LATENCY_MS / 1000)


def mm_per_deg(tpd=TICKS_PER_DEG, tpm=TICKS_PER_MM):
    """wheels.cpp mmPerDegWheel: wheel travel per degree of pivot, from a yaw calibration and ticks/mm. The defaults
    are set A's, which is also the true travel per degree of the fake's body (slip 0)."""
    return tpd / tpm


def half_track_mm(mpd=None):
    return (mm_per_deg() if mpd is None else mpd) * 180 / math.pi


def motion_timeout_ms(kind, preset, a, b, c, mpd=None, move=1.0):
    """motion.cpp motionTimeoutMs. mpd: the active set's wheel travel per degree; move: its moving-turn factor."""
    v = PRESETS[preset]
    mpd = mm_per_deg() if mpd is None else mpd
    path = {"DRIVE": abs(a), "TURN": abs(a) * mpd,
            "ARC": abs(b) * math.pi / 180 * (a + half_track_mm(mpd) / move), "UNTIL": c}[kind]
    return int(min(path / v * 1000 * MOTION_TIMEOUT_FACTOR + MOTION_TIMEOUT_EXTRA_MS, MOTION_TIMEOUT_MAX_MS))


def ramp(v, rem):
    return round(max(PRESETS["creep"], min(v, rem * DECEL_PER_S)))


def track_corr(drift, speed):
    lim = DRIVE_TRACK_MAX_FRAC * abs(speed)
    return max(-lim, min(lim, DRIVE_TRACK_GAIN * drift))


def parse_long(s):
    """firmware parseLong (strtol, base 10): the whole token must be an optionally signed integer."""
    return int(s) if re.fullmatch(r"[+-]?[0-9]+", s) else None


class Scene:
    """What the ToF sees. Background per column, the floor in row 7, scripted obstacles and frame stalls.

    obstacles: (start_s, end_s, dist_mm, first_col, last_col), times from the fake's start. With
    wheels_up=False an obstacle gets closer by the distance driven since it appeared.
    stalls: (start_s, end_s) with no new ToF frame (Tier 0 why=stale after 250 ms).
    wheel_stalls: (start_s, end_s, "L" or "R"[, frac]), that side's wheel held: still, or dragging at frac of its
    normal speed (EVT STALL after 500 ms still, or 500 ms under 25% of target after the 300 ms grace).
    on_stand: the car is on a stand, so the body does not turn when the wheels do (the gyro sees hand turns only).
    hand_turns: (start_s, end_s, deg), the body turned by hand at an even rate, counter-clockwise positive.
    imu_fails: (start_s, end_s) with every IMU read failing.
    slip: wheels down, the share of the wheels' pivot that the body does not turn (soft tyres scrubbing): the gyro
    sees (1 - slip) of what the encoders say. 0 = as set A's yaw calibration.
    wobble: each wheel's speed ripples by this fraction once per wheel turn (an out-of-round tyre), seen by the
    encoders. 0 = round.
    drift: wheels down, the body turns this many degrees (counter-clockwise positive) per metre of mean travel that
    the encoders do not see (a wheel angled outward, a tyre rubbing). 0 = none.
    turn: (pivot, moving), the share of the wheels' turn the body really makes (2026-11-01, set B on the floor, runs
    20261101-090000-demo and -090200-demo): about 1.0 pivoting in place (wheels opposite ways), about 0.15 turning
    while driving forward (both wheels the same way: the soft tyres scrub). Applied per tick on top of slip. (1, 1) =
    as set A's yaw calibration, the default. The body's true heading (FakeEsp32.body_yaw) is what sim_world.Truth
    follows, so the ToF, the simulated tags and the gyro agree.
    nudges: (t_s, "L" or "R"), one stray encoder edge on that side at t_s with the car still (a hand on the car, a
    bump while measuring): the speed estimate then reads about 1 mm/s at the next motor start, which ended a fw 2.4.0
    gyro TURN after a few degrees (run 20261031-090200-s06floor); 2.4.1 bounds the coast time.
    """

    def __init__(self, background=None, floor_mm=550, obstacles=(), stalls=(), wheels_up=True, wheel_stalls=(),
                 on_stand=False, hand_turns=(), imu_fails=(), slip=0.0, wobble=0.0, drift=0.0, nudges=(), turn=(1.0, 1.0)):
        self.background = background or [2000] * 8
        self.floor_mm = floor_mm
        self.obstacles = list(obstacles)
        self.stalls = list(stalls)
        self.wheels_up = wheels_up
        self.wheel_stalls = list(wheel_stalls)
        self.on_stand = on_stand
        self.hand_turns = list(hand_turns)
        self.imu_fails = list(imu_fails)
        self.slip = slip
        self.wobble = wobble
        self.drift = drift
        self.nudges = list(nudges)
        self.turn = (float(turn[0]), float(turn[1]))

    def take_nudges(self, t_s):
        """The stray edges due by t_s, each once."""
        due = [side for t, side in self.nudges if t <= t_s]
        self.nudges = [(t, side) for t, side in self.nudges if t > t_s]
        return due

    def hand_yaw(self, t_s):
        """Degrees the body has been turned by hand by time t_s."""
        out = 0.0
        for a, b, deg in self.hand_turns:
            out += deg * min(1.0, max(0.0, (t_s - a) / (b - a))) if b > a else (deg if t_s >= a else 0.0)
        return out

    def hand_turning(self, t_s):
        return any(a <= t_s < b for a, b, _ in self.hand_turns)

    def imu_failing(self, t_s):
        return any(a <= t_s < b for a, b in self.imu_fails)

    def wheel_held(self, t_s, side):
        """None if that wheel is free, else the fraction of its normal speed it keeps."""
        for a, b, s, *frac in self.wheel_stalls:
            if a <= t_s < b and s == side:
                return frac[0] if frac else 0.0
        return None

    def stalled(self, t_s):
        return any(a <= t_s < b for a, b in self.stalls)

    def frame(self, t_s, travel_at):
        cols = list(self.background)
        for start, end, dist, c0, c1 in self.obstacles:
            if start <= t_s < end:
                d = dist if self.wheels_up else dist - max(0.0, travel_at(start))
                for c in range(c0, c1 + 1):
                    cols[c] = min(cols[c], max(20, int(d)))
        grid = []
        for row in range(8):
            grid += [self.floor_mm if row == 7 else min(FAR_MM, v) for v in cols]
        return grid


class FakeEsp32:
    def __init__(self, scene=None, watchdog_ms=WATCHDOG_MS, speed_scale=1.0, baud=115200, fw=FW, link=None,
                 speed_control=SPEED_CONTROL, gains=(1.02, 1.0), calibrated=True, imu=True, gyro_scale=1.0,
                 gyro_bias_dps=0.0, imu_cost=None, flash=None, mounted=None, boot_ms=0):
        """flash: the ESP32's Preferences "wheels" namespace (set, tA, tB), a dict the caller may keep and pass to
        the next FakeEsp32 to model a reboot. mounted: the wheel set really on the car (default: the saved one).
        boot_ms: still booting for this long: lines are lost, and the boot HELLO (mode=IDLE) comes at the end."""
        self.scene = scene or Scene()
        self.watchdog_ms = watchdog_ms
        self.speed_scale = speed_scale
        self.speed_control = speed_control
        self.calibrated = calibrated            # saved yaw calibration: DRIVE / TURN / ARC / UNTIL need it (no_cal)
        self.flash = {} if flash is None else flash
        self.mounted = mounted or self.wheels   # physical wheels; a swap is fake.mounted = "B" (by hand)
        self.flash_path = None                  # main(): --flash FILE keeps the flash between runs of the fake
        self.wl, self.wr = Wheel(gains[0]), Wheel(gains[1])
        self.ctl_l, self.ctl_r = SideCtl(), SideCtl()
        self.last_ctl = None
        self.byte_s = 10.0 / baud if baud else 0.0
        self.fw = fw
        self.master, slave = pty.openpty()
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self._slave = slave                     # kept open so the pty survives the Pi side closing and reopening
        self.link = link
        if link:
            if os.path.islink(link):
                os.unlink(link)
            os.symlink(self.port, link)
        self.t0 = time.monotonic()
        self.pulled = False                     # Pi TX wire pulled: bytes from the Pi are lost
        self.frozen = False                     # fw 2.4.8 test aid: the ESP32 hung or held in reset: nothing in, nothing out
        self.rst, self.boot_n = "poweron", 1    # fw 2.4.8 HELLO rst= boot= (boot.cpp)
        self.failsafe_trips = 0
        self.mode = "IDLE"
        self.vel = None                         # the motion command in flight (motion.cpp Motion), any kind
        self.dock_armed = False
        self.pose = [0.0, 0.0, 0.0]             # x mm, y mm, heading deg (pose.cpp)
        self.pose_last = None
        self.enc_h = self.gyro_h = 0.0          # ST he / hg (pose.cpp encH / gyroH)
        self.hs = "enc"
        self.imu_on = IMU_HEADING               # IMU ON / OFF
        self.imu_present = imu
        self.imu_state = "init" if imu else "none"
        self.imu_why = "found" if imu else "absent"
        self.imu_reported = self.imu_state
        self.imu_poll = True
        self.imu_bias_valid = False
        self.imu_fail_row = 0
        self.imu_fails = 0
        self.imu_last_try = 0
        self.imu_still_since = 0
        self.imu_last_ticks = (0, 0)
        self.gyro_scale, self.gyro_bias_dps = gyro_scale, gyro_bias_dps
        self.imu_cost = IMU_COST if imu_cost is None else imu_cost
        self.gyro_d = None                      # gyro turn of this tick, deg (None: not ok on both ticks)
        self.gyro_rate = 0.0
        self.gyro_yaw = 0.0                     # imuYaw(): unwrapped, deg, while ok
        self.body_last = None                   # (encoder yaw, hand yaw) at the last tick
        self.body_yaw = 0.0                     # the body's true turn from the wheels (deg, CCW), per Scene.turn
        self.wheel_last = None                  # (wl.pos, wr.pos) at the last IMU tick
        self.frame_count = 0
        self.near_frames = 0
        self.t0_seen = 0
        self.t0_limits = (HARD_STOP_MM, HARD_STOP_MM)
        self.last_hb = 0
        self.brake_until = 0
        self.travel_log = [(0.0, 0.0)]          # (t_s, mean travel mm), for scenes with wheels down
        self.pwm_l = self.pwm_r = 0
        self.frame_ms = None
        self.last_frame_t = -1.0
        self.grid = [FAR_MM] * 64
        self.col_min = [FAR_MM] * 8
        self.min_filtered = self.center = FAR_MM
        self.last_tof_stream = 0
        self.inq = queue.Queue(CMD_QUEUE_DEPTH)
        self.outq = queue.Queue(TX_QUEUE_DEPTH)
        self.dropped_in = self.dropped_out = 0
        self.running = True
        self.boot_ms = boot_ms
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._rx, self._tx, self._control)]
        for th in self.threads:
            th.start()
        if boot_ms:
            threading.Timer(boot_ms / 1000, lambda: self.send(self.hello())).start()
        else:
            self.send(self.hello())

    # ---------------- clocks and output ----------------
    def ms(self):
        return int((time.monotonic() - self.t0) * 1000)

    def send(self, line):
        try:
            self.outq.put_nowait(line)
        except queue.Full:
            self.dropped_out += 1

    def hello(self):
        return (f"HELLO proto=1 fw={self.fw} mode={self.mode} wheels={self.wheels} tpd={self.tpd():.3f} "
                f"ycal={int(self.yaw_cal())} t0lat={TIER0_LATENCY_MS} gscale={self.imu_scale():.4f} "
                f"t0x={WHEEL_T0_EXTRA_MM.get(self.wheels, 0)} slide={WHEEL_SLIDE_MM.get(self.wheels, 0.0):.1f} "   # fw 2.4.6
                f"rst={self.rst} boot={self.boot_n}")                                                                    # fw 2.4.8

    # ---------------- wheel sets (wheels.cpp) ----------------
    @property
    def wheels(self):
        return self.flash.get("set", "A")

    def wheel_estimate(self, ws):
        if ws == "C":
            return WHEEL_C_TPM_SEED
        return TICKS_PER_MM * WHEEL_DIAMETER_MM["A"] / WHEEL_DIAMETER_MM[ws]

    def wheel_tpm(self, ws=None):
        ws = ws or self.wheels
        return self.flash.get("t" + ws) or self.wheel_estimate(ws)

    def wheel_cal(self, ws=None):
        ws = ws or self.wheels
        return ws == "A" or bool(self.flash.get("t" + ws))

    def yaw_tpd(self, ws=None):
        """wheels.cpp wheelYawTpd: the saved value, else for set A the "car" calibration; 0 = none."""
        ws = ws or self.wheels
        return self.flash.get("d" + ws) or (TICKS_PER_DEG if ws == "A" and self.calibrated else 0.0)

    def yaw_estimate(self, ws=None):
        ws = ws or self.wheels
        if ws == "C":
            return self.wheel_tpm(ws) * WHEEL_C_HALF_TRACK_MM * math.pi / 180
        return TICKS_PER_DEG * self.wheel_tpm(ws) / self.wheel_tpm("A")

    def yaw_cal(self, ws=None):
        return self.yaw_tpd(ws) > 0

    def tpd(self):
        """wheels.cpp ticksPerDegActive: the active set's yaw calibration, else its estimate."""
        return self.yaw_tpd() if self.yaw_cal() else self.yaw_estimate()

    def mpd(self):
        """wheels.cpp mmPerDegWheel."""
        return mm_per_deg(self.tpd(), self.wheel_tpm())

    def table_scale(self):
        return self.wheel_tpm() / self.wheel_tpm("A")

    def _tx(self):
        while self.running:
            try:
                line = self.outq.get(timeout=0.05)
            except queue.Empty:
                continue
            if self.frozen:                     # hung or in reset: says nothing
                continue
            data = (line + "\n").encode()
            try:
                os.write(self.master, data)
            except OSError:
                return
            time.sleep(len(data) * self.byte_s)

    # ---------------- input (comm task) ----------------
    def _rx(self):
        buf, overflow = bytearray(), False
        while self.running:
            r, _, _ = select.select([self.master], [], [], 0.05)
            if not r:
                continue
            try:
                data = os.read(self.master, 4096)
            except OSError:
                return
            if self.pulled or self.frozen or self.ms() < self.boot_ms:   # wire pulled, hung, booting: lost
                continue
            for ch in data:
                if ch == 13:
                    continue
                if ch == 10:
                    if buf or overflow:
                        try:
                            self.inq.put_nowait((buf.decode("ascii", "replace"), overflow, self.ms()))
                        except queue.Full:
                            self.dropped_in += 1
                    buf, overflow = bytearray(), False
                elif len(buf) < LINE_MAX_CHARS:
                    buf.append(ch)
                else:
                    overflow = True

    # ---------------- control loop ----------------
    def _control(self):
        nxt = time.monotonic()
        last = self.ms()
        while self.running:
            nxt += CONTROL_PERIOD_MS / 1000
            time.sleep(max(0.0, nxt - time.monotonic()))
            now = self.ms()
            self._wheels(now - last)
            last = now
            self.tick(now)

    def _wheels(self, dt_ms):
        dt = dt_ms / 1000
        t_s = time.monotonic() - self.t0
        t_us = int(t_s * 1e6)
        self.wl.held = self.scene.wheel_held(t_s, "L")
        self.wr.held = self.scene.wheel_held(t_s, "R")
        true_tpm = TRUE_TPM[self.mounted]
        for w in (self.wl, self.wr):
            w.wobble, w.turn_mm = self.scene.wobble, TICKS_PER_TURN / true_tpm
        self.wl.step(self.pwm_l, dt, t_us, self.speed_scale, true_tpm)
        self.wr.step(self.pwm_r, dt, t_us, self.speed_scale, true_tpm)
        for side in self.scene.take_nudges(t_s):        # a stray edge: one tick, the wheel does not move
            w = self.wl if side == "L" else self.wr
            w.tpos += 1
            w.ticks, w.edge_us = math.floor(w.tpos), t_us
        self.wl.estimate(t_us, self.wheel_tpm())    # speedUpdate(), once per control cycle
        self.wr.estimate(t_us, self.wheel_tpm())
        self.travel_log.append((t_s, (self.wl.pos + self.wr.pos) / 2))
        if len(self.travel_log) > 100000:
            del self.travel_log[:50000]

    def travel_since(self, t_s):
        """Mean travel since time t_s (for obstacles that get closer when the wheels are down)."""
        base = next((d for t, d in self.travel_log if t >= t_s), self.travel_log[-1][1])
        return self.travel_log[-1][1] - base

    def tick(self, now):
        self.tof_update(now)
        while True:
            try:
                text, overflow, rx_ms = self.inq.get_nowait()
            except queue.Empty:
                break
            self.line(text, overflow, rx_ms, now)
        self.watchdog(now)
        hard = scaled = HARD_STOP_MM
        if self.mode != "AUTO":
            left, right = self.remote_step(now)
            if self.mode == "REMOTE":
                hard, scaled = self.tier0_limits()
        else:
            left = right = 0
        self.t0_limits = (hard, scaled)
        brake = left == 0 and right == 0 and self.brake_until - now > 0
        if self.frame_count != self.t0_seen:             # motors.cpp driveMotors: frames in a row under scaled
            self.t0_seen = self.frame_count
            self.near_frames = self.near_frames + 1 if self.min_filtered < scaled else 0
        t0 = None
        fwd = left > 0 or right > 0
        if self.frame_age(now) > STALE_FRAME_MS:
            left = right = 0
            t0 = "stale"
        elif fwd and (self.min_filtered < hard or (scaled > hard and self.near_frames >= TIER0_CONFIRM_FRAMES)):
            left = right = 0
            t0 = "near"
        if brake:
            left = right = 0
        self.pwm_l, self.pwm_r = left, right
        if t0 and self.vel and not self.vel["settling"]:
            self.vel_end(now, "TIER0", why=t0, t0_mm=hard if self.min_filtered < hard else scaled)
            self.brake_until = now + BRAKE_HOLD_MS
        self.imu_step(now)
        self.pose_update()
        self.tof_stream(now)
        self.imu_events(now)

    # ---------------- IMU (imu.cpp) ----------------
    def imu_step(self, now):
        """One control tick of the IMU task (it reads every 5 ms; here the tick's reads at once)."""
        t_s = (time.monotonic() - self.t0)
        ticks = (self.wl.ticks, self.wr.ticks)
        pos = (self.wl.pos, self.wr.pos)
        if self.wheel_last is not None:         # the body's true turn, tick by tick: pivoting or moving (Scene.turn)
            dl, dr = pos[0] - self.wheel_last[0], pos[1] - self.wheel_last[1]
            f = self.scene.turn[0] if dl * dr < 0 else self.scene.turn[1]
            hw = TRUE_HALF_TRACK_MM.get(self.mounted)
            mpd = hw * math.pi / 180 if hw else mm_per_deg()
            self.body_yaw += (dr - dl) / 2 / mpd * (1 - self.scene.slip) * f
            self.body_yaw += self.scene.drift * (dl + dr) / 2 / 1000
        self.wheel_last = pos
        body = (0.0 if self.scene.on_stand else self.body_yaw, self.scene.hand_yaw(t_s))
        d_true = 0.0 if self.body_last is None else (body[0] - self.body_last[0]) + (body[1] - self.body_last[1])
        self.body_last = body
        if ticks != self.imu_last_ticks or self.scene.hand_turning(t_s):   # moving (a hand turn: not quiet)
            self.imu_last_ticks = ticks
            self.imu_still_since = now
        was_ok = self.imu_state == "ok"
        self.gyro_d = None
        st = self.imu_state
        if st == "paused":
            return
        if st in ("none", "bad"):
            if (self.imu_present and not self.scene.imu_failing(t_s)
                    and now - self.imu_last_try >= IMU_RETRY_MS):
                self.imu_last_try = now
                self.imu_fail_row = 0
                self.set_imu("ok" if self.imu_bias_valid else "init", "recovered")
            return
        if self.scene.imu_failing(t_s):
            self.imu_fail_row += CONTROL_PERIOD_MS // IMU_PERIOD_MS
            self.imu_fails += CONTROL_PERIOD_MS // IMU_PERIOD_MS
            if self.imu_fail_row >= IMU_FAIL_LIMIT:
                self.imu_last_try = now
                self.set_imu("bad", "reads")
            return
        self.imu_fail_row = 0
        if st == "init":
            if now - self.imu_still_since >= IMU_STILL_MS + IMU_BIAS_BOOT_MS:
                self.imu_bias_valid = True
                self.set_imu("ok", "bias_ready")
            return
        d = (d_true * self.gyro_scale + self.gyro_bias_dps * CONTROL_PERIOD_MS / 1000) * self.imu_scale()
        self.gyro_rate = d * 1000 / CONTROL_PERIOD_MS
        if was_ok:
            self.gyro_d = d
            self.gyro_yaw += d

    def imu_scale(self):
        """fw 2.4.3 imuScale(): IMU SCALE, saved in flash (key gs), 1.0 when none."""
        return self.flash.get("gs", IMU_SCALE_DEFAULT)

    def gyro_ready(self):
        """motion.cpp motionGyroReady: the IMU healthy and IMU ON."""
        return self.imu_state == "ok" and self.imu_on

    def set_imu(self, state, why):
        self.imu_state, self.imu_why = state, why

    def imu_events(self, now):
        """commands.cpp imuEvents: EVT 0 IMU on every state change."""
        if self.imu_state != self.imu_reported:
            self.imu_reported = self.imu_state
            self.send(f"EVT 0 IMU ok={int(self.imu_state == 'ok')} state={self.imu_state} why={self.imu_why} ms={now}")

    def timing(self):
        polled = self.imu_state not in ("none", "paused")
        out = {k: v + (self.imu_cost.get(k, 0) if polled else 0) for k, v in TIMING_BASE.items()}
        if self.ms() < TIMING_WINDOW_MS:
            out = {k: 0 for k in out}
        out["irx"], out["irn"] = (IMU_READ_US, TIMING_WINDOW_MS // IMU_PERIOD_MS) if polled else (0, 0)
        return out

    # ---------------- ToF ----------------
    def frame_age(self, now):
        return 0xFFFFFFFF if self.frame_ms is None else now - self.frame_ms

    def tof_update(self, now):
        t_s = now / 1000
        if self.scene.stalled(t_s) or t_s - self.last_frame_t < 1 / 15:     # about 15 frames per second
            return
        self.last_frame_t = t_s
        self.frame_ms = now
        self.grid = self.scene.frame(t_s, self.travel_since)
        self.frame_count += 1
        cols = [FAR_MM] * 8
        for row in range(8 - IGNORE_BOTTOM_ROWS):
            for c in range(8):
                v = self.grid[row * 8 + c] or FAR_MM          # ZERO_MEANS_FAR
                cols[c] = min(cols[c], min(v, FAR_MM))
        self.col_min = cols
        self.center = min(cols[2:6])
        self.min_filtered = min(cols)

    def tof_stream(self, now):
        if self.mode != "REMOTE" or now - self.last_tof_stream < TOF_STREAM_MS:
            return
        self.last_tof_stream = now
        if self.frame_age(now) > STALE_FRAME_MS:
            return
        self.send(f"TOF ms={now} l={min(self.col_min[0:4])} c={self.center} r={min(self.col_min[4:8])}")

    # ---------------- pose (pose.cpp) ----------------
    def pose_update(self):
        l, r = self.wl.ticks, self.wr.ticks
        if self.pose_last is None:
            self.pose_last = (l, r)
            return
        dl, dr = l - self.pose_last[0], r - self.pose_last[1]
        self.pose_last = (l, r)
        ds = (dl + dr) / 2 / self.wheel_tpm()
        dh_enc = (dr - dl) / 2 / self.tpd() if self.calibrated else 0.0
        self.enc_h = wrap_deg(self.enc_h + dh_enc)
        if self.gyro_d is not None:
            self.gyro_h = wrap_deg(self.gyro_h + self.gyro_d)
        use = self.gyro_d is not None and self.imu_on
        self.hs = "gyro" if use else "enc"
        dh = self.gyro_d if use else dh_enc
        mid = math.radians(self.pose[2] + dh / 2)
        self.pose[0] += ds * math.cos(mid)
        self.pose[1] += ds * math.sin(mid)
        self.pose[2] = wrap_deg(self.pose[2] + dh)

    # ---------------- motion commands (motion.cpp) ----------------
    def measured(self):
        v = self.vel
        dl, dr = self.wl.ticks - v["l0"], self.wr.ticks - v["r0"]
        return dl, dr, (dl + dr) / 2 / self.wheel_tpm(), (dr - dl) / 2 / self.tpd()

    def travel_mm(self):
        return self.measured()[2]

    def vel_end(self, now, kind, why=None, t0_mm=0):
        """motion.cpp finish(): the one EVT of the command in flight."""
        v, self.vel = self.vel, None
        if not v:
            return
        dl, dr = self.wl.ticks - v["l0"], self.wr.ticks - v["r0"]
        dist = round((dl + dr) / 2 / self.wheel_tpm())
        de_f = (dr - dl) / 2 / self.tpd()                              # counter-clockwise positive
        self.track_source(v, de_f)
        deg, tail = round(self.move_deg(v, de_f)), f"hs={v['src']} de={round(de_f)}"
        if kind == "TIER0":
            self.send(f"EVT {v['seq']} TIER0 dist={dist} deg={deg} center={self.center} ms={now} why={why} t0={t0_mm} "
                      f"min={self.min_filtered} {tail}")
        elif kind == "DONE" and v["kind"] == "UNTIL":
            self.send(f"EVT {v['seq']} DONE dist={dist} deg={deg} ms={now} why={v['why'] or 'max'} {tail}")
        else:
            self.send(f"EVT {v['seq']} {kind} dist={dist} deg={deg} ms={now} {tail}")

    def track_source(self, v, enc_deg):
        """motion.cpp trackSource: follow the gyro while ready; when it goes, finish from its last heading."""
        if v["src"] != "gyro":
            return
        if self.gyro_ready():
            v["gyro_deg"], v["enc_deg"] = self.gyro_yaw - v["yaw0"], enc_deg
            return
        v["src"], v["deg_at_loss"], v["enc_at_loss"] = "lost", v["gyro_deg"], v["enc_deg"]

    @staticmethod
    def move_deg(v, enc_deg):
        f = v.get("move", 1.0) if v["kind"] == "ARC" else 1.0      # fw 2.4.6: ARC on the encoders, the moving share
        if v["src"] == "gyro":
            return v["gyro_deg"]
        if v["src"] == "lost":
            return v["deg_at_loss"] + f * (enc_deg - v["enc_at_loss"])
        return f * enc_deg

    def motion_cancel(self, now):
        if self.vel:
            self.vel_end(now, "DONE" if self.vel["settling"] else "CANCELLED")

    def motion_start(self, now, kind, seq, preset, dock, a, b=0, c=0):
        self.motion_cancel(now)
        self.vel = dict(kind=kind, seq=seq, preset=preset, dock=dock, a=a, b=b, c=c, start=now,
                        limit=c if kind == "VEL" else motion_timeout_ms(kind, preset, a, b, c, self.mpd(),
                                                                        self.move_turn()),
                        l0=self.wl.ticks, r0=self.wr.ticks, settling=False, settle_ms=0, tl=0, tr=0,
                        ratio=max(0.0, (a - self.half_track_move()) / (a + self.half_track_move())) if kind == "ARC"
                        else 0.0, move=self.move_turn(), cap_diff=kind == "ARC" and self.move_turn() < 1.0,
                        until_frames=0, until_seen=self.frame_count, why=None,
                        src="gyro" if self.gyro_ready() else "enc", yaw0=self.gyro_yaw, gyro_deg=0.0, enc_deg=0.0,
                        deg_at_loss=0.0, enc_at_loss=0.0, hold_i=0.0, cap=0.0)
        v = self.vel
        if v["src"] == "gyro" and kind == "TURN":
            v["cap"] = abs(a) * self.mpd() * GYRO_CAP_FRAC + GYRO_CAP_EXTRA_MM
        if v["src"] == "gyro" and kind == "ARC":
            span = self.half_track_move() if v["cap_diff"] else a + self.half_track()
            v["cap"] = abs(b) * math.pi / 180 * span * GYRO_CAP_FRAC + GYRO_CAP_EXTRA_MM

    def half_track(self):
        return half_track_mm(self.mpd())

    def move_turn(self):
        """wheels.cpp wheelMoveTurn (fw 2.4.6)."""
        return WHEEL_MOVE_TURN.get(self.wheels, 1.0)

    def half_track_move(self):
        """motion.cpp halfTrackMoveMm (fw 2.4.6): ARC's half-track while moving."""
        return self.half_track() / self.move_turn()

    def settle(self, now, why=None):
        v = self.vel
        v["settling"], v["settle_ms"], v["tl"], v["tr"] = True, now, 0, 0
        if why:
            v["why"] = why
        self.brake_until = now + SETTLE_MS

    def tier0_limits(self):
        """motion.cpp motionTier0."""
        v = self.vel
        dock = bool(v and v["dock"])
        hard = (DOCK_HARD_STOP_MM if dock else HARD_STOP_MM) + WHEEL_T0_EXTRA_MM.get(self.wheels, 0)   # fw 2.4.6
        fwd = max(self.wl.est, self.wr.est)
        if not self.wheel_cal():                         # wheels.cpp tier0SpeedMmS: as if faster on a guess
            fwd /= WHEEL_UNCAL_MARGIN
        if v and not v["settling"]:
            fwd = max(fwd, v["tl"], v["tr"])
        return hard, hard if dock else tier0_scaled_mm(fwd, hard, self.wheels)

    def remote_step(self, now):
        """commands.cpp remoteStep / motion.cpp motionStep: called every cycle outside AUTO; drives only in REMOTE."""
        dt = (now - self.last_ctl) / 1000 if self.last_ctl is not None else CONTROL_PERIOD_MS / 1000
        self.last_ctl = now
        out = self._drive(now, dt) if self.mode == "REMOTE" else (0, 0)
        if not self.vel or self.vel["settling"]:
            self.ctl_l.reset()
            self.ctl_r.reset()
        return out

    def _straight(self, s, h, dt):
        """motion.cpp straight: hold the start heading. Gyro: PI; encoders and lost: the stage 06c track trim."""
        v = self.vel
        if v["src"] == "gyro":
            lim = HOLD_MAX_FRAC * abs(s)
            if HOLD_KI > 0:
                v["hold_i"] = max(-lim / HOLD_KI, min(lim / HOLD_KI, v["hold_i"] + h * dt))
            corr = max(-lim, min(lim, -(HOLD_KP * h + HOLD_KI * v["hold_i"])))
        else:
            corr = track_corr(-h * self.mpd(), s)
        v["tl"], v["tr"] = round(s - corr), round(s + corr)

    def _coast_deg(self, spd):
        v = self.vel
        if v["src"] == "gyro":
            sp = max(spd, COAST_MM_S[0])        # fw 2.4.1: never under the table's slowest point (stale start estimate)
            return abs(self.gyro_rate) * (coast_mm(sp) / sp + GYRO_LATENCY_MS / 1000)
        per = self.mpd() if v["kind"] == "TURN" else math.pi / 180 * (v["a"] + self.half_track_move())
        return coast_mm(spd) / per

    def _cap_reached(self, dl, dr, d):
        v = self.vel
        if v["cap"] <= 0:
            return False
        if v["kind"] == "TURN":
            mm = (abs(dl) + abs(dr)) / 2 / self.wheel_tpm()
        elif v.get("cap_diff"):                     # fw 2.4.6: half the wheels' travel difference
            mm = abs(dr - dl) / 2 / self.wheel_tpm()
        else:
            mm = abs(dr if d > 0 else dl) / self.wheel_tpm()
        return mm >= v["cap"]

    def _drive(self, now, dt):
        v = self.vel
        if v and v["settling"] and now - v["settle_ms"] >= SETTLE_MS:
            self.vel_end(now, "DONE")
            v = None
        if not v or v["settling"]:
            return 0, 0
        dl, dr, dist, deg = self.measured()
        self.track_source(v, deg)
        h = self.move_deg(v, deg)
        ran = now - v["start"]
        spd = max(abs(self.wl.est), abs(self.wr.est))
        k = v["kind"]
        p = PRESETS.get(v["preset"], 0)
        if k == "VEL":
            if ran >= v["limit"]:
                self.vel_end(now, "DONE")
                self.brake_until = now + BRAKE_HOLD_MS
                return 0, 0
            if v["a"] + v["b"] < 0 and self.cap_travel(abs(dist)) >= BACKWARD_CAP_MM:
                self.vel_end(now, "DONE")
                self.brake_until = now + BRAKE_HOLD_MS
                return 0, 0
            v["tl"], v["tr"] = v["a"], v["b"]
        elif ran >= v["limit"]:
            self.vel_end(now, "TIMEOUT")
            self.brake_until = now + BRAKE_HOLD_MS
            return 0, 0
        elif k == "DRIVE":
            d = 1 if v["a"] > 0 else -1
            rem = abs(v["a"]) - d * dist
            s_cmd = ramp(p, rem)
            stop_v = min(spd, s_cmd) if WHEEL_STOP_CMD.get(self.wheels) else spd       # fw 2.4.7
            if d < 0 and self.cap_travel(-dist) >= BACKWARD_CAP_MM or rem <= stop_dir_mm(stop_v, d, self.wheels):
                self.settle(now)
                return 0, 0
            self._straight(d * s_cmd, h, dt)
        elif k == "UNTIL":
            if self.frame_count != v["until_seen"]:
                v["until_seen"] = self.frame_count
                trig = v["a"] + stop_mm(spd, self.wheels) + spd * UNTIL_LATENCY_MS / 1000
                v["until_frames"] = v["until_frames"] + 1 if self.center < trig else 0
            if v["until_frames"] >= UNTIL_CONFIRM_FRAMES:
                self.settle(now, "tof")
                return 0, 0
            rem = v["c"] - dist
            s_cmd = ramp(p, min(rem, max(self.center - v["a"], 0.0)))
            stop_v = min(spd, s_cmd) if WHEEL_STOP_CMD.get(self.wheels) else spd       # fw 2.4.7
            if rem <= stop_mm(stop_v, self.wheels):
                self.settle(now, "max")
                return 0, 0
            self._straight(s_cmd, h, dt)
        elif k == "TURN":
            d = 1 if v["a"] > 0 else -1
            rem_deg = abs(v["a"]) - d * h
            if self._cap_reached(dl, dr, d):
                self.vel_end(now, "TIMEOUT")
                self.brake_until = now + BRAKE_HOLD_MS
                return 0, 0
            if rem_deg <= self._coast_deg(spd):
                self.settle(now)
                return 0, 0
            sp = ramp(p, rem_deg * self.mpd())
            corr = track_corr((dl + dr) / 2 / self.wheel_tpm(), sp)
            v["tl"], v["tr"] = round(-d * sp - corr), round(d * sp - corr)
        else:                                   # ARC
            d = 1 if v["b"] > 0 else -1
            rem_deg = abs(v["b"]) - d * h
            if self._cap_reached(dl, dr, d):
                self.vel_end(now, "TIMEOUT")
                self.brake_until = now + BRAKE_HOLD_MS
                return 0, 0
            if rem_deg <= self._coast_deg(spd):
                self.settle(now)
                return 0, 0
            outer = ramp(p, rem_deg * math.pi / 180 * (v["a"] + self.half_track_move()))
            inner = round(outer * v["ratio"])
            v["tl"], v["tr"] = (inner, outer) if d > 0 else (outer, inner)
        ff = self.table_scale()
        ex = WHEEL_PWM_EXTRA.get(self.wheels, 0)
        rx = WHEEL_RUN_PWM_EXTRA.get(self.wheels, 0)
        kt = WHEEL_KICK_MM.get(self.wheels, 0.0) * self.wheel_tpm() if k in ("DRIVE", "UNTIL") else 0.0   # fw 2.4.7
        left, st_l = self.ctl_l.step(v["tl"], self.wl.est, self.wl.ticks, now, dt, self.speed_control, ff, ex, rx, kt)
        right, st_r = self.ctl_r.step(v["tr"], self.wr.est, self.wr.ticks, now, dt, self.speed_control, ff, ex, rx, kt)
        if st_l or st_r:
            self.vel_end(now, "STALL")
            self.brake_until = now + BRAKE_HOLD_MS
            return 0, 0
        return left, right

    def cap_travel(self, mm):
        """wheels.cpp backwardCapTravelMm: on a guess, as if each tick were longer."""
        return mm if self.wheel_cal() else mm / WHEEL_UNCAL_MARGIN

    # ---------------- modes and watchdog ----------------
    def set_mode(self, m, now):
        self.motion_cancel(now)
        self.dock_armed = False
        self.mode = m
        if m == "REMOTE":
            self.last_hb = now
        self.brake_until = now + BRAKE_HOLD_MS
        self.send(self.hello())

    def watchdog(self, now):
        if self.mode != "REMOTE" or now - self.last_hb <= self.watchdog_ms:
            return
        self.motion_cancel(now)
        self.send(f"EVT 0 WATCHDOG ms={now}")
        self.set_mode("IDLE", now)

    # ---------------- commands (commands.cpp handleLine / handleCommand) ----------------
    def line(self, text, overflow, rx_ms, now):
        s = text.strip(" \t")
        if not s and not overflow:
            return
        if s.upper() == "HB":
            self.last_hb = rx_ms
            return
        if not s[:1].isdigit():
            return                              # PI port: no sequence ID, dropped
        tok = s.split()
        too_many = len(tok) > 8
        seq = parse_long(tok[0])
        if seq is None or not 1 <= seq <= 65535:
            return                              # no valid sequence ID: dropped, no reply
        self.last_hb = rx_ms                    # any line with a readable sequence ID feeds the watchdog
        if overflow or too_many:
            return self.send(f"REJ {seq} bad_args")
        if len(tok) < 2:
            return self.send(f"REJ {seq} bad_verb")
        verb, arg = tok[1].upper(), tok[2:8]
        if verb == "MODE":
            if len(arg) != 1 or arg[0].upper() not in MODES:
                return self.send(f"REJ {seq} bad_args")
            self.send(f"ACK {seq}")
            self.set_mode(arg[0].upper(), now)
        elif verb in ("VEL", "DRIVE", "TURN", "ARC", "UNTIL"):
            self.motion_cmd(seq, verb, arg, now)
        elif verb in ("STOP", "BRAKE"):
            if arg:
                return self.send(f"REJ {seq} bad_args")
            self.send(f"ACK {seq}")
            self.motion_cancel(now)
            self.dock_armed = False
            self.brake_until = now + BRAKE_HOLD_MS if verb == "BRAKE" else now
        elif verb == "DOCK":
            if len(arg) != 1 or arg[0].upper() not in ("ON", "OFF"):
                return self.send(f"REJ {seq} bad_args")
            if self.mode != "REMOTE":
                return self.send(f"REJ {seq} mode")
            self.send(f"ACK {seq}")
            self.dock_armed = arg[0].upper() == "ON"
        elif verb == "POSE":
            vals = [parse_long(a) for a in arg[1:]]
            if len(arg) == 1 and arg[0].upper() == "RESET":
                self.pose = [0.0, 0.0, 0.0]
            elif (len(arg) == 4 and arg[0].upper() == "SET" and None not in vals and abs(vals[0]) <= 100000
                  and abs(vals[1]) <= 100000 and abs(vals[2]) <= 3600):
                self.pose = [float(vals[0]), float(vals[1]), wrap_deg(vals[2])]
            else:
                return self.send(f"REJ {seq} bad_args")
            self.enc_h = self.gyro_h = self.pose[2]
            self.send(f"ACK {seq}")
        elif verb == "IMU" and len(arg) == 2 and arg[0].upper() == "SCALE":
            try:
                f = float(arg[1])
            except ValueError:
                f = float("nan")
            if not IMU_SCALE_MIN <= f <= IMU_SCALE_MAX:
                return self.send(f"REJ {seq} bad_args")
            if self.mode == "AUTO":
                return self.send(f"REJ {seq} mode")
            if self.vel:
                return self.send(f"REJ {seq} busy")
            self.flash["gs"] = f
            self.save_flash()
            self.send(f"ACK {seq}")
        elif verb == "IMU":
            a = [x.upper() for x in arg]
            if a in (["ON"], ["OFF"]):
                self.imu_on = a[0] == "ON"
            elif a == ["ZERO"]:
                self.gyro_h = 0.0
            elif a in (["POLL", "ON"], ["POLL", "OFF"]):
                on = a[1] == "ON"
                if on != self.imu_poll:
                    self.imu_poll = on
                    if not on:
                        self.set_imu("paused", "poll_off")
                    elif self.imu_present:
                        self.set_imu("ok" if self.imu_bias_valid else "init", "poll_on")
                    else:
                        self.set_imu("none", "poll_on")
            else:
                return self.send(f"REJ {seq} bad_args")
            self.send(f"ACK {seq}")
        elif verb == "WHEELS":
            a = [x.upper() for x in arg]
            ws, tpm = None, None
            if len(a) == 1 and a[0] in ("A", "B", "C"):
                ws = a[0]
            elif len(a) == 3 and a[0] in ("CAL", "YAW") and a[1] in ("A", "B", "C"):
                try:
                    tpm = float(arg[2])
                    ws = a[1] if math.isfinite(tpm) else None
                except ValueError:
                    pass
            if ws is None:
                return self.send(f"REJ {seq} bad_args")
            if self.mode == "AUTO":
                return self.send(f"REJ {seq} mode")
            if self.vel:
                return self.send(f"REJ {seq} busy")
            if tpm is not None and a[0] == "YAW":
                if not self.calibrated:
                    return self.send(f"REJ {seq} no_cal")
                est = self.yaw_estimate(ws)
                if tpm != 0 and not est * YAW_CAL_MIN_FRAC <= tpm <= est * YAW_CAL_MAX_FRAC:
                    return self.send(f"REJ {seq} bad_args")
                self.flash["d" + ws] = tpm
            elif tpm is not None:
                est = self.wheel_estimate(ws)
                if tpm != 0 and not est * WHEEL_CAL_MIN_FRAC <= tpm <= est * WHEEL_CAL_MAX_FRAC:
                    return self.send(f"REJ {seq} bad_args")
                self.flash["t" + ws] = tpm
            else:
                self.flash["set"] = ws
            self.save_flash()
            self.send(f"ACK {seq}")
        elif verb == "STATUS":
            if arg:
                return self.send(f"REJ {seq} bad_args")
            self.send(f"ACK {seq}")
            v = self.vel
            hard, scaled = self.tier0_limits() if self.mode == "REMOTE" else (HARD_STOP_MM, HARD_STOP_MM)
            dock = int(self.dock_armed or bool(v and v["dock"]))
            x, y, h = (int(math.floor(q + 0.5)) if q >= 0 else -int(math.floor(-q + 0.5)) for q in self.pose)
            tm = self.timing()
            self.send(f"ST ms={now} mode={self.mode} cmd={v['seq'] if v else 0} x={x} y={y} h={h} "
                      f"vl={round(self.wl.est)} vr={round(self.wr.est)} preset={(v and v['preset']) or 'none'} "
                      f"dock={dock} t0={max(hard, scaled)} he={self.enc_h:.1f} hg={self.gyro_h:.1f} hs={self.hs} "
                      f"imu={self.imu_state} imuon={int(self.imu_on)} gz={self.gyro_rate:.1f} gb=0.000 "
                      f"i2c={'0x33,' + IMU_ADDR if self.imu_present else '0x33'} "
                      + " ".join(f"{k}={tm[k]}" for k in ("lpm", "lpx", "lgx", "tam", "tax", "trm", "trx", "tfx",
                                                         "irx", "irn"))
                      + f" ifl={self.imu_fails} isat=0 wheels={self.wheels} tpm={self.wheel_tpm():.3f} "
                      f"wcal={int(self.wheel_cal())} el={self.wl.ticks} er={self.wr.ticks} tpd={self.tpd():.3f} "
                      f"ycal={int(self.yaw_cal())} gs={self.imu_scale():.4f} pl={self.pwm_l} pr={self.pwm_r} "
                      f"il={self.ctl_l.i_pwm()} ir={self.ctl_r.i_pwm()}")
        elif verb == "FAILSAFE":                # fw 2.4.8 commands.cpp: the loop stalls on purpose (failsafe.cpp)
            ms = parse_long(arg[1]) if len(arg) == 2 and arg[0].upper() == "TEST" else None
            if ms is None or not 1 <= ms <= 3000:
                return self.send(f"REJ {seq} bad_args")
            self.send(f"ACK {seq}")
            time.sleep(min(ms, LOOP_WDT_MS) / 1000)     # the control thread stalls, as loop() does
            if ms >= LOOP_WDT_MS:                       # the task watchdog: pins LOW, panic, reboot
                self.pwm_l = self.pwm_r = 0
                self.frozen = True
                self.vel = None
                self.mode, self.dock_armed = "IDLE", False
                self.rst, self.boot_n = "task_wdt", self.boot_n + 1

                def boot():
                    self.frozen = False
                    self.send(self.hello())
                threading.Timer(FAKE_REBOOT_S, boot).start()
            elif ms >= FAILSAFE_STALL_MS:               # the failsafe interrupt: pins LOW, then EVT 0 FAILSAFE, IDLE
                self.pwm_l = self.pwm_r = 0
                self.failsafe_trips += 1
                now = self.ms()
                self.send(f"EVT 0 FAILSAFE ms={now} stall={ms} trips={self.failsafe_trips}")
                self.set_mode("IDLE", now)
        elif verb == "GRID":
            if arg:
                return self.send(f"REJ {seq} bad_args")
            self.send(f"ACK {seq}")
            self.send(f"GRID ms={now} " + ",".join(str(x) for x in self.grid))
        else:
            self.send(f"REJ {seq} bad_verb")

    def motion_cmd(self, seq, verb, arg, now):
        """commands.cpp handleMotion: bad_args, mode, dock_needs_creep, backward_cap, no_cal, uncalibrated (ticks/mm,
        then TURN and ARC the yaw calibration unless the gyro is ready, fw 2.4.0), in that order."""
        dock = self.dock_armed
        self.dock_armed = False
        vals = [parse_long(a) for a in arg]
        pre = lambda i: arg[i].lower() if len(arg) > i and arg[i].lower() in PRESETS else None  # noqa: E731
        preset, a, b, c, backward, ok = None, 0, 0, 0, False, False
        if verb == "VEL":
            ok = len(arg) == 3 and None not in vals and 1 <= vals[2] <= VEL_MAX_MS
            if ok:
                a = max(-SPEED_FAST_MM_S, min(SPEED_FAST_MM_S, vals[0]))
                b = max(-SPEED_FAST_MM_S, min(SPEED_FAST_MM_S, vals[1]))
                c = vals[2]
                backward = -(a + b) * 0.5 * c / 1000 > BACKWARD_CAP_MM
        elif verb == "DRIVE":
            preset = pre(1)
            ok = len(arg) == 2 and vals[0] is not None and vals[0] != 0 and vals[0] <= DRIVE_MAX_MM and preset
            if ok:
                a, backward = vals[0], vals[0] < -BACKWARD_CAP_MM
        elif verb == "TURN":
            preset = pre(1)
            ok = len(arg) == 2 and vals[0] is not None and vals[0] != 0 and abs(vals[0]) <= TURN_MAX_DEG and preset
            a = vals[0] if ok else 0
        elif verb == "ARC":
            preset = pre(2)
            ok = (len(arg) == 3 and vals[0] is not None and ARC_MIN_RADIUS_MM <= vals[0] <= ARC_MAX_RADIUS_MM
                  and vals[1] is not None and vals[1] != 0 and abs(vals[1]) <= TURN_MAX_DEG and preset)
            if ok:
                a, b = vals[0], vals[1]
        else:
            preset = pre(1)
            ok = (len(arg) == 3 and vals[0] is not None and UNTIL_MIN_MM <= vals[0] <= UNTIL_MAX_MM and preset
                  and vals[2] is not None and 1 <= vals[2] <= DRIVE_MAX_MM)
            if ok:
                a, c = vals[0], vals[2]
        if not ok:
            return self.send(f"REJ {seq} bad_args")
        if self.mode != "REMOTE":
            return self.send(f"REJ {seq} mode")
        if dock and (preset != "creep" or not ((verb == "DRIVE" and a > 0) or verb == "UNTIL")):
            return self.send(f"REJ {seq} dock_needs_creep")
        if backward:
            return self.send(f"REJ {seq} backward_cap")
        if verb != "VEL" and not self.calibrated:
            return self.send(f"REJ {seq} no_cal")
        if verb != "VEL" and not self.wheel_cal():
            return self.send(f"REJ {seq} uncalibrated")
        if verb in ("TURN", "ARC") and not self.yaw_cal() and not self.gyro_ready():    # fw 2.4.0
            return self.send(f"REJ {seq} uncalibrated")
        self.send(f"ACK {seq}")
        self.motion_start(now, verb, seq, preset, dock, a, b, c)

    def save_flash(self):
        if self.flash_path:
            Path(self.flash_path).write_text(json.dumps(self.flash))

    def close(self):
        self.running = False
        for th in self.threads:
            th.join(timeout=1)
        for fd in (self.master, self._slave):
            try:
                os.close(fd)
            except OSError:
                pass
        if self.link and os.path.islink(self.link):
            os.unlink(self.link)


def wrap_deg(h):
    while h > 180:
        h -= 360
    while h <= -180:
        h += 360
    return h


def parse_span(s, n):
    parts = s.split(":")
    if len(parts) != n:
        raise argparse.ArgumentTypeError(f"expected {n} fields separated by ':', got {s!r}")
    return parts


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--link", help="also make this symlink to the pty device")
    ap.add_argument("--obstacle", action="append", default=[], metavar="START:END:DIST[:C0-C1]",
                    help="something DIST mm away from START to END seconds after launch, columns C0 to C1 "
                         "(default 2-5). Repeatable")
    ap.add_argument("--stall", action="append", default=[], metavar="START:END",
                    help="no new ToF frames from START to END seconds after launch. Repeatable")
    ap.add_argument("--wheel-stall", action="append", default=[], metavar="START:END:L|R[:FRAC]",
                    help="hold that side's wheel from START to END seconds after launch: still, or dragging at FRAC "
                         "of its normal speed. Repeatable")
    ap.add_argument("--wheels-down", action="store_true", help="obstacles get closer as the car drives")
    ap.add_argument("--watchdog-ms", type=int, default=WATCHDOG_MS)
    ap.add_argument("--flash", help="JSON file for the wheel-set flash (WHEELS), kept between runs: a reboot")
    ap.add_argument("--mounted", choices=("A", "B", "C"), help="the wheels really on the car (default: the saved set)")
    ap.add_argument("--slip", type=float, default=0.0, help="wheels down: share of a pivot the body does not turn")
    ap.add_argument("--wobble", type=float, default=0.0, help="once-per-wheel-turn speed ripple, a fraction")
    ap.add_argument("--turn", default="1,1", metavar="PIVOT,MOVING",
                    help="share of the wheels' turn the body makes pivoting / driving forward (set B floor: 1,0.15)")
    args = ap.parse_args()

    obstacles = []
    for o in args.obstacle:
        p = o.split(":")
        if len(p) not in (3, 4):
            ap.error(f"--obstacle {o}: expected START:END:DIST[:C0-C1]")
        c0, c1 = (map(int, p[3].split("-")) if len(p) == 4 else (2, 5))
        obstacles.append((float(p[0]), float(p[1]), int(p[2]), c0, c1))
    stalls = [tuple(map(float, parse_span(s, 2))) for s in args.stall]
    wheel_stalls = []
    for w in args.wheel_stall:
        a, b, side, *frac = parse_span(w, 4) if w.count(":") == 3 else parse_span(w, 3)
        wheel_stalls.append((float(a), float(b), side.upper(), *map(float, frac)))
    flash = json.loads(Path(args.flash).read_text()) if args.flash and Path(args.flash).exists() else {}
    fake = FakeEsp32(Scene(obstacles=obstacles, stalls=stalls, wheels_up=not args.wheels_down,
                           wheel_stalls=wheel_stalls, slip=args.slip, wobble=args.wobble,
                           turn=tuple(map(float, args.turn.split(",")))),
                     watchdog_ms=args.watchdog_ms, link=args.link, flash=flash, mounted=args.mounted)
    fake.flash_path = args.flash
    print(f"fake ESP32 on {fake.port}" + (f" (also {args.link})" if args.link else "") + ". Ctrl+C to stop.",
          flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        fake.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
