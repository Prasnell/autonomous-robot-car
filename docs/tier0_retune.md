# Tier 0 retune for set B (analysis, 2026-10-31)

Status: closed, not adopted (2026-11-15, Prasad's decision). fw 2.4.2-t0lat (TIER0_LATENCY_MS 340, HELLO
`t0lat=340`) was compiled on 2026-11-01 and never flashed. The car has run on 2.4.1's 150 ms through two days of
mapping and joystick driving (stages 4 and 5, 2026-11-13 and 2026-11-14) without a Tier 0 problem, and the
behaviours slow by distance before an obstacle, so Tier 0 is the backstop rather than the brake. TIER0_LATENCY_MS
stays 150; fw 2.4.4-gscale (IMU SCALE) is built on that and keeps HELLO `t0lat=150`. Known limit kept: the analysis
below, a straight VEL at med into a box face with nothing slowing it first, stopped 20 mm from the face (pass mark
85). If that case matters again (a behaviour driving at med straight at a face), this analysis and its test list are
where to start. The rest of this file is the analysis as written.

Analysis (2026-10-31). Source: s06_floor run `20261031-090100-s06floor`, check f_tier0 (VEL at each
preset straight at a box face, fw 2.4.0-gyro, set B at 2.090 ticks/mm). Fast was not run: the session stopped after
med failed.

## What happened

| preset | speed (mm/s) | t0 (mm) | min at trigger | ToF at rest (raw) | tape gap at the tyres | pass mark 85 |
|---|---|---|---|---|---|---|
| creep | 126 | 175 | 173 | 149 | 154 (see note) | PASS |
| slow | 276 | 203 | 179 | 128 | 89 | PASS, 4 mm to spare |
| med | 417 | 231 | 161 | 78 | 20 | FAIL |

Note on creep: a raw ToF of 149 at rest means a gap of about 97 mm at the tyres (range correction, then the 50 mm
setback), not 154. The 154 was probably measured to the ToF face, or mistyped. Slow (128 raw, about 89 by tape) and
med (78 raw, 20 by tape) agree with the correction.

## Method

The encoder pose (ST `y`, every 40 to 60 ms) gives the car's real distance to the box at every moment:
real raw distance(t) = ToF at rest + (y at rest - y(t)). That gives, for each run:

- the moment the real distance crossed t0 (the moment Tier 0 should have fired with zero delay),
- the moment the EVT TIER0 came (ESP32 ms),
- the real distance when it fired, against the `min=` the ToF reported then,
- how far the car went after the EVT (braking plus coast).

## Results

| preset | real distance crosses t0 to EVT (detection delay) | ToF reading behind the real distance at the trigger | travel after the EVT |
|---|---|---|---|
| creep | 172 ms | 16 mm (127 ms) | 8 mm |
| slow | 238 ms | 36 mm (131 ms) | 15 mm |
| med | 330 ms | 65 mm (157 ms) | 18 mm |

1. **Braking is not the problem.** After the EVT the car stops in 8, 15 and 18 mm, the same as the stage 02 coast
   table (5, 12, 18 mm). The "85 mm to stop" at med is mostly the ToF reading lag: the reading said 161 when the car
   was really at about 96 raw. Then it braked 18 mm to 78.
2. **The ToF reading lags the car by about 130 to 160 ms**, at every speed. Across the approaches the reading sits
   20 mm (creep), 30 mm (slow) and 25 to 45 mm (med) above the real distance, that is 100 to 150 ms of travel. That is
   the sensor itself (the frame integrates over its exposure, and the stream sends the newest finished frame), not the
   control loop.
3. **On top of that, Tier 0 waits for 2 frames under t0** (`TIER0_CONFIRM_FRAMES`): 45 ms at creep, 107 at slow,
   173 at med. That is more than one frame (about 67 ms at 15 fps) at med. In med's last 300 mm the lag grew to 72
   to 92 mm, and one TOF line repeated (2393203 and 2393303, the same frame for 100 ms or more). The ST timing window
   that covers the med approach shows one ToF read of 114 ms (`trx=114 tfx=118`, against 35 to 38 ms in every other
   window of the run). Most likely that slow read fell in the last 300 mm and held back the confirming frame. The
   window is 5 s wide, so this is likely but not proven.
4. **The formula assumes 150 ms in total** (`TIER0_LATENCY_MS`: "two frames plus one control cycle"). The measured
   total is 172 to 330 ms, because it leaves out the sensor's own lag of about 130 to 160 ms and any slow read.

## Proposal

Keep the formula, threshold = 150 + coast(v) + v x latency, and raise the latency from 150 to **340 ms**: the worst
measured delay (330, med with the slow read) plus 10. One constant in config.h, no new logic.

| preset | v (mm/s) | t0 now | t0 at 340 ms | expected ToF at rest (worst case) | expected tape gap |
|---|---|---|---|---|---|
| creep | 130 | 175 | 199 | about 150 | about 93 |
| slow | 275 | 203 | 256 | about 150 | about 93 |
| **med** | 420 | 231 | **310** | about 150 | about 93 |
| **fast** | 555 | 258 | **364** | about 150 | about 93 |

So: **med 310 mm, fast 364 mm** (from 231 and 258). Fast has no measurement yet: 364 assumes the same 340 ms. Run
f_tier0 at fast before lifting the 275 mm/s cap.

Slow passed with 4 mm to spare. The same slow ToF read at slow would have cost about 30 mm, a FAIL, so raise slow
with the rest (256) rather than leave it at 203. Creep passed easily. At 199 it still sits well under the go_to_tag
handoff (the VEL stream stops 300 mm from the target, about 350 raw), and docking is unaffected (DOCK ON uses its own
80 mm with no scaling).

### What the higher thresholds cost

- The car stops about 50 to 80 mm further from things at slow and med. go_to_tag and approach_object are unaffected
  (their VEL streams end at 300 and 350 mm, under DOCK for the last part). follow_path past a box face ahead trips
  Tier 0 sooner: with t0 at 256 at slow, a path whose next leg runs at a face closer than about 210 mm at the tyres
  would stop. The path clearance (160 / 210 mm to the sides) is not affected; only faces straight ahead are.
- At the 275 mm/s cap, nothing changes except slow's threshold.

### Alternatives, not recommended now

- **A table per preset instead of one latency.** It would let creep and slow stay where they are. But the delay comes
  from the sensor and the slow reads, not from the speed, so one constant matches the cause.
- **Confirm on 1 frame instead of 2 above slow.** It cuts about one frame (about 67 ms, 28 mm at med) but brings back
  the single-frame ToF dips stage 02 saw (400 to 900 mm drops with nothing there), which would stop the car falsely
  at speed. Not without a floor test.
- **Find the slow ToF read** (114 ms, also 91 ms once at rest in this run, 2047331). If the cause is the I2C bus
  shared with the IMU, or the ToF task's priority, fixing it would take about 170 ms off the worst case. The latency
  could then drop to about 250 ms (med t0 about 270). Worth a look in stage 6d. Needs ST timing per frame, not per
  5 s window, to catch it.

## Test before flashing a change

1. f_tier0 at med three times on set B (2.4.1), to get the spread of the delay, not one sample. Same box, same
   start (1200 mm).
2. Then fast once, with the new thresholds, before the 275 mm/s cap lifts.
3. Pass mark unchanged: at least 85 mm at the tyres by tape (`tier0_stop_min_tof_mm` 135 less the 50 mm setback).
