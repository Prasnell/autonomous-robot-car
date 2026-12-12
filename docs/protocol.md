# Serial protocol, v1

Messages between the Pi and the ESP32. Short ASCII lines so they can be read and typed in a serial monitor.

Status: agreed (stage 01). Presets filled in from stage 02. Stage 06 (fw 2.1.0-s06cde, 2.1.1-s06cde from 2026-10-22, 2.1.2-s06cde from 2026-10-23, 2.1.3-s06cde from 2026-10-24: DOCK Tier 0 at 80 mm) filled in the motion commands, the per-command limits and the speed-scaled Tier 0, and added fields and reasons. Stage 04 (fw 2.2.0-imu, 2026-10-29) added the IMU: the `IMU` command, ST fields for both headings, the IMU state, the I2C scan and the timing, and `EVT 0 IMU`. fw 2.2.1-imu (2026-10-29) added `min=` to `EVT TIER0`. fw 2.3.0-wheels (2026-10-29) added wheel sets: the `WHEELS` command, `wheels=` in HELLO, `wheels tpm wcal el er` in ST, and `REJ busy` / `REJ uncalibrated`. fw 2.3.1-wheels (2026-10-30) added a yaw calibration per wheel set: `WHEELS YAW`, `tpd ycal` in HELLO and ST, and `REJ uncalibrated` for `TURN` and `ARC` on a set without one. fw 2.4.0-gyro (2026-10-30) made motion gyro-based: `TURN` and `ARC` end on the gyro angle, `DRIVE` and `UNTIL` hold their start heading on the gyro, every motion `EVT` adds `hs=` and `de=`, `TURN` and `ARC` are accepted without a yaw calibration while the gyro is ready, `WHEELS YAW` accepts 0.60 to 1.50 x the estimate (was 0.80), and set B's diameter estimate is 73.5 mm. fw 2.4.3-gscale (2026-11-15) added a saved gyro scale factor: `IMU SCALE`, `gscale=` in HELLO and `gs=` in ST; fw 2.4.4-gscale is the same with the Tier 0 latency back at 150 ms (`t0lat=150`). fw 2.4.5-wheelc (2026-12-04) added wheel set C (`WHEELS C`, `wheels=C`), a PWM offset per set on the speed control, and `pl pr il ir` in ST. fw 2.4.6-cstop (2026-12-05) changed set C only: a stop that allows for the slide after the wheels lock (`DRIVE`, `UNTIL`, the scaled Tier 0), a Tier 0 threshold raised by set C's extra setback, a lower running PWM floor, and `ARC` on a moving-turn factor; HELLO adds `t0x=` and `slide=`. fw 2.4.7-cstart (2026-12-05, night) changed set C only, with no new fields: the slide is in forward stops only (a backward `DRIVE` stops on the coast table), a `DRIVE`'s and `UNTIL`'s maximum-distance stop allowance comes from the lower of the commanded and measured speed (`UNTIL`'s ToF trigger and Tier 0 keep the measured one), and `DRIVE` and `UNTIL` at creep start on a 3 mm kick, then the running floor, then the speed control (above creep, the old start). fw 2.4.8-pinfix (2026-12-06, safety, motion unchanged) added `rst=` and `boot=` to HELLO, `EVT 0 FAILSAFE` and the bench verb `FAILSAFE TEST`. Every addition is backward compatible (new `key=value` fields, new REJ reasons, new EVT kinds, a new verb), so the protocol stays v1.

## Transport

- Pi 5 GPIO UART to ESP32 UART2 (GPIO 17 TX, GPIO 16 RX), 115200 baud, 8N1. Pi GND tied to ESP32 GND.
- The same parser also runs on USB (UART0), so every command can be tested from the Arduino serial monitor with the Pi absent.
- One message per line, ended by `\n` (a preceding `\r` is ignored). Maximum line length 400 characters.
- Fields are separated by single spaces. Names are case-insensitive on input and uppercase on output.
- No checksum in v1. The 10-minute soak test decides whether one is needed. A line that fails to parse is dropped and answered with `REJ` if a sequence ID could be read.

## Units and conventions

- Distances in mm, speeds in mm/s, angles in degrees, time in ms.
- Pose frame: x forward, y to the left, heading counter-clockwise positive. The ESP32 just integrates from wherever `POSE RESET` or `POSE SET` put it. From stage 10 the Pi keeps it in the home-tag frame (docs/world-state.md) with `POSE SET`. The gyro (stage 04) uses the same sign: its up axis is board Z, and a counter-clockwise turn seen from above is the gyro's own positive direction (`IMU_UP_AXIS`, `IMU_UP_SIGN` in config.h; the s04 hand turns confirm it).
- Values are integers unless they have a decimal point (`he=12.3`, fw 2.2.0). Parsers read `-?digits.digits` as a number and anything else (`fw=2.2.0-imu`, `i2c=0x33,0x6A`) as text.
- Positive `TURN` turns left (counter-clockwise). Positive `DRIVE` is forward, negative is backward.
- `ms` on ESP32 messages is the ESP32 `millis()`. The Pi logs its own clock next to it.

## Speed presets

`creep`, `slow`, `med`, `fast`. Each maps to a target speed in mm/s in `config.h`.

| Preset | Target speed | Open-loop PWM (stage 02) | Coast after brake |
|---|---|---|---|
| `creep` | 130 mm/s | 160 | 5 mm |
| `slow` | 275 mm/s | 185 | 12 mm |
| `med` | 420 mm/s | 210 | 18 mm |
| `fast` | 555 mm/s | 235 | 25 mm |

- Measured on hardwood, see `docs/measurements.md`. The PWM column is the starting point for the speed controller, which targets the mm/s value.
- `creep` is the only preset allowed together with `DOCK`.
- `DRIVE` and `UNTIL`: both wheels at the preset. `TURN`: each wheel at the preset, in opposite directions (creep is about 42 degrees per second). `ARC`: the outer wheel at the preset and the inner one slower, so no wheel goes faster than the preset.

## Modes

| Mode | Meaning |
|---|---|
| `IDLE` | Boot state. Motors off. Waiting for the Pi. Also the state after a watchdog stop. |
| `REMOTE` | The ESP32 executes Pi commands and keeps Tier 0 and the watchdog active. |
| `AUTO` | Step 07b logic (`firmware/reference/step07b_shorter_turns`). Only entered by an explicit `MODE AUTO`. |

- Boot goes to `IDLE`. `MODE REMOTE` or `MODE AUTO` leaves it.
- A watchdog trip goes to `IDLE` and stays there until a new `MODE REMOTE`.
- Motion commands are rejected in `IDLE` and `AUTO`. `STOP`, `BRAKE`, `STATUS`, `GRID`, `MODE`, `POSE` and `IMU` work in every mode.

## Pi to ESP32

Every command except `HB` starts with a sequence ID: `<seq> <VERB> [args]`.

| Message | Meaning |
|---|---|
| `HB` | Heartbeat. No sequence ID. Sent every 100 ms. |
| `<seq> MODE REMOTE\|AUTO\|IDLE` | Change mode. |
| `<seq> VEL <left_mm_s> <right_mm_s> <ms>` | Hold wheel speeds for the given time, then stop by itself. The local controller's main command. |
| `<seq> DRIVE <mm> <preset>` | Drive a distance. Negative mm is backward and is capped at 150 mm. |
| `<seq> TURN <deg> <preset>` | Pivot by an angle. |
| `<seq> FAILSAFE TEST <ms>` | fw 2.4.8, bench check: stalls the ESP32's control loop on purpose for 1 to 3000 ms. Moves nothing itself. Over 100 ms the failsafe forces the motor pins LOW (`EVT 0 FAILSAFE`, `IDLE`); over 1000 ms the loop watchdog reboots the ESP32 (`HELLO ... rst=task_wdt`). Every mode. |
| `<seq> ARC <radius_mm> <deg> <preset>` | Arc turn. Sign of `deg` sets the direction. |
| `<seq> UNTIL <center_mm> <preset> <max_mm>` | Drive forward until the ToF center reads below the threshold or the maximum distance is reached. |
| `<seq> STOP` | Controlled stop. Always preempts. |
| `<seq> BRAKE` | Active brake. Always preempts. |
| `<seq> DOCK ON\|OFF` | Lower Tier 0 for the next motion command only. Needs `creep`. |
| `<seq> POSE RESET` | Set pose to 0, 0, 0 (the home spot). |
| `<seq> POSE SET <x_mm> <y_mm> <deg>` | Correct the pose. |
| `<seq> IMU ON\|OFF` | Stage 04. Pose heading from the gyro while the IMU is healthy (`ON`, the boot default from `IMU_HEADING`), or always from the encoders (`OFF`). Switching never moves the pose. |
| `<seq> IMU ZERO` | The gyro heading (ST `hg`) to 0. The pose stays where it is. |
| `<seq> WHEELS A\|B\|C` | fw 2.3.0. The wheel set on the car now: A the hard wheels (67.5 mm), B the 75 mm soft ones, C (fw 2.4.5) the REV DUO 90 mm with omni fronts. Saved in flash, so a reboot keeps it; shown in HELLO and ST. IDLE or REMOTE, not while a motion command runs (`REJ busy`), not in AUTO (`REJ mode`). See Wheel sets below. |
| `<seq> WHEELS CAL A\|B\|C <ticks_per_mm>` | fw 2.3.0. Save a measured ticks/mm for that set (the wheel trial, `pi/tools/wheel_trial.py`), kept apart from the yaw calibration. A decimal, 0.80 to 1.25 times the set's diameter estimate, else `REJ bad_args`; `0` forgets the saved value (A back to 2.29, B and C back to their uncalibrated estimates). Same mode and busy rules as `WHEELS`. |
| `<seq> WHEELS YAW A\|B\|C <ticks_per_deg>` | fw 2.3.1. Save a yaw calibration for that set: encoder ticks per degree of pivot, the same definition as the saved yaw calibration (half the difference of the two sides' ticks per degree the body turns), measured against the gyro by the wheel trial's spin. A decimal, 0.60 (fw 2.4.0; 0.80 before) to 1.50 times the set's estimate (the "car" yaw calibration x the set's ticks/mm / set A's; set C: ticks/mm x 100 mm x pi / 180, fw 2.4.5), else `REJ bad_args`; `0` forgets it. `REJ no_cal` while there is no saved "car" calibration (it also holds the encoder signs). Same mode and busy rules as `WHEELS`. Kept in flash per set, apart from the "car" calibration, which AUTO keeps using. |
| `<seq> IMU SCALE <f>` | fw 2.4.3. The gyro scale factor: the bias-corrected gyro rate is multiplied by it before it is integrated, so the gyro heading (ST `hg`, and `h` while `hs=gyro`), ST `gz` and every gyro-based `TURN` / `ARC` end and `DRIVE` / `UNTIL` heading hold use it. A decimal from 0.95 to 1.05, else `REJ bad_args`; `1.000` is the default (and how to clear it). Saved in flash (namespace `imu`), so a reboot keeps it; used from the next IMU sample. The bias is measured on the raw rate and does not change. Not while a motion command runs (`REJ busy`), not in AUTO (`REJ mode`). Shown in HELLO `gscale=` and ST `gs=`. |
| `<seq> IMU POLL OFF\|ON` | Bench: stop or restart every IMU read on the I2C bus (`OFF` gives 2.1.3's bus, for the timing comparison). While off, ST `imu=paused` and the pose heading comes from the encoders. |
| `<seq> STATUS` | Request one `ST` line. |
| `<seq> GRID` | Request one `GRID` line. |

Sequence IDs run 1 to 65535 and wrap. 0 is reserved for messages the ESP32 sends on its own.

Limits the ESP32 enforces whatever the Pi asks: backward cap 150 mm per command, speeds clamped to the `fast` preset, Tier 0 always on.

Per-command limits (stage 06c, `config.h`). Outside them the reply is `REJ bad_args`, except a backward `DRIVE` past 150 mm, which is `REJ backward_cap`.

| Command | Accepted |
|---|---|
| `VEL` | ms 1 to 3000. Speeds are clamped to 555. |
| `DRIVE` | mm -150 to 3000, not 0. |
| `TURN` | deg -360 to 360, not 0. |
| `ARC` | radius 300 to 5000 mm (decided 2026-10-22: below that the inner wheel's target falls under the speed controller's minimum, so the arc comes out wider than asked; the effective half-track is 175 mm); deg -360 to 360, not 0. Forward arcs only. |
| `UNTIL` | center_mm 20 to 2000; max_mm 1 to 3000. |
| `POSE SET` | x and y within plus or minus 100000 mm, deg within plus or minus 3600 (wrapped to -180 to 180). Integers. |

Wheel sets (fw 2.3.0, yaw per set from fw 2.3.1):

- Each set has a diameter (config.h, only for the estimate below) and a ticks/mm. Set A keeps stage 02's measured 2.29 and is always calibrated. Set B starts at 2.29 x 67.5 / 73.5 = 2.103 (fw 2.4.0, the loaded diameter; 2.061 from 75 mm before), uncalibrated, until `WHEELS CAL B` saves a measured value. Set C (fw 2.4.5) starts at 1.684 (`WHEEL_C_TPM_SEED`: set B's measured 2.062 x 73.5 / 90, not set A's 2.29 x 67.5 / 90), uncalibrated, until `WHEELS CAL C`. Each set's values are saved apart (`tA tB tC`, `dA dB dC`), so `WHEELS B` goes back to set B's own calibration in one command.
- Everything the encoders measure uses the active set's ticks/mm: speeds (ST `vl` / `vr`, the speed control), `dist` in EVTs, the pose, the backward cap on the encoders, and the speed-scaled Tier 0. The speed table's feedforward looks a speed up as set A's speed at the same wheel turn rate. Measured mm/s stay roughly true on either set. fw 2.4.5: the speed control adds the active set's `WHEEL_PWM_EXTRA_*` (A 0, B 0, C 8) to the feedforward and to both PWM floors (`WHEEL_MIN_SPEED` from rest, `WHEEL_RUN_MIN_PWM` once turning), since bigger wheels need more torque for the same wheel turn rate. fw 2.4.6: the running floor adds `WHEEL_RUN_PWM_EXTRA_*` instead (A 0, B 0, C -4: set C ran creep at 155 mm/s on 158), the floor from rest keeps `WHEEL_PWM_EXTRA_*`. `DRIVE` and `UNTIL` brake early by the coast plus the set's slide (set C: about 8 mm at creep, 38 at slow). AUTO is unchanged.
- Degrees from the encoders (ST `he`, EVT `deg`, `TURN`, `ARC`) use the active set's yaw calibration (fw 2.3.1): the value saved with `WHEELS YAW`, else for set A the "car" yaw calibration (7.006). Set B has none until one is saved; its encoder degrees for the pose and EVT `deg` then use the estimate (the "car" value scaled by the ticks/mm ratio: set A's wheel travel per degree), and `TURN` and `ARC` answer `REJ uncalibrated`. `TURN`'s timeout and `ARC`'s wheel speed ratio use the same set's wheel travel per degree. Soft tyres scrub more in a pivot, so a set's own value is larger than the estimate; the wheel trial measures it. Set C (fw 2.4.5) has omni fronts and pivots about the rear axle on its rear tyres: its estimate is ticks/mm x 100 mm (half the 200 mm rear track) x pi / 180, 2.94 at 1.684, about 0.57 x what set A's scaling would give. The gyro (ST `hg`) and the ToF do not depend on the wheels. fw 2.4.6: turning while moving, set C's body turns `WHEEL_MOVE_TURN_C` (0.40) of what the wheel speeds say (the omni fronts slide), so `ARC` sets its wheel speeds on the half-track / 0.40, still ends on the gyro, scales its encoder degrees by 0.40, and caps travel on half the wheel difference; `TURN` (a pivot) is unchanged. Sets A and B: 1.0.
- On a set without a measured ticks/mm, `DRIVE`, `TURN`, `ARC` and `UNTIL` answer `REJ uncalibrated`; on a set without a yaw calibration, `TURN` and `ARC` do (fw 2.3.1; `DRIVE` and `UNTIL` need only ticks/mm), unless the gyro is ready (fw 2.4.0: IMU healthy and `IMU ON`), since the gyro then ends them. `VEL`, `STOP`, `BRAKE`, `DOCK`, `POSE`, `IMU`, `STATUS`, `GRID` and Tier 0 work as always. Tier 0 is never weakened on a guess: its measured speed is divided by 0.85 (`WHEEL_UNCAL_MARGIN`), and so is the backward travel for the cap, as if each tick were up to 18% longer than the estimate says. Tier 0's thresholds and logic are otherwise unchanged.
- AUTO (step 07b) does not use the wheel set: its turns stay on the raw yaw calibration.

How the motion commands run (stage 06c):

- `DRIVE`, `TURN`, `ARC` and `UNTIL` measure on the encoders, so they need the saved yaw calibration (it also sets the encoder signs). Without it the reply is `REJ no_cal`. `VEL` still runs open loop without it.
- Heading source (fw 2.4.0). A motion command that starts while the gyro is ready (IMU healthy and `IMU ON`) takes its heading from the gyro; otherwise from the encoders, as before. Distance always comes from the encoders.
  - `TURN` and `ARC` end on the gyro angle: they brake once the degrees left are under the coast (the gyro's turn rate x (stage 02 coast mm / wheel speed + 8 ms), the wheel speed taken as at least 132 mm/s from fw 2.4.1, so the coast time stays under about 45 ms: 2.4.0 could brake a turn right after its start, when the speed estimate still read 1 to 2 mm/s), then settle as below. The encoder yaw calibration is then not used for the angle, only for the speed ramp, which needs a rough wheel travel per degree.
  - Wheel travel cap: a gyro `TURN` or `ARC` that has not reached its angle when a wheel has travelled 1.5 x the expected travel + 30 mm (`TURN`: the mean of both wheels against angle x the set's wheel travel per degree; `ARC`: the outer wheel against its arc) ends with `EVT TIMEOUT` and brake. Wheels up the gyro sees no turn, so a `TURN` with `IMU ON` ends this way: bench tools send `IMU OFF` before turn checks.
  - `DRIVE` and `UNTIL` hold their start heading: each side's target is trimmed by -/+ (6 mm/s per degree of heading change + 6 mm/s per degree-second of its integral), at most 10% of the speed (`HOLD_*` in config.h). On the encoders they keep the two sides travelling the same distance, as before.
  - If the gyro stops being ready mid-move (the IMU goes bad, or `IMU OFF`), the command finishes on the encoders, continuing from the gyro's last heading, and its `EVT` says `hs=lost`. The cap stays in force. Nothing stops because of it.
  - Unchanged: Tier 0, `STOP`, `BRAKE`, the watchdog, the backward cap, the timeout below, `DOCK`.
- Each slows down toward the end (target = remaining mm x 3 per second, between creep and the preset), brakes once the remaining distance is under the stage 02 coast for the measured speed, then settles for 300 ms. `EVT DONE` comes after the settle, so `dist` and `deg` include the coast. `VEL` sends its `EVT` at once, as before.
- On the encoders, `DRIVE` and `UNTIL` keep the two sides travelling the same distance, and `TURN` (either source) keeps the car from creeping forward or back (2 mm/s of correction per mm of drift, at most 20% of the speed).
- Timeout: path length at the preset speed x 2, plus 1.5 s, at most 20 s (`ARC` counts the outer wheel's path). When it runs out: `EVT TIMEOUT` and brake.
- `UNTIL` ends when the ToF center reads under center_mm + coast + 70 mm/s of travel on two frames in a row (one-frame dips are common), or at max_mm.
- A new motion command, `STOP`, `BRAKE`, a mode change or the watchdog ends the one in flight with `EVT CANCELLED`. If the one in flight was only settling, it gets `EVT DONE` instead.

DOCK (stage 6d):

- `DOCK ON` arms the next motion command, whether it is then accepted or not. That command must be `DRIVE` forward or `UNTIL`, at `creep`; anything else is `REJ dock_needs_creep`. While it runs, Tier 0 fires at 80 mm (`DOCK_HARD_STOP_MM`, one frame, no speed scaling; 40 mm before fw 2.1.3). The ToF face is 50 mm behind the front tyres, so 80 leaves the tyres 30 mm from the face instead of the normal threshold. When it ends, Tier 0 is back to normal.
- `DOCK OFF`, `STOP`, `BRAKE`, a mode change and the watchdog disarm it. `DOCK` is accepted in `REMOTE` only.

Tier 0 (stage 6d): in `REMOTE` the threshold scales with speed: 150 mm + coast (stage 02) + `TIER0_LATENCY_MS` of travel, v = the fastest forward wheel, commanded or measured. With the latency of 150 ms: about 175 mm at creep, 203 at slow, 231 at med and 258 at fast. fw 2.4.2 (compiled, never flashed) had 340 ms (199, 256, 311, 364); it was not adopted (docs/tier0_retune.md), and 2.4.4 is back at 150. HELLO `t0lat=` gives the latency from 2.4.2 on (2.4.4: `t0lat=150`). Anything under 150 mm stops the car on one frame, as in step 07. Between 150 mm and the scaled threshold it takes two frames in a row. The rule is still "any command with a wheel going forward" (pivots included). `AUTO` keeps step 07b's fixed 150 mm.

Per wheel set (fw 2.4.6): in `REMOTE` the hard threshold, the DOCK threshold and the base of the scaled one add the set's `WHEEL_T0_EXTRA_*_MM` (A 0, B 0, C 9: set C's front tyres sit 59 mm ahead of the ToF face, set B's 50), so the gap at the tyres is the same on every set. The scaled threshold also adds the set's slide after the wheels lock (`WHEEL_SLIDE_*_MM` x (v / 100)^2: A and B 0, C 5 mm at 100 mm/s). Set C: about 192 mm at creep, 250 at slow, 328 at med, 421 at fast; set B unchanged (175, 203, 231, 258). `AUTO` unchanged.

`POSE RESET` and `POSE SET` work in every mode, like `STATUS`. The pose's distance comes from the rear encoders (midpoint integration). Its heading changes come from the gyro while the IMU is healthy and `IMU ON` (stage 04, fw 2.2.0), from the encoders otherwise (the yaw calibration; they drift with wheel slip). Both headings are kept on their own in the same frame (ST `he`, `hg`): `POSE RESET` and `POSE SET` set all three, `IMU ZERO` only `hg`. Only changes are used, so a switch of source (`IMU ON`/`OFF`, the IMU failing or coming back) never makes the pose jump. With the wheels up (bench, stand) the body does not turn, so the gyro heading does not follow `TURN`: `s06_bench.py` sends `IMU OFF` for its run.

IMU (stage 04): Adafruit LSM6DSOX on the ToF's I2C bus, read by its own task on core 0 every 5 ms (one 2-byte transaction, the up axis only, through the ESP32 I2C HAL so it never shares Wire's receive buffer with the ToF library). Range 500 deg/s, 416 Hz. Boot: the address is found (0x6A or 0x6B, WHO_AM_I 0x6C), the accelerometer checks the mounting once (+1 g on the up axis), then the bias is averaged over 2 s once the encoders have been still for 0.5 s (`imu=init` until then). After that the bias is re-measured slowly whenever the encoders show the car stopped for at least 0.5 s. Five failed reads in a row (25 ms) or the gyro's configuration register reading wrong (checked once a second) mark it `bad`: the pose falls back to the encoders, `EVT 0 IMU` goes out, the car keeps running, and the IMU is tried again every 2 s.

## ESP32 to Pi

| Message | Meaning |
|---|---|
| `ACK <seq>` | Command accepted. Sent within 50 ms. |
| `REJ <seq> <reason>` | Command refused. Reasons: `bad_args`, `bad_verb`, `mode`, `backward_cap`, `dock_needs_creep`, `no_cal` (stage 06c: no saved yaw calibration, so `DRIVE`, `TURN`, `ARC` and `UNTIL` cannot measure), `uncalibrated` (fw 2.3.0: the active wheel set has no measured ticks/mm, so the same four cannot measure; checked after `no_cal`. fw 2.3.1: also `TURN` and `ARC` when the set has no yaw calibration; fw 2.4.0: only while the gyro is not ready), `busy` (fw 2.3.0: `WHEELS` while a motion command runs). |
| `EVT <seq> DONE dist=<mm> deg=<deg> ms=<ms>` | Command finished. Distance moved and degrees turned are measured, not commanded. `UNTIL` adds `why=tof` (the ToF threshold was reached) or `why=max` (max_mm). |
| every motion `EVT` (`DONE`, `TIER0`, `STALL`, `CANCELLED`, `TIMEOUT`), from fw 2.4.0: `... hs=<gyro\|enc\|lost> de=<deg>` at the end | `hs`: the command's heading source (see Heading source above); `lost` = started on the gyro, finished on the encoders. `deg` is the heading change from that source (the gyro's when `hs=gyro`; before fw 2.4.0 always the encoders'). `de`: the encoders' degrees, always (the yaw calibration's view, for comparing with the gyro). Parsers take both as optional. |
| `EVT <seq> TIER0 dist=<mm> deg=<deg> center=<mm> ms=<ms> why=<near\|stale> t0=<mm>` then, from fw 2.2.1, `min=<mm>` | Command stopped by the reflex. `center`: the ToF center reading (columns 2 to 5), which is not always the one that fired. `min`: the reading Tier 0 compares, the nearest zone over all 8 columns after the bottom-row filter (the TOF line's smaller of `l` and `r`); with `why=stale` it is the last frame's. `why=near`: something under the threshold; `why=stale`: no fresh ToF frame (added in stage 05). `t0`: the threshold that fired (stage 6d): 150 on one frame, the speed-scaled one on two frames, or 80 with DOCK (40 before fw 2.1.3). Parsers take `min` as optional: fw 2.2.0 and earlier do not send it. |
| `EVT <seq> STALL dist=<mm> deg=<deg> ms=<ms>` | A wheel with a nonzero target is stuck or dragging. Either rule fires: it moved fewer than 3 ticks in its commanded direction for 500 ms (`STALL_MIN_TICKS`, `STALL_MS`, stage 06a), or, from 300 ms after it started from rest, it ran under 25% of its target speed for 500 ms (`STALL_GRACE_MS`, `STALL_SLOW_FRAC`, `STALL_SLOW_MS`, fw 2.1.2). A wheel held from the start stalls about 800 ms after the command. Movement the wrong way counts as none. The motors brake. |
| `EVT <seq> CANCELLED dist=<mm> deg=<deg> ms=<ms>` | A newer command or `STOP` replaced this one. |
| `EVT <seq> TIMEOUT dist=<mm> deg=<deg> ms=<ms>` | `DRIVE`, `TURN`, `ARC` or `UNTIL` ran out of time (stage 06c, see above), or, from fw 2.4.0, a gyro `TURN` or `ARC` reached the wheel travel cap before its angle. The motors brake. |
| `EVT 0 WATCHDOG ms=<ms>` | Heartbeat lost. The car stopped and the mode is now `IDLE`. |
| `EVT 0 FAILSAFE ms=<ms> stall=<ms> trips=<n>` | fw 2.4.8. The control loop did not run for `stall` ms (100 ms or more): a timer interrupt forced the four motor pins LOW past the PWM unit. When the loop runs again it gives the pins back at 0, cancels the command in flight, sends this and goes `IDLE` (a `HELLO` follows). `trips` counts since boot. robotd latches `esp32_failsafe`. |
| `EVT 0 IMU ok=<0\|1> state=<state> why=<why> ms=<ms>` | Stage 04: the IMU state changed after boot. `state`: `init`, `ok`, `bad`, `paused`, `none`; `ok=1` only for `ok`. `why`: `bias_ready`, `reads`, `config`, `mount`, `absent`, `recovered`, `poll_off`, `poll_on`, `found`. While not `ok` the pose heading comes from the encoders. Nothing stops: this is information, not a fault stop. |
| `ST ms=<ms> mode=<mode> cmd=<seq> x=<mm> y=<mm> h=<deg> vl=<mm_s> vr=<mm_s> preset=<name> dock=<0\|1> t0=<mm>` then, from fw 2.2.0, `he=<deg> hg=<deg> hs=<gyro\|enc> imu=<state> imuon=<0\|1> gz=<deg_s> gb=<deg_s> i2c=<addrs> lpm=<us> lpx=<us> lgx=<ms> tam=<ms> tax=<ms> trm=<ms> trx=<ms> tfx=<ms> irx=<us> irn=<n> ifl=<n> isat=<n>`, then from fw 2.3.0 `wheels=<A\|B> tpm=<ticks_per_mm> wcal=<0\|1> el=<ticks> er=<ticks>`, then from fw 2.3.1 `tpd=<ticks_per_deg> ycal=<0\|1>`, then from fw 2.4.3 `gs=<factor>`, then from fw 2.4.5 `pl=<pwm> pr=<pwm> il=<pwm> ir=<pwm>` | Status snapshot. `cmd=0` means no command in flight. `x`, `y`, `h`: the pose, whole mm and degrees (stage 6e; 0 before that), heading from the gyro or the encoders (see `hs`). `vl` and `vr` are the measured speeds of the left and right wheels (rear encoders, forward positive, 80 ms window), from stage 06a; stage 05 firmware sent the commanded speeds. `preset`: of the command in flight, `none` for `VEL` or nothing. `dock=1` while DOCK is armed or in use. `t0`: the Tier 0 threshold in force now (stage 6d). Stage 04: `he` the encoder heading and `hg` the gyro heading (one decimal, same frame as `h`); `hs` the source `h` used in the latest cycle; `imu` the IMU state (as in `EVT 0 IMU`); `imuon` IMU ON or OFF; `gz` the bias-corrected turn rate and `gb` the gyro bias (deg/s); `i2c` the boot scan (`0x33,0x6A`, or `none`). Timing, over the last full 5 s window (all 0 until the first window ends): `lpm` / `lpx` the control loop body mean and max (us), `lgx` the longest gap between control cycles (ms, 20 on time), `tam` / `tax` the ToF frame age the control loop saw, mean and max (ms), `trm` / `trx` the ToF frame read time (getAllData with its polls), mean and max (ms), `tfx` the longest gap between ToF frames (ms), `irx` the longest IMU read (us) and `irn` IMU reads in the window (1000 at 200 Hz). `ifl` failed IMU reads and `isat` gyro samples at the end of the range, both since boot. fw 2.3.0: `wheels` the active wheel set, `tpm` its ticks/mm (three decimals), `wcal` 1 if measured, `el` / `er` the rear left and rear right encoder counts since boot, forward positive (the wheel trial's ticks/mm and slip). fw 2.3.1: `tpd` the active set's encoder ticks per degree of pivot (three decimals: its yaw calibration, or the estimate when it has none), `ycal` 1 if the set has a yaw calibration. fw 2.4.3: `gs` the gyro scale factor (`IMU SCALE`, four decimals). fw 2.4.5: `pl` / `pr` the PWM written to the left and right sides in the latest control cycle (signed, forward positive, -255 to 255, 0 while braking or stopped), `il` / `ir` the speed control's integral term per side in PWM (within plus or minus `SPD_I_MAX_PWM`, 40; 0 when no command runs). A wheel short of its target with `pl` at 255 is saturated; with `il` pinned at +40 the feedforward is short. The line stays under 400 characters (392 worst case). |
| `TOF ms=<ms> l=<mm> c=<mm> r=<mm>` | Left, center, right minimum after the bottom-row filter. Sent about every 100 ms in `REMOTE`. |
| `GRID ms=<ms> <v0>,<v1>,...,<v63>` | The full 8x8 grid in mm, row-major, raw (no bottom-row filter). Only on request. |
| `HELLO proto=1 fw=<version> mode=<mode>` then, from fw 2.3.0, `wheels=<A\|B>`, from fw 2.3.1 `tpd=<ticks_per_deg> ycal=<0\|1>`, from fw 2.4.2 `t0lat=<ms>` (Tier 0's `TIER0_LATENCY_MS`; absent means 150), from fw 2.4.3 `gscale=<factor>` (`IMU SCALE`; absent means 1.000), from fw 2.4.6 `t0x=<mm>` (the active set's Tier 0 extra; absent means 0) and `slide=<mm>` (the set's slide at 100 mm/s, one decimal; absent means 0), from fw 2.4.8 `rst=<reason>` (why the ESP32 last started: `poweron`, `ext`, `sw`, `panic`, `int_wdt`, `task_wdt`, `wdt`, `brownout`, ...) and `boot=<n>` (boots recorded in its NVS) | Sent at boot and after any mode change. Without `wheels=` (older firmware) the Pi assumes set A. `tpd` and `ycal` as in ST. |

- Every command gets exactly one `ACK` or `REJ`, then at most one `EVT` with the same sequence ID.
- The Pi ignores any reply whose sequence ID is not the one in flight. Late replies after a preempt are expected and harmless.

## Timing

- Any valid line from the Pi counts as a heartbeat: `HB`, or any line that starts with a readable sequence ID (1 to 65535), whether it is then accepted or rejected. Only lines on the Pi UART count; USB and WiFi lines do not (bench switch `BENCH_HB_ANY_PORT` in `config.h`, off by default). In `REMOTE`, 500 ms without one trips the watchdog.
- The watchdog is fed by the Pi bridge process, never by Claude. A slow model decision does not trip it.

## Versioning

- This is protocol v1. `HELLO` reports it. A breaking change bumps the number, and the Pi refuses to drive an ESP32 whose version it does not know.
