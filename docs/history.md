# Project history and detail (moved from CLAUDE.md on 2026-11-01)

The project CLAUDE.md as it stood at commit b28206f, kept whole: the dated history of each stage, the long
explanations behind hardware facts, and superseded values (set A 2.29 ticks/mm and 7.006 ticks/deg, width 225).
CLAUDE.md now keeps only what a session needs and links here. Current values: docs/parameters.md.

---

## LLM Robot Car, V2.1

A Raspberry Pi 5 with a camera and a Claude Code session drives an ESP32 drivetrain. Goal for V2.1: navigate, find an object, dock 50 to 100 mm from it, and return home. Driving only. The SO-101 arm is 3.0.

Read these before changing anything:

- `docs/protocol.md`: serial messages between the Pi and the ESP32 (v1)
- `docs/logging.md`: run IDs, log files, and the planner transaction record (v1)
- `docs/world-state.md`: `get_world_state`, the map file, and the mission state file (v2: home tag frame)
- `docs/control.md`: robotd's control socket, the only way other Pi processes reach the ESP32 (v1)
- `docs/mcp.md` (the robot MCP server, stage 11) and `docs/voice-api.md` (the voice adapter's HTTP API, stage 14)

The reasons behind each decision are in the V2.1 Drive Plan, and the step order is in the V2.1 Build Runbook. Both live in the Claude project, not in this repo.

### Layout

- `firmware/`: ESP32 code (Arduino IDE, C++). `robot_v21/` is the V2.1 sketch: `commands.cpp` parses the protocol, `motion.cpp` runs VEL, DRIVE, TURN, ARC and UNTIL on the per-side speed control (stage 06), `motors.cpp` holds Tier 0, `imu.cpp` the gyro task and the boot I2C scan, `pose.cpp` the pose with the gyro or encoder heading, `timing.cpp` the loop and ToF timing reported in ST (stage 04, fw 2.2.0-imu; 2.2.1-imu adds `min=` to EVT TIER0), `wheels.cpp` the wheel sets (fw 2.3.0-wheels; 2.3.1-wheels adds a yaw calibration per set). fw 2.4.0-gyro (2026-10-30): TURN and ARC end on the gyro angle (a wheel travel cap of 1.5 x ends a move that never gets there with EVT TIMEOUT), DRIVE and UNTIL hold their start heading on the gyro, the encoders are the fallback (EVT `hs=gyro|enc|lost`, `de=`). fw 2.4.1-gyro (2026-10-31, flashed: HELLO fw=2.4.1-gyro on 2026-10-31 and 2026-11-01): the gyro coast time uses a wheel speed of at least 132 mm/s (2.4.0 braked a TURN -90 after 4 deg when the start speed estimate read about 1 mm/s, run 20261031-090200-s06floor). `reference/` holds the Phase 1 sketches unchanged: `step07_local` and `step07b_shorter_turns`. **Step 07b is the default**: AUTO mode in the V2.1 firmware is step 07b's logic. Step 07b is step 07 with one change (escalation turns end sooner: clear distance needed falls from 800 to 500 mm over 45 degrees, cap = minimum + 70 degrees) plus a once-per-second DRIVE diagnostics line. Its DRIVE line says "front wheel" and L/R, but per the encoder note below those are the rear wheels with L and R swapped.
- `pi/`: Python for the Pi 5. `robot/` is the robot stack package (`bridge.py`: the serial link; `protocol.py`; `runs.py`: run folders). `robotd.py` is the long-running process that owns the bridge (stage 07), the map and mission files (`robot/worldmap.py`, in `~/robot_state/`), the voice (`robot/voice.py`) and the control socket (`robot/control.py`). `sim/` holds the fake ESP32 (`fake_esp32.py`, robot_v21 behavior) , `sim_tags.py` (tag sightings from the fake's pose) and `sim_car.py` (fake, robotd and simulated tags in one process, for `tools/test_strategist_e2e.sh`). `tools/` holds one-off scripts and the stage checkers. Go_to_tag demo slice of stage 09 (2026-10-24, pulled ahead for a demo, not stage 09's exit): `robot/gototag.py` (the controller), `robot/tagloop.py` (robotd `--camera`), test sheet `docs/go_to_tag_test_sheet.md`. Demo and voice remote test (2026-10-25): `tools/demo_up.sh` starts robotd (camera, test tags), the voice adapter and the strategist; `demo_status.sh`, `demo_down.sh`; checklist `docs/r4_checklist.md`. Tag pose filter (2026-10-27, after the floor session's off_path runs): `robot/posefilter.py` (median when still, capped blends when moving, held during follow_path), replay `tools/replay_pose_filter.py`, test sheet `docs/pose_filter_test_sheet.md`. Wheel sets (2026-10-29, fw 2.3.0; 2.3.1 on 2026-10-30): `robot/wheels.py` (heights per set), `tools/wheel_trial.py` (guided floor trial, once per set: set A the baseline, set B the chosen set), `tools/check_trial.py` (judge; A, B, B - A and costs, also written to `docs/wheel_decision.md`), test sheet `docs/wheel_trial_test_sheet.md`; ticks/mm by tape only from 2026-10-30 (the ToF reads 5% to 8% short at range: `docs/tof_far_range.md`). Car size (2026-10-30): `pi/config/car.yaml` (width, track, length, wheelbase; `pi/robot/car.py`), one setting for the path checks, the arc reach and the pivot clearance. Calibration day for set B after the washers: `docs/calibration_day_test_sheet.md`. Stage 04 IMU (2026-10-29): `tools/s04_imu.py` (guided bench session), `tools/check_s04.py`, test sheet `docs/s04_imu_test_sheet.md`; robotd's pose filter follows ST `hs` for its heading source. Reactive go_home (2026-11-01, after runs 20261101-090000-demo and -090200-demo: set B turns 12 to 19% of the command while driving forward, about 100% pivoting), reworked the same evening to drive continuously (after the floor session's two-box back-and-forth, runs 20261101-090100 and -090300-demo): `robot/gohome.py` (streamed VEL with the heading held on the gyro, speed by distance up to `open_preset` med under robotd `--max-speed`, one pivot per change of direction, the side kept round each obstacle, obstacles as a few clusters, gaps judged up close; home not in view: pivots in steps looking for it; then go_to_tag's DOCK final, handed over while moving; no map, no anchor), tuning `pi/config/go_home.yaml` (read at every go_home), test sheet `docs/go_home_test_sheet.md`, tests `pi/test_go_home.py`; the fake and `sim_world.Truth` take turn factors (`Scene(turn=)`, sim_car `--turn`, default 1.0,0.15), `sim_world.World` takes `zone_blur` (0.7 matches the floor) and `reads_short`. The strategist calls go_home only for going home. Bench stand rule (2026-10-29, after two 4_tier0 runs failed on a held target): the stand on the floor, wheels clear; ToF targets stand on their own on something solid, never held; s04 and s06 bench re-read the ToF after each target move and show a FAIL as SKIPPED, target moved, repeat, when it changed by more than 20 mm.
- `docs/`: the three contracts and measurement results.

### Architecture

- Strategist: Claude Code on the Pi, seconds per decision, sets goals through MCP tools.
- Local controller: Python on the Pi, about 10 Hz, steers continuously, runs YOLO, owns the map.
- Executor: ESP32, millisecond loop, speed PID, pose, Tier 0 reflex stop, watchdog.
- The robot stack talks to a model only through the MCP server. Nothing else in `pi/` may depend on Claude.

### Safety invariants (never weaken these)

- Tier 0 lives on the ESP32 and fires whatever the Pi says. Step 07 used 150 mm. V2.1 scales it with speed. Docking mode lowers it for one command, at creep speed only.
- Watchdog: the Pi bridge sends `HB` every 100 ms. 500 ms of silence stops the car and leaves it stopped until a new `MODE REMOTE`.
- Backward moves are capped at 150 mm per command, enforced on the ESP32. The ToF faces forward only.
- `STOP` and `BRAKE` always preempt. A new command cancels the one in flight.
- First run of anything new: wheels off the ground, E-stop in hand.

### Hardware facts

ESP32 board: ELEGOO ESP32-WROOM-32 (30-pin DevKitC layout, CP2102, USB-C). Plain WROOM-32, so GPIO 16 and 17 are free.

| Function | Pins |
|---|---|
| Left motor pair (LF + LR) IN1 / IN2 | GPIO 25 / 26 |
| Right motor pair (RF + RR) IN1 / IN2 | GPIO 27 / 14 (GPIO 33 from fw 2.4.8, 2026-12-06: 14 is pulled up in reset; docs/issues.md) |
| I2C (ToF, IMU) SDA / SCL | GPIO 21 / 22 |
| UART2 to the Pi, TX / RX | GPIO 17 / 16 |
| Encoder on the **rear right** motor (RR), channel A / B | GPIO 34 / 35 |
| Encoder on the **rear left** motor (RL), channel A / B | GPIO 36 / 39 |
| Onboard LED | GPIO 2 |
| E-stop input (reserved in the pin table) | GPIO 4 |

- GPIO 34 to 39 are input-only and have no internal pull-ups. Open-collector encoder outputs need an external 10k pull-up to 3V3.
- Encoders are on the rear motors, not the front, and the Phase 1 sketches label them backwards: their "LF" counter (GPIO 34/35) is the rear right motor and their "RF" counter (GPIO 36/39) is the rear left. Confirmed by hand-turning each wheel on 2026-10-17. One encoder per side is enough, since both wheels on a side share a driver. New code uses the real names (RL, RR) and sets the sign so forward counts up; check the sign wheels-up before trusting it. From stage 06a, `rlTicks()` / `rrTicks()` take their forward sign from the saved yaw calibration (`ENC_FWD_SIGN` times step 07b's saved sign for that counter), the same signs stage 05 confirmed wheels-up; without a saved calibration VEL falls back to open loop. AUTO still uses the old names and math, unchanged. In `s0_measure` (which applies the step 07 saved signs) both read negative going forward.
- Car (measured 2026-10-24): length 238, width 225, wheelbase 172.5 mm. Washers on all four wheels (2026-10-30) widen the track and the width: re-measure both on calibration day into `pi/config/car.yaml` (the only place the Pi takes them from). Front tyres are the front-most point, 205 mm ahead of the rear axle (the pose origin). ToF face 50 mm behind them on the centre line, camera lens 35 mm behind them. Gaps to a target are to the front tyres.
- Distance: 2.29 encoder ticks per mm on hardwood (stage 02, `docs/measurements.md`), wheel set A.
- Wheel sets (fw 2.3.0, decided 2026-10-29; set B chosen 2026-10-30, set A the baseline and backup): set A the current hard wheels, tape removed, about 67.5 mm; set B 75 mm soft rubber stuffed with foam, about 4 mm higher and about 11% further per wheel turn. `WHEELS A|B` picks the set (saved in flash, shown in HELLO and ST); `WHEELS CAL <set> <ticks/mm>` saves a measured value, kept apart from the yaw calibration. Speeds, speed control, pose and the speed-scaled Tier 0 use the active set's ticks/mm. Set B: 73.5 mm loaded (axle height x 2, measured 2026-10-30; the firmware estimate from fw 2.4.0), ticks/mm 2.062 by tape after the washers, saved (`WHEELS CAL B 2.062`, 2026-10-31: 2678 ticks over 1298 mm; 2.090 before, which made DRIVE 1000 go 1028 mm). Drift with no heading hold after the washers: +4.5 deg/m (was 6 to 9). An uncalibrated set B starts at the estimate (2.103 from 2.4.0, 2.061 before), uncalibrated: DRIVE, TURN, ARC and UNTIL are REJ uncalibrated, VEL, STOP, BRAKE and Tier 0 work, and Tier 0 and the backward cap treat the guess conservatively (/0.85). fw 2.3.1: a yaw calibration (encoder ticks per degree) per set, `WHEELS YAW <set> <ticks/deg>`, shown in HELLO and ST (`tpd ycal`): set A keeps the saved 7.006 unless one is saved for it, set B has none until saved, and TURN and ARC are REJ uncalibrated on a set without one unless the gyro is ready (fw 2.4.0; DRIVE and UNTIL need only ticks/mm). `WHEELS YAW` accepts 0.60 to 1.50 x the estimate from fw 2.4.0 (ticks/deg depends on speed: B 4.92 at creep, 5.75 at slow). Until then set B's encoder degrees use set A's wheel travel per degree. AUTO keeps the "car" 7.006. The gyro and the ToF do not depend on the wheels. Pi side: `pi/config/wheels.yaml` (diameters, heights on set A) and `pi/robot/wheels.py`: camera and ToF heights follow the set from HELLO / ST (B adds the radius difference). Diameters measured: B 73.5 (loaded), A not yet. The wheel trial (`pi/tools/wheel_trial.py`) measures ticks/mm (by tape) and ticks/deg (the spin against the gyro) and offers to save them; on set A it judges only that the data are valid, on set B one gate (the creep spin reaches 360 with no STALL).
- Motors: 4x JGA25 gear motors on a 3S LiPo (about 11.1 V). Drivers: 2x DRV8871, one per side.
- `R_SIDE_INVERTED = 1`: the right side runs backward for the same command, so it is flipped in software at the final motor write. Every other number keeps its logical meaning. Carry it into any new motor code.
- Breakaway PWM on the bench, wheels up: 140 barely moves, 160 reliably starts. Expect higher on the floor. `WHEEL_MIN_SPEED` is 165, applied per wheel after steering. The stage 06a speed controller uses 165 only to start a wheel from rest and `WHEEL_RUN_MIN_PWM` (150, to be confirmed on the floor) once it turns, because 165 alone gives 162 mm/s on the floor, above the 130 mm/s creep.
- Yaw calibration: 7.006 encoder ticks per degree (measured on hardwood).
- ESP32 core 3.x (uses `ledcAttach`). Wireless upload and WiFi log (`nc robotcar.local 23`) came from Phase 1.
- Pi 5 to ESP32 serial link (3 wires, both sides 3.3 V logic, no level shifter): Pi header pin 8 (GPIO 14, TX) to ESP32 GPIO 16 (RX2); Pi header pin 10 (GPIO 15, RX) to ESP32 GPIO 17 (TX2); Pi header pin 6 (GND) to ESP32 GND. No 5 V or 3V3 wire between the boards. On the Pi this UART is `/dev/ttyAMA0` (`dtparam=uart0=on`, serial console off), confirmed 2026-10-21 by the ESP32 answering `STATUS` over these wires. `/dev/serial0` still points to `/dev/ttyAMA10`, the Pi 5 debug connector, so never use `serial0`. The first line sent after a Pi reboot can be lost (noise on the ESP32 RX while the Pi boots joins it); tools send a bare newline first.
- Screw-terminal breakout (blue): made for 38-pin ESP32 boards, ours is the 30-pin version, so the terminal labels are correct only for 23, 22, TX, RX and 21. RX2 (GPIO 16) is on the terminal labeled "17" and TX2 (GPIO 17) on the one labeled "05". Go by the board pin, not the label. Do not use the terminals labeled GND.
- Power: LM2596 buck powers the ESP32. The Pi 5 runs from a USB-C power bank for now. All grounds common, including the Pi to ESP32 UART ground.

ToF sensor: DFRobot SEN0628, library `DFRobot_MatrixLidar`, I2C address 0x33 (default), 20 to 4000 mm.

- `tof.getAllData(buf)` fills 64 values in mm, row-major: `buf[row * 8 + col]`.
- Mounted with the USB port facing down and the connector on the back. The column index is left/right with no swap. Keep that orientation at any remount.
- Mounted 12 cm above the floor (remounted in stage 03 on a shared bracket with the camera, tilted up about 17 to 18 degrees). Row 7 is the floor-facing row and sees the floor at about 0.5 to 0.6 m. `IGNORE_BOTTOM_ROWS = 1` trims it. Camera center is 8.7 cm above the floor, mounted vertical, but its view axis points 2.85 degrees up (measured from tag heights 2026-10-31, `camera_pitch_deg` in `pi/config/wheels.yaml`; `robot/lens.py` takes it out of every ray). Details in `docs/measurements.md`.
- The bottom-row filter runs once, right after reading the grid, before Tier 0 or steering touch the data.
- Planned for stage 6d (not yet done): a ToF angle test (level versus the current tilt) and a floor baseline rule that replaces `IGNORE_BOTTOM_ROWS`. Each zone stores its open-floor distance and counts as an obstacle only when it reads clearly shorter (start at 80%, 2 frames in a row). Until then, keep `IGNORE_BOTTOM_ROWS = 1`.

IMU (changed 2026-10-20, wired 2026-10-29, firmware 2.2.0-imu, stage 04): Adafruit LSM6DSOX 6 DoF (product 4438), STEMMA QT, on a STEMMA QT to male header cable (4209), sharing the ToF's I2C bus. Replaces the DFRobot SEN0253 (BNO055), which was backordered; Bosch has discontinued the BNO055.

- Wiring (checked by Prasad 2026-10-29: continuity from the IMU's VIN, GND, SDA and SCL holes to the pins, no short between 3V3 and GND, power LED on): SDA to GPIO 21, SCL to GPIO 22, VIN to 3V3, GND to GND, in the same screw terminals as the ToF's wires (blue labels "21", "22", "15" and "2"; the labels are wrong for this board, go by the board pin). With the IMU attached, 2.1.3 still ran demo_up and the ToF read normally.
- Mounting: flat on the floor of the box (3D-printed, non-conducting), chip side up, about 1 cm behind the ESP32, clear of the motors and the buck. Board X arrow to the car's front, Y to its left, Z up. In config.h as `IMU_FWD_AXIS` / `IMU_LEFT_AXIS` / `IMU_UP_AXIS` with signs; a boot check on the accelerometer (+1 g on the up axis) marks the IMU bad if they are wrong. Keep this orientation at any remount, or change the config.
- Address: found at boot, never assumed: 0x6A or 0x6B, WHO_AM_I 0x6C. The boot log and ST `i2c=` list every address that answers. Measured address: 0x6A (s04 bench, run 20261029-090000-s04, `i2c=0x33,0x6A,0x7E`). 0x7E in the scan is most likely the LSM6DSOX answering the I3C broadcast address (I3C is on at power-up); harmless. To confirm, boot once with the IMU unplugged: the scan should then show 0x33 only. No magnetometer.
- A raw gyro and accelerometer, not a fusion chip. The firmware (`imu.cpp`) does not use the Adafruit library: it reads only the up axis's 2 bytes every 5 ms through the ESP32 I2C HAL (the register map was checked against Adafruit_LSM6DS's source). Wire.requestFrom would let an IMU read overwrite a ToF chunk in Wire's shared receive buffer. 500 deg/s range, 416 Hz. Bias averaged at boot while still, then re-measured slowly whenever the encoders show the car stopped. The pose heading comes from the gyro while it is healthy and IMU ON, from the encoders otherwise (docs/protocol.md). AUTO keeps step 07b's encoder heading.
- Wheels up, the body does not turn, so the gyro heading does not follow TURN: wheels-up checks of the pose need `IMU OFF` (s06_bench.py sends it).

### Decisions that shape later code

- Camera works at 640x360 MJPG, 30 fps, fisheye calibration in `pi/config/camera_calibration.yaml`. The 4:3 modes crop the sides.
- Docking on a box or shelf face uses the ToF for the stop distance.
- Docking on a small floor object uses a blind final approach: the camera measures the object (ground-plane distance and bearing) from 30 to 40 cm out, the car centers on it, then drives the remaining distance minus the stand-off at creep on the encoders. The camera cannot see the floor closer than about 24 cm and the ToF cannot see small floor objects, so keep that last stretch short and straight. Tier 0 stays active.
- Voice output (decided 2026-10-21): a USB speaker on the Pi, Piper text-to-speech with a British English voice. robotd owns it through a speech queue that never blocks the control loop. robotd announces status events (stage 09); the MCP server gets `speak(text)` (stage 11). Not built yet. The hook is in place: `Robotd.subscribe()` gives a bounded queue of every robotd.log event, and a full queue drops events instead of waiting, so speech plugs in as a subscriber without restructuring robotd.
- Voice chosen (2026-10-22): Piper en_GB `northern_english_male`, medium quality. Model in `~/models/piper` on the Pi, Piper in its own venv (`~/venvs/piper`).
- AprilTags (decided 2026-10-22): printed AprilTags mark home and the doorway. The vision module reads each tag's distance, bearing and heading. Go home means finding the home tag and docking to it. The home tag is the map origin, and any tag sighting resets the pose.
- Speed profile (decided 2026-10-22): fast on open floor, ramping down to creep near the target, never stop and go. The speed-scaled Tier 0 is what makes fast safe. Behaviors get smooth motion by streaming VEL with a speed ramp from the local controller, not by chaining DRIVE or TURN, which brake at the end of every command.
- AUTO Tier 0 (decided 2026-10-22): AUTO keeps the fixed 150 mm Tier 0 so it stays exactly step 07b. The speed-scaled Tier 0 applies in REMOTE only.

### Working rules

- One stage at a time, in the order of the Build Runbook. Do not start a stage until the previous one passes.
- Build order (decided 2026-10-20): stages 01 to 05, then 07 (fake ESP32 in `pi/sim/`, then the bridge against the fake and the real ESP32), then 06 in the order 6a, 6c, 6d prep, 6d, 6e, 6b (6b on encoders only until the IMU arrives), then 08 to 13. Stage 04 (IMU) whenever the part arrives. One Claude Code session, one step at a time.
- Every stage ends with `pi/tools/check_<stage>.py`, which reads the run's logs and prints PASS or FAIL per exit criterion. All thresholds in `pi/config/exit_criteria.yaml`.
- When diagnosing, ask for a fresh log first. Do not mix data from earlier runs with new observations.
- Read library source before trusting the wiki. The Phase 1 sensors had README addresses that were wrong.
- Parts: plug-in connectors only (no soldering) and short shipping time decide.
- Never commit secrets. WiFi name, WiFi password and OTA password go in a local `secrets.h`, which is gitignored. The Phase 1 sketches use `jev_secrets.h`, also gitignored.
- Workflow (decided 2026-10-19): Claude Code on the Pi writes all code, firmware included, and pushes. Prasad copies firmware to the Mac with scp and flashes it from the Arduino IDE. Claude Code does not flash the ESP32. Commands Prasad uses are in `docs/cheatsheet.md`; add new ones there when a stage introduces them.
- Hardware tests are run by Prasad. Claude Code writes code and tests, and does not move the car until the Claude-drives-the-car stage.
- Logs for manual tests are named by stage and run, for example `s06a_run1.txt`.
- Every test sheet starts with a setup card: room (hardwood only, never carpet), clear area, props (light-coloured: the ToF can miss black ones), an ASCII sketch with every position and distance, the power plan, and a step table (car on the floor or the stand, moves or not, Pi on wall power or the power bank, props, what to measure from where to where, pass mark). Order the steps so each physical setup is done once. Guided session scripts print the card, a SETUP line before every step, and a CHANGE banner that waits wherever the surface, power or props change.
- No em dashes in docs or comments written for Prasad.
- Quiet hours (decided 2026-10-30): when coding or testing at night (21:00 to 08:00, Pi time), keep the car's speaker quiet. Before any test or tool that can play sound (robotd, demo_up, the voice tests, anything with Piper), run `amixer -c UACDemoV10 sset PCM 15%`. Test runs never raise the volume. demo_up keeps setting 80% for demos; `demo_up.sh --quiet` sets 15% instead.

### Test ladder

Every layer climbs these in order: unit tests on the laptop, the fake ESP32, recorded data, bench with wheels up, then the floor.

## Semantic stages (from 2026-11-12)

### Stage 5, map validation and drift correction (2026-11-13)

Session 20261113-090000 (stage 4's drive, night, room lights) through `map_session.py correct`: loop closure at tag
10 704 mm, 7.1 deg before, 246 mm, 2.2 deg after with tag 10's return held out of the solve; repeat passes median 322
to 96 mm, p90 429 to 367 (the top of the long straight stays apart); the anchors' visits 11: 1616 to 57 mm, 12: 885 to
74, 13: 370 to 19. Anchors 12 and 13 written to map.json (map.json version 4, house_graph.json version 2) from a robotd
on the fake ESP32 with the real robotd down; backups of both files in
`~/robot_state_backups/20261113-0900-before-s5-anchors/`. Tag 11 not written: never seen nearer than 2016 mm, so its
facing is unmeasured (the anchor pass on docs/map_validation_test_sheet.md).

Camera yaw, the evidence (not applied):
- Stage 2 tag check (2026-11-11, ~/tagchecks): the car placed head-on at 1, 2 and 3 m from tags 10 to 13 read bearings
  of -1.1 to -5.4 deg, all 12 negative, median -1.9; the camera sat on the tag's normal (its angle round the tag near
  0). That fits a camera pointing about 2 deg left of the car's axis, and equally a car placed turned 2 deg the same
  way each time: one sighting cannot tell the two apart.
- Tag 10's -5 deg facing in stage 4 is gyro drift, not the camera: +0.4 deg on the first visit (just anchored), -7.35
  on the return (the loop closure's 7.1 deg).
- Straight segments of the stage 4 drive toward a tag (the tag's angle against the direction the car moved in the
  tag's frame): +10.7, -0.9, +0.9, +4.2, +9.3 deg, all 200 to 560 mm long. Too short and noisy; none meets camyaw's
  400 mm within the trusted range.
- The pose graph with the yaw solved: +0.88 +/- 0.43 deg. On a synthetic drive with a true 2.0 deg it returns 1.3 to
  1.4, so it reads low. With the yaw in the solve the anchors' visits agreed slightly worse (57 to 72, 74 to 86, 19 to
  44 mm) and the held-out loop closure was 256 mm instead of 246.
- So: the same sign from two sources, sizes not settled. The tag 11 anchor pass (head-on, 2.5 m to 1 m, three times)
  gives `map_session.py camyaw` clean segments. Three or more within 2 deg of each other: then add camera_yaw_deg to
  wheels.yaml and turn it out of every ray in robot/lens.py, as camera_pitch_deg.

The zigzag between places 10 and 5 (t 688 to 699 s of the session): a pivot right into something (three Tier 0 stops
in the pivot, min 102, 90, 86 mm), three back-ups of 100 mm (DRIVE -100 creep) along heading -35, a pivot left to +9,
then driving on; two dead-man stops just after (Wi-Fi). No pose reset and no tag correction there (tag 12 was not in
map.json yet: tag_pose_unknown). Real motion, not a bug.

Tag 10's distance reads long: median residual -45 mm in the corrected solution (the measured distance longer than the
geometry), as stage 2's 1058 mm at 1 m. The other tags' residuals are near 0. Worth checking the printed square of tag
10 against tags.yaml's 162.6 mm.

### Stage 5 diagnosis: the Check drive's 109 deg (2026-11-13, afternoon)

Anchor pass 20261113-090400 wrote tag 11 and refined 12 and 13 (map.json version 9). Check
drive 20261113-090500 with the three anchors live: loop closure 2503 mm, 109.4 deg after 55 m. Run
20261113-090300-demo.

What it was not: the anchors' facing convention. housegraph.tag_from_sighting writes face = car heading minus the car's
angle in the tag frame, worldmap.car_pose_from_tag uses car heading = face plus that angle: the same. On the data, at
the same moments tags 12 and 13 disagreed with the pose by the same angle as tag 10 (840 s: 42 against 36 to 47; 1480
to 1630 s: 99 to 104 against 96 to 112), and every anchor correction carried dh 0.0 (530 of them).

What it was, in three parts:
1. The heading drifted, from the POSE SETs, not the gyro. Tag 10's heading minus robotd's grew 0.2 (to 120 s), 15.5
   (end of the anchor pass, 523 s), 36 (620 s), 48 (900 s), 76 (Check drive start), 114 (its end). The gyro's own
   integration rebuilt from the ST lines (hg between sets, el/er for distance) stayed within 1.5 deg of tag 10 for 22
   minutes (240 to 880 s: 823 deg of net turning, 0.2 deg off). Every applied correction is a POSE SET, which writes
   the heading in full; robotd took it from _pose_now: the newest ST's integer h (about 70 ms old, up to 290)
   advanced by the commanded wheel difference. In a pivot that wiped the turn since the ST was sampled:
   `542855 RX ST ... h=-107 hg=-107.4 gz=10.1` then `542932 TX 3695 POSE SET 529 -1179 -105` (the filter's dh 0.0).
   1231 pairable sets lost 64 deg. With the anchors live the corrections came all round the house, in the turns.
2. Nothing took it back out. On the gyro a still, trusted window only nudged the heading, at most CAP_DEG, under the
   1 deg deadband, so never sent: `1000533 tag_seen tag=0 dist=1166 ... raw=1321,194,-167.3 pose=1033,-847,145
   mode=stationary why=stationary_agrees ... spread=1.0` (48 deg off, 1.2 m from tag 10, for 7 minutes). Moving, a
   heading error over 15 deg is ignored. And with teleop on, robotd never counted the car as still.
3. With the heading wrong, the anchors' distance-and-bearing positions swung round the tags: tag 11 asked for about
   2000 mm (`542932 tag_seen tag=11 dist=3808 ... off=2039,12,12.3 ... why=capped`), let in at 25 mm a sighting after
   three agreeing ones. The first anchor correction that moved the pose the wrong way: 542975 `pose_reset src=tag11`.
Also: between the aborted Check drive 131831 and 131849 the car was carried back to the start and turned about 95 deg
by hand (1353 to 1363 s, encoders still, gz to -73); corrections built on a 1 Hz idle ST taken before that wiped part
of the turn (`1361272 ST hg=104.5 gz=14.1`, `1362030 POSE SET ... 105`, `1362275 ST hg=107.1`), and robotd, with teleop
on, never re-placed the car (2.4 m and 77 deg off at the Check drive's start).

Fixed (robotd, robot/posefilter.py): PoseSetter (the set's heading from the gyro's float hg and rate gz over the ST's
age, the integer's rounding carried); a fresh ST before a set when the newest is over ST_FRESH_MS old; no set while
the gyro turns (TURN_RATE_MAX_DEG_S moving, STILL_GZ_DEG_S still); no set for a few mm; still also needs the gyro
still, and a standing teleop counts as still; a trusted still window re-sets a heading off by REANCHOR_DEG; the anchor
guard and live_anchors in pi/config/pose_filter.yaml (anchors off until a floor Check drive shows the fix).

Replay (pi/tools/replay_check_drive.py: the ESP32's motion rebuilt from the ST ticks and gyro with the set jumps
taken out, every tag_seen through the old or fixed code at its logged time; a set loses the turn between the ST's
sample and its landing):

| | tag 10 minus pose per visit (deg) | loop closure | tag 12 | tag 13 |
|---|---|---|---|---|
| robotd on the car | +76, +96, +114 | 2503 mm, 109.4 deg | (not listed) | (not listed) |
| replay, old code | +85, +100, +119 | 2900 mm, 116.3 deg | | |
| replay, fixed, anchors live | +2, +9, +1 | 188 mm, 11.7 deg | (not listed) | (not listed) |
| replay, fixed, home tag only | +3, +9, 0 | 184 mm, 11.7 deg | (not listed) | (not listed) |

Stored: 12 and 13. The return of the first loop with 12 and 13
live (560 to 883 s, clean 10 Hz data): car 1691 mm, 42.1 deg; old replay 2632 mm, 63.5; fixed with anchors 388 mm,
-2.0; fixed home only 1098 mm, -5.5. The fixed Check drive still comes back about 11 deg off: the replay rebuilds 195
steps where an old set landed inside a fast med-speed pivot from one gz sample each (up to 30 deg of uncertainty in
all) and cannot see the hand turn's wiped part; the first loop's 823 deg of turning drifted 0.2 deg. So not proven
within s5_validation offline: live anchors stay off until a floor Check drive with the fix. The guard refused all of
the fixed replay's anchor corrections in the Check drive (the replayed pose 0.5 to 1.5 m from them mid-loop), so the
anchors did nothing there, for good or bad.

Camera freeze (run 20261113-090200-demo): the last frame at 68.3 s (frame 666; the vision lines say frames=666
error=none from 70 s to the end at 472 s). Nothing in robotd.log or bridge.log at that moment but the car being turned
by hand (60 to 68 s: gz up to 97 deg/s, encoders still), throttled=0x0 (no undervoltage since boot), and no kernel log
from before the 13:27 reboot (the journal keeps the current boot only), so USB, power or the UVC driver cannot be told
apart. camera.py's reader had no way back: read() either blocked or kept returning no frame, and nothing watched the
frame age. Now robotd's camera watch logs camera_stall after 2 s without a frame, shows it in status, demo_status and
on the joystick page, and has the reader thread reopen the camera (a read timeout set where OpenCV takes it).
Next time: `journalctl -k -b` and `dmesg | grep -i -E "uvc|usb"` before demo_down, and keep the USB cable's strain
relief clear of the hand when turning the car. Making the journal persistent (Storage=persistent) would keep it over
reboots.

map_session.py report crashed on anchor-pass sessions (KeyError spread_mm): an anchor pass's anchors carry the
correction's 1-sigma (sd_mm, sd_heading_deg), not the raw spread. It prints either now.

### Stage 6, semantic labels (2026-11-14)

Built by Codex on branch codex-s6 (AGENTS.md), reviewed and merged by Claude Code. Session 20261113-090000's 60
panorama frames, one Gemini Robotics-ER 2 call each (`pi/tools/label_session.py`), then a cache-only rebuild with
the label merge groups, the ignore list and the person's standing-zone overrides (`pi/config/label_zones.yaml`):
labels/rebuilds/20261114T090800-30edf89d. Published into ~/robot_state/house_graph.json as version 5 with
`pi/tools/publish_s6_labels.py`: 4 zones (living room p01 to p03, hallway p04, family area p05 to p07, kitchen p08
to p10), 99 landmarks, 297 sees and 84 contains edges; places, trail and tags unchanged.

Accepted known limit (`exit_criteria.yaml s6_labels.known_limits`, a WARN for this session, not a FAIL): key landmark
uncertainty. The digital piano, one of the two stairs entries and four of the seven couches are low confidence:
seen only from places too close together (the piano from p01 and p03, about 100 mm apart, under `min_baseline_mm`),
so they fall back to the range prior. Their bearing is measured; their range is not. The piano's (4304, -10) is
p01's lens (1804, -6) plus exactly `single_range_mm` along that ray. It agrees with the hand measurement (4.14 m from
tag 10's wall), but the agreement is the prior happening to fit, not a triangulation. The single-view uncertainty
(`single_uncertainty_mm`, 2.5 m) is a flat prior, not calibrated. Fix: a daylight mapping drive after the wheel
repair, with panoramas far enough apart round the piano, the stairs and the couches.


### Stage 6b, corrected daylight session labels (2026-11-15)

Built by Codex on branch codex-s6b (commits 3a4ce0e, 82ec98f, 15bd7a8, d598870), reviewed at checkpoint 3, merged
by Claude Code. Session 20261115-090100 (15 places), its stage 5 pose-graph correction (`map_session.py correct`,
correction/ written 12:35), Gemini run labels/gemini/20261115T090200-43b0e713, then the cache-only rebuild
labels/rebuilds/20261115T090300-9a2f9cd9 with the session's zone overrides: 5 zones, 142 landmarks (52 high, 90 low).

Geometry: `label_session.py --corrected` applies the pose-graph correction only (`mapcorrect.apply_to_graph` on the
session's places_corrected.jsonl and trail_corrected.jsonl, camera yaw not applied). The distance multiplier 1.014
and gyro multiplier 0.994 from `pi/tools/offline_calibration.py` are a report (artifacts/s6b/calibration.json),
applied nowhere. Place shifts from live version 6: p01 to p05 12 to 60 mm, p06 100 mm, p07 to p15 376 to 752 mm
(largest p11). Tag 13 still fails corrected visit agreement (192 mm, limit 150), so the corrected tags carry
`correction_not_written` and map.json's measured anchors are unchanged.

Published into ~/robot_state/house_graph.json as version 7 with `publish_s6_labels.py --replace-places` (new, off by
default): corrected places, trail, tags and correction with the semantics, shifts in `labeling.published.replace_places`.
Backup ~/robot_state_backups/20261115-0900-before-s6-publish (holds version 6). check_s6_labels.py on the live graph:
13 PASS.

Open item: pi/test_go_home.py's 300 mm gap case fails (arrives round the wall, not through the gap; at checkpoint 3 it
stalled after 20.7 s). It fails the same way on semantic 200af95, before any stage 6b change, so it is not from this
work. Not fixed yet.

### Gyro scale and ball range, prepared (2026-11-15, evening)

fw 2.4.3-gscale (compiled, not flashed): `IMU SCALE <f>`, 0.95 to 1.05, saved in flash (Preferences "imu"), multiplies
the bias-corrected gyro rate before integration; HELLO `gscale=`, ST `gs=`; robotd logs it (`connected gscale=`,
meta.json `esp32_gyro_scale`). The fake has it (test_imu_scale: the gyro heading over a TURN 180 is 0.994 x the body's
turn after IMU SCALE 0.994). 2.4.3 is built on 2.4.2, so flashing it also brings the Tier 0 latency 340 ms for the
first time; the f_tier0 check in docs/tier0_retune.md is still open. ball_check.py gained a range ladder (seven marks,
guided, one frame saved per mark) and an optional offline Gemini step; check_gyro_scale.py compares one Check drive
with 20261114-090000. Session: docs/gyro_scale_ball_range_test_sheet.md. Found on the way: robot/lens.py
MAX_GROUND_MM (2500) means live vision gives no ground range for a ball at 3.0 m; the ladder measures past it.

### Tier 0 latency stays 150 ms; fw 2.4.4-gscale (2026-11-15, late)

Prasad's decision: keep Tier 0's latency at 150 ms. Two days of mapping and joystick driving on 2.4.1 (stages 4 and 5)
had no Tier 0 problem, and the behaviours slow by distance before an obstacle. 2.4.2's 340 ms (docs/tier0_retune.md,
compiled 2026-11-01, never flashed) is closed as not adopted; that file keeps the analysis and its known limit (a
straight VEL at med into a box face stopped 20 mm short of it). 2.4.3-gscale, which carried the 340, is superseded
unflashed by 2.4.4-gscale: 2.4.1's Tier 0 plus IMU SCALE, HELLO `t0lat=150`. check_gyro_scale.py now needs fw 2.4.4
(exit_criteria `gyro_scale.min_fw`); the fake's HELLO sends `t0lat=150`. The test sheet no longer expects earlier stops.


### Stage 7: semantic landmark navigation, offline (2026-11-15, night)

Codex built go_to_landmark for house-graph landmarks (robot/navigation.py, pi/config/navigation.yaml): it picks the
landmark by id or zone-qualified name, routes on the recorded trail (Dijkstra, no shortcuts), drives follow_path legs
with a pivot between them, goes round a blocked leg with GoHome's reactive controller (point_goal mode, no tag finish)
and stops facing the landmark. Review by Claude Code changed two things. viewpoint_mm is now the camera lens's range
to the landmark (the ball ladder measures lens range): the planner looks for a rear-axle trail point at viewpoint_mm
plus tags.CAMERA_AHEAD_MM, and the result reports the planned lens range, the rear-axle range, beyond_requested when
the trail goes no nearer (piano and the living-room couch on v7), and end_lens_distance_mm. The landmarks op lists
every map.json record again (Codex's version dropped non-tag ones; test_worldmap caught it). Open: the trail graph
joins only where trails share a point, so the piano and coffee table routes run out to p03 and back (about 2 m and two
half-turn pivots); a join between trails driven side by side would cut that. Floor test: docs/stage7_nav_test_sheet.md.

### Stage 7: side-by-side joins, creep pivots, go_home's trail back, drift at tag 10 (2026-11-17, night)

Before the first stage 7 floor session (Prasad: fewer pivots, the tyres are wearing). Code only.

- Planner (robot/navigation.py): trails that run side by side are joined across (`side_join_mm`, only where the hop
  saves `side_join_saving_mm` of trail, both trails in a common zone, no high-confidence landmark in the hop's
  corridor). The piano and coffee table no longer go out to p03 and back. `trail_simplify_mm` went from 20 to 80:
  the 20 mm chord kept every wiggle of the recorded trail as its own leg and pivot (island: 34 planned pivots), while
  the trail itself is only good to about 200 mm (p90 repeat-pass separation 199 mm after correction).
- Pivots: every navigation pivot at `pivot_preset` (creep), go_home's `spin_preset` creep (was slow).
- Found in the sims, fixed: (1) docked at home the ToF reads about 125 mm, under a creep pivot's threshold, so
  every go_to_landmark from the dock would have refused its first pivot; it now backs up just enough once first
  (`face_backups`). (2) The reactive go_home cannot find home from another room (no map: it looks round and gives up
  with no_target_in_view), and from the coffee table (54 deg round tag 10's normal) the dock's ToF met the wall too
  obliquely and ended no_face. go_home now drives the planner's trail back first from another zone or from over
  `home_direct_max_deg` round (navigation.yaml `home_trail`, behaviour go_home_trail). (3) Held sightings taken in a
  pivot set the hold release's median (a sim release after the final face asked for 306 mm and 14 deg and applied
  its capped 99 mm and 3 deg): the pose filter now drops held sightings while the gyro turns faster than
  TURN_RATE_MAX_DEG_S (why `held_turning`), as moving ones already were.
- Gyro scale part A dropped from docs/gyro_scale_ball_range_test_sheet.md: fw 2.4.4-gscale and IMU SCALE 0.994 are
  on the car, and check_s7_navigation.py now reports the pose error at tag 10 per metre for every trip that ends with
  go_home, against the anchors-off baseline 20261114-090000 (WARN, never FAIL). The camera loses the raised tag
  about 0.4 m out, so the error is what tag 10 corrected on the way in; the sims put that method's own error at
  up to about 35 mm and 1 deg per trip.
- Sims and the evening's order: artifacts/s7/report.md, docs/stage7_nav_test_sheet.md.

### Evening sheet simplified, ball ladder folded in (2026-11-17, late)

docs/stage7_nav_test_sheet.md is now the whole evening for one person: step 0, the ball ladder on hardwood then tile
(robotd down; it was the gyro sheet's part B), demo_up, then the four trips. No taping of viewpoints in map
coordinates and no landmark reference point: go_to_landmark saves a settled camera frame at the end (`frame`) for
"landmark in the middle third: yes or no", and prints `planned_tyre_gap_mm` for one tape from the front tyres to the
landmark's nearest face; it also prints `max_speed_mm_s` and `tier0`, so the row comes from the result.
check_s7_navigation.py judges `tyre_gap_error_max_mm` (was viewpoint_error_max_mm on the rear axle) and the bearing
as the frame's middle third plus the result's bearing error. Wording: tag 10 is on the wall (the fake's box under it
is only the sim's stand-in).

### Stage 8: find the ball by a landmark, merged (2026-11-18, night)

Codex built find_ball on 7291c68 (codex-s8, dc991a8): the stage 7 route to the landmark, looks ahead and each side,
one creep forward when the arrival is past `find_ball.detect_range_mm`, approach_object's dock, a house-graph ball
sighting through robotd (map_lock, housegraph.Store.write: atomic, versioned, the navigated session only), and a
celebration. Merged by Claude Code onto 57456f6 (conflicts in robotd's _go_semantic resolved to keep its home trail
return, back-up and pivot counts beside Codex's owner mode). Review changes:
- The celebration is only the wiggle (`find_ball.wiggle_deg` each way, creep); the 360 spin and its
  `celebrate_spin` setting are gone (a config still carrying it is refused). Every find_ball pivot (looks,
  approach's turn toward the ball, wiggle) is at navigation.yaml `pivot_preset`; the looks back up first when the
  ToF is too near, the wiggle never does (it would spoil the dock gap).
- Sound: a short rising C-E-G chime synthesised by robot/voice.py (no bundled file, nothing to license), then
  "Found it!", both through robotd's speaker queue. Codex's quiet-hours cap stays: from 21:00 to 08:00 every sound
  robotd plays is capped at `voice.QUIET_VOLUME`, never raised; demo_up --quiet now reads that constant.
- One home per number: the dock tolerance moved to vision.yaml `find_ball.dock_tol_mm`, UNTIL's 2000 mm cap is a
  named constant (docs/protocol.md).
- Measuring as stage 7: find_ball's `frame` is taken at the approach's measuring point (docked, the ball is under the
  camera's view), one tape from the front tyres to the ball after the wiggle, and the chime heard; Tier 0 and the
  graph sighting come from the result (`tier0`, `sighting_written`). check_s8_find.py and the sheet follow.

### Stage 7 repeat: direct driving inside a zone, one rear-axle reference, camera stalls (2026-11-19)

The floor session of 2026-11-19 (run 20261119-090000-demo, four go_to_landmark trips, all arrived) showed two route
faults and a camera fault.

- Every trip, out and home, went 1.3 to 1.7 m south toward tag 11 first and then turned about 60 deg toward the
  piano: the planner (navigation.route) only drives the recorded trail, and from the dock the nearest trail segment
  is the mapping drive's first leg, p01 to p02 toward tag 11, with p01 to p05 linked only through p02, p03 and p04.
- The island's go_home failed twice in its trail return. Both times the leg to a trail bend was refused
  (path_blocked: something 170 to 360 mm past the bend, a dining chair pulled out by p14, and an unmapped thing past
  it). The recovery steered go_home's controller by the front tyres' gap but arrived only on the rear
  axle within 100 mm, so the front had to push 100 to 300 mm into the thing: it orbited for 60 s (timeout, ending in
  a Tier 0 in a 123 deg look pivot) and on the second try wandered between the couch and the coffee table (dead_end,
  the pose about 1.6 m off). The third try started after the car was carried by hand.

Changes (navigation.yaml, robot/navigation.py `plan`, robotd `_go_semantic`, `_direct_stage`, `_trail_stage`,
`_reactive_drive`, robot/gohome.py; docs/control.md):

- Direct driving: where the car and its next goal share a zone, a straight drive with go_home's avoidance, kept to
  `direct_corridor_mm` (600) either side of the line; going round something it leaves the corridor only on the side
  kept and only along a lane inside the ToF's view. The trail is kept `doorway_trail_mm` (800) either side of a zone
  change and through `trail_zones` (the hallway). A direct line near a high-confidence landmark is driven on the
  trail instead; a final viewpoint whose line meets one turns round the landmark on the viewpoint circle (the
  living-room couch's turns 10 deg off the armchair). The final goal is on the line from where the last stage
  starts, so the car arrives facing the landmark. go_home's way back ends straight on tag 10's normal.
- One reference: every position check is on the rear axle, and go_home's controller in point-goal mode now steers on
  the rear axle's distance too. A trail point other than the final one is passed within `pass_mm` (300), and its leg
  puts the front tyres on the point (the rear axle 205 mm short), so a leg never ends past a bend. A refused leg, an
  obstacle stop or a Tier 0 goes to a recovery that skips the point once within `skip_mm` (700) when the line on to
  the next point is clear in the ToF memory. Any reactive drive stops with `lost_route` beyond `lost_route_mm` (1200)
  from its route, or `no_progress` after `recovery_timeout_s` (30) without getting 150 mm nearer. `rejoin_mm` is gone.
- A facing pivot whose sweep is blocked the short way tries the long way round (at most 270 deg). Off the dock the
  far trips' -124 deg pivot is refused and the long way (236 deg) taken, with the fake's wall in place of its old
  home box too (2026-11-19, later): after the back-up (Tier 0's pivot threshold plus 30 mm on the raw reading) the
  remembered wall point is 199 to 204 mm from the ToF against a 204 mm limit, and go_home's sweep_block refuses any
  in-view point under the limit even when the pivot does not bring it nearer (its body check has that exemption,
  its ToF check does not); the short way keeps the wall in view longer.
- Logging: controller.log `event=plan`, `drive` / `drive_end`, `refused` (with the ToF line, the grid's columns and
  the nearest ToF points), `skip`, `recover_end`, `pivot_other_way`; one `route/1` record per behaviour in
  planner.jsonl (readers of the model's records take `schema: planner/1`).

Camera: 24 `camera_stall` / reopen events in the run (about one a minute) and one `cannot_open_camera` lasting 8.7 s
(the device left /dev: a USB disconnect). 22 of the 24 stalls began within about 150 ms of a motor start (the first
VEL of a leg, or a TURN or DRIVE starting from still); the run had 196 motor starts. The five demo runs from 2026-11-13
to 2026-11-15 on the same camera code had 543 motor starts and no stall. YOLO was off; the camera is alone on a USB 2
bus at 480M, 640x360 MJPG 30 fps, well inside its bandwidth. (The ball ladder's tile runs 1 and 2 that morning read
ranges 60 to 200% long because the car straddled tile and hardwood and sat tilted; run 3, on flat tile, read
normally. That says nothing about the camera's mount or cable.) The Pi rebooted at 11:16 and the journal is not kept across reboots, so
the run's kernel log (USB resets, under-voltage) is gone; the boot after showed throttled=0x0, 52 deg C, 5.14 V.
Reading: hardware, the camera's USB connection or cable picking up the motors' start-up current, not software. To do
on the car: reseat the camera's USB plug at both ends, route its cable away from the motor leads and the DRV8871s, a
ferrite clamp on it if one is at hand, and keep the journal (`sudo mkdir -p /var/log/journal && sudo systemctl restart
systemd-journald`). Software: the stall is called after 1 s (was 2) and the reopen asked for at most every 3 s (was
5), with a 0.7 s read timeout (was 1.5), and robotd now logs the Pi's temperature, throttle flags and 5 V input
(robot/pihealth.py: `pi_health`, `health` fields, `pi_power` on a change) and the kernel's USB lines after each stall
(`camera_kernel`), so the next run says whether it is power or the cable.

The fake's home (2026-11-19, later): tag 10 has been taped flat on the living room wall since 2026-11-08, so the stage
7 fakes now dock against a wall (sim_car.home_scene(wall=True), face at x = 0, y from -3500 to 1500) instead of the
old 400 x 300 mm home box. The baseboard is two constants in pi/sim/sim_car.py, BASEBOARD_HEIGHT_MM and
BASEBOARD_DEPTH_MM, both 0 until measured. The go_home, approach and demo2 fakes still use the box.

### Stage 7 second session, the dock fix, power open (2026-11-21)

Run 20261121-090200-demo (plus 20261121-090000-demo, the watchdog stop, and 20261121-090100-demo). fw 2.4.4-gscale,
IMU SCALE 0.994, graph v7, live anchors off. Checker `check_s7_navigation.py s07_run2.json` (s07_run2.txt): every
trip that started docked arrived, with its end frame in the middle third and go_home docked (gaps 57 to 69 mm);
time, speed and Tier 0 within their marks. Run 1 failed (below). No living room couch trip: the coffee table
(picked by name) was sent twice; "couch in the living room" resolves to the living room couch, so it was the command, not the
resolver. Drift at tag 10, six trips, 61.3 m: 10.8 mm/m and 0.039 deg/m pooled, against the anchors-off baseline's 18.7
mm/m and 0.086 deg/m (three short living room trips WARN per metre; the family area and island trips 11.4 and 7.0
mm/m). The island trip: a 13.2 m route, 24 pivots (836 deg), 92 s; its go_home went round the pulled-out
dining chair untouched. go_to_tag tag_id=11 refused bad_args (anchor tags are never targets).

- The dock fix (the bug): the session began with go_home from about 2.5 m out (past the still anchor's 2000 mm), it
  docked, and the camera lost tag 10 about 0.4 m out, so no still sighting ever fixed the pose; go_to_landmark was
  refused `not_safe_to_move` ("needs home or a tag 10 pose fix"), in run 133839 as well. Prasad moved the car by hand
  to about 2.1 m out to get a still fix; trip 1 then hit Tier 0 in its first pivot there (the end frame shows a
  rucked-up rug) and its result said `tier0: 0` (a pivot's Tier 0 ends no leg). Fixed in robotd: a go_home that docks
  on the home tag with the pose not anchored sets the docked spot (tag 10's pose, the front tyres the dock's own gap
  from it, facing it; src home_spot, `pose_reset why=dock`, the result's `pose_fix`); an anchored pose keeps its own.
  The go_to_landmark result now counts every EVT TIER0 since its start. Fake: test_go_home.py `dockfix` (8 mm, 1.5
  deg from the truth).
- The watchdog's label: after the watchdog trip robotd logged `pose_unanchored why=esp32_reset`, but the ESP32 did
  not reset (esp32_ms=136703 went on; the firmware's watchdog only sets IDLE, which sends HELLO). A HELLO mode=IDLE
  within 500 ms of EVT 0 WATCHDOG now logs `pose_kept why=watchdog_idle` and keeps the anchor; other unasked HELLOs
  still unanchor. Fake: test_go_home.py `watchdog`.

Power, open (Prasad to fix): the Pi saw undervoltage all session. Kernel (`hwmon hwmon3`): 55 "Undervoltage detected!"
on 2026-11-21 between 13:28:40 and 13:56:16, each cleared ("Voltage normalised") within 2 to 4 s. robotd's pi_health
at the first run's start (13:28:33) read throttled=0x0, 5.034 V; from 13:28:43 every health line read 0x50000
(undervoltage and throttling since boot) with pi_5v 4.89 to 5.03 V at the 10 s samples (the dips are shorter than
that). The freeze: in run 20261121-090000-demo bridge.log has no line at all, TX or RX, from t=53025 to 55843 ms
(13:29:26.0 to 13:29:28.9): the whole robotd process stopped for 2.8 s, its serial reader too, so no HB went out and
the ESP32's watchdog stopped the car (`latched why=watchdog`, health hb_gap=2818). The kernel had logged undervoltage
from 13:29:22 to 13:29:26, just before. Reading: the supply sags (the Pi's power bank under the Pi, camera and YOLO
load) and the Pi throttles or stalls; not software. The journal is not kept across reboots, so these kernel lines
are gone after the 2026-11-21 afternoon reboot (this paragraph is their record); after that reboot throttled=0x0.
Open: Prasad's power change; then a session with `vcgencmd get_throttled` 0x0 throughout and no hb_gap over 300 ms.
To do on the Pi: keep the journal (`sudo mkdir -p /var/log/journal && sudo systemctl restart systemd-journald`).

### Stage 8 floor session 1: lost approaches, the search, go_home at the couch (2026-11-22, morning)

Run 20261122-090000-demo (fw 2.4.4-gscale, robotd --yolo --max-speed 420). Five find_ball runs: piano try 1 lost,
piano try 2 docked (76 mm) but ended `esp32_timeout` in the wiggle, piano try 3 not_found, console table try 1 lost
(the white wiffle ball), console table try 2 lost (the yellow ball, with the wiffle ball also in view). Two go_home
calls from the living room couch viewpoint ended `dead_end`. Every ball detection in all three lost approaches had
`level: true` (ground 376 against size 394 mm, piano try 1): the level check was not the cause.

- Piano try 1 (yellow ball): approach_object started at +39.3 deg, gap 408; the TURN 39 left it at -7.4 deg, 376 mm
  out (box bottom at y 332 of 360). YOLO then kept the ball in 5 frames of 13 at conf 0.37 to 0.47 (conf_min 0.35);
  the measuring point needed 3 frames with a range in 1.0 s and had 2: `lost`, "not steady in view". The last-bearing
  look turned -6 and saw it (conf 0.39 to 0.55, 0.1 deg); find_ball returned `lost` anyway.
- Console table try 1 (wiffle ball): the same at 404 mm, -8.0 deg, 1 frame in 4 or 5.
- Console table try 2: the yellow ball at 545 mm, 34.6 deg and the wiffle ball at 840 mm, 22.1 deg. The approach took
  the one nearest the axis (the far one), drove onto the near one (followed by bearing), measured the far one again
  (pick nearest 0 deg: 631 mm, too far for the blind final): `lost`.
- Piano try 3: the ball crossed the view in the +40 turn about 15 to 20 cm off the front tyres (box bottom cut off,
  size range 227 mm; the fused ToF said 593, the chair behind). The left look's 1.0 s window opened after the 0.4 s
  settle; YOLO saw the ball 160 ms before it and 230 ms after it, never inside: `not_found`. Not the viewpoint: the
  looks cover about +/- 85 deg and the piano's ends are about 35 deg out at 1 m.
- Wiggle (piano try 2): TURN -40 ended EVT TIMEOUT at -28 (two wheels on a rug, the wheel travel cap); the result
  became `esp32_timeout` after a good dock.
- go_home from the couch viewpoint: dead_end in 1.0 s (no pivot) and 3.3 s (one 43 deg look, 5 mm). `_gh_find`
  ended dead_end as soon as the swept-outline check refused the 45 deg step both ways, and backed up only when the
  ToF's left or right column was under the pivot threshold (198 to 205 against 204). The couch face was about 0.2 m
  from the front tyres (ToF raw l 198, c 249, r 276) and the mapped armchair beside the rear axle.
- Why so close to the couch: the couch landmark is a triangulated point with 809 mm uncertainty; the car
  stopped 1.09 m (lens) from that point as asked, and the couch's front was 0.84 m nearer than the point. The
  viewpoint is from the map point, not the face; nothing changed (the couch is not a stage 8 target).
- Power: pi_power reported undervoltage and throttling again all session (0x50005 at times, pi_5v 4.67 to 4.97 V).

Fixes (robotd, robot/findball.py; sims in test_stage8_find.py and test_go_home.py):

- The search takes ahead, left and right (40 deg, creep) every time, counting every frame from the end of each
  pivot, then faces the best sighting (most frames, then confidence; grouped by floor position) and looks there
  (`facing`). Pivots for a near ball are about the rear axle (the camera is 170 mm ahead of it: a ball 0.25 m out at
  12 deg in the picture is a 7 deg pivot).
- The ball's track: its floor position in the odometry frame from every sighting with a range (the ground plane while
  level; with the bottom out of view the size range, before a ToF-only one). A sighting without a range steers on
  the dead-reckoned gap; the measuring point waits up to 3 s for 3 frames, follows the ball it drove to, and with
  the ball seen but no range docks on the track (`gap_src: track`). STATUS is polled on every approach tick so each
  frame has a pose. Not seen at all at the measuring point is still `lost` (no blind dock on a ball that rolled off).
- A lost approach: a look toward the track's position that sees the ball resumes it once (`resumed`).
- The celebration never changes `docked`; a wiggle cut short is in `celebration`.
- go_home's look round: a pivot blocked both ways tries a 15 deg step, then backs up 150 mm and looks again
  (go_home.yaml `find_min_step_deg`, `find_backs_max` 2); dead_end only after that.
- Stage 8 exit criteria: console table, the family area couch or the fireplace (whichever has no rug), and the
  island (flat tile reads normally, ball ladder tile run 3; the ball at least 0.5 m from the tile's edge); one ball
  in the room at a time;
  `search_looks_max` 6, `total_pivot_max_deg` 380 (all three looks always taken).

Sims (2026-11-22, one at a time): all 15 stage 8 cases pass (table in docs/stage8_find_test_sheet.md); on the
committed code close_edge, beside and lost_returns ended `lost` (each with the last-bearing look seeing the ball)
and wiggle_rug ended `esp32_timeout`. go_home `couch_close` (the floor's layout) ended dead_end in 1.1 s before and
arrives now (one 150 mm back-up, 140 deg look round); `couch` (0.6 m) arrived before and after. test_go_home.py:
all pass but `gap`, which fails the same way on the committed code (the open item above). test_find.py,
test_mcp.py, test_navigation.py pass. Not yet on the floor.

### Stage 8 floor session 2: the fireplace pillar, the island strip, landmark review, voice (2026-11-23)

Run 20261123-090000-demo (fw 2.4.4-gscale, gyro scale 0.994, wheel set B, the power bank: pi_throttled 0x50000 to
0x50005, undervoltage as expected). Console table: found, docked 76 mm (PASS). Room divider (extra): docked 79 mm,
but a tyre touched the divider in the wiggle.

Fireplace, twice, the same: the best look was ahead (5 frames, conf 0.77, range 1838 mm), the pivot faced the ball,
and approach_object drove straight at it. Evidence: at the approach's start the ToF read `TOF l=4000 c=731 r=677`
(bridge.log 173919 to 174446) for a ball 1712 mm out; the drive closed in until Tier 0 fired (min 171 to 230). Try 2:
`c=419 r=396` for a ball at 1403 mm, Tier 0 1.5 s in. Prasad's photo: parked right of the stone pillar beside the
fireplace (its map point is +/-0.96 m), the straight line clipping the pillar's corner. Nothing checked the line before
driving; the measuring point's ToF check comes too late.

go_home from beside the pillar: the trail return's first stage is a direct drive to the trail start from
beside the pillar. The pillar and the wall beside it were on that line; the reactive drive kept them on its left and went
south along them (`blk` points at x about 500 from y 6150 to 4660), 1258 mm to the side of the line when lost_route
(1200) stopped it in the hallway before the stairs, 1.4 m driven, 5 pivots. Heading home was south, so this detour
was going the right way.

Island: dead_end after 84 s, one Tier 0, no looks. The final trail stage's last leg (to the viewpoint,
the first point at range along the route, on the side the route arrives from) was refused (127 mm from a ToF point),
so a recovery drove there. It passed the viewpoint 103 mm to the side (arrival_mm 100) at 762535 while steering at
its limit (steer -36 at creep; set B turns 12 to 19% of that while moving), then drove on 1 m west along the tile
strip until the ToF read 269 mm, U-turned (-175, a look), came back, met Tier 0 at the island's corner
(776419, min 171), used its one back-up for that obstacle (120 mm), squeezed back to 134 mm from the viewpoint, and
there a -20 deg pivot was refused by the sweep check (a remembered point 130 mm right of the rear axle) with the
back-up budget spent: dead_end (`cannot_pivot_and_backed_once`). The ToF ahead read clear at the stop (c 4000,
r 1160). The ball was in view the whole time: detections.jsonl has it from 755672 (conf 0.77, 894 mm, the car 1.8 m
from the island's map point) to the stop (0.89, 294 mm, 28 deg). The far end of the strip Prasad saw was the
overshoot, not the viewpoint.

Fixes:

- find_ball's watch (robotd `_find_watch`, `findball.Watch`): on the way, with the car in the landmark's zone or
  within `watch_radius_mm` (2000) of it, a steady ball (3 frames in 1 s, conf at least 0.5, within the detection
  range) stops the drive (`ball_seen`); the search starts there (`watch` look, the side looks only if it saw nothing).
- The line to the ball (`findball.line_blocker`, `_find_clear_line`): before the approach a fresh GRID; a ToF hit in
  the car's corridor (half width + side margin, each column at the zone edge nearest the line) more than 150 mm nearer
  than the ball blocks it. Blocked: a reactive drive (go_home's avoidance) to the ball's floor position, ending 450 mm
  (front tyres) from it, a pivot to face it, a look, the check again; twice at most, then the approach as before.
  Prasad's "forward 0.5 m past the corner, then turn" is what go_home's lane choice does from a standstill.
- lost_route: 2000 mm, measured to the side of the route (navigation.sideways_dist: before its start and past its
  end only the distance across the line).
- A drive to the final viewpoint also arrives going by it within `viewpoint_pass_mm` (250) with the point behind the
  axle (navigation.passed); the trail stage's viewpoint check uses the same tolerance.
- The viewpoint side: already the first point at range along the route (route() takes the cheapest of the circle's
  crossings); a band of further-out points was tried and dropped (it moved stage 7's viewpoints up to 350 mm further
  out for nothing). A unit test pins the arrival-side choice.
- The wiggle's clearance (`_wiggle_deg`): the sweep both ways against a fresh ToF look and the kept landmarks beside
  the car (within 600 mm of the rear axle, no further ahead than the front tyres), 60 mm margin; else 10 deg, then
  8, else none (`wiggle_small`, `no_room`; the tune and the words play either way).
- The found tune: about 5 s (three rising arpeggios, a run up, a held C major chord), synthesised in voice.py
  (numpy), then "Found it!".
- The voice is a setting (`pi/config/voice.yaml`): Piper model plus optional pitch (resampled, Piper speaking
  slower by the same factor first), ring modulator and comb, in numpy (sox is not installed; nothing new needed at
  run time). Samples in ~/voice_samples (`pi/tools/voice_samples.py`): 00 the current voice, 01 en_US amy, 02 amy
  +1.5 semitones, 03 amy +2 with a 45 Hz ring at 30%, 04 amy +2 with a 5 ms comb and a light 80 Hz ring, 05 en_US
  lessac. The amy and lessac models were downloaded to ~/models/piper (rhasspy/piper-voices; lessac's dataset
  licence is the Blizzard 2013 one, amy's the mimic3 voices').
- Landmark review page (`pi/tools/landmark_review.py`, `robot/landmarkreview.py`): per zone, each landmark with its
  crops and map spot; keep, rename, merge or exclude into `~/maps/<session>/landmark_review.json`; build and publish
  (robotd down, backup first). A reviewed graph navigates to kept landmarks only.
- go_home's back-up budget (gohome.GoHome.may_back, robotd's reactive drive): once per obstacle as before, and again
  once the car has driven `back_again_mm` (300) since that back-up. Found by the new fireplace sim: backed from the
  pillar at the start (facing it after the 169 deg pivot), the car met its corner going round and stopped dead_end
  (`cannot_pivot_and_backed_once`), as the island did on the floor.

Sims and tests (2026-11-23, one at a time, after every change above): all 18 stage 8 cases pass (table in
docs/stage8_find_test_sheet.md; new: watch, corner, wiggle_tight); all stage 7 cases pass (piano, coffee, living,
couch, island trips and their go_home, blocked, unknown, teleop, stop, bend, chair, and the new pillar: go_home from
beside a stone pillar on the direct line to the trail, arrived, 62 mm, no Tier 0, no lost_route). Before the
back-up change that pillar case ended dead_end at the pillar's corner; with an invented 1.4 m wall it ended dead_end
or back_limit in a pocket (not the floor's layout, not kept). Unit suites test_navigation, test_stage8_find,
test_landmark_review (new), test_find, test_robotd, test_voice pass; test_go_home.py passes but `gap` (the known
failure of 2026-11-22); test_mcp.py needs the mcp package, not in the system python. Not yet on the floor.

### Landmark review decisions loaded (2026-11-23, evening)

Prasad's list went into `~/maps/20261115-090100/landmark_review.json` (live graph v11 of that session; the ids
match): 21 landmarks in use, 8 merged into them, 111 excluded, two side tables left for Prasad to pick
on the page. New in the review: `role: destination` (dining table, doorway, pantry door: go_to_landmark yes,
find_ball no), a zone override (the recliner into the family area), and merges re-triangulated from all their rays.
Merged results (home frame, mm): piano chair +/-497 from 6 rays; fireplace with both televisions
+/-979, 17 rays; built-in bookcase +/-517, 5 rays; recliner with the armchair
+/-427, 18 rays; end table with the subwoofer +/-1790, no triangulation (one ray from p15,
two from p08 that do not cross within the gate): a weighted mean, still low-confidence (zone-place navigation).
Adding either side table does not triangulate it either (+/-1518 and +/-1466; the second is the same two
p08 frames as the subwoofer). Built (landmark_review_graph.json), not published: waiting for the side table pick.

### Landmark review: per-sighting control and the mixed-object check (2026-11-23, evening)

A "cabinet" landmark (kept as the built-in bookcase) mixed two objects: its p05 sighting is the living room's room
divider, 6.6 m from the cabinet by the fireplace on the same bearing, so the ray agreed (84 mm off) and the 5-ray fit
(+/-517) looked fine. The page now has, under each crop, "Not this object" and "Move to..." (another
landmark or a new one), re-triangulating on every change; moving that sighting to the room divider puts the
bookcase at +/-897 mm (3 of its 4 rays: the p07 ray spoils the full set, so the largest triangulating
subset is searched now) and leaves the divider where it was. Nothing was changed in Prasad's review file. The
check flags 13 kept landmarks (far sightings from another zone, rays more than 600 mm off, or no triangulation);
the starkest: the recliner's merged "armchair" has sightings from the living room 9.5 to 12.8 m away and
the console table one from p15 in the family area 8.9 m away. Page restarted on port 8093; not published.

### Wheel set C on the Pi: per-set geometry (2026-12-04, night)

The sensors sit on the chassis (ToF face 155 mm, camera lens 170 mm ahead of the rear axle); the tyres move with the
wheel set. `robot/wheels.py` now gives, for the set the ESP32 reports (HELLO or ST `wheels=`), the ToF setback
(B 50, C 57), the front-tyre point (B 205, C 212), the lens behind the tyres (B 35, C 42) and the half-track the Pi
models turns with (B 175, set B's measured effective value; C 100, the 200 mm rear track, to be replaced by the wheel
trial's figure). Every gap to the tyres, the DOCK center (UNTIL 132 on set C), approach_object, find_ball, go_home,
follow_path, the pose setter and the home spot read them at use time; set B's numbers and log text are unchanged
(`pi/test_wheel_sets.py`). Kept at set B's values on purpose: robotd's pivot clearance (159, conservative for set C's
rear-axle pivot) and the rear-most point (33 mm behind the rear axle; set C's is probably about 8 mm further back,
not measured). s06_floor.py: fw is a minimum (2.4.5-wheelc passes), the setback falls back to the set's, the active
set must be calibrated (or it asks), and Tier 0 runs at creep and slow only; med and fast are SKIPPED on purpose
(later, with the arm on). On the fake's set C the floor session's creep speed (about 165 mm/s, the PWM floor), ARC
(TIMEOUT at 88 deg) and square (5.2%) miss; those are the fake's motor model, and the floor session measures the real
car. Heading-hold model: set C at go_home's gain 6 overshoots with 0.35 s delay, gain 2 settles; not changed (the
yaml is shared with set B). moving_turn_factor is a tyre property: set C needs its own (only read with moving_turns
on, off now).

### Wheel set C: stops, Tier 0, turning while moving, s06_floor setup (2026-12-05)

From trial 20261205-090000-trialC and floor session 20261205-090100-s06floor (stopped at Tier 0 slow on a mistyped
70 mm gap; 85 would have passed). fw 2.4.6-cstop (compiled, not flashed), set C only: DRIVE, UNTIL and the scaled
Tier 0 allow for a slide after the wheels lock (5 mm x (v / 100)^2); Tier 0 + 9 mm in REMOTE (setback 59 against
B's 50); running floor 146 (creep was 155); ARC on a moving-turn factor 0.40 (the omni fronts slide: 51 deg on the
gyro for 130 of encoder yaw), its travel cap on half the wheel difference. HELLO `t0x= slide=`. Set B's numbers
are unchanged. The DRIVE overshoot (55 to 70 mm) is mostly ticks/mm: 1.67 to 1.71 from five sources against the
saved 1.809. Pi: wheels.yaml set C setback 59, front 212, moving_turn_factor 0.40; follow_path and go_to_tag's
bearing prediction use the moving half-track (250 on C); go_home's Tier 0 and go_to_tag's coast mirror HELLO.
check_trial.py takes the setback and front point from robot/wheels.py. s06_floor.py: saved setup values (Enter
accepts), re-entry of a typed reading on a FAIL, `--resume`. Not yet per set: the Pi outline for path checks
(car.yaml 238 x 220), posefilter's dead reckoning (pivot half-track), go_home's own moving_turn_factor. (The outline
and the dead reckoning: per set the same night, below.)

### Wheel set C: pivot back-ups and the per-set outline (2026-12-05, night)

From run 20261205-090200-demo (set C, fw 2.4.6-cstop, WHEELS CAL C 1.71; the round trip home, island, home worked).
The rear right coupling was found loose after the run: nothing here is tuned from its distances. Three
`pivot_blocked` (leaving the dock, twice in the kitchen): the facing pivot needs the ToF at Tier 0's creep threshold
+ 30, 222 on set C (150 + 9 extra + 13.5 coast and slide + 19.5 latency + 30; set B 204.5), larger than either
clearance, so set B's 159 was not what stopped it. Each back-up was sized "missing + 30" and ended short (DRIVE -130
DONE -99, -103 -50, -63 -34: the ESP32 stops a DRIVE early by the coast and the set's slide, and the loose coupling),
and one back-up was all the facing pivot allowed. Now: `gohome.pivot_back_mm` adds the set's slide at creep (C 8, B
0), and robotd's facing pivot and find_ball's pivot allow one more back-up if the first came up short (go_home's own
`PRE_BACKS_MAX`, two in a row), then `pivot_blocked`. The outline and pivot are per set (`robot/car.py`): set C 260 x
215, rear-most 48, pivoting about the rear axle (`sets.C.pivot_ahead_mm` 0), clearance 117 (B 159); the path checks
are half the width + 100 / + 80 / + 50 (B 210 / 190 / 160, C 207.5 / 187.5 / 157.5). The two `path_blocked` legs
(150 mm from O2 to the island, 174 from O1 coming home, with the refusal at 190 on set B's width) replayed through
the check on set C: 151 and 174 against 187.5, still refused; recovery is still what gets round them. Dead reckoning
(posefilter's PoseSetter, robotd's pose extrapolation) turns at the set's half-track for the wheel speeds (C 250
driving along, 100 pivoting; B 175). Set B's numbers are unchanged; its one difference is the second back-up where
it used to end `pivot_blocked`.

### fw 2.4.7-cstart: set C starts and stops (2026-12-05, night)

From the back-up analysis of run 20261205-090200-demo (docs/wheel_set_c.md, "Starts and stops on fw 2.4.7"): five
creep back-ups ended 16 to 53 mm short because the start ran them at 200 to 330 mm/s and 2.4.6 braked early for a
forward-measured slide a backward move does not make. 2.4.7, set C only: the slide in forward stops only; the DRIVE and
UNTIL maximum stop allowance from the lower of commanded and measured speed (UNTIL's ToF trigger and Tier 0 unchanged);
DRIVE and UNTIL at creep (up to 160 mm/s, decided at the start) start on a 3 mm kick on the encoder count, then the running floor for 100 ms, then the PI from there.
The fake ESP32 mirrors it (test_fake_esp32.py test_wheels_c_start; set B's DRIVEs identical on both fakes). Compiled,
not flashed. The Pi's pivot back-up drops the 8 mm slide term on 2.4.7 (wheels.back_slide_mm). Floor check:
docs/fw247_floor_check.md; the rear right coupling must be tightened first.

### fw 2.4.8-pinfix: the runaway spin, R_IN2 off GPIO 14 (2026-12-06)

Twice the car spun left at full power with the ESP32 silent, after a hand touched the front left wheel (runs
20261206-090000-demo and 20261206-090200-s06floor). The logs show the motors at 0 and the ESP32 idle when it went
quiet; the spin started within 0.2 s of the silence. Cause: the ESP32 in reset or boot leaves GPIO 14 (R_IN2) pulled
up, so the right driver runs full forward; the boot twitch seen since day one is the same thing. Fix: R_IN2 on GPIO 33,
GPIO 14 a spare driven LOW, the motor pins LOW first in setup(), a loop-stall failsafe interrupt and the loop
watchdog, reset reasons in NVS and in HELLO, and robotd's esp32_silent warning. Full write-up: docs/issues.md.

### Lift watch and look round (2026-12-06, evening)

Run 20261206-090300-demo: during the voice demo the car was lifted at Pi 400.3 s (docked at home, no command), carried
and set down at 410 s. The gyro read up to 68 deg/s, a wheel turned in the air and both rolled at the touchdown (el
+422, er +198); robotd dead-reckoned the pose to (250,-232,-121) and kept it marked anchored on the home tag. Nothing
noticed: two tag 10 sightings in the air were rejected by the moving gate (over 150 mm, only two in a row), tag 11 was
too far or anchors off, and no tag was seen after the set-down. The car still drove (two spins); the only refusal,
"Go home." at 19:41:50, came from the ESP32 being switched off (esp32_silent latch), and the remote showed it as PATH
BLOCKED. New: robot/liftwatch.py (picked_up on the gyro, the encoders with cmd 0, or a ToF jump with the gyro moving,
only when nothing has driven the car for 1.5 s; set_down once still), robotd unanchoring at the set_down as after an
ESP32 reset, one spoken line when no tag anchors it within 2 s, and a look round (8 stops 45 deg apart, a still window
each) before the next go_home, go_to_landmark, find_ball or follow_path frame home. The moving gates are unchanged:
the still path re-anchors in full once the pose is unanchored. A latch now refuses with `motion_latched`, SAFETY STOP on
the remote. Replays: the demo's lift gives one picked_up and one set_down; two mission runs with docks and turns give
none; the same demo's first 100 s gives three, real (the car placed by hand before the first request). Floor sheet:
docs/lift_test_sheet.md.

### The island ends at its door face, tag 13 (2026-12-07)

go_to_landmark island planned to the trail point 1 m (lens) from the island's triangulated point (Gemini's centre):
the first crossing of that circle on the p13 to p14 trail. It lies beside the island's
side panel, a flat wood sheet on one face (the ToF's blocking points in both refusals), about 1.05 m
south of tag 13 and level with the face's corner. Both runs on set C reached it and pivoted toward the centre:
20261205-090200-demo refused the leg 150 mm from the panel (O2), recovered beside it,
TURN -65 ended TIER0 at -60, `why=tier0`, driven 11743 mm; 20261206-090100-demo refused it 173 mm from the panel (O1,
its point), recovered beside it, TURN -57 ended TIER0 at -48, `why=tier0`, driven 11668 mm, skipped
2; its go_home_trail refused a leg 28 mm from a dining chair (O1). The car can never stand there with
the 208 mm clearance (half set C's width + 100).

New: navigation.yaml `landmark_faces` (`{landmark: island, tag: 13, offset_mm: -270, gap_mm: 200, approach_mm:
1000}`; Prasad's tape and photo: the door midline is 270 mm left of tag 13 seen facing it, the face about 1.17 m wide,
the tag about 313 mm from its north end). F and V on its normal: the plan from the dock now
ends with a direct drive inside the dining area to V (11.5 m, never past the island's corner; the
nearest kept obstacle landmark to V is the dining table, 1760 mm). At V the face final (robot/facedock.py, robotd
`_face_final`): the tag, a pivot and a DRIVE onto the door midline's line with the lens 600 mm out, one sidestep,
square up, DOCK + UNTIL to 200 mm on the ToF. A streamed VEL line steered on the tag was tried first in the fake: the
fake turns 15% of a commanded turn while moving, as set B does, and that run ended 70 mm off the midline (44 at the
settle range); pivots and straight DRIVEs end within 10 mm there (the next two fake runs: 69 and 86 mm off at V). The fake island trip (the island a box, tag 13
on its face): front tyres 189 mm from the doors, 9 mm from the midline, 3 deg off square, Tier 0 none; go_home from
there backed up once (a pivot's sweep blocked both ways by the face in the ToF memory: `_semantic_face` now backs up
go_home's `back_mm` then, within `PRE_BACKS_MAX`, where it ended `pivot_blocked` before) and arrived.

Tag 13 keeps role anchor; go_to_tag and go_home still refuse it. Its pose comes from map.json (measured). The house graph's
learned pose is `ok: false` (visits 192 mm apart after correction) and
about 490 mm behind the face: an anchor pass should fix it before anything uses it. find_ball by the island still
uses the old viewpoint. Floor sheet: docs/island_face_test_sheet.md. Lesson: docs/LESSONS.md.

### The dock exit pivot hit Tier 0: the Pi mirrors the ESP32's pivot threshold (2026-12-07, night)

Run 20261207-090000-demo (fw 2.4.8-pinfix, set C), controller.log 571 to 574, bridge.log EVT 2042: go_to_landmark
island from the dock (ToF 119) backed up DRIVE -132 (DONE, full) for a creep pivot threshold of 222, then TURN -129
creep fired TIER0 at -33 deg: center 258, min 232, t0 237. The retry (TURN -89 from further out) and trip 3's exit were
fine.

The firmware's threshold (motion.cpp motionTier0, motors.cpp tier0ScaledMm, the same in 2.4.7 and 2.4.8):
`HARD_STOP_MM 150 + WHEEL_T0_EXTRA_C_MM 9 + coast(v) + WHEEL_SLIDE_C_MM 5 x (v / 100)^2 + v x TIER0_LATENCY_MS 150 /
1000`, with v the larger of the measured forward wheel (rlSpeed, rrSpeed) and the commanded one (tgtL, tgtR), clamped to
fast. A pivot always has one rear wheel going forward, so Tier 0 is live through the whole TURN. 237 is that formula at
v = 248 mm/s. The Pi's side (gohome.tier0_mm, from HELLO t0x= slide= t0lat=) was the same formula at the commanded
130: 192, + spin_tof_margin_mm 30 = 222. So the margin the Pi thought was 60 mm was 14, and a side column at 232 stopped
it. The measured forward wheel overshoots at a creep pivot's start on set C: ST vl / vr over 77 creep-TURN samples
(runs 2026-12-04 to 07) give a median of 110, 231 at p95 and 315 once (two frames under the scaled threshold are needed,
so a single sample rarely fires it). Set B's creep pivots fired at t0 174 to 175, inside the 20% drift correction.

Changes:
- `gohome.pivot_tier0_mm(preset)`: the firmware's formula at v = max(preset x 1.2 (TURN's drift correction cap,
  DRIVE_TRACK_MAX_FRAC), preset + the set's `pivot_overshoot_mm_s` (wheels.yaml: C 120, others 0)). Set C creep: 238
  (the run's 237); sets A and B get the 20% term alone, about 5 mm more than before (creep 179, was 174.5).
  `tier0_mm` now clamps v to fast, as the firmware does. `GoHome.pivot_t0` (that + spin_tof_margin_mm
  30 = 268 on set C) is the target of every pivot back-up: go_home's own pivots, robotd's facing pivot
  (`_semantic_face`, also the face dock's way home), go_home's look round for home, find_ball's turns, and look_round
  (which used turn_clear_mm, 117). Each judges the ToF's nearest zone over all 8 columns. sweep_block's ToF check uses
  the same threshold.
- Leaving a dock (or any pivot starting with the ToF under `near_pivot_tof_mm` 300): toward the side whose columns read
  farther (TOF l against r, by `near_pivot_side_mm` 15 or more), when the plan allows either way: the facing pivot takes
  the long way round if it is at most 270 deg and `near_pivot_extra_deg` 120 more (and its sweep is clear); go_home's
  look round for home and look_round start toward that side. go_home's lane pivots keep the side their plan chose.

Tests: `test_go_home.py pivot_exit` (the threshold against config.h's formula, the run's numbers: from 119 with a side
column at 232 the back-ups end at 267 or more; the side rule). `test_navigation.py fake island_exit` and `piano_exit`:
set C, docked with the ToF at 119, a box against the wall on the right that the right columns read at about 230 once
backed up. No EVT TIER0, and through the exit TURN the ToF's nearest zone never goes under the ESP32's reported t0.
Before the fix the fake's ToF went to 219 under a t0 of 239 (a near miss there: the fake's overshoot decays faster than
the car's).

Follow-up (same night): 392fae2 also relaxed go_home's sweep check (a remembered point already in the ToF's view
blocked only if the spin brought it nearer than the live reading's margin allowed), because in the fake the memory sat
about 60 mm nearer than the live ToF at a wall and blocked the dock exits; it also dropped couch_close's back-up
requirement. Checked against the real car with `pi/tools/replay_pivot_sweep.py` (each TURN with the live ToF under
350: the two GRIDs and the ST before it into a fresh go_home memory, the nearest remembered point in view against the
TOF line's minimum, and the sweep check with both rules). Run 20261207-090000-demo, 6 pivots: live minus memory -2 to
+11 mm (median 2); run 20261206-090100-demo, 4 pivots: -6 to +13 (median 0). The old and the new rule agreed on all 10.
So the real ToF does not put wall points too near: the rule was reverted (sweep_block as before 392fae2, the strict
rule: any remembered point the spin brings under the threshold in the ToF's view blocks; robotd no longer sets
GoHome.tof_min for it). The cause was the fake: sim_world's
tof_grid gave every row the horizontal distance, and the Pi undoes a slant range (x cos(elevation)), so the upper rows
landed nearer. The fake now reads the slant range at the row's centre elevation; replayed through the same tool, its
island_exit memory agrees with its live ToF within 1 mm, and the dock exits pass with the original sweep rule.
couch_close's check is now "no Tier 0 and nothing closer than 20 mm" (spin_margin_mm): with the fake fixed it looks
round in place (the couch at 250 against a creep pivot's 209 on set A, closest 144 mm to the armchair), and the
back-up it used to make came only from the fake's upper rows. Suites after the fake fix: go_home (all but gap, which
fails on the commit before 392fae2 too: round the wall's end, closest 44 mm, was 0), navigation unit and fake cases
including island_exit / piano_exit, island face, lift, stage 8 find, find, go_to_tag, mapping and teleop pass, except
navigation's pillar way home (open item): the trail's direct drive pivots TURN -45 beside the stone pillar and fires
Tier 0 (min 150) mid-turn on the pillar's south face, which the ToF had not seen, so the sweep check had no points
there; it ends back_limit. With the old fake the upper rows' too-near points happened to block that pivot. Not caused
by 392fae2 (its looser rule would not have blocked it either); go_home's sweep check cannot judge surfaces it has not
seen, on the real car too. Left for after the freeze.

### Default speed med, 420 mm/s (2026-12-07)

From 2026-12-07 the default speed is med (420 mm/s) via demo_up (`MAX_SPEED=420`, no `--max-speed` flag), used on
every long stretch (home to hallway to dining). Slow near the kitchen and island (navigation.yaml `near_preset`) and
creep for pivots, docking and the face dock are unchanged. No code change: demo_up already defaulted to 420; its usage
comment still said 275 for the plain start and now says 420. Earlier entries, run logs, test logs, dated cheatsheet
lines and earlier test sheets keep the speeds they ran at (275 or 350). Open item (docs/wheel_set_c.md): Tier 0 at med
on set C, the s06_floor med step with a gap of at least 85 mm, and again with the arm on.


### A pivot's wheel travel cap ended go_to_landmark piano; morning floor checks (2026-12-08)

Floor run 20261208-090000-demo (wheels-set-c 6464d20, set C, fw 2.4.8-pinfix). The first go_to_landmark piano (the
piano chair, viewpoint 2461,331, route_mm 550) started at 1914,386,-172, set down by hand about 1.8 m from tag 10 and
anchored on it (POSE SET at 11116 ms), not at the dock. It pivoted TURN 166 creep (DONE, de 176), drove, and made three
lane pivots from a roll near 2240 to 2360, 360. The third, `TURN -13 creep` (bridge.log 26142, 16 ms after VEL 145 115
with the wheels measured at 214 / 263 mm/s), ended `EVT 99 TIMEOUT dist=-28 deg=-10 hs=gyro de=-38` at 26579: the
ESP32's gyro TURN wheel travel cap (motion.cpp capReached, 13 x 1.73 mm/deg x GYRO_CAP_FRAC 1.5 + GYRO_CAP_EXTRA_MM 30
= 64 mm; the wheels went about 57 mm forward on the left and 72 mm back on the right, mid-turn ST vl=79 vr=-496)
before the gyro reached -13. The ToF centre read 480 to 520 through the turn: nothing touched. The two lane pivots
before it at the same spot also scrubbed (TURN -16: de -36 for -16; TURN -10: de -31 for -9, 3 mm under its cap).
Every other pivot in the run, standing or from a roll (TURN -10 at 125846, TURN 56 at 184106 at 380 mm/s), had de
within 0.95 to 1.2 x the gyro.

Pi-side bug (fixed): robotd's `_gh_turn` says a capped TURN carries on from the gyro angle (run 20261101-090100-demo),
and its own return did, but the bridge reader had already set the behaviour's abort to esp32_timeout on that EVT, so
the next loop check ended the drive (`drive_end why=esp32_timeout`, driven 453). look_round had the same gap. Now a
TURN sent through `_gh_turn` or look_round is registered as cap_ok with its seq, under beh_lock with the send, and the
reader does not turn its EVT TIMEOUT into an abort. Test: test_navigation.py fake case `slip` (the piano trip with
the fake's slip 0.4, `S7_SLIP`): the exit pivot caps; before the fix the trip ends esp32_timeout after 1 pivot, after
it arrives (4 pivots). Suites, one at a time: navigation unit, the fake trips (piano, coffee, living, couch, island,
blocked, unknown, teleop, stop, slip, island_exit, piano_exit) and bend pass; chair failed once in the full run
(back_limit, no TIMEOUT in it) and arrived alone with both the old and the new robotd; pillar is the open item of
2026-12-07 (TURN Tier 0 at min 150 beside the pillar). Island face and lift pass; go_home all but gap (failing since
before 392fae2, 2026-12-07).

Open item: why the wheels scrubbed 2 to 4 x at that spot only (the floor there, a rug edge or a chair foot under an
omni wheel; the speeds before each turn were also well above the commanded 115 to 145, under set C's running floor
146). The cap stays as is (firmware, the safety reason in config.h). Options if it recurs: a per-set
GYRO_CAP_EXTRA_MM for set C's short pivots, or the Pi stopping before a lane pivot instead of pivoting from a roll.
Look at the floor near the piano chair first.

Morning floor checks passed (same run and the ones before it): the dock exit with two back-ups and no Tier 0 (392fae2
confirmed on the floor), stairs, four docks at 62 to 73 mm, and lift test steps 2, 3, 4 and 7 (look round 7 stops,
277 deg, anchored on tag 10, docked 70 mm). Every later trip in the run arrived (piano and stairs from the dock, four
go_home).
