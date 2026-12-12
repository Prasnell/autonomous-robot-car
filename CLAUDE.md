# LLM Robot Car, V2.1

A Raspberry Pi 5 with a camera and a Claude Code session drives an ESP32 drivetrain. Goal for V2.1: navigate, find an
object, dock 50 to 100 mm from it, and return home. Driving only; the SO-101 arm is 3.0.

## Principles (decided 2026-11-01)

- Bias to action. The ESP32 is the safety net (Tier 0, watchdog, backward cap, STOP). The Pi drives assertively with
  small margins; Tier 0 is the backstop, not a second layer of caution on the Pi.
- The strategist (Claude) decides the intent, calls the behaviour and narrates. It never plans geometry: behaviours
  in robotd own paths, margins and speeds.
- Med speed (420 mm/s) is accepted on open floor.
- From 2026-12-07 the default speed is med (420 mm/s) via demo_up.
- Motion is smooth where the hardware allows (streamed VEL, speed by distance); a pivot is fine where it is not.
- One home per number: every tunable lives in one file, listed in `docs/parameters.md`. Text never repeats it.

## Contracts (read before changing anything)

- `docs/protocol.md`: serial messages between the Pi and the ESP32 (v1)
- `docs/logging.md`: run IDs, log files, the planner transaction record (v1)
- `docs/world-state.md`: `get_world_state`, the map file, the mission state file (v2: home tag frame)
- `docs/control.md`: robotd's control socket, the only way other Pi processes reach the ESP32 (v1)
- `docs/house-graph.md`: the house graph (places, trail edges, tags; zones, landmarks, ball sightings later) and the
  mapping session folder (v1)
- `docs/mcp.md` (the robot MCP server) and `docs/voice-api.md` (the voice adapter's HTTP API)
- `docs/parameters.md`: every tunable, where it lives and how a change takes effect

The reasons behind decisions are in the V2.1 Drive Plan and the step order in the V2.1 Build Runbook (both in the
Claude project, not here). The dated history of each stage and the long explanations: `docs/history.md`.

## Layout

- `firmware/robot_v21/`: the ESP32 sketch (Arduino IDE, C++): `commands.cpp` protocol, `motion.cpp` VEL / DRIVE /
  TURN / ARC / UNTIL on per-side speed control, `motors.cpp` Tier 0, `imu.cpp` gyro, `pose.cpp`, `wheels.cpp` wheel
  sets, `config.h` every firmware constant, `failsafe.cpp` the loop-stall stop, `boot.cpp` reset reasons. Flashed:
  fw 2.4.8-pinfix (HELLO fw=2.4.8-pinfix on 2026-12-07, run 20261207-090000-demo: safety, motion unchanged: R_IN2 on
  GPIO 33, the motor pins LOW first in setup(), a loop-stall failsafe and the loop watchdog, reset reasons in NVS, HELLO
  `rst= boot=`, EVT 0 FAILSAFE, `FAILSAFE TEST`; docs/issues.md 2026-12-06), on 2.4.7-cstart's set C motion (the slide
  in forward stops only, the stop allowance from the lower of commanded and measured speed, a 3 mm start kick for DRIVE
  and UNTIL at creep; floor check docs/fw247_floor_check.md), 2.4.6-cstop's set C stops (Tier 0 + 9 mm, running floor
  146, moving-turn ARC, HELLO t0x slide) and 2.4.5 / 2.4.4's set C, PWM offset per set, ST `pl pr il ir`, IMU SCALE;
  docs/wheel_set_c.md. `firmware/reference/`: the Phase 1
  sketches; step 07b is AUTO mode, unchanged.
- `pi/robot/`: the robot stack (bridge, protocol, runs, world map, pose filter, vision, tags, voice, the remote's status labels (`runlabels.py`), behaviours:
  `gototag.py`, `gohome.py`, `pathfollow.py`, `approach.py`; mapping: `mapping.py`, `housegraph.py`, `mapimage.py`;
  drift correction: `posegraph.py`, `mapcorrect.py`).
  `pi/robotd.py` owns the serial link, the map and mission files (`~/robot_state/`), the voice and the control socket. `pi/mcp_server.py`, `pi/voice_adapter.py`,
  `pi/strategist/` (the strategist's instructions). `pi/sim/`: the fake ESP32 and simulated world. `pi/tools/`:
  session scripts, checkers, `demo_up.sh`, `robotctl.py`, `joystick.py`. `pi/config/`: every Pi-side setting.
- `docs/`: contracts, measurements, test sheets, `cheatsheet.md` (Prasad's commands).

## Architecture

- Strategist: Claude Code on the Pi, seconds per decision, intent and narration through MCP tools.
- Local controller: Python on the Pi (robotd behaviours), about 10 Hz, steers continuously, runs YOLO.
- Executor: ESP32, millisecond loop, speed control, pose, Tier 0 reflex stop, watchdog.
- The robot stack reaches a model only through the MCP server. Nothing else in `pi/` may depend on Claude.

## Safety invariants (never weaken these)

- Tier 0 lives on the ESP32 and fires whatever the Pi says. In REMOTE it scales with speed; AUTO keeps step 07b's
  fixed 150 mm. Docking mode lowers it for one command, at creep only.
- Watchdog: the Pi sends `HB` every 100 ms; 500 ms of silence stops the car until a new `MODE REMOTE`.
- Below the loop (fw 2.4.8): a timer interrupt on core 0 forces the motor pins LOW when `loop()` stalls for
  `FAILSAFE_STALL_MS` (EVT 0 FAILSAFE, IDLE); the task watchdog reboots after `LOOP_WDT_MS`. A reset or a boot leaves
  the driver inputs LOW. robotd says "Motor controller not responding, cut power." when the ESP32 goes silent
  (esp32_silent, `ESP32_SILENT_MS`). Neither replaces a power cut-off in reach.
- Backward moves are capped at 150 mm per command, enforced on the ESP32 (the ToF faces forward only).
- `STOP` and `BRAKE` always preempt. A new command cancels the one in flight.
- New motion code: judge where to test it. The floor is the default; wheels up only where it shows something the
  floor cannot (encoder signs, a first flash of motor code). E-stop in hand.

## Hardware facts

ESP32: ELEGOO ESP32-WROOM-32 (30-pin DevKitC, CP2102, USB-C). ESP32 core 3.x (`ledcAttach`).

| Function | Pins |
|---|---|
| Left motor pair (LF + LR) IN1 / IN2 | GPIO 25 / 26 |
| Right motor pair (RF + RR) IN1 / IN2 | GPIO 27 / 33 (14 until fw 2.4.8) |
| Spare, driven LOW at boot (old R_IN2) | GPIO 14 |
| I2C (ToF, IMU) SDA / SCL | GPIO 21 / 22 |
| UART2 to the Pi, TX / RX | GPIO 17 / 16 |
| Encoder, rear right (RR), A / B | GPIO 34 / 35 |
| Encoder, rear left (RL), A / B | GPIO 36 / 39 |
| Onboard LED / E-stop input (reserved) | GPIO 2 / GPIO 4 |

- GPIO 34 to 39 are input-only, no pull-ups: the encoders need external 10k pull-ups to 3V3.
- Motor driver inputs only on pins with no pull-up and no boot role (25, 26, 27, 32, 33). GPIO 14 (JTAG MTMS) is
  pulled up in reset and boot: as R_IN2 it ran the right side at full power whenever the ESP32 was in reset (the
  boot twitch since day one; two runaway spins on 2026-12-06, docs/issues.md). Never 0, 2, 5, 12, 14, 15 for a
  driver input. The Phase 1 sketches in `firmware/reference/` still say R_IN2 14: edit before flashing one.
- Encoders are on the rear motors. The Phase 1 sketches label them backwards (their "LF" is RR, "RF" is RL). New code
  uses RL / RR with forward counting up, signs from the saved yaw calibration. AUTO keeps the old names and math.
- `R_SIDE_INVERTED = 1`: the right side is flipped at the final motor write; every other number keeps its meaning.
- Motors: 4x JGA25 on a 3S LiPo, 2x DRV8871 (one per side). LM2596 buck for the ESP32; the Pi on a USB-C power bank or
  wall power. All grounds common.
- Pi to ESP32: Pi pin 8 (TX) to GPIO 16, pin 10 (RX) to GPIO 17, pin 6 to GND; `/dev/ttyAMA0`, never `/dev/serial0`
  (it points at the Pi 5 debug port). The first line after a Pi reboot can be lost: tools send a bare newline first.
- Blue screw-terminal breakout is for 38-pin boards: only the 23, 22, TX, RX and 21 labels are right. RX2 (GPIO 16)
  is on "17", TX2 (GPIO 17) on "05". Go by the board pin. Do not use the terminals labeled GND.
- Wheel set C is fitted (2026-12-04): REV DUO 90 mm, omni fronts, traction rear; it pivots about the rear axle.
  Firmware 2.4.5 `WHEELS C`, seeded 1.684 ticks/mm, yaw from the 200 mm rear track, both uncalibrated until
  `wheel_trial.py --set C`. Its camera (96) and ToF (132) heights, setback (59), front point (212), half-track (100) and moving-turn factor (0.40) are in
  `pi/config/wheels.yaml`; the Pi reads the setback, front-tyre point and half-track of the set the ESP32 reports, at
  use time (`robot/wheels.py`: B 50 / 205 / 175, C 59 / 212 / 100; docs/wheel_set_c.md). Set B (75 mm soft rubber, 73.5
  loaded): `WHEELS CAL B 2.062` ticks/mm, `WHEELS YAW B 5.748` ticks/deg, saved in flash, the fallback (`WHEELS B`).
  Set A is the backup. Harder 3D-printed inserts for set B are coming: re-measure with
  `docs/wheel_inserts_check.md`; do not tune to the current softness beyond what is configurable.
- Set B turns 12 to 19% of a commanded turn while driving forward and about 100% pivoting (runs 20261101-090000 and
  -090200-demo). So behaviours pivot to change direction; `go_home.yaml` has a switch for turning while moving.
- Car (`pi/config/car.yaml`, set B's outline): length 238, width 220, track 192.5, wheelbase 172.5 mm. A set's own
  length, width, wheelbase and pivot point in `pi/config/wheels.yaml` replace them for that set (set C 260 x 215,
  pivoting about the rear axle); the Pi reads them from `robot/car.py` at use time. Front tyres are the front-most point, 205 mm ahead of the rear axle (the pose origin) on set B; the ToF
  face 50 mm and the camera lens 35 mm behind them, on the centre line. The sensors sit on the chassis (ToF face 155,
  lens 170 ahead of the rear axle); the tyres follow the wheel set. Gaps to a target are to the front tyres.
- ToF: DFRobot SEN0628 (`DFRobot_MatrixLidar`, I2C 0x33), 8x8 zones `buf[row * 8 + col]`, columns left to right,
  USB port down. Tilted up about 17.5 deg on the camera bracket; row 7 sees the floor and is dropped once, right
  after reading (`IGNORE_BOTTOM_ROWS = 1`). It reads 5 to 8% short at range: the Pi corrects distance estimates
  with `pi/config/tof_correction.yaml`, never Tier 0. It can miss black objects.
- IMU: Adafruit LSM6DSOX, fitted and working (fw 2.2.0 on), at 0x6A on the ToF's bus, X forward, Y left, Z up
  (`IMU_*_AXIS` in config.h). Read through the ESP32 I2C HAL, not Wire. The pose heading comes from the gyro while
  it is healthy, from the encoders otherwise. Wheels up the body does not turn, so pose checks there need `IMU OFF`.
- Camera: 640x360 MJPG, 30 fps, fisheye calibration `pi/config/camera_calibration.yaml`; its axis points 2.85 deg up
  (`camera_pitch_deg` in `pi/config/wheels.yaml`), taken out of every ray. Camera and ToF heights follow the wheel set.
- AprilTags mark home and the doorway; the home tag is the map origin. Home tag 10 is taped on the living room wall
  (2026-11-08, no box). Anchor tags 11, 12, 13 on fixed walls only correct the pose: never a go_to_tag or go_home
  target, never a landmark. Tag 13 (on the island's door face) is also a destination, only through navigation.yaml
  `landmark_faces` (2026-12-07): go_to_landmark island ends at that face, with tag 13's map.json pose.
- Voice: Piper on a USB speaker (card `UACDemoV10`), owned by robotd; the voice is `pi/config/voice.yaml`
  `voice` (northern_english_male until Prasad picks from `pi/tools/voice_samples.py`'s samples, 2026-11-23).

## Behaviours

- `go_home` (`robot/gohome.py`, tuning `pi/config/go_home.yaml`, read at every call): continuous, reactive. Streamed
  VEL with gyro heading hold, speed by distance up to `open_preset` under robotd's `--max-speed`, one pivot per
  direction change, the side kept round each obstacle, one back-up per obstacle (again after `back_again_mm` driven), home not in view: looks
  round (a pivot blocked both ways: a smaller step, else back up 150 mm and look again, `find_backs_max`; dead_end
  only after that); ends on go_to_tag's DOCK final. Something near the corridor's edge (zone blur) within the braking zone
  counts at once and stays counted, so it slows and picks a side by about 0.8 m at med. Never pivots into Tier 0:
  with the ToF (all 8 columns) under the pivot's threshold it backs up just enough first, and after a Tier 0 in a
  pivot it backs up before trying again. Going round from a standstill: one pivot to the lane plus a little.
  From another zone than home's, or too far round tag 10 (`home_direct_max_deg`; house graph, anchored pose, home not in
  view), it first drives the planner's way back to face tag 10 (navigation.yaml `home_trail`), then the above. Pivots at creep (spin_preset).
  Floor ladder: `docs/go_home_test_sheet.md`. Tests: `pi/test_go_home.py`.
- `go_to_tag` / `go_to_landmark` (`robot/gototag.py`; house-graph targets `robot/navigation.py`, tuning
  `pi/config/navigation.yaml`: direct drives inside a zone with go_home's avoidance in a corridor, the recorded
  trail only near zone changes and through the hallway, every check on the rear axle, a blocked bend skipped, stops
  `lost_route` / `no_progress`, every pivot at `pivot_preset`, a back-up first when docked or when a pivot's sweep is
  blocked both ways; a landmark with a `landmark_faces` entry (the island, tag 13) ends at its face, not its centre:
  the planner's V on the face's normal, then robotd's face final (`robot/facedock.py`: the tag seen, a pivot and a
  DRIVE onto the door midline's line, one sidestep, square up, DOCK + UNTIL to `gap_mm` on the ToF; result `face`),
  sheet `docs/island_face_test_sheet.md`), `follow_path` (`robot/pathfollow.py`), `scan_360` and `approach_object` (`robot/approach.py`):
  docs/control.md.
- `teleop` (`robot/teleop.py`, tuning `pi/config/teleop.yaml`, read at every start; page `pi/tools/joystick.py`,
  port 8092, `demo_up.sh --joystick`): driving by hand from the phone. Up drives straight on the gyro hold, sideways
  pivots, a pull back is one short DRIVE backward (never a backward VEL), release stops, a dead-man in robotd. While
  it runs every other motion op gets `teleop_active`. docs/control.md, test sheet `docs/joystick_test_sheet.md`.
- Mapping drive (semantic stage 4; `robot/mapping.py` recorder, `robot/housegraph.py` graph, tuning
  `pi/config/mapping.yaml`; ops `mapping_start` / `mapping_finish` / `mapping_state` / `teleop_panorama`): driven by
  hand from the joystick page. The recorder writes `~/maps/<id>/` (trail at 10 Hz, every tag sighting, frames, Wi-Fi);
  Panorama here pivots (TURN on the gyro) to six headings, home frame when anchored, a settled frame at each, cancelled
  by any stick input or STOP. Finish builds `~/robot_state/house_graph.json`, estimates the anchors (written with
  tag_set only within exit_criteria s4_mapping) and reports the loop closure at tag 10. docs/house-graph.md, test
  sheet `docs/mapping_drive_test_sheet.md`, tests `pi/test_mapping.py`, offline `pi/tools/map_session.py`. Sessions
  live in `~/maps` (before 2026-11-13 also `~/runs/maps`; tools look in both). The camera view is on by default on the
  page; driving never depends on it.
- Map validation (semantic stage 5): session kinds Full map, Anchor pass, Check drive (`mapping_start kind=`). A full
  map replaces the graph's places only after the page's confirm (`replace_places`). Offline drift correction, a numpy
  pose graph (`robot/posegraph.py`, `robot/mapcorrect.py`; `map_session.py correct`, also run at an anchor pass's
  Finish) into `<session>/correction/`, never the recording; anchors written only within exit_criteria
  s5_validation (1-sigma after correction, not the raw spread). Camera yaw: measured (`map_session.py camyaw`), not
  applied. Live anchors are a switch, off since 2026-11-13 (`pi/config/pose_filter.yaml`, with the anchor guard): the
  Check drive's 109 deg came from POSE SETs wiping the gyro's turn, fixed in robotd (`posefilter.PoseSetter`, no set
  in a turn); replay `pi/tools/replay_check_drive.py`, history 2026-11-13. robotd watches the camera for stalls.
  docs/house-graph.md, test sheet `docs/map_validation_test_sheet.md`, tests `pi/test_map_correction.py`, check
  `pi/tools/check_s5_validation.py`. Before writing to ~/robot_state from a tool, back it up and make sure the
  real robotd is down.
- `find_ball` (robotd, `robot/findball.py`, tuning `pi/config/vision.yaml` find_ball; sheet
  `docs/stage8_find_test_sheet.md`, tests `pi/test_stage8_find.py`): go_to_landmark with a ball watch on the way
  (stops near the landmark on a steady sighting), the three looks, a ToF check of the line to the ball (blocked: go
  round with go_home's avoidance first), approach_object's dock, then the tune, "Found it!" and a wiggle checked
  against the ToF and the landmarks beside the car.
- Landmark review (`pi/tools/landmark_review.py`, page port 8093, `robot/landmarkreview.py`): keep, rename, merge or
  exclude each landmark into `~/maps/<session>/landmark_review.json`; published (robotd down, backup first), a
  reviewed graph navigates to kept landmarks only. docs/house-graph.md.
- Lift watch (`robot/liftwatch.py`, `lift_*` / `look_round_*` in `pi/config/pose_filter.yaml`, 2026-12-06): picked up
  and set down while idle unanchors the pose (`picked_up`, `set_down`, `pose_unanchored why=picked_up`, says "I've been
  moved..." if no tag anchors it within 2 s). The next go_home, go_to_landmark, find_ball or follow_path frame home
  first looks round (`look_round`: up to 8 stops 45 deg apart, a still window each), else `no_tag_found`. A latch now
  refuses with `motion_latched` (remote SAFETY STOP). Replay `pi/tools/replay_lift.py`, tests `pi/test_lift.py`, floor
  sheet `docs/lift_test_sheet.md`.
- Docking on a box face ends on the ToF; on a small floor object, a blind final approach on the encoders from about
  30 to 40 cm (the camera sees no floor nearer than about 24 cm). Tier 0 stays active.

## Working rules

- One stage at a time, in the Build Runbook's order. Every stage ends with `pi/tools/check_<stage>.py` (PASS or FAIL
  per exit criterion, thresholds in `pi/config/exit_criteria.yaml`).
- Claude Code or a delegated agent (Codex, per `AGENTS.md`) writes code, firmware included; Claude Code reviews and
  integrates it, compiles firmware with arduino-cli on a scratch copy (placeholder `secrets.h`), and pushes. Prasad flashes from the Mac and runs hardware tests. Claude Code never flashes, never
  moves the car outside the Claude-drives-the-car stage, and adds new commands to `docs/cheatsheet.md`.
- Test ladder for every layer: unit tests, the fake ESP32, recorded data, then the floor (wheels up only where it
  shows something). Run timing-sensitive fake suites one at a time.
- When diagnosing, ask for a fresh log first; do not mix data from earlier runs with new observations.
- Read library source before trusting a wiki (Phase 1 sensors had wrong README addresses).
- Parts: plug-in connectors only (no soldering); short shipping time decides.
- Never commit secrets: WiFi and OTA passwords live in a gitignored `secrets.h` (`jev_secrets.h` for Phase 1).
- Manual test logs are named by stage and run, for example `s06a_run1.txt`.
- Every test sheet starts with a setup card: room (hardwood only, never carpet), clear area, props (light-coloured),
  an ASCII sketch with positions and distances, the power plan, and a step table (floor or stand, moves or not, power,
  props, what to measure, pass mark), ordered so each physical setup is done once. Guided scripts print the card, a
  SETUP line per step and a CHANGE banner that waits when surface, power or props change.
- No em dashes in docs or comments written for Prasad.
- Quiet hours (21:00 to 08:00, Pi time): keep the speaker low. Tests that can play sound run with
  `ROBOT_SPEAKER_VOLUME` set low; `demo_up.sh --quiet` (`voice.QUIET_VOLUME`; from
  2026-11-17 robotd also caps every sound it plays to that level in quiet hours); test runs never raise the volume.
