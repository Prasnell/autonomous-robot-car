# Wheel set C (REV DUO 90 mm, omni fronts)

Fitted 2026-12-04. REV DUO 90 mm wheels: omni on the front, traction on the rear (the encoders stay on the rear
motors). Set B (73.5 mm soft rubber, `WHEELS CAL B 2.062`, `WHEELS YAW B 5.748`) stays the fallback, and set A stays
as it was. Firmware 2.4.5-wheelc adds the set. No floor calibration yet: it waits for the Pi power fix.

## Measured on the floor, 2026-12-04

| What | Value | Where it lives |
|---|---|---|
| loaded wheel diameter | 90 mm | `config.h` `WHEEL_C_DIAMETER_MM`, `pi/config/wheels.yaml` `sets.C.diameter_mm` |
| rear track, tyre centre to centre | 200 mm (185 between the inner faces, tyres 15 wide) | `wheels.yaml` `sets.C.rear_track_mm`, `config.h` `WHEEL_C_HALF_TRACK_MM` (100) |
| driving camera lens centre above the floor | 96 mm | `wheels.yaml` `sets.C.camera_height_mm` |
| ToF window centre above the floor | 132 mm | `wheels.yaml` `sets.C.tof_height_mm` |
| front tyre ahead of the ToF front face | 59 mm (57 on 2026-12-04; set B: 50) | `wheels.yaml` `sets.C.tof_setback_mm` |
| rear axle to the front-most point | 212 mm by tape (155 + 59 would say 214) | `wheels.yaml` `sets.C.front_mm` |
| length / width including the wheels, wheelbase | 260 / 215 / 170 mm (2026-12-05) | `wheels.yaml` `sets.C.length_mm`, `width_mm`, `wheelbase_mm` |

## Firmware (2.4.5-wheelc)

- `WHEELS C` selects the set (saved in flash). `WHEELS B` goes back to set B's own saved values in one command: each
  set's ticks/mm and ticks/deg are saved apart (`tA tB tC`, `dA dB dC`).
- Ticks/mm: seeded at 1.684 (`WHEEL_C_TPM_SEED`, set B's 2.062 x 73.5 / 90), uncalibrated until `WHEELS CAL C` saves
  a measured value. As with set B before its trial, an uncalibrated set refuses `DRIVE`, `TURN`, `ARC` and `UNTIL`
  (`REJ uncalibrated`); `VEL` works, and Tier 0 divides the measured speed by 0.85. `WHEELS CAL C` accepts 0.80 to 1.25
  x 1.684 (1.35 to 2.10).
- Ticks/deg: a placeholder estimate from the rear track, ticks/mm x 100 x pi / 180 = 2.939 at 1.684, until
  `WHEELS YAW C` saves the measured value. Set A's scaling (the one B uses) would give 5.15, and the real value is
  likely near 3: outside the 0.60 to 1.50 range `WHEELS YAW` accepts around that. The gyro ends `TURN` and `ARC`
  anyway, so this mainly sets `ARC`'s wheel speed ratio, the `TURN` timeout and the encoder heading.
- STATUS: `wheels=C tpm=1.684 wcal=0 ... tpd=2.939 ycal=0`, and the new `pl pr il ir` (below).

## The numbers that depend on the set, and whether each picks up set C

The Pi learns the set from HELLO / ST `wheels=` (`robot/wheels.py note()`, through the bridge), so this holds once
the ESP32 reports `wheels=C`.

| Number | Used by | Picks up set C? |
|---|---|---|
| camera height (96) | `robot/lens.py` ground-plane distance (every `Lens()` without an explicit height: robotd's camera, objects, approach, ball range); tag elevation and loss range in `robot/gototag.py`; the simulated camera (`sim/sim_tags.py`, `sim/sim_objects.py`); robotd's meta.json | Yes, at use time. |
| camera height, recorded sessions | `robot/labeling.py`, `robot/landmarkreview.py` take `pi/config/labeling.yaml` `wheel_set` (B) | No, on purpose: the existing sessions were recorded on B. A session recorded on C needs `wheel_set: C` there. |
| camera height, tools | `tools/tagcheck.py`, `tools/ball_check.py` `--wheels` (default B) | Only with `--wheels C` (both now accept C). |
| ToF height (132) | `robot/gohome.py` floor model (which ToF zones are floor, `floor_cut_mm`); `sim/sim_world.py` | Yes, at use time. |
| floor-row filter | firmware `IGNORE_BOTTOM_ROWS = 1`: row 7 dropped at every height | Not height-based. At 132 mm row 7 meets the floor further out than at 123, so it is still floor; nothing to change. |
| Tier 0 gap at the tyres | firmware: `HARD_STOP_MM` 150 and the DOCK 80 are ToF readings (the face), not tyre gaps | Firmware does not use the setback. On set C the tyres are 7 mm nearer: 93 mm at 150 (B 100), 23 mm at the DOCK 80 (B 30). |
| ToF setback (57), front tyres (212), lens behind them (42) | every gap to the front tyres: `robot/gototag.py`, `gohome`, `obstacles`, `objects`, `approach`, `findball`, `navigation`, `pathfollow`, `worldmap` (the home spot, the world state's front line), `robotd` (dock `UNTIL` threshold, approach dock, face arrive, the `arc` refusal, the strategist's ToF line), `sim/sim_world.py`, `sim/sim_car.py` | Yes, at use time (2026-12-04): `robot/wheels.py` `tof_setback_mm()`, `front_mm()` (the ToF face 155 + the setback), `camera_to_front_mm()`. The import-time constants (`TOF_SETBACK_MM`, `REAR_AXLE_TO_FRONT_MM`, `CAMERA_TO_FRONT_MM`, `HOME_SPOT`, `LENS_BEHIND_FRONT_MM`) are gone. Tests: `pi/test_wheel_sets.py`. |
| docking standoff | go_home / go_to_tag DOCK final (`UNTIL 75 + setback`), approach_object and find_ball (`APPROACH_STANDOFF_MM + setback`) | Yes: `UNTIL 125` on set B, `UNTIL 132` on set C, the tyres at 75 either way (`pi/test_go_to_tag.py --only standoff_c`, the fake on set C). |
| effective half-track (100) | follow_path's wheel speeds, go_to_tag's bearing advance, go_home's moving turns, robotd's pose extrapolation and the TURN timeout, the ARC length check | Yes, at use time: `robot/wheels.py half_track_mm()` (B 175, C 100 from `sets.C.half_track_mm`; replace with the wheel trial's measured value, which `check_trial.py` now prints). |
| outline: length, width, rear-most point (260, 215, 48) | go_home's outline, lanes and corridor half-width, pathfollow's outline and centre-line checks (half the width + 100 / + 80 / + 50), navigation's corridors, find_ball's line check, robotd's arc reach, the simulated car | Yes, at use time (2026-12-05): `robot/car.py` `length_mm()`, `width_mm()`, `half_width_mm()`, `rear_mm()` from wheels.yaml `sets.C` (B: car.yaml's 238 x 220, 33). The strategist's text rule stays 210 (set B's, 2.5 mm stricter on C). |
| pivot point and clearance (0, 117) | robotd `turn_clear_mm()` (every turn, follow_path's first pivot, Panorama, the facing pivots), go_home's pivot sweep, lanes and `after_pivot` | Yes, at use time (2026-12-05): `car.pivot_ahead_mm()` (wheels.yaml `sets.C.pivot_ahead_mm` 0, the rear axle; B half the wheelbase, 86), `car.pivot_clear_mm()` (B 159, C 117). See Pivot point below. |
| ToF face and lens positions on the chassis | `TOF_AHEAD_MM` 155, `CAMERA_AHEAD_MM` 170 (ahead of the rear axle) | Unchanged on C: the wheel change moved the tyres, not the sensors. Obstacle positions in the map stay right. |
| setback in the wheel trial | `tools/check_trial.py`: braking gap at the tyres, the tape's curve allowance (front tyres 212 mm ahead of the axle on C) | Yes (per set, from wheels.yaml). |

Done 2026-12-04 (branch wheels-set-c): the front point is per set in one place (the tyres move, the sensors do
not: front = 155 + setback), and every use reads it when it runs, so a `WHEELS C` reported in HELLO or ST takes
effect at once, without a restart. Set B's numbers are unchanged (50, 205, 35, 175), and so is every behaviour on it.
The floor session takes the setback the same way (`s06_floor.py`, the wheel set's unless one is typed in f_setup).

## Pivot point

- The pose refers to the rear axle midpoint (rear encoders, midpoint integration; CLAUDE.md "the pose origin").
  With omni fronts, set C pivots about the rear axle, so a pivot no longer moves the pose point. On set B the pivot was
  near the middle of the wheelbase and the rear axle swung round it, which the pose never modelled. Set C is better.
- Firmware `TURN` ends on the gyro; the encoder fallback, the `TURN` timeout and `ARC`'s inner wheel ratio use the
  set's ticks/deg, now estimated from the rear track (above). Correct for a rear-axle pivot.
- Pi pivot clearance (`robot/car.py pivot_clear_mm`, robotd `turn_clear_mm()`, go_home's sweep and lanes): per set
  from 2026-12-05. Set B: about the axle midpoint plus 20 mm wander, 159. Set C: about the rear axle plus 20, with its
  own 215 x 260 outline: 28 mm past the front tyres, + the 59 setback + 30 margin, 117. go_home's pivot sweep checks
  the rear axle and the set's pivot centre (on C only the rear axle), and judges lanes from where the car is after
  the pivot (on C the rear axle stays put).
- In practice Tier 0, not the outline, decides how near a pivot can start: robotd and go_home pivot only with the
  ToF at Tier 0's threshold for the pivot's preset + `spin_tof_margin_mm` or more, the larger of that and the
  clearance. At creep: set B 204.5 (150 + 5 coast + 19.5 latency + 30), set C 222 (150 + 9 extra + 13.5 coast and
  slide + 19.5 + 30). Under it the car backs up first (`gohome.pivot_back_mm`): what is missing + 30 + the set's slide
  at creep on fw 2.4.6 (C 8, B 0; none on 2.4.7), so one back-up clears it; if the ToF still reads short (2026-12-05: three back-ups on set C
  ended 30 to 50 mm short, with a loose rear coupling), one more, then `pivot_blocked`. From the dock at home on set C
  (ToF about 125): 135 mm back, within the 150 cap.
- What gets worse: the front corners swing sideways on a radius of about 239 mm round the rear axle (about 167 round
  the midpoint before). Nothing sees the sides (the ToF faces forward), so a pivot beside a chair leg or a wall can
  clip it with the front wheel. Watch for it on the floor; nothing to change without a side sensor.
- Turn rate from wheel speeds: the effective half-track is per set now (`robot/wheels.py half_track_mm()`: 175 on
  sets A and B, set A's effective value; 100 on set C, half the rear track). follow_path turns a curve into wheel
  speeds with it, so on set C the arc commanded is the arc driven, as on set B. In the kinematic model (no lag)
  pure pursuit followed the S path with either value: with 100 about 47 mm off the curve at most (set B on set B:
  45); with B's 175 about 30, because 1.75 times the wheel difference acts as more steering gain. The floor decides
  whether set C needs a different look-ahead; nothing is tuned for it here. After the wheel trial, `check_trial.py`
  prints the measured half-track (ticks/deg / ticks/mm x 180 / pi): put it in `sets.C.half_track_mm` if it is more
  than 10% from 100.
- `moving_turn_factor` (go_home.yaml, 0.15, measured on set B): the share of a commanded wheel turn the body makes
  while driving forward. It is a property of the tyres, so set C needs its own: the omni fronts should not scrub,
  so expect something near 1, not 0.15. go_home reads it only with `moving_turns: true` (off), so it changes nothing
  until then. Measure it with `docs/wheel_inserts_check.md` step 3 (four ARCs at slow; share = EVT `deg` / `de`),
  after the wheel trial has saved `WHEELS YAW C` (so `de` is right). s06_floor's f_arc gives one sample too. If set
  C is to switch `moving_turns` on, the factor should become per set in go_home.yaml (one number per set, like the
  half-track) rather than be overwritten, so set B keeps 0.15.
- The heading hold (`steer_mm_s_per_deg` 6 in go_home.yaml and teleop.yaml, on the Pi's 10 Hz loop) was tuned on
  set B, whose body makes about 0.15 of a moving turn. The body turns at steer / half-track: on set B 6 / 175 x 0.15,
  on set C, if it makes about all of the turn, 6 / 100: about 12 times as hard per degree of heading error. A model of
  the hold (10 Hz, the turn landing 0.15 to 0.35 s after the error is read; 2026-12-04, not on the floor) from 10 deg
  off: set B settles in about 7 s without overshoot; set C at 6 overshoots by 2, 5 and 9 deg and does not settle at
  0.35 s; set C at 2 settles in about 1.5 s without overshoot. Not changed: the yaml is shared with set B, and set C's
  share is not measured yet. Watch go_home's and the joystick's straight runs on set C; if the car weaves, set
  `steer_mm_s_per_deg: 2` (go_home.yaml is read at every go_home, teleop.yaml at every joystick Start). The
  firmware's own DRIVE hold (config.h `HOLD_KP`) runs on the ESP32's millisecond loop with a 10% cap: s06_floor's
  f_drive shows whether it holds on set C.

## PWM floors and the speed loop (item 4)

The feedforward table and floors were measured on set A (67.5 mm). The firmware looks a speed up as set A's speed at
the same wheel turn rate, so the start PWM per preset hardly changes between B and C. What changes is the torque: set
C pushes at the floor about 0.82 x set B for the same PWM. 2.4.5 adds `WHEEL_PWM_EXTRA_C` (8, a first guess; A and B 0)
to the feedforward and to both floors.

| Set | Preset | Set A speed looked up | Feedforward | Start floor | Running floor | First cycle (ff + Kp x target) |
|---|---|---|---|---|---|---|
| B | creep 130 | 117 | 160 | 165 | 150 | 173 |
| B | slow 275 | 248 | 180 | 165 | 150 | 208 |
| B | med 420 | 378 | 203 | 165 | 150 | 245 |
| C | creep 130 | 96 | 168 | 173 | 158 | 181 |
| C | slow 275 | 202 | 180 | 173 | 158 | 208 |
| C | med 420 | 309 | 199 | 173 | 158 | 241 |

- Creep on set C: if the extra 8 covers set C's added load, the running floor (158) turns the wheels at about 100 mm/s, so 130 is reachable; the start floor (173) is
  a kick that drops to the PI once the wheel turns (30 mm/s).
- The integral adds up to 40 PWM either way, so a wrong extra costs response time, not the speed.
- Today's joystick run (20261204-090000-demo, set C on the car, the ESP32 still on set B): the stick sat at about
  0.77 to 0.83 of full push, so robotd commanded 190 to 206 (`v = creep + (cap - creep) x push`), and the measured
  speed was about 1.03 x the command. The loop was not short; the stick was. In real mm/s that was about 233 to 244
  (x 2.062 / 1.684), and the 225 cap in set B units is 275 real.
- ST now carries `pl pr` (PWM written, signed) and `il ir` (the integral term in PWM). On the floor: `il` pinned near
  +40 at a steady speed means the feedforward is short (raise `WHEEL_PWM_EXTRA_C`); `pl` at 255 with the speed under
  target means saturated.

## Speed cap

Unchanged: robotd's default cap 275 (`SPEED_CAP_MM_S`), fast not used, med after the Tier 0 retune. After `WHEELS C`
the cap is in set C's millimetres: pass `--max-speed 275` to demo_up for the same real speed that 225 gave today
on the set B calibration.

2026-12-07: from today the default speed is med, 420 mm/s, via demo_up (its `MAX_SPEED`, no `--max-speed` flag), on
every long stretch (home to hallway to dining). Slow near the kitchen and island (navigation.yaml `near_preset`) and
creep for pivots, docking and the face dock stay as they are. Tier 0 at med on set C: an open item below.

## Stops, Tier 0 and turning while moving (fw 2.4.6-cstop, 2026-12-05)

From wheel trial 20261205-090000-trialC and floor session 20261205-090100-s06floor:

- DRIVE 1000 slow taped 1055 and 1069 with EVT dist 998 and 1000. Most of it is the ticks/mm: the DRIVE tapes, the
  ToF over the trial straight and over UNTIL, and the yaw geometry (2.961 / 100 / pi x 180) all say 1.67 to 1.71,
  not the saved 1.809. Set `WHEELS CAL C 1.71` (or the value the next DRIVE runs give).
- After the wheels lock the body still slides (the encoders stop, the car does not): about 13 mm from 170 mm/s, 20 to
  33 from 220, 87 from 440, about 5 mm x (v / 100)^2 (`WHEEL_SLIDE_C_MM`). UNTIL 300 stopping at 272 is this. DRIVE,
  UNTIL and the scaled Tier 0 now allow for it on set C.
- Tier 0 on set C adds 9 mm (59 - 50): about 192 at creep, 250 at slow. Expected rest gaps at the tyres about 95 to 100
  mm at both (today 77 to 85 at creep, 68 at slow). The floor check needs 135 - 59 = 76 or more.
- Creep ran at 154 to 157 mm/s on the running floor 158; set C's running floor is now 146 (`WHEEL_RUN_PWM_EXTRA_C`
  -4). The floor from rest stays at 158, so the creep spin's start is unchanged.
- Turning while moving: ARC 500 -90 slow turned 51 deg on the gyro (56 by tape) for 130 deg of encoder yaw, a
  moving-turn factor of 0.39 to 0.43; 0.40 is used (`WHEEL_MOVE_TURN_C`, wheels.yaml `sets.C.moving_turn_factor`).
  ARC's wheel speeds and its travel cap use it; follow_path steers on the half-track / 0.40 (it was already closed
  loop on the gyro heading, but with 2.5 x too little gain).

### Moving-turn factor, to measure properly (5 min, hardwood, open floor 2 x 2 m, fw 2.4.6)

| Step | Floor | Moves | What to measure | Pass mark |
|---|---|---|---|---|
| 1 | floor | `ARC 500 -90 slow`, then `ARC 500 90 slow` | EVT `deg` and `de` | DONE (no TIMEOUT), gyro within 3 deg of 90 |
| 2 | floor | `ARC 800 -90 slow`, then `ARC 800 90 slow` | the same | as step 1 |

Factor = EVT `deg` / `de` for each (`python3 pi/tools/check_s06.py <run>` prints it on the f_arc row). If the four
agree within 0.05 and differ from 0.40 by more than that, set `WHEEL_MOVE_TURN_C` in config.h and
`sets.C.moving_turn_factor` in wheels.yaml to their mean.

## Floor calibration (later, after the Pi power fix)

`python3 pi/tools/wheel_trial.py --set C` (docs/wheel_trial_test_sheet.md): sends `WHEELS C` if needed, then the four
steps; Enter saves `WHEELS CAL C` and `WHEELS YAW C`. Compare with set B:
`python3 pi/tools/check_trial.py <newest trialB run> <the trialC run>`.

## Starts and stops on fw 2.4.7

Run 20261205-090200-demo (fw 2.4.6): five creep back-ups of 50 to 130 mm ended EVT DONE 16 to 53 mm short (-130 to
-99, -50 to -33, -103 to -50, -63 to -34, -50 to -34). Not the backward cap (150 on a calibrated set), not STALL,
TIMEOUT or Tier 0 (each has its own EVT): the distance test `rem <= wheelStopMm(spd)`, with spd the larger measured
wheel speed. Two causes, both firmware:

- The start. From rest the controller holds the start floor (WHEEL_MIN_SPEED + 8 = 173) until the speed estimate
  passes 30 mm/s, and Kp and the integral push it to about 184. The estimate times edges against the last edge before
  the start, so for about one 80 ms window it reads near 0, and set C's bigger wheels reach 200 to 330 mm/s before the
  controller sees them (ToF: 24 to 37 mm per 100 ms frame in the -130). The fake ESP32 reproduces it (true peak 218,
  estimate 266, DRIVE -63 ends -42).
- The slide. 2.4.6 brakes early by the slide it measured going forward (5 mm x (v / 100)^2: 31 to 53 mm at those
  speeds). Backward the body did not slide: the ToF moved with the encoders (+98 for -99, +30 for -34) and stayed put
  after the EVT.

The loose rear right coupling did not cause them: left and right encoders agree within 8 ticks, the gyro saw no turn,
the ToF agrees with the encoders, the overshoot shows on both sides (left 253, right 315 mm/s) and the -50 back-ups were
short too. It may have made the kitchen -103 (53 short) the worst; one ST sample cannot tell.

fw 2.4.7-cstart, set C only (sets A and B compile to the same behaviour; the fake shows set B's DRIVEs identical):
the slide in forward stops only (`wheelStopDirMm`); the DRIVE and UNTIL maximum stop allowance from the lower of the
ramp's commanded speed and the measured one (`WHEEL_STOP_CMD_C`; UNTIL's ToF trigger and Tier 0 keep the measured
speed); DRIVE and UNTIL at creep (a target up to 160 mm/s at the start, `KICK_MAX_MM_S`) start on the start floor with no PI push until the wheel has turned 3 mm on its encoder
(`WHEEL_KICK_C_MM`), then the running floor (146) for 100 ms while the estimate fills, then the PI with its integral
set to carry on from 146. VEL, TURN and ARC, and DRIVE and UNTIL above creep, keep the old start. On the fake: true peak 125 to 130 mm/s, mean 106 to 116,
DRIVE -130 / -63 / -50 / 100 / 150 creep end -134 / -66 / -52 / 96 / 146 (2.4.6: -124 / -42 / ...). The fake needs
about 159 PWM for creep where the real set C held creep at 151 to 153, so after the hold the fake sags to about 65 mm/s
for a few hundred ms; the real car should sag less. Floor check: docs/fw247_floor_check.md. The Pi: a pivot back-up
adds the slide only on fw 2.4.6 (`wheels.back_slide_mm`, from HELLO fw=).

## Open items

- Firmware, after the 12/09 shoot (no change before it): the start of a pivot overshoots. TURN at creep has no start
  kick (fw 2.4.7's applies to DRIVE and UNTIL), so the forward wheel runs past creep before the speed control catches
  it: ST vl / vr's forward wheel over 77 set C creep-TURN samples (runs 2026-12-04 to 07) has a median of 110 mm/s, 231
  at p95, 315 once. Tier 0 takes the measured speed, so a creep pivot's threshold rises to about 238 (run
  20261207-090000-demo fired at t0=237 leaving the dock). Until it is fixed the Pi covers it with wheels.yaml
  `pivot_overshoot_mm_s` (C 120, gohome.pivot_tier0_mm): two back-ups off the dock. A fix: the 2.4.7 start (3 mm kick,
  then the running floor while the estimate fills) for TURN at creep too; then measure the peak again and lower
  `pivot_overshoot_mm_s` to match.
- Tier 0 at med on set C: s06_floor med step, gap at least 85 mm; again with the arm on.
