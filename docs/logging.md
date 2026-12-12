# Logging, v1

One run ID per mission or test. Every log from that run carries it, so Pi and ESP32 records can be lined up.

Status: agreed (stage 01).

## Run ID

- Format: `YYYYMMDD-HHMMSS-<tag>`, for example `20261024-090000-s06b`.
- `<tag>` is a stage code for tests, or `mission` for a Claude mission.
- Created by `robotd` when a run starts. For a manual ESP32 test with no Pi, the file name carries the stage and run number instead, for example `s06a_run1.txt`.

## Folder layout on the Pi

```
~/runs/<run_id>/
  meta.json          run ID, start time, git commit of firmware and pi, schema versions, model names
  bridge.log         every serial line, both directions
  esp32.log          copy of the ESP32 WiFi log for the same time window, if captured
  controller.log     local controller decisions
  detections.jsonl   one record per vision frame that was processed
  frames.jsonl       one record per saved frame with the latest ToF and pose (pi/tools/record.py, stage 08)
  frames/            saved frames, named by Pi time
  annotated/         the same frames with detections and tags drawn, when the vision module ran
  planner.jsonl      one record per planner decision
  robotd.log         robotd's events, one line each (stage 07)
  voice.log          every phrase robotd said or dropped (stage 09 voice, robot/voice.py)
  voice/             the spoken clips as wav, named <t_pi>_<event>.wav
```

`runs/` is not committed to git.

## Clocks

- Pi time is the Pi's monotonic clock in ms since `robotd` started, written as `t_pi`. Wall-clock time is recorded once in `meta.json`.
- ESP32 time is `millis()`, written as `ms` in ESP32 messages.
- The bridge logs both for every received line, so the two clocks can be aligned later.

## bridge.log

One line per serial line:

```
<t_pi> TX <line as sent>
<t_pi> RX <line as received>
<t_pi> NOTE <key=value ...>
```

`NOTE` lines are not serial traffic. Test tools write them to mark phases and record answers, for example `NOTE event=check_start step=a` or `NOTE event=answer step=c wheels_ok=y` (stage 05, `pi/tools/link_test.py`). Checkers cut phases by line order, since several lines can share one `t_pi`.

## voice.log

One line per phrase, `<t_pi> say|drop event=<robotd event> text="..." ...`. A `say` line is written when aplay returns,
so its `t_pi` is the END of the line; the line started at about that minus the wav's length (the clip's file name is
the t_pi synthesis began). A `say` line has the clip's file name,
`synth_ms`, `played` (1 when a USB speaker played it), `wait_ms` in the speech queue and `since_event_ms`. A `drop`
line has `why`: `repeat` (same phrase within 5 s), `queue_full`, `pushed_out` (by a safety phrase) or `no_piper`.
`voice_on` and `voice_off` open and close the file.

## robotd.log

One line per event, `<t_pi> <event> key=value ...` (values with spaces are quoted). Most events are self-describing
(`start`, `connected`, `mode`, `health`, `behavior_start`, `behavior_end`, `tier0`, `control`, `latched`, ...).
Every run starts (2026-11-01) with `connected fw= proto= t0lat= gscale= git= dirty= max_speed= wheels= ...` (the ESP32
firmware, its Tier 0 latency, the Pi tree's `git describe --dirty`, whether it was dirty, robotd's `--max-speed`)
and `go_home_config` with the whole go_home tuning as read at start (2026-11-17: `behavior_start` /
`behavior_end name=go_home_trail` around go_home's trail return (another zone, or far round tag 10), `go_home_trail_skipped why=`
when the planner refused it; controller.log `go_to_landmark event=back` / `go_home_trail event=back` for the
back-up before a pivot, `back`, `tof_min`, `t0_pivot`; pi/tools/check_s7_navigation.py reads these with the
tag_seen and tag_hold_end corrections to report the drift at tag 10); meta.json adds `esp32_t0lat_ms`,
`esp32_gyro_scale` (HELLO `gscale=`, 1.0 before fw 2.4.3) and `max_speed_mm_s`. Each go_home logs its own `event=config` in controller.log.
`health` includes `hb_gap`, the longest time between two HB lines in ms (2026-10-31; over 400 risks the ESP32
watchdog). With `--yolo`, `yolo_ready model= imgsz= conf_min= load_ms= warmup_ms=` (the model from pi/config/vision.yaml) comes before `serial_open`: the model is loaded and has run
one predict before the serial link starts (run 20261031-090300-demo tripped the watchdog on the first predict). The tag
pose events (2026-10-27, `pi/robot/posefilter.py`) are:

- `tag_seen`: one line per sighting of a tag in use that reaches the pose filter (one per tag every 200 ms; every
  frame is still in detections.jsonl). Keys:
  - `tag` (the map's id: 0 home, 1 doorway), `dist` (mm, camera to tag, horizontal), `brg` (bearing, degrees, left
    positive)
  - `raw`: `x,y,h`, the car's home-frame pose from this sighting alone (the tag's own tilt included), what robotd
    used to apply in full before 2026-10-27
  - `pose`: `x,y,h`, the pose robotd believed at the sighting
  - `mode`: `stationary`, `moving`, `held` (during follow_path), `anchor` (the pose not anchored yet and the car
    moving: logged, not applied, `why=heading_unknown`; until 2026-10-31 this sighting was taken whole, `first_fix`),
    `op` (a client's `tag_seen` op, docs/control.md: applied in full)
  - `why`: `stationary`, `stationary_anchor` (2026-10-31: the gyro heading not anchored yet, after robotd's start or
    an ESP32 reset: the still median applied in full, heading included; from then on the gyro holds the heading and
    the tag only nudges it), `stationary_wait`, `stationary_restart` (the view jumped: the car was carried),
    `stationary_agrees`, `stationary_position` (2026-10-31: anchored, but the window is not trusted for heading: the
    position at the current heading, the heading untouched), `anchor_wait` (not anchored and the window not trusted:
    nothing applied, the heading stays unknown), `blended`, `capped`, `rejected`, `held_path`, `heading_unknown`,
    `op`, or `too_far` / `tag_pose_unknown` (nothing else on those lines). `first_fix` in runs before 2026-10-31.
    From 2026-11-13 (the stage 5 diagnosis, robot/posefilter.py): `stationary_reanchor` (still, on the gyro, a
    trusted window more than REANCHOR_DEG off: the heading set in full), `moving_agrees` (a moving correction too
    small to send), `turning` (moving while the gyro turns faster than TURN_RATE_MAX_DEG_S: not applied),
    `held_turning` (2026-11-17: held, but the gyro turns faster than TURN_RATE_MAX_DEG_S: logged, not kept for the release, so a pivot's sightings never set the release's median), `anchor_guard` (an anchor tag asked for more than pi/config/pose_filter.yaml allows: refused; `refused` holds
    the `dx,dy,dh` it asked for), `anchors_off` (an anchor with live_anchors false: logged only)
  - `spread` (stationary, from 2026-10-31): the window's yaw spread in degrees, the middle 7 of 9 raw headings
    (robot/posefilter.py yaw_spread); `heading`: why the window may not set the heading: `too_few` (under 9),
    `too_far` (past anchor_max_mm: 2000 mm for the 162.6 mm tag, about 3100 for 325.1), `yaw_spread` (over 3 deg)
  - `applied`: 1 when a POSE SET followed (a `pose_reset` line), then `dx`, `dy` (mm) and `dh` (degrees): what was
    added to the pose
  - `est`: `x,y,h`, the estimate the decision used (moving and held: position from distance, bearing and the believed
    heading, `h` the tag's heading; stationary: from the medians); `off`: `dx,dy,dh`, that estimate minus the pose
  - `n`: sightings behind it (the median's size, a rejected streak's length, held so far); `alpha`: the blend
    fraction (moving), or the gyro heading fraction (stationary with a gyro)
- `pose_reset`: a POSE SET sent: `src` (`tag0`, `tag1`, `tag11` to `tag13` for the anchors, `home_spot`), `x`, `y`, `h`, and `why` (the decision's why,
  `after_path` / `after_path_capped` at the end of a path, `first_fix`, `op`; none for `pose_home`; `dock` with
  `gap_mm` from 2026-11-21: a go_home that docked on the home tag with the pose not anchored yet sets the docked
  spot, src `home_spot`, the front tyres the dock's gap from tag 10 facing it)
- `pose_filter_config` (2026-11-13, at start): pi/config/pose_filter.yaml as read (`live_anchors`, the guard's
  limits), `anchors` (the anchor tag ids), `error` when the file was bad (then the defaults: anchors off)
- `anchor_refused` (2026-11-13): an anchor correction the guard refused: `tag`, `dx`, `dy`, `dh` (what it asked
  for), `off` (its disagreement with the pose, mm), `max_deg`, `max_mm`, `max_off_mm` (the limits)
- `pose_set_skipped` (2026-11-13): a decided correction not sent: `why=turning` (the fresh ST's `gz` over the limit:
  STILL_GZ_DEG_S for a still decision, TURN_RATE_MAX_DEG_S otherwise; a POSE SET in a turn wipes it) or
  `why=no_fresh_st` (the ST asked for before the set did not come); `src`, `gz`, `mode` or `age_ms`
- `camera_stall` (2026-11-13, robot/camera.py): no new camera frame for camera.STALL_MS: `age_ms`, `frames`,
  `reopens`, and from 2026-11-19 `pi_temp_c`, `pi_throttled`, `pi_5v` (robot/pihealth.py), then `camera_kernel
  lines= since_s=` and one `camera_kernel line=` per kernel USB, camera or power line of the last 8 s. Then `camera_reopen` (`n`, `age_ms`, `error` of the last failed open) at most every REOPEN_EVERY_S
  while it lasts, and `camera_recovered` (`after_ms`, `reopens`, `frames`) when frames come back. The `vision` line
  carries `stalled`, `frame_age_ms` and `reopens` from then on
- `anchor_wait` (2026-10-31): the heading is not anchored and the still window may not set it, one line each time
  the reason changes: `tag`, `heading` (`too_few`, `too_far`, `yaw_spread`), `dist`, `spread`, `max_mm` (the
  distance limit for that tag), `max_spread`
- `anchor_plan` (2026-11-01, robot/approach.py): the world state worked out an approach-to-anchor spot with the
  heading unknown: `tries` (1: about 1.7 m, 2: about 1.4 m), then `spot` (odometry frame), `r` (camera to tag),
  `spread` (deg off the line to the car) and `waypoints` (frame car); or `none` (`hidden`, `no_clear_spot`,
  `tag_lost`, `tries_used`) with `hidden` (candidates the tag was hidden from) and `refused` (the first refusals)
- `approach_anchor`: a follow_path that started with the heading unknown ended and waited for the anchor:
  `result` (`anchored` or `unknown`), `wait_ms`, `tries` when unknown
- `pose_unanchored` (`why=esp32_reset`): the ESP32 reset (a HELLO nobody asked for), so its pose and gyro heading
  started again from 0: `pose_src` is none again and the next still sighting sets the heading in full
- `picked_up` (2026-12-06, robot/liftwatch.py): the car was picked up while nothing drove it (no command, no
  behaviour, none for `lift_quiet_ms`). `why` `gyro` (with `gz`, `gyro_ms`), `encoders` (`el_d`, `er_d`: ticks from
  where it stood) or `tof_gyro` (`tof_c`, `tof_ref`: the ToF centre and its median of the second before, `gz`), and
  `idle_ms` since the last command. Thresholds in pi/config/pose_filter.yaml (`lift_*`).
- `set_down` (2026-12-06): still again for `set_down_ms` (`why=still`, `lifted_ms`, `still_ms`, `el_d`, `er_d`
  over the whole lift), or something started driving it while up (`why=command`). Followed by
  `pose_unanchored why=picked_up`: robotd unanchors exactly as after an ESP32 reset (src none, the filter's heading
  unanchored, the PoseSetter reset), and the next request that needs the pose looks round first (look_round below).
- `moved` (`say=1`): the speaker's "I've been moved. I'll look for home before I drive.", once per set_down, only if
  the pose is still unanchored 2 s after it (robotd `MOVED_SAY_S`; a car set down facing the home tag anchors at once).
- `behavior_start` / `behavior_end` `name=look_round` (`op` the request that asked for it; `stops`, `turned` at the
  end, result `done` when anchored, else `no_tag_found`, `pivot_blocked`, `tier0`, `no_tof`, `stopped`, ...). Its
  controller.log lines: `look_round event=start` (op, steps, step_deg, preset), `event=stop` per stop (n, turned,
  anchored, src, the anchor wait's why), `event=back` (a back-up to clear a pivot), `event=end` (the result).
- `pose_kept` (`why=watchdog_idle`, `src`, 2026-11-21): a HELLO `mode=IDLE` nobody asked for within 500 ms of
  `EVT 0 WATCHDOG` is the watchdog's own IDLE, not a reset: the ESP32's pose and gyro heading go on, so the anchor
  stays (until 2026-11-21 this was logged as `pose_unanchored why=esp32_reset`). Motion is latched all the same
- `tag_hold` (`why=follow_path`): follow_path started, sightings are held from here
- `tag_hold_end`: follow_path ended (the car stopped): `mode=release`, `why` (`after_path`, `after_path_capped`,
  `after_path_too_few`, `after_path_unanchored`), `applied`, `off` (the median of the last held disagreements), `dx`, `dy`, `dh` (what went
  in, capped), `n`
- `tag_seen_failed`: a sighting or release that could not be applied (`tag`, `detail`)

The IMU events (stage 04, fw 2.2.0-imu) are:

- `heading_source`: the pose filter's heading source changed, following ST `hs`: `src` (`gyro` while the ESP32's IMU
  is healthy and IMU ON, `encoder` otherwise), `imu` (the ST `imu` state), `imuon`. robotd starts with `encoder`
- `imu`: an `EVT 0 IMU` from the ESP32: `ok`, `state` (`init`, `ok`, `bad`, `paused`, `none`), `why`, `esp32_ms`.
  Logged only: the ESP32 has already switched the pose heading to the encoders (or back), so robotd does not latch

```
315077 tag_seen tag=0 dist=2535 brg=-1.9 raw=2627,130,-175.3 pose=2655,-266,175 mode=held why=held_path applied=0 est=2651,-262,-175.3 off=-4,4,9.7 n=4
316520 tag_hold_end mode=release why=after_path applied=1 off=-12,31,1.4 dx=-12 dy=31 dh=1.4 n=7
316521 pose_reset src=tag0 x=1301 y=-75 h=178 why=after_path
```

## controller.log

One line per decision, as `<t_pi> <behavior> <key=value ...>`. Examples: behavior start and stop, waypoint reached, target lost or found, obstacle steer, command sent.

From the go_to_tag demo slice (2026-10-24) the first key is `event`: `start` (tag, standoff, target, dock_final,
vmax, gap, brg), `tick` (one per controller decision at 10 Hz: action vel / dock / stop, phase turn / drive / blind /
lost / dock / done, vl, vr and the VEL's seq, gap, rem (mm left to the stand-off), brg, src (cam, tof, or dr: dead
reckoning since the last frame), age (ms since that frame), why when it ends, center_mm and max_mm for the DOCK
final), `cmd` (the DOCK ON + UNTIL), `handoff` (vel_to_ack_ms: the last VEL sent to the UNTIL's ACK, with
vel_ms, each VEL's duration; under that the wheels never stop at the handoff), `evt` (its EVT), `end` (why, gap,
gap_src, elapsed_ms, max_v):

```
51234 go_home event=tick action=vel phase=drive vl=402 vr=418 seq=812 gap=1210 rem=1135 brg=+2.4 src=cam age=40
```

The phone joystick (teleop, semantic stage 3, 2026-11-11, docs/control.md) writes `teleop` lines, so the stage 4
recorder can follow a manual drive from the run folder alone:

- `event=start` session, owner (first 8 characters), speed, vcap, max_speed, pose, and the teleop.yaml settings that
  shape the drive (deadman_ms, release_stop, vel_ms, tick_ms, back_mm, dead_zone, the cones, pivot_max_mm_s,
  wheel_slew_mm_s2, idle_end_s)
- `event=tick` every tick while moving (teleop.yaml `tick_ms`), every `log_idle_every` while stopped: mode, armed, vl, vr (the wheel
  command), h (the heading the hold used), pose (x,y,h), tof (l,c,r), seq and age (the stick update and its age, ms),
  sx, sy, sec (the stick and its sector), and hold, err, v, steer (driving) or w, dir (pivoting), note
- `event=stop` why, v (the wheel command at the stop), mode, cmd (BRAKE, STOP, or reader when the serial reader sent
  it), backing, armed, pose, and since_ms (dead-man) or min, center, t0 (Tier 0); `end=1` on the session's last
- `event=arm` (the stick centred), `disarm`, `back` (mm, preset, seq), `evt` (the back-up's EVT), `speed`
- `event=end` why, session, stopped_by, elapsed_ms, stops (why:n), tier0, backs, max_v, updates, stale, ticks

robotd.log has `teleop_stop why= session= v= cmd= backing=` for every stop and the usual `behavior_start` /
`behavior_end name=teleop`.

The mapping drive's panorama (semantic stage 4, 2026-11-12, docs/control.md) writes `panorama` lines:

- `event=start` id, session, tof; `event=plan` id, frame (home or relative), h (the heading still), targets
- `event=turn` id, k, target, deg, seq, retry; `event=evt` id, k, kind, deg, hs
- `event=frame` id, k, target, h (reached), err, retries, frame_t (the frame's Pi ms), pose
- `event=end` id, why (done, stick, stopped, tier0, link_lost, finish, ...), kept, frames, elapsed_ms

robotd.log: `panorama id= phase=start|end`, `mapping_start session= dir=`, `mapping_finish session= places= trail_mm=
written= loop_mm=`, `mapping_unfinished`, `mapping_error detail=`. The recorder's own files are in the session folder,
not the run folder (docs/house-graph.md).

```
84210 teleop event=tick mode=drive armed=1 vl=268 vr=282 h=91.4 pose=1210,-40,91.4 tof=820,1450,900 seq=412 age=31 sx=+0.02 sy=+0.98 sec=drive hold=93.0 err=+1.6 v=275 steer=10
```

Semantic navigation (go_to_landmark, go_home's `go_home_trail`; from 2026-11-19, docs/control.md) writes, under the
behaviour's name (every position a rear-axle point in the home frame):

- `event=plan` landmark, route_mm, trail_route_mm (the trail-only route, for comparison), start_zone, target_zone,
  stages (`direct:x,y>x,y` or `trail:<n>pts>x,y`, `:final` on the last, separated by `;`)
- `event=drive` one per tick of a direct drive (go_home's controller: kind, pose, gap = the rear axle's distance to
  the goal, goal bearing, lane, blk, commit, v, vl, vr, ...) plus `off`, the rear axle's distance to the side of the
  route (navigation.sideways_dist, from 2026-11-23);
  `event=drive_end` why (arrived, lost_route, no_progress, dead_end, back_limit, tier0, ...), goal, pose, gap, off,
  driven
- `event=refused` a trail leg the path check refused: goal (rear axle), front (the follow_path waypoint), pose, tof
  (l,c,r), cols (the grid's 8 column minimums), blk (the nearest ToF points to the leg, `x,y;x,y`), detail (the
  check's own words)
- `event=recover` / `event=recover_end` the same as drive / drive_end for a recovery toward a trail point after a
  refused leg, an obstacle stop or a Tier 0
- `event=skip` a trail point skipped from a recovery: point, next, pose, gap (the next point's straight line was clear
  in the ToF memory)
- `event=back` the back-up before a pivot (back, back_why, tof_min, t0_pivot: the ESP32's Tier 0 for that TURN +
  spin_tof_margin_mm, from 2026-12-07); `event=pivot_far_side` a facing pivot near something, the long way round
  toward the farther side (deg, alt, l, r, taken 1, or 0 with blk); `event=end` landmark, why,
  driven_mm, bearing_error, elapsed_ms, pivots (every pivot: facing, reactive and the final), skipped
- `event=passed` (2026-11-23) a drive to the final viewpoint that went by it within `viewpoint_pass_mm`: point, pose,
  gap; the drive ends arrived

find_ball (2026-11-23) adds, under `find_ball`: `event=watch` the drive stopped on a ball seen on the way (pose, brg,
conf, range, landmark_mm: the rear axle to the landmark); `event=line_blocked` a ToF hit on the line to the ball
(n, gap, hit: ahead,left of the front centre) and `event=line_go` the approach going ahead anyway (the repositions
used up, or the ball already near); the go-round itself logs as `event=drive` / `drive_end`; `event=wiggle_small`
deg and `event=wiggle_skipped` blk (the point, or no_tof) for the celebration's clearance.

```
315402 go_to_landmark event=plan landmark=lm15 route_mm=13016 trail_route_mm=16699 start_zone=living_room target_zone=kitchen stages=direct:280,0>6154,2058;trail:72pts>5800,9000;...
```

## detections.jsonl

One JSON object per processed frame:

```
{"schema":"detections/1","t_pi":123456,"frame":"frames/123456.jpg","heading_deg":47.2,
 "tof":{"l":820,"c":1450,"r":900},
 "objects":[{"class":"chair","conf":0.81,"bearing_deg":-12.0,"dist_mm":1480,"dist_src":"tof"}]}
```

`dist_src` is `tof` or `ground` (ground-plane estimate), or null when there is no estimate. From stage 08 (backward
compatible additions): each object also carries `box` (pixels) and, when known, `ground_mm` and a `note`; the record
carries `tags`, one per AprilTag seen, and `ms`, the time each stage took:

```
"tags":[{"id":0,"role":"home","dist_mm":2510,"bearing_deg":-4.2,"heading_deg":12.5,"pose":[2470,-610,171.3],
         "reproj_px":0.2}]
```

`pose` is the car (encoder pose origin) in the tag's floor frame: x out of the wall along the tag's normal, y to the
right of someone facing the tag, theta the car's heading counter-clockwise from x (pi/robot/tags.py).

robotd's vision loop (`--camera`, 2026-10-24) writes one record per processed frame too, with `frame` null (robotd
does not save frames), `objects` empty (no YOLO in the loop yet) and the tags.

## frames.jsonl

One JSON object per saved frame (pi/tools/record.py). `tof` and `pose` are the newest TOF and ST lines when the
frame was saved, with their own `t_pi` and age; null without a bridge.

```
{"schema":"frames/1","t_pi":123456,"frame":"frames/00123456.jpg",
 "tof":{"t_pi":123420,"age_ms":36,"l":820,"c":1450,"r":900},
 "pose":{"t_pi":123401,"age_ms":55,"x":1210,"y":-40,"h":12,"vl":0,"vr":0,"cmd":0}}
```

- `pi_health` (2026-11-19, robot/pihealth.py) once at start: `temp_c`, `throttled` (vcgencmd get_throttled),
  `pi_5v` (the PMIC's EXT5V_V), `flags`. `health` then carries `pi_temp_c`, `pi_throttled`, `pi_5v` (polled every
  pihealth.POLL_S), and `pi_power flags= was= throttled= pi_5v= temp_c=` marks every change of the throttle flags
  (undervoltage, freq_capped, throttled, soft_temp_limit, each also `_since_boot`). robotd under a test's runs folder
  does not poll.

## planner.jsonl: the planner transaction

One JSON object per model decision. This is the record that makes models comparable and decisions replayable.

```
{
  "schema": "planner/1",
  "run_id": "20261024-090000-mission",
  "mission_id": "m-0007",
  "decision_id": 12,
  "t_pi": 456789,
  "model": {"provider": "anthropic", "name": "<model id>", "harness": "claude-code"},
  "inputs": {
    "mission_text": "go to the couch and stop in front of it",
    "world_state": { ...exact get_world_state output at that moment... },
    "images": ["frames/456700.jpg"],
    "tools_offered": ["scan_360", "go_to_landmark", "..."]
  },
  "response": {
    "text": "...",
    "tool_call": {"name": "go_to_landmark", "args": {"landmark_id": "L3"}}
  },
  "validation": {"accepted": true, "reason": null},
  "result": {"status": "ok", "outcome": {"ok": true, "why": "arrived", "arrived": true, "tier0": 0}, "detail": "..."},
  "timing": {"request_ms": 120, "model_ms": 4300, "execution_ms": 9100},
  "state_after": {"pose": {"x": 1200, "y": 300, "h": 12.0}, "nav_state": "idle"}
}
```

- `world_state` is stored exactly as the model saw it, so the same decision can be replayed later through another model.
- A rejected tool call is still logged, with `accepted: false` and the reason. These count as planner mistakes.
- `result.detail` is the result as JSON text, cut to 2000 characters for the log, so a long one does not parse.
  `result.outcome` (2026-12-02) holds the structured fields taken from the whole result before the cut: `ok`, and
  `error` for a refusal or `why`, `kind`, `arrived`, `complete`, `tier0` where the result has them. Readers decide
  from `outcome` (the voice adapter's `reason`, docs/voice-api.md), never by parsing `detail`.
- `model.harness` records what ran the loop (Claude Code now, a shared agent loop later).

robotd adds one `route/1` record per semantic behaviour (go_to_landmark, go_home's trail back, from 2026-11-19), when
it ends. Readers of the model decisions take only `schema: planner/1`.

```
{"schema": "route/1", "run_id": "...", "t_pi": 390447, "t_wall": 1795370000.0, "behavior": "go_to_landmark",
 "landmark": "lm20", "label": "couch", "start_pose": [280.0, 0.0, 180.0], "start_zone": ["living room"],
 "target_zone": ["family area"], "route_mm": 8535, "trail_route_mm": 12776,
 "viewpoint": {"x_mm": 937, "y_mm": 7964, "reference": "rear_axle", "method": "direct", ...},
 "stages": [{"kind": "direct", "final": false, "zone": ["living room"], "from": [280, 0], "goal": [6154, 2058],
             "length_mm": 1441, "outcome": {"kind": "direct", "why": "arrived", "legs": 1, ...}},
            {"kind": "trail", "points": [[6154, 2058], [6800, 4000], ...], "outcome": {...}}, ...],
 "result": {"why": "arrived", "pivots": 7, "skipped_points": 0, "distance_driven_mm": 8610, ...},
 "legs": [{"mode": "direct", "why": "arrived", "distance_driven_mm": 1436}, ...]}
```

## Versions

- Every structured file carries a `schema` field (`planner/1`, `detections/1`, and so on).
- `meta.json` lists the versions of the protocol, world state, map and mission files in use.

## Rules

- One fresh log per question. A test that answers a different question gets a new run.
- Logs are never edited after the run.
