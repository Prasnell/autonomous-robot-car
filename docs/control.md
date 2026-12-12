# robotd control socket, v1

How other processes on the Pi reach robotd, which owns the ESP32 link. The MCP server (stage 11) and the voice
adapter (stage 14) are the clients. Code: `pi/robot/control.py` (server and client), the `op_*` methods in
`pi/robotd.py`.

Status: new (2026-10-23, stage 10 store). Schema name `control/1` in meta.json. 2026-10-24: `go_to_tag`,
`go_to_landmark`, `go_home` and the vision loop's fields in `status` (go_to_tag demo slice of stage 09, backward
compatible additions). 2026-11-11: the teleop ops (`teleop_start`, `teleop_stick`, `teleop_end`, `teleop_state`), `camera_frame`,
`teleop` in `status` and the error codes `teleop_active` and `not_active` (the phone joystick, semantic stage 3,
backward compatible additions). 2026-11-12: `mapping_start`, `mapping_finish`, `mapping_state`, `teleop_panorama`,
`rtt_ms` in `teleop_stick`, `pano`, `pano_last` and `mapping` in the teleop state, the error code `not_mapping` (the
mapping drive, semantic stage 4, backward compatible additions). 2026-11-13 (semantic stage 5): `kind` in `mapping_start`,
`replace_places` in `mapping_finish`, `graph` and `kind` in `mapping_state`. One change of behaviour: `mapping_finish`
of a full map no longer replaces another session's places in house_graph.json unless `replace_places` is true.

2026-11-15 (semantic stage 7): house-graph targets and viewing range in go_to_landmark, navigable
house-graph landmarks in landmarks, and the result fields documented below. Legacy tags retain their behavior.

## Transport

- Unix stream socket `robotd.sock` in the state folder (default `~/robot_state/`, `--state-dir` to change), mode
  0600. robotd opens it once the ESP32 answers and removes it at shutdown. A second robotd on the same folder
  refuses to start while the first one answers.
- One JSON object per line each way. Request `{"op": "<name>", "args": {...}}`, reply
  `{"ok": true, "result": {...}}` or `{"ok": false, "error": "<code>", "detail": "<short text>"}`. A connection can
  carry several requests in turn. Lines over 64 KB are refused.
- Every op that changes something, and every refused request, is a `control` line in robotd.log
  (`op=... ok=0 error=...`): refused requests are planner mistakes.
- The client never sends `drive` or `turn` twice: if the connection breaks, it reports `robotd_down` and does not
  retry those two.

## Ops

| Op | Args | Result |
|---|---|---|
| `ping` | | `run_id` |
| `activity` | | (2026-12-01) for the voice remote's status labels, sending nothing to the ESP32, so the adapter can ask once a second: `behavior` (the one running, or null), `phase` (find_ball: `drive`, `search`, `dock`; null otherwise), `latched`. Not in robotd.log; keeps find_ball's hold |
| `status` | | sends `STATUS`, then: `run_id`, `run_dir`, `fw`, `mode`, `cmd`, `preset`, `vl`, `vr`, `t0`, `pose` {x, y, h, age_ms, src, heading (`anchored` or `unknown`), heading_note (unknown only: why, and what anchors it; docs/world-state.md)}, `tof` {l, c, r, age_ms}, `latched`, `busy`, `last_event`, `voice`, `map_version`, `mission`, `mission_status`, `camera` (the vision loop runs), `vision` {frames, with_tags, tag_ms, error, stalled (1: no new frame for camera.STALL_MS), frame_age_ms, reopens} (null without `--camera`), `home_tag` (the printed tag playing home: 0, or 10 with test tags), `behavior` (the one running, or null), `tags_visible` [{id, role, dist_mm, bearing_deg, age_ms}] (sightings under 500 ms old, nearest first), `objects_visible` [{label, conf, bearing_deg, dist_mm, dist_src, age_ms}] (the newest YOLO frame under 500 ms old, `--yolo`; empty otherwise), `teleop` ({session, mode, armed, speed, stick_age_ms} while the joystick drives, else null), `anchors_live` (pi/config/pose_filter.yaml live_anchors, and anchor tags configured) |
| `world_state` | | `text`: the get_world_state text (docs/world-state.md); `obstacles`: the clusters ahead from a fresh GRID (robot/obstacles.py), or null |
| `landmarks` | | `version`, `frame`, `house_graph_version`, navigable semantic `landmarks` with zone and confidence, then every map.json landmark record, `tags` |
| `landmark_add` | `label`, `x_mm`, `y_mm`, optional `class` (default the label), `kind` (object), `conf` (0.5), `source` (claude) | `landmark`, `merged`, `version` |
| `landmark_label` | `landmark_id`, `label` | `landmark`, `version` |
| `tag_set` | `tag_id`, `x_mm`, `y_mm`, `heading_deg` | the doorway tag's measured pose; `tag`, `version`. The home tag cannot be moved |
| `tag_seen` | `tag_id` (the map's: 0 home, 1 doorway), `x_mm`, `y_mm`, `theta_deg`, `distance_mm` (the car's pose in the tag's floor frame, robot/tags.py) | `applied` and `pose`, or `applied: false` and `why` (tag pose unknown, or over 4 m). Applied in full: a client's deliberate correction (robotd.log `tag_seen ... mode=op`). With `--camera` robotd's own sightings do not use this op: they go through the tag pose filter (2026-10-27, docs/world-state.md), one per tag every 200 ms |
| `pose_home` | | the car is at the home spot: `POSE SET` to it; `pose` |
| `mission` | | mission.json as it stands |
| `mission_start` | `text`, optional `target` (a landmark id) | the mission |
| `mission_update` | any of `nav_state`, `target`, `last_action` {tool, args, result}, `failure` (true adds one) | the mission |
| `mission_finish` | `status`: done, failed or cancelled | the mission |
| `stop` | optional `why` | sends `STOP` at once, whatever is running, latched or not; `seq`, `acked` |
| `film` | `run_id`, `on` (true / false) | filming (2026-11-01): the voice adapter sends on when a voice run arrives and off at complete_run or a remote stop. With robotd `--film` (needs `--camera`) the vision loop saves every frame to `frames/` while any take is on (a writer thread with a bounded queue; a full queue drops the frame, counted in `health frames_dropped` and `vision dropped`) and GRID goes out at 5 Hz (not while follow_path's watch asks itself). Off writes one `takes.jsonl` line; a take with no off ends after 660 s. `film_start` / `film_end` in robotd.log. Without `--film`: `{film: false}`, nothing changes |
| `speak` | `text` (up to 200 characters) | queued on robotd's voice; `not_available` with `--voice off` |
| `drive` | `mm` (whole, -150 to 1000, not 0), `preset` (creep or slow; default slow) | debug move: `DRIVE`, waits for the EVT; `kind`, `dist`, `deg`, `ms` and `why` / `center` / `t0` when present |
| `turn` | `deg` (whole, -360 to 360, not 0; positive is left), `preset` | one pivot: `TURN`, waits for the EVT |
| `arc` | `radius_mm` (whole, 300 to 5000), `deg` (whole, -360 to 360, not 0), `preset` | one forward `ARC`, waits for the EVT; adds `clear_needed_mm` and `tof_min_mm` |
| `go_to_tag` | `tag_id` (the printed id the camera reads), optional `standoff_mm` (whole, 50 to 1000, default 250) | runs the go_to_tag behavior and waits for its end (up to 60 s plus 0.5 s settle): `arrived`, `why`, `tag_id`, `target`, `standoff_mm`, `gap_mm`, `gap_src` (tof, camera, odometry), `gap_estimates`, `elapsed_ms`, `max_speed_mm_s`, `dock_final`, `dock` {start_gap, center_mm, max_mm, kind, dist, until_why} when the DOCK final ran, `stopped_by` when a stop op ended it |
| `go_to_landmark` | `landmark_id` (house-graph id or name), optional `viewpoint_mm`; tags retain `standoff_mm` | semantic navigation (direct inside a zone, the recorded trail between zones), stopped facing the landmark; result below. Legacy tags keep go_to_tag behavior |
| `go_home` | | `go_to_tag` on the home tag's printed stand-in, `standoff_mm` 75 (HOME_STANDOFF_MM). From another zone than home's or too far round tag 10 (house graph published, pose anchored, home not in view): first the trail back, below; the result then has `trail` |
| `follow_path` | `waypoints` (1 to 5 `[x_mm, y_mm]`: where the front centre passes), optional `frame` (`home`, default, needs an anchored pose; or `car`: x ahead of the front, y left, at the start) | drives one smooth curve and waits for its end (below): `arrived`, `why`, `frame`, `waypoints_home`, `end_front`, `end_error_mm`, `pose`, `length_mm`, `pivot_deg`, `max_speed_mm_s`, `max_off_path_mm`, `elapsed_ms`, `obstacle_clearance_mm` ({obstacle id: the centre line's closest approach to its face or edges, from the GRID at the start}), `detail`, `stopped_by` |
| `scan_360` | optional `direction` (left, default, or right) | needs `--camera --yolo`. The scan behaviour and its result as the MCP tool (docs/mcp.md). controller.log: `scan_360 event=start / object / end`. With `--save-frames` the frames go to the run's frames/ (and detections.jsonl names them) |
| `approach_object` | `label` | needs `--camera --yolo`. The approach behaviour and its result as the MCP tool (docs/mcp.md). controller.log: `approach_object event=start / tick / measured / end`; the DOCK final as go_to_tag's |
| `find_ball` | `landmark` (house-graph id or name) | Navigate, search, dock and celebrate with `--camera --yolo`. See Stage 8 below. |
| `teleop_start` | `owner` (the page's id: 1 to 64 letters, digits, dashes), optional `speed` (creep, slow or med; default teleop.yaml `speed_default`), `takeover` (false) | starts driving by hand (below); the teleop state. The same owner again: the state, nothing restarted |
| `teleop_stick` | `owner`, `x`, `y` (each -1 to 1: right, up), `seq` (whole, rising), optional `speed`, `why` (`page_hidden` only: labels the stop), `rtt_ms` (the page's last round trip, for the mapping recorder's wifi.jsonl) | one stick update; the teleop state. Older seqs are ignored. Off centre during a panorama: STOP at once, the panorama cancelled. Not in robotd.log when ok (controller.log has the teleop lines) |
| `teleop_panorama` | `owner` | Panorama here (below): starts it inside the owner's teleop session and returns the teleop state at once. Needs a mapping session (`not_mapping`), `--camera` (`not_available`), the ToF at least the pivot clearance (`not_safe_to_move`), no back-up running (`busy`) |
| `mapping_start` | optional `kind` (`map`, the default; `anchors`; `check`: docs/house-graph.md, Session kinds) | starts the mapping recorder (below); moves nothing. `mapping_state`'s result. Starting while one runs returns its state. `anchors` needs a house graph with places (`not_available` otherwise) |
| `mapping_finish` | optional `write_tags` (`unset`; `all`; `none`; default `unset` for a full map, `all` for an anchor pass), optional `replace_places` (a full map only) | stops the recorder (a panorama running is cancelled), then by kind: `map` builds the house graph, replacing another session's places only with `replace_places` true (else `graph_written` false and `graph_why`; the session stays on disk), writing anchors within s4_mapping with `tag_set` only when the graph is written; `anchors` runs the drift correction of the graph's session with every anchor pass against it and writes each anchor within s5_validation; `check` reports only. The Finish report: `id`, `dir`, `kind`, `places`, `trail_mm`, `max_gap_ms`, `written`, `loop_closure`, `anchors`, `image`, `graph_version`, `graph_written`, `graph_why`, `separation` (check), `correction` (anchors). Takes a second or two (an anchor pass about 3 s) |
| `mapping_state` | | `active`, `graph` ({session, version, places, anchor_sessions, corrected} of the state's house_graph.json, or null); while active: `id`, `dir`, `kind`, `base`, `elapsed_s`, `places`, `trail_mm`, `pose_rows`, `sightings`, `frames`, `cancelled`, `heading` (anchored or unknown), `pose_src`, `wifi_dbm`; when not: `last` (the last Finish report this robotd made, or null). Not in robotd.log when ok |
| `teleop_end` | optional `owner`, `why` | ends the session with STOP; `ended`, `why`, `session`, `elapsed_ms`, `stops` {why: n}, `tier0`, `backs`, `max_v` |
| `teleop_state` | optional `owner` | the teleop state, sending nothing: `active`, `mine`, `session`, `speed`, `vcap`, `speeds` {creep, slow, med: mm/s after `--max-speed`}, `max_speed`, `mode` (stopped, drive, pivot, back, back_wait, back_hold), `armed`, `vl`, `vr`, `stick_age_ms`, `deadman_ms`, `back_mm`, `backs`, `stops`, `last_stop` {why, ago_ms}, `tier0` {n, last {ago_ms, min, center, t0, why}}, `ended` (the last session's result, once it has ended), `tof`, `t0_mm` (Tier 0's threshold now, ST t0), `latched`, `esp32_mode`, `serial_ok`, `camera`, `behavior`, `mapping` (as `mapping_state`), `pano` ({id, k frames taken, n, phase, frame home or relative, target} while a panorama runs, else null), `pano_last` ({id (null unless kept), result, kept, frames, frame, max_err_deg, thumbs [paths in the session folder], t}) |
| `camera_frame` | optional `width` (whole, FRAME_W_MIN to FRAME_W_MAX; default 480), `quality` (FRAME_Q_MIN to FRAME_Q_MAX; default 60) | the newest camera frame as a JPEG: `jpeg_b64`, `t_pi`, `age_ms`, `width`, `height`, `quality` (lowered until the line fits), `bytes`, `stalled` and `reopens` (robotd's camera watch, 2026-11-13). Encoded once per frame and size; nothing saved. Needs `--camera`. Not in robotd.log when ok |
| `capture` | | the newest camera frame saved as `images/<t_pi>_<n>.jpg` in the run folder (the socket's 64 KB lines are too short for a picture, so the reply carries the path): `path`, `t_pi`, `age_ms`, `stale` (over 1 s old), `settled` (taken at least 300 ms after the last move or behavior ended; it waits up to 1.5 s for such a frame), `width`, `height`, `pose`, `tof`, `tags` (as `tags_visible`), `annotation` (the plain-text note the MCP tool returns). A `capture` line in robotd.log. Needs `--camera` (demo2) |

Presets: creep and slow only (this week's cap, 275 mm/s, decided 2026-10-25; med and fast are `bad_args`). Before
`drive`, `turn` or `arc` robotd checks, in order: not latched, the bench exercise is not running, the ESP32 is in
`REMOTE`, a ToF frame under 500 ms old, and for a forward drive the nearest ToF reading (l, c, r) over 250 mm, for
a turn at least 160 mm (docs/measurements.md, pivot clearance), for an arc over its forward sweep (the car's
bounding box turning about a centre level with the rear axle, or with the axle midpoint 20 mm forward, the larger)
+ 50 mm ToF setback + 100 mm margin. An arc that would take over 17 s at its preset is `bad_args` (the ESP32 times
a command out at 20 s). The ToF sees only about 30 degrees either side, so an arc's sides are not checked. One move at a time: a second one while the first runs is `busy` (`stop` still goes through at
once). A move that the ESP32 ends early (`TIER0`, `STALL`, `TIMEOUT`, `CANCELLED`) is a result, not an error: the
car moved. Errors never move the car, except `link_error` after an ACK, which also sends `STOP`.

### go_to_tag (demo slice of stage 09, 2026-10-24)

- Needs robotd `--camera` (else `not_available`). Checks, in order: the arguments, not latched, no exercise, `REMOTE`,
  a fresh ToF frame (no clearance check: the target itself is the nearest thing; Tier 0 and DOCK guard the end), a
  sighting of the tag under 500 ms old (else `no_target_in_view`), no other move (`busy`).
- Printed tags and map tags: `pi/config/tags.yaml` `in_use: full` makes printed tags 0 and 1 the map's home and
  doorway tags; `in_use: test` makes it the tags with roles `test_home` and `test_doorway` (tag 10 plays home; no tag
  plays the doorway since 2026-11-08). The tags in use reset the pose, and so do the anchor tags in either mode.
- Anchor tags (2026-11-08, role `anchor`: 11, 12, 13 on fixed walls): pose correction only. Each is a map tag under
  its printed id, `unset` until its spot is entered with `tag_set` (tape: the floor point under the tag's centre and
  the direction its face points, home frame); until then a sighting logs `tag_seen ... why=tag_pose_unknown`. An
  anchor never gets a landmark. `go_to_tag` takes any printed id except an anchor: an anchor is `bad_args`, refused
  before anything moves; go_home and docking only ever target the home tag. From 2026-11-13 an anchor corrects the
  pose only with `live_anchors: true` in pi/config/pose_filter.yaml (off by default: `tag_seen ... why=anchors_off`),
  and never past the guard there (`why=anchor_guard`, an `anchor_refused` line; docs/house-graph.md, Live anchors).
- The behavior (robot/gototag.py): `VEL <l> <r> 400` every 100 ms, steering on the tag bearing (a pivot first when
  the tag is over 20 degrees off), speed by the distance left (up to 555 mm/s or `--max-speed`, creep over the last
  ~40 cm, never under creep while moving). Stand-offs of 300 mm or more stop on VEL; closer ones go to a 300 mm gap
  at creep, then `DOCK ON` + `UNTIL <standoff + setback> creep <mm left>` (the ToF face is the wheel set's setback behind the tyres:
  `pi/config/wheels.yaml`, 50 mm on set B, 57 on set C, from the set the ESP32 reports).
- Raised tag on a box or a wall (demo2, 2026-10-25; tags.yaml `height_mm`, `mount: box` or `wall`; tag 10 at
  280 mm on a box until 2026-11-08, on the living room wall since): distances are
  horizontal (camera to tag centre on the floor plane), never the slant range. The camera loses such a tag close in
  (a gap of about 37 cm for tag 10 at 280 mm with the camera's 2.85 deg pitch, docs/measurements.md; controller.log
  `start` has `lost_at_gap`). Once it is out of view, lined up within 5
  degrees and at most 800 mm from the stand-off, the behavior goes straight to the DOCK final (`DOCK ON` +
  `UNTIL <standoff + 50> creep <mm left>`), which ends on the box face (or wall) by the ToF. Every DOCK final on such a tag
  first checks the ToF centre: a face further than the camera's gap (by over max(150 mm, 25%)) or no fresh ToF is
  `no_face`, much nearer is `blocked`, and the car stops there. With the face confirmed, the UNTIL's encoder limit is
  the distance left plus 150 mm, so the ToF ends it (an angled approach reads the face long along the car's axis and
  would otherwise stop short; DOCK's 80 mm Tier 0 backs it up). An UNTIL that still ends on the encoders is
  `arrived` only if the ToF then reads the face within 60 mm of the stand-off, else `no_face`. The result has `face: true` and, for
  `no_face` / `blocked`, a `detail` with the readings.
- `why`: `arrived`, `tag_lost` (no sighting for 1 s; it finishes blind instead only when within 5 degrees, at most 400 mm
  from the stand-off and already at creep, or as above on a box face), `no_face`, `blocked`, `tier0`,
  `stall`, `esp32_timeout` (EVT of a command it sent), `stopped` (a `stop` op from any client, with `stopped_by` its
  `why`), `timeout` (60 s), `too_close` (already nearer than the stand-off; no motion), `latched`, `shutdown`,
  `rejected`, `link_error`. These are results, not errors: the car may have moved.
- Robustness: a `TIER0`, `STALL` or `TIMEOUT` EVT for any command the behavior sent makes robotd send `STOP` at once
  from the serial reader, and no VEL goes out after it. A `stop` op marks the behavior stopped before its `STOP`
  goes out, for the same reason. The behavior ends with `STOP`.
- Every decision is a line in the run's controller.log (docs/logging.md).
- The client never resends `go_to_tag`, `go_to_landmark`, `go_home` or `find_ball`, like `drive` and `turn`.

### follow_path (demo2, approach C, 2026-10-25)

- Code: robot/pathfollow.py (the controller, pure logic), robotd's runner. Checks, in order: the arguments, not
  latched, no exercise, `REMOTE`, a fresh ToF frame, a pose (`home` frame: anchored, else `not_safe_to_move`), the
  curve (`bad_args`: 1 to 5 waypoints, each within 5 m, 150 mm apart, the first 150 mm from the front, at most 6 m
  long, no sustained bend under a 350 mm radius, the detail says near which waypoint), a first turn in place when
  waypoint 1 is over 45 degrees off (ToF at least 160 mm), the clearance check (`path_blocked`: the centre line
  comes within half the car's width + 80 (190 on set B, 187.5 on set C) of a listed obstacle's face point or edges,
  the same numbers get_world_state gives the model, whose rule is half the width + 100), the outline check
  (`path_blocked`: the wheel set's outline, robot/car.py: set B 220 wide and 238 long with the rear axle 205 behind
  the front tyres, set C 215, 260 and 212, swept along the curve as the follower would drive it, after any first pivot,
  comes within 80 mm of a listed obstacle's face point or edges, or within 50 mm of any ToF hit point; decided
  2026-10-26), the path guard (`path_blocked`: the curve's centre line
  passes within 162 mm, half the width + 50, of a ToF column's hit point from a fresh GRID; a backup to the model's
  own 212 mm, as the hit points are only good to about one zone sideways, 85 mm at 1.3 m), no other move (`busy`).
- On a bend the car's body cuts inside the curve its front follows (the rear axle runs about 80 mm inside on a
  300 mm radius), so 212 mm from the centre line leaves the side about 100 mm on the straight and less on a bend.
  The outline check catches that: a path the centre-line check passes can still be refused on a bend.
- The curve: a Hermite spline from the front point through the waypoints, starting along the heading. Pure pursuit
  at 10 Hz on the front point, the rear axle steering; `VEL <l> <r> 400` every tick, the go_to_tag speed profile
  capped at `--max-speed` (275 this week) with the outer wheel under it; creep near the end; never under creep while
  moving; no DRIVE or TURN, no STOP between VELs. The pose: the newest ST (robotd asks for one every tick), advanced
  by the commanded VEL; tag sightings still reset it.
- Watch: about 3 times a second robotd asks for a GRID and checks the column hit points against the car's outline
  along the next 700 mm of the curve (the outline's sweep comes from the same controller run on a kinematic car at
  the start, so it cuts inside on the bends like the real car). Only readings nearer than 600 mm count (a zone's
  sideways error grows with distance: about 40 mm there). A point within 30 mm of it on two GRIDs in a row
  stops the car with `why: obstacle` and a `detail` with where: something the plan could not see (put down later, or
  first hidden behind a nearer box) that would brush the car's side, which the forward-only Tier 0 does not catch.
  It sees only the ToF's 60 degrees: a box that stays further than 30 degrees to the side is never seen.
- `why`: `arrived` (the front within about 25 mm of the last waypoint, or past it), `obstacle` (above), `off_path`
  (the front over 300 mm off the curve), `timeout`, `bad_path`, and as go_to_tag `tier0`, `stall`, `esp32_timeout`, `stopped`, `latched`,
  `shutdown`, `link_error`. Ends with `STOP`. A TIER0 / STALL / TIMEOUT EVT for any VEL it sent: robotd sends `STOP`
  from the serial reader and no VEL follows.
- controller.log: `follow_path event=start` (waypoints in the home frame, length, smallest radius, pivot), a `tick`
  per decision (pose, VEL, distance left `rem`, off-path `xt`, curvature `k` per metre), `end`.

### teleop: the phone joystick (semantic stage 3, 2026-11-11)

- Code: robot/teleop.py (the stick to wheel commands, pure logic), robotd's teleop runner (`_tp_*`), the page
  pi/tools/joystick.py. Tuning: pi/config/teleop.yaml, read at every `teleop_start`.
- `teleop_start` checks, in order: the arguments and teleop.yaml (`bad_config`), another page's session
  (`teleop_active`, unless `takeover`: that session ends with why `taken_over`), a behaviour running (`busy`: stop it
  first), not latched, no exercise, `REMOTE`, a fresh ToF frame, no other move (`busy`). The session then holds the
  motion lock and is the running behaviour (`status` `behavior` is `teleop`).
- Exclusive: while a session runs, `drive`, `turn`, `arc`, `go_to_tag`, `go_to_landmark`, `go_home`, `follow_path`,
  `scan_360`, `approach_object` and `find_ball` are refused with `teleop_active` before anything moves, whoever sends them (the MCP
  server, the voice path, robotctl). `stop`, `status`, `world_state`, `capture`, `speak` and the rest work as always.
- The page sends `teleop_stick` 10 to 20 times a second (joystick.py STICK_HZ). Only the owner's updates count; a
  centred stick (inside `dead_zone`) stops the car at once from the op itself (`release_stop`: BRAKE by default).
- A thread ticks every `tick_ms`: no update for `deadman_ms` stops the car (why `deadman`); none for `idle_end_s` ends
  the session (why `idle`). Moving, a VEL goes out when the command changes and at least every TELEOP_VEL_REPEAT_MS, each lasting
  `vel_ms`, so the ESP32 stops the car by itself if robotd stalls; the ESP32 watchdog stays as it is.
- The stick (robot/teleop.py): up within `drive_cone_deg` drives straight with the heading held on the gyro (sideways
  inside the cone only trims the held heading, at most `trim_lead_deg` ahead); sideways and the diagonals pivot on the
  spot (VEL +w / -w, creep to `pivot_max_mm_s`); pulled down within `back_cone_deg` past `back_push`: one
  `DRIVE -back_mm back_preset` per pull (a stop first when moving). Never a backward VEL: the ESP32's 150 mm cap is per
  command. Speeds: creep, slow or med, each capped by `--max-speed`; with steering the outer wheel stays under it.
  Each wheel's command changes at most `wheel_slew_mm_s2`; stops are never ramped.
- Armed: the car moves only after the stick was centred once in the session, and again after any stop but a release
  (a dead-man, Tier 0, STALL or TIMEOUT stop disarms). Tier 0, STALL and TIMEOUT EVTs of teleop's commands make the
  serial reader send STOP at once, as for every behaviour; the session goes on, disarmed.
- `stop` (the page's STOP button, the voice remote's hard stop, MCP `stop`) ends the session: why `stopped`,
  `stopped_by` its why. `teleop_end`, `idle`, `taken_over`, `latched`, `shutdown`, `link_error` and an internal error
  end it too. Every end sends STOP.
- A tag pose reset while driving moves the held heading with the frame, so it never swerves.
- Logs: robotd.log `behavior_start name=teleop`, `teleop_stop why=...` for every stop, `behavior_end name=teleop
  result=<why>`; controller.log `teleop event=start / tick / stop / arm / disarm / back / evt / speed / end`
  (docs/logging.md). While moving and for TELEOP_STOP_WATCH_MS after each stop robotd asks for an ST every
  TELEOP_STATUS_MS, so bridge.log has the stop.

### mapping: the recorder and the panorama (semantic stage 4, 2026-11-12)

- `mapping_start` opens a session folder `~/maps/<YYYYMMDD-HHMMSS>/` (robotd `--maps-dir`; `--runs-dir` no longer
  moves it, 2026-11-13) and runs a recorder thread
  until `mapping_finish` (or robotd stops: the files stay, session.json says `unfinished`, and
  `pi/tools/map_session.py build` makes the graph). It records the trail (a pose row per new ST at mapping.yaml
  `trail_hz`, asking STATUS itself when the newest ST is older than half a period), every tag sighting from the
  vision loop before the pose filter sees it, every POSE SET, driving frames at `frame_hz`, the Wi-Fi signal at
  `wifi_hz`. Files and fields: docs/house-graph.md. Independent of the teleop session: a STOP or a new Start driving
  does not end it.
- `teleop_panorama` (the page's Panorama here) runs in the teleop thread, so teleop's exclusive control covers it. The
  car stops if moving; once ST says it is still, the heading is read: anchored (robotd's pose source is not `none`),
  the six targets are the home-frame headings 0, 60...300; otherwise the start heading + 0, 60...300 and the place
  is marked `relative`. The nearest target first, then round the way of that first pivot. Each pivot is one
  `TURN <deg> <pivot_preset>` (ended on the gyro); after its EVT the car settles `settle_ms` (at least robotd
  CAPTURE_SETTLE_MS), then a frame taken after that and a fresh ST give the frame and the heading reached. Further than
  `retry_deg` off: one more small TURN (at most `max_retries`). The pose filter is held for the whole panorama (a POSE
  SET resets the gyro heading mid-TURN), and released at its end as after follow_path.
- Cancelled at once by any stick input off centre (STOP from the op itself), the `stop` op (which also ends the
  teleop session), Tier 0, STALL or TIMEOUT, no stick update for `link_lost_ms`, no EVT, no settled frame within
  `frame_wait_ms`, or `mapping_finish`. The car stops and the stick must be centred again before it drives. The place
  is kept only with all six frames; a cancelled one leaves nothing (its folder is removed, its number reused).
- Logs: robotd.log `panorama id= phase=start` and `phase=end result= kept= frames=`, `mapping_start session= kind=`,
  `mapping_finish session= kind= places= trail_mm= written= loop_mm=`, `mapping_unfinished`, `mapping_error`; controller.log
  `panorama event=start / plan / turn / evt / frame / end` (docs/logging.md).

## Error codes

| Code | Meaning |
|---|---|
| `bad_args` | missing, unexpected or out-of-range arguments (the detail says which) |
| `unknown_op` | not an op in the table |
| `unknown_landmark` | no landmark with that id |
| `no_target_in_view` | go_to_tag and legacy tag go_to_landmark: no fresh tag sighting; go_home may search first |
| `wrong_mode` | the ESP32 is not in `REMOTE` |
| `motion_latched` | (2026-12-06, was `not_safe_to_move`) motion is latched off: esp32_silent, watchdog, failsafe, ESP32 reset, serial lost. Restart robotd. The remote shows SAFETY STOP |
| `not_safe_to_move` | no fresh ToF, something too close, or no anchored pose where one is needed |
| `no_tag_found` | (2026-12-06) the car was picked up and set down, and the look round before go_home, go_to_landmark, find_ball or follow_path frame home found no tag in `look_round_steps` stops (pi/config/pose_filter.yaml). The remote shows NOT FOUND |
| `busy` | another move or the bench exercise is running |
| `path_blocked` | follow_path: the curve passes too close to something the ToF sees now; nothing moved |
| `rejected` | the ESP32 answered `REJ` (the reason is in the detail) |
| `link_error` | no serial link, or no reply / no EVT in time (STOP sent) |
| `not_available` | voice or required camera off; semantic navigation without a published house graph |
| `teleop_active` | the phone joystick drives: motion ops are refused, and another page's teleop ops too |
| `not_active` | `teleop_stick` / `teleop_end` with no joystick session running (the detail says how the last one ended) |
| `bad_config` | go_home.yaml, teleop.yaml or mapping.yaml has an unknown key or a bad value (the detail says which) |
| `not_mapping` | `teleop_panorama` or `mapping_finish` with no mapping session running |
| `robotd_down`, `robotd_timeout` | from the client: robotd is not running or did not answer |

### Semantic go_to_landmark (stage 7)

`landmarks` (MCP `list_landmarks`) returns navigable house-graph records with `id`, `label`,
`x_mm`, `y_mm`, `zone`, `zone_name`, `zone_source`, `conf`, `low_confidence` and `kind`, plus
the map.json landmark records (only tag ones are navigable there). `house_graph_version` identifies the semantic snapshot; `version` still
identifies map.json. map.json remains the source for tag landmarks.

`go_to_landmark landmark_id="couch in the family area"` accepts an id or name. Exact labels
win over word matches; ambiguous labels choose the nearest position, with id as a stable tie
breaker. It reports `picked_by` and speaks the chosen label and zone. Accepted contains edges
supply zones. High-confidence landmarks lacking such an edge infer their zone from the nearest
zoned place, reported as `zone_source: nearest_place`. Low-confidence landmarks require an
accepted zone. Exclusions and tuning live in pi/config/navigation.yaml, read at each request.
Large furniture, including a coffee table or couch marked movable by labeling, remains navigable;
portable, tiny and ceiling objects are excluded by configured label terms.

From 2026-11-19 (run 20261119-090000-demo: every trip went out toward tag 11 first, the mapping drive's first leg)
a trip is planned in stages (robot/navigation.py `plan`). Every position is a rear-axle point in the home frame and
every check is on the rear axle.

- Direct: where the car and its next goal share a zone (the nearest place's zone), a straight drive with go_home's
  reactive avoidance (ToF memory, the side kept round each obstacle, one back-up per obstacle (again after `back_again_mm` driven), pivot sweep checks,
  Tier 0 recovery), kept within navigation.yaml `direct_corridor_mm` either side of the straight line. Going round
  something it may leave that corridor only on the side kept, and only along a lane inside the ToF's view
  (go_home's `view_half_deg`), where the ToF has just seen it clear. A direct line that passes within the car's half
  width plus go_home's `side_margin_mm` of a high-confidence landmark (walls' things included) is driven on the trail
  instead.
- Trail: the recorded trail is kept `doorway_trail_mm` along it either side of each zone change (doorways, the kitchen
  entry) and end to end through `trail_zones` (the hallway). The trail route itself is as before: the nearest start
  projection, Dijkstra on the undirected trail, side-by-side joins (at most `side_join_mm` across, saving at least
  `side_join_saving_mm`, a zone in common, no high-confidence landmark in the hop's corridor).
- The final goal: on the straight line from where the last stage starts, `viewpoint_mm` (the camera lens's range,
  the range the ball ladder measures) from the landmark, so the car arrives already facing it. If that line passes a
  landmark, the goal turns round the landmark on the same circle (10 deg steps, up to 60 either way; `method:
  direct_turned_<deg>`). A final direct drive arrives anywhere within `arrival_mm` of that circle. Home (go_home's
  way back): on tag 10's normal at `home_viewpoint_mm`, facing it, as before (`method: home_normal`). A
  low-confidence landmark: its zone's nearest place. When the target sits in a trail zone, or the trail viewpoint
  lies within a doorway stretch, the last stage is the trail's own viewpoint as before.
- `direct: false` gives the trail route alone (the 2026-11-17 behaviour).

On v7 from the dock: piano, coffee table and the living-room couch are one direct drive each (the couch's viewpoint
turned 10 deg off the armchair); the family-area couch and the island go direct across the living room to the
hallway's trail, along the hallway, then direct inside the family and dining areas with the trail kept round each
zone change.

Trail legs. Each trail point is one follow_path leg after a facing pivot. The final viewpoint's leg puts the rear
axle on it (the front waypoint the wheel set's front point, `robot/wheels.py front_mm()`, beyond); any other point's leg puts the front tyres on the point
itself, which leaves the rear axle that much short and inside `pass_mm`, so a leg never ends past a bend. A point
other than the final one counts as passed with the rear axle within `pass_mm`. A leg the path check refuses
(`path_blocked`, logged as controller.log `event=refused` with the ToF columns and the blocking points), or that
stops on an obstacle or a Tier 0, goes to a recovery toward the point: the same reactive controller. A recovery
skips the point once the rear axle is within `skip_mm` of it and the straight line on to the next point is clear in
the ToF memory (logged `event=skip`): a bend blocked by something just beyond it is passed, not orbited. The next
leg then faces the next point and checks it with the live ToF.

Every reactive drive (direct or recovery) stops with `lost_route` when the rear axle gets further than
`lost_route_mm` to the side of its route (the straight line, or the trail round the point; before the route's start
and past its end only the distance across the line counts, navigation.sideways_dist; 2000 mm from 2026-11-23, when a
detour round the fireplace pillar stopped at 1258 mm), and with `no_progress` when it gets
no 150 mm nearer its goal for `recovery_timeout_s`; go_home's own stops (`dead_end`, `back_limit`, `no_tof`) end it
too. A drive to the final viewpoint also arrives when the rear axle goes by it within `viewpoint_pass_mm` with the
point behind the axle (navigation.passed, controller.log `event=passed`): set B cannot turn onto a point met a little
to the side (2026-11-23 island: 103 mm abeam, then on for a metre and a dead_end). The controller's obstacle memory and back-up budget carry across one behaviour; the side kept starts afresh
with each drive. Kitchen places and the island set a slow-speed region; open stretches use med, always capped by
--max-speed.

A pose anchored at home or by a home-tag sighting is required. Live anchors remain off. The pose filter is held for
the whole operation. One motion owner persists across every stage, leg and reactive drive, so STOP or teleop takeover
cancels the whole operation. Every navigation pivot (each leg's, each direct drive's facing pivot and the final turn
to the landmark) is a gyro TURN at `pivot_preset` (creep from 2026-11-17); the reactive controller pivots at go_home's
`spin_preset`. A facing pivot never starts into Tier 0: with the ToF (left, centre, right: all 8 columns) under the
ESP32's Tier 0 threshold for a TURN at that preset (`gohome.pivot_tier0_mm`, from 2026-12-07: the firmware's formula at
the measured forward wheel's start overshoot, wheels.yaml `pivot_overshoot_mm_s`; set C creep 238) plus go_home's
`spin_tof_margin_mm`, or under the wheel set's pivot clearance (robotd `turn_clear_mm()`,
set B 159, set C 117), the car first backs up enough in one go (`gohome.pivot_back_mm`: what is missing + 30 + the
slide fw 2.4.6 brakes a backward DRIVE early for, set C only, none from 2.4.7; one DRIVE backward within the ESP32's
cap), as it must when it starts docked at home (the ToF reads about 125 mm there). A back-up that came up short gets one more (go_home's `PRE_BACKS_MAX`, two in a row) before
`pivot_blocked`; find_ball's pivots do the same. A facing pivot that starts near something (the ToF under go_home's
`near_pivot_tof_mm`, as leaving a dock) takes the long way round toward the side whose columns read farther (l against r
by `near_pivot_side_mm`), when that is at most 270 deg and `near_pivot_extra_deg` more and its sweep is clear
(controller.log `event=pivot_far_side` deg, alt, l, r, taken, blk).
A residual leg shorter than follow_path's minimum is extended along its heading by at most the difference between
that minimum and the arrival tolerance, still subject to clearance checks.

The result adds (2026-11-19) `stages` [{kind, final, method, zone, why, legs}], `trail_route_mm` (the trail-only
route, null when none was needed), `skipped_points`; `pivots` and `pivot_deg` now count every pivot (facing, the
reactive controller's and the final); `legs` carries each reactive drive as `mode` direct or recovery with its
`why`, `distance_driven_mm`, `tier0`, `max_speed_mm_s` and go_home's counters. robotd writes the plan and outcome as
one `route/1` record in planner.jsonl (docs/logging.md).

Result: `arrived`, `why`, `landmark` (the picked record), `picked_by`, `viewpoint`
(`x_mm`, `y_mm` of the rear axle, `reference: rear_axle`, `method`, `landmark_distance_mm` the planned lens
range, `axle_distance_mm`, `requested_distance_mm` the lens range asked for, `beyond_requested` true when the
trail cannot reach it), `legs` (follow_path and recovery results),
`distance_driven_mm` (odometry, not planned length), `end_pose` (rear axle x/y/heading),
`end_lens_distance_mm` (lens to landmark at the end pose),
`bearing_error_deg`, `elapsed_ms`, `graph_version`, `route_mm`, `join_mm`, `side_joins` (the hops
taken: `from`, `to`, `mm`), `pivots` and `pivot_deg` (every pivot, from 2026-11-19),
`face_backups`, `max_speed_mm_s` (the fastest leg), `tier0` (Tier 0 stops in legs and recoveries),
`planned_tyre_gap_mm` (the planned lens range less the lens's setback behind the front tyres: the floor sheet's
one tape, front tyres to the landmark's nearest face), `frame` (a settled camera frame in the run folder's images/,
as `capture` saves it, taken at the end; `frame_error` when there was none; not for go_home_trail), and
`stopped_by` on cancellation. Unknown or excluded names
return `unknown_landmark` before motion. Teleop refuses the op with `teleop_active`. No semantic
navigation request starts scan_360 or approach_object. Use `find_ball` for Stage 8.

go_home trail return (2026-11-17, navigation.yaml `home_trail`): the reactive go_home has no map and
cannot find home from another room. When a house graph is published, the pose is anchored, the home
tag is not in view, and either the car's nearest place is in no zone of the place nearest the home
tag or the car is more than `home_direct_max_deg` off the tag's normal (further round, the dock
final's ToF meets the wall too obliquely to confirm it: the coffee-table viewpoint is 54 deg round,
and the sim ended there with `no_face`), go_home first runs this same navigation toward the home tag (behaviour `go_home_trail`, target
`home`, `viewpoint_mm` = `home_viewpoint_mm`), ending on the trail facing tag 10, then the reactive
go_home as before. Its result is the go_home result with `trail` (the go_home_trail result). A
trail return that ends other than arrived, `bearing_error` or `viewpoint_error` ends go_home with
its why. A route the planner refuses (`bad_args`, for example too far from the trail) is logged as
`go_home_trail_skipped` and the reactive go_home runs alone.



### Landmark faces: the island's doors (2026-12-07)

A landmark's centre is not a place to stand (docs/LESSONS.md). A landmark listed in navigation.yaml `landmark_faces`
(matched by its reviewed label, never its id: ids change when the graph is rebuilt) ends at a tagged face instead:
`{landmark: island, tag: 13, offset_mm: -270, gap_mm: 200, approach_mm: 1000}`.

- Geometry (`navigation.face_points`): the tag's pose from map.json (tag_set; never the house graph's learned
  pose), heading out of the face. The face point F is `offset_mm` along the face from the tag's centre, negative to
  the left as seen by the car facing the tag (the island's door midline, 270 mm left of tag 13; in the test house, pi/fixtures/house_graph.json, with tag 13 at
  3300, 10100 facing 0: F (3300, 9830)).
  V, the planner's viewpoint, is the rear axle `approach_mm` (lens range) + 170 out on the normal, facing the face:
  (4470, 9830), heading -180.
- Plan: as any landmark, with V as the final goal (`method: face`) and V's zone as the target zone (the dining area
  for the island). The landmark stays an obstacle landmark like any other. A trip that would end on the trail gets a
  last direct stage to V. `viewpoint_mm` is ignored (the face's `approach_mm`).
- Final (robotd `_face_final`): at V the car faces F (back-ups first, as anywhere) and waits `face_tag_wait_s` for the
  tag; not seen, it looks `face_look_deg` left, then right, and stops with `face_tag_not_seen`. With the tag seen,
  the face frame's heading comes from a still window (`k_src: tag`; fewer than 3 sightings: the map's tag heading,
  `map`), the car's place from the tag's distance and bearing with the gyro's heading. Then one pivot and a straight
  DRIVE at `near_preset` (Tier 0 active) onto F's line with the lens `face_settle_mm` from the face, a still
  re-measure there, one sidestep (pivot, DRIVE `face_sidestep_mm`, the tag again) when the rear axle is more than
  `face_lateral_mm` off the line, a pivot to square when more than `face_square_deg` off. Pivots and DRIVEs, not a
  steered VEL line: driving forward the body turns only part of a commanded turn (robot/facedock.py). The finish is
  go_to_tag's on a wall: the ToF must see the face where the tag says (`no_face` / `blocked` otherwise), then DOCK ON
  + UNTIL at creep, ending on the ToF at `gap_mm` + the ToF setback. The tag leaves the picture before the end (at
  200 mm the lens is about 240 mm from the doors, the tag 270 to the side and 184 above it): the finish is blind on
  the gyro's heading hold.
- Result: `face` {`tag`, `gap_mm` (the ToF after the stop, front tyres to the face), `lateral_mm` (the rear axle
  from F's line at the tag's last sighting, + to the right seen facing the face), `tag_lost_at_mm` (the lens's range
  to the face then), `F`, `V`, `k_deg`, `k_src`, `lateral_at_v_mm`, `settle_lateral_mm`, `sidestep_lateral_mm` when
  one ran, `square_deg`, `dock` (the UNTIL's EVT)}. `bearing_error_deg` is how far off square to the face;
  `planned_tyre_gap_mm` is `gap_mm`. New whys: `face_tag_not_seen`, `no_face`, `blocked`. controller.log
  `event=face_seen`, `face_leg`, `face_settle`, `face_sidestep`, `face_dock`, `face_result`, `face_look`,
  `face_end`.
- Refused before anything moves (`not_available`): the face's tag has no measured pose, or the camera is off.
- Tag 13 stays an anchor: pose correction as before; go_to_tag and go_home still refuse it. find_ball by the island
  keeps the old viewpoint (no face final there yet).
- go_home from the face: the first pivot backs up first when the ToF is under its threshold (as docked) or when the
  pivot's sweep is blocked both ways (`event=back back_why=pivot_sweep`, go_home's `back_mm`, within
  `PRE_BACKS_MAX`), then the planner's way home.

### Find a ball by a landmark (Stage 8)

`find_ball landmark="console table"` uses the Stage 7 viewing point; a reviewed destination-only
landmark (`role: destination`, docs/house-graph.md) is refused before anything moves (`bad_args`,
"a destination only"), and a name such as "couch" picks among hiding spots only. On the way there
(2026-11-23) robotd watches every YOLO frame: with the car in the landmark's zone or within
`find_ball.watch_radius_mm` of it, a steady ball (`watch_frames` frames within
`watch_window_s`, each at least `watch_conf` and, with a range, within `detect_range_mm`)
stops the drive (controller.log `find_ball event=watch`, the result's `diverted: true` and
`watch`), and the search starts there with a look ahead (`watch`); when that look sees the
ball the side looks are left out. From 2026-11-22 it
takes every search look before choosing: ahead, left and right (`find_ball.look_deg`,
at creep), each `find_ball.look_s` long counting every frame from the end of the pivot
(its settle included). Each look keeps its best ball (most frames, then most confident;
two balls in view are told apart by their floor positions). If none saw a ball and the
arrival lens range exceeds `find_ball.detect_range_mm`, it returns to the arrival
heading, creeps once (the ToF stops the creep at the detection range or sooner; the
mapped range limits the travel) and looks again (`ahead_after_creep`). Then it pivots
to face the best sighting (about the rear axle, at its floor position when it had a
range) and looks there (`facing`, ending at the first sighting near the axis). An
exhausted search returns `not_found`.

Before the approach (2026-11-23) the line to the ball must be clear: a fresh GRID, and
any ToF hit (each column taken at the edge of its 7.5 deg zone nearest the line) within
the car's half width plus go_home's side margin of the line to the ball and more than
`find_ball.line_block_tol_mm` nearer than it blocks it (findball.line_blocker,
controller.log `event=line_blocked`). Blocked with the ball further than
`reposition_gap_mm`: a reactive drive (go_home's avoidance) with the ball's floor
position as its goal, ending `reposition_gap_mm` from it, then a pivot to face the ball
and a look (`after_reposition`), and the check again; at most `reposition_max` times,
then the approach as before (`event=line_go`; Tier 0 is the backstop). The result has
`line` (the last check: `blocked`, `gap_mm`, `hit`) and `repositions` (each drive's
`why`, `distance_driven_mm`, `tier0`). The fireplace on 2026-11-23: the ToF read 731 and
673 mm on the line to a ball 1712 mm out (the stone pillar's corner); the straight
approach met Tier 0 twice.

The approach is approach_object's, with the ball's track: its floor position in the
odometry frame from every sighting with a range. A sighting without a range (not
level, or the bottom out of view with no size range) still steers, the gap by dead
reckoning (`norange=1` on the tick). The measuring point waits up to
`APPROACH_MEASURE_MAX_S` for three frames with the ball (YOLO dropped the yellow ball
at 40 cm in most frames on 2026-11-22), follows the ball it drove to (two balls: the
one nearest the bearing it was followed on), and with the ball seen but no frame with
a range takes the gap from the track (`measured.gap_src: track`) for the blind final on
the encoders. Not seen at all there: `lost`. A lost approach faces the ball's last
position and looks once (`last_bearing`); seeing it there resumes the approach once
(`resumed`), else `lost`. STOP cancels the current phase and prevents further motion.
Teleop refuses the operation before it starts.

Level check (2026-11-21): a ball's camera range is trusted only while the car sits
level on one surface. robot/vision.py fuse compares the ground-plane range with the
range from the ball's angular size (`find_ball.ball_diameter_mm`); outside
`find_ball.level_ratio` the detection has no range (`level: false` in
detections.jsonl, neither the ground plane nor the ToF). A look that saw the ball
not level gets `level: false`; find_ball then drives `find_ball.level_creep_mm`
straight on at creep (`level_creep_mm` in the result) and looks once more
(`after_level_creep`). Still not level: `why: "not_level"`, nothing docks and no
sighting is written.

`found` means a ball was detected. `why: "docked"` means the estimated pre-celebration
`dock_gap_mm` met the target; the celebration never changes it (a wiggle cut short, by
EVT TIMEOUT on a rug or by STOP, is only in `celebration`). `looks` lists positions
checked and whether each saw the ball (search looks add `frames`, `conf`, `world_deg`);
`best_look` is the one chosen, `approach` the approach's `why`, `detail`, `measured`
(with `gap_src`) and `phases`. `pivots` lists commanded and measured angles from search through
celebration, with `pivot_count` and `total_pivot_deg` (sum of absolute measured
angles). An interrupted pivot may lack telemetry and is then omitted from the
degree total. `creep_mm` is the search creep distance and `elapsed_ms` covers the
entire request, including navigation.

After docking, robotd appends the home-frame sighting (`sighting_written`) and
celebrates: a wiggle of `find_ball.wiggle_deg` each way about the docking heading,
at creep, with the found tune (about 5 s, rising and bright, ending on a held chord,
synthesised by voice.py: `voice.TUNE`) and then "Found it!" when the voice is on.
Before the wiggle (2026-11-23, a tyre touched the room divider) robotd checks the sweep
both ways against a fresh ToF look and the map's kept landmarks beside the car (within
`wiggle_landmark_mm` of the rear axle, no further ahead than the front tyres), keeping
`wiggle_margin_mm`: not clear, half the angle, then `wiggle_min_deg`, else no wiggle
(`wiggle_deg` in the result; `celebration`: `wiggle`, `wiggle_small`, `no_room`, or why
it stopped; controller.log `event=wiggle_small` / `wiggle_skipped`). There is no spin. Every find_ball pivot, the search looks,
the approach's turn toward the ball and the wiggle, is at navigation.yaml
`pivot_preset` (creep), with the same back-up first when the ToF is too near.
During quiet hours playback uses the lower of the current mixer level and the
quiet-hours cap (voice.py).

## Picked up and set down (2026-12-06)

robotd watches for the car being lifted while nothing drives it (robot/liftwatch.py, thresholds `lift_*` and
`set_down_*` in pi/config/pose_filter.yaml): `picked_up`, then `set_down` once it is still again, and at the set_down it
unanchors the pose as after an ESP32 reset. `status` and the world state then show `heading: unknown` with
`moved: true` and a note. The first of `go_home`, `go_to_landmark`, `find_ball` and `follow_path` frame `home` after
that looks round before anything else (behaviour `look_round`): a still window where the car stands, then a pivot of
`look_round_step_deg` (TURN at `look_round_preset`, a back-up first when the ToF is under the pivot's Tier 0 threshold
+ `spin_tof_margin_mm` or the pivot clearance, the larger; near something, the whole look turns toward the side whose
columns read farther, controller.log `look_round event=side`) and
another window, `look_round_steps` stops in all, each up to `look_round_wait_s`. Anchored: the request goes on, and
go_home's result carries `look_round` {anchored, why, stops, turned_deg, backs, src, elapsed_ms}. None: `no_tag_found`.
`turn`, `drive`, `arc`, `scan_360`, `approach_object`, `go_to_tag` and follow_path frame `car` never look round. Any
anchor (a tag in view while standing, `pose_home`, a dock) ends the need.
