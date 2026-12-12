# House graph, v1

Status: new (2026-11-12, semantic stage 4, the mapping drive). Schema name `house-graph/1`. The map's data model for
the semantic stages: places with panoramas, the trail between them, the tags, and (from later stages) zones,
landmarks and ball sightings. `map.json` stays as it is (docs/world-state.md): an anchor position learned here
reaches it only through robotd's `tag_set`. Code: `pi/robot/housegraph.py` (schema, builder, anchor estimate, loop
closure, store), `pi/robot/mapping.py` (the recorder and its session folder), `pi/robot/mapimage.py` (map.png).
Tuning: `pi/config/mapping.yaml`; pass marks: `pi/config/exit_criteria.yaml` `s4_mapping`.

2026-11-13 (semantic stage 5): session kinds (full map, anchor pass, check drive), the confirm before a full map
replaces the graph's places, the offline drift correction (`pi/robot/posegraph.py` the solver, `pi/robot/mapcorrect.py`
the sessions, validation and graph update; `pi/tools/map_session.py correct`) and its fields in the graph (`pose_raw`,
`correction`, `anchor_sessions`, the anchors' 1-sigma). Pass marks for the correction's anchors and the validation
drive: `exit_criteria.yaml` `s5_validation`. All additions: still house-graph/1.

Stage 4 fills `places`, trail `edges` and `tags`. The other lists are defined now and stay empty until their stage:
`zones` and `landmarks` (stage 6, from a VLM labelling the panoramas), `ball_sightings` (stage 8). Stage 12 reads the
places' panoramas for visual place recognition. Nothing here depends on a model.

## Frame and units

The home frame of docs/world-state.md: the home tag (printed 10 with `--tags test`) is the origin, x out of its wall,
y to the left for someone standing at the tag looking out, headings in degrees counter-clockwise from x, wrapped to
-180..180. Millimetres, Pi milliseconds (`t`, the run's clock) and ISO times (`time`). A place whose heading was not
anchored when it was taken is in the odometry frame of that run and says so (`frame: relative`).

## Files

- `~/robot_state/house_graph.json`: the current graph. Written like map.json: a temp file, then a rename, `version` +
  1 on every write; a file whose `schema` is not `house-graph/1` is refused. A graph from another session that already
  holds zones, landmarks or ball sightings is first copied to `house_graph.v<version>.json` beside it (it points at
  that session's places).
- `~/maps/<YYYYMMDD-HHMMSS>/`: one mapping session (Start mapping to Finish mapping), its own copy of the graph, and
  everything the graph was built from, so it can be built again (`pi/tools/map_session.py build`). Until 2026-11-13
  robotd under demo_up wrote sessions to `~/runs/maps/` (its `--runs-dir` moved them too); every tool finds a session
  by id or folder in `~/maps` first, then there (`mapping.find_session`). Nothing is moved.

| File | Contents |
|---|---|
| `session.json` | `schema` mapping-session/1, `id`, `run_id`, `run_dir`, `home_tag` (printed id), `kind` (`map`, `anchors` or `check`; absent before stage 5 means `map`), `base` (anchors and check: the house graph's session at Start), `started`, `finished`, `t_start`, `t_end`, `config` (mapping.yaml as used), `counts`, `report` (the Finish report, below); `unfinished` when robotd stopped first |
| `trail.jsonl` | `{"k": "pose", t, x, y, h, src, anchor, vl, vr, fixed}` at `trail_hz`: src `gyro` or `encoder` (the ESP32's heading source), anchor robotd's pose source (`none`, `tag0`, `home_spot`, `tag11`...), `fixed: 1` when a tag correction landed since the previous row. `{"k": "fix", t, src, why, home, before, after}` for every POSE SET (robotd `pose_reset`) |
| `sightings.jsonl` | every tag sighting: `t`, `id` (printed), `map_id`, `role`, `dist` (camera to tag, horizontal), `brg` (CCW positive), `tag_h`, `tpose` [x, y, theta] (the car in the tag's floor frame, robot/tags.py), `pose` (the car at the frame's time from the ST lines, null when none within 300 ms), `anchor`, `home_fix_ms` and `home_fix_mm` (time and trail length since the last home-tag fix; null before one) |
| `wifi.jsonl` | at `wifi_hz`: `t`, `dbm`, `quality` (/proc/net/wireless), `pose`, `rtt_ms` (the joystick page's newest round trip), `stick_age_ms` |
| `frames.jsonl`, `frames/` | driving frames at `frame_hz`, full 640x360: `t`, `file`, `pose`, `moving`. Not labelled (stage 12, debugging) |
| `places.jsonl`, `panoramas/<id>/` | one line per complete panorama (the place record below); `h0.jpg`...`h5.jpg` and thumbnails `t0.jpg`...`t5.jpg` |
| `detections.jsonl` | the run's YOLO detections (detections/1 rows with objects, docs/logging.md) in the session's time span, copied at Finish |
| `house_graph.json`, `map.png` | the graph built at Finish, and the map image (below) |
| `correction/` | the drift correction (below), written by `map_session.py correct` and by the Finish of an anchor pass: `correction.json`, `trail_corrected.jsonl` ({t, x, y, h} per recorded pose row), `trail_corrected_<id>.jsonl` per anchor pass, `places_corrected.jsonl`, `residuals.jsonl`, `map_corrected.png`. The recorded files are never changed |

## Session kinds (stage 5)

The joystick page's chooser beside Start mapping, robotd `mapping_start kind=` (docs/control.md). All three record
the same files.

| Kind | Page | At Finish |
|---|---|---|
| `map` | Full map | builds the graph from the session. When `house_graph.json` already holds another session's places, the page asks first: OK replaces them (`replace_places`), Cancel keeps the graph as it is (the session stays on disk, `graph_written` false; `map_session.py build --state-dir` can still apply it later). Anchors within `s4_mapping` are written only when the graph is |
| `anchors` | Anchor pass | extra tag passes for the graph's session (its `base`): the drift correction of that session with every anchor pass recorded against it, this one included. The graph's places stay; their poses, the trail edges and the anchors are corrected (version + 1); each anchor within `s5_validation` is written with `tag_set` (`write_tags` default `all`: an anchor pass is there to improve them). Needs a graph with places |
| `check` | Check drive | a report only (loop closure, repeat passes, the anchors' visits; `check_s5_validation.py` judges it). Nothing written |

## The graph

```json
{"schema": "house-graph/1", "version": 3, "updated": "2026-11-13T10:42:05+00:00", "frame": "home_tag",
 "session": "20261113-090100",
 "zones": [], "places": [...], "landmarks": [], "tags": [...], "ball_sightings": [], "edges": [...],
 "loop_closure": {...}, "trail": {"rows": 9120, "length_mm": 61230, "max_gap_ms": 240}}
```

### zone (stage 6)

`{id, name, places: [place ids], source, parent?}`: a named area from VLM votes or human review.
`parent`, when present, is another zone ID. Zones remain a flat list; parent does not add contains edges
or inherited place membership. The `zones` list in `pi/config/labeling.yaml` defines accepted names and
optional parent names independently of the VLM vocabulary. Dining area has family area as its parent.
Unknown parents and parent cycles are rejected.

### place (stage 4)

A panorama spot.

| Field | Meaning |
|---|---|
| `id` | `p01`, `p02`... in the session (cancelled panoramas use no number) |
| `session` | the session id |
| `t`, `t_end`, `time` | Pi ms when the car stood still before the first pivot, when the place was kept; ISO time |
| `pose` | [x, y, h] at capture (the start of the panorama, the car still) |
| `frame` | `home` (heading anchored: the targets are home-frame headings 0, 60...300) or `relative` (not anchored: the targets are the start heading + 0, 60...300, and the pose is the run's odometry frame) |
| `heading_base` | 0 for home, the start heading for relative |
| `quality` | `anchored`, `pose_src` (robotd's), `heading_src` (gyro or encoder), `home_fix_ms`, `home_fix_mm` (time and trail since the last home-tag fix: the dead reckoning's age) |
| `frames` | six, in the order taken: `k`, `file`, `target_deg`, `heading_deg` (the gyro heading reached, after settling), `err_deg`, `pose`, `t` (the frame's time), `st_t`, `retries`, `tags` [{id, dist_mm, bearing_deg}] in view, `tof` {l, c, r} |
| `tags_seen` | the union of the frames' tags |
| `tof` | the ToF summary per heading: [{heading_deg, l, c, r}] |
| `max_err_deg`, `elapsed_ms` | the worst heading error; how long it took |

### landmark (stage 6)

`{id, label, kind: fixed | movable, x_mm, y_mm, seen_from: [place ids], source, conf}`. A fixed landmark (a piano, a
couch) helps localise; a movable one (a chair, a ball) is only where it was last seen.

Landmark review (2026-11-23, `pi/tools/landmark_review.py`, `robot/landmarkreview.py`): Prasad's decisions live in
the session's `~/maps/<session>/landmark_review.json` (`landmark_review/1`: `decisions` per landmark id, `action`
keep, rename (`label`), merge (`into`) or exclude). A graph published from it has a top-level `review` record
(`file`, `time`, `graph_version`, `counts`) and, per landmark, `review`: keep, rename, merged or exclude (absent:
undecided). Nothing recorded is deleted: a rename keeps the VLM's label in `recorded_label`; a merged landmark keeps
its position with `merged_into`, and the target is re-triangulated from every member's panorama rays (stage 6's
`labeling.triangulate`; the best consistent group of rays when they do not all agree; the inverse-variance mean when
no group triangulates), with `merge_fit` (method, rays used of rays), `position_before_merge`, `merged_from`, the
members' `seen_from` and best `conf`, and the target's own values kept in `recorded`. A merge triangulated within
exit_criteria `s6_labels.landmark_uncertainty_mm` is no longer low-confidence (Prasad confirmed it). Sightings
(2026-11-23, evening): the review file's `sightings` (`"<landmark id>/<source_frames index>": {"action": "drop"}` or
`{"action": "move", "to": <landmark id>}`) and `new_landmarks` (`r001`...: a landmark made from moved sightings,
`source: review`, kept) re-assign single panorama sightings; every landmark whose sightings changed is
re-triangulated from what it has now (`review_sightings`, `merge_fit`; when no group of all its rays triangulates, the
largest subset that does, `triangulated_subset`), its recorded `source_frames` untouched. The page flags kept
landmarks for checking (landmark_review.yaml): a sighting from a place in another zone more than `far_sighting_mm`
away, a ray more than `ray_disagree_mm` off the position, the position behind a camera, or rays that do not
triangulate together. A decision may
also carry `role: destination` (go_to_landmark yes, find_ball no: a ball cannot be reached there; the landmark's
`role`) and `zone` (a zone id override; the recorded one in `recorded_zone`). In a reviewed graph navigation (go_to_landmark, find_ball,
the wiggle's clearance) uses only kept and renamed landmarks as targets; the direct-line landmark check leaves out
only the excluded and merged ones (an undecided landmark may still be in the way). A rebuild always starts
from the recorded labels, so the review file alone decides. Publishing needs robotd down and backs the state folder up
to `~/robot_state_backups/<YYYYMMDD-HHMM>-before-landmark-review` first.

### tag (stage 4)

| Field | Meaning |
|---|---|
| `id`, `role` | printed id; `home` or `anchor` |
| `x_mm`, `y_mm`, `heading_deg` | the floor point under the tag's centre and its face's heading (the direction it looks out). The home tag: 0, 0, 0 |
| `learned` | `origin` (the home tag), `mapping_drive` (estimated and written to map.json with tag_set), `estimate_not_written` (estimated, not written: `why`), `unseen` |
| `spread_mm`, `heading_spread_deg`, `se_mm`, `n`, `n_heading`, `sightings` | the estimate's spread (below), its standard error, the sightings used, all sightings |
| `ok`, `why` | whether it passed the limits, and why not |
| `map` | map.json's entry for it at Finish (x_mm, y_mm, heading_deg, source) |
| `check` | the home tag only: its own estimate by the same method, a check of the whole chain (it should come out near 0, 0, 0) |

Landmark faces (2026-12-07, docs/control.md): a landmark named in navigation.yaml `landmark_faces` is reached at a
tagged face, not at its own position; the landmark is still matched by its reviewed `label` and still an obstacle.
The face's geometry uses the tag's pose from map.json (tag_set), never the estimate here: tag 13's learned pose in
the published graph (`ok: false`, visits 192 mm apart) was about 490 mm behind its measured face, which would put the face 175 mm from the island's centre. An anchor pass should fix it.

### ball sighting (stage 8)

`{t, time, x_mm, y_mm, conf, nearest_landmark, place}`.
After a successful `find_ball` dock, robotd projects the last ranged detection
using the pose at the camera frame time. `t` is that frame's Pi time in ms,
`time` is the recording time, and the landmark and place fields hold the nearest
IDs in the live graph. The graph store appends the sighting atomically and
advances the version. Sightings use an anchored pose and the same mapping
session used to navigate.

### edges

| kind | Fields | Stage |
|---|---|---|
| `trail` | `from`, `to` (place ids, in capture order), `length_mm` (driven, along the trail rows), `duration_s`, `polyline` [[x, y]...] (a point every `edge_step_mm`, and the last) | 4 |
| `sees` | `from` (place), `to` (landmark), `bearing_deg`, `dist_mm` | 6 |
| `contains` | `from` (zone), `to` (place or landmark) | 6 |

Trail lengths include tag corrections that landed while driving (each at most robot/posefilter.py CAP_MM).

## Anchor positions

At Finish each anchor's floor position and face heading are estimated from its sightings (housegraph.estimate_tag):

1. Each sighting gives one estimate. Position: the camera's place (the car's pose at the frame's time, plus the lens
   `CAMERA_AHEAD_MM` along the heading), then `dist` along `heading + brg`. This is robot/posefilter.py's `estimate`
   turned round: it uses the car's heading (the gyro) and the tag's distance and bearing, which read well, and not the
   tag's own angle, which swings by several degrees a frame. Face heading: the car's heading less its angle in the tag's
   frame (`h - tpose.theta`, robot/worldmap.py car_pose_from_tag turned round).
2. Only sightings taken while the heading was anchored on the home tag (`need_anchored`) and within `max_dist_mm`.
3. Weight `1 / sigma^2`, with `sigma^2 = sigma0_mm^2 + (tag_err_frac x dist)^2 + (drift_frac x home_fix_mm)^2 +
   (drift_mm_s x home_fix_ms / 1000)^2`: a sighting near the tag and soon after a tag-10 fix counts most. Near the tag
   the reading is good; soon after a fix the dead reckoning has had little time and distance to drift.
4. Position: the weighted mean; then each sighting further than `outlier_k` x the median distance from it (and over
   `outlier_min_mm`) is dropped, and the mean taken again.
5. Face heading: the weighted circular mean over the kept sightings within `heading_max_dist_mm` only (the tag's angle
   is trusted only within about 2 m for these 163 mm tags, as the pose filter's anchor window), with the same outlier
   step (at least 5 degrees).
6. Spread: the weighted standard deviation of the kept estimates around the result, in mm (position) and degrees
   (heading). `se_mm` is the model's standard error of the mean, for information.

The estimate passes when, in exit_criteria.yaml s4_mapping: `spread_mm` at most `anchor_spread_mm`,
`heading_spread_deg` at most `anchor_heading_spread_deg`, at least `anchor_min_sightings` sightings and
`anchor_min_heading_sightings` within the heading range. A passing anchor is written with robotd's `tag_set` when
`mapping_finish write_tags` allows it: `unset` (the default: only an anchor map.json has no position for, so a taped
position is never replaced by surprise), `all`, `none`. One that fails is reported with its numbers and why, and
nothing is written. From the moment it is written the anchor corrects the pose (docs/control.md, anchor tags).

How to give an anchor good sightings: drive straight at it, head-on, from about 2.5 m to 1 m, soon after the car has
seen tag 10 (docs/mapping_drive_test_sheet.md).

## Loop closure

The drive starts and ends in front of tag 10. At Finish (housegraph.loop_closure):

1. The tag-10 sightings are split into visits wherever `visit_gap_s` passes without one. The loop needs at least two
   visits with at least `loop_min_mm` of trail between the end of the first and the start of the last.
2. From the last visit, the first `loop_n` sightings within `loop_max_dist_mm` (with a pose).
3. For each: the truth is the car's pose in tag 10's frame (`tpose`, which is the home frame), the dead reckoning is
   the recorded `pose`. Their difference, plus every tag correction applied between the first of these sightings and
   this one (from the fix rows), is the dead reckoning's error at the return. The pose filter starts correcting at
   once, so the corrections are added back.
4. The median of those, as `dx_mm`, `dy_mm`, `dist_mm`, `dh_deg` (truth minus dead reckoning), with `loop_mm` and
   `loop_s` (trail and time between the visits), `n`, `nearest_mm`.

Reported, never judged: it is stage 5's input. Not reported (with `why`) when tag 10 was seen in one visit only, the
loop was shorter than `loop_min_mm`, or no sighting on the return was near enough.

## Drift correction (stage 5)

`map_session.py correct <session>` (and robotd at the Finish of an anchor pass) solves a small pose graph
(robot/posegraph.py, numpy only: robotd's Python has no scipy) over the session and every anchor pass recorded against
it:

- Nodes: keyframes along each trail (every `pg_kf_step_mm` driven, every `pg_kf_turn_deg` turned, where a pivot starts
  and ends, at every place), each anchor's pose (x, y, facing), and with `pg_cam_yaw` one camera yaw. The home tag is
  fixed at the origin facing +x: it defines the frame.
- Odometry edges between consecutive keyframes of one trail: the raw dead reckoning, the recorded trail with every
  POSE SET (fix row) taken back out. Sigma along `pg_along_frac` and across `pg_lat_frac` of the distance; heading
  `pg_deg_per_m` a metre, `pg_turn_frac` of the rotation (pivots and panoramas), `pg_deg_per_min` a minute.
- Sighting edges, every tag sighting at its frame time: distance (sigma `pg_dist_frac` and `pg_dist_mm`) and bearing
  (`pg_brg_deg`) at any range, from the lens `CAMERA_AHEAD_MM` ahead of the pose point; the tag's own angle (`tpose`
  theta, sigma `pg_theta_deg_per_m` a metre) only within robot/posefilter.py `anchor_max_mm` for the tag's size, where
  the pose filter trusts it. Sightings of one tag from one keyframe count at most `pg_group_cap` times between them (ten
  a second from a car standing still are one view).
- Robust: Cauchy weights at scale `pg_cauchy` sigmas, redone every step. On 20261113-090000 the tag's own angle was off
  by 5 to 10 degrees for whole visits (tag 10 at 276 s, 13 at 464 s, 12 at 404 s) while the bearings agreed within
  0.4: the weights keep such visits out.
- Solved by Levenberg-Marquardt. The keyframe block of the normal equations is block-tridiagonal, so it is eliminated
  in linear time and the few anchor variables solved on the Schur complement (1.5 s for the 43 m session, both solves).
  Each anchor's 1-sigma is from the inverse of that complement, scaled up when the residuals' chi-square per degree of
  freedom is over 1 (never down). An anchor no sighting within its trusted range saw has no measured facing (its
  facing is only a loose prior, `pg_face_prior_deg`, toward where it was seen from) and never passes.
- The corrected trail: each recorded row's raw offset from the keyframes either side, put on their corrected poses and
  blended by distance. Places take the corrected pose at their time (`pose_raw` keeps the recorded one).

An anchor from the correction passes (exit_criteria.yaml `s5_validation`) with at least `anchor_min_sightings`
sightings, `anchor_min_heading_sightings` within its trusted range, a position 1-sigma at most `anchor_sd_mm` plus
`anchor_sd_per_m_mm` a metre from the home tag, a facing 1-sigma at most `anchor_heading_sd_deg`, and its visits
agreeing within `anchor_visits_agree_mm`. Why not stage 4's spread: the raw spread mixes the trail's drift between
visits with the sightings' noise, so a tag seen going out and coming back failed however well each visit saw it.

## Validation (stage 5)

Printed by `map_session.py correct`, kept in `correction/correction.json` `validation`, before (the recorded trail,
robotd's pose) and after (corrected):

- Loop closure at the home tag (the measure of Loop closure, below). After: the same measure with the last visit's
  home-tag sightings left out of the solve (`after_held_out`), so it says how far the corrected trail is from the tag
  when it comes back rather than how well it fits it; `after_fit` with them in.
- Repeat passes: trail points at least `overlap_gap_s` apart in time, driving parallel or opposite (within 25 deg),
  within `overlap_mm`: the distance from each point of the earlier pass to the later pass (median, p90, max, metres of
  trail). The pairs are found on the recorded trail and measured on both (the later pass searched 15 s either side, as
  a corrected pass slides along); `after_own_pairs` uses the corrected trail's own pairs.
- Each anchor's visits: its position from each visit's sightings alone (median), before and after; the largest
  distance between two visits.
- `map_corrected.png`: the recorded trail (orange) and the corrected trail (blue), places with a thin line from where
  they were, anchors with their 1-sigma ellipse and facing (a grey square at the Finish estimate), the numbers.

20261113-090000, the first run (2026-11-13): loop closure 704 mm, 7.1 deg before; 246 mm, 2.2 deg after (held out).
Repeat passes median 322 to 96 mm, p90 429 to 367 (the top of the long straight stays apart). Anchors' visits: 11
1616 to 57 mm, 12 885 to 74, 13 370 to 19. Tag 12 +/- 65 mm, facing +/- 1.0 deg; tag 13
+/- 133 mm, facing +/- 1.3 deg: both written; tag 11 +/- 28 mm, facing not measured (never
nearer than 2 m): needs an anchor pass.

`map_session.py camyaw <sessions>`: the camera's yaw off the car's axis from straight drives toward a tag (the tag's
angle minus the direction the car moved in the tag's frame, which needs no camera heading). Not applied anywhere yet:
the evidence so far is in docs/history.md (2026-11-13).

## Live anchors (2026-11-13)

What reaches robotd's pose filter from an anchor tag is set in `pi/config/pose_filter.yaml` (read at start):
`live_anchors` (off by default) and the guard: once the heading is anchored, an anchor correction that would turn the
heading more than `anchor_max_turn_deg` or move the position more than `anchor_max_jump_mm` at once, or whose
sighting disagrees with the pose by more than `anchor_max_disagree_mm`, is refused and logged (`tag_seen
why=anchor_guard`, `anchor_refused`), never applied. The home tag is never guarded. Mapping sessions record the
anchors' sightings either way, so anchor passes and the correction work with live anchors off.

Why off: the first Check drive with the anchors live (20261113-090500, run 20261113-090300-demo) came back 2503 mm and
109 deg off. Not the anchors' facings (at the same moments tags 12 and 13 disagreed with the pose by the same angle as
tag 10): every tag correction is a POSE SET, which rewrites the ESP32's heading, and robotd took that heading from an
old ST, so each set during a turn wiped part of it (robot/posefilter.py, the diagnosis at the top; docs/history.md).
The gyro itself held the heading within 1.5 deg of tag 10 for 22 minutes. Fixed in robotd (PoseSetter, no set in a
turn, a fresh ST before a set, the trusted still window re-sets a wrong heading, a standing teleop counts as still).
`pi/tools/replay_check_drive.py <run> <session>` replays a run's sightings through the old and the fixed filter: the
old reproduces the drive, the fixed comes back within 188 mm and 11.7 deg (over s5_validation's 4). Turn the anchors
on for the next floor Check drive (docs/map_validation_test_sheet.md, part D).

## The Finish report

`mapping_finish` returns, and session.json keeps under `report`: `kind`, `places`, `trail_mm`, `max_gap_ms`, `anchors`
{id: the estimate, `ok`, `why`, `role` anchor or home_check, `seen`}, `written` [ids], `loop_closure`, `image` (map.png
or null with `image_error`), `graph_version`, `graph_written` and `graph_why` (a full map whose places were not taken),
`detections`, `archived`, `write_tags`. An anchor pass: `correction` {base, anchor_sessions, loop_before_mm,
loop_held_out_mm, image} and the corrected anchors (`sd_mm`, `sd_heading_deg`). A check drive: `separation`.

## map.png

The trail coloured by the Pi's Wi-Fi signal (one blue from light at `wifi_weak_dbm` to dark at `wifi_strong_dbm`;
grey where there was no reading; no line across a tag correction's jump or a gap over 2 s), each place as a numbered
circle with a tick along its heading at capture (a thin circle for a relative place), each tag as an orange square
with a line along its face heading and a circle of its spread (grey when it did not pass), a 1 m grid, the scale and
the legend. `image_px_per_m` sets the scale.

## Fields the correction adds

- place: `pose_raw` (the recorded pose; `pose` is corrected), and `pose_raw` on each panorama frame likewise.
- tag (anchor): `raw` (the Finish estimate's x, y, heading and spreads), `sd_mm`, `sd_heading_deg`, `n`, `n_heading`,
  `visits_disagree_mm`, `learned` `correction` (written to map.json) or `correction_not_written`.
- graph: `anchor_sessions` [ids], `correction` {session, anchor_sessions, loop_closure_before_mm,
  loop_closure_held_out_mm, separation_before_p90_mm, separation_after_p90_mm, camera_yaw, written, file}. Trail edges
  are redrawn on the corrected trail.

## Versioning

Additions (new fields, new edge kinds, new lists) keep v1. A change of meaning or a removed field is house-graph/2,
and the store refuses a schema it does not know.

## Offline semantic labels (stage 6)

`pi/tools/label_session.py run <session>` reads the current house graph and recorded panorama JPEGs. It refuses a
session mismatch, relative-frame places, unknown schemas, or a base graph with existing semantic records. It never
opens the robot control socket or writes live state. Gemini supplies only names, fixed/movable kinds, room labels,
and normalized image points. The adapter in `robot/label_vlm.py` can be replaced by a laptop model implementing
`identity`, `synthetic`, and `generate(image_bytes, prompt, config)`. Each request contains one image. The prompt
uses the camera height for the recorded wheel set in `labeling.yaml`. The person runs the real API call.

The existing fisheye `Lens.bearing_deg` applies calibration and camera pitch. Each ray starts at the corrected
frame pose plus `tags.CAMERA_AHEAD_MM` along the corrected frame heading, not the nominal panorama target or the
raw heading. `car.yaml` defines chassis dimensions but currently has no lens offset; the existing tags constant
is the authoritative offset. The code introduces no second camera model. Distances stay in millimetres, angles
CCW in degrees in the home frame. It does not apply the camera-yaw estimate from stage 5.

Labels are lower case with conservative singularization and configured synonyms. Same-label observations are
associated using cross-place ray intersections and residual-gated consensus, then fitted by least squares with
one weight per place. Minimum baseline and crossing angle, conditioning, forward range and residual gates reject
unreliable geometry. Rejected rays retain low-confidence prior estimates. Configured merge groups canonicalize
related labels before association. Nearby same-group hypotheses merge and refit, retaining every source point.
When joint refitting fails, the most reliable existing position is retained and uncertainty expands to cover
the merged estimates. Recliner remains separate from couch. Labels alone do not identify an
object. Repeated furniture, inconsistent points on an extended object, movable objects and imperfect poses still
need human review; association cannot prove identity.

An object point need not touch the floor, so its vertical pixel coordinate never supplies measured range.
Single-place observations use `single_range_mm`, carry `position_method: single_view_estimate`,
`low_confidence: true` and `range_prior_mm`, and retain large uncertainty. Multiple-place fits carry
`position_method: triangulated`. Incompatible or ill-conditioned observations carry
`position_method: geometry_fallback`, a range prior, a reason and low confidence. No label is dropped because of
geometry. Priors are explicitly estimates, not measured range. `labeling.fallbacks` records their provenance. `uncertainty_mm` is a conservative major-axis proxy
from assumed bearing error, fit residual, geometry and a corrected-pose uncertainty floor. It is not calibrated
accuracy or a navigation guarantee. The proposed acceptance threshold lives in `exit_criteria.yaml s6_labels`.

Each place retains `labeling.room_votes`: vote distribution, expected and failed frames, tie, weak_majority,
review, and accepted room. A room needs a unique winner meeting `room_min_share` of all expected frames; unknown,
ties and weak majorities remain unassigned unless a person supplies an override.
`pi/config/label_zones.yaml` holds session-scoped place-to-zone overrides under `sessions.<session>.places`. The previous
single-session `session` / `places` format remains readable. Both recorded sessions retain their overrides. A place seeing two rooms gets the
room it stands in, as judged by the person. `suggested_zone` uses configured landmark cues, with a clear vote as
a fallback; it never becomes a human override automatically. The raw votes, cue scores, suggestion, assigned zone
and assignment source are all retained. Zones group accepted places by name. A landmark gets a contains edge only when all its observing places agree on one accepted
zone; disagreement sets `zone_review`. Place colors mark zone membership, not measured room boundaries.

All additions preserve `house-graph/1`: existing zone and landmark fields keep their meanings. Landmarks add
uncertainty, position method, low-confidence flags, source frame points and notes. `seen_from`, `source`, `conf`
and fixed/movable `kind` remain present. Sees edges retain bearing_deg and dist_mm, with `estimated: true` and
`distance_source` so an estimated range cannot be mistaken for a sensor measurement. Contains edges link zones to
places and consistently assigned landmarks. Existing places, trail edges, tags and correction metadata are copied
unchanged. Candidate version increases once. No `map/2` landmarks or live poses are updated.

Outputs go only under the session's new `labels/gemini/<run>/` or `labels/synthetic/<run>/` folders:
`house_graph_candidate.json`, `source_graph.json`, config, geometry and prompt snapshots, `report.json`, raw response snapshots,
`map_labeled.png` and a contact sheet per place. Backend-separated `cache/` keys include frame path, JPEG digest,
prompt, model, endpoint, thinking field and generation settings. Only successful, parsed responses enter the
reusable cache. Failed frames are retained in run response snapshots and reports, never cached. A plain rerun
retries the failures and reuses good frames; legacy failure cache records are ignored. `--refresh` re-asks the
selected frames, retaining prior run snapshots. Responses include token usage; the report counts current-run attempts, returned
calls, prompt, answer and thinking tokens. Cache hits cost no calls. Transport errors store safe codes, never
headers, keys or HTTP error bodies. The runtime adapter reads the key only when a real request is needed. Dry runs
never read it, contact a provider, or write files.

Synthetic candidates and images carry explicit test markers. Every candidate has `labeling.publishable: false`
and requires review. The checker refuses synthetic provenance by default; `--allow-synthetic` is a test-only
check and cannot authorize publication. Publication is `pi/tools/publish_s6_labels.py` (robotd down): it refuses a synthetic candidate, one not
built from the live graph (the run's `source_graph.json` must equal it), a live graph that already has zones or
landmarks, any change outside zones, landmarks, sees / contains edges and `labeling`, and any checker FAIL (a
session's `known_limits` WARN is allowed). It backs the state folder up, then writes through `housegraph.Store`
(version + 1) with `labeling.published` {time, from, warn}. `--replace-places` (off by default) is for a candidate
built with `label_session.py --corrected`: its `source_graph.json` must be the stage 5 pose-graph correction of the
live graph's own session (same session, schema, frame, loop closure and ball sightings, same place ids, each place's
`pose_raw` equal to the live pose, a `correction` record). The candidate is checked against that source instead,
and the corrected places, trail edges, tags, `anchor_sessions` and `correction` are written with the semantics;
`labeling.published.replace_places` records the replaced version, the correction file and each place's shift in mm.
Only Claude Code integrates reviewed results. Dry-run cost is an estimate from configured token assumptions and standard single-call prices, excluding
retries; real thinking usage can differ. Pricing reference, checked 2026-11-14:
[Gemini pricing](https://ai.google.dev/gemini-api/docs/pricing#gemini-robotics-er-2).
API reference: [Gemini Robotics ER](https://ai.google.dev/gemini-api/docs/robotics-overview).


Stage 6 smoke runs: `--limit N` selects the first N recorded frames in capture order (default: all), including
cache hits in that limit. The plan and report show selected and total frame counts; the candidate remains partial
and requires review. Unrequested contact-sheet frames are marked NOT REQUESTED. A successful smoke frame is reused
by the full run. Use `--refresh --limit 1` to explicitly re-ask it.

`labeling.yaml endpoint` selects `interactions` (the default, `/v1beta/interactions`) or `generateContent`
(`/v1beta/models/<model>:generateContent`). `thinking_field` is the dotted request-body field. The default is
`generation_config.thinking_level`; for generateContent use `generationConfig.thinkingConfig.thinkingLevel`.
The level is lower case for interactions and upper case for generateContent. Both request one inline JPEG;
interactions uses `store: false` and parses completed text outputs (including model_output steps), while
generateContent parses candidates. Endpoint and thinking field are printed before calls and in plans/reports,
and changing them invalidates the response cache. The adapter's wire response stays intact in run snapshots.
The report shows each attempt's raw top-level keys, finish reason (null when absent), interaction status and
numeric token counts. No model text is printed in the report.

HTTP 4xx except 429 aborts the entire run immediately without retry. The error and aborted report contain the HTTP
status and safe `http_<status>` code, never the HTTP body or key. Previously successful frames stay cached; no
candidate is emitted by an aborted run. HTTP 429, 5xx and timeouts retry with configured exponential backoff.
MAX_TOKENS, and interactions incomplete/continuation statuses, fail parsing and allow at most one additional
attempt within the normal attempt budget. A still-incomplete frame remains uncached. Output budget is owned by
`labeling.yaml max_output_tokens`. The request format is fake-transport tested; real endpoint compatibility is
verified by the person's smoke run. [Interactions API reference](https://ai.google.dev/api/interactions-api).


### Cache-only rebuild and review

`label_session.py rebuild <session> --from-run <complete-run-folder>` reads only the source graph, config, geometry
and raw response snapshots from that run plus the recorded JPEGs. Every expected frame must have a successful,
parseable response with matching frame/request digest and provenance. Missing, failed or changed frames abort
with an API_FORBIDDEN error before any output folder is created. There is no VLM adapter in this path, no key
access, and no fallback to a network request. Camera geometry must still match the snapshot. The report records
zero API calls, source paths and snapshot digests. Output is a new `labels/rebuilds/<run>/` folder; recordings,
previous labels and live state remain untouched.

`labeling.yaml merge_groups`, `merge_mm` and `ignore_labels` control cleanup. Ignored observations appear in
`report.json ignored`, not candidate graph landmarks or metadata. `merged_landmarks.md` lists every retained
landmark's home-frame coordinates, uncertainty, confidence and position method. Confidence is an uncalibrated
quality flag; high-uncertainty triangulations are also flagged low. The map shows solid reliable landmarks,
small open markers with short labels for low confidence, zone-colored places and a legend. Prior uncertainty
circles are hidden by default; `--show-uncertainty` enables them. Contact sheets keep all original VLM points for
auditing. `zone_review.png` and the one-page `zone_review.pdf` show six thumbnails per place, raw votes,
landmark-cue suggestions and blank human-override fields. Fill `label_zones.yaml` and rebuild again without calls.

The checker requires a clear room vote or human override at every place. Key landmarks are checked for presence
independently of positioning quality: low-confidence piano or other key labels pass presence with a WARN. The
uncertainty limit applies only to the configured key labels, including their fallback estimates, and may still
FAIL while presence passes. Doors, windows and other secondary labels do not fail this uncertainty criterion.
Every estimated position must be explicitly flagged. The old dropped-unreliable criterion now verifies that no
observations were discarded for geometry. Nothing here automatically publishes a candidate.

### Label a newly corrected session

`label_session.py run <session> --corrected` builds its input candidate in memory from the session's
`house_graph.json` and `correction/` report, corrected places and trail. It validates session identities,
place/frame membership and corrected pose provenance before planning calls. It copies the correction's
anchor estimates and redraws trail edges using the existing correction adapter. It never reads the live
graph on this path, so another session's live zones and landmarks cannot contaminate the candidate.
The original session graph and correction artifacts remain unchanged. The run's `source_graph.json`
snapshot records the corrected input. `--dry-run` plans without writing even a candidate snapshot.

The default zone override file selects the matching session, or applies no overrides if absent. Explicit `--zone-overrides` still
refuses a session mismatch. Recorded fake-VLM tests use the recorded session graph rather than the live
graph, which can change after a new Full map finishes.

`pi/tools/offline_calibration.py` reports exploratory distance, signed gyro and pivot-offset fits from
recorded tag bearings only. It removes recorded POSE SETs using `posegraph.Trail`, fits unknown tag
positions independently per session, and checks sensitivity by leaving one session out. Its endpoint
replays are approximations, not a replay of the live pose filter. It changes no configuration, recording,
or state. See `artifacts/s6b/report.md` for the daylight-session results and limitations.

Offline corrected rebuilds accept `rebuild <session> --corrected --from-run <run-directory>`.
They validate cached frame digests and corrected place geometry before writing a new labels run,
with zero API calls. Map markers and the legend distinguish living room, hallway, family area,
kitchen and dining area; gray means a zone still needs review.

### Video presentation frames

`python pi/tools/render_map_video.py <house_graph_candidate.json>` writes six offline 1920x1080
PNGs into the recorded session's new `labels/video/` directory (or a new sibling selected by `--output-name`): `01_trail.png`, `02_panoramas.png`,
`03_landmarks.png`, `03b_all_landmarks.png`, `04_zones.png` and `04_zones_transparent.png`. It refuses an existing output directory.
It also takes a published graph: a reviewed one (`review` set, v12 on) draws only the landmarks the review kept or
renamed, as navigation uses them, into `labels/video_v<version>/` by default; `--all-landmarks` draws every recorded one.
Its transform and zone colours (`layout()`, `zone_areas()`) are shared by `render_route.py` (one go_to_landmark or
go_home trip from a run folder on the map, PNG and MP4) and `render_rays.py` (one landmark's rays, crossings and
uncertainty, with the panorama crops); commands in `docs/cheatsheet.md`.
It does not change `map_labeled.png`. `pi/config/map_video.yaml` owns the display landmark allowlist,
zone colors, font sizes and padding. The primary landmark layer shows high-confidence allowlisted landmarks within the checker limit.
The secondary layer includes every other retained candidate instance, with smaller labels and dots;
low-confidence instances use hollow dots. It appears in `03b_all_landmarks.png` and both final frames.
One instance per configured display label is selected by lowest uncertainty; living room couch and
family area sectional have separate zone filters. Missing primary high-confidence matches are listed in the
video `report.json`, together with frame paths, selected IDs, fixed bounds, label boxes and source digest.
The map is rotated clockwise to put the long house axis across the landscape frame. Bounds include all
candidate geometry and padded zone hulls, even landmarks omitted from the presentation. Every layer
uses the same transform, label placements and scale bar; transparent output retains foreground alpha.
Zone areas are presentation hulls around places, not measured walls or navigation boundaries.

Semantic builds remove a low-confidence landmark only when a high-confidence landmark of the same
synonym-merged label is within its uncertainty radius or in the same zone. High-confidence instances
are never removed, so the living room and family area couches both survive. Zone comparison uses a
landmark's accepted contains edge if available, otherwise the nearest human-zoned panorama place.
This fallback is a geometric inference, not a new contains edge. Unmatched low-confidence landmarks
remain flagged. Run `report.json` records each removal in `dropped_duplicates`, including the original
landmark, `duplicate_of`, distance and which matching conditions applied. Edges to removed IDs are
removed too; cached responses remain unchanged. The checker requires at least one high-confidence
entry within the uncertainty limit for each required label. Additional low-confidence entries print
WARN and do not fail that criterion.

The audit for candidate `20261115T090300-9a2f9cd9` is in
`artifacts/s6b/landmark_audit_20261115.md` (also CSV and JSON). It includes the retained landmarks,
dropped duplicates, source-observation counts and the distinction between accepted and inferred zones.
The subwoofer survives; thermostat observations were filtered by the existing `ignore_labels` setting
before deduplication. The secondary renderer does not apply any further label or confidence filters.
