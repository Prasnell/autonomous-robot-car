# World state, map and mission files, v2

What the Pi keeps on disk, and what `get_world_state` shows a model. The Pi owns all of it. A model never holds the only copy.

Status: agreed (stage 01). v2 (2026-10-23, stage 10 store): the home tag became the map origin (decided
2026-10-22), so the frame changed; the map gained `tags`, both files gained `version`, and the pose line says what
the pose is anchored to. Schemas are `world-state/2`, `map/2`, `mission/2`. Code: `pi/robot/worldmap.py`. Files
live in the state folder, `~/robot_state/` (not in a run folder, so they outlast runs).

## Frame and units

- Home frame = the home tag's floor frame: origin on the floor under the home tag's center, x out of the wall along
  the tag's normal (into the room), y to the left for someone standing at the tag looking out, heading
  counter-clockwise positive from x. The car docked at home faces the tag, so its heading there is 180.
- Distances in mm, angles in degrees.
- The ESP32's encoder pose is the home-frame pose. robotd corrects it with `POSE SET` from sightings of a tag with a
  known pose within 4 m, through the tag pose filter (2026-10-27, `pi/robot/posefilter.py`; until then every
  sighting reset the pose in full, decided 2026-10-22), or when the car is placed at the home
  spot (`pose_home`: docked facing the home tag, front 75 mm from it, so x = 75 + rear axle to front, y = 0,
  h = 180; rear axle to front 205 mm on set B, measured 2026-10-24, so the home spot is x = 280; 212 and 287 on set C:
  the front tyres follow the wheel set, `robot/wheels.py front_mm()`).
- The tag pose filter (2026-10-27): a small tag's own tilt wobbles several degrees at 2 to 3 m (one degree is about
  45 mm sideways at 2.5 m) while its distance and bearing are steady, so:
  - car still (no motion command, encoders still for 300 ms): full corrections from the median of the last 9
    sightings (at least 5), at most once a second; a jump of 150 mm in distance or 5 degrees in bearing (the
    car was carried) restarts the median;
  - moving: position from the tag's distance and bearing and the encoders' heading, a fraction (250 mm / distance,
    0.05 to 0.3) per sighting, at most 25 mm and 0.5 degree each; a sighting over 150 mm from the pose is rejected
    unless 3 in a row agree within 60 mm; heading nudged by 0.05 of the median of the last 5;
  - during follow_path: none (dead reckoning; the paths are 1.5 to 2.5 m); at the end the median of the held
    sightings, at most 100 mm and 3 degrees, then the still rule;
  - before the pose is anchored, with the car moving: nothing (2026-10-31; before, the first sighting whole).
  robotd.log has a `tag_seen` line per sighting with what was applied and why (docs/logging.md). With the IMU the
  heading comes from the gyro and the tag mainly corrects position, once the heading is anchored: after robotd starts
  or the ESP32 resets, the first still median sets the heading in full too (the gyro starts at 0 wherever the ESP32
  booted; 2026-10-31, the car facing the home tag at 180 placed itself mirrored before this), and so do pose_home and
  a client's tag_seen.
- Trusted heading (2026-10-31): a tag sets the heading (the anchor, or the encoder mode's full heading, or the gyro's
  nudge) only from 9 still sightings whose middle 7 tag angles agree within 3 degrees, with the tag within 2000 mm of
  the camera (the 162.6 mm test tag; about 3100 mm for the 325.1 mm tags). The tag's angle is poor further out: at
  3.1 m the solver flips between two mirror solutions about 17 degrees either side, and the anchor of run
  20261031-090800-demo took h 166.6 for 180. Past that, or when the readings disagree, the heading stays unknown
  (`src=none`) until the car stands still closer to the tag; once anchored, such a window corrects the position only.
  Moving, a tag past the limit never nudges the heading.
- After robotd starts, the pose is not trusted (`src=none`) until one of those happens. While it is not, the world
  state adds a line under the pose: `heading: unknown, so x, y and h are not in the home frame yet (<why>)`. It
  states facts only (2026-11-01: the strategist never plans geometry) and ends saying that go_home, scan_360 and
  approach_object need no heading. Approach to anchor (2026-11-01, `robot/approach.py`): with the tag too far, the line gives an `Anchor spot`
  about 1.7 m from the tag (1.6 to 1.8; 1.4 on a second try) with the tag in clear view from it (the ray from the
  camera to the tag centre misses every ToF obstacle, whose height is taken as 300 mm); its waypoints
  (`anchor_spot.waypoints_car`, a follow_path in frame car) pass robotd's own path checks (round an obstacle on the side with
  more room). It is worked out in the car's own odometry frame from the tag's distance and bearing and the ToF
  obstacles, so it needs no heading. The `get_world_state` result also carries it as `anchor_spot`. A follow_path
  started with the heading unknown waits up to 6 s at the stop and adds `heading` and `anchor_wait_ms` to its
  result. With no spot (hidden from every candidate, blocked on both sides, the tag not in view, or two tries with
  no anchor) the line says `no anchor spot`.

## get_world_state

Returns compact versioned text. The same text goes to every model.

```
schema: world-state/2
run: 20261024-090000-mission
t_pi: 456789

pose: x=1200 y=300 h=12.0 age_ms=40 src=tag0
front: x=1401 y=343 (the front tyres' centre, 205 mm ahead of the pose point)     <- 212 on wheel set C
robot: mode=REMOTE preset=slow cmd=0 last_event=DONE
tof: l=820 c=1450 r=900 age_ms=30
obstacles ahead: (ToF, about 30 deg either side, nearer than 2000 mm; dist from the front tyres; side as seen from the car now: say that one; ahead/left from the front centre)
  O1 bearing=+11 dist=657 side=left width~186 ahead=643 left=138 x=1852 y=-138 edges: left x=1866 y=-226, right x=1850 y=-50

mission: id=m-0007 status=active
  text: go to the couch and stop in front of it
  target: L3 couch
  nav: idle
  last_action: go_to_landmark L3 -> DONE dist=1180 deg=12
  failures: 0

visible:
  chair  bearing=-12 dist=1480 src=tof conf=0.81
  couch  bearing=22  dist=2300 src=ground conf=0.77

map: version=14 landmarks=9
  L1 home       x=0 y=0 seen=1 tag=0
  L2 doorway    x=3100 y=-200 seen=1 tag=1
  L3 couch      x=2900 y=1400 seen=2
  ...
tags: 0 home x=0 y=0 h=0; 1 doorway x=3100 y=-200 h=90
```

- `front` (demo2): the front tyres' centre in the home frame, the point follow_path waypoints and every gap refer to.
- `obstacles ahead` (demo2, 2026-10-25): clusters of neighbouring ToF columns nearer than 2000 mm, from a fresh `GRID`
  (rows 0 to 6; 8 columns of 7.5 degrees, so about 30 degrees either side). Per cluster: `bearing` (left positive),
  `dist` (nearest reading minus the 50 mm ToF setback: from the front tyres), `width` (the angle between its outer
  columns at that distance: rough, about one column), `ahead` / `left` (from the front centre, car frame), `x` / `y`
  (home frame, only when the pose is anchored), `edges` (its left and right edge points as the car sees them: the
  outer columns' readings a quarter zone outside their centres; home frame when anchored, else ahead / left), and a
  note when it runs past the edge of the view. `none nearer than
  2000 mm` when clear; `unknown (no ToF grid)` when GRID did not answer. From the mount geometry (an estimate, not yet
  measured): a box lower than the ToF (120 mm up) shows only while it is more than (120 - height) / tan 5 degrees
  away, because row 6's lower edge looks 5 degrees down and row 7 is ignored. A tissue box lying flat (about 90 mm)
  drops out of the grid nearer than about 35 cm; stood on end (about 230 mm) it shows at every distance.
- `pose src`: `none` (not anchored since robotd started), `home_spot` (pose_home, or from 2026-11-21 a go_home dock
  on the home tag while not anchored), `tag0`, `tag1`, `tag11` to `tag13` (the
  last tag that reset it; 11 to 13 are the anchor tags, 2026-11-08).
  `pose: unknown` when robotd has no ST line yet. `latched=<why>` is added to the robot line when motion is off.
- `visible` tag distances are horizontal (on the floor plane), also for a raised tag such as the home tag on its
  box (demo2): never the slant range.
- `visible: none` until the vision loop runs inside robotd (`--camera`, from 2026-10-24). For now it lists AprilTags
  only, each as `tag<id>_<role>` with `src=tag` and `conf=1.00` (sightings under 500 ms old), for example
  `tag10_test_home  bearing=-4 dist=1520 src=tag conf=1.00`. YOLO objects join it in stage 09.

- `visible` lists the current frame's detections, nearest first.
- `map` shows a summary. `list_landmarks` returns the full records.
- Images are not part of the world state. They are separate, optional tool results.

## map.json

```
{
  "schema": "map/2",
  "version": 14,
  "frame": "home_tag",
  "updated_t": "2026-10-24T15:41:07+01:00",
  "next_id": 10,
  "tags": [
    {"id": 0, "role": "home", "size_mm": 325.1, "x_mm": 0, "y_mm": 0, "heading_deg": 0, "source": "origin"},
    {"id": 1, "role": "doorway", "size_mm": 325.1, "x_mm": 3100, "y_mm": -200, "heading_deg": 90,
     "source": "measured"}
  ],
  "landmarks": [
    {"id": "L1", "label": "home", "class": "home", "kind": "home", "x_mm": 0, "y_mm": 0, "conf": 1.0,
     "seen_count": 1, "last_seen_run": null, "source": "tag", "tag": 0},
    {
      "id": "L3",
      "label": "couch",
      "class": "couch",
      "kind": "object",
      "x_mm": 2900, "y_mm": 1400,
      "conf": 0.77,
      "seen_count": 2,
      "last_seen_run": "20261024-090000-mission",
      "source": "yolo"
    }
  ]
}
```

- `tags`: the home tag (id 0) is the origin and never moves. The doorway tag (id 1) has `source` `unset` (x, y and
  heading null) until its pose is measured by tape and entered (`tag_set`, docs/control.md): x and y of its
  center on the floor, `heading_deg` the direction its face points. Only tags with a known pose reset the pose.
  Sizes come from `pi/config/tags.yaml`. Anchor tags (2026-11-08, `role` `anchor`, ids 11, 12, 13) are listed
  under their printed ids, added `unset` to an existing map when robotd loads it, and entered the same way; they
  have no landmark, so nothing drives to them.
- `kind` is `home`, `object`, `furniture` or `doorway`. Doorways are landmarks. The home tag has a landmark (L1,
  made with the map); entering the doorway tag's pose makes or moves a doorway landmark at the tag (`"tag": 1`).
- `source` is `yolo`, `claude` (a label added by the model, such as "kitchen cabinet") or `tag`.
- Repeat detections of the same class within 500 mm merge into one landmark: position averaged over sightings
  (weight capped at 9, so a moved object can still move its landmark), the higher `conf`, `seen_count` up by one.
- A known landmark seen again can correct the pose (tags do today; other landmarks from stage 09).
- Written to disk on every change (to a temporary file, then renamed over the old one). `version` increases by
  one per write. A new map starts at version 1.

## mission.json

```
{
  "schema": "mission/2",
  "version": 31,
  "mission_id": "m-0007",
  "text": "go to the couch and stop in front of it",
  "status": "active",
  "target": "L3",
  "nav_state": "idle",
  "last_action": {"tool": "go_to_landmark", "args": {"landmark_id": "L3"}, "result": "DONE"},
  "failure_count": 0,
  "updated_t": "2026-10-24T15:41:07+01:00",
  "missions_started": 7
}
```

- `status`: `active`, `done`, `failed`, `cancelled`.
- `nav_state`: `idle`, `navigating`, `approaching`, `docking`, `returning`.
- Written on every change, same way as the map; `version` up by one per write. Restarting `robotd` reloads it, and
  a restarted model session reads it with `get_world_state`. A restart puts an active mission's `nav_state` back to
  `idle` (nothing is moving after a restart) and logs `mission_nav_reset`.
- One mission at a time: starting one while another is active is refused.

## Tool results

Every MCP tool returns one of:

```
{"ok": true, "result": { ... }}
{"ok": false, "error": "<code>", "detail": "<short text>"}
```

Error codes include `unknown_landmark`, `no_target_in_view`, `wrong_mode`, `not_safe_to_move`, `bad_args`, and
from stage 11 `busy`, `rejected` (the ESP32 answered REJ), `link_error`, `not_available` (a goal tool before stage
09, or the voice off), `unknown_op`, `robotd_down`, `unknown_run`. The full list is in docs/control.md. A tool that returns an error never moves the car. Every error is logged as a planner mistake.

## Versioning

- Each file carries its own `schema`. A reader that sees a version it does not know must refuse the file, not guess.

## Moved by hand (2026-12-06)

After a `set_down` (docs/control.md, Picked up and set down) the pose is unanchored: `heading` unknown, `moved` true,
and the heading note says the car was picked up and set down, that go_home, go_to_landmark, find_ball and follow_path
frame home look round for a tag first, and that turn and drive work as they are.
