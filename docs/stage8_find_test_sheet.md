# Stage 8 find the ball by a landmark, about 40 minutes (one person, morning; sheet of 2026-11-23)

find_ball drives the stage 7 route to a landmark (direct drives inside a zone, the trail through the hallway and near
zone changes, every check on the rear axle), watching for the ball on the way; looks for the yellow ball (ahead, left
and right at creep, every one of them; one creep forward and a look if none saw it and it may be out of range), faces
the best sighting, checks the line to it with the ToF (going round anything on it), docks on it with
approach_object's blind final, and celebrates: the found tune (about 5 s), "Found it!", and a wiggle at creep
(+/- 20 deg, smaller or none where the ToF or a landmark beside the car says it is tight). Each row is followed by
go_home, so the next one starts docked at tag 10.

Last session (2026-11-23, run 20261123-090000-demo, power bank, undervoltage as expected; docs/history.md 2026-11-23):

| Row | Result | What happened | Changed since |
|---|---|---|---|
| console table | PASS: found, docked 76 mm | as planned | nothing |
| fireplace, twice | `tier0` both times | the ball seen at 0.77 (best look ahead), faced, then the straight approach met the stone pillar's corner: the ToF read 731 and 673 mm (try 2: 419 and 396) on the line to a ball 1712 (1403) mm out | the line check and the go-round (below) |
| go_home after fireplace try 1 | `lost_route` after 1.4 m, 5 pivots, stopped in the hallway | the detour round the pillar went 1258 mm to the side (limit 1200) | `lost_route_mm` 2000, measured to the side of the route |
| island | `dead_end` after 84 s, one Tier 0, no looks | the ball in view at 0.8 on the tile beside the route for 30 s; the drive to the viewpoint passed it 103 mm to the side (tolerance 100), drove on 1 m along the tile strip, U-turned, met Tier 0 at the island's corner, used its one back-up and stopped 134 mm from the viewpoint | the watch on the way; arriving on going by the viewpoint |
| room divider (extra) | PASS, but a tyre touched the divider in the wiggle | the corners sweep sideways where the ToF cannot see | the wiggle's clearance check |

New since the 2026-11-22 sheet:

- The watch: on the way, with the car in the landmark's zone or within 2 m of it, a steady ball (3 frames in 1 s,
  confidence 0.5 or more, within the 1.5 m detection range) stops the drive; the search starts there with a look
  ahead (`watch`), and the side looks are left out when that look sees the ball. The result has `diverted: true`.
- The line to the ball: before the approach the ToF must see nothing in the car's corridor nearer than the ball. If
  something is (`line` in the result), the car goes round it with go_home's avoidance until its front tyres are
  about 0.45 m from the ball, faces it, looks (`after_reposition`) and checks again (twice at most), then approaches
  as before. Expect a short detour and an extra pivot or two at the fireplace.
- go_home and go_to_landmark stop `lost_route` only 2 m to the side of their route (it was 1.2 m from it, ends
  included), and a drive to the final viewpoint that goes by it within 250 mm counts as arrived.
- The celebration: a 5 s tune, then "Found it!"; the wiggle shrinks to 10 or 8 deg, or is left out, when the sweep is
  not clearly free (`celebration`: `wiggle_small` or `no_room`; both pass).
- If the landmark review (pi/tools/landmark_review.py) has been published: the graph navigates to kept landmarks
  only. Keep the console table, the fireplace, the family area couch and the island before the session.

From the 2026-11-22 sheet (run 20261122-090000-demo, docs/history.md 2026-11-22):

- Targets: the console table instead of the piano; the family area couch or the fireplace, whichever has no rug near
  it; the island as before, the ball on the tile at least 0.5 m from its edge (flat tile reads normally: ball ladder
  tile run 3). No rug anywhere near a ball: two wheels on a rug made the wiggle's pivot time out. The living room couch
  is not a target (its map point sits about 0.8 m behind its front).
- One ball in the room at a time: with the wiffle ball also in view (console table try 2) the old approach swapped
  between them.
- The search takes all three looks before it moves toward the ball, then pivots to face the best one (most frames).
  Each look counts the frames from the end of its pivot, settle included. Expect more pivoting than before at the
  landmark: about 250 to 300 deg in all, the wiggle included.
- The approach no longer gives up on a ball YOLO drops in most frames near the bottom of the picture (piano try 1 and
  the console table: the ball 40 cm out, in view, seen in 1 frame of 3). It keeps steering on any sighting, waits up
  to 3 s at the measuring point, and with the ball in view but no range it docks on the ball's track (the result's
  `approach.measured.gap_src: track`). Lost on the way, a look toward the ball's last position that sees it resumes
  the approach once (`resumed: 1`).
- A wiggle cut short no longer makes the result a failure: `why` stays `docked`, `celebration` says what happened.
- go_home from a viewpoint close to furniture backs up 150 mm and looks round instead of stopping `dead_end`.

From the 2026-11-21 sheet:

- The camera's range to the ball is trusted only while the car sits level on one surface. On 2026-11-19 the tile
  ladder read 60 to 370% long while the car straddled tile and hardwood. robotd now checks every ball sighting: the
  floor-contact range against the range from the ball's size (`find_ball.ball_diameter_mm`, 78 for the yellow ball).
  When they disagree by more than `level_ratio` (1.3), the sighting has no range. find_ball then creeps 150 mm straight
  on (`level_creep_mm`), looks again, and stops with `why: not_level` if they still disagree. This is not a fault:
  note where the car stood. Use the yellow ball only; another ball's size makes every look "not level". The detection
  range stays 1500 mm.
- The session starts with go_home from 1.5 m out. Since 2026-11-21 a completed dock on tag 10 anchors the pose, so
  find_ball can start right after it.
- Measuring is the frame only: no tape measure, no chime field. The result's own `dock_gap_mm` is checked against
  the 50 to 100 mm marks.

## Setup card

| | |
|---|---|
| Room | Living room, hallway and family area hardwood; the kitchen tile round the island. Never carpet: roll back any rug on the route or within 1 m of a ball or of the car's stop at the landmark |
| Area | The stage 7 routes clear at the car's height, and a 1 m circle round each ball clear of cords, toys and other round things. Do not move the mapped furniture |
| Props | The yellow ball (the one from the 2026-11-19 ladder), E-stop. One ball in the room at a time: put the wiffle ball and any other ball away, out of the car's view. No tape marks, no tape measure |
| Light | Daylight and room lights on, curtains as usual |
| Car | Wheel set B, on the floor throughout. fw 2.4.4-gscale, IMU SCALE 0.994 saved |
| Pi power | The power bank as on 2026-11-23 (undervoltage expected: note `throttled`, do not stop for it) or the new supply once fitted, the same all session; drivetrain on the charged 3S. Before step 1: note what `vcgencmd get_throttled` reads |
| robotd | Step 1 (below): demo_up before 21:00 (morning: 1a). Live anchors off. Graph house-graph/1 version 7 |
| Laptop | Off the floor: ssh to the Pi for the commands, `scp` for the frames, the measurements file |

```text
LIVING ROOM (hardwood)                         HALLWAY      FAMILY AREA (hardwood)           KITCHEN (tile)
+------------------------------------------+  +--------+   +------------------------------+  +----------------+
| tag 10 on the wall                       |  |        |   |  couch C2 (B) ball beside    |  |  island I      |
|  |<-75 mm->[car] docked at H             |==| trail  |===|  its front, near end         |=.|  (B) ball      |
|  |<---- 1.5 m ---->[car] step 1 start    |  |        |   |        or                    |  |   beside its   |
|                                          |  +--------+   |  fireplace F (B) ball beside |  |   face, on the |
|  console table T, ball (B) beside it on  |               |  its hearth (whichever has   |  |   tile, >= 0.5 |
|  the floor at its near end, 1 m clear    |               |  no rug near it)             |  |   m from its   |
|  of the rug's edge                       |               +------------------------------+  |   edge         |
+------------------------------------------+                                                 +----------------+
H: docked, front tyres 75 mm from the wall under tag 10. Every find_ball row starts there; go_home ends there.
B: the one ball in the house's view, on the floor right beside the landmark: touching or within 0.3 m of its face
   nearest the car's approach, on the side the car comes from, no rug within 1 m. Island: on the tile, at least
   0.5 m from the tile's edge, so the car stops on one surface. Place it by eye.
```

What the fake shows (2026-11-23, `test_stage8_find.py sim`, run one at a time on the current navigation: a short
direct drive inside one zone to the stage 7 viewpoint, then the search; pivots at creep; the total as find_ball
reports it, the wiggle's three included; the cases before 2026-11-23 run with the watch off, as they start 1.6 m from
the landmark with the ball in view):

| Sim case | Result | Looks | Pivots, total deg | Time |
|---|---|---|---|---|
| ahead: ball on the line | docked, 70 mm by the truth | ahead, left, right, facing | 6, 256 | 21.7 s |
| side: ball 40 deg left | docked, 70 mm | ahead, left, right, facing | 6, 303 | 22.9 s |
| out_of_range: ball past the detection range | docked after the creep, 72 mm | ahead, left, right, ahead after the creep, facing | 6, 256 | 27.7 s |
| absent | not_found | ahead, left, right | 2, 126 | 9.7 s |
| lost: the ball gone mid-approach | lost | ahead, left, right, facing, last bearing | 3, 170 | 19.2 s |
| stop: STOP in the search | stopped | ahead | 0, 0 | 3.4 s |
| teleop_active | refused, nothing moved | none | 0, 0 | 0 s |
| tilted: the car pitched 2 deg at the viewpoint, level 150 mm on | docked, 71 mm | ahead (not level), left, right, facing (not level), after the level creep | 6, 256 | 23.0 s |
| tilted_stays: pitched 2 deg throughout | not_level, nothing docked | as tilted, the last not level | 3, 170 | 13.3 s |
| close_edge: ball 0.9 m out 25 deg left; near the bottom edge 1 frame in 3 and not level | docked on the track, 75 mm | ahead, left, right, facing | 6, 277 | 22.1 s |
| wide50: ball 50 deg off the ahead look | docked, 71 mm | ahead (no), left, right, facing | 6, 298 | 22.5 s |
| beside: ball 0.26 m from the lens 45 deg left, bottom out of view | docked on its size range, 66 mm | ahead, left, right, facing | 7, 287 | 20.8 s |
| two_balls: 0.55 m 35 deg and 0.85 m 22 deg left | docked on one, 70 mm | ahead, left, right, facing | 6, 273 | 21.9 s |
| lost_returns: the ball gone mid-approach, back when it ends lost | docked after one resume, 69 mm | ahead, left, right, facing, last bearing | 8, 263 | 28.1 s |
| wiggle_rug: the wiggle's TURN times out | docked, celebration esp32_timeout | ahead, left, right, facing | 4, 186 | 19.1 s |
| watch (new): ball 0.25 m beside the route before the viewpoint | the drive stopped 1.93 m from the landmark, docked, 71 mm | watch, facing | 4, 110 | 18.2 s |
| corner (new): a pillar's corner on the line to the ball | went round it (one reposition), docked, 71 mm, no Tier 0 | watch, facing, after reposition | 5, 119 | 16.4 s |
| wiggle_tight (new): a landmark 90 mm beside the docked car | docked, 71 mm, wiggle 10 deg (`wiggle_small`) | watch, facing, after reposition | 7, 153 | 18.6 s |

The floor rows add the stage 7 routes' own pivots before the search (see docs/stage7_nav_test_sheet.md); the pivot
mark (exit_criteria.yaml `total_pivot_max_deg`, 380 from 2026-11-22: every look is taken now) counts only the
search, the approach and the wiggle.

## Ordered steps

Clock times are from the start. One physical setup per row; a CHANGE row waits until it is done.

| Step, clock | Setup | Moves | Power | Props | What to measure | Pass mark |
|---|---|---|---|---|---|---|
| 0, 0:00-0:03 | Car still on the floor, robotd down: `~/llm-robot-car/pi/tools/demo_down.sh` | none | Power on as decided; 3S on | Ball out of the way | `cp -a ~/robot_state ~/robot_state_backups/$(date +%Y%m%d-%H%M)-before-s08`; `vcgencmd get_throttled` | Backup there; `throttled` noted (`0x0` on the new supply) |
| 1a, 0:03-0:06, before 21:00 | Living room: car 1.5 m out (front tyres) facing tag 10, still; the floor to home clear | `~/llm-robot-car/pi/tools/demo_up.sh --yolo --max-speed 420` | Same | E-stop | Prints OK and "YOLO on" | As stated |
| 1b, 0:03-0:06, after 21:00 (instead of 1a) | As 1a | `~/llm-robot-car/pi/tools/demo_up.sh --yolo --max-speed 420 --quiet` | Same | E-stop | As 1a; the speaker low | As stated |
| 2, 0:06-0:09 | Car still 1.5 m out, facing tag 10: leave it still at least 3 s after demo_up's OK | `~/llm-robot-car/pi/tools/demo_status.sh`; `python3 ~/llm-robot-car/pi/tools/robotctl.py status`; then `python3 ~/llm-robot-car/pi/tools/robotctl.py go_home` | Same | E-stop | robotd.log `connected fw=2.4.4-gscale ... gscale=0.994`, `pi_health ... throttled=0x0`; the run id; go_home `arrived`; `robotctl.py status` pose `src` not `none` | Docked at H; pose anchored |
| 3, 0:09-0:18 | CHANGE: ball beside the console table at its near end (sketch), rug rolled back 1 m; car docked at H | `python3 ~/llm-robot-car/pi/tools/robotctl.py find_ball 'landmark=console table'`; look at the frame; `python3 ~/llm-robot-car/pi/tools/robotctl.py go_home` | Same | Ball | Ball in the frame's middle third yes/no; the result as printed; go_home `arrived` | Checker per run |
| 4, 0:18-0:29 | CHANGE: walk and clear the hallway and the family area; ball beside the fireplace's hearth where it was on 2026-11-23 (the line from the viewpoint clipped by the stone pillar: the go-round's test), or beside the family area couch if a rug is within 1 m of the hearth; car docked at H | `python3 ~/llm-robot-car/pi/tools/robotctl.py find_ball landmark=fireplace` (or `'landmark=couch in the family area'`); frame; `python3 ~/llm-robot-car/pi/tools/robotctl.py go_home` | Same | Ball | As step 3; `line`, `repositions` and go_home's `why` (expect `arrived`, not `lost_route`) | Checker per run |
| 5, 0:29-0:40 | CHANGE: clear the dining area and the kitchen; ball on the tile beside the island's face on the side the car comes from (the dining area end), at least 0.5 m from the tile's edge, as on 2026-11-23; car docked at H | `python3 ~/llm-robot-car/pi/tools/robotctl.py find_ball landmark=island`; frame; `python3 ~/llm-robot-car/pi/tools/robotctl.py go_home` | Same | Ball | As step 3; `diverted` (expect true: the watch stops the drive when it sees the ball), a `level: false` look if any, and where the car stood | Checker per run |
| 6, 0:40-0:43 | Laptop, car docked and still; ball picked up | `python3 ~/llm-robot-car/pi/tools/check_s8_find.py s08_run1.json > s08_run1.txt; cat s08_run1.txt` | Same | Measurements file | Every line | All PASS |

A STOP or intervention means that run failed: keep its logs and have Claude review before retrying. Keep a second
terminal ready with `python3 ~/llm-robot-car/pi/tools/robotctl.py stop`. A result `why` of `not_level`, `not_found`,
`lost`, `lost_route` or `no_progress` is the car stopping by itself: leave it where it is, note where, send the run
id. The fake covers out of range, absent, lost, STOP, teleop refusal, not level, the ball flickering near the
picture's bottom edge, a ball 50 deg off, a ball right beside the car, two balls, a lost approach resumed, a
wiggle cut short, a ball beside the route (the watch), a corner on the line to the ball and a tight wiggle; the
floor rows do not repeat them.

## Per run: the frame

The find_ball result has `frame` (taken at the approach's measuring point, the last still view with the ball in
sight; docked, the ball is below the camera's view). `scp pi@<pi-hostname>.local:<frame path> . && open <file name>`:
is the ball in the middle third of the picture (left to right)? `ball_middle_third`: true or false. That is the
only thing to judge; the rest comes from the result.

`s08_run1.json`, every run, bad ones too; `result` is the complete find_ball result as printed:

```json
{
  "runs": [
    {"target": "console table", "run_id": "replace-with-robotd-run-id", "result": {"...": "the whole result"},
     "ball_middle_third": true, "stopped": true}
  ]
}
```

Targets are `console table`, `couch` or `fireplace`, and `island`. Pass marks are exit_criteria.yaml `s8_find`: docked; the result's
`dock_gap_mm` within 50 to 100 mm; the frame's middle third; the looks (ahead or the watch's look first, the last one seeing the ball; a `level: false` look, the creep's look
after it and the looks after going round something do not count against `search_looks_max`, 6); the pivot total within `total_pivot_max_deg`; the wiggle (`wiggle`, `wiggle_small` or `no_room`); the graph
sighting written (`sighting_written`); the result's `tier0` within `tier0_max`; time.

Logs: the demo_up run folder `~/runs/<run>-demo/` (robotd.log, controller.log with `event=not_level` if it
happened, voice.log with the chime and the words, images/ with the frames, detections.jsonl with each ball's
`ground_mm`, `size_mm` and `level`), `s08_run1.json`, `s08_run1.txt`.
