# Map validation: floor test sheet (semantic stage 5, 2026-11-13)

What is tested, in about 45 minutes (a lunch break, daylight):

- Part A, an **Anchor pass** for tag 11: the car driven head-on at tag 11 from about 2.5 m to 1 m, three times, so its
  facing is measured. Finish runs the drift correction of the stage 4 session (20261113-090000) with this pass
  (docs/house-graph.md, Drift correction): tag 11 should come out within the limits and be written to map.json; 12 and
  13 are refined. The three straight approaches are also the clean data for the camera yaw (`map_session.py camyaw`).
- Part B, a **Check drive** with anchors 11, 12 and 13 live in robotd's pose filter: from in front of tag 10 out to the
  kitchen, three laps of the island loop, and back the same way. `check_s5_validation.py` measures what the anchors do
  live: the loop closure at tag 10 and how far apart the repeat passes are (stage 4 without anchors: 704 mm, 7.1 deg,
  repeat passes p90 429 mm).

- Part D (added 2026-11-13 afternoon, after the diagnosis in docs/history.md): two **Check drives** with robotd's
  fixed pose correction, the first with live anchors off (`pi/config/pose_filter.yaml live_anchors: false`, the
  default: only tag 10 corrects), the second with them on. The first shows the heading no longer drifts; the second
  whether the anchors help. Part D replaces part B: run A only if tag 11 needs it again.

Nothing new runs on the ESP32, and nothing new moves the car: the joystick drives as in stages 3 and 4 (pivots,
straight drives, back-ups). The fake covered the logic (`python3 pi/test_map_correction.py`). No wheels-up step.

Already done on the Pi (2026-11-13, 07:52): anchors 12 and 13 written to `~/robot_state/map.json` from the offline
correction of 20261113-090000 (tags 12 and 13). They correct the pose
from the moment robotd starts. Backups of the state files from before that: `~/robot_state_backups/20261113-0900-before-s5-anchors/`.

## Setup card

| | |
|---|---|
| Room | Part A: the living room, hardwood, between tag 10 and tag 11. Part B: the stage 4 route: living room, hallway, family area (hardwood), kitchen round the island (tile, a hard floor). Never carpet: roll back any rug on the route |
| Area | Part A: a lane 3 m long and 1 m wide straight out from tag 11 along its normal, clear. Part B: the route clear at the car's height, the island loop as it is (3 to 4 ft wide) |
| Props | tape only: in the lane, mark A at 2.5 m from tag 11's wall and mark B at 1.0 m, both on the line straight out from the tag's centre (measure along the floor from the wall under the tag). No boxes. Tags 10 to 13 on their walls as in stage 4 |
| Light | daylight (the stage 4 drive was at night with room lights). Curtains as usual; if sun falls straight on a tag, note which: glare can stop it decoding |
| Car | wheel set B, fw 2.4.1-gyro; on the floor throughout |
| Pi power | the power bank for both parts (no cable). Charged: about 35 min of driving |
| Phone | home Wi-Fi, brightness up, auto-lock off; the page at the URL demo_up prints. The camera is on by itself |
| robotd | `demo_up.sh --joystick --max-speed 420` (test tags: tag 10 plays home). Daytime: no `--quiet` needed (add it after 21:00) |
| Hand | E-stop in your other hand; the page's STOP under your thumb |

```
   LIVING ROOM (hardwood)                         HALLWAY            FAMILY AREA         KITCHEN (tile)
   +--------------------------------------+     +---------+     +----------------+   +-------------------+
   | [10] home, on the wall               |     |         |     |   [12] on the  |   |  [13] island face |
   |   S  car 1.2 m out, facing [10]      |=====|         |=====|   wall, by the |===|  +-----island---+ |
   |                                      |     |         |     |   couch        |   |  |  3 laps,     | |
   |        lane: x about 0.9 m           |     +---------+     +----------------+   |  |  round it    | |
   |        A  2.5 m from the wall  <-- start of each approach                       |  +--------------+ |
   |        |   (car facing [11])                                                    +-------------------+
   |        v   drive straight, slow
   |        B  1.0 m from the wall  <-- stop, stand 2 s
   | [11] front wall, faces the hallway   |
   +--------------------------------------+

   Part A: S -> A, 3 x (A -> B, stand, back to A), -> S
   Part B: S -> a short leg toward [11] -> hallway -> family area (past [12]) -> kitchen -> 3 laps round the island
           -> back the same way -> S
```

## Times

| Part | What | Minutes |
|---|---|---|
| 0 | demo_up, the page, backup of the state folder, the car at S anchored | 5 |
| A | Anchor pass for tag 11: three approaches, back to S, Finish and read the report | 12 |
| B | Check drive: the tag 11 leg, out to the kitchen, three island laps, back, Finish | 20 |
| C | the checker and camyaw on the Pi; demo_down | 5 |
| D | two Check drives with the fixed robotd, anchors off then on (part D below) | 45 |
| | spare (a repeat, a battery swap) | 3 |

## Commands

```
cp -a ~/robot_state ~/robot_state_backups/$(date +%Y%m%d-%H%M)-before-s5-floor   # step 0, before anything
pi/tools/demo_up.sh --joystick --max-speed 420           # prints the joystick URL (add --quiet after 21:00)
python3 pi/tools/robotctl.py landmarks                   # tags: 12 and 13 measured, 11 unset (A1); 11 measured (A5)
python3 pi/tools/robotctl.py mapping_state               # what the mapping row shows
python3 pi/tools/robotctl.py stop                        # any time
python3 pi/tools/check_s5_validation.py                  # after part B: PASS or FAIL per criterion, newest Check drive
python3 pi/tools/map_session.py camyaw <anchor pass id>  # the camera yaw from the three approaches
python3 pi/tools/map_session.py correct 20261113-090000  # the correction again with the pass, numbers only
pi/tools/demo_down.sh
```

The session kinds on the page: the chooser beside Start mapping (Full map, Anchor pass, Check drive); the button then
says Start anchor pass or Start check drive. From the Pi: `robotctl.py mapping_start kind=anchors` (or `kind=check`)
and `robotctl.py mapping_finish`.

## Steps

One physical setup per part: the lane for part A, the house as it is for part B. Fake values are from
`pi/test_map_correction.py` (synthetic drive and fake ESP32; not the car's physics).

| # | Setup | Moves | Measure | Pass mark | Fake |
|---|---|---|---|---|---|
| 0 | CHANGE: Pi on the power bank. Car at S, facing tag 10 about 1.2 m out, still | none | the backup command above; demo_up prints OK and the URL; open the page | link light green, round trip under 100 ms; the camera shows tag 10 with its delay in the corner under 300 ms; the page fits the screen without scrolling and does not zoom | camera 31 ms (simulated), 45 ms (real camera on the Pi) |
| A1 | car at S | Start driving, centre the stick, stand still 3 s. `robotctl.py landmarks` | the mapping row says heading anchored; tags 12 and 13 measured, 11 unset | anchored; 12 and 13 there | |
| A2 | CHANGE: the lane taped (marks A and B). Car at S | chooser: Anchor pass; tap Start anchor pass | the mapping row: "Anchor pass <id>", counting | starts (it refuses only without a house graph) | refused without a graph; starts with one |
| A3 | the lane | drive to mark A at slow; pivot to face tag 11 squarely (the tag in the middle of the camera view); drive straight at slow to mark B (front tyres on B), hands off the stick's sides; stand 2 s; pivot round, drive back to A, pivot to face 11 again. Three approaches in all | that each approach is straight (no trim on the stick); the camera shows tag 11 the whole way | three approaches, each straight, tag 11 in view to B | |
| A4 | back to S, facing tag 10, still 3 s | Finish anchor pass (confirm) | the report under the buttons: "Correction of 20261113-090000 with 1 anchor pass(es)", the loop closure before and after, each tag: position +/- mm, facing +/- deg, WRITTEN or why not | tag 11 WRITTEN (facing measured; 1-sigma within its limit, about 120 mm at 4.9 m; facing 1-sigma under 2.5 deg); 12 and 13 WRITTEN again. Within about 5 s | synthetic: tag 11 facing 90.5 for 90, 24 mm off, WRITTEN |
| A5 | car at S | `robotctl.py landmarks` | tag 11 measured, with the report's numbers | there | |
| B1 | car at S, anchored | chooser: Check drive; Start check drive | the mapping row: "Check drive <id>" | starts | |
| B2 | the living room | the tag 11 leg: pivot to face tag 11, drive at slow to about 1.5 m from it (just past mark A), stop 2 s, pivot away | the page's camera shows 11 | | |
| B3 | the route out | hallway, family area (tag 12 in view as you pass, as in stage 4), kitchen; slow, med on the open stretches if you like | stops you did not ask for (the note) | no touches | |
| B4 | the kitchen | three laps round the island the same way, at slow; then a pass by tag 13 head-on if the loop allows | how each lap went; where the link light went red | three laps, no touches | |
| B5 | the route back | back the same way (past 12, through the hallway) to S, facing tag 10 about 1.2 m out; stand still 3 s | | the camera sees tag 10 | |
| B6 | car at S | Finish check drive (confirm) | the report: the loop closure and the repeat passes | the report within a few seconds; "nothing written" | check drive: graph untouched |
| C1 | car at S | End on the page. `check_s5_validation.py` | the checker | ALL PASS (below) | |
| C2 | | `map_session.py camyaw <anchor pass id>` | the yaw of each approach; the median and spread | reported, not judged: write down the median and the spread. Three within 2 deg of each other: the camera yaw is consistent (docs/history.md, 2026-11-13) | synthetic 2.0 deg: 1.3 to 1.4 solved in the graph |
| C3 | | `demo_down.sh` | | | |

Part D (the fixed robotd, 2026-11-13; one setup: the house as for part B, car at S facing tag 10). Never pick the
car up during a drive; if you must, put it back at S facing tag 10 and stand 3 s before driving on (the still window
re-places it).

| # | Setup | Moves | Measure | Pass mark | Fake / replay |
|---|---|---|---|---|---|
| D0 | car at S, still | `demo_up.sh --joystick --max-speed 420`; `demo_status.sh` | `live anchors: off`; no CAMERA STALLED | as said | |
| D1 | car at S, 3 s still | Start check drive; part B's route (B2 to B5) at slow, med on the open stretches | | no touches | |
| D2 | car at S, 3 s still | Finish; `check_s5_validation.py`; `grep -c pose_set_skipped ~/runs/<run>/robotd.log` | loop closure; `tag_seen` lines for tag 10 on the return: `raw` h minus `pose` h | loop closure under 400 mm and 6 deg (tag 10 only; the fixed replay with tag 10 only: 184 mm) | replay home only: 184 mm |
| D3 | CHANGE: car at S. `pi/config/pose_filter.yaml`: `live_anchors: true`; `demo_down.sh`, `demo_up.sh --joystick --max-speed 420` | none | `demo_status.sh`: `live anchors: on` | on | |
| D4 | car at S, 3 s still | the same Check drive as D1 | | no touches | |
| D5 | car at S, 3 s still | Finish; `check_s5_validation.py`; `grep anchor_refused ~/runs/<run>/robotd.log \| head` | all criteria; how many anchor corrections the guard refused | ALL PASS (below). Refusals: say how many and which tag | guard: tests refuse a facing 180 off |
| D6 | | set `live_anchors` back as D5 says: true only if D5 passed; `demo_down.sh` | | | |

`check_s5_validation.py` (exit_criteria.yaml s5_validation; first marks, set them from this drive):

| Criterion | Pass mark |
|---|---|
| anchors live | tags 11, 12 and 13 each corrected the pose at least 3 times during the Check drive |
| drive | at least 25 m, at least 2 visits to tag 10 |
| loop closure | at tag 10 on the return: at most 200 mm and 4 deg (stage 4 without anchors: 704 mm, 7.1 deg) |
| repeat passes | at least 5 m of repeat passes (out and back, the laps), 90% of them within 200 mm |
| anchor visits | each anchor's position from each visit (on robotd's live pose) within 150 mm of the others |

If tag 11 is not written at A4, the report says why: fewer than 5 sightings near enough (the approaches did not get
within 2 m, or the tag did not decode: daylight glare), or a 1-sigma over the limit (do one more Anchor pass: every
pass against the same session is added). If a criterion of the Check drive fails by a little and the map still looks
right, the marks are first guesses: say which, with the numbers.

## Logs

- The two session folders: `~/maps/<id>/` (session.json kind anchors or check, base 20261113-090000).
- The correction: `~/runs/maps/20261113-090000/correction/` (correction.json, map_corrected.png with the pass's trail
  in a thin line), and house_graph.json version + 1 with `anchor_sessions`.
- robotd.log: `mapping_start session= kind=`, `mapping_finish session= kind= written=`, `map_change tag=11`, and the
  pose resets from the anchors (`pose_reset src=tag11`, `tag12`, `tag13`).
