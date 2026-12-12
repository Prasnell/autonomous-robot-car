# Evening floor session: stage 7 navigation, repeat with direct driving, about 50 minutes (2026-11-19 on)

One sheet, in order, for one person. Five trips from home, each followed by go_home: piano, coffee table, living room
couch, family area couch, island. The island's way home passes a dining chair pulled out beside it, the way one stood
on 2026-11-19: the car must go round it and carry on home, nobody touching it.

What changed since the 2026-11-19 session (run 20261119-090000-demo): inside a zone the car now drives straight to
the target or to the next doorway, with go_home's avoidance, kept within 600 mm either side of the straight line
(navigation.yaml `direct_corridor_mm`). The recorded trail is only driven near zone changes and through the hallway.
No more out toward tag 11 first. Every position check is on the rear axle. A trail point blocked by something just
past it is passed or skipped, never orbited. A drive that strays further than 1.2 m from its route stops with
`lost_route`. No firmware change: fw 2.4.4-gscale with IMU SCALE 0.994 saved.

Measuring is one thing per trip, nothing taped in map coordinates and no tape measure at all: robotd saves a camera
frame when the car stops (`frame` in the result), and you judge "landmark in the middle third of the frame: yes or
no". The rest comes from the results.

## Setup card

| | |
|---|---|
| Room | Living room hardwood (home, the piano, the coffee table, the living room couch), the hallway and family area hardwood, the dining area and the kitchen tile. Never carpet: roll back any rug in the car's way. If a rug cannot move, stop and have Claude review the route first |
| Area | The floor between home and each target clear at the car's height (loose objects, cables, people, pets), about 1.2 m either side of the straight line from home to the target in the living room; the hallway clear end to end. Do not move the mapped furniture |
| Props | One dining chair (light-coloured if you have one; the ToF can miss black), pulled out from the dining table as on 2026-11-19 (below). E-stop. No boxes, no tape |
| Light | Room lights on, as every evening |
| Car | Wheel set B, on the floor throughout. fw 2.4.4-gscale, IMU SCALE 0.994 saved |
| Pi power | The power bank on the car for everything; drivetrain on the charged 3S. Nothing changes all session |
| robotd | `demo_down.sh` then `demo_up.sh --max-speed 420` to pick up the new code; after 21:00 `demo_up.sh --max-speed 420 --quiet`. Live anchors off. Graph house-graph/1 version 7 |
| Laptop | Off the floor: ssh to the Pi for the commands, the measurements file, and the end frames (`scp`) |

```text
LIVING ROOM (hardwood)                          HALLWAY      FAMILY AREA         DINING AREA      KITCHEN (tile)
+------------------------------------------+  +--------+   +--------------+   +--------------+  +-------------+
| tag 10 on the wall                       |  |        |   |   couch C2   |   | table        |  | island I    |
|  |<-75 mm->[car] docked at H, facing it  |==| trail  |===|              |===|  [ch] chair  |==|             |
|      \  straight to the hallway's trail  |  | only   |   |  straight    |   |  pulled out  |  |             |
|       \                                  |  +--------+   +--------------+   |  about 30 cm |  +-------------+
|  piano P: straight out from tag 10,      |                                  +--------------+
|  about 3.9 m                             |
|  coffee table T: about 3.1 m, to the side|
|  couch C1: about 4.3 m, past the armchair|
+------------------------------------------+
H: docked, front tyres 75 mm from the wall under tag 10. go_home ends there; every trip starts there.
[ch]: the chair nearest the family area at the dining table's end, pulled out about 30 cm into the walkway, where the
2026-11-19 return met one. Leave it there for the island trip and its go_home.
```

What the trips should look like, from the fake (2026-11-19: the living room wall with tag 10 on it, no other walls, no
baseboard yet; pivots are TURN
commands; the 2026-11-19 floor run's numbers in brackets):

| Target (key) | Route out | Pivots out, home | Sim time out, home | go_home |
|---|---|---|---|---|
| piano (`piano`) | 2.5 m direct (3.3 m trail) | 3, 4 (6, 4) | 16 s, 17 s (31 s, 17 s) | direct (in view of tag 10) |
| coffee table (`coffee_table`) | 1.8 m direct (1.9 m) | 3, 3 (3, 2) | 13 s, 18 s (20 s, 16 s) | straight to 1.2 m out on tag 10's normal, then docks |
| living room couch (`living_couch`) | 2.9 m direct (2.8 m trail, stopped 1.8 m out) | 2, 5 (not run) | 15 s, 20 s | direct |
| couch in the family area (`family_couch`) | 8.5 m (12.8 m) | 7, 7 (15, 10) | 40 s, 44 s (75 s, 67 s) | the way back: straight, hallway trail, straight |
| island (`island`), chair out | 13.0 m (16.7 m) | 9, 11; with the chair 12 (18; home failed) | 60 s, 65 s; with the chair 65 s (95 s; failed) | the way back, round the chair |

Not faults:

- Every trip starts with a short back-up (about 110 mm, creep) off the wall, then one pivot to face the way out. To
  the family area and the island that pivot may go the long way round (about 236 deg left instead of 124 right):
  after the back-up off the wall the ToF reads the wall right at the pivot's limit, and the short way keeps it in
  view longer (controller.log `event=pivot_other_way`). One pivot either way, about 3 s longer.
- In the living room the car drives straight, steering gently; it pivots only where it changes direction (at the
  hallway's trail, at each zone change, and to face the landmark at the end if it is more than 6 deg off).
- Near a trail bend the car stops with its front tyres on the bend and pivots there (it no longer drives its rear
  axle onto the bend). It may cut a bend's corner by up to about 150 mm.
- At the chair it slows, may pivot once to a side and drives round, then turns back to its line. It may leave the
  600 mm corridor on that side only. One back-up at most.
- go_home after the coffee table drives straight to about 1.2 m out in front of tag 10, turns to face it, then docks.
  After the piano and the living room couch it looks round (a few creep pivots) and docks directly.

## Ordered steps

Clock times are from the start. One physical setup per row; a CHANGE row waits until it is done.

| Step, clock | Setup | Moves | Power | Props | What to measure | Pass mark |
|---|---|---|---|---|---|---|
| 0, 0:00-0:05 | Car still on the floor, robotd down (`demo_down.sh`) | none | Power bank and 3S on | Chair still at the table | `cp -a ~/robot_state ~/robot_state_backups/$(date +%Y%m%d-%H%M)-before-s07b` | Backup there |
| 1, 0:05-0:09 | Living room: car 1.2 m out facing tag 10, still; the floor to home clear | `demo_up.sh --max-speed 420` (`--quiet` after 21:00); `demo_status.sh`; `robotctl.py status`; then `robotctl.py go_home` | Same | E-stop | robotd.log `connected fw=2.4.4-gscale ... gscale=0.994`, `pi_health`; live anchors off; graph v7; the run id | All as stated; docked at H |
| 2, 0:09-0:14 | Living room, docked at H | `robotctl.py go_to_landmark landmark_id=piano`; look at the frame; `robotctl.py go_home` | Same | none | Middle third yes/no; the result's row fields; go_home `arrived` | Checker per run (below) |
| 3, 0:14-0:19 | Living room, docked at H | `go_to_landmark 'landmark_id=coffee table'`; frame; `go_home` | Same | none | As step 2; go_home's `trail.why` arrived | Checker per run |
| 4, 0:19-0:24 | Living room, docked at H | `go_to_landmark 'landmark_id=couch in the living room'`; frame; `go_home` | Same | none | As step 2; the picked couch is the living room one | Checker per run |
| 5, 0:24-0:34 | CHANGE family area: walk the hallway and clear it. Car docked at H | `go_to_landmark 'landmark_id=couch in the family area'`; frame; `go_home` | Same | none | As step 2; the picked couch is the family area one | Checker per run |
| 6, 0:34-0:46 | CHANGE dining area: pull the chair [ch] out about 30 cm as in the sketch; clear the rest of the island route. Car docked at H | `go_to_landmark landmark_id=island`; frame; `go_home` | Same | Chair out | As step 2; on the way home controller.log shows the chair (`event=drive ... blk=` in the dining area) and the car going round it; nobody moves the chair | Checker per run; go_home arrived |
| 7, 0:46-0:50 | Laptop, car docked and still. Push the chair back | none | Same | Measurements file | `check_s7_navigation.py s07_run2.json`, saved as `s07_run2.txt` | Per run PASS; drift lines read (below) |

A STOP or intervention means that run failed: keep its logs, write down what happened, have Claude review before
retrying. A result `why` of `lost_route`, `no_progress`, `dead_end` or `back_limit` is the same: the car stopped by
itself; leave it where it is, note where, and send the run id. Leave the car docked between trips: go_home's dock is
the next trip's start.

## Per trip: the frame and the result

1. The go_to_landmark result ends with `frame` (a JPEG in the run folder's images/, taken once the car has settled).
   Copy it to the laptop and look: `scp pi@<pi-hostname>.local:<frame path> . && open <file name>`. Is the landmark's
   middle in the middle third of the picture (left to right)? `middle_third`: true or false.
2. From the same result: `elapsed_ms` (as seconds), `bearing_error_deg`, `max_speed_mm_s`, `tier0`, and for Claude
   `route_mm`, `pivots`, `skipped_points`, `stages`. Then go_home, and `home_arrived` from its `arrived`.

Save every run, bad ones too, as `s07_run2.json`. `run_id` is robotd's run id (`robotctl.py status`): the checker
reads that run's logs for the drift.

```json
{
  "runs": [
    {"target": "piano", "run_id": "replace-with-robotd-run-id", "arrived": true, "stopped": true,
     "middle_third": true, "bearing_error_deg": 2.4, "elapsed_s": 18, "tier0": 0, "max_speed_mm_s": 420,
     "home_arrived": true, "blocked": false, "recovered": false}
  ],
  "refusals": []
}
```

## The checker

```bash
python3 pi/tools/check_s7_navigation.py s07_run2.json
```

Per run (exit_criteria.yaml `s7_navigation`): arrived and stopped; `bearing` the frame's middle third and the
result's bearing error within `bearing_error_max_deg`; time, Tier 0 and speed within their marks; `go_home docked`
when the row has `home_arrived`. No tape: the tyre-gap check runs only for a row that has `tyre_gap_mm`.

This is the second stage 7 session. Expect these FAIL lines: `living_couch repeats` (its first run tonight), `blocked
recovery`, `refused unknown_landmark`, `refused teleop_active` (not part of tonight).

The drift lines (INFO or WARN, never FAIL) are the gyro scale check: per trip the pose error at tag 10 over the
metres driven, against the anchors-off baseline Check drive 20261114-090000 (fw 2.4.1, scale 1.0: 1216 mm and -5.6
deg over 65.1 m, 18.7 mm/m and -0.086 deg/m), then pooled. Write the pooled mm/m and deg/m next to the baseline's.

## Camera

The 2026-11-19 run lost the camera 24 times, almost always just as the motors started (docs/history.md,
2026-11-19). robotd now logs `pi_health` at start, `pi_temp_c`, `pi_throttled` and `pi_5v` on every `health` line,
`pi_power` when the Pi's throttle flags change, and the kernel's USB lines after each `camera_stall`. Before the
session: reseat the camera's USB plug at both ends, route its cable away from the motor leads and the DRV8871s, and
clip a ferrite on it if you have one. Note in the measurements file what you changed.

## Logs

- The demo_up run folder `~/runs/<run>-demo/`: robotd.log, controller.log (`event=plan`, `drive`, `refused`, `skip`,
  `recover`), planner.jsonl (one `route/1` record per trip and per way back), bridge.log, images/ with the end frames;
  `s07_run2.json`, `s07_run2.txt`.

No stage 8 spin-and-look, scan_360 or approach_object in these runs. The fake does not establish floor acceptance.
