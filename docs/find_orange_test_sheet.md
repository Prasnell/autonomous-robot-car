# Find the orange (Demo 3), afternoon test sheet, 2026-10-31

Superseded for the demo by docs/find_ball_test_sheet.md (2026-11-02): the demo finds a ball, not an orange.

Firmware 2.4.0-gyro (2.4.1-gyro once flashed: the gyro TURN fix), wheel set B (2.062 ticks/mm, saved 2026-10-31), after the calibration day (docs/calibration_day_test_sheet.md),
branch `find`. Goal for Sunday's video: "P3R3, find the orange" by voice: the car scans the room, finds the orange
with YOLO, drives to it and stops 50 to 100 mm short of it, centred.

Five parts, in this order, each physical setup done once:

| Part | What | Robot software | Setup |
|---|---|---|---|
| A | "go home" around the boxes, by voice, 3 runs (docs/pose_filter_test_sheet.md, updated for 2.4.0 and set B) | demo_up --yolo | home box, tissue boxes A and B |
| R | a 5-minute recording with an orange (recorded data for replays) | robotd stopped | open floor, the orange |
| B | the YOLO live check: the orange at 0.5 to 2.0 m, ahead and 20 deg left and right, then the range | robotd stopped | the B marks |
| C | approach_object, 3 of 3 from about 1 m | demo_up --yolo | the B marks (1 m) |
| D | "find the orange" by voice, 3 runs and one with no orange | demo_up --yolo (same) | open floor, the orange moved |

How far approach_object can start from: nearest about 0.25 m from the front tyres to the orange (the camera sees no
floor nearer than about 29 cm from the lens with its 2.85 deg pitch; the simulation arrives from 0.25 m). Furthest: the longest range part B
measures (YOLO's limit on a 75 mm orange at 640x360; the ground plane is good to 2.5 m; the simulation arrives from
1.9 m). Until part B says otherwise, plan on 1.5 m.

## Setup card

```
Room:   hardwood only, never carpet. One room, lit as for the video (ceiling lights on, curtains as they will be).
        AREA 1 (part A): the home box against the wall, 3.5 m out along its centre line and 1.2 m each side clear.
        AREA 2 (parts R, B, C, D): 4.5 m of open floor straight ahead of a start line, 0.8 m each side at 2 m,
        nothing else orange or round on the floor. Areas 1 and 2 may overlap: take the tissue boxes away after A.
Props:  home box (400 mm or taller, light, flat face) with tag 10 (163 mm) centred, its centre 280 mm up
        (tags.yaml height_mm: 280; measure it, fix the tape, not the file). Tissue boxes A and B (about 230 mm
        tall, light). ONE orange (about 75 mm). Painter's tape, a tape measure, a pen. E-stop.
Power:  LiPo at least 11.1 V at the start, stop and charge at 10.5 V. Pi on the power bank (at least 50%) for the
        whole afternoon, no cables; SSH from the Mac. Changing the Pi's supply means sudo shutdown now first.
Voice:  daytime: demo_up's 80%; the tests' own runs stay at 20% (amixer -c UACDemoV10 sset PCM 20%).

AREA 1 (part A, top view, the car faces the box, up the page; left = the car's left):

         +---------------------------------+   wall
         |   HOME BOX       [tag 10]       |   box face = 0 m
         +----------------+----------------+
                          + 0.5 m
                          + 1.0 m
                          |   [B]              B  tissue box B: centre 1.25 m, 13 cm right of the line
                          + 1.5 m
                          + 2.0 m
                  [A]     |                    A  tissue box A: centre 2.30 m, 9 cm left of the line
                          + 2.5 m
                     P    + 3.0 m              P  floor start for every "go home"
  Gaps: front of the front tyres straight to the box face.

AREA 2 (parts R, B, C, D, top view; distances from the FRONT TYRES' middle, side marks 20 deg at the lens, 35 mm
behind the tyres, so (d + 35) x tan 20 to the side: 195, 377, 559, 741 mm):

                         left 741         x 2000 axis          x right 741
                                         x 4000 / 3500 / 3000 / 2750 / 2500 / 2250   range steps, on the axis
                    left 559   x         x 1500                x   right 559
              left 377   x               x 1000                     x   right 377
         left 195  x                     x 500                          x   right 195
                                       [car]  front tyres on the START LINE, square to the axis
  Tape the AXIS first (4 m straight ahead from the middle of the front tyres), then the marks square to it.
  The orange's MIDDLE goes over a mark. Part D uses the same start line and any spot within 1.5 m of it.

SESSION ORDER
  0. git pull on the branch find, demo_up --yolo                  Pi on the power bank
  A. go home around the boxes, 3 runs                             AREA 1
     CHANGE: tissue boxes and home box away (or out of AREA 2); demo_down
  R. 5-minute recording with the orange                           AREA 2, robotd stopped
  B. YOLO live check (marks taped in R's place)                   AREA 2, robotd stopped
     CHANGE: demo_up --yolo
  C. approach_object 3 of 3 from 1 m (on the B marks)             AREA 2
  D. "find the orange" by voice, 3 runs + one without             AREA 2
```

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark | Time |
|---|---|---|---|---|---|---|---|
| A0 preflight and pose gate | stand at 1.5 m in AREA 1, facing the box; then carried square to the 3.0 m mark (P) | only by hand | power bank | home box | demo_status; `pose_check --dist 1500`, carry, `pose_check --dist 3000`, robotd NOT restarted | all up, `fw=2.4.1-gyro`, `wheels=B wcal=1`, `imu=ok`; 1500: `heading: anchored`, RESULT PASS (h within 3 of 180); 3000: `heading: anchored (carried`, RESULT PASS (h within 3, x 3205 and y 0 within 80); YOLO on only for parts C and D | 7 min |
| A1 still | stand | no | power bank | home box | logs, 10 s still | `tag_seen mode=stationary`, pose steady (x, y within 30 mm, h within 2 deg) | 2 min |
| A2 path | stand | wheels only | power bank | home box | logs | follow_path arrives; only `held_path` during it; `tag_hold_end` capped | 3 min |
| A3 home, cold | **floor** at P, square on; demo_down, then demo_up there | yes, voice "go home" | power bank | **+ tissue boxes A and B** | front tyres to the box face | as A4; plus: the "closer first" line spoken, the car stops inside 2 m of the tag, a `why=stationary_anchor` line in robotd.log, no question asked | 7 min |
| A4, A5 home, warm | floor at P, carried back, robotd NOT restarted | yes, voice "go home" | power bank | tissue boxes A and B | front tyres to the box face | follow_path and go_home arrive, gap 50 to 100 mm, no Tier 0, boxes untouched; 2 of 2 | 10 min |
| R1 record | AREA 2, start line; then carried | only by hand | power bank | the orange | 5 minutes of frames, YOLO, ToF and the gyro heading | none: the recording itself | 8 min |
| B1 marks | start line | no | power bank | tape | the axis, 12 marks, 6 range marks | none | 10 min |
| B2 grid | start line, never touched | no | power bank | the orange | yolo_check, 3 s per mark | detected on half the frames, bearing within 5 deg; side marks: distance within 20% | 8 min |
| B3 range | start line | no | power bank | the orange | outward from 2.25 m until missed | reported: the longest range | 3 min |
| C1 to C3 approach | start line, square to the axis (carried back each time) | yes, creep and slow | power bank | the orange on ahead 1000, left 1000, right 1000 | tape: front tyres to the orange's near side; the orange's middle from the car's centre line | arrived, gap 50 to 100 mm, centred within 30 mm, the orange not touched; 3 of 3 | 10 min |
| D1 to D3 find | start line, square to the axis | yes | power bank | the orange placed out of view (D1 behind left 1.2 m, D2 right 1.0 m, D3 ahead-left 1.5 m) | as C; the plan spoken once; the spoken result | scan complete, arrived, 50 to 100 mm, centred within 30 mm; one sentence of plan; 3 of 3 | 15 min |
| D4 none | start line | the scan only | power bank | no orange | the spoken result | "could not find it"; nothing moves after the scan | 3 min |

## 0. Before the afternoon (Pi on the power bank)

```
cd ~/llm-robot-car && git fetch && git checkout find && git pull
pi/tools/demo_up.sh --yolo                       # robotd in the YOLO venv: up to 30 s; prints "YOLO on"
pi/tools/demo_status.sh
python3 pi/tools/robotctl.py status              # fw 2.4.1-gyro, tags_visible, vision.objects 1
```

## Part A: go home around the boxes

docs/pose_filter_test_sheet.md, the same room, boxes and positions, with these changes for 2.4.0 and set B:

- The car is on set B: the camera and the ToF sit 3 mm higher (pi/config/wheels.yaml), the encoders count 2.062
  ticks/mm (`WHEELS CAL B 2.062`, 2026-10-31; was 2.090). Nothing to change on the floor.
- fw 2.4.0: robotd's pose heading comes from the gyro (ST `hs=gyro`), so the tag mainly corrects position. go_home's
  DOCK final (UNTIL) now holds its heading on the gyro. follow_path is VEL, unchanged.
- Wheels up, the gyro sees no turn. So the old **w3 (a turn on the stand) is dropped**: with the IMU on, a TURN on the
  stand ends with EVT TIMEOUT on the wheel travel cap, by design. A2 (the path on the stand) still checks the hold and
  the release: the encoders say the car drove, the tag says it did not.
- YOLO runs in the same robotd (demo_up --yolo). The tag loop's rate should not drop below about 8 Hz: `status`
  shows `vision.frames` climbing about 10 a second.

A0, the pose gate (car on its stand, still; robotd from demo_up, which also runs it for every later step):

```
pi/tools/demo_up.sh                              # car on the stand, front tyres on the 1.5 m tape line, square on
python3 pi/tools/pose_check.py --dist 1500       # heading: anchored ... RESULT: PASS
# carry the car, square on, to the 3.0 m mark (P). Do NOT restart robotd (no demo_down / demo_up, no reboot)
python3 pi/tools/pose_check.py --dist 3000       # heading: anchored (carried ...) ... RESULT: PASS
```

The heading is set only within 2 m of the tag (tag 10's angle reads well only that near). At 3.0 m the gyro carries
the heading, and the tag corrects the position only, at that heading. Do not restart robotd during A0: the 3000
check needs the heading from the 1.5 m anchor.

A0 to A2 on the stand at 1.5 m, A3 to A5 on the floor at P with both tissue boxes down (CHANGE: stand to floor and
the boxes down, together).

- **A3, cold start** (2026-11-01, robot/approach.py): with the car at P, `pi/tools/demo_down.sh`, then
  `pi/tools/demo_up.sh`. The heading is unknown (tag 10 is 3 m away). Say "go home". The car says a short line
  ("I'm too far to be sure which way I'm facing, so I'll get a bit closer first"), drives a frame=car path past box
  A to a spot about 1.7 m from the tag facing it, stands still until the heading anchors (a few seconds), then plans
  round box B and docks. It asks only at a dead end (no clear spot, the tag hidden from every spot); in A3 that is a
  FAIL.
- **A4 and A5, warm**: after each run carry the car back to P, square on, wait 3 s. **Do not restart robotd** (no
  demo_down / demo_up, no reboot): the heading carries on the gyro, and the strategist plans round both boxes from
  P directly. Say "go home".

```
python3 pi/tools/robotctl.py follow_path waypoints='[[500,0],[1000,150]]' frame=car     # A2, on the stand
R=$(ls -td ~/runs/*-demo | head -1)
grep -E " (tag_hold|tag_hold_end|pose_reset|behavior_start|behavior_end) " $R/robotd.log | tail -20
grep -E " (anchor_plan|approach_anchor) |why=stationary_anchor" $R/robotd.log | tail -5        # A3: the spot, the anchor
grep "event=complete" ~/robot_state/voice_adapter.log | tail -1                          # reason=... why=...
```

Pass for A3 (cold): the "closer first" line spoken; the first follow_path is frame=car to the spot and its result says
`heading: anchored`; the car stopped inside 2 m of the tag (robotd.log `anchor_plan ... r=1700` or so, then
`approach_anchor result=anchored`); a `why=stationary_anchor` line; no question; then as A4.

Pass for each of A4 and A5 (as docs/pose_filter_test_sheet.md f1 to f3): the plan spoken once; follow_path ends
`why=arrived` with only `held_path` sightings during it; go_home `result=done`; the gap 50 to 100 mm by tape; no
`tier0`; both tissue boxes untouched; the voice record `reason=arrived why=arrived`.

CHANGE after A5: the tissue boxes away, the home box out of AREA 2 (or the orange's runs face away from it). Then
`pi/tools/demo_down.sh`: parts R and B open the serial link themselves.

## Part R: a 5-minute recording with the orange

None of the clips in ~/runs show fruit (checked 2026-10-30: people, a couch, chairs, a TV). This recording gives
replays an orange: the detector's real misses, confidences and distances on our camera. record.py saves every frame
at 10 Hz with YOLO, the ToF and the ESP32's pose (its heading from the gyro), so a turn by hand is a scan.

Car at the start line in AREA 2, robotd stopped. In the five minutes (a timer helps):

| Minutes | Car | The orange |
|---|---|---|
| 0 to 2 | still on the start line | moved every 15 s: 0.4, 0.7, 1.0, 1.5, 2.0 m ahead, then 1 m at about 30 deg left and right, then 1 m half behind a chair or table leg |
| 2 to 4 | lifted and turned on the spot by hand, 45 deg at a time, set down for 2 s each, twice round | still, 1.2 m from the car's spot |
| 4 to 5 | still, facing it | 0.3 m ahead, then rolled slowly from 1.5 m to 0.3 m along the axis |

```
pi/tools/vpython pi/tools/record.py --seconds 300 --vision --tag s09orange
```

Afterwards tell Claude Code the run ID: it becomes a replay ("an orange in the room") beside the "no orange" one.

## Part B: YOLO live check

The car stands still; the orange is moved between the taped marks. `pi/tools/yolo_check.py` (YOLO venv) runs the
real detector on the camera, 3 s per mark, and judges each: detected on at least half the frames, the bearing within
5 degrees, and at the side marks (outside the ToF's centre cone) the ground-plane distance within 20% of the true
lens-to-orange distance. Straight ahead the distance is reported (the ToF may cover it). Then it walks the orange
outward from 2.25 m until it is missed: the longest range. Every frame is saved (recorded data). robotd must be
stopped: the tool opens the serial link for the ToF.

```
pi/tools/vpython pi/tools/yolo_check.py           # Enter at each SETUP when the orange is on the mark; s skips one
python3 pi/tools/yolo_check.py --analyze <run>    # the verdict again, any time
```

A side mark failing on distance means the ground plane is off (the camera pitch, the camera height for set B, the
lens calibration): tell Claude Code before part C. With the pitch right (2.85 deg, docs/measurements.md) every mark
reads within about 5% at 0.5 and 1.0 m and within about 10% at 1.5 and 2.0 m. Without it (a level camera) they read
23% short at 0.5 m, 37% at 1 m, 46% at 1.5 m and 53% at 2 m.

## Part C: approach_object, 3 of 3 from about 1 m

CHANGE: `pi/tools/demo_up.sh --yolo` (robotd back). The car on the start line, square to the axis, E-stop in hand.
The orange on a B mark at 1 m: C1 on `ahead 1000`, C2 on `left 1000`, C3 on `right 1000` (20 deg off: a turn first,
or steering only). Carry the car back to the start line between runs and wait 3 s (the gyro bias).

```
python3 pi/tools/robotctl.py world_state | grep -A3 visible        # orange listed (src yolo_ground)
python3 pi/tools/robotctl.py approach_object label=orange          # blocks until it stops (up to about a minute)
R=$(ls -td ~/runs/*-demo | head -1)
grep "approach_object event=" $R/controller.log | grep -E "start|measured|end"
```

Measure after each run, before touching anything:
- gap: from the front of the front tyres (their middle) straight ahead to the orange's near side;
- centred: the orange's middle from the car's centre line (sideways), left or right.

| Run | Pass |
|---|---|
| C1 to C3 | result `arrived: true`; gap 50 to 100 mm by tape; centred within 30 mm; the orange not pushed; no `tier0`; the result's `gap_mm` within 25 mm of the tape |

Write down for each: the result's `gap_mm`, `offset_mm`, `measured` and `phases`, and the tape numbers. If a run
fails, keep the run folder and write down `why` and `detail`; ask for a fresh log before changing anything.

## Part D: "find the orange" by voice

Same robotd. The car on the start line, square to the axis; clear 40 cm all round it (the scan pivots in place,
the corners swing out). The orange where the camera cannot see it from the start, on the floor:

| Run | The orange |
|---|---|
| D1 | behind the car on its left: 1.2 m from the front tyres' start position, about 140 deg left |
| D2 | to the car's right: 1.0 m, about 90 deg right |
| D3 | ahead-left, out of the picture's edge: 1.5 m, about 55 deg left |
| D4 | no orange in the room (taken out of AREA 2 and out of sight) |

Say "P3R3, find the orange" on the remote. Then measure as in part C (gap and centred) before touching anything,
and carry the car back to the start line.

| Check | Pass | Where |
|---|---|---|
| the plan | spoken once, one sentence, before it moves ("I'll look around for the orange, then drive up to it.") | the speaker |
| the scan | one full turn, slow; `scan_360 event=end why=done`; the orange in its objects | controller.log, robotd.log |
| the contact sheet | the orange boxed on its best frame | `ls -t $R/scans/ | head -1`, copy to the Mac |
| the approach | `arrived`, gap 50 to 100 mm, centred within 30 mm, the orange not pushed | tape, robotd.log |
| the answer | one or two sentences: where it is, about how far | the remote |
| D4 | "I looked all round but couldn't see an orange", nothing moves after the scan, status failed | the remote, voice_adapter.log |

```
R=$(ls -td ~/runs/*-demo | head -1)
grep -E "scan_360 event=(start|object|end)|approach_object event=(start|measured|end)" $R/controller.log | tail -12
grep "event=complete" ~/robot_state/voice_adapter.log | tail -1
scp -r pi@<pi-hostname>.local:$R/scans .            # (Mac) the contact sheets
```

## Command order for the afternoon

```
# 0
cd ~/llm-robot-car && git fetch && git checkout find && git pull
pi/tools/demo_up.sh --yolo
# A (AREA 1): A0 to A2 on the stand, then CHANGE to the floor with the boxes; "go home" by voice x 3
python3 pi/tools/robotctl.py follow_path waypoints='[[500,0],[1000,150]]' frame=car
# CHANGE: boxes away
pi/tools/demo_down.sh
# R (AREA 2)
pi/tools/vpython pi/tools/record.py --seconds 300 --vision --tag s09orange
# B (AREA 2, marks)
pi/tools/vpython pi/tools/yolo_check.py
# CHANGE
pi/tools/demo_up.sh --yolo
# C (on the B marks at 1 m) x 3
python3 pi/tools/robotctl.py approach_object label=orange
# D: "P3R3, find the orange" by voice x 3, then once with no orange
pi/tools/demo_down.sh                            # at the end
```
