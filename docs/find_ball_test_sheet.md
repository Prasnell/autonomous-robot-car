# Find the ball (Demo 3), evening test sheet, 2026-11-02

Replaces docs/find_orange_test_sheet.md for the demo: YOLO did not see the 75 mm orange as an orange past about
0.7 m, and yolo26s sees a ball as sports ball out to 1.5 m (analysis of runs 20261102-090100, -090200 and
-090300-s08rec). Firmware 2.4.1-gyro, wheel set B, branch `find`, robotd with yolo26s (pi/config/vision.yaml).
Goal: "P3R3, find the ball" by voice: the car scans the room, finds the ball, drives to it and stops 50 to 100 mm
short of it, centred, without touching it (a ball rolls).

Three parts, in this order, each physical setup done once:

| Part | What | Robot software | Setup |
|---|---|---|---|
| B | the ball check: a 30 s recording, each ball at 1.0 and 1.5 m straight ahead | robotd stopped | AREA 2, the marks |
| C | approach_object, 3 of 3 from about 1 m | demo_up --yolo | the same marks |
| D | "find the ball" by voice, 3 runs and one with no ball | demo_up --yolo (same) | open floor, the ball moved |

Search radius: 1.5 m from the start line. Past that yolo26s missed the ball most of the time (1.5 to 2.5 m:
2 of 23 frames in the analysis), so D never puts it further out.

## Setup card

```
Room:   hardwood only, never carpet (the tan bamboo floor). Ceiling lights on, curtains as they will be.
        AREA 2: 2.5 m of open floor straight ahead of a start line, 0.8 m each side at 1.5 m, and 40 cm clear
        all round the car (the scan pivots in place). Nothing else round on the floor; the orange out of the room.
Props:  TWO balls: the neon yellow ball and the white pickleball (about 74 mm). Painter's tape, a tape measure,
        a pen, a phone timer. E-stop. The home box is not needed tonight (keep it out of AREA 2).
Power:  LiPo at least 11.1 V at the start, stop and charge at 10.5 V. Pi on the power bank (at least 50%), no
        cables; SSH from the Mac. Changing the Pi's supply means sudo shutdown now first.
Voice:  before 21:00 demo_up's normal volume; from 21:00 (quiet hours) demo_up --quiet (15%).

AREA 2 (top view, the car faces up the page; distances from the FRONT TYRES' middle to the ball's MIDDLE):

                               x  ahead 1500                       B: 7.5 to 15 s and 22.5 to 30 s
                               |
          left 1000  x         x  ahead 1000         x  right 1000  B: 0 to 7.5 s and 15 to 22.5 s; C1 ahead,
                               |                                    C2 left, C3 right
                               |
                             [car]   front tyres on the START LINE, square to the axis

  left and right 1000: 20 deg off at the lens, 1000 ahead and 377 mm to the side of the axis.
  D1: 1.2 m behind on the left (about 140 deg). D2: 1.0 m on the right (90 deg). D3: 1.5 m ahead-left (55 deg).
  Tape the AXIS first (1.5 m straight ahead from the middle of the front tyres), then the marks square to it.

SESSION ORDER
  0. git pull on find; demo_down (robotd off for B)             Pi on the power bank
  B. 30 s recording, the balls on the axis marks                 robotd stopped, the car still
     CHANGE: demo_up --yolo (--quiet from 21:00)
  C. approach_object x 3 from 1 m                                the car moves (creep and slow)
  D. "find the ball" by voice x 3, then once with no ball        the car moves
```

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark | Time |
|---|---|---|---|---|---|---|---|
| 0 preflight | start line | no | power bank | none | git pull; demo_down | `git log -1` shows this sheet's commit | 3 min |
| B1 marks | start line | no | power bank | tape | the axis, 1000 and 1500 on it, left and right 1000 | none | 5 min |
| B2 ball check | start line, never touched | no | power bank | yellow, then white, on the axis marks | ball_check over the 30 s recording: per ball and mark, frames with sports ball straight ahead; lens to the ball's middle | each of the 4 windows PASS: on at least half its frames, distance within 20% | 3 min |
| C1 to C3 approach | start line, square to the axis (carried back each time) | yes, creep and slow | power bank | the white pickleball on ahead 1000 (C1), left 1000 (C2), right 1000 (C3) | tape: front tyres to the ball's near side; the ball's middle from the car's centre line | arrived, gap 50 to 100 mm, centred within 30 mm, the ball not touched (still on its mark); 3 of 3 | 10 min |
| D1 to D3 find | start line, square to the axis | yes | power bank | the white pickleball out of view (D1, D2, D3 above) | as C; the plan spoken once; the spoken answer | scan complete, arrived, 50 to 100 mm, centred within 30 mm, not touched, one sentence of plan, it says "ball"; 3 of 3 | 15 min |
| D4 none | start line | the scan only | power bank | no ball (both out of sight) | the spoken answer | "could not find it"; nothing moves after the scan | 3 min |

## 0. Before the evening

```
cd ~/llm-robot-car && git fetch && git checkout find && git pull
pi/tools/demo_down.sh                            # part B opens the serial link itself
```

## Part B: the ball check (30 s, robotd stopped)

The car still on the start line, never touched. Start a phone timer with the recording and move the ball at 7.5,
15 and 22.5 s; the first 1.5 s of each window is not judged (the ball being placed):

| Seconds | Ball, middle on the mark |
|---|---|
| 0 to 7.5 | neon yellow, ahead 1000 |
| 7.5 to 15 | neon yellow, ahead 1500 |
| 15 to 22.5 | white pickleball, ahead 1000 |
| 22.5 to 30 | white pickleball, ahead 1500 |

```
pi/tools/vpython pi/tools/record.py --seconds 30 --vision --tag ballcheck     # prints "YOLO: yolo26s_384x640_ncnn_model ..."
python3 pi/tools/ball_check.py $(ls -td ~/runs/*-ballcheck | head -1)
```

Pass: `RESULT: PASS`, each window `sports ball on` at least half its frames, `lens to middle` within 20% of the
`want` (the mark plus the 35 mm from the lens to the front tyres). Record.py runs at about 7 frames a second with
yolo26s, so a window has about 40 judged frames. If one ball fails at 1500 and the other passes, use the one that
passes for C and D and say which. If both fail at 1500, D3 moves in to 1.2 m. Tell Claude Code the run ID either way.

## Part C: approach_object, 3 of 3 from about 1 m

CHANGE: `pi/tools/demo_up.sh --yolo` (from 21:00: `pi/tools/demo_up.sh --yolo --quiet`). Then check the model and
the loop rate:

```
R=$(ls -td ~/runs/*-demo | head -1)
grep yolo_ready $R/robotd.log                    # model=yolo26s_384x640_ncnn_model imgsz=384x640
python3 pi/tools/robotctl.py status              # vision.model yolo26s...; vision.frames about 8 more a second
```

The car on the start line, square to the axis, E-stop in hand. The white pickleball on C1 `ahead 1000`, C2
`left 1000`, C3 `right 1000`. Carry the car back to the start line between runs and wait 3 s (the gyro bias).

```
python3 pi/tools/robotctl.py world_state | grep -A3 visible        # sports ball listed (src yolo_ground)
python3 pi/tools/robotctl.py approach_object label=ball            # blocks until it stops (up to about a minute)
grep "approach_object event=" $R/controller.log | grep -E "start|measured|end"
```

Measure after each run, before touching anything:
- gap: from the front of the front tyres (their middle) straight ahead to the ball's near side;
- centred: the ball's middle from the car's centre line (sideways), left or right;
- touched: the ball still on its tape mark.

| Run | Pass |
|---|---|
| C1 to C3 | result `arrived: true`, `label: sports ball`; gap 50 to 100 mm by tape; centred within 30 mm; the ball not moved; no `tier0`; the result's `gap_mm` within 25 mm of the tape |

Write down for each: the result's `gap_mm`, `offset_mm`, `measured` and `phases`, and the tape numbers. If a run
fails, keep the run folder and write down `why` and `detail`; ask for a fresh log before changing anything.

## Part D: "find the ball" by voice

Same robotd. The car on the start line, square to the axis, 40 cm clear all round. The white pickleball (or the
ball that passed B at 1500) on the floor where the camera cannot see it from the start: D1, D2, D3 as in the
sketch; D4 no ball in the room.

Say "P3R3, find the ball" on the remote. Then measure as in part C before touching anything, and carry the car back
to the start line.

| Check | Pass | Where |
|---|---|---|
| the plan | spoken once, one sentence, before it moves, about the ball | the speaker |
| the scan | one full turn, slow; `scan_360 event=end why=done`; a sports ball in its objects | controller.log |
| the contact sheet | the ball boxed (sports ball) on its best frame | `ls -t $R/scans/ \| head -1`, copy to the Mac |
| the approach | `arrived`, gap 50 to 100 mm, centred within 30 mm, the ball not moved | tape, controller.log |
| the answer | one or two sentences: where it is, about how far; it says "ball", not "sports ball" | the remote |
| D4 | "I looked all round but couldn't see a ball", nothing moves after the scan | the remote, voice_adapter.log |

```
grep -E "scan_360 event=(start|object|end)|approach_object event=(start|measured|end)" $R/controller.log | tail -12
grep "event=complete" ~/robot_state/voice_adapter.log | tail -1
scp -r pi@<pi-hostname>.local:$R/scans .            # (Mac) the contact sheets
```

## Command order for the evening

```
# 0
cd ~/llm-robot-car && git fetch && git checkout find && git pull
pi/tools/demo_down.sh
# B (robotd stopped, the car still; timer: move the ball at 7.5, 15, 22.5 s)
pi/tools/vpython pi/tools/record.py --seconds 30 --vision --tag ballcheck
python3 pi/tools/ball_check.py $(ls -td ~/runs/*-ballcheck | head -1)
# CHANGE
pi/tools/demo_up.sh --yolo                       # from 21:00: pi/tools/demo_up.sh --yolo --quiet
R=$(ls -td ~/runs/*-demo | head -1); grep yolo_ready $R/robotd.log
# C (white pickleball on ahead 1000, left 1000, right 1000) x 3
python3 pi/tools/robotctl.py approach_object label=ball
# D: "P3R3, find the ball" by voice x 3, then once with no ball
pi/tools/demo_down.sh                            # at the end
```
