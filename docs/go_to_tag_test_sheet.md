# go_to_tag demo: test sheet

Demo slice of stage 09, pulled ahead on 2026-10-24 for the demo video (a voice request on the remote, the car drives
to an AprilTag). Not stage 09's exit. Safety invariants unchanged. Code: `pi/robot/gototag.py` (the controller),
robotd's `--camera` vision loop and `go_to_tag` / `go_to_landmark` / `go_home` ops (docs/control.md), the MCP tools
`go_to_landmark` and `go_home` (docs/mcp.md).

Three steps, in order: record approach clips (the car does not move), wheels up, then the floor. Do not start a
step until the one before passes. E-stop in hand for steps 2 and 3.

## Setup card

**Room.** Hardwood only, never carpet. Clear floor at least 3.5 m out from the tag box and 1 m each side of the
line to it, nothing else in the ToF's view.

**Props.** The tag box: light-coloured cardboard (the ToF can miss black surfaces), its face flat and square to the
floor, heavy enough or against a wall so it does not slide (go_home drives at it on purpose). Tag 10 taped flat on
the face, centred; its centre height in `pi/config/tags.yaml`. Masking tape marks at 2.0, 2.5 and 3.0 m on a line
straight out from the face. Car stand, tape measure (mm), E-stop. The voice remote for step 3 runs 4 and 7.

**Positions** (top view, the car faces the box, up the page):

```
         +----------------------+
         |  TAG BOX   [tag 10]  |   face = 0 m
         +----------+-----------+
                    |
                    + 1.0 m      step 1: the car held still here for 2 s (distance check)
                    |
            S  ->   + 1.5 m      step 2: stand here, or anywhere with the tag held 1.5 m in front of the camera
                    |
                    + 2.0 m      step 3 runs 1 to 4 (run 2: 30 degrees off)
                    + 2.5 m      step 1 clips start; step 3 runs 6 and 7
                    + 3.0 m      step 3 run 5
```

**Power plan.** Pi on the USB-C power bank for all three steps (the floor runs need it, and changing the supply
means `sudo shutdown now` first). LiPo at least 11.1 V on the LM2596 display; stop and charge at 10.5 V. Step 1
does not use the ESP32 (`--no-esp32`), but leave the LiPo connected.

**Steps.**

| Step | Car | Moves | Pi power | Props | Measure (from, to) | Pass |
|---|---|---|---|---|---|---|
| 1. Clips | floor, pushed by hand from 2.5 m | no motors | power bank | tag box | camera lens to the tag face, held at 1.00 m | tag read 90%+, distance within 30 mm |
| 2. Wheels up | **stand** | wheels only | power bank | tag 10 in your hand | nothing | tests a to j as in the table |
| 3. Floor | **floor**, 2 to 3 m from the box | yes | power bank | tag box | front tyres to the tag face | runs 1 to 7 as in the table; docks 50 to 100 mm |

Changes during the session: stand to floor before step 3, and tag 10 back on the box face after step 2.

## What the behavior does

- Streams `VEL` at 10 Hz, steering on the tag bearing. Tag more than 20 degrees off: pivots toward it first.
- Speed: up to 555 mm/s on open floor (or `--max-speed`), down to creep (130 mm/s) over the last ~40 cm, never under
  creep while moving (no stop and go), never DRIVE or TURN.
- Stand-off 300 mm or more: the VEL stream stops there. Under 300 mm (go_home docks at 75): VEL to a 300 mm gap at
  creep, then one `DOCK ON` + `UNTIL <stand-off + 50> creep <mm left>` (the ToF face is 50 mm behind the front tyres): Tier 0 at 80 mm on the ToF (tyres 30 mm
  out) for that one command, as a backstop; ends on the ToF when the tag is on a box face, otherwise on the encoders.
- Stops and reports why: `arrived`, `tag_lost` (no sighting for 1 s, far from the tag), `tier0`, `stall`,
  `esp32_timeout`, `stopped` (a stop op: MCP stop, robotctl stop, the remote's stop), `timeout` (60 s), `too_close`.
- Geometry measured 2026-10-24 (docs/measurements.md, car dimensions): camera lens 35 mm behind the front tyres
  (170 mm ahead of the rear axle), front tyres 205 mm ahead of the rear axle, ToF face 50 mm behind the tyres. Every
  gap is to the front tyres.

## Setup

- Print the test tags (`docs/tags/test_home_tag36h11_id10_163mm.pdf`, `..._id11_163mm.pdf`) at 100%. Measure the
  black square: it should be 162.6 mm, else put the real size in `pi/config/tags.yaml`.
- Tape tag 10 flat on a box face, its center about 150 mm above the floor. A box face lets the ToF cross-check the
  last stretch.
- Use the test tags: in `pi/config/tags.yaml` set `in_use: test` (tag 10 plays home, tag 11 the doorway):
  `(Pi) sed -i 's/^in_use: full/in_use: test/' pi/config/tags.yaml`. robotd reads it at start
  (`state_loaded ... home_tag=10` in robotd.log).
- Nothing else may hold `/dev/ttyAMA0`: not s06_floor.py, not record.py, not a second robotd.

## Step 1: approach clips, the car does not move

Record the camera while you push the car by hand toward the tag, slowly (about 20 cm/s). Frames only, no ESP32:

```
(Pi) python3 pi/tools/record.py --no-esp32 --seconds 20 --tag gtt_clip1
```

Clips to record (one run each, name them `gtt_clip1` to `gtt_clip3`):

1. Square on, from 2.5 m to about 30 cm (car front to the tag face).
2. From 2 m, starting 30 degrees off to one side, turning toward the tag as you push.
3. Square on, someone's hand covering the tag for about 2 s halfway.

Replay each through the controller (prints one line per frame: what the camera read, what it would command):

```
(Pi) python3 pi/tools/replay_go_to_tag.py ~/runs/<run_id> --tag 10 --standoff 75
(Pi) python3 pi/tools/replay_go_to_tag.py ~/runs/<run_id> --tag 10 --standoff 400 --restart
```

The replay dead-reckons on the speed it commanded, which is not how you pushed the car, so judge the readings, not
the timing.

| Check | PASS |
|---|---|
| Tag read (clips 1 and 2) | read on at least 90% of frames from 2.5 m down to a 35 cm gap |
| Distance | hold the car still at 1.00 m (tape, camera lens to tag face) for 2 s of a clip: gap within 30 mm of 990 |
| Bearing sign | in clip 2, the tag on the car's left reads a positive bearing and the first decision is a left pivot (`VEL -130 130`) |
| Handoff | with `--standoff 75`, `DOCK ON + UNTIL 125 creep <n>` appears at a gap of about 300 to 340 mm |
| Lost tag | clip 3: `phase lost` lines while covered, `STOP why=tag_lost` after 1 s if it stays covered |

FAIL on any row: send me the run IDs before going on.

## Step 2: wheels up

Car on its stand, wheels free, E-stop in hand. Battery over 11.1 V.

```
(Pi) python3 pi/robotd.py --tag gtt_wu --camera --max-speed 275
```

In a second terminal (the command blocks until the behavior ends):

```
(Pi) python3 pi/tools/robotctl.py status            # "camera": true, tags_visible lists tag 10 when you show it
(Pi) python3 pi/tools/robotctl.py go_to_tag tag_id=10 standoff_mm=400
(Pi) python3 pi/tools/robotctl.py stop              # from a third terminal, any time
(Pi) tail -f ~/runs/<run_id>/controller.log         # every decision, 10 per second
```

Hold the tag in front of the camera about 1.5 m away. Since the wheels are up the car does not get closer; you move
the tag.

| Test | Do | PASS |
|---|---|---|
| a. Refused | `go_to_tag tag_id=10` with the tag hidden | `no_target_in_view`, wheels never move |
| b. Smooth start | start with the tag at 1.5 m, straight ahead | both wheels spin up within about 1 s, no stutter at 10 Hz, ramp audible |
| c. Steering | move the tag to the car's left, then right | tag left: right wheels faster than left; tag right: the opposite. Over 20 degrees off: pivot (one side backward) |
| d. Slow down | bring the tag slowly to about 60 cm, then 45 cm | wheels slow to creep, then stop by themselves; result `why: arrived` |
| e. Lost | start again, cover the tag with your hand | wheels ease down, stop about 1 s after covering; `why: tag_lost` |
| f. Stop op | start again, `robotctl.py stop` mid-run | stops at once; `why: stopped`, `stopped_by: request` |
| g. Remote stop | start again, press stop on the voice remote (voice adapter running) | same, `stopped_by: voice` |
| h. Tier 0 | start again, put a hand 10 cm in front of the ToF | stops; `why: tier0` |
| i. Dock final | `go_to_tag tag_id=10 standoff_mm=75`, bring the tag to about 35 cm | `DOCK_ON+UNTIL_125_creep_<n>` in controller.log, wheels run at creep for about 2 s and stop; `why: arrived`; `grep event=handoff` shows `vel_to_ack_ms` under 400 (no pause between the last VEL and the UNTIL) |
| j. Timeout | `go_to_tag tag_id=10 standoff_mm=400`, leave the tag at 1.5 m | runs 60 s, `why: timeout` |

After each run: `grep "event=end" ~/runs/<run_id>/controller.log` shows one end line per run with why and gap.

## Step 3: the floor

Clear floor, at least 3 m in front of the tag box, nothing else in the ToF's view. E-stop in hand, walk beside
the car. First runs at `--max-speed 275`, then without it.

```
(Pi) python3 pi/robotd.py --tag gtt_floor --camera --max-speed 275
```

| Run | Start | Command | PASS |
|---|---|---|---|
| 1 | 2 m, square on | `robotctl.py go_to_tag tag_id=10 standoff_mm=400` | stops with the front 350 to 450 mm from the tag face (tape); no stop and go on the way; `why: arrived` |
| 2 | 2 m, 30 degrees off | same | pivots toward the tag first, then drives; same stop distance |
| 3 | 2 m, square on | `robotctl.py go_home` | docks with the front 50 to 100 mm from the tag face (tape); result `gap_mm` within 25 mm of the tape; `dock.until_why: tof` |
| 4 | 2 m | `go_home`, press stop on the remote halfway | stops within about 0.3 s; `why: stopped` |
| 5 | 3 m | `go_home`, someone steps between the car and the tag for 2 s | stops about 1 s after the tag disappears; `why: tag_lost` |
| 6 | 2.5 m | restart robotd without `--max-speed`, `go_home` | reaches about 500 mm/s on the way (`max_speed_mm_s` in the result), slows smoothly, docks 50 to 100 mm |
| 7 | 2.5 m | the strategist session and the voice adapter running: say "go home" on the remote | Claude calls `go_home`, the car docks, the remote reads back the result |

Before run 3 and run 6, check the box with tag 10 stands where the car would hit it last: with `go_home` the car
drives at the box face on purpose.

Write down for each run: the tape distance, the result line, and anything odd. If a run fails, stop and send me the
run ID and what you saw. Do not tune and retry on the same run.

## Logs

- `~/runs/<run_id>/controller.log`: `<t_pi> <behavior> event=start|tick|cmd|handoff|evt|end key=value ...`, one tick per
  decision with action, wheel speeds, gap, bearing, where the gap came from (`cam`, `tof`, `dr`) and the frame age.
- `robotd.log`: `behavior_start`, `tag_seen` (one per tag in use every 200 ms, with what the pose filter applied and why) / `pose_reset`,
  `dock_start`, `dock_done` / `dock_failed`, `behavior_end`, and a `vision` line every 10 s (frames, tag time).
- `detections.jsonl`: every processed frame's tags. `bridge.log`: every VEL, DOCK, UNTIL and STOP on the wire.
