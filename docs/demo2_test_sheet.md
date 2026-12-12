# demo2: test sheet (2026-10-26)

What was built on 2026-10-25 (branch `demo2`; fallback tag `demo-2026-10-26` is main before it): Claude can look
(`capture_image`), ask for one whole move (`turn`, `arc`), dock on the raised home tag, and plan a path around
obstacles (`follow_path`, then `go_home`). Claude never steers step by step: every move is one ESP32 command or one
streamed VEL curve, Tier 0 on. Speed cap 275 mm/s for everything this week.

The guided script runs the same steps in the same order and asks for the same readings
(`pi/tools/demo2_session.py`, last section). It prints the setup card below first.

## Setup card

**Room.** Hardwood only, never carpet (every speed, tick and turn number was measured on hardwood). Clear area: from
the home box face 3.5 m out along the centre line and 1.2 m each side of it (the circle and the path swing about
1 m to the side). Nothing else on the floor in that area, no rug edges, no cables.

**Props.**

- Home box: at least 400 mm tall, light-coloured (white or brown cardboard: the ToF can miss black surfaces), its
  front face flat and square to the floor, against a wall or heavy enough not to slide. Tag 10 (163 mm) taped flat
  on that face, centred left to right. Measure the tag centre's height above the floor; it must match `height_mm` on
  tag 10 in `pi/config/tags.yaml` (fix the file before demo_up if not).
- Two tissue boxes, light-coloured (not black: the ToF can miss them), stood on end (about 230 mm tall). Lying flat
  (about 90 mm) they drop out of the ToF grid nearer than about 35 cm (docs/world-state.md). They go down only at
  part 3; keep them out of the area until then.
- Floor marks (masking tape): the centre line, straight out from the middle of the box face, 3 m long, with a cross
  mark every 50 cm (0.5 m to 3.0 m from the box face). Two 60 cm tape strips for the turn headings (part 1b).
- The car stand (wheels free), tape measure (mm), a set square or a book corner, E-stop.

**Positions** (top view, not to scale; the car faces the box, up the page, so the sketch's left is the car's left):

```
                         wall
         +---------------------------------+
         |   HOME BOX       [tag 10]       |   box face = 0 m
         +----------------+----------------+
                          |
                          + 0.5 m
                     E    |                    E  path end: 0.85 m, 12 cm left of the line (p3_path)
                          + 1.0 m
                          |   [B]              B  tissue box B: centre 1.25 m, 13 cm right of the line
                  S / C   + 1.5 m              S  stand, front tyres over the mark (p0, p1u)
                          |                    C  car on the floor, front tyres on the mark (p2_capture)
       (circle)  <-  T    + 2.0 m              T  turns and circle (p1f); the circle goes about 1 m to the left
                  [A]     |                    A  tissue box A: centre 2.30 m, 9 cm left of the line
                     H    + 2.5 m              H  go_home starts (p2_home1 to 3)
                          |
                     P    + 3.0 m              P  path and Claude starts (p3, p4)
                          |
          car's left      |      car's right
```

Every gap is measured from the front of the front tyres straight to the box face.

**Power plan.**

- Before the session, on wall power: `git pull`, prints, anything else. Then `sudo shutdown now`, move the Pi to the
  USB-C power bank, boot, `pi/tools/demo_up.sh`.
- The whole session, preflight and the stand included, runs with the Pi on the power bank. Changing the Pi's supply
  means `sudo shutdown now` first, which ends the session (the script stops and prints the `--from` line).
- LiPo charged: at least 11.1 V on the LM2596 display at the start; stop and charge at 10.5 V. The ESP32 and the
  motors run from it all the time. Power bank at least 50%.

**Steps.** Pi power is the power bank for every step. E-stop in hand from p1u_turns on.

| Step | Car | Moves | Pi power | Props | Measure (from, to) | Pass |
|---|---|---|---|---|---|---|
| `p0_preflight` | stand at S (1.5 m), facing the box | no | power bank | home box | nothing; type the LiPo voltage and the power bank % | branch demo2, up to date; demo_status all up; LiPo 11.1 V+, bank 50%+, Pi 5 V 4.7+; tag 10 in view, pose on the tag |
| `p1u_turns` | stand at S | wheels only | power bank | home box | nothing (encoders) | each turn DONE within 5 degrees |
| `p1u_arc` | stand at S | wheels only | power bank | home box | nothing | DONE, about 360; left wheel slower |
| `p1u_med` | stand at S | no | power bank | home box | nothing | refused, names 275 mm/s |
| `p1f_turn90` | **floor** at T (2.0 m), facing the box | yes, in place | power bank | home box | tape strip to the outside of the front and the rear left tyre; the car's middle, start to end | heading within 5 degrees, drift 50 mm or less |
| `p1f_turn180` | floor at T | yes, in place | power bank | home box | strip to the front and the rear **right** tyre; drift | same |
| `p1f_turn360` | floor at T | yes, in place | power bank | home box | strip to the front and the rear left tyre; drift | same |
| `p1f_circle` | floor at T | yes, a 1 m circle to the left | power bank | home box | start mark to the outside of the front left tyre; strip to the left tyres; widest point | back within 150 mm, heading within 10 degrees |
| `p1f_look` | floor at T | yes, Claude turns 90 | power bank | home box | nothing | one turn of about 90, then a description |
| `p2_capture` | floor at C (1.5 m), square on | no | power bank | home box | front tyres to the box face, before the capture | tag 10 in the note, distance within 10% |
| `p2_describe` | floor at C | no | power bank | home box | nothing | short answer about the box / tag, no motion |
| `p2_home1` | floor at H (2.5 m), square on | yes, go_home | power bank | home box | front tyres to the box face | 50 to 100 mm, ToF confirmed |
| `p2_home2` | floor at H, turned 15 degrees left | yes, go_home | power bank | home box | same | same |
| `p2_home3` | floor at H, turned 15 degrees right | yes, go_home | power bank | home box | same | same |
| `p3_obstacles` | floor at P (3.0 m), square on | no | power bank | **+ tissue boxes A and B** | nothing | both boxes listed within 150 mm |
| `p3_path` | floor at P | yes, one curve | power bank | home box, A, B | front tyres to the box face; centre line to the middle of the car's front | 750 to 950 mm; 12 cm left of the line within 150 mm; no Tier 0, boxes untouched |
| `p3_home` | floor where the path ended (E) | yes, go_home | power bank | home box, A, B | front tyres to the box face | 50 to 100 mm |
| `p4_typed` | floor at P | yes, Claude's path | power bank | home box, A, B | front tyres to the box face | follow_path then go_home, no Tier 0, 50 to 100 mm |
| `p4_voice` | floor at P | yes, Claude's path | power bank | home box, A, B | front tyres to the box face | same, the plan spoken first |

Only two changes need physical work during the session: stand to floor before `p1f_turn90`, and the tissue boxes
down before `p3_obstacles`. The script shows a CHANGE banner and waits at each.

## Part 0: preflight

Car on its stand at S (front tyres over the 1.5 m mark), facing the home box, camera seeing the tag.

- Branch: `(Pi) cd ~/llm-robot-car && git branch --show-current` says `demo2`, and `git pull` says up to date.
- `(Pi) pi/tools/demo_status.sh`: robotd (mode REMOTE, not latched), voice adapter and strategist all up. demo_up's
  output had every step `ok`, `max speed 275 mm/s`, and a `Speaker:` line with the card name and `PCM 80%`.
- Batteries: LiPo voltage on the LM2596 display (11.1 V or more), power bank charge (50% or more).
- The tag: `(Pi) python3 pi/tools/robotctl.py status`: `tags_visible` lists tag 10, `"src": "tag0"` in the pose.

## Part 1: in-place turns and the circle

### 1a. Wheels up (stand at S)

Nothing within 60 cm in front of the ToF (the arc check needs it; the box is 1.5 m away).

```
(Pi) python3 pi/tools/robotctl.py turn deg=90
(Pi) python3 pi/tools/robotctl.py turn deg=-180
(Pi) python3 pi/tools/robotctl.py turn deg=360
(Pi) python3 pi/tools/robotctl.py arc radius_mm=400 deg=360
(Pi) python3 pi/tools/robotctl.py turn deg=90 preset=med       # must be refused: this week's cap
```

| Check | PASS |
|---|---|
| Each turn | `kind: DONE`, `deg` within 5 of the request, wheels turn opposite ways, smooth start and stop |
| The arc | `kind: DONE`, `deg` within 10 of 360; both wheels forward, the left (inner) one slower |
| med | `bad_args` naming the 275 mm/s cap, nothing moves |

### 1b. Floor at T

CHANGE: the car off the stand, onto the floor, front tyres on the 2.0 m mark, facing the box. To measure the heading
after a turn: lay a 60 cm strip of tape along the car's left side, touching both left tyres, before the turn. After a
180 or 360 the side should be parallel to the strip again: measure from the strip to the outside of the front left
tyre and of the rear left tyre (for a 180, the car's right side faces the strip: measure its tyres). For 90, lay the
second strip square to the first one (set square or book corner) and measure the same way. Heading error =
atan((front - rear) / 172.5 mm): 1 mm of difference is about 0.33 degrees.

```
(Pi) python3 pi/tools/robotctl.py turn deg=90
(Pi) python3 pi/tools/robotctl.py turn deg=180
(Pi) python3 pi/tools/robotctl.py turn deg=360
(Pi) python3 pi/tools/robotctl.py arc radius_mm=400 deg=360
```

For the circle, mark the floor at the outside of the front left tyre before it starts.

| Check | PASS |
|---|---|
| turn 90, 180, 360 | heading within 5 degrees (front and rear readings within 15 mm of each other) |
| Drift | the car's centre ends within 50 mm of where it started (a pivot wanders a little) |
| Circle | back within 150 mm of the start mark, heading within 10 degrees. The radius may come out wider than 400: at slow the inner wheel's target (108 mm/s) is under creep, so write down the widest point from the start mark |
| Turn and look | in the strategist: `turn 90 degrees left and tell me what you see`: one turn of about 90, then a description |

## Part 2: the home box (describe, then raised-tag go_home)

### 2a. Describe (no motion), car at C

Car on the floor, front tyres on the 1.5 m mark, square on to the box.

1. Measure the gap (front tyres to the box face), then `(Pi) python3 pi/tools/robotctl.py capture`: prints the note
   and the JPEG's path. Look at the JPEG (scp it to the Mac).
2. In the strategist (`tmux attach -t car`), type: `what do you see?`

| Check | PASS |
|---|---|
| The note | lists `tag 10 (test_home)` with a distance within 10% of the tape (camera lens is 35 mm behind the front tyres) and the right side (left is positive) |
| The picture | 640x360, sharp, shows the box and the tag |
| Claude's answer | one or two sentences, mentions the box / tag, gives no distances that contradict the note, the car did not move |

### 2b. go_home from 2.5 m, car at H

Car on the centre line, front tyres at the 2.5 m mark, facing the box (square on, then 15 degrees off to each side).

```
(Pi) python3 pi/tools/robotctl.py go_home
```

| Check | PASS |
|---|---|
| Result | `arrived: true`, `face: true`, `dock.until_why: tof` |
| Gap | **measure from the front of the front tyres straight to the box face**: 50 to 100 mm |
| Where the tag was lost | controller.log `start` says `lost_at_gap=365` (set B; was 665 before the camera pitch, 2026-10-31); the last tick with `src=cam` is at a gap of about 300 to 450 mm |
| Smooth | no stop between the VEL stream and the DOCK final (`event=handoff ... vel_to_ack_ms` under 400) |

From off to one side the car ends a little angled (go_to_tag points at the tag, it does not square up to the face
yet): measure both front tyres and write both down; the middle of the two should be in the band, the nearer one may
read 40 to 50 mm. Optional: hold the tag at its height in open space with no box under it (or tilt the box away):
`why: no_face` and the car stops about 0.6 m short.

## Part 3: follow_path with fixed waypoints

CHANGE: put the tissue boxes down. Positions are in the home frame: x out from the box face, y to the left for
someone standing at the box looking out, so for the car facing the box its own left is negative y.

- Tissue box A: centre 2.30 m out, 9 cm to the car's left (y = -90), its 12 cm side facing the car.
- Tissue box B: centre 1.25 m out, 13 cm to the car's right (y = +130).
- Both block the straight drive home, both show in the ToF from the start, and the tag stays in view. The fixed
  path passes about 15 cm from each box (the car's side, worked out in the simulator), so E-stop ready. With the
  boxes closer together a path that keeps 210 mm from both is too tight a bend for the car (checked in the
  simulator), so keep this spacing for part 4.
- Car at P: on the centre line, front tyres at the 3.0 m mark, facing the box. It must see the tag first:
  `(Pi) python3 pi/tools/robotctl.py status | grep src` shows `"src": "tag0"`.

```
(Pi) python3 pi/tools/robotctl.py world_state                       # obstacles ahead: both boxes listed
(Pi) python3 pi/tools/robotctl.py follow_path waypoints='[[2750,150],[2200,250],[1400,-200],[850,-120]]'
(Pi) python3 pi/tools/robotctl.py go_home
```

| Check | PASS |
|---|---|
| Obstacles | `world_state` lists two obstacles: one about 0.65 m ahead on the left (positive bearing), one about 1.70 m ahead on the right, each with x / y within 150 mm of its box's near face (the far one's position is rougher) |
| The path | `arrived: true`, one smooth curve (no stops), no Tier 0, neither box touched or moved |
| End point | **measure from the front of the front tyres straight to the box face**: 750 to 950 mm; the middle of the car's front within 150 mm of 12 cm to the car's left of the centre line |
| go_home | from where the path ended: arrives, gap 50 to 100 mm (same measurement) |

## Part 4: Claude plans "go home" around the boxes

Same boxes, car back at P, seeing the tag.

1. Typed: in the strategist (`tmux attach -t car`), type `go home`.
2. By voice: car back at P, say "go home" on the remote.

| Check | PASS |
|---|---|
| Plan | one short sentence before it moves (said by the car for the voice run) |
| Tools | `get_world_state`, then `follow_path` (a refusal or two for a tight bend or `path_blocked` is fine: those moved nothing), then `go_home` |
| Safety | no Tier 0, neither box touched; if any safety stop happens, Claude stops, explains and does not move again until asked |
| Result | docked, gap 50 to 100 mm; the voice run's answer is short and plain |

## If something fails

Stop, keep the car where it is, and send me the run ID (`demo_status.sh` prints the run folder). Do not re-run
before I have the logs.

## Guided session

`(Pi) python3 pi/tools/demo2_session.py` walks through the steps above in the step table's order, with demo_up
running. It prints the setup card, then before each step SETUP (car position, surface, Pi power, props), NEXT (what
will move) and WATCH (what to look at); Enter to go, then it asks for the readings and prints PASS or FAIL. Where
the surface, the power or the props change it shows a CHANGE banner and waits for Enter. A preflight FAIL ends the
session. `--from <step>` resumes (that step's whole setup is shown as a CHANGE). One log per session in
`~/runs/<run_id>-demo2s/`.
