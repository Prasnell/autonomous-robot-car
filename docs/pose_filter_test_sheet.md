# pose-filter: test sheet (written 2026-10-28)

**2026-10-31: run this as part A of docs/find_orange_test_sheet.md**, which has the changes for fw 2.4.0 and wheel
set B: branch `find`, `demo_up.sh --yolo`, and w3 (the turn on the stand) dropped, because with the IMU on a TURN on
the stand ends on the wheel travel cap (EVT TIMEOUT) by design. The steps below are otherwise unchanged.

What changed since the 2026-10-27 floor session (branch `pose-filter`; the filmed state is tag
`demo-2026-10-27-filmed`):

- robotd no longer applies every tag sighting as a full POSE SET. The tag pose filter (`pi/robot/posefilter.py`,
  docs/world-state.md) gives full corrections from a median while the car is still, small capped blends while it
  moves, and none at all during `follow_path` (dead reckoning). The held sightings go in, capped, when the path ends.
- The voice run record has a new field `why` with the raw stop cause (`off_path`, `obstacle`, `blocked`, ...).
  `reason` is unchanged (docs/voice-api.md).

Last night both "go home" runs around the boxes failed inside `follow_path`: one `off_path`, one `obstacle`. Both
times a tag sighting jumped the pose 100 to 313 mm sideways while the encoders showed the car driving straight. This
session checks that the jumps are gone and the car arrives home.

## Setup card

**Room.** Hardwood only, never carpet. The same room and spot as 2026-10-27. Clear area: from the home box face 3.5 m
out along the centre line and 1.2 m each side. Nothing else on the floor in that area, no rug edges, no cables.

**Props.**

- Home box, as last night: at least 400 mm tall, light-coloured, front face flat and square to the floor, against
  the wall. Tag 10 (163 mm) taped flat on the face, centred. Tag centre **280 mm** above the floor (measured,
  `height_mm: 280` in `pi/config/tags.yaml`). Measure it again; if it moved, fix the tape, not the file.
- Tissue boxes A and B, light-coloured, stood on end (about 230 mm tall), **exactly where they were last night**:
  A centre 2.30 m from the box face, 9 cm left of the centre line; B centre 1.25 m, 13 cm right of the line ("left"
  and "right" as the car sees them, facing the box). They go down only at the CHANGE before `f1_home`.
- Floor marks: the centre line with a cross every 50 cm (0.5 to 3.0 m), as last night.
- Car stand (wheels free), tape measure (mm), E-stop.

**Positions** (top view, the car faces the box, up the page; the sketch's left is the car's left):

```
                         wall
         +---------------------------------+
         |   HOME BOX       [tag 10]       |   box face = 0 m, tag centre 280 mm up
         +----------------+----------------+
                          |
                          + 0.5 m
                          |
                          + 1.0 m
                          |   [B]              B  tissue box B: centre 1.25 m, 13 cm right of the line
                     S    + 1.5 m              S  stand, front tyres over the mark (w0 to w3)
                          |
                          + 2.0 m
                  [A]     |                    A  tissue box A: centre 2.30 m, 9 cm left of the line
                          + 2.5 m
                          |
                     P    + 3.0 m              P  floor start for every "go home" (f1 to f3)
                          |
          car's left      |      car's right
```

Every gap is measured from the front of the front tyres straight to the box face.

**Power plan.**

- Before the session, on wall power: `cd ~/llm-robot-car && git fetch && git checkout pose-filter && git pull`.
  Then `sudo shutdown now`, move the Pi to the USB-C power bank, boot, `pi/tools/demo_up.sh`.
- The whole session runs with the Pi on the power bank. Changing the Pi's supply means `sudo shutdown now` first.
- LiPo at least 11.1 V on the LM2596 display at the start; stop and charge at 10.5 V. Power bank at least 50%.

**Steps.** Pi on the power bank for every step. E-stop in hand from `w2_path` on.

| Step | Car | Moves | Pi power | Props | Measure (from, to) | Pass |
|---|---|---|---|---|---|---|
| `w0_preflight` | stand at S, facing the box | no | power bank | home box | nothing; LiPo V and bank % | branch pose-filter, up to date; demo_status all up; tag 10 in view; pose src tag0 |
| `w1_still` | stand at S | no | power bank | home box | nothing (logs) | `tag_seen mode=stationary`, a `pose_reset why=stationary` or `stationary_agrees`, pose steady |
| `w2_path` | stand at S | wheels only | power bank | home box | nothing (logs) | follow_path arrives on the encoders; only `held_path` during it; `tag_hold_end` capped; pose back on the tag within 3 s |
| `w3_turn` | stand at S | wheels only | power bank | home box | nothing (logs) | turn DONE; `mode=moving` sightings `rejected` or `capped`, none over 25 mm; pose back on the tag within 3 s |
| `f1_home` | **floor** at P (3.0 m), square on | yes, voice "go home" | power bank | **+ boxes A and B** | front tyres to the box face; boxes untouched | follow_path arrived, go_home arrived, gap 50 to 100 mm, no Tier 0 |
| `f2_home` | floor at P, square on (carried back) | yes, voice "go home" | power bank | home box, A, B | same | same |
| `f3_home` | floor at P, square on (carried back) | yes, voice "go home" | power bank | home box, A, B | same | same |

Only two physical changes: stand to floor, and the tissue boxes down, both before `f1_home`. Do them together.

## Reading the logs

The run folder is the newest `~/runs/*-demo`:

```
(Pi) R=$(ls -td ~/runs/*-demo | head -1); echo $R
(Pi) grep -E " (tag_hold|tag_hold_end|pose_reset|behavior_start|behavior_end) " $R/robotd.log | tail -20
(Pi) grep " tag_seen " $R/robotd.log | tail -5
(Pi) grep "event=complete" ~/robot_state/voice_adapter.log | tail -1        # reason=... why=...
(Pi) grep -E "follow_path event=(start|end|watch)" $R/controller.log | tail -3
```

A `tag_seen` line: `mode` (stationary, moving, held, anchor), `why`, `applied`, `raw` (what the tag alone said),
`pose` (what robotd believed), `off` (the disagreement), `dx dy dh` (what was applied). docs/logging.md has every
field.

## Wheels up (stand at S)

### w0. Preflight

- `(Pi) git branch --show-current` says `pose-filter`; `git pull` says up to date.
- `(Pi) pi/tools/demo_status.sh`: robotd (REMOTE, not latched), voice adapter, strategist all up.
- `(Pi) python3 pi/tools/robotctl.py status`: `tags_visible` lists tag 10; `"src": "tag0"` in the pose.

### w1. Standing still

Leave the car alone for 10 s, then read the logs.

| Check | PASS |
|---|---|
| `tag_seen` lines | about 5 a second, `mode=stationary`, `why` mostly `stationary_wait` with `n=9` |
| corrections | once a second at most: a `pose_reset ... why=stationary`, or `why=stationary_agrees` (already right, nothing sent) |
| `status` pose, asked 3 times a few seconds apart | x and y within 30 mm of each other, h within 2 degrees (last night it swung up to 600 mm standing still) |

### w2. A path on the stand

The wheels turn but the car does not move, so the encoders say it drove about 1 m and the tag says it did not. Good
for seeing the hold and the release. Nothing within 60 cm in front of the ToF except the box 1.5 m away.

```
(Pi) python3 pi/tools/robotctl.py follow_path waypoints='[[500,0],[1000,150]]' frame=car
```

| Check | PASS |
|---|---|
| the result | `why: arrived` (on the encoders) |
| robotd.log between `behavior_start name=follow_path` and `behavior_end` | a `tag_hold why=follow_path` first; every `tag_seen` there is `mode=held why=held_path applied=0`; **no `pose_reset`** |
| right after `behavior_end` | `tag_hold_end mode=release why=after_path_capped applied=1`, `dx dy` together 100 mm at most, `dh` 3 at most; then `pose_reset ... why=after_path_capped` |
| within 3 s | a `pose_reset ... why=stationary` brings the pose back to the tag (status x within 50 mm of before the path) |

### w3. A turn on the stand

```
(Pi) python3 pi/tools/robotctl.py turn deg=90
```

| Check | PASS |
|---|---|
| the result | `kind: DONE` |
| `tag_seen` lines during the turn | `mode=moving`; `why=rejected` (the encoders say 90 degrees, the tag says 0), or `capped` with `dx dy` 25 mm or less and `dh` 0.5 or less |
| after it | within 3 s a `pose_reset ... why=stationary` puts the heading back on the tag (status h within 5 of before) |

## Floor (P, boxes down)

CHANGE: the car off the stand, onto the floor, front tyres on the 3.0 m mark (P), square on to the home box. Put
tissue boxes A and B down where they were last night (setup card). Check both are stood on end.

### f1 to f3. "go home" by voice, three times

Say "go home" on the remote. After each run, carry the car back to P, square on, and wait 3 s before the next (the
filter re-anchors from the median: `why=stationary_restart` when you set it down, then `why=stationary`).

For each run, write down: the gap (front tyres to box face), the four checks below, and `reason` / `why` from the
adapter log.

| Check | PASS | Where |
|---|---|---|
| the plan | one short sentence before it moves | the speaker |
| the path | `follow_path` ends `why=arrived`; no `off_path`, no `watch` line | controller.log `follow_path event=end` |
| no jumps | between `behavior_start name=follow_path` and its `behavior_end`: a `tag_hold`, `tag_seen ... why=held_path` only, **no `pose_reset`**. In controller.log the tick poses move a few mm per tick, never 50 mm sideways in one tick | robotd.log, controller.log `event=tick` |
| the release | right after the path: `tag_hold_end mode=release why=after_path` (or `after_path_capped`) `applied=1` and its `dx dy dh`; then `pose_reset ... why=after_path`. Write down `off` and `dx dy dh`: they say how far the encoders drifted plus the tag's error over the path. Last night's replay put it at 80 to 100 mm | robotd.log `tag_hold_end` |
| go_home | `behavior_start name=go_home`, `tag_seen mode=moving` lines (`blended`, `capped` or `rejected`), `behavior_end name=go_home result=done` | robotd.log |
| the dock | gap 50 to 100 mm, ToF confirmed; boxes untouched; no `tier0` line | tape, robotd.log |
| the voice record | `event=complete ... reason=arrived why=arrived` | voice_adapter.log |

If a run fails, write down `why` from the adapter log (now the raw cause: `off_path`, `obstacle`, `blocked`, `tier0`,
`tag_lost`, ...) and keep the run folder as it is. Ask for a fresh log before changing anything.

## Follow-ups (not for this session)

- The two-humped theta at 2 to 3 m (a 40 degree range standing still on 2026-10-27) is the planar pose ambiguity of a
  small tag at range: the solver cannot tell a slight tilt one way from the other. A larger home tag print is the
  cheap fix (the full-size 325 mm tag 0 doubles the corner spread in pixels). The filter works around it today: the
  position while moving comes from distance and bearing, which the ambiguity does not touch. Do not change the tag
  until this session's numbers are in.
- The IMU (LSM6DSOX): once its heading is in the ESP32's ST, robotd builds the filter with `heading_source="gyro"`
  (`HEADING_SOURCE` in `pi/robotd.py`), and the tag then mainly corrects position.
