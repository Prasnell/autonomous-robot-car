# Stage 06 floor session: prep sheet

For `python3 pi/tools/s06_floor.py` (about 1 h 50 min including setting up). Not scheduled yet: on 2026-10-23
the Pi stayed on wall power and the session moved to a later evening.

## Setup card

**Room.** Hardwood only, never carpet. Clear area about 3 m by 2 m: 3 m ahead of the start for the Tier 0 runs
(fast starts 1.5 m from the box), and the 1 m square needs 1.3 m clear ahead and to the right of its start.

**Props.** An empty cardboard box, light-coloured (the ToF can miss black surfaces), at least 30 cm wide and 25 cm
tall: empty so a Tier 0 miss pushes it instead of stopping the car hard. A shoe and a fruit (an apple or an orange)
for the grids. Painter's tape for line A and the start marks, tape measure (mm), set square or straight edge, LiPo
checker or multimeter, E-stop.

**Positions** (top view, the car faces up the page):

```
   line A (tape, 2.5 m or more, along the start heading)
     |
     |        [BOX]   f_tier0: 600 / 900 / 1200 / 1500 mm ahead of the ToF face (creep / slow / med / fast)
     |                f_until: about 1000 mm ahead;  f_dock: about 400 mm ahead
     |        [obj]   f_grids: box, shoe, fruit, each at 100, 200, 300 and 500 mm from the ToF face
     |
     |<-30cm->+---+
     |        |car|   start: left side parallel to line A, about 30 cm from it (f_drive, f_square)
     |        +---+
     |          '---> f_turn, f_arc and the 1 m square all turn RIGHT, away from line A
```

**Power plan.** Pi on the USB-C power bank for the whole session (f_power and f_power_end check the 5 V input,
4.75 V or more). Changing the Pi's supply means `sudo shutdown now` first, which ends the session; resume with
`--from`. LiPo charged: the session stops if it reads under 11.1 V; stop and charge at 10.5 V.

**Steps.** All on the floor, Pi on the power bank, E-stop in hand.

| Check | Car | Moves | Pi power | Props | Measure (from, to) | Pass |
|---|---|---|---|---|---|---|
| `f_power` | anywhere | no | power bank | none | LiPo on the balance plug | 11.1 V or more, Pi 5 V 4.75 or more |
| `f_setup` | anywhere | no | power bank | none | the car's points and size (or type the 2026-10-24 values) | recorded |
| `f_grids` | open floor, 1.5 m clear ahead | no | power bank | box, shoe, fruit, one at a time | object to the ToF face: 100, 200, 300, 500 | each grid recorded |
| `f_speed` | pointing at clear floor | yes, straight 2 s per preset | power bank | none | nothing | each side within 10% |
| `f_drive` | at line A, start mark at the rear face | yes, 1 m | power bank | line A | start mark to the rear face; line A to two left-side points | 1000 within 15 mm, heading within 3 degrees |
| `f_turn` | clear of line A by 30 cm | yes, in place | power bank | line A | line A to two points on the named face | within 5 degrees |
| `f_arc` | 80 cm clear ahead and right | yes, quarter arc right | power bank | line A | line A to two rear points | within 8 degrees |
| `f_until` | box about 1 m ahead | yes, to the box | power bank | box | box face to the front tyres | ToF 300 +/- 25, tape 250 +/- 25 |
| `f_tier0` | box 600 to 1500 mm ahead | yes, at the box | power bank | box | box face to the front tyres | Tier 0, tape 85 or more |
| `f_dock` | box about 400 mm ahead | yes, creep | power bank | box | box face to the front tyres | 50 to 100 mm |
| `f_square` | start mark, 1.3 m clear ahead and right | yes, 1 m square | power bank | line A | start mark to the rear face; line A to the left side | drift 5% of 4 m or less |
| `f_power_end` | anywhere | no | power bank | none | LiPo again | as f_power |

## Equipment

- Hardwood floor, clear area about 3 m by 2 m (the 1 m square needs about 1.5 m by 1.5 m plus the car).
- Car on fw 2.1.3-s06cde (DOCK Tier 0 at 80 mm; `HELLO ... fw=2.1.3-s06cde` at the start), battery charged (the session stops if it reads under 11.1 V), E-stop in hand.
- Pi 5 on the USB-C power bank (the session checks `get_throttled` and the 5 V input at the start and the end).
- LiPo checker or multimeter for the battery voltage on the balance plug.
- Tape measure (mm) and a straight edge or set square to read square to a tape line.
- Painter's tape: line A (at least 2.5 m, about 30 cm left of the car, along its start heading), start marks, and
  small marks on the two measuring points of each face of the car.
- An empty cardboard box, at least 30 cm wide and 25 cm tall (grids, UNTIL, Tier 0, DOCK). Empty so a Tier 0
  miss pushes it instead of stopping the car hard.
- A shoe and a fruit (an apple or an orange) for the floor grids.
- Something to keep notes on is not needed: every reading is typed into the script.

## What to print, and when

| Print | File | Needed |
|---|---|---|
| Nothing for the floor session | | |
| Test tags (one Letter page each, 163 mm) | `docs/tags/test_home_tag36h11_id10_163mm.pdf`, `docs/tags/anchor_tag36h11_id11_163mm.pdf` (tag 11 is an anchor since 2026-11-08) | Any time before testing tag reading on the real camera. Pi on wall power is fine for that. |
| Home and doorway tags (4 Letter pages each, tape together, 325 mm) | `docs/tags/home_tag36h11_id0_325mm_4pages.pdf`, `docs/tags/doorway_tag36h11_id1_325mm_4pages.pdf` | Before stage 10 (map with the tags) and stage 09's go home. |

Print at 100% (no "fit to page"). Measure the black square with a ruler afterwards. If it is not 162.6 or 325.1 mm,
put the real size in `pi/config/tags.yaml` (distance scales with it). Mount the tags flat (foam board or a box face),
the tag's center at about camera height (87 mm) or higher, and note where each one is fixed: stage 10 needs the
doorway tag's position measured from the home tag (x forward from the home tag's face, y to the left, and which way
it faces).

## What to measure on the car

The floor session asks for these in `f_setup`. They can also be measured beforehand and typed in then. All in mm.
Measured 2026-10-24 (docs/measurements.md): length 238, width 225, wheelbase 172.5, rear axle to front-most point
(the front tyres) 205, ToF face 50 behind the front-most point, ToF on the centre line (0). Type those unless you
re-measure.

| Measurement | Used for |
|---|---|
| Chassis length, front-most to rear-most point | pivot clearance |
| Width at the widest point, wheels included | pivot clearance |
| ToF face behind the front-most point (0 if the ToF is the front-most point) | pivot clearance; f_dock's UNTIL (75 + this); UNTIL, Tier 0 and DOCK gaps judged at the front-most point |
| ToF center left of the car's center line (negative if right) | docking aim |
| Rear axle (wheel centers) to the front-most point | pivot clearance |
| Front axle to rear axle (wheelbase) | pivot clearance |
| Spacing of the two measuring points on each face (side, front, rear) | the angle readings against line A |

Then `python3 pi/tools/pivot_clearance.py <floor run>` recomputes the pivot clearance from the typed values.

## Gaps: always to the front-most point

Every gap the script asks for is from the box face to the FRONT-MOST point of the car (the front tyres), by tape.
The ToF reads from its face, the setback further back, and the checks convert:

| Check | What is sent | PASS at the front-most point (setback 50) |
|---|---|---|
| f_until | `UNTIL 300 slow 1500` (300 is a ToF reading) | DONE why=tof, ToF at rest 300 +/- 25, tape 250 +/- 25 |
| f_tier0 | VEL toward the box at each preset | EVT TIER0, tape at least 85 (135 at the ToF face less 50) |
| f_dock | `DOCK ON`, then `UNTIL 125 creep 600` (75 + 50) | DONE, tape 50 to 100 (aim 75) |

The setback is the one typed in f_setup (carried over with `--from`); if there is none, 50. f_dock prints the UNTIL
it will send before the first move. If it is not `UNTIL 125` with the real car, check the setback you typed.

## Assumptions (until measured or confirmed)

- Pivot clearance with the measured car (docs/measurements.md): corners reach 45 to 51 mm past the front for turns
  up to 90 degrees, up to 80 mm for 180. The 150 mm Tier 0 that already applies to pivots covers turns to 90 with
  the 30 mm margin; a 180 about a forward-shifted pivot point keeps 20 of the 30 mm. Accepted 2026-10-24; the pivot
  rule is decided after the wheel swap.
- Floor thresholds in `exit_criteria.yaml` (`s06.floor_only`) are provisional: speed within 10%, DRIVE 1000 within
  15 mm and 3 degrees, TURN within 5 degrees, ARC within 8, UNTIL stop within 25 mm of 300, Tier 0 front-most gap
  at least 135 less the setback (85 mm) at every preset, DOCK front-most gap 50 to 100 mm, square drift at most 5% of 4 m, battery at least 11.1 V, Pi 5 V
  input at least 4.75 V.
- The floor speed settle time (900 ms) is the s06a floor value, not yet seen on this firmware.
- `WHEEL_RUN_MIN_PWM` 150 is still a bench number. If creep runs fast or stalls on the floor, this is the first
  suspect.
- Tier 0 stops the session at the first preset it does not stop, and the Pi brakes as a backup if the ToF center
  reads under 100 mm without a Tier 0 event. The Pi-side brake depends on the link, so the E-stop is the real
  backup.
- The ToF grids run at the current tilt only (about 17 degrees up). The level-versus-tilt test and the 80% floor
  baseline rule are still stage 6d work; the session shows what the baseline rule would have flagged, it does not
  apply it.
- The 6b square runs on the encoders only (no IMU yet).
- Tags: printed at the sizes in `tags.yaml`; the vision tests on rendered frames read within 1% out to 2.5 m and
  within 2.3% and 4 degrees at 4 to 5 m. Not yet checked on real printed tags.
