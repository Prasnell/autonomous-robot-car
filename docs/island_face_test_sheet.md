# Floor sheet: go_to_landmark island ends at the door face (tag 13), about 25 minutes (2026-12-07 on)

One sheet, in order, for one person. Three trips from the dock to the island, each followed by go_home.

What changed (docs/history.md 2026-12-07): the island used to end beside its side panel, 1 m from Gemini's centre of
the island, and both runs on 2026-12-05 and 2026-12-06 ended on a Tier 0 when the car pivoted toward the centre.
Now the trip ends at the island's door face, where tag 13 is: the car drives to about 1.2 m out in front of the
doors (V), looks at tag 13, drives onto the door midline with the camera about 600 mm from the doors, squares up,
and finishes blind on the ToF at creep, front tyres 200 mm from the doors. No firmware change.

## Setup card

| | |
|---|---|
| Room | Living room hardwood (the dock), hallway and family area hardwood, the dining area and the kitchen tile. Never carpet: roll back any rug in the car's way |
| Area | Clear between the dock and the island's doors at the car's height. The dining area in front of the island's doors clear for about 1.5 m out and 0.6 m either side of the door midline. Dining chairs pushed in, or note where each one is (one dining chair's usual spot is about 130 mm from the car's last straight line) |
| Props | A strip of masking tape on the floor at the door midline, square to the doors, about 50 cm long (the doors' midline is 270 mm left of tag 13's centre, seen facing the doors). Tape measure. E-stop in hand |
| Light | Room lights on |
| Car | Wheel set C, on the floor throughout. fw 2.4.7-cstart as flashed (2.4.8-pinfix if it is flashed by then: same motion) |
| Pi power | The power bank on the car for everything; drivetrain on the charged 3S. Nothing changes all session |
| robotd | `demo_down.sh` then `demo_up.sh --max-speed 420` to pick up the new code; after 21:00 add `--quiet`. Camera on (the default with demo_up.sh). Live anchors off. Graph house-graph/1 version 12 |
| Check first | Tag 13's measured pose is in the map: `python3 -c "import json; print([t for t in json.load(open(__import__('os').path.expanduser('~/robot_state/map.json')))['tags'] if t['id'] == 13])"` shows x -3546, y 9313, heading -2.3. If not, stop: the trip refuses with not_available |

```text
                 KITCHEN (tile)                         DINING AREA
        +-----------------------------+
        |  island                     |  tag 13 (280 mm up), on the door face
        |                       +-----| <- face, about 1.17 m wide, faces the dining table
        |                       |door |                     <- 1.2 m ->
        |                       |door |--- midline tape ---[F]......................[V]  car arrives here, faces the doors
        |  side panel (south)   +-----|      (270 mm left of tag 13, seen facing it)
        +-----------------------------+
               ^ the old end was here, beside the panel (Tier 0 on 2026-12-05 and 06)

  End: front tyres 200 mm from the doors, the car's centre line on the midline tape, square to the doors.
```

What a trip should look like (the fake, 2026-12-07; route from the dock 11.5 m): out the way it went before as far as
the dining area, then one straight drive across the dining area to V. At V: a pivot to face the doors, a short wait
(the tag), one small pivot and a straight drive of about 400 mm onto the midline, a pause, maybe one short sidestep
(pivot, 150 mm, pivot), a small pivot to square, then a slow creep in to the doors. go_home: a short back-up off the
doors, a pivot, then the way home as before.

Not faults:

- A back-up of about 120 mm before go_home's first pivot (`event=back back_why=pivot_sweep`).
- The pivot at V may go either way. The sidestep is skipped when the car is already within 25 mm of the midline.
- The tag leaves the picture in the last 30 cm (`tag_lost_at_mm` about 300 to 400): the finish is on the ToF.

## Ordered steps

Each row is one physical setup; nothing changes between the rows except the trip number.

| Step | Setup | Moves | Power | Props | What to measure | Pass mark |
|---|---|---|---|---|---|---|
| 0 | Floor, car docked at home | no | as above | tape at the midline | tag 13 in map.json (Check first) | x -3546, y 9313, heading -2.3 |
| 1 | Floor, from the dock | yes | as above | as above | `python3 pi/tools/robotctl.py go_to_landmark landmark_id=island`; then tape: each front tyre to the doors; the midpoint between the front tyres to the midline tape; the result's `face` | arrived; both tyre gaps 200 +- 30 mm and within 20 mm of each other (square, about 6 deg on set C's front track); midpoint within +- 50 mm of the midline; Tier 0 0 |
| 2 | Floor, at the doors | yes | as above | as above | `python3 pi/tools/robotctl.py go_home` | arrived, docked at home (gap 30 to 110 mm) |
| 3 | Floor, from the dock | yes | as above | as above | trip 2: as step 1 | as step 1 |
| 4 | Floor, at the doors | yes | as above | as above | go_home | as step 2 |
| 5 | Floor, from the dock | yes | as above | as above | trip 3: as step 1 | as step 1 |
| 6 | Floor, at the doors | yes | as above | as above | go_home | as step 2 |

Record per trip in `island_face_run<N>.txt`: the run id, the result's `why`, `face` (`gap_mm`, `lateral_mm`,
`tag_lost_at_mm`, `lateral_at_v_mm`, `settle_lateral_mm`, `sidestep_lateral_mm` if any, `square_deg`), `tier0`, the
taped left and right tyre gaps, the taped midline offset (+ to the right seen facing the doors), and the go_home
result. A stop with `face_tag_not_seen`, `no_face` or `blocked`: note where the car stands and what was in front of it,
do not retry, and send the run folder.
