# Anchor tags test sheet (stage 2 of the semantic find-the-ball plan)

Purpose: check that the driving camera reads the home tag (10) and the three anchor tags (11, 12, 13) well enough
from where the car will drive: at 1.0, 2.0 and 3.0 m head-on and at 2.0 m from 45 degrees off. Tag 10 now lives on
a wall (no box) and is still home: go_home docks on it. Tags 11 to 13 only correct the pose; robotd never drives to
them (`go_to_tag` on an anchor is refused before anything moves).

Tool: `pi/tools/tagcheck.py --serve`, a phone page on port 8091. It opens the camera only, never the serial port or
robotd's socket, so nothing it does can move the car. It reads the tags with robotd's own detector and distance math
at robotd's rate (10 frames a second), so its numbers are the ones the car will use. Branch `semantic`.

## What the distance reading is

The page's distance is robotd's tag distance: the **horizontal distance from the camera lens to the tag's centre**
(the tag's 280 mm height is taken out, so it is the distance along the floor, not the slant).

- Head-on, that is the tape from the **wall face under the tag** straight out to the **point under the camera lens**.
- The camera lens is on the car's centre line, **35 mm behind the front of the front tyres**. So for a lens distance
  of 1000 mm the front tyres go on the 965 mm mark; 2000 on 1965; 3000 on 2965. The page prints the mark for each
  position.
- Measure from the face the tag is taped to, not from a skirting board or a recessed kick plate below it: hold the
  tape's end against the wall (or the island's door face) right under the tag, or hang a plumb line (string and a
  key) from the tag's centre and measure from where it touches the floor. If the board sticks out, add its thickness
  to every mark.

Placing the car on a mark: car centre line over the tape (the tape runs under the middle of the car, between the
front tyres), the front of both front tyres just touching the mark across the tape, the car pointed straight at the
tag (sight along the tape: the tag should sit in the middle of the car's nose). The page's live bearing should read
within a few degrees of 0 once it is placed.

## Setup card

```
Room:   living room (tag 10, tag 11), family area (tag 12), kitchen (tag 13). The car does not drive in this test; it
        is placed by hand. Hardwood only for any later driving: note on the results if a tag's line crosses a rug.
Clear:  for each tag, its centre line straight out from the wall to 3.1 m, about 0.4 m either side, and on one side
        the 45 degree line out to 2.1 m. Move chairs out of these lines for the minutes that tag takes.
Props:  the four tags (10 already printed; 11, 12, 13 from docs/tags/anchor_*.pdf), painter's tape, a 5 m tape
        measure, a ruler, a pencil, the phone. Nothing new stands on the floor: the marks are tape.
Power:  motors off (LiPo unplugged). robotd stopped (pi/tools/demo_down.sh). Pi on the power bank, no cables, so the
        car can be carried tag to tag. Changing the Pi's supply means sudo shutdown now first. Nothing plays sound.
Light:  daylight, curtains as usual, room lights as usual. Note the time.
Phone:  same Wi-Fi as the Pi, http://<pi-hostname>.local:8091 (the page also prints the IP).
```

Tag placement (done once, all four, before the car is involved):

| Tag | Where | Faces |
|---|---|---|
| 10 (home) | living room wall opposite the piano, next to the end table | into the living room, toward the piano |
| 11 (anchor) | living room front wall | the hallway |
| 12 (anchor) | family area wall beside the couch | the hallway |
| 13 (anchor) | kitchen island face toward the dining table | the dining table |

All four: taped flat at all four corners (no bulge, no curl: a bulging tag reads the wrong distance), the black
square's sides vertical (use the tape measure as a plumb line), **centre 280 mm above the floor**. Check the height:
the black square is 162.6 mm, so its **bottom edge is 199 mm and its top edge 361 mm above the floor**, both within
5 mm, measured on both sides of the square. Tag 10 replaces its old place on the box: the box is no longer used.

Tag 10 clearance (docking): from the tag's centre line, **at least 30 cm of clear wall on each side**, floor to
400 mm up, with nothing standing out from the wall in that strip (the end table included) for 50 cm into the room.
Measure along the wall from the tag's centre to the nearest edge of the end table. Under 30 cm: move the tag (or the
table) before the check, and tell Claude, because go_home treats anything within `target_mm` (pi/config/go_home.yaml)
of the home tag as the wall itself, not an obstacle.

Print check (before taping): each page has a bar under the tag. With a ruler: the bar is **100 mm** and the black
square's edge **162.6 mm**, both within 1 mm. Otherwise the printer scaled it: print again at 100% ("Actual size",
no fit to page). All four tags must be the same size; robotd's distances scale with it.

Per tag, the tape (laid once, all four of that tag's positions use it):

```
          wall  ==========[TAG]===========     tag centre 280 mm up; F = the floor point under it (the plumb line)
                            F
                            |\
                            | \                 centre line: square to the wall (3-4-5: 300 mm along the wall from
                            |  \                F, 400 mm out, the diagonal between them is 500 mm)
                     965 ---+   \               front tyre marks on the centre line: 965, 1965, 2965 mm from F
                            |    \
                            |     \  swung tape: from F through S, reads 2000 at S
                    1414 ---+------S            S, the side mark: 1414 mm out along the centre line, then 1414 mm
                            |     /\            parallel to the wall (either side, wherever there is room)
                    1965 ---+    /  1965 mark on the swung tape: front tyres for side45-200
                            |
                    2965 ---+                   car on each mark: centre line over the tape, pointed at F
```

## Session order

```
SESSION ORDER
  0. print check; tape all four tags; height check x4; tag 10 clearance        no car
  1. demo_down; start the page in tmux; phone on the page                       Pi on the power bank, motors off
  2. tag 10: lay its tape; t10-head-100, t10-head-200, t10-head-300, t10-side45-200
     CHANGE: carry the car and the tape measure to tag 11
  3. tag 11: lay its tape; t11-head-100, t11-head-200, t11-head-300, t11-side45-200
     CHANGE: to the family area, tag 12
  4. tag 12: lay its tape; t12-head-100, t12-head-200, t12-head-300, t12-side45-200
     CHANGE: to the kitchen, tag 13
  5. tag 13: lay its tape; t13-head-100, t13-head-200, t13-head-300, t13-side45-200; then Finish
  6. a 2.0 m fail: re-tape that tag, Back to the entry, Log it again (below)
```

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark | Time |
|---|---|---|---|---|---|---|---|
| 0 tags | none | no | none | tags, ruler, tape measure, painter's tape | print: bar 100 mm, black square 162.6 mm; each tag: floor to the black square's bottom and top edges; tag 10: its centre to the end table, along the wall | within 1 mm; 199 and 361 mm within 5; 30 cm or more each side | 15 min |
| 1 preflight | on the floor at tag 10 | no | power bank | phone | the page's live view with tag 10 in front of the car | page shows t10-head-100, live view lists 10, camera ok, about 10 frames/s | 3 min |
| 2 to 5, head-100 | floor, front tyres on 965 | no, placed by hand | power bank | tape | 5 s Log: decode share, median distance (lens to tag centre) | decode 90% or more, distance 950 to 1050 mm | 1 min |
| head-200 | floor, front tyres on 1965 | no | power bank | tape | the same | decode 90% or more, distance 1900 to 2100 mm | 1 min |
| head-300 | floor, front tyres on 2965 | no | power bank | tape | the same | bonus: decode 50% or more (never a fail) | 1 min |
| side45-200 | floor, front tyres on 1965 of the swung tape | no | power bank | tape | the same | decode 80% or more (distance shown, not graded) | 2 min |
| Finish | anywhere | no | power bank | phone | the page's table | every head-100, head-200 and side45-200 PASS | 1 min |

Each tag takes about 6 minutes with its tape; about 40 minutes in all. The pass marks live in
`pi/config/exit_criteria.yaml` (block `tagcheck`); the page shows each position's mark under its name.

## Running it

```
pi/tools/demo_down.sh                                 # robotd must not hold the camera
tmux new -s tagcheck                                  # the page survives a dropped SSH link
python3 pi/tools/tagcheck.py --serve                  # prints the URLs for the phone
```

On the phone: the live view at the top shows every tag in view (distance, bearing with left positive, height, the
share of the last 3 s of frames that decoded it); the position's own tag is green. Place the car, wait until the
live distance has settled (2 s), then **Log**: 5 s of readings, keep still and out of the camera's view. The page
moves to the next position. **Skip** moves on without logging, **Back** goes to the position before (Log again
overwrites it). **Finish** shows the table and writes `~/tagchecks/<YYYYMMDD-HHMMSS>/results.csv`. Ctrl+C in the
terminal also writes it.

If the camera is busy, tagcheck.py says who holds it and what to run first (the same message as snap.py) and stops
nothing itself.

## A tag that fails at 2.0 m

If head-200 or side45-200 fails for a tag: re-tape that tag to face the driving line more directly (turn it on the
wall toward where the car will pass, or move it along the wall to a flatter spot), keep its centre at 280 mm, then
**Back** to the failed position and Log it again. Re-check that tag's head-100 too. Note on the results which tag
was re-taped and how; the direction its face points goes into the map later with `tag_set`.

A head-300 below its mark is reported (no bonus), not a fail: the anchors correct the pose from closer in.

## Results

- `results.csv`: one row per position: entry, tag, position, nominal_mm, frames, decoded, decode_pct,
  dist_median_mm, dist_err_pct, dist_sd_mm, bearing_median_deg, heading_median_deg, height_median_mm (a check on the
  280 mm placement), pass_mark, result (PASS, FAIL, BONUS, NO BONUS or not logged), logged_at.
- `readings.csv`: every frame of every Log (a re-log is kept as well, with its own logged_at).
- Copy to the Mac: `scp -r pi@<pi-hostname>.local:~/tagchecks/<YYYYMMDD-HHMMSS> .`

Not in this check: entering the anchors' spots in the map. Until each is entered with `tag_set` (docs/control.md,
home frame: the floor point under the tag's centre and the direction its face points) robotd logs their sightings
as `tag_seen ... why=tag_pose_unknown` and they correct nothing.
