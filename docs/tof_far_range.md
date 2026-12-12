# ToF far range: why the centre reads short (analysis, 2026-10-30)

Analysis and recommendation only. Nothing in the firmware or in Tier 0's readings has changed.

## Data

Runs 20261030-090100-trialA, 185539-trialB, 191759-trialB and 192601-trialB. None of them has a GRID line, only
the 100 ms TOF stream (`l`, `c`, `r`: the minimum over columns 0-3, 2-5 and 4-7, rows 0 to 6 after the bottom-row
filter). So `c` is the minimum over 28 zones, and the stream cannot say which row the minimum came from. The column
can be narrowed down: `c == l` means the minimum is in column 2 or 3, `c == r` means column 4 or 5.

ToF at rest (median of about 10 frames). Expected = tape to the front tyres + 50 mm (the ToF face is 50 mm behind
them, measured 2026-10-24).

| run, step | target | tape (tyres) | expected at the ToF | `c` median | short by | ratio | where the minimum is |
|---|---|---|---|---|---|---|---|
| A t1 start | box | 1597 | 1647 | 1514 | 133 | 0.919 | `c == l` 10 of 11 frames: column 2 or 3 |
| A t1 end | box | 596 | 646 | 602 | 44 | 0.932 | `c == r` 10 of 10: column 4 or 5 |
| A t3, t4 starts (same mark) | box | (mark) | about 1647 | 1506 to 1509 | about 140 | 0.915 | `c == l` 9 to 11 of 11 |
| B t1 start | box | 1600 | 1650 | 1566 | 84 | 0.949 | `c == l` 8 of 10 |
| B t1 end | box | 1200 | 1250 | 1160 | 90 | 0.928 | mixed |
| B t3, t4 starts (191759, 192601) | wall (your note) | (mark) | about 1690 (your note) | 1563 to 1582 | 108 to 127 | 0.93 | cannot tell: `l` reads shorter still (columns 0 to 1) |

Your notes add: up close it read about 26 mm short. With the small box at range the reading jumped by 641 to 759 mm
(the zones saw over the box to the wall behind); against the wall the spread was only 16 to 29 mm.

## The candidates

1. **A nearer zone (the floor in row 6).** Row 6 spans about -5 to +2.5 degrees from 120 mm up, so its lower edge
   meets the floor about 1.4 m out. But on open floor row 6 read 2.1 to 2.3 m in stage 03 (docs/measurements.md),
   farther than the 1.65 m target, so a floor return should not be the minimum here. **Unlikely, but not ruled
   out**: a zone that holds the floor's grazing return and the target together can merge them into one shorter peak.
   A GRID at the start mark settles it: row 6 shorter than row 5 on a flat wall means the floor.
2. **The minimum over zones (noise).** The minimum of 28 noisy zones is biased short by about two standard deviations
   of one zone, and the noise grows with range (20 to 30 mm at 1.6 m). That gives perhaps 40 to 60 mm at 1.6 m, not
   130. Pure noise would also make the minimum wander between columns. Here it stays in the same columns frame after
   frame, and four separate placements on the same mark agree within 8 mm (1506 to 1514). **Part of the effect at
   most**, not the main cause.
3. **The tilt (17 to 18 degrees up).** On a flat wall the zones that look off-axis read *longer* (the slant
   distance), and the minimum comes from the zone closest to square to the wall, which is about the true distance.
   A tilt alone cannot make the minimum short. **Ruled out as a direct cause.** It does matter in two ways:
   it decides whether row 6 grazes the floor (1), and at range a small box fills only rows 5 to 6 and one or two
   columns, so the zones see over it (your 641 to 759 mm jumps).
4. **A scale error (the module's ranging).** The shortfall is roughly proportional, not far-only: 6.8% at 0.65 m and
   8.3% at 1.65 m on A, 5% to 7% on B. A plain offset would be the same in mm at every range. A fixed zone pulled
   short by crosstalk (the bracket or the camera next to the ToF reflecting into its window) also behaves like this:
   the error grows as the target's return weakens with range, and it sits in one place. That fits the minimum staying
   in the same columns. **Most likely**: a scale error or crosstalk in one or two zones. The data cannot tell those
   two apart without per-zone readings.

Also worth ruling out on the day: evening window light (infrared ambient lowers the ToF's accuracy at range), and the
50 mm setback (if the ranging origin were 26 mm further forward than the face, the near error would vanish, but the
far one would not).

## What it affects

- **Tier 0: nothing unsafe.** A ToF that reads short stops the car *earlier*, which is the safe direction. Today's
  gaps at the brake test (85 mm on A, 111 to 130 on B) include it. A correction that makes readings longer must
  never be applied to Tier 0's input without your OK; Tier 0 should keep the raw reading.
- **ticks/mm from the ToF: wrong by the same 5% to 8%.** That is why the ToF-based 2.27 disagreed with the tape's
  2.09. Job 3 makes the trial use the tape.
- **UNTIL and docking:** a stop distance set on the ToF ends 26 mm (close) to 100+ mm (far) farther from the target
  than asked. The dock at 50 to 100 mm is close range, where the error is about 26 mm: the car stops a little farther
  out. Still inside the window, but worth correcting once measured.
- **Distances the Pi reads from the TOF stream** (obstacle ranges, the map) are short by the same ratio.

## Recommendation

1. **Measure on calibration day, before deciding a fix.** Car square to a flat, light-coloured wall (not the small
   box), on hardwood, curtains closed. At ToF-face distances of 300, 600, 1000, 1300, 1600 and 2000 mm by tape: 10
   GRIDs (`GRID` on the ESP32 console, or the Pi) and 3 s of TOF stream each. Then once at 1600 mm with the box
   instead of the wall. From that: each zone's median and spread, which zone is the minimum, row 6 against row 5,
   and a fit of reading = k x true + b over the centre zones.
2. **Then the fix that matches:**
   - all centre zones short by about the same ratio (a scale error): a **range correction** true = (reading - b) / k,
     kept in `pi/config/` and applied on the Pi side only (the wheel trial, UNTIL targets the Pi asks for, map
     ranges). Tier 0 keeps the raw reading. If you want UNTIL corrected on the ESP32 too, that is a firmware change
     for your OK, applied to UNTIL's trigger only.
   - one or two zones short and the rest right (crosstalk): look for the bracket or the camera edge in that zone's
     view; a shroud, a small tilt change, or masking that zone for distance estimates (never for Tier 0).
   - row 6 shorter than row 5 on the wall (the floor): tilt the ToF up a notch (the remount rule in
     docs/measurements.md).
3. **For the wheel trial now:** ticks/mm by tape only (job 3), and far readings against a wall or a box at least 40 cm
   tall, never the small box.
