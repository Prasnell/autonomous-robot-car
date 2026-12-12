# Continuous go_home: floor test sheet (2026-11-01 evening)

What is tested: `go_home` as reworked on the evening of 2026-11-01 (`pi/robot/gohome.py`, robotd `_run_go_home`).
It drives home on a streamed VEL with the heading held on the gyro (re-checking the ToF and the tag at 10 Hz), fast
on open floor and slowing by distance, and changes direction with one quick pivot (TURN, ended on the gyro; set B
cannot arc while moving). Round an obstacle it keeps the side it chose until the obstacle is beside or behind the
car, backs up at most once per obstacle, and hands over to go_to_tag's DOCK final while still moving. Home not in
view at the start: it pivots in 45 deg steps looking for the tag first. No map, no box positions, no heading anchor.

Why the rework: the first version (little spins, short DRIVE legs) stopped between legs, never went above slow, and
between two tissue boxes 0.55 m apart went back and forth (runs 20261101-090100-demo and -090300-demo: backups of
120 mm with the same choice each time, 300 to 900 remembered points for two boxes, gaps it fits through counted as
closed). The fake reproduces that on tonight's layout with the floor's wide ToF zones (old code: 39 to 40 s, 4
back-ups with the same choice, 10 to 11 pivots, top speed 222; with box L 5 cm further away, two back-ups and
`dead_end` after 8.6 s); the new code goes round in 12 to 13 s with two pivots and no back-up.

Tuning: `pi/config/go_home.yaml`, read at every go_home: edit it between runs, no restart. Each run's values are
in controller.log (`go_home event=config`, with `vopen`, the open speed actually used, and `brake_zone`).

## Setup card

| | |
|---|---|
| Room | hardwood only, never carpet |
| Area | clear, at least 1.5 m either side of the line from P to the home box, 1 m behind P |
| Props | home box with tag 10 (280 mm up) against the wall; two light-coloured tissue boxes (L and R, lying flat, long side across the line); a low wall of light boxes about 1 m wide with a gap you can set (step 4); tape: the line from the tag out to P, marks at 1.0, 1.4, 2.05, 2.6 and 3.0 m from the home box face |
| Car | wheel set B, fw 2.4.1-gyro; on the floor for every step |
| Pi power | wall power is fine (the car stays within about 3.5 m); power bank if the cable drags |
| robotd | `demo_up.sh --max-speed 420` (med needs it; without it go_home stays at 275) |
| Speaker | `--quiet` between 21:00 and 08:00 |
| Hand | E-stop in hand every run; `robotctl stop` in a second terminal. Touching a tissue box is allowed while the limits are found; touching the wall boxes in step 4 counts as "touched" |

```
   wall
 +------+
 | HOME |  tag 10 on the face, 280 mm up
 +------+
    |  0 m (box face)
    |
    |  1.4 m  ====[ gap ]====   step 4: low wall across the line, the gap centred on it
    |
    |  2.05 m  [R]  about on the line (2 cm right, as the car faces home)     step 3
    |  1.3 m   [X]  4 cm right of the line                                   step 2 (one box)
    |  1.5 m   [E]  near edge 11 cm left of the line (box centre 22.5 cm left)   step 2b (box at the edge)
    |  2.6 m   [L]  24 cm left of the line                                   step 3
    |
    |  3.0 m  P  front tyres on the mark, car facing the tag (step 5: facing away)
```

Start every run the same way: car at P, front tyres on the 3.0 m mark, facing the tag (the tag in `world_state`
`visible`), robotd up and still for 3 s. Step 3 is tonight's layout (car 6 cm right of the line, 6 deg off).

## Commands

```
pi/tools/demo_up.sh --max-speed 420 --film       # add --quiet at night
python3 pi/tools/robotctl.py world_state         # tag10 in visible?
time python3 pi/tools/robotctl.py go_home        # the behaviour alone, blocks until it ends; prints route and elapsed_ms
python3 pi/tools/robotctl.py stop                # any time
pi/tools/demo_status.sh                          # prints the run folder
grep go_home <run folder>/controller.log | grep -v event=tick | grep -v event=config   # what it decided
grep -c " TIER0 " <run folder>/bridge.log        # Tier 0 count
```

Then the same by voice ("go home") once robotctl passes: the strategist must call `go_home` only.

## Steps

Time each run from the command to the car stopping (`elapsed_ms` in the result). "Closest pass": watch from the
side, or film it; note the smallest gap you saw between the car and a box (0 if it touched). Fake timings are from
`pi/test_go_home.py` (set B turn factors, --max-speed 420, the wide ToF zones the floor showed).

| # | Layout | Moves | Measure | Pass mark | Fake |
|---|---|---|---|---|---|
| 1 | open floor, no boxes | go home from P (3.0 m) | time; tape gap at the end; pivots (`route.pivots`); top speed (`route.max_v`) | arrived, gap 50 to 100 mm, at most 1 pivot, no stop before the dock, 0 Tier 0, `max_v` about 420 | 10.0 s, 0 pivots, 420 mm/s |
| 2 | one tissue box X, 1.3 m, 4 cm right | go home from P | time, closest pass, side spoken | arrived, gap 50 to 100, at most 3 pivots, no back-up, 0 Tier 0; it slows from med and turns away by about 0.8 m from the box (not at 0.4 m); one pivot to go round, then it drives (no second 3 to 4 deg pivot from the same spot); one "going round on my left/right" matching what you saw | 13.5 s, 2 pivots, closest 98 mm (2026-11-02) |
| 2b | one tissue box E at 1.5 m, near edge 11 cm left of the line (run 20261102-090000-demo's layout) | go home from P | time, where it slows and turns (distance to the box), closest pass, Tier 0 (`route.tier0`), back-ups for a pivot (`route.pivot_backs`) | arrived, 0 Tier 0, slowed to slow and the side chosen before 0.5 m from the box (about 0.8 m), one pivot to go round, no pivot into the box; if it ever stops close, it backs up a little before turning rather than turning into it | 12.7 s, 2 pivots, 0 Tier 0, side chosen 768 mm out, closest 178 mm (before the fix: 422 mm/s at 500 mm, pivot 9 mm from the box) |
| 3 | two tissue boxes: L 2.6 m 24 cm left, R 2.05 m about on the line (tonight's) | go home from P | time, closest pass to each, back-ups, sides spoken | arrived, no more than one back-up per box, never says left then right for the same box, 0 Tier 0; contact allowed | 13.9 s, 3 pivots, 0 back-ups, closest 129 mm (2026-11-02) |
| 4 | low wall across at 1.4 m with a 300 mm gap on the line (then 280, 260 to find the limit; see below) | go home from P | time, through the gap or round the end, closest pass | 300 mm: through the gap (not round the ends), arrived, 0 Tier 0; contact with the gap's sides allowed | 300 mm: 13.0 s, through, 0 pivots, closest 38 mm (2026-11-02) |
| 5 | open floor, car at P facing away from home | go home | time, degrees looked round (`route.find_deg`) | it says it is looking, finds the tag within one turn, arrives | 16.9 s, found after 140 deg |
| 6 | dead end: boxes round the car on all sides at about 40 cm (tag visible over them, or not) | go home | time, closest pass | `why: dead_end`, it says so, 0 Tier 0, no touch; at most one back-up | 12.5 s, closest 129 mm |

Repeat each step 3 times before moving on. Step 1 is the timed one: compare with tonight's 16.8 to 20 s.

Finding the tightest gap (step 4): keep `side_margin_mm: 30`, narrow the gap 300, 280, 260 (the car is 220 wide).
Then, at the narrowest gap it refuses, lower `side_margin_mm` (30, 20, 10) until it goes through. The tightest pass
is the smallest gap it goes through at least 2 runs in 3; note the margin used.

## When a step fails: what to change in go_home.yaml

| Seen | Change |
|---|---|
| goes round a gap it fits through, `blk=...g` in the `vel` / `turn` lines | `gap_slack_deg` up (6 to 7), or `side_margin_mm` down |
| passes closer than you like | `side_margin_mm` up (30 to 60) |
| turns away from a box late, then pivots big | `decide_mm` up (900 to 1100) |
| open floor stays slow | check `vopen` in `event=config` (robotd `--max-speed`); `decel_mm_s2` up (120 to 160) shortens the braking zone |
| Tier 0 while driving | `decel_mm_s2` down, `slow_zone_mm` up (500 to 600), `open_preset: slow` |
| Tier 0 during a pivot | `spin_tof_margin_mm` up (30 to 60), `spin_preset: creep` |
| edges along a box at creep (`note=edge_follow`, `sweep_block=`) | `spin_margin_mm` down (20 to 10) |
| `turn_cap` lines (the ESP32's wheel travel cap ended a TURN) | carried on, nothing to change; many in a row on one spot: a wheel scrubbing on a box |
| ping-pong turns near home | `handoff_bearing_deg` up (6 to 8) |
| gives up too soon / too late | `no_progress_s`, `no_progress_mm`, `search_max_deg`, `find_max_deg` |

## Notes

- Tier 0 at med on set B stops late (docs/tier0_retune.md: 330 ms detection, 20 mm by tape at the tyres against an
  85 mm pass mark). go_home never relies on it at med: the Pi's own profile is down to slow (275) by 500 mm from
  anything in the corridor (the braking zone starts about 920 mm out at 420), where Tier 0 stopped 89 mm by tape.
  At med Tier 0 is only the backstop for something that enters the corridor late; it will then likely touch.
- `event=turn_cap`: a TURN ended with EVT TIMEOUT on the firmware's wheel travel cap (1.5 x the angle's wheel travel).
  That was tonight's `esp32_timeout` (run 20261101-090100-demo at 222 s: TURN -41 creep, the gyro at -40, encoder
  degrees -72: the wheels slipped, the car was scrubbing beside a box). The gyro angle it reports is real, so go_home
  now carries on from there.
