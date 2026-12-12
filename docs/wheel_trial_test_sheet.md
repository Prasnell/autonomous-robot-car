# Wheel trial (wheel_trial.py)

Firmware 2.3.1-wheels. Set B (75 mm soft rubber, foam-stuffed) is the chosen set (decided 2026-10-30). Set A (the
hard wheels, tape off) is the baseline and the backup. This is not an A/B contest: the trial on set A records the
baseline, the trial on set B calibrates set B and says what it costs against that baseline.
`pi/tools/wheel_trial.py` walks through each run; `pi/tools/check_trial.py` judges each run and prints the comparison
(thresholds in `pi/config/exit_criteria.yaml`, block `trial`). About 13 minutes per set. Everything goes over the
serial link, so robotd must be stopped (`demo_down.sh`).

| | Set A, baseline (`--set A`) | Set B, chosen (`--set B`) |
|---|---|---|
| Judged | only whether the data are valid: the ToF steady at rest wherever a number comes from it | one hard gate: the creep spin reaches 360 by the gyro with no STALL |
| Everything else | reported | reported, with what it costs against set A (`--compare`) |
| Save prompts (ticks/mm, ticks/deg) | default n: Enter keeps 2.29 and 7.006 | default y: Enter saves both and calibrates set B |

VEL, the gyro and the ToF only: never DRIVE or TURN. Set B is uncalibrated until this trial saves its ticks/mm (DRIVE,
TURN, ARC and UNTIL refused) and its ticks per degree (TURN and ARC refused). Tier 0 works as always on both sets.
After each step the trial asks for one line of notes (what you saw: a wheel hopping, the foam squashing, a noise);
Enter skips. They go into the log, the comparison and docs/wheel_decision.md.

Quiet hours: between 21:00 and 08:00 (Pi time) run `amixer -c UACDemoV10 sset PCM 15%` first. Nothing here plays
sound, but robotd and demo_up do.

## Setup card

```
Room:   hardwood only, never carpet. One straight run of floor about 2.5 m long and 1 m wide, clear.
Clear:  2.5 x 1 m: nothing within 50 cm of the line the car drives on, nothing behind the box within 50 cm of it
        (the ToF must see the box face, not the wall behind it).
Props:  a LIGHT-COLOURED, EMPTY cardboard box, at least 30 x 30 cm face, standing on the floor at one end of the
        run, its face square to the run (the ToF can miss black ones; empty, so a touch at med does no harm).
        One START MARK on the floor: a small piece of tape across the run 1.55 m from the box face, where the
        front tyres go. No tape lines along the run. A tape measure (optional readings in step 1).
        Calipers for set B's diameter (after the swap).
Power:  LiPo connected. Pi on the power bank, both on the car, no cables. SSH from the Mac over WiFi.
        robotd stopped: ~/llm-robot-car/pi/tools/demo_down.sh. E-stop in hand for every move.
        Night (21:00 to 08:00): amixer -c UACDemoV10 sset PCM 15% before anything that can play sound.

TOP VIEW (one run, 2.5 m)

   wall or clear                                                              clear behind (about 0.7 m)
   ......|<--------------------------- 1.55 m ---------------------------->|#######|.......
     [BOX]|                                                                 |  car  |
     face |<---- 0.55 m ---->| <- step 1 ends here (ToF reads about 0.6 m)  |#######|
          |                  |   step 2 spins here                          ^
          |                                                              START MARK: front tyres
          |<-------------------------- 1.60 m at the ToF (50 mm behind the tyres) -------------->|
                                   1 m wide: 50 cm clear each side of the line

Steps 1, 3 and 4 start from the start mark, square to the box (the readout says IN RANGE, 1500 to 1700 mm at the
ToF). Step 2 starts where step 1 ended. Carry the car (lift it): do not push it along the floor.

SESSION ORDER (each physical setup once)
  1. Flash 2.3.1 on the Mac, set A on the car                         car on the bench, USB or WiFi
  2. Bench rerun: s04 --from 4_tier0, then the full s06 bench          stand on the floor, wheels clear
  3. Baseline trial on set A                                           floor run above
  4. LiPo off, swap to set B, measure B's diameter (foam in)           bench; edit pi/config/wheels.yaml
  5. Trial on set B                                                    floor run above, same box and mark
  6. --compare (writes docs/wheel_decision.md)                         anywhere
```

| Part | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark | Time |
|---|---|---|---|---|---|---|---|
| 1 flash | bench, set A on | no | power bank or wall | USB cable if WiFi upload fails | HELLO / STATUS after boot | `fw=2.3.1-wheels wheels=A tpm=2.290 wcal=1 tpd=7.006 ycal=1` | 10 min |
| 2 bench rerun | stand on the floor, wheels clear | wheels spin | power bank | book or box standing on its own, never held | s04 from 4_tier0, s06 bench in full (their own sheets) | their checkers (check_s04.py, check_s06.py) | 20 min |
| 3 trial A | floor, start mark | yes, 4 steps below | power bank | box, start mark, tape measure | the steps below | data valid: ToF steady at rest | 13 min |
| 4 swap | bench, LiPo off | no | power bank | calipers | set B's diameter across the tread, foam in, off the ground | none: into pi/config/wheels.yaml | 15 min |
| 5 trial B | floor, start mark | yes, 4 steps below | power bank | box, start mark, tape measure | the steps below | the creep spin reaches 360 with no STALL | 13 min |
| 6 compare | anywhere | no | any | none | set A, set B, B - A, the cost of each difference, your notes | none | 2 min |

The steps of one trial (parts 3 and 5):

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Set A (baseline) | Set B (chosen) |
|---|---|---|---|---|---|---|---|
| 1 scale | floor, start mark, square to the box | creep forward about 1 m | power bank | box, start mark, tape measure (optional) | ToF center at rest before and after, encoder ticks over it: ticks/mm by the ToF (reference only, it reads 5% to 8% short). Optional: tape from the front tyres to the box face before and after: ticks/mm by tape | judged: ToF steady at rest (spread 15 mm up to 0.5 m, growing 20 mm per metre beyond: 37 at 1.6 m). Tape value offered, default n | reported. Tape value offered (WHEELS CAL), default y |
| 2 spin | floor, where step 1 ended, nothing within 40 cm | spins in place: creep left, then slow right, each until the gyro says 360 | power bank | box | STALL EVTs, stuck time, time to 360; encoder ticks per degree against the gyro (half the difference of the two sides' ticks, per gyro degree: the yaw calibration's definition), at creep and at slow; slip against set A's wheel travel per degree | reported. The slow value offered (WHEELS YAW) when both spins are clean and it is 0.60 to 1.50 x the estimate, default n | GATE: creep reaches 360 with no STALL. Same offer, default y |
| 3 straight | floor, start mark | slow forward about 1.2 m | power bank | box, tape measure | tape from the middle of the front tyres to the target face, square to it, before and after: ticks/mm by tape (with a curve allowance from the gyro), offered (WHEELS CAL); gyro heading change (deg per m); ticks/mm at slow by the ToF (reference); per-wheel speed ripple (sd / mean of ST vl / vr) and a once-per-wheel-turn component | judged: ToF steady at rest | reported |
| 4 brake | floor, start mark, twice | slow, then med, toward the box until Tier 0 stops it | power bank | box (empty: a touch is harmless) | gap at the tyres = ToF at rest less 50 mm; the threshold that fired (t0) and the reading that fired it (min); encoder distance after the trigger; whether the set was calibrated (uncalibrated: t0 higher, gap larger for that alone) | judged: ToF steady at rest | reported |

For safety, med braking is not run when slow stopped closer than 50 mm or without an EVT TIER0. The order keeps the
floor setup the same throughout: one room, one box, one start mark, the Pi on the power bank. Only the car's position
changes between steps (carried back to the start mark before steps 3, 4 slow and 4 med).

## Running it

```
# 1. flash 2.3.1 (set A on the car): docs/cheatsheet.md, Flashing 2.3.1-wheels
# 2. bench rerun, stand on the floor, wheels clear
~/llm-robot-car/pi/tools/demo_down.sh
python3 pi/tools/s04_imu.py --from 4_tier0
python3 pi/tools/s06_bench.py
# 3. baseline
python3 pi/tools/wheel_trial.py --set A          # Enter at the save prompts keeps set A's values
# 4. LiPo off, swap to set B, measure its diameter with the foam in, edit pi/config/wheels.yaml (sets: B: diameter_mm)
# 5. chosen set
python3 pi/tools/wheel_trial.py --set B          # y to "set B on the car?" sends WHEELS B; Enter at the saves
# 6.
python3 pi/tools/wheel_trial.py --compare        # newest trialA and trialB; writes docs/wheel_decision.md
python3 pi/tools/wheel_trial.py --set B --from t3_straight   # resume at a step after a problem
```

Prompts: SETUP before every placement (with a live ToF readout), NEXT (what will move) and WATCH (what to look at),
Enter to go, NOTES after each step. Each step's rows print right after it. The trial never stops early, except that
med braking is not run when slow braking stopped short.

## Reading the results

- **ticks/mm (tape)** is the number to calibrate with (changed 2026-10-30). The ToF reads 5% to 8% short at 0.6 to
  1.6 m (docs/tof_far_range.md), so its ticks/mm is shown for reference and never offered. Step 3 always asks for the
  tape; step 1 offers its tape value if both readings are typed. The tape path includes a small allowance for the
  curve the gyro saw. Saved at the prompt, or later by hand: `WHEELS CAL B <value>` (docs/cheatsheet.md).
- **ticks/deg** is the set's yaw calibration, measured against the gyro at creep and at slow; it depends on speed
  (2026-10-30: B 4.92 at creep, 5.75 at slow). The slow value is offered (TURN runs at slow most often). From fw 2.4.0
  the gyro ends TURN and ARC, so this is only the fallback when the IMU is not ready, and the encoder heading. Saved at
  the prompt, or by hand: `WHEELS YAW B <value>` (0.60 to 1.50 x the estimate).
- **slip** is 1 - gyro degrees / encoder degrees in the spin, with encoder degrees at set A's wheel travel per degree
  (7.006 / 2.29 = 3.06 mm) on both sets, so set A reads near 0 and set B shows how much more the soft tyres scrub.
- **stuck time** counts the spin's ST samples (10 Hz) with the gyro under 5 deg/s while the spin is commanded.
- **speed ripple** is the standard deviation of each wheel's measured speed over its mean, from 1 s after the start
  of the straight to the stop. The once-per-turn row is the largest Fourier component near the wheel-turn rate (mean
  speed / (pi x diameter from wheels.yaml)); it SHOWS at 3 times the rest of the spectrum and 2% of the mean or more.
  The encoders are on the motors, so an out-of-round tyre shows only through its load on the motor: no component does
  not prove the tyre round. 1.2 m is about 5 wheel turns, enough to see one, not to measure it finely.
- **after the trigger** is the encoder distance from Tier 0's EVT to rest: braking plus coast.
- **cost** (in `--compare`) is a fixed sentence per row saying what a worse number on set B means for the car.
