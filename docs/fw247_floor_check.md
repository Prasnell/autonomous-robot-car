# fw 2.4.7-cstart floor check (set C starts and stops)

What it checks: after fw 2.4.7, a short creep back-up on set C ends at its distance at about creep speed (on 2.4.6
five back-ups ended 16 to 53 mm short at 200 to 330 mm/s, run 20261205-090200-demo), a short forward creep DRIVE
starts gently and keeps its slide allowance, and DRIVE 1000 slow still lands on the tape. Background:
docs/wheel_set_c.md, "Starts and stops on fw 2.4.7"; docs/history.md 2026-12-05 night.

## Setup card

- Room: living room hardwood, never carpet. Clear strip about 2 m long and 0.8 m wide.
- Before anything: the rear right wheel's coupling tightened (it was slipping on the shaft on 2026-12-05). Without
  that, step 4's tape numbers mean nothing; steps 2 and 3 still show the start and the stop.
- Props: one light-coloured box (a tissue box or a cardboard box, flat face, 100 mm tall or more) on the floor at
  the end of the strip, face square to the car. Masking tape and a tape measure.
- Power: car on the 3S LiPo, Pi on the power bank. E-stop in hand for every move.
- Firmware: 2.4.7-cstart flashed by espota (docs/cheatsheet.md, ESP32 flashing), Erase All Flash never.
- Terminals on the Pi: (A) `python3 pi/robotd.py --tag fw247`, (B) `nc robotcar.local 23` (the ESP32's own log),
  (C) for the robotctl commands. Quiet hours (21:00 to 08:00): robotd caps its sound; nothing here raises it.

```
   box face                          car, facing the box
  +------+                       +-----------+
  |      |  <--- 120 mm --->     |  front    |  rear axle mark on tape (X0)
  | box  |    (front tyres)      |  tyres    |
  +------+                       +-----------+
                                 <-------- strip, 2 m clear behind and 1.5 m clear for step 4 -------->
```

| Step | Floor or stand | Moves | Power | Props | What to measure | Pass mark |
|---|---|---|---|---|---|---|
| 1 | Floor | No | LiPo + bank | Box | `robotctl.py status`: fw and set | `fw=2.4.7-cstart`, `wheels=C tpm=1.710 wcal=1`; terminal B's wheels line ends `kick 3 mm` |
| 2 | Floor | Back 130 | LiPo + bank | Box, car 120 mm off it | ToF before and after, EVT dist, ESP32 log line, ToF frames | EVT DONE dist -125 to -135; ToF up by abs(dist) within 10 and steady after the EVT; mean speed 90 to 160 mm/s |
| 3 | Floor | Forward 100 | LiPo + bank | Box, car where step 2 left it | The same | EVT DONE dist 85 to 100; ToF down by 90 to 110 (the slide after the EVT is allowed); mean 90 to 160 mm/s |
| 4 | Floor | Forward 1000, twice | LiPo + bank | Box moved off the strip, 1.5 m clear ahead | Tape: rear axle mark from X0, each run; EVT dist | Tape 980 to 1020 both runs, the two within 10 mm of each other; EVT dist 940 to 990 |

## Steps

1. Car on the strip, front tyres 120 mm from the box face (tape). Terminal C:
   `python3 pi/tools/robotctl.py status` and read `fw=` and `wheels=` in the reply.
2. `python3 pi/tools/robotctl.py status` (note its `tof` l / c / r: about 180 at 120 mm off the face), then
   `python3 pi/tools/robotctl.py drive mm=-130 preset=creep`, then `status` again.
   Note the reply's EVT dist. In terminal B, the lines for this move: `DRIVE n: braking (distance reached)` and
   `DRIVE n DONE after X ms | ticks RL=.. RR=.. | T ticks/s mean | dist=..`: mean speed = T / 1.71 mm/s.
   Watch the car: one smooth back-up, no lurch at the start.
3. From where step 2 left it (ToF about 310): `drive mm=100 preset=creep`, then `status`. The same notes.
4. CHANGE: move the box off the strip. Mark the rear axle position on the tape (X0), 1.5 m clear ahead.
   `drive mm=1000 preset=slow`, measure the rear axle from X0 by tape, note EVT dist. Back the car to X0 by hand,
   run it again. If the tape is outside 980 to 1020 on both, do not change WHEELS CAL by hand: run the wheel trial
   (`pi/tools/wheel_trial.py --set C`).

Log: save terminal B's output as `fw247_run1.txt` and give Claude Code the robotd run folder name
(`~/runs/<id>-fw247`); the ToF frames and ST lines in its bridge.log give the speed through each move.
If step 2 fails: note whether the car lurched (start kick) or stopped early (stop); the ESP32 log line tells which.
