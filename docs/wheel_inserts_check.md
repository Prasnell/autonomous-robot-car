# Wheel inserts check: set B with the 3D-printed inserts

When the harder inserts for set B arrive (same geometry, harder than the foam): measure set B again, then decide
whether go_home may turn while moving instead of pivoting (`moving_turns` in `pi/config/go_home.yaml`).

Why: set B with foam turns only a small share of a commanded turn while driving forward and almost all of it
pivoting (runs 20261101-090000-demo and -090200-demo), so go_home pivots for every direction change. Harder tyres
should scrub less. The share is `moving_turn_factor`; this sheet measures it.

## Setup card

| | |
|---|---|
| Room | hardwood only, never carpet |
| Area | 3 m x 2 m clear; the straight run needs 1.5 m of floor plus a box face at the end (the wheel trial's layout) |
| Props | the wheel trial's empty light-coloured cardboard box, tape measure, masking tape for marks |
| Car | wheel set B with the inserts, fw as flashed (2.4.1-gyro or 2.4.2-t0lat); on the floor for every step |
| Pi power | power bank (the car drives about 2 m from where it starts) |
| robotd | step 1 runs its own session (no robotd); steps 2 and 3: `demo_up.sh --quiet` |
| Speaker | `--quiet` between 21:00 and 08:00 |
| Hand | E-stop in hand every run; `robotctl stop` in a second terminal |

```
   step 1 (wheel trial):          box face
                                  +------+
                                  |      |
                                  +------+
                                     |  start mark as the wheel trial prints it
                                     P

   step 3 (arcs): car at A, 1.5 m clear ahead and 1 m to each side

          clear 1 m  <---  A  --->  clear 1 m
                           |
                       1.5 m clear ahead
```

## Steps

| # | Car | Moves | Measure | Pass / decision |
|---|---|---|---|---|
| 1 | floor, at P facing the box | `python3 pi/tools/wheel_trial.py --set B` (its own setup card and prompts) | ticks/mm by tape (straight run) and ticks/deg (the spin against the gyro) | the trial's own gate; accept its offer to save `WHEELS CAL B <ticks/mm>` and `WHEELS YAW B <ticks/deg>` |
| 2 | floor, anywhere clear | `python3 pi/tools/robotctl.py status` | HELLO / ST `tpm` and `tpd` show the new values, `wcal=1 ycal=1` | the saved values are in use |
| 3 | floor, at A | four arcs at slow: `python3 pi/tools/robotctl.py arc radius_mm=1000 deg=45 preset=slow`, then `deg=-45`, each twice; back to A between them | from bridge.log, each arc's `EVT ... deg=<gyro> ... de=<encoders>`: the share is deg / de | see below |

Read step 3 from the run folder (`pi/tools/demo_status.sh` prints it):

```
grep " EVT " <run folder>/bridge.log | grep "de=" | tail -4
```

An arc that ends `TIMEOUT` (the firmware's wheel travel cap) still counts: its `deg` and `de` are what happened.

Decision:

- Put the mean share of the four arcs in `moving_turn_factor`.
- Share about 0.6 or more, and the two directions within 0.15 of each other: set `moving_turns: true`, then run the
  go_home floor ladder (`docs/go_home_test_sheet.md`) steps 1 to 3 and compare with the pivot runs.
- Less: leave `moving_turns: false`; go_home keeps pivoting.

Both settings are read at the next go_home (no restart). Note the run IDs and the four shares in
`docs/measurements.md`.
