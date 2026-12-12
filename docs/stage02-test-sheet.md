# Stage 02 test sheet: measure the car

Goal: real numbers for speed, stopping distance, creep and spin, so the protocol presets (creep, slow, med, fast) get real mm/s values.

Sketch: `firmware/tools/s0_measure/s0_measure.ino`. Three logs come back, one per question: `s02_straight.txt`, `s02_creep.txt`, `s02_spin.txt`.

## Before you start

- [ ] Order the DFRobot SEN0253 IMU (fastest shipping wins).
- [ ] Wheel diameter: measure across the tire at 3 spots, write the average. Wheel diameter: 65-66__ mm
- [ ] Copy `jev_secrets.h` from the step 07 sketch folder into `s0_measure/`. Never commit it.
- [ ] Open `s0_measure.ino`, upload (USB or wireless), open the serial monitor at 115200, or run `nc robotcar.local 23`.
- [ ] Battery fully charged. Do all three parts in one sitting so the battery level is similar.
- [ ] Hardwood, at least 3 m clear ahead. Tape measure laid along the floor. Hand near the E-stop. Type `x` and Enter to abort a run.
- [ ] Send `h`. You should see the command list and "saved calibration: 7.006 ticks/deg".

## Part A: straight runs (log: s02_straight.txt)

For each run: put the car's front edge on 0 on the tape, type the command, wait for `RUN n DONE`, then read where the front edge stopped. That tape number is the true distance, including the coast after braking.

Command: `r <pwm> 2000`

| PWM | Run | Tape distance (mm) | Straight? (drifts left / right / ok) |
|---|---|---|---|
| 185 | 1 | | |
| 185 | 2 | | |
| 185 | 3 | | |
| 210 | 1 | | |
| 210 | 2 | | |
| 210 | 3 | | |
| 235 | 1 | | |
| 235 | 2 | | |
| 235 | 3 | | |

If a run stops with `stop=tier0`, something was within 150 mm. Clear the path and repeat it.

## Part B: creep (log: s02_creep.txt)

Creep is the lowest PWM that starts on the floor every time. Command: `r <pwm> 1500`, three tries per PWM, in this order: 160, 165, 170, 175, 180. Stop at the first PWM that starts 3 out of 3.

| PWM | Starts 3 of 3? (y/n) | Tape distance of one run (mm) | Both sides move? |
|---|---|---|---|
| 160 | | | |
| 165 | | | |
| 170 | | | |
| 175 | | | |
| 180 | | | |

Creep PWM: ____

## Part C: spin (log: s02_spin.txt)

Command: `s <pwm> 2000 l`, one run each at 170, 185, 200, 215. Then repeat 185 with `r` (right). The sketch prints the yaw it measured from the encoders. Watch the car: write whether the spin is smooth or stutters.

| PWM | Dir | Smooth? (smooth / stutters / stalls) | Rough turn you saw (deg, optional) |
|---|---|---|---|
| 170 | l | | |
| 185 | l | | |
| 200 | l | | |
| 215 | l | | |
| 185 | r | | |

Slowest smooth spin PWM: ____

## Send back

- [ ] The three log files (copy the monitor text into the files).
- [ ] The tables above (a photo is fine) and the wheel diameter.
- [ ] Anything odd: wheel slipping, a side that lags, a run that went crooked.

Claude then writes `docs/measurements.md`: ticks per mm, mm/s and stopping distance per PWM, the creep speed and the spin rate.

## Out of scope today

No obstacles, no WiFi tuning, no IMU. The IMU test is stage 04.
