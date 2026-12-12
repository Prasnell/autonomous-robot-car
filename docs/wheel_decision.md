# Wheel decision

Written by `pi/tools/wheel_trial.py --compare` on 2026-10-30, from the wheel trial runs below (docs/wheel_trial_test_sheet.md). Regenerate it the same way; do not edit the numbers by hand.

Decided 2026-10-30: set B (75 mm soft rubber, foam-stuffed) is the chosen set. Set A (the hard wheels, tape off) is the baseline and the backup. This is not an A/B contest: set B has one hard gate (the creep spin reaches 360 by the gyro with no STALL), everything else is reported with what it costs.

## Runs

- Set A (baseline): `20261030-090100-trialA`. BASELINE DATA NOT VALID: 1 FAIL.
- Set B (chosen): `20261030-090200-trialB`. SET B GATE MET: the creep spin reaches 360 with no STALL.

## Numbers

| measure | set A (20261030-090100-trialA) | set B (20261030-090200-trialB) | B - A | cost |
|---|---|---|---|---|
| ticks/mm the run started with | 2.290 | 2.061 | -0.229 |  |
| ticks/mm measured, ToF (creep) | 2.388 | 2.302 | -0.086 |  |
| ticks/mm measured, tape (creep, step 1) | 2.172 | 2.342 | +0.171 |  |
| ticks/mm measured, tape (slow, step 3) | - | - |  |  |
| ticks/mm measured, ToF (slow) | 2.482 | 2.266 | -0.216 |  |
| ticks/mm saved | no | no |  |  |
| ticks/deg, creep spin | 5.997 | 4.923 | -1.073 |  |
| ticks/deg, slow spin | 6.710 | 5.748 | -0.962 |  |
| ticks/deg saved | ACK | REJ_bad_args |  |  |
| braking gap, slow | 85 mm | 114 mm | +29 mm | the speed cap stays until the Tier 0 retune passes on this set |
| braking gap, med | 85 mm | 111 mm | +26 mm | the speed cap stays until the Tier 0 retune passes on this set |
| Tier 0 threshold t0, slow | 204 mm | 213 mm | +9 mm |  |
| Tier 0 threshold t0, med | 231 mm | 248 mm | +17 mm |  |
| trigger reading (min), slow | 169 mm | 203 mm | +34 mm |  |
| trigger reading (min), med | 213 mm | 240 mm | +27 mm |  |
| after the Tier 0 trigger, slow | 10 mm | 12 mm | +3 mm |  |
| after the Tier 0 trigger, med | 11 mm | 15 mm | +3 mm |  |
| set calibrated when braking | yes | NO (t0 higher) |  |  |
| spin slip, creep | -16.8% | -28.1% | -11.2% | TURN depends more on the yaw calibration; the gyro corrects the pose heading |
| spin slip, slow | -4.4% | -9.7% | -5.3% | TURN depends more on the yaw calibration; the gyro corrects the pose heading |
| straight-line drift, slow | +3.4 deg/m | +9.0 deg/m | +5.6 deg/m | more steering correction; the gyro sees it at once |
| speed ripple, rear left | 7.2% | 5.8% | -1.4% | noisier odometry and speed control; re-pack the foam if it is large |
| speed ripple, rear right | 12.4% | 10.4% | -2.0% | noisier odometry and speed control; re-pack the foam if it is large |
| once per wheel turn, left | 2.6% | 3.4% |  | noisier odometry and speed control; re-pack the foam if it is large |
| once per wheel turn, right | 5.0% | 6.4% |  | noisier odometry and speed control; re-pack the foam if it is large |
| time to 360, creep | 7.6 s | 7.0 s | -0.5 s | slower spins and turn-around moves |
| time to 360, slow | 3.9 s | 3.8 s | -0.1 s | slower spins and turn-around moves |
| spin creep: STALL EVTs / stuck | 0 / 0.0 s | 0 / 0.0 s |  |  |
| result | BASELINE DATA NOT VALID: 1 FAIL | SET B GATE MET: the creep spin reaches 360 with no STALL |  |  |

## Calibration

- Set A: ticks/mm by tape 2.172 (ToF 2.388, reference only; saved: no), ticks/deg at creep 5.997, at slow 6.710 (saved: ACK).
- Set B: ticks/mm by tape 2.342 (ToF 2.302, reference only; saved: no), ticks/deg at creep 4.923, at slow 5.748 (saved: REJ_bad_args).

## Notes from the runs

Set A:
- t1_scale: nothing, just straight drive
- t2_spin: nothing
- t3_straight: nothing, good staright drive
- t4_brake: slight bend to left, may be 1-2 degrees

Set B:
- t1_scale: moving slower than tires A
- t2_spin: the first turn slightly more than 360. most likely second is also more
- t3_straight: slight 2-3 degree slant to left side
- t4_brake: straight drive, no slant

## Corrections

Written by hand on 2026-10-30, after the runs above; kept when the numbers are regenerated. Where this section and
the table disagree, this section wins.

- **Update 2026-10-31, after the washers: set B is 2.062 ticks/mm (`WHEELS CAL B 2.062`, saved).** The trial's
  straight run: 2678 ticks over 1298 mm by tape. At the old 2.090, DRIVE 1000 measured 1028 mm twice (s06_floor run
  20261031-090200). Drift with no heading hold: +4.5 deg/m (was 6 to 9 on 2026-10-30).
- **Set B's ticks/mm was 2.09, by tape, and saved (`WHEELS CAL B 2.090`) on 2026-10-30; replaced by 2.062 above.** The last t3_straight run on B (192601):
  2663 encoder ticks over 1272 mm by tape, curve allowance included. That matches the loaded diameter, 73.5 mm (2.10).
  The table's ToF values (2.302, 2.266) are wrong by the ToF's short reading (next point), and the step 1 tape value
  (2.342) spans only 400 mm, too short to trust.
- **Set B's diameter is 73.5 mm loaded** (axle height x 2, foam in); ground clearance 1.2 cm. In
  `pi/config/wheels.yaml` and in the firmware's estimate from fw 2.4.0 (the "started with" 2.061 above came from
  75 mm; 73.5 gives 2.103).
- **The ToF reads short at range.** About 1.6 m from a wall the centre read 100 to 125 mm short of the tape (1563
  against about 1690 at the ToF), about 26 mm short up close. With the small box at range the reading jumped by 641
  to 759 mm (the tilted ToF saw over it: that is set A's one FAIL above); against the wall the spread was only 16 to
  29 mm. Analysis and the recommended fix: docs/tof_far_range.md. The trial now takes ticks/mm from the tape only.
- **Drift: today's numbers are the "before" numbers.** B drifted left at slow by 9.0, 5.9 and 7.2 deg/m by the gyro
  over three runs (185539, 191759, 192601); A 3.4. Since then: the rear right tyre was found less than 1 mm from the
  chassis (fixed with a washer), the front left wheel was angled outward (being re-aligned), and washers go on all four
  wheels, which widens the track a little. The "after" number comes from the calibration day (fw 2.4.0 also holds the
  heading on the gyro, so DRIVE no longer drifts by this much).
- **Braking is not a fair comparison yet.** A left 85 mm at slow and med, B 111 to 130 mm, but B ran uncalibrated, so
  its Tier 0 thresholds were higher (213 / 248 against 204 / 231): the rows "Tier 0 threshold t0" and "set
  calibrated when braking" now show it. Travel after the trigger was about equal: A 10 to 11 mm, B 11 to 15 mm. The
  full Tier 0 floor run on B (creep to fast) is not done yet: it is on the calibration day sheet, and it decides
  whether the 275 mm/s cap can lift.
- **`WHEELS YAW B 4.923` was refused** (REJ bad_args: under 0.8 x 6.306). Ticks/deg depends on speed: creep 4.92
  against slow 5.75 on B, 6.00 against 6.71 on A. fw 2.4.0 widens the range to 0.60 to 1.50 x the estimate (from
  these measured values), the trial now offers the slow value, and the gyro ends TURN and ARC, so the yaw calibration
  is only the fallback.
