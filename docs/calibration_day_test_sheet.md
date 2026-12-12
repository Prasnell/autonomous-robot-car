# Calibration day, set B (fw 2.4.0-gyro)

Set B (75 mm foam tyres, 73.5 mm loaded) is the chosen set. The washers are on all four wheels, the rear right tyre
is clear of the chassis and the front left wheel is re-aligned. This session measures the car after those fixes,
flashes 2.4.0 (gyro-based TURN and ARC, the heading hold on DRIVE and UNTIL), checks nothing regressed on the stand,
then runs the floor checks on set B and the trial's straight run once more as the "after" drift.

What it decides:

- **The 275 mm/s cap.** The Tier 0 runs at creep, slow, med and fast on set B, now calibrated (`wcal=1`, so its Tier 0
  thresholds are the real ones, not the uncalibrated set's higher ones). All four PASS: the cap can lift (your call).
  A miss at med or fast: the cap stays and Tier 0 needs a retune on B.
- **The drift after the wheel fixes**, two ways: DRIVE 1000 with the gyro heading hold (step 4, f_drive: what the car
  does now) and VEL with no hold (step 5: the wheels themselves, against 6 to 9 deg/m on 2026-10-30; +4.5 deg/m after the washers, 2026-10-31).
- **TURN on the gyro**, against line A.

Quiet hours: between 21:00 and 08:00 (Pi time) run `amixer -c UACDemoV10 sset PCM 15%` first. Nothing here plays
sound, but robotd does, and it must be stopped anyway: everything goes over the serial link.

## Setup card

```
Room:   hardwood only, never carpet. Two lanes side by side, set up once and left standing all session:
        LANE 1 (box lane) 2.5 x 1 m, LANE 2 (line A lane) 2.5 x 1.6 m, at least 0.5 m apart. Curtains closed
        (window light lowers the ToF's accuracy at range, docs/tof_far_range.md).
Clear:  nothing else within 0.5 m of either lane. For step 3b, the WALL SPOT: 2.3 m of clear floor out from a flat wall. Nothing behind the box within 0.5 m (the ToF must see the box
        face, not what is behind it).
Props:  ONE light-coloured, EMPTY cardboard box, face at least 30 cm wide and 40 cm TALL (a lower box lets the
        tilted ToF see over it at 1.5 m), at the far end of lane 1, face square to the lane.
        Painter's tape: LINE A (2.5 m, lane 2) and two start marks (lane 1 at 1.55 m, lane 2 at the near end).
        Tape measure, calipers (or two books with straight spines), a pen.
        The stand (wheels clear), and a book or a box that stands on its own for the bench (never held).
        E-stop in hand for every move.
Power:  LiPo connected (off for step 1). Pi on the power bank, both on the car, no cables, SSH from the Mac over
        WiFi. For step 2 the USB cable to the Mac if the WiFi upload fails.
        robotd stopped: ~/llm-robot-car/pi/tools/demo_down.sh. Night: amixer -c UACDemoV10 sset PCM 15%.

TOP VIEW

  LANE 1 (box lane): Tier 0 (f_tier0), DOCK (f_dock), the straight run (step 5)

   |#####|<-- 0.6 / 0.9 / 1.2 / 1.5 m from the ToF face: f_tier0 start, creep / slow / med / fast -->| car |
   | BOX |<-- 0.4 m: f_dock start -->|                                                                 ^ faces the box
   |#####|<------------------------- 1.55 m: START MARK 1 (front tyres), step 5 ------------------------->|
   face square to the lane                1 m wide: 0.5 m clear each side of the line the car drives on
                                                                    s06_floor shows the ToF live: place the car
                                                                    until it says IN RANGE

          0.5 m gap, nothing in it

  LANE 2 (line A lane): f_setup, TURN (f_turn), DRIVE (f_drive), the square (f_square)

   ======================== LINE A (painter's tape, 2.5 m, straight) ========================
        ^ about 30 cm
   [car]---> DRIVE 1000 slow, twice          START MARK 2 at the car's REAR face (f_drive, f_square)
   the car's left side parallel to line A; turns go RIGHT, away from line A
   square: 1 m to the right and back, so 1.3 m clear ahead of and to the right of the start mark

  WALL SPOT (step 3b only): a flat, light-coloured wall with 2.3 m of clear floor straight out from it, nothing
  standing against it in the middle 1 m. Tape marks on the floor at 300, 500, 1000, 1500 and 2000 mm from the
  wall, on one line square to it; the ToF FACE goes over each mark (the front tyres 50 mm further toward the wall).

   WALL ||<-300->|<-500->|<----- 1000 ----->|<------- 1500 ------->|<----------- 2000 ----------->|
        ||       x       x                  x                      x                              x  marks
        ||  car square to the wall (both front tyres the same distance from it), carried, not driven

  Gaps you type are from the box face to the FRONT-MOST point (the front tyres). The ToF face is about 50 mm
  behind them (f_setup measures it again: set B's tyres are 3 mm bigger in radius).

SESSION ORDER (each setup once; the two lanes stay up from step 4 to the end)
  1. Width and track after the washers           bench, LiPo off           into pi/config/car.yaml
  2. Flash 2.4.0, two console commands           Mac, car on the bench     STATUS shows fw=2.4.0-gyro
  3. s06 bench regression                        stand on the floor, wheels clear
  3b. ToF scale against a flat wall              WALL SPOT (below)         0.3, 0.5, 1.0, 1.5, 2.0 m
  4. s06_floor on set B                          lane 1 and lane 2         one run, checks in this order:
       f_power, f_setup (lane 2), f_tier0 (lane 1), f_turn (lane 2), f_drive (lane 2), f_dock (lane 1),
       f_square (lane 2), f_power_end
  5. The trial's straight run, the "after" drift  lane 1, start mark 1
```

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark | Time |
|---|---|---|---|---|---|---|---|
| 1 width, track | bench, LiPo off, wheels on the table | no | power bank | calipers or two books, tape measure | width: outside of the left tyres to outside of the right tyres, the widest point, front and rear axle; track: centre of the left tread to centre of the right tread, front and rear (outside minus one tyre width, or the mean of the outside and the inside gap) | none: the larger of front and rear into `pi/config/car.yaml` (`width_mm`, `track_mm`) | 15 min |
| 2 flash | bench | no | power bank or wall | USB cable if WiFi upload fails | STATUS after boot, then after `WHEELS YAW B 5.748` | `fw=2.4.0-gyro wheels=B tpm=2.062 wcal=1`, then `tpd=5.748 ycal=1`; `imu=ok` once the car has been still 2.5 s | 10 min |
| 3 bench | stand on the floor, wheels clear | wheels spin | power bank | book or box standing on its own, never held | the s06 bench in full (its own prompts; it sends IMU OFF: wheels up the gyro sees no turn) | check_s06.py: every bench row PASS | 10 min |
| 3b ToF scale | wall spot, square to the wall, ToF face over each mark (live readout IN RANGE) | no: carried between marks | power bank | the wall, tape measure, the floor marks | tape from the ToF face to the wall at each mark (type the reading); 3 GRIDs and 2 s of ToF per mark | the fit's worst residual 25 mm or less (it then writes the Pi-side correction); the cause it names (scale, crosstalk, floor) decides any further fix | 10 min |
| 4a f_power | lane 2 | no | power bank | multimeter or LiPo checker | Pi throttling and 5 V input; battery voltage on the balance plug | the floor power rows PASS | 3 min |
| 4b f_setup | lane 2 | no | power bank | tape measure, calipers | two points per face and their spacing; chassis length; width (the same number as step 1); ToF face behind the front tyres; ToF left of centre; rear axle to front tyres; wheelbase | none: used by the angle and gap checks | 8 min |
| 4c f_tier0 | lane 1, the ToF face 0.6 / 0.9 / 1.2 / 1.5 m from the box (the live readout says IN RANGE) | VEL at creep, slow, med, fast toward the box | power bank | the box | gap from the box face to the front tyres by tape after each stop | each preset: Tier 0 stops it with the gap 85 mm or more (135 at the ToF less the 50 mm setback). Stops the session at the first miss | 12 min |
| 4d f_turn | lane 2, left side parallel to line A, 30 cm from it | TURN 90, -90, 180 slow (ends on the gyro: EVT `hs=gyro`) | power bank | line A | line A to the two points on the named face, after each turn | each turn within 5 deg of the command | 10 min |
| 4e f_drive | lane 2, start mark 2 at the rear face, parallel to line A | DRIVE 1000 slow, twice (heading hold on the gyro) | power bank | line A, start mark 2 | start mark to the rear face along line A; line A to the two left points | 1000 +/- 15 mm, heading within 3 deg of the start | 10 min |
| 4f f_dock | lane 1, the ToF face 0.4 m from the box | DOCK ON, UNTIL creep to the box, twice | power bank | the box | gap from the box face to the front tyres by tape | 50 to 100 mm, no touch | 6 min |
| 4g f_square | lane 2, start mark 2, parallel to line A, 1.3 m clear ahead and right | 4 x (DRIVE 1000 slow, TURN -90 slow) | power bank | line A, start mark 2 | start mark to the rear face along line A; line A to the two left points; against the pose in ST | pose error at most 5% of the 4 m driven (200 mm) | 12 min |
| 4h f_power_end | lane 2 | no | power bank | multimeter | as 4a | as 4a | 2 min |
| 5 straight | lane 1, front tyres on start mark 1 (1.55 m from the box face, readout IN RANGE) | VEL slow for about 1.2 m, no heading hold | power bank | the box, tape measure | tape from the middle of the front tyres to the box face, square to it, before and after: ticks/mm by tape; gyro heading change in deg/m | reported, not judged: the "after" drift against yesterday's 9.0 / 5.9 / 7.2 deg/m (set A 3.4) | 5 min |

About 2 hours 15 minutes in all, with the moves between lanes.

## Exact command order

Every `(Pi)` line runs in an SSH session to the Pi, from `~/llm-robot-car`. `(ESP32)` lines are typed into the
ESP32 console (the Arduino IDE serial monitor at 115200, or `nc robotcar.local 23`), with the number in front as the
sequence ID.

```
# 0. Before anything (Pi)
cd ~/llm-robot-car && git pull
amixer -c UACDemoV10 sset PCM 15%                 # night only (21:00 to 08:00)
pi/tools/demo_down.sh                             # robotd off the serial link

# 1. Width and track (bench, LiPo off). Edit, then commit (Pi)
nano pi/config/car.yaml                           # width_mm: <mm>   track_mm: <mm>
python3 pi/tools/pivot_clearance.py               # prints the new width, track and the pivot clearance
git commit -am "car: width and track after the washers" && git push
# If width_mm changed: tell Claude Code, which updates the 162 / 212 mm numbers in pi/strategist/CLAUDE.md and
# pi/mcp_server.py (half the width + 50 and + 100) to match.

# 2. Flash 2.4.0 (Mac)
scp -r pi@<pi-hostname>.local:~/llm-robot-car/firmware/robot_v21 ~/Documents/Arduino/   # secrets.h is kept
# Arduino IDE: open robot_v21, upload. Then on the ESP32 console:
1 STATUS                                          # fw=2.4.0-gyro wheels=B tpm=2.062 wcal=1 tpd=6.394 ycal=0
2 WHEELS YAW B 5.748                              # ACK (fw 2.4.0 accepts 0.60 to 1.50 x the estimate)
3 STATUS                                          # tpd=5.748 ycal=1; imu=ok after 2.5 s still
# 5.748 is yesterday's slow spin against the gyro (185539-trialB). The bench needs it: wheels up it sends IMU OFF,
# and on 2.4.0 a set without a yaw calibration only takes TURN and ARC while the gyro is ready.
# If STATUS shows wheels=A: 4 WHEELS B. If tpm is not 2.062: 5 WHEELS CAL B 2.062.

# 3. s06 bench regression (Pi; the car on the stand on the floor, wheels clear)
python3 pi/tools/s06_bench.py                     # note the run ID it prints

# 3b. ToF scale (Pi; the wall spot, curtains closed)
python3 pi/tools/tof_scale.py --save              # writes pi/config/tof_correction.yaml when the fit is good
git commit -am "tof: range correction from the wall" && git push
#    The correction is used on the Pi only (object distances, robot/tofcal.py), never by Tier 0. If it names
#    crosstalk or the floor, tell Claude Code before changing anything on the car.

# 4. s06_floor on set B (Pi; lanes 1 and 2 set up)
python3 pi/tools/s06_floor.py --only f_power,f_setup,f_tier0,f_turn,f_drive,f_dock,f_square,f_power_end
python3 pi/tools/check_s06.py <bench run ID> <floor run ID>

# 5. The trial's straight run (Pi; lane 1, start mark 1)
python3 pi/tools/wheel_trial.py --set B --only t3_straight
#    At "Save ... ticks/mm (WHEELS CAL B ...)?": y if the value is 2.04 to 2.08 (it agrees with 2.062), else n and
#    tell Claude Code.
python3 pi/tools/check_trial.py <trial run ID>

# Afterwards (Pi): the speaker back for demos only by demo_up.sh; nothing here raised it.
```

## Notes

- **If the IMU is not ready** (`imu=init`, `bad` or `none` in STATUS): TURN, ARC, DRIVE and UNTIL run on the
  encoders as in 2.3.1 and their EVT says `hs=enc`. For step 4 the IMU must be `ok`: keep the car still for 2.5 s
  after power-up and check STATUS before f_turn.
- **A gyro TURN that never reaches its angle** ends with `EVT TIMEOUT` once the wheels have gone 1.5 x the travel the
  angle needs (+30 mm). On the floor that means a wheel slipping badly or the gyro stuck: stop and send the log.
- **f_tier0 stops the session at the first miss.** Then carry on with `--only f_turn,f_drive,f_dock,f_square,f_power_end`
  (the car measurements carry over from this run) and give check_s06.py both floor run IDs.
- **Step 5 is VEL, not DRIVE**: no heading hold, so it measures the wheels. f_drive measures what the car does with the
  hold. The trial's step 5 also reports ticks/mm by tape (the ToF's value is reference only).
- When diagnosing anything from this session, start from its own logs, not yesterday's.
