# Stage 04 IMU bench session (s04_imu.py)

Firmware 2.2.0-imu or 2.2.1-imu (2.2.1 adds `min=` to EVT TIER0) with the LSM6DSOX gyro. `pi/tools/s04_imu.py` walks through it; `pi/tools/check_s04.py` judges the
run (thresholds in `pi/config/exit_criteria.yaml`, block `s04`). About 15 minutes: 5 of them are the car standing
still. Everything goes over the serial link, so robotd must be stopped (`demo_down.sh`).

## Setup card

```
Room:   any room with a sturdy table and hardwood floor. No floor driving in this session: the wheels only spin
        on the stand, and the stand goes ON THE FLOOR for step 4 (not on the table), all four wheels clear of it.
Clear:  60 x 60 cm of table in front of the straight edge (the 360 turn sweeps about 33 cm across).
Props:  a STRAIGHT EDGE at least 40 cm long, taped or clamped to the table so it cannot move: a long ruler,
        a plank, a big hardback book. The car's stand. A light-coloured book or box for step 4b (the ToF
        can miss black ones), and something solid to rest it on so its middle is at the ToF's height (a box
        or a stack of books). The target stands on its own: never hold it, and keep hands out of the ToF's
        view once it is placed. Two runs on 2026-10-29 failed because a held target came 80 to 100 mm
        closer while the wheels spun.
Power:  LiPo connected (the ESP32 runs from it; the motors only in 4b). Pi on the power bank, both on the car,
        for the whole session: the turns carry the car round, so no cables. SSH from the Mac over WiFi.
        robotd stopped: ~/llm-robot-car/pi/tools/demo_down.sh

TABLE, steps 1 to 3 (top view)                         STAND ON THE FLOOR, step 4 (side view)

 =========================  straight edge, fixed        car on its stand, wheels clear
     ##          ##         <- both FRONT tyres                  ToF                [book]
   +--------------+            touching the edge         [car]---> . . . . . . .   [ on a ]
   |   car, nose  |                                      [stand]                    [ box  ]
   |   to the     |         every turn starts here     ========================= floor ====
   |   edge       |                                       4a: nothing within 50 cm
                                                          4b: 21.5 to 24.5 cm, then 9 to 14 cm,
                                                              from the ToF face; never held
   +--------------+
     ##          ##
   (60 x 60 cm clear)

Turns, all starting with both FRONT tyres against the edge:
  90 left   turn counter-clockwise (from above) until both RIGHT tyres touch the edge
  90 right  turn clockwise until both LEFT tyres touch the edge
  360 left  a full turn counter-clockwise until both FRONT tyres touch the edge again
  Turn smoothly, about a quarter turn per second or slower. Lift the car or slide it, either is fine.
```

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark |
|---|---|---|---|---|---|---|
| 1 scan | table, on its wheels, front tyres on the edge | no | power bank | straight edge | ST i2c and imu | ToF 0x33 and the IMU at 0x6A or 0x6B; imu=ok, hs=gyro within 10 s; bias within 3 deg/s |
| 2 drift | same place, nobody touching the car or the table | no | power bank | straight edge | gyro heading (ST hg) for 5 minutes | at most 1 deg per minute; encoder heading within 0.5 deg; reads at 180 Hz or more, none failed |
| 3 turns | table, turned by hand | by hand | power bank | straight edge | gyro heading change from tyres-on-the-edge to tyres-on-the-edge | 90 left and 90 right within 2 deg, 360 left within 3 deg |
| CHANGE | stand on the floor (not the table), car on it, all four wheels clear | | power bank | edge no longer used | | |
| 4a timing | stand on the floor, nothing within 50 cm in front | no | power bank | none | ST timing, 30 s with IMU POLL OFF (2.1.3's I2C bus), then 30 s with IMU POLL ON | POLL ON no worse than OFF by: ToF age mean 3 ms, max 15 ms; ToF read mean 3 ms; frame gap max 15 ms; loop mean 100 us, max 1000 us; control cycle gap max 5 ms. Both: ToF age max under 200 ms, cycle gap max 40 ms, TOF lines at most 180 ms apart |
| 4b Tier 0 | stand on the floor, the book or box upright in front of the ToF, resting on something solid, never held, hands clear | wheels spin | power bank | book or box at 23 cm, then 11 cm | EVT of each VEL; ToF center before and after each move | at 21.5 to 24.5 cm: fast stopped (t0 240 to 270), creep not; at 9 to 14 cm: creep stopped (t0 150). A move whose target reads more than 20 mm different after it: SKIPPED, target moved, repeat |

Boot the car where it will stand still for step 1 (the gyro measures its bias in the first 2.5 s of stillness after
power-on; until then ST says imu=init and the heading comes from the encoders).

## Running it

```
~/llm-robot-car/pi/tools/demo_down.sh
python3 pi/tools/s04_imu.py                     # prints this card, then step by step
python3 pi/tools/s04_imu.py --from 4_turns      # resume at a step; then check_s04.py OLD_RUN NEW_RUN
python3 pi/tools/check_s04.py                   # judge the newest run again
```

Prompts: SETUP before every step, NEXT (what will happen) and WATCH (what to look at), Enter to go. A CHANGE banner
waits before the move to the stand. The session stops at the first step with a FAIL.
