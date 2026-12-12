# Picked up and set down: floor test sheet (2026-12-06, about 5 minutes)

What is tested: robotd noticing that the car was lifted and put down somewhere else (`robot/liftwatch.py`), unanchoring
the pose, saying so once, and the look round that the next go_home does before it drives (docs/control.md, Picked up
and set down). Also the remote's label when motion is latched (SAFETY STOP, no longer PATH BLOCKED). Pi code only:
nothing new runs on the ESP32 (the look round sends TURN and a backward DRIVE at creep, both floor-proven), so there
is no wheels-up step. The fake covered the logic (`python3 pi/test_lift.py`, and the replay of run
20261206-090300-demo's lift gave exactly one picked_up and one set_down).

## Setup card

| | |
|---|---|
| Room | living room, hardwood only, never carpet |
| Area | 1.5 m clear round spot B, and the line from B to tag 10 clear |
| Props | tag 10 on the wall as always; tape marks A and B on the floor; a sheet of paper to cover tag 10 (step 5) |
| Car | wheel set C, fw 2.4.7-cstart or 2.4.8-pinfix (either: the ESP32 is unchanged); on the floor for every step |
| Pi power | the power bank for every step (you lift the car) |
| robotd | `pi/tools/demo_up.sh` (the camera and the test tags, tag 10 is home). Add `--quiet` from 21:00 to 08:00 |
| Hand | E-stop in reach on every step. Lift the car by the chassis, not the wheels |

```
   wall with tag 10
   ====[10]==========================
          |
          |  1.2 m
          |
          A   car's front tyres here, facing tag 10
                                         B   about 1.0 m to the right of A and 0.3 m further out:
                                             car set down facing AWAY from the wall (tag 10 behind it,
                                             over its right shoulder), 1.5 m clear round it
```

## Commands

```
pi/tools/demo_up.sh --quiet                      # --quiet in quiet hours
RUN=$(ls -td ~/runs/*-demo | head -1)
python3 pi/tools/robotctl.py status | grep -E "src|heading|moved"
grep -E "picked_up|set_down|pose_unanchored|moved say|look_round" $RUN/robotd.log
grep look_round $RUN/controller.log
python3 pi/tools/robotctl.py turn deg=20
python3 pi/tools/robotctl.py go_home
python3 pi/tools/robotctl.py stop                # any time
python3 pi/tools/replay_lift.py $RUN             # afterwards: the same decisions from the logs
pi/tools/demo_down.sh
```

## Steps

One physical setup: the car starts at A each time it is placed; step 5 adds the paper. Fake values from
`pi/test_lift.py` (sim car, tag 10, set A wheels).

| # | Setup | Moves | Measure | Pass mark | Fake |
|---|---|---|---|---|---|
| 1 | car at A, facing tag 10, still 5 s | none | `robotctl.py status`: pose src | src `tag0`, heading anchored | anchored in about 1 s |
| 2 | car at A | lift it, carry it to B (about 3 s in the air), set it down facing away, hands off | the speaker; robotd.log `picked_up`, `set_down`, `pose_unanchored why=picked_up`, `moved say=1`; status | one `picked_up` (in the first second of the lift), one `set_down why=still` about 1.5 to 2 s after it touched down, the pose unanchored, and once, about 2 s later: "I've been moved. I'll look for home before I drive."; status heading unknown, moved true. No motion of its own | picked_up 0.3 s into the lift, set_down 2.4 s later, the line said once |
| 3 | car at B | `robotctl.py turn deg=20` | does it turn at once? robotd.log | it turns 20 deg with no look round (no `look_round` line), and no new picked_up | turn DONE, no look |
| 4 | car at B | `robotctl.py go_home` | the pivots (count them), the pause at each, then the drive; controller.log `look_round event=end`; the dock gap (tape) | about 45 deg pivots at creep with a 1 to 3 s pause each, stops pivoting once tag 10 is in view, then drives home and docks; `event=end anchored=True`; dock gap 50 to 100 mm; go_home's result has `look_round` | 4 pivots, anchored at the 5th stop, docked at 72 mm |
| 5 | CHANGE: cover tag 10 with the paper. Car docked at home | lift it, carry it to B, set it down facing away, wait for the line; then `robotctl.py go_home` | the stops; the result | 8 stops, 7 pivots of 45 deg (a full circle), no drive; the result `no_tag_found` after about 35 s | 8 stops, 7 pivots, 33 s |
| 6 | CHANGE: paper off. Car at B | `robotctl.py go_home` | as step 4 | as step 4 (the failed look did not leave anything stuck) | |
| 7 | car docked at home | `robotctl.py turn deg=90`, then `turn deg=-90`, then wait 10 s | robotd.log | no `picked_up` (motion of its own is never a lift) | none in the sim; none in the replays of 20261205-090200-demo and 20261206-090100-demo |
| 8 (optional, last) | car docked | switch the ESP32 off (as last night), then ask the voice remote "go home" | the remote's label | SAFETY STOP (not PATH BLOCKED); the strategist says the motor controller stopped answering. Then demo_down.sh, ESP32 on, demo_up.sh | the label test (`test_run_labels.py`) |

If step 2 gives no `picked_up`: run `replay_lift.py $RUN` and send the run folder; the gyro, encoder and ToF
values it saw are in bridge.log (ST every second, every 250 ms once a lift is suspected). If set_down comes late, it
waits for `set_down_ms` of stillness: hands off the car. Thresholds: `lift_*`, `set_down_*`, `look_round_*` in
`pi/config/pose_filter.yaml` (restart robotd after a change). If a look-round stop never anchors although tag 10 is in
view, look at `look_round event=stop ... wait_why=` in controller.log (too_far: the tag is further than the anchor
range; spread: the readings disagree).

## Logs

- robotd.log: `picked_up` (why gyro / encoders / tof_gyro and the values), `set_down`, `pose_unanchored
  why=picked_up`, `moved say=1`, `behavior_start` / `behavior_end name=look_round` (docs/logging.md).
- controller.log: `look_round event=start`, one `event=stop` per stop, `event=back`, `event=end`.
- bridge.log: ST every 250 ms while a lift is suspected or the car is up, every second otherwise.
