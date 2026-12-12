# Phone joystick: floor test sheet (semantic stage 3, 2026-11-11)

What is tested: driving the car by hand from the phone page (`pi/tools/joystick.py`), through robotd's teleop ops
(docs/control.md, teleop; the mapping in `pi/robot/teleop.py`, tuning `pi/config/teleop.yaml`). Stage 4 (the manual
mapping drive) uses this joystick, so the last step is the stage 4 route without the recorder.

How the stick maps to motion (wheel set B turns only 12 to 19% of a commanded turn while driving forward and about
100% pivoting, CLAUDE.md):

- Up (within `drive_cone_deg` of straight up): straight ahead, heading held on the gyro as go_home does. Speed by how
  far you push, from creep to the speed chosen (creep, slow, med; capped by robotd `--max-speed`). A little sideways
  inside that cone only trims the held heading, gently (set B barely turns while moving).
- Sideways, and the diagonals: a pivot on the spot, right or left by the side you push. A light push pivots at creep,
  a full one at `pivot_max_mm_s`.
- Pulled down past the ring (the blue wedge): one short back-up of `back_mm` per pull (a DRIVE backward; the ESP32
  caps every backward command). Hold it: nothing more. Let go and pull again for another.
- Let go, or back to the centre: the car stops at once (BRAKE).
- No stick update for `deadman_ms` (Wi-Fi gone, phone locked, page hidden or closed): robotd stops the car. Hiding or
  closing the page also sends a stop at once. After any stop but a plain release the car waits until you centre the
  stick.
- STOP: robotd's stop op (as the voice remote's hard stop). It acts the moment your thumb lands (not on lifting it).
  It ends the session; tap Start driving again.

The page (2026-11-13) fits the phone in portrait without scrolling: the camera (on from the start, with the ToF left /
centre / right over its bottom edge and its delay in the corner), the note, the speed, the mapping row, then the stick
with STOP, Start driving and End beside it. The panorama thumbnails, the mapping report and the help are below: scroll
by dragging the camera or the note. The page does not zoom (pinch, double-tap and long-press are stopped); if it ever
ends up zoomed, a yellow Reset view button appears in the top corner. The Camera button turns the view off and on;
driving never depends on it.
- While the joystick drives, nothing else can move the car: the strategist, go_home and robotctl moves get
  `teleop_active`.

No wheels-up step: nothing new runs on the ESP32 (teleop sends VEL, DRIVE, BRAKE and STOP, all floor-proven on fw
2.4.1-gyro), and the stopping distances, the dead-man and the pivots only mean something on the floor. The fake
covered the logic (`python3 pi/test_teleop.py`).

## Setup card

| | |
|---|---|
| Room | steps 1 to 6: living room, hardwood only, never carpet. Step 7: the whole route, hardwood and the kitchen tile (a hard floor; no rugs on the route) |
| Area | steps 1 to 5: a clear lane at least 3.5 m long and 1.5 m wide, nothing within 1 m of its sides |
| Props | tape: a start line S, marks M1 at 1.0 m and M2 at 2.0 m from S along the lane, a tape measure on the floor beside the lane; step 5: one light-coloured box (the home box or a tissue box standing on end) |
| Car | wheel set B, fw 2.4.1-gyro; on the floor for every step |
| Pi power | the power bank for every step (the car drives through the house; no cable) |
| Phone | on the home Wi-Fi, screen brightness up, auto-lock off for the session if you can; the page at the URL demo_up prints |
| robotd | `demo_up.sh --joystick --max-speed 420` (med needs 420; without it med is capped at 275). Add `--quiet` from 21:00 to 08:00 |
| Hand | E-stop in your other hand on every step; the page's STOP under your thumb |

```
   living room, hardwood                                      step 5 only:
                                                               [BOX] light-coloured, at the lane's end
   |<------------------------- 3.5 m clear lane --------------------->|
   S ===========|============================|========================|
   start line   M1 (1.0 m)                   M2 (2.0 m)
   front tyres on S, car facing along the lane
   tape measure on the floor beside the lane, 0 at S
```

Route for step 7 (no tape):

```
   living room ---- hallway ---- family area ---- kitchen: round the island and back
   (start at S)                                    +-----------------+
                                                   |     island      |   loop 3 to 4 ft wide, tile
                                                   +-----------------+
```

## Commands

```
pi/tools/demo_up.sh --joystick --max-speed 420 --quiet   # prints the joystick URL; --quiet in quiet hours
pi/tools/demo_status.sh                                  # what runs, and the run folder
python3 pi/tools/robotctl.py teleop_state                # what the page sees
python3 pi/tools/robotctl.py stop                        # any time
python3 pi/tools/check_s3_joystick.py                    # after the last step: PASS or FAIL per criterion
pi/tools/demo_down.sh
```

## Steps

Do them in this order: the lane is set up once for steps 1 to 5 (the box goes in for step 5 only), then the route.
Fake values are from `pi/test_teleop.py` (fake ESP32, set B turn factors, --max-speed 420).

| # | Setup | Moves | Measure | Pass mark | Fake |
|---|---|---|---|---|---|
| 0 | CHANGE: Pi on the power bank. Car at S, still | none | demo_up prints OK and the URL; open it on the phone. The link light, ToF left / centre / right, the camera (on by itself) and the delay in its corner. Then try to zoom: pinch, double-tap the note, double-tap a speed button, long-press the stick and STOP. Tap Camera off and on | link light green with a round trip under 100 ms; ToF numbers change when you move a hand in front; the camera shows the lane at about 8 frames a second, its corner under 300 ms; nothing zooms or selects text, no menu pops up, the double-tapped speed button is selected; the stick, STOP, speed, mapping row and camera all on screen without scrolling | page and frame served; camera 45 ms on the Pi |
| 1 | the lane, car at S | Start driving, centre the stick once, push up gently at creep to M1, let go | does it move before you centre the stick? Does it stop when you let go? | no motion before the first centre; stops on release; drives straight (eye) | unarmed: 0 mm |
| 2 | the lane, car at S | at slow: full push from S, let go as the front tyres pass M1. Three times (back to S each time). Then at med the same, letting go at M2 (it needs about 1 m to reach med) | where the front tyres stop, from the mark (tape): your thumb to rest, so it includes the Wi-Fi and your reaction; the page's last stop says `release` | the checker's figure (robotd's release to rest, on the encoders) within `stop_dist_max_mm` at slow and at med; write down the tape figures too (they will be longer by the link's delay) | 13 to 31 mm at slow, 42 mm at med (fake physics, not the car's) |
| 3 | the lane, car at S | at slow, full push; halfway to M2 turn the phone's Wi-Fi off (Control Centre). Then Wi-Fi back on, stick still pushed. Then let go, push again. Repeat once locking the phone mid-drive instead | how far it rolled after Wi-Fi off; whether it moved when Wi-Fi came back with the stick pushed | stops within about 150 mm of where Wi-Fi went off; no motion when the link returns until you centre; the page says "Centre the stick"; locking the phone stops it at once (`page_hidden`) | dead-man after 318 to 321 ms; no motion with the stick held |
| 4 | the lane, car at S | at slow, full push; tap STOP before M2. Then Start driving again and drive back to S | stop distance (eye); the page says ended (stopped, joystick) | the car stops; the session ends; Start works again | STOP on the wire, session ended |
| 5 | CHANGE: the light box across the lane 1.5 m past M2. Car at S | at slow, full push straight at the box and keep pushing. Centre, pull back once, pivot away. Then at med from S | gap from the front tyres to the box after Tier 0 (tape); the page's TIER 0 banner and the phone's buzz; does it creep on while you keep pushing? | Tier 0 stops it without touching the box at slow and at med; holding the stick forward does nothing; it moves again only after you centre; the back-up and pivot work | Tier 0 at 172 mm on the ToF, disarmed, no VEL after |
| 6 | CHANGE: box out. Car mid-lane | pivot right with a full sideways push for about 2 s, then left; a light push each way; pull back fully once and hold 3 s, then let go and pull again; push up with a little sideways for 2 s | degrees turned (the page's camera, or by eye); back-up length (tape) | it turns on the spot both ways (at least 90 deg in 2 s at a full push, slower with a light one); one back-up of `back_mm` per pull (within 15 mm), none more while held; the sideways trim turns it a little, gently | pivots -97 / +98 deg in 1.5 s; back-up 105 mm; trim -1.9 deg in 1.5 s |
| 7 | CHANGE: the route. Car at S | drive living room, hallway, family area, round the kitchen island loop and back to S, at slow (med on the open stretches if you like); pivots for the corners; back-ups where it gets tight | time; every stop you did not ask for (the page's last stop; `grep teleop_stop <run folder>/robotd.log`); where the link light went red | the whole route with no touches; no dead-man stops except where the Wi-Fi really dropped (note the spot for stage 4); every Tier 0 had something really close; the island loop goes round without a stop you did not ask for | |
| 8 | car at S | End on the page; `check_s3_joystick.py` | the checker | ALL PASS (stopping distances at slow and med, dead-man, Tier 0, back-ups, pivots both ways all need the steps above) | ALL PASS |

If a stopping distance fails by a little and the car still stops well, set `stop_dist_max_mm` in
`pi/config/exit_criteria.yaml` from the measured values (they are first guesses). If the page feels laggy, check the
link light's round trip and the camera's corner; the camera off removes most of the Wi-Fi traffic. If the page ever
zooms, tap Reset view and write down what you touched just before (that is the case to fix). The stick's feel (dead zone, cone widths,
pivot speed, slew, trim) is in `pi/config/teleop.yaml`: edit, End, Start again.

## Logs

- controller.log, `teleop` lines (docs/logging.md): `start`, `tick` (every tick while moving: stick, sector, wheel command,
  heading, pose, ToF, stick age), `stop` (why, speed, pose), `arm`, `back`, `end`. Stage 4's recorder will read
  these.
- robotd.log: `behavior_start name=teleop`, `teleop_stop why=...` for every stop, `behavior_end name=teleop`.
- bridge.log: every VEL / DRIVE / BRAKE / STOP, and ST lines while moving and for a while after each stop (robotd
  TELEOP_STATUS_MS, TELEOP_STOP_WATCH_MS).
