# CLI cheatsheet

Commands used on this build, by task. Pi user is pi, Pi hostname <pi-hostname> (use your own), ESP32 hostname robotcar, repo at ~/llm-robot-car on the Pi. Commands marked (Mac) run on the Mac, (Pi) on the Pi, (ESP32) are typed into the ESP32 connection. Workflow decision (2026-10-19): Claude Code on the Pi writes all code, including firmware; I flash the ESP32 from the Mac.

Keep this file and the Runbook copy in step. Add new commands as stages introduce them.

## Sessions and Claude Code

| Command | What it does |
|---|---|
| `(Mac) ssh pi@<pi-hostname>.local` | Log in to the Pi. |
| `(Pi) cd ~/llm-robot-car && claude` | Start Claude Code in the repo. It reads CLAUDE.md and docs/ on its own. |
| `(Pi) claude auth login` | Log in again if Claude Code asks. Over SSH, copy the whole link, or press c at the login prompt. |
| `(Pi) git pull && git status -sb && git log --oneline -5` | Start of a session: get the latest, confirm nothing is left uncommitted (expect "## main...origin/main" and no files), see the last commits. |
| `(Pi) sudo shutdown now` | Always shut down before unplugging the power bank. sudo reboot to restart. |

## ESP32 flashing

| Command | What it does |
|---|---|
| `(Mac) scp -r pi@<pi-hostname>.local:~/llm-robot-car/firmware/robot_v21 ~/Documents/Arduino/` | Copy the latest firmware from the Pi to the Mac. Same pattern for any sketch folder, for example firmware/tools/s0_measure. |
| `(Mac) cp <step07 folder>/jev_secrets.h ~/Documents/Arduino/robot_v21/secrets.h` | Once per sketch folder: WiFi settings. Never committed. scp does not overwrite it. |
| `(Mac) Arduino IDE: Tools > Port > robotcar` | Wireless upload, as in step 07. OTA password is the one in secrets.h. |
| `(Mac) Arduino IDE: Tools > Port > the USB port` | USB upload. Use it after a bad upload breaks WiFi or wireless upload. |
| `(Mac) Arduino IDE serial monitor at 115200` | See the ESP32 over USB. USB only, needs the cable. |
| Flashing 2.2.0-imu (stage 04) | Same steps and same board settings as 2.1.3, nothing to install (no new library: the IMU code talks to the chip itself). Keep Tools > Erase All Flash Before Sketch Upload at Disabled and do not change the partition scheme: the saved yaw calibration lives in flash (Preferences "car") and an erase or a new partition table would wipe it, after which DRIVE, TURN, ARC and UNTIL answer REJ no_cal. After the upload the boot log (`nc robotcar.local 23`) shows `robot_v21 fw 2.2.0-imu`, `I2C scan: 0x33,0x6A` (or 0x6B), the IMU's mounting check, `yaw calibration loaded: 7.006 ticks/deg`, then `IMU gyro bias ... gyro heading in use` once the car has stood still for 2.5 s. |
| Flashing 2.3.0-wheels | Same steps and board settings as 2.2.0. Keep Erase All Flash Before Sketch Upload at Disabled: the wheel set and any measured ticks/mm live in flash (Preferences "wheels") next to the yaw calibration ("car"). After a first flash the set is A (nothing saved yet), the wheels on the car now. Check with STATUS: `wheels=A tpm=2.290 wcal=1`. |
| Flashing 2.3.1-wheels | Same steps and board settings as 2.3.0, Erase All Flash at Disabled (the yaw calibration per set joins the wheel set in Preferences "wheels"). The boot log's wheels line ends `7.006 ticks/deg, yaw calibrated` on set A. Check with STATUS: `wheels=A tpm=2.290 wcal=1 ... tpd=7.006 ycal=1`; HELLO says `fw=2.3.1-wheels wheels=A tpd=7.006 ycal=1`. |
| Flashing 2.4.1-gyro | Same steps and board settings as 2.3.1, Erase All Flash at Disabled (the wheel set, WHEELS CAL B 2.062 and WHEELS YAW B 5.748 stay in flash). One fix over 2.4.0: a gyro TURN or ARC no longer brakes right after the start. Check with STATUS: `fw=2.4.1-gyro ... wheels=B tpm=2.062 wcal=1 ... tpd=5.748 ycal=1`, `imu=ok` once the car has been still 2.5 s. |
| Flashing 2.4.4-gscale | Same steps and board settings as 2.4.1, Erase All Flash at Disabled (the wheel set, WHEELS CAL B and WHEELS YAW B stay in flash). 2.4.1 plus IMU SCALE, a saved gyro scale factor; Tier 0 unchanged (latency 150 ms, HELLO `t0lat=150`; 2.4.2 / 2.4.3's 340 ms not adopted, docs/tier0_retune.md). The boot log shows `IMU gyro scale 1.0000 (default)` until one is saved. Check with STATUS: `fw=2.4.4-gscale ... tpd=5.748 ycal=1 gs=1.0000`, `imu=ok` once the car has been still 2.5 s. Session: docs/gyro_scale_ball_range_test_sheet.md. |
| `(Mac) Arduino IDE: Sketch > Export Compiled Binary` | Builds `~/Documents/Arduino/robot_v21/build/esp32.esp32.esp32/robot_v21.ino.bin` with your secrets.h, for espota below. Build on the Mac only: a binary built on the Pi has placeholder WiFi settings and would lose wireless upload. |
| `(Mac) python3 ~/Library/Arduino15/packages/esp32/hardware/esp32/3.3.12/tools/espota.py -i robotcar.local -p 3232 -a <OTA password> -f ~/Documents/Arduino/robot_v21/build/esp32.esp32.esp32/robot_v21.ino.bin -r` | Wireless upload without the IDE's port menu (espota.py comes with the ESP32 core). The car stands still, robotd down. `-r` shows progress; the ESP32 reboots when it ends. If `robotcar.local` does not resolve, use the IP from your router or `ping robotcar.local` on another try. Erase All Flash does not apply: OTA never erases the Preferences. |
| Flashing 2.4.8-pinfix (safety: R_IN2 off GPIO 14) | MOVE THE JUMPER FIRST: the right driver's IN2 wire from ESP32 pin D14 to D33 (docs/fw248_bench_check.md, steps 1 to 4: the flash log dump comes before anything else). Then the same board settings as 2.4.7, Erase All Flash at Disabled, over USB with the LiPo unplugged. Motion unchanged. Boot log: `==== BOOT <n>, reset reason <r> (<name>); earlier boots, oldest first: ...`; HELLO adds `rst=<reason> boot=<n>`. Check on the stand: `pi/tools/fw248_bench.py`. 2.4.7 or older with the wire on D33: the right side cannot run forward (do not drive it). |
| Flashing 2.4.7-cstart (set C starts and stops) | Same board settings as 2.4.6, Erase All Flash at Disabled (WHEELS C, WHEELS CAL C 1.71 and the yaw stay in flash). Set C only: a backward DRIVE stops without the slide allowance, the stop allowance comes from the lower of commanded and measured speed, and DRIVE and UNTIL at creep start on a 3 mm kick then the running floor (slow and faster keep the old start). Sets A and B unchanged. The boot log's wheels line ends `stop on the lower of commanded and measured speed; kick 3 mm` on set C. Check with STATUS / HELLO: `fw=2.4.7-cstart wheels=C tpm=1.710 wcal=1 ... t0x=9 slide=5.0`. Floor check: docs/fw247_floor_check.md. |
| Flashing 2.4.6-cstop (set C stops) | Same steps as 2.4.5, Erase All Flash at Disabled (every WHEELS value stays). Set C only: DRIVE and UNTIL allow for the slide, Tier 0 + 9 mm, running floor 146, ARC on the moving-turn factor 0.40. Boot log and HELLO: on set B `t0x=0 slide=0.0`, on set C `t0x=9 slide=5.0`. Then `WHEELS CAL C 1.71` (docs/wheel_set_c.md). |
| Flashing 2.4.5-wheelc (wheel set C) | Same steps and board settings as 2.4.4, Erase All Flash at Disabled (WHEELS CAL B 2.062, WHEELS YAW B 5.748, the yaw calibration and IMU SCALE stay in flash). Adds wheel set C (REV DUO 90 mm, omni fronts), a PWM offset per set on the speed control and ST `pl pr il ir`. After the upload the set is still B: the boot log says `wheels loaded: set B (73.5 mm), 2.062 ticks/mm, calibrated; 5.748 ticks/deg, yaw calibrated; PWM extra 0`. Stand check and switching: docs/wheel_set_c.md and the WHEELS rows below. |

## ESP32 log and commands over WiFi

| Command | What it does |
|---|---|
| `(Mac) nc robotcar.local 23` | Watch the ESP32 log and type commands, no cable. Ctrl+C to quit. |
| `(Mac) nc robotcar.local 23 \| tee s05_run1.txt` | Same, and save everything to a file. One file per test, named by stage and run. The file lands in the folder Terminal is in. |
| `(Mac) ping robotcar.local` | Check the ESP32 is on WiFi if nc does not connect. |

## ESP32 modes and commands (robot_v21, from stage 05)

Every line ends with Enter. In the Arduino serial monitor set the line ending to "Newline" (or "Both NL & CR"); with "No line ending" nothing is read. Commands typed over USB or WiFi are echoed back as `> <command>` before the reply.

| Command | What it does |
|---|---|
| `(ESP32) 1 MODE REMOTE` | Pi control. The Pi bridge sends this itself; type it only when testing. Needs a heartbeat from the Pi every 100 ms or it stops after 500 ms, sends EVT 0 WATCHDOG and drops to IDLE. Without the Pi wired, it drops to IDLE half a second after you type it. |
| `(ESP32) 5 FAILSAFE TEST 300` | fw 2.4.8 bench check, any mode, any port: the control loop stalls on purpose for that many ms (1 to 3000). From FAILSAFE_STALL_MS the motor pins are forced LOW (`EVT 0 FAILSAFE`, IDLE); from LOOP_WDT_MS the ESP32 reboots (`rst=task_wdt`). Moves nothing itself; run it while the wheels turn on the stand (`pi/tools/fw248_bench.py` does). |
| `(ESP32) 2 MODE AUTO` | Step 07b obstacle avoidance (shorter turns), the fallback. Only entered by this command. Starts driving at once. |
| `(ESP32) 3 MODE IDLE` | Motors off, waiting. Also the state at power on and after a watchdog stop. |
| `(ESP32) 4 STOP / 5 BRAKE` | Stop now, any mode. The mode does not change. STOP coasts, BRAKE brakes. In AUTO both pause driving (p + Enter or MODE AUTO resumes). |
| `(ESP32) 6 STATUS` | One status line: mode, command in flight, pose x / y / h (stage 06), measured wheel speeds vl / vr in mm/s (turn a wheel by hand to see them), preset, dock, and t0 (the Tier 0 threshold in force now). From fw 2.2.0 also: he / hg the encoder and gyro headings, hs which one h uses, imu (init, ok, bad, paused, none), gz the turn rate, gb the gyro bias, i2c the boot scan, and the timing of the last 5 s (lpm / lpx loop us, tam / tax ToF data age ms, trm / trx ToF read ms, irn IMU reads). Field list in docs/protocol.md. |
| `(ESP32) 7 GRID` | The raw 8x8 ToF grid as one line, 64 values in mm, row-major. |
| `(ESP32) 8 VEL 200 200 1000` | Both wheels at 200 mm/s for 1000 ms, then brake by itself. REMOTE only. Speed controlled per side from stage 06a (stage 02 table plus PI on the encoders). A held wheel ends it with EVT STALL after 500 ms. Max 3000 ms; speeds clamp at 555; backward is capped at 150 mm. |
| `(ESP32) 9 DRIVE 300 slow` | Drive 300 mm at the slow preset (stage 06). Negative is backward, at most 150 mm. Presets: creep, slow, med, fast. Ends with EVT DONE after a 300 ms settle. Needs the saved yaw calibration (else REJ no_cal). |
| `(ESP32) 10 TURN 90 slow` | Pivot 90 degrees left (counter-clockwise); negative turns right. |
| `(ESP32) 11 ARC 400 90 slow` | Arc of radius 400 mm, 90 degrees to the left. Radius 300 to 5000, forward only. |
| `(ESP32) 12 UNTIL 300 slow 1500` | Forward until the ToF center reads under 300 mm (two frames in a row), or 1500 mm. EVT DONE says why=tof or why=max. |
| `(ESP32) 13 DOCK ON` | The next command (DRIVE forward or UNTIL, creep only) stops at 80 mm on the ToF (tyres about 30 mm out) instead of the normal Tier 0. One command only. |
| `(ESP32) 14 POSE RESET / 15 POSE SET 1000 -500 45` | Pose to 0, 0, 0, or to x, y (mm), heading (degrees). |
| `(ESP32) 16 IMU ON / 17 IMU OFF` | Stage 04 (fw 2.2.0): pose heading from the gyro while the IMU is healthy (ON, the boot default), or from the encoders (OFF). Any mode. The pose does not jump when it switches. |
| `(ESP32) 18 IMU ZERO` | Gyro heading (ST hg) to 0; the pose stays. For checking a turn by hand: IMU ZERO, turn, STATUS. |
| `(ESP32) 19 IMU POLL OFF / 20 IMU POLL ON` | Bench only: stop or restart every IMU read on the I2C bus (OFF is 2.1.3's bus, for timing comparisons). While off ST says imu=paused and the heading comes from the encoders. s04_imu.py uses it and turns it back on. |
| `(ESP32) 25 IMU SCALE 0.994` | fw 2.4.4: save the gyro scale factor (the bias-corrected gyro rate times this before it is integrated: hg, h on the gyro, gz, gyro TURN / ARC ends, the DRIVE heading hold). 0.95 to 1.05, else REJ bad_args; `IMU SCALE 1.000` is the default. Saved in flash, used at once; not while a command runs (REJ busy), not in AUTO. HELLO `gscale=`, STATUS `gs=`. |
| `(ESP32) 21 WHEELS B` / `22 WHEELS A` | fw 2.3.0: tell the ESP32 which wheel set is on the car, right after a swap, car still. Saved in flash (a reboot keeps it), shown in HELLO and STATUS (`wheels= tpm= wcal=`). Not while a command runs (REJ busy). On an uncalibrated set DRIVE, TURN, ARC and UNTIL are REJ uncalibrated; VEL, STOP and Tier 0 work as always. |
| `(ESP32) 26 WHEELS C` / `27 WHEELS B` | fw 2.4.5: set C (REV DUO 90 mm, omni fronts) on, or back to set B. One command each way: each set keeps its own saved ticks/mm and ticks/deg. Set C until calibrated: `wheels=C tpm=1.684 wcal=0 ... tpd=2.939 ycal=0` (VEL works; DRIVE, TURN, ARC and UNTIL are REJ uncalibrated until WHEELS CAL C). Back on B: `wheels=B tpm=2.062 wcal=1 ... tpd=5.748 ycal=1`. Car still, robotd down. |
| `(ESP32) 28 WHEELS CAL C 1.70` / `29 WHEELS YAW C 3.05` | fw 2.4.5: save set C's measured ticks/mm (1.35 to 2.10 accepted) and ticks/deg (0.60 to 1.50 x the rear-track estimate, 1.76 to 4.41 at 1.684). The wheel trial (`--set C`) offers both itself; these are for typing a value by hand. `... C 0` forgets one. |
| `(ESP32) 6 STATUS` (fw 2.4.5 fields) | `pl= pr=` the PWM written per side (signed, 0 when stopped or braking), `il= ir=` the speed control's integral per side in PWM (plus or minus 40). At a steady speed `il` near +40 means the feedforward is short for the wheels (config.h `WHEEL_PWM_EXTRA_*`); `pl` at 255 with the speed under target means saturated. |
| `(ESP32) 23 WHEELS CAL B 2.083` | fw 2.3.0: save a measured ticks/mm for set B (the wheel trial offers this itself). 0.80 to 1.25 times the diameter estimate, else REJ bad_args. `WHEELS CAL B 0` forgets it. Separate from the yaw calibration. |
| `(ESP32) 24 WHEELS YAW B 5.748` | fw 2.3.1: save set B's yaw calibration, encoder ticks per degree of pivot (the wheel trial's spin measures it against the gyro and offers this itself). 0.60 to 1.50 times the estimate from fw 2.4.0 (0.80 in 2.3.1), else REJ bad_args; `WHEELS YAW B 0` forgets it. Until set B has one, TURN and ARC on it are REJ uncalibrated unless the gyro is ready (fw 2.4.0: IMU ok and IMU ON); DRIVE and UNTIL need only ticks/mm. From fw 2.4.0 the yaw calibration is only the fallback for TURN and ARC (and the encoder heading `he`): the gyro ends them. Set A uses the saved 7.006 unless a value is saved for it. STATUS shows `tpd= ycal=`. |
| `(ESP32) HB` | Heartbeat. Only counts from the Pi wires, unless `BENCH_HB_ANY_PORT` is 1 in config.h. |
| Command format | Every command starts with a number (sequence ID). Any increasing number works when typing by hand. Replies: ACK, REJ, EVT, on the port the command came from. Messages to the Pi also show in the log as `PI> ...`. Full list in docs/protocol.md. |
| Console letters | Step 07b's single-letter commands, now letter + Enter, USB or WiFi only: `h` help, `s` snapshot, `e` encoders, `m` print mode, `r` stream rate, `c` columns, `d` / `l` / `x` stored logs, and in AUTO only `p` pause and `k` / `a720` yaw calibration. |
| `(Mac) (while sleep 0.1; do echo HB; done & cat) \| nc robotcar.local 23` | Bench only, with `BENCH_HB_ANY_PORT 1` flashed: sends HB over WiFi every 100 ms so REMOTE stays up without the Pi, and you can still type. Ctrl+C to quit (the watchdog then stops the car). Flash back with 0 afterwards. |
| Speed presets | creep 130 mm/s, slow 275, med 420, fast 555 (stage 02). |

## Pi to ESP32 serial link (stage 05)

| Command | What it does |
|---|---|
| `(Pi) sudo raspi-config nonint do_serial_cons 1 && sudo raspi-config nonint do_serial_hw 0 && sudo reboot` | Once: turn off the serial console (removes `console=serial0,115200` from /boot/firmware/cmdline.txt) and turn on the header UART (adds `dtparam=uart0=on` to /boot/firmware/config.txt). Needs the reboot. |
| `(Pi) python3 pi/tools/uart_loopback.py` | Loopback test, one jumper between Pi pins 8 and 10, nothing else on them. Tries every /dev/ttyAMA* and says which one returns the bytes. The header UART is `/dev/ttyAMA0` (confirmed 2026-10-21). |
| `(Pi) python3 pi/tools/link_test.py --checks --watchdog` | The full stage 05 run, wheels up: scripted checks (a) to (d) with Enter before each and y/n after (c) and (d), then the 10-minute soak, then the watchdog test (VEL 200 200 3000, then the Pi goes silent for 1.5 s; expect the wheels to stop about 0.5 s in, EVT 0 WATCHDOG, and the ESP32 to stay IDLE). `--watchdog-wire` instead of `--watchdog` does it by pulling the pin 8 wire when told. Log in ~/runs/<run_id>/bridge.log. Prints the stage 05 check at the end. |
| `(Pi) python3 pi/tools/link_test.py` | Soak only, 10 minutes. `--minutes 1` for a short one, `--minutes 0` skips it, `--speed 150` changes the VEL speed (default 200 mm/s). Ctrl+C stops early, sends STOP and MODE IDLE. |
| `(Pi) python3 pi/tools/link_test.py --checks-only` | Scripted checks (a) to (d) only, no soak, no watchdog. For a rerun; combine it with the earlier run in check_s05.py. |
| `(Pi) python3 pi/tools/check_s05.py` | PASS or FAIL per stage 05 exit criterion for the newest *-s05 run, or give a run ID. Thresholds in pi/config/exit_criteria.yaml. |
| `(Pi) python3 pi/tools/check_s05.py <run_id> <run_id>` | Several runs: each phase (soak, each check, watchdog) is judged from the newest run that has it, and every line says which run. |
| `(Pi) python3 pi/tools/test_link_test.py` | Laptop-level test of link_test.py and check_s05.py against the fake ESP32 (pi/sim/fake_esp32.py). No hardware. About 1.5 min. |
| `(Pi) ls -l /dev/serial0 /dev/ttyAMA*` | Device names. /dev/ttyAMA10 is the Pi 5 debug connector (between the HDMI ports), not the header pins. |

## Speed control (stage 06a)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/s06a_speed.py --surface up` | Wheels up: creep, slow, med, fast for 3 s each, then a step 200 -> 420 -> 200, then the stall test (hold the left rear wheel when asked). Logs target vs measured to ~/runs/<run_id>/bridge.log and prints the stage 06a check. About 30 s. |
| `(Pi) python3 pi/tools/s06a_speed.py --surface floor` | On the floor: 2 s per preset, waits for Enter before each so you can put the car back. About 2 m of clear straight floor per segment. `--stall` adds the stall test (wedge something against the left rear wheel). |
| `(Pi) python3 pi/tools/check_s06a.py` | PASS or FAIL per stage 06a criterion for the newest *-s06a run, or give a run ID. Thresholds in pi/config/exit_criteria.yaml (s06a; `up` and `floor` blocks). |
| `(Pi) python3 pi/tools/test_s06a.py` | Tests the sweep and the checker against the fake ESP32, including an oscillating controller, a weak side and a missing STALL. No hardware. About 2.5 min. |
| `(Pi) python3 pi/sim/fake_esp32.py --link /tmp/fake_esp32 --wheel-stall 30:40:L` | Fake ESP32 with the left wheel held from 30 s to 40 s after launch (EVT STALL). |

## Stage 06 bench run (wheels up)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/s06_bench.py` | The stage 06 bench run on fw 2.1.3-s06cde, 2.2.x-imu or 2.3.x-wheels on set A (it sends IMU OFF first from 2.2.0: wheels up the gyro sees no turn, and IMU ON at the end), the car on its stand on the floor with the wheels clear, E-stop in hand, about 5 minutes. The ToF targets stand on their own on something solid, never held. Checks 6a, 6c, 6d, 6e in order and stops after the first check with a FAIL. Before every move it prints NEXT (what moves) and WATCH (what to look for) and waits for Enter; after the move it asks its y/n, if any, and prints that move's PASS or FAIL. Prompts ask you to hold a rear wheel, answer y/n on wheel directions, and stand a flat target (a book or a box, upright, centered, its middle at the ToF's height) at about 25, 21 and 10 cm in front of the ToF. While you place it the ToF center shows live with IN RANGE. Each move that needs the target rechecks the range first and is SKIPPED (nothing sent, not a FAIL) if it is out. Logs one run to ~/runs/<run_id>/bridge.log and prints the stage 06 check. |
| `(Pi) python3 pi/tools/s06_bench.py --from 6c` | Start at a stage (6a, 6c, 6d, 6e), for a rerun after a fix. Then give check_s06.py both run IDs. |
| `(Pi) python3 pi/tools/s06_bench.py --from 6a_stall` | Start at one check (any id check_s06.py prints, such as 6a_stall or 6c_until) and run on from there. Then give check_s06.py both run IDs. |
| `(Pi) python3 pi/tools/s06_bench.py --only 6a_fw,6c_turn,6c_arc` | Just these bench checks, in this order (2026-10-31). The checker lists the others as not run, so the last line says BENCH NOT PASSED; read the rows that ran. |
| `(Pi) python3 pi/tools/fw248_bench.py` | fw 2.4.8 bench check, car on its stand, wheels up, robotd down, hand on the LiPo plug (docs/fw248_bench_check.md step 5): HELLO fields, the failsafe (creep, 300 ms stall), the loop watchdog (1.5 s stall, reboot), EN held and a LiPo replug with no wheel moving. Prints PASS or FAIL per step; logs to ~/runs/<id>-fw248/bridge.log. About 3 minutes. |
| `(Pi) python3 pi/tools/s06_floor.py` | The stage 06 floor session on hardwood, Pi on the power bank, E-stop in hand, about 1 h 50 min. Power, car measurements, ToF grids (open floor, box, shoe, fruit at 10 to 50 cm), speed per preset, DRIVE and TURN against tape and line A, ARC, UNTIL, Tier 0 per preset toward a box, DOCK, the 1 m square. Same NEXT / WATCH / Enter flow as the bench; asks for tape readings (s skips one). Stops only if the power check or Tier 0 fails. Logs to ~/runs/<run_id>-s06floor/bridge.log, grids also to floor_grids.json. |
| `(Pi) python3 pi/tools/s06_floor.py --from f_tier0` | Start at a floor check (f_power, f_setup, f_grids, f_speed, f_drive, f_turn, f_arc, f_until, f_tier0, f_dock, f_square, f_power_end), in a new run. Car measurements carry over from the newest earlier floor run. |
| `(Pi) python3 pi/tools/s06_floor.py --resume` | Carry on the newest floor run in its own log, from the check it stopped at; its car measurements carry over. `--resume 20261205-090100-s06floor` for a given run, `--resume --from f_tier0` from a given check. A check run again is judged on its newer run. |
| `(Pi) s06_floor.py` f_setup and a FAIL | f_setup shows each fixed measurement as saved (pi/config/car.yaml for the body, wheels.yaml for the set): Enter accepts it. When a move's rows FAIL, it lists the readings typed for that move: type a number to measure that one again (the last reading counts), Enter to keep them. |
| `(Pi) python3 pi/tools/s06_floor.py --only f_power,f_setup,f_tier0,f_turn,f_drive,f_dock,f_square,f_power_end` | Just these floor checks, in this order (the calibration day, docs/calibration_day_test_sheet.md). FLOOR: ALL PASS then judges only these. The car measurements carry over from the newest floor run when a check that needs them runs before f_setup. |
| `(Pi) python3 pi/tools/s06_floor.py` on wheel set C | Same session (2026-12-04): at the start it checks HELLO fw against exit_criteria s06 fw_min (2.4.5-wheelc passes) and that the active set is calibrated (`wcal=1 ycal=1`; if not it warns and asks, n stops), and prints the set, its setback and front point. The setback is the one typed in f_setup, else the set's from pi/config/wheels.yaml (B 50, C 59): f_dock sends UNTIL 134 on set C. f_tier0 runs creep and slow only (exit_criteria floor_only tier0_presets); med and fast show SKIPPED with the reason, which FLOOR: ALL PASS allows. |
| `(Pi) python3 pi/tools/check_s06.py` | PASS, FAIL, SKIPPED or NOT RUN per stage 06 criterion for the newest *-s06 and *-s06floor runs, or give run IDs (each check from the newest run that has it). Floor rows (exit_criteria.yaml s06.floor_only) show NOT RUN until a floor session. |
| `(Pi) python3 pi/tools/test_s06_bench.py` | The bench run and the checker against the fake ESP32, with a scripted hand and held wheel, plus failure cases and a wheel held but dragging. No hardware. About 7 min. |

## Stage 04 IMU bench session (fw 2.2.0-imu)

| Command | What it does |
|---|---|
| `(Pi) ~/llm-robot-car/pi/tools/demo_down.sh` | First: stop robotd, the session opens the serial port itself. |
| `(Pi) python3 pi/tools/s04_imu.py` | The stage 04 session, about 15 minutes (docs/s04_imu_test_sheet.md, whose setup card it prints first). On the table: the I2C scan (it prints the IMU's address for CLAUDE.md), 5 minutes untouched for the drift, then hand turns against a straight edge (90 left, 90 right, 360 left, each starting with both front tyres on the edge). A CHANGE banner, then on the stand ON THE FLOOR, wheels clear: the loop time and ToF data age with IMU POLL OFF against ON, and Tier 0 with the book or box at 23 cm and 11 cm, standing on its own on something solid (never held, hands clear); a move whose target moved more than 20 mm is SKIPPED, target moved, repeat. SETUP before every step, NEXT and WATCH before every action, PASS or FAIL after each; stops at the first FAIL. Pi on the power bank on the car throughout. |
| `(Pi) python3 pi/tools/s04_imu.py --from 4_turns` | Resume at a step (4_scan, 4_drift, 4_turns, 4_timing, 4_tier0) after a fix. Then give check_s04.py both run IDs. |
| `(Pi) python3 pi/tools/check_s04.py` | Judge the newest *-s04 run again, or `check_s04.py RUN1 RUN2` for a resumed session. Thresholds: exit_criteria.yaml, block s04. |
| `(Pi) python3 pi/tools/test_s04_imu.py` | The session and the checker against the fake ESP32 (scripted hand turns, a 2% gyro scale error, a drifting gyro, an IMU that costs ToF time, no IMU). No hardware. About 4 min. |

## Wheel trial (fw 2.3.1-wheels or later; set C needs 2.4.5-wheelc; docs/wheel_trial_test_sheet.md)

Set B (75 mm, foam-stuffed) is the chosen set; set A (hard, tape off) is the baseline and the backup (2026-10-30).

| Command | What it does |
|---|---|
| `(Pi) ~/llm-robot-car/pi/tools/demo_down.sh` | First: stop robotd, the trial opens the serial port itself. |
| `(Pi) amixer -c UACDemoV10 sset PCM 15%` | Night (21:00 to 08:00): speaker quiet before any test or tool that can play sound. Tests never raise it. |
| `(Pi) python3 pi/tools/wheel_trial.py --set A` | The baseline trial on set A, about 13 minutes (setup card first). Hardwood, 2.5 x 1 m clear, an empty light-coloured cardboard box, a start mark 1.55 m from its face. Step 1 creeps toward the box (ticks/mm from the ToF for reference, by tape if typed), 2 spins in place at creep and slow until the gyro says 360 (ticks/deg against the gyro), 3 runs straight at slow and asks for the tape before and after (ticks/mm by tape, drift, speed ripple), 4 brakes at slow then med into Tier 0 (gap, t0, trigger reading, calibrated or not). VEL only, never DRIVE or TURN. Judges only whether the data are valid (the ToF steady at rest). Its save prompts default to n: Enter keeps set A's 2.29 and 7.006. One line of notes after each step (Enter skips). |
| `(Pi) python3 pi/tools/wheel_trial.py --set B` | After swapping to set B and putting its measured diameter (foam in) in pi/config/wheels.yaml: asks whether set B is on, sends WHEELS B, then the same steps. One hard gate: the creep spin reaches 360 with no STALL. Its save prompts default to y: Enter saves the ticks/mm (step 1, WHEELS CAL) and the ticks/deg (step 2, WHEELS YAW), which calibrates set B for DRIVE, UNTIL, TURN and ARC. |
| `(Pi) python3 pi/tools/wheel_trial.py --set C` | Set C's floor calibration (fw 2.4.5-wheelc, robotd down): asks whether set C is on, sends WHEELS C, then the same four steps. Same gate as set B (the creep spin reaches 360 with no STALL); save prompts default to y, so Enter saves WHEELS CAL C and WHEELS YAW C. Set B's saved values are not touched. The braking gap and the tape allowance use set C's setback (wheels.yaml, 59). At the end it prints the check_trial.py line that compares it with the newest set B run. |
| `(Pi) python3 pi/tools/wheel_trial.py --set B --from t3_straight` | Resume at a step (t1_scale, t2_spin, t3_straight, t4_brake). |
| `(Pi) python3 pi/tools/wheel_trial.py --set B --only t3_straight` | That step alone: the straight run with the tape before and after (the calibration day's "after" drift and ticks/mm by tape). |
| `(Pi) python3 pi/tools/wheel_trial.py --compare` | The newest trialA and trialB runs: set A, set B, B - A and what each difference costs, then your notes; also written to docs/wheel_decision.md (run IDs, table, notes) for the project log. Give run IDs to pick others: `--compare RUN_A RUN_B`. |
| `(Pi) python3 pi/tools/check_trial.py RUN` | Judge one trial run again. Thresholds: exit_criteria.yaml, block trial. From 2026-12-04 it also prints the effective half-track from the slow spin (ticks/deg / ticks/mm x 180 / pi): put it in wheels.yaml `sets.<set>.half_track_mm` if it is more than 10% from the value there (set C: 100). |
| `(Pi) python3 pi/tools/wheel_trial.py --compare <trialB run> <trialC run> --md docs/wheel_decision_c.md` | Set B against set C side by side; `--md` keeps the A-against-B docs/wheel_decision.md as it is. |
| `(Pi) python3 pi/tools/test_wheel_trial.py` | Sets A, B and C (fw 2.4.5: the seed 1.684, a rear-axle pivot, B's values untouched) against the fake ESP32 (wheels down, a box that gets closer, set B with true 2.10 ticks/mm, 10% spin slip and a 6% once-per-turn wobble), the compare and the markdown, a wheel stall on set B, a skipped med run, an unsteady ToF on each set. No hardware. About 6 min. |

## Fake ESP32 and robotd (stage 07)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/sim/fake_esp32.py --link /tmp/fake_esp32` | Fake ESP32 on a pseudo-terminal, behaving like robot_v21. Give `--port /tmp/fake_esp32` to link_test.py, robotd or s06_bench.py. Ctrl+C to stop. Matches fw 2.3.1-wheels (wheel sets, yaw per set; `--mounted B --slip 0.1 --wobble 0.05` for set B on the floor; fw 2.4.5's set C with `--mounted C`, ST pl pr il ir), motion commands, DOCK, pose, the scaled Tier 0 and the IMU (gyro heading, IMU commands, EVT 0 IMU) included. AUTO driving is not simulated. |
| `(Pi) python3 pi/sim/fake_esp32.py --link /tmp/fake_esp32 --obstacle 20:25:100 --stall 40:41` | Same, with something 100 mm ahead from 20 s to 25 s after launch (columns 2 to 5; add `:7-7` for one column) and no ToF frames from 40 s to 41 s. Both make Tier 0 stop a VEL. |
| `(Pi) python3 pi/tools/link_test.py --port /tmp/fake_esp32 --checks --watchdog --auto-yes --tag s05fake` | The stage 05 run against the fake with no prompts. Automatic answers are logged as auto=1 and only count when HELLO says fake firmware. |
| `(Pi) python3 pi/robotd.py` | robotd: owns the serial link, MODE REMOTE, HB every 100 ms, STATUS every second, logs to ~/runs/<run_id>/ (meta.json, bridge.log, robotd.log). Does not move the car. Ctrl+C sends STOP and MODE IDLE. After a watchdog trip, an ESP32 reset or a lost port it latches: no more motion until you restart it. |
| `(Pi) python3 pi/robotd.py --minutes 10 --exercise` | The stage 07 run, wheels up, ToF clear: repeats fwd (VEL 3 s, STOP), back 120 mm, pivot right, pivot left, VEL then BRAKE, GRID, about 12 s per cycle, for 10 minutes. |
| `(Pi) python3 pi/tools/check_s07.py` | PASS or FAIL per stage 07 exit criterion for the newest *-s07 run, or give a run ID. Thresholds in pi/config/exit_criteria.yaml (s07). |
| `(Pi) tail -f ~/runs/<run_id>/robotd.log` | Watch robotd while it runs: a health line every 10 s, every exercise step, any Tier 0 or latch. |
| `(Pi) python3 pi/sim/test_fake_esp32.py` | Tests the fake ESP32 and the bridge together, stage 06 commands included. No hardware. About 1 min. |
| `(Pi) python3 pi/test_robotd.py` | Tests robotd and check_s07 against the fake: clean run, obstacle, watchdog, SIGTERM, lost port. No hardware. About 3 min. |
| `(Pi) python3 pi/test_wheel_sets.py` | Wheel set geometry on the Pi (robot/wheels.py): set B gives the old 50 / 205 / 35 / 175, set C 57 / 212 / 42 / 100, in go_to_tag, objects, obstacles, go_home, approach_object, find_ball, follow_path, the home spot and the world state; a HELLO wheels=C switches them at once. Pure logic, a few seconds. |
| `(Pi) ~/venvs/robot/bin/python pi/test_go_to_tag.py --only standoff_c` | go_home on the fake with set C saved and calibrated: the DOCK final sends UNTIL 132 and the front tyres end 75 mm (within 15) from the tag, on the camera path and on a box face (the ToF). About 1 min. |
| `(Pi) python3 pi/sim/sim_car.py ... --wheels C` | The simulated car with wheel set C saved, calibrated and mounted (front tyres 212 ahead of the rear axle, pivot about the rear axle); default A, the fake's own. |

## Compiling firmware on the Pi

| Command | What it does |
|---|---|
| `(Pi) ~/.local/bin/arduino-cli compile --fqbn esp32:esp32:esp32 <sketch folder>` | Compile check only (ESP32 core 3.3.12 and DFRobot_MatrixLidar are installed on the Pi). The sketch needs a secrets.h, so Claude Code compiles a scratch copy with a placeholder; the repo folder never holds secrets.h. Flashing stays on the Mac. |

## ESP32 measuring sketch (s0_measure)

| Command | What it does |
|---|---|
| `(ESP32) r 185 2000` | Straight run at PWM 185 for 2000 ms, then brake, then log the coast. Max 3000 ms. |
| `(ESP32) s 185 2000 l` | Spin left (l) or right (r) in place. |
| `(ESP32) g` | Print the raw 8x8 ToF grid. Row 7 faces the floor. |
| `(ESP32) e / z` | Print / zero the encoder counters. |
| `(ESP32) x` | Abort a run. |
| `(ESP32) h` | Help. |

## Camera

| Command | What it does |
|---|---|
| `(Pi) v4l2-ctl --list-devices` | List cameras. Our camera is also at /dev/v4l/by-id/usb-Innomaker_... which stays the same across boots. |
| `(Pi) python3 pi/tools/camera_check.py --minutes 10` | Camera and power soak: fps, dropped frames, undervoltage every 10 s. Saves a frame under runs/. |
| `(Pi) python3 pi/tools/calibrate_lens.py --square-mm 25.0 --delay 3` | Lens calibration with the printed checkerboard. Live view at http://<pi-hostname>.local:8080 while it runs. Only redo it if the camera or its mount changes. |
| Working mode | 640x360 MJPG at 30 fps, fisheye calibration in pi/config/camera_calibration.yaml. |

Camera stall (2026-11-13): robotd logs `camera_stall` after 2 s without a frame and reopens the camera itself;
`pi/tools/demo_status.sh` prints `CAMERA STALLED` and the joystick page's corner turns red. If it does not come back:
`journalctl -k -b | grep -i -E "uvc|usb" | tail -30` and `vcgencmd get_throttled` before demo_down (the kernel log is
lost at a reboot), then `demo_down.sh` and `demo_up.sh`.

## Vision speed check (stage 08 risk check)

| Command | What it does |
|---|---|
| `(Pi) ~/venvs/yolo/bin/python pi/tools/yolo_bench.py --model yolo26n --format ncnn --seconds 300 --camera` | YOLO frame rate with the live camera, 5 minutes, logging fps, CPU temperature and throttling every 10 s. Without `--camera` it uses saved stage 03 frames. `--format pt/onnx/ncnn`, `--max-fps 10` caps it. Results in docs/measurements.md. Its own venv: ~/venvs/yolo. |

## robotd as the robot service, map and mission (stage 10 store)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/robotd.py --tag robotd` | robotd holding REMOTE with the control socket open (`~/robot_state/robotd.sock`), map.json and mission.json loaded from `~/robot_state/`. Never moves the car by itself. Ctrl+C stops it. |
| `(Pi) python3 pi/tools/pose_check.py --dist 3000` | Pose check (2026-10-31): the car on its stand, still, front tyres on the tape line `--dist` mm from the home box face, pointing at the tag; robotd already up (demo_up). Waits up to 30 s for the heading anchor, prints the tag's yaw spread, reads the pose twice 10 s apart and prints PASS / FAIL: x = dist + 205 and y = 0 within 50 mm (80 beyond 2000), h 180 within 3, steady within 30. Anchor then carry (the floor gate): `--dist 1500` first, carry the car square to 3.0 m without restarting robotd, then `--dist 3000` says `heading: anchored (carried ...)` and judges the gyro-carried heading and the position fix at it. With no anchor at all, beyond the anchor limit (camera over 2000 mm from the 162.6 mm tag) PASS means the heading stays unknown (too_far). |
| `(Pi) python3 pi/tools/robotctl.py status` | Ask the running robotd for its status. Any op in docs/control.md works: `world_state`, `landmarks`, `stop`, `speak text="Hello."`, `pose_home`. |
| `(Pi) python3 pi/tools/robotctl.py tag_set tag_id=1 x_mm=3100 y_mm=-200 heading_deg=90` | Enter the doorway tag's pose, measured by tape from the home tag: x out of the home tag's wall, y to the left looking out from it, heading the way the doorway tag's face points (0 = same way as the home tag). |
| `(Pi) cat ~/robot_state/map.json` | The map. `mission.json` next to it. Both carry a version that rises by one per write. |
| `(Pi) python3 pi/test_worldmap.py` | Map, mission and control socket tests, robotd against the fake. About 40 s. |

## MCP server (stage 11)

| Command | What it does |
|---|---|
| `(Pi) python3 -m venv --system-site-packages ~/venvs/robot && ~/venvs/robot/bin/pip install -r pi/requirements-robot.txt` | The robot venv for the MCP server and the voice adapter (already made on 2026-10-23). |
| `(Pi) python3 pi/tools/replay_lift.py ~/runs/<run> [--from S --to S]` | Replays a run's ESP32 lines through the lift watch (the class robotd runs) with pi/config/pose_filter.yaml: every picked_up / set_down it would give, then the counts. Run 20261206-090300-demo from 395 to 415 s gives one of each. |
| `(Pi) python3 pi/test_lift.py` | Lift watch and look round: unit, config, the replays, and two sim cases (lifted and set down facing away: go_home looks round and arrives; set down 4.8 m out: no_tag_found). About 2 min, run alone. |
| `(Pi) ~/venvs/robot/bin/python pi/test_mcp.py` | Tool test: fake ESP32, robotd, then every MCP tool through a real MCP client over stdio. About 40 s. |

## Strategist session and voice adapter (stage 14, Pi side)

| Command | What it does |
|---|---|
| `(Pi) sudo apt install tmux` | Needed once for the strategist session. |
| `(Pi) pi/tools/start_car_session.sh` | Starts the strategist: Claude Code in pi/strategist, in tmux session `car`. First time: `tmux attach -t car`, trust the folder, approve the robot MCP server, then Ctrl+B D. |
| `(Pi) tmux attach -t car` | Watch the strategist work. Ctrl+B then D leaves it running. |
| `(Pi) ~/venvs/robot/bin/python pi/voice_adapter.py` | The voice adapter on port 8080 (docs/voice-api.md). Needs robotd running for /stop. |
| `(Pi) cat ~/robot_state/voice_token` | The bearer token for the remote. Keep it out of git and chats. |
| `(Pi) ~/venvs/robot/bin/python pi/test_run_labels.py` | Status labels (docs/voice-api.md): the label rules, the activity table, the result mapping, then fake runs through the real adapter and MCP tools (drive, think, arrive; a failed and a stopped go_home; find_ball's phases; a latch; Tier 0) and 1 Hz polling. About 15 s, no hardware. |
| `(Pi) pi/tools/test_voice_adapter.sh` | Curl test of every endpoint against the fake ESP32, a test tmux server and port 18080. About 30 s. Needs tmux. |
| `(Pi) pi/tools/test_strategist_e2e.sh` | End to end with the real strategist (Claude Code, API use) and the simulated car (`pi/sim/sim_car.py`, tag 10 plays home): POST "go home", "drive home", "go back to your base"; each must dock 75 mm out and complete with a short spoken sentence. Then the remote's stop button: POST /stop partway through a go_home must stop the car short of home and leave the run interrupted, and the next "go home" must still dock. The car must say "Heading home." at each go_home start and nothing about the finish. Own socket folder in /tmp, tmux session `car_e2e` on its own server, port 18090: safe while the real robotd runs. About 6 minutes. `KEEP=1` keeps the logs. |

## Demo and voice remote test, one command (2026-10-25)

Checklist for the remote test: docs/r4_checklist.md.

| Command | What it does |
|---|---|
| `(Pi) pi/tools/demo_up.sh` | Starts, in order: robotd with the camera and the test tags (tag 10 plays home; tags.yaml is not edited), the voice adapter on 0.0.0.0:8080, the strategist (tmux session `car`). First checks nothing else holds /dev/ttyAMA0 (s06_floor.py, record.py, link_test.py, another robotd) and port 8080 is free. Waits for GET /v1/models to answer 200 and Claude Code's prompt, then prints OK or the failing step, the Pi's Wi-Fi IP and MAC, the token file's path and every log. Run it again after a fix: it skips what is already up. robotd and the adapter keep running after you log out. |
| `(Pi) pi/tools/demo_up.sh --yolo` | The same with object detection (Demo 3, "find the orange"): robotd runs in the YOLO venv (pi/tools/vpython) with `--yolo --save-frames`, so scan_360 and approach_object work and their frames are saved in the run's frames/. Takes up to 30 s to come up (the model load). Prints "YOLO on". Combine with `--max-speed` and `--quiet`. |
| `(Pi) pi/tools/demo_up.sh --max-speed 275` | The same with robotd's behaviour speed cap lowered (130 to 555 mm/s; demo_up's default is 420, med, from 2026-11-01; robotd alone defaults to 275). `--tags full` uses the big tags 0 and 1. |
| `(Pi) pi/tools/demo_status.sh` | What is running: robotd (mode, latched, camera frames, behavior, tags in view), the adapter's GET /v1/models, the strategist (at its prompt or busy), the Pi's IP and MAC. |
| `(Pi) pi/tools/demo_down.sh` | STOP to the car, then closes the strategist session, the adapter and robotd (which sends STOP and MODE IDLE). Says whether robotd shut down clean. |
| `(Pi) cat ~/robot_state/demo/robotd.out` | robotd's console output from demo_up; `voice_adapter.out` next to it. demo_up prints the run folder (robotd.log, controller.log, voice.log). |
| `(Pi) python3 pi/robotd.py --tag gtt --camera --tags test` | robotd by hand with the test tags without editing tags.yaml. `ROBOT_TAGS=test` in the environment does the same. |
| `(Pi) pi/tools/test_demo.sh` | Tests the three demo scripts against the fake ESP32: never /dev/ttyAMA0, port 8080 or the session `car`, so safe while the demo runs. About 1 minute. |

## demo2: look, moves, raised tag, paths (2026-10-25)

Test sheet: docs/demo2_test_sheet.md. Branch `demo2`; the fallback is the tag `demo-2026-10-26`
(`git checkout demo-2026-10-26`). Speed cap 275 mm/s for everything this week (robotd `--max-speed` default).

| Command | What it does |
|---|---|
| `(Pi) pi/tools/demo_up.sh --volume 65` | demo_up with the speaker at 65% (default 80). It finds the USB speaker's ALSA card by name and prints the card and level. |
| `(Pi) pi/tools/demo_up.sh --quiet` | demo_up with the speaker at `voice.QUIET_VOLUME` (robot/voice.py), for testing at night (21:00 to 08:00). Wins over `--volume`. |
| `(Pi) python3 pi/tools/speaker_volume.py` | Set the USB speaker to 80% now (`--level 65`, `--show` to only print it). Finds the card by name, not number. |
| `(Pi) python3 pi/tools/robotctl.py capture` | Save the newest camera frame (after the car settled) as a JPEG in the run folder's images/, print the note: tags in view with distance and bearing, ToF, pose. |
| `(Pi) python3 pi/tools/robotctl.py turn deg=360` | One spin in place (positive is left). Needs the ToF at least 160 mm. Presets creep or slow. |
| `(Pi) python3 pi/tools/robotctl.py arc radius_mm=400 deg=360` | One circle, radius 400, to the left. Refused unless the ToF reads over the arc's sweep + 150 mm (it says how much). |
| `(Pi) python3 pi/tools/robotctl.py follow_path waypoints='[[2750,150],[2200,250],[1400,-200],[850,-120]]'` | One smooth curve through the waypoints (home frame, where the front tyres' centre passes). `frame=car` for x ahead of the front, y left. Blocks until it ends. |
| `(Pi) python3 pi/tools/robotctl.py world_state` | Now with `front:` and `obstacles ahead:` (ToF clusters: bearing, distance from the front, width, position). |
| `(Pi) python3 pi/tools/demo2_session.py` | The guided session for the test sheet: prints the setup card, runs the preflight (branch, demo_status, batteries, tag), then per step SETUP / NEXT / WATCH, Enter, tape readings, PASS / FAIL. A CHANGE banner waits where the surface, power or props change. `--from p2_home1` resumes. |
| `(Pi) ~/venvs/robot/bin/python pi/test_demo2.py` | demo2 tests on the fake ESP32 and the simulated room: describe, moves, raised tag, paths. About 3 min. `--only paths`. |
| `(Pi) python3 pi/tools/replay_pose_filter.py ~/runs/<run>` | Replays a run's follow_path attempts with its recorded tag noise on a kinematic car, under the old full POSE SET, the blended filter and the hold (2026-10-27). Prints how each ended and the cross-track. `--fixture pi/sim/recorded/pose_filter_20261027.json` replays last night's without the run folder. |
| `(Pi) ~/venvs/robot/bin/python pi/test_posefilter.py` | Tag pose filter tests: the filter alone, the 2026-10-27 replay, and robotd on the fake (still, a path, go_home). `--only unit\|replay\|robotd`. |
| `(Pi) R=$(ls -td ~/runs/*-demo \| head -1); grep -E " (tag_hold\|tag_hold_end\|pose_reset) " $R/robotd.log` | What the pose filter did around each follow_path (docs/pose_filter_test_sheet.md). |
| `(Pi) pi/tools/test_strategist_boxes.sh` | The real strategist plans around two boxes in the simulated room, three layouts (uses the Claude API, about 5 min). |
| `(Pi) python3 pi/sim/sim_car.py --state-dir /tmp/x/state --runs-dir /tmp/x/runs --test-tags --boxes "2300,-90;1250,130" --start 3205,0,180` | The simulated car with the raised home tag on its box and two tissue boxes in the room. |

## go_to_tag demo (stage 09 slice, 2026-10-24)

Test sheet: docs/go_to_tag_test_sheet.md (clips, wheels up, floor). Nothing else may hold /dev/ttyAMA0 while robotd runs.

| Command | What it does |
|---|---|
| `(Pi) sed -i 's/^in_use: full/in_use: test/' pi/config/tags.yaml` | Use the small test tags: tag 10 plays home, no doorway (tag 11 is an anchor since 2026-11-08). `in_use: full` goes back to tags 0 and 1. robotd reads it at start. Anchors 11 to 13 correct the pose in both. |
| `(Pi) python3 pi/robotd.py --tag gtt --camera` | robotd with the vision loop: AprilTags at about 10 Hz from the camera, pose resets from the tags in use, and the go_to_tag behavior for robotctl and the MCP tools. `--max-speed 275` caps the speed (first floor runs). `--camera <folder>` plays saved JPEGs instead of the camera. |
| `(Pi) python3 pi/tools/robotctl.py go_to_tag tag_id=10 standoff_mm=400` | Drive to printed tag 10 and stop with the front 400 mm from it. Blocks until the car stops (up to 60 s), then prints arrived, why and gap_mm. `robotctl.py stop` from another terminal ends it. |
| `(Pi) python3 pi/tools/robotctl.py go_home` | Dock at the home tag (or tag 10 with `in_use: test`), front 75 mm from it. `go_to_landmark landmark_id=L1 standoff_mm=300` does the same through the map. |
| `(Pi) tail -f ~/runs/<run_id>/controller.log` | Every controller decision, 10 per second: action, wheel speeds, gap, bearing, gap source. `grep "event=end"` gives one line per run. |
| `(Pi) python3 pi/tools/record.py --no-esp32 --seconds 20 --tag gtt_clip1` | Record an approach clip (push the car by hand), frames only. |
| `(Pi) python3 pi/tools/replay_go_to_tag.py ~/runs/<run_id> --tag 10 --standoff 75` | Run the controller on a recorded clip and print what it would command, frame by frame. No bridge. `--restart` keeps going after each end. |
| `(Pi) ~/venvs/robot/bin/python pi/test_go_to_tag.py` | go_to_tag tests: controller on synthetic sightings, robotd against the fake ESP32 with tags simulated from its pose, the MCP tools over stdio, the replay tool. About 2.5 min. `--only unit` takes 2 s. |

## Voice (stage 09 voice task)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/robotd.py --minutes 1 --exercise` | robotd speaks through a USB speaker when `aplay -l` lists one, and always saves the clips in the run folder's voice/ with voice.log. `--voice wav` saves clips only, `--voice off` silences it, `--voice 2` forces ALSA card 2. |
| `(Pi) python3 pi/test_voice.py` | Voice tests, no speaker needed: phrases, a slow voice never blocks robotd, robotd against the fake with the real Piper voice. About 1 minute. |
| `(Pi) aplay -l` | Lists sound devices. The USB speaker should show as a card with USB in its name. |

## Voice samples (Piper, decided 2026-10-21)

| Command | What it does |
|---|---|
| `(Mac) scp -r pi@<pi-hostname>.local:~/voice_samples . && afplay voice_samples/en_GB-northern_english_male-medium.wav` | Listen to the chosen voice on the Mac. The alan and cori samples are still there; their models were deleted. |
| `(Pi) aplay ~/voice_samples/en_GB-northern_english_male-medium.wav` | Play on the Pi once the USB speaker is plugged in (aplay -l lists it). |
| `(Pi) echo "Hello." \| ~/venvs/piper/bin/python -m piper -m ~/models/piper/en_GB-northern_english_male-medium.onnx -f out.wav` | Render any text. Voices in ~/models/piper; Piper in its own venv, ~/venvs/piper. More voices: `cd ~/models/piper && ~/venvs/piper/bin/python -m piper.download_voices <name>`. |

## Voice choice and the found tune (2026-11-23)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/voice_samples.py` | Writes `~/voice_samples/NN_<voice>.wav` ("Heading to the island." "Found it!" "Heading home.") and `NN_<voice>_found.wav` (the found tune, then "Found it!") for every voice in `pi/config/voice.yaml`, plus `found_tune.wav`. Plays nothing. `--voices amy robot_ring` for some only. |
| `(Mac) scp -r pi@<pi-hostname>.local:~/voice_samples . && afplay voice_samples/03_robot_ring.wav` | Listen on the Mac: 00 the current voice, 01 amy, 02 amy pitched up, 03 and 04 the robotic ones, 05 lessac. |
| `(Pi) nano ~/llm-robot-car/pi/config/voice.yaml` | Set `voice:` to the chosen name, then restart robotd (`demo_down.sh`, `demo_up.sh`). Quiet hours still cap the volume. |

## Pi power and health

| Command | What it does |
|---|---|
| `(Pi) vcgencmd get_throttled` | 0x0 means no undervoltage or throttling since boot. Anything else: a power problem. |
| `(Pi) vcgencmd pmic_read_adc EXT5V_V` | Pi input voltage. 4.87 to 4.90 V on the power bank under full load; trouble below about 4.7 V. |
| `(Pi) vcgencmd measure_temp` | CPU temperature. |
| `(Pi) od -An --endian=big -tu4 /proc/device-tree/chosen/power/max_current` | Current the supply advertises: 3000 on the power bank, 5000 on a 5 A supply. |
| `(Pi) power test` | sudo apt install -y stress-ng ffmpeg v4l-utils, then: ffmpeg -loglevel error -f v4l2 -i /dev/video0 -f null - &  stress-ng --cpu 4 --timeout 600s &  then a loop printing get_throttled and EXT5V_V every 10 s. Redo after any power change. |

## VLM feasibility stills (docs/vlm_feasibility_test_sheet.md)

Motors off, car carried by hand. snap.py opens the camera only, never the serial port. Run `pi/tools/demo_down.sh` first if robotd holds the camera (snap.py says so and stops nothing itself).

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/snap.py --serve` | Phone page at http://<pi-hostname>.local:8090 (it also prints the IP): next frame name from the example list docs/snap_frames_example.txt (write your own for your rooms), Capture, Retake, Skip, Back, Finish. Start it inside `tmux new -s snap` so a dropped SSH link does not stop it. No password: use it on the home Wi-Fi only. Ctrl+C stops it and writes the archive. |
| `(Pi) python3 pi/tools/snap.py --serve --list my_frames.txt` | The page with another frame list. The path can be relative to the repo or to the current folder; one name per line. Goes with `--serve` only. |
| `(Pi) python3 pi/tools/snap.py --serve --resume` | The same, carrying on in the newest session on the first frame missing (after a restart). Add `--list <file>` to carry on with another list. |
| `(Pi) python3 pi/tools/snap.py L-piano-15` | One frame with that name, in a new session folder. |
| `(Pi) python3 pi/tools/snap.py --resume L-piano-15` | One frame into the newest session. Overwrites a frame of that name. |
| `(Pi) python3 pi/tools/snap.py --finish` | Archive the newest session as ~/snaps/<session>.tar.gz and print the scp command. |
| `(Mac) scp pi@<pi-hostname>.local:~/snaps/<session>.tar.gz .` | Copy the archive to the current Mac folder. `<session>` is the YYYYMMDD-HHMMSS folder name. |
| `(Pi) python3 pi/tools/test_snap.py` | snap.py's tests with a fake camera, no hardware. |

## Anchor tags (docs/anchor_tags_test_sheet.md, semantic stage 2)

Motors off, car placed by hand on tape marks. tagcheck.py opens the camera only, never the serial port or robotd's socket. Run `pi/tools/demo_down.sh` first if robotd holds the camera (tagcheck.py says so, as snap.py does, and stops nothing itself).

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/make_tags.py --anchors` | Write docs/tags/anchor_tag36h11_id11/12/13_163mm.pdf (and tag 10's page again). Print at 100% (Actual size). Check with a ruler: the bar under the tag is 100 mm and the black square 162.6 mm; off by more than 1 mm means the printer scaled it. |
| `(Mac) scp pi@<pi-hostname>.local:~/llm-robot-car/docs/tags/anchor_*.pdf .` | Copy the anchor PDFs to the Mac to print. |
| `(Pi) tmux new -s tagcheck` | A tmux session first, so a dropped SSH link does not stop the page. |
| `(Pi) python3 pi/tools/tagcheck.py --serve` | Phone page at http://<pi-hostname>.local:8091 (it also prints the IP): live view (each tag seen, distance, bearing, height, decode rate over 3 s), then the 16 positions (tags 10 to 13: head-100, head-200, head-300, side45-200) with Log (5 s), Skip, Back and Finish (pass/fail table). Distance is camera lens to tag centre; the lens is 35 mm behind the front tyres. Output ~/tagchecks/<YYYYMMDD-HHMMSS>/results.csv and readings.csv. Ctrl+C also writes them. No password: home Wi-Fi only. Pass marks: exit_criteria.yaml tagcheck. |
| `(Pi) python3 pi/tools/tagcheck.py --serve --http-port 8092` | The same on another port, if 8091 is taken. |
| `(Pi) column -s, -t ~/tagchecks/<YYYYMMDD-HHMMSS>/results.csv \| less -S` | The results as a table in the terminal. |
| `(Mac) scp -r pi@<pi-hostname>.local:~/tagchecks/<YYYYMMDD-HHMMSS> .` | Copy a check's folder to the Mac. |
| `(Pi) python3 pi/tools/robotctl.py tag_set tag_id=12 x_mm=<x> y_mm=<y> heading_deg=<h>` | Enter an anchor's taped spot in the map (home frame: the floor point under the tag's centre and the way its face points), so its sightings correct the pose. Needs robotd running. Until then robotd.log says `tag_seen tag=12 ... why=tag_pose_unknown`. |
| `(Pi) python3 pi/tools/test_tagcheck.py` | tagcheck.py's tests with a fake camera and detector, no hardware. About 10 s. |
| `(Pi) ~/venvs/robot/bin/python pi/test_anchor_tags.py` | robotd with anchors against the fake ESP32: anchors refused as targets, a taped anchor corrects the pose. About 15 s. |

## Copying files between Pi and Mac

| Command | What it does |
|---|---|
| `(Mac) scp pi@<pi-hostname>.local:~/runs/<run_id>/frames/<file>.jpg .` | Copy a photo or log from the Pi to the current Mac folder. |
| `(Mac) scp -r pi@<pi-hostname>.local:~/runs/<run_id> .` | Copy a whole run folder. |
| `(Mac) scp <file> pi@<pi-hostname>.local:~/` | Copy a file from the Mac to the Pi home folder. |

## Battery and safety

| Command | What it does |
|---|---|
| Battery | 3S LiPo. Stop and charge at 10.5 V (LM2596 display shows it). 11.7 V is about half. |
| First run of anything new | Wheels off the ground, hand on the E-stop. |
| Pi to ESP32 wires | Pi pin 8 to ESP32 GPIO 16, Pi pin 10 to GPIO 17, Pi pin 6 to GND. Power off before touching them (the one exception is `link_test.py --watchdog-wire`, which pulls only the pin 8 wire, on purpose). |

## Stage 08: recording, vision, AprilTags

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/record.py --seconds 60` | Record camera frames (10 fps), ToF and pose with Pi timestamps into ~/runs/<run_id>-s08rec/ (frames/, frames.jsonl, bridge.log). Puts the ESP32 in REMOTE and polls STATUS; never moves the car. `--no-esp32` for frames only. |
| `(Pi) pi/tools/vpython pi/tools/record.py --seconds 60 --vision` | The same plus YOLO (the model in pi/config/vision.yaml), AprilTags and annotated frames (detections.jsonl, annotated/). vpython is the YOLO venv with the system OpenCV 4.10 (pi/syscv/README.md). |
| `(Pi) pi/tools/vpython pi/tools/record.py --seconds 30 --vision --tag-check` | The same, and for every frame the tags found after a JPEG round trip too (`tags_jpeg` in detections.jsonl); frames where live and JPEG differ are kept losslessly in raw/. For a tag seen live less often than in replays (run 20261102-090100-s08rec). |
| `(Pi) python3 pi/tools/ball_check.py <run>` | The ball check (docs/find_ball_test_sheet.md part B) on a 30 s `record.py --vision --tag ballcheck` recording: per ball and mark (yellow, then white, at 1000 and 1500 mm), frames with sports ball straight ahead and the distance; PASS or FAIL. Thresholds: exit_criteria.yaml ball_check. |
| `(Pi) python3 pi/tools/make_tags.py` | Write the printable AprilTags to docs/tags/: home (id 0) and doorway (id 1) on 4 Letter pages each, black square 325 mm; tag 10 and the anchor tags 11, 12, 13 on one page each (black square 162.6 mm, with a 100 mm ruler bar and the expected edge printed under the tag). Print at 100%. `--anchors` writes only the one-page tags. |
| `(Mac) scp -r pi@<pi-hostname>.local:~/llm-robot-car/docs/tags .` | Copy the tag PDFs to the Mac to print. |
| `(Pi) pi/tools/vpython pi/tools/test_vision.py` | Stage 08 tests on saved frames: lens geometry, tags rendered at known poses, the printed tag, ToF fusion, YOLO speed, the recorder against the fake. About 2 min. `python3` instead of vpython skips YOLO. |
| `(Pi) python3 pi/tools/pivot_clearance.py <floor run>` | How much closer the car's corners get to an obstacle ahead during a pivot, from the floor session's car measurements (estimates without a run). |

## Find the orange (Demo 3, docs/find_orange_test_sheet.md)

| Command | What it does |
|---|---|
| `(Pi) pi/tools/vpython pi/tools/yolo_check.py` | YOLO live check: the orange at 0.5 to 2.0 m ahead and 20 degrees left and right, then outward until it is missed. Car still, robotd stopped. Judges detection, bearing (5 deg) and side distances (20%), reports the longest range, saves every frame. `--no-esp32` without the ToF, `--no-range` skips the range steps |
| `(Pi) python3 pi/tools/yolo_check.py --analyze <run>` | The verdict of an earlier run again (no YOLO needed) |
| `(Pi) python3 pi/tools/test_yolo_check.py` | yolo_check against a simulated camera and detector. About 2 min |
| `(Pi) python3 pi/test_find.py` | scan_360 and approach_object on the fake ESP32 with simulated detections: the scan, approach from view and after a scan, the start limits, lost, not_found, blocked. About 4 min |
| `(Pi) pi/tools/vpython pi/test_find_replay.py --build` | Once (and after new clips): the real detector on the recorded go_to_tag clips, into pi/sim/recorded/gtt_clips_yolo.jsonl (commit it). About 1 min |
| `(Pi) python3 pi/test_find_replay.py` | "No orange in the room" on real recorded data: robotd on the fake with clip 2's frames and the real detections: scan_360 finds the people and the couch, no orange; approach_object answers not_found. SKIPPED until the cache is built |


## Filming (2026-11-01)

robotd `--film` saves the camera frames for the whole of every voice run, from the moment the remote's request
reaches the voice adapter until `complete_run` (or a stop from the remote). It also asks the ToF GRID at 5 Hz
meanwhile. With or without `--yolo`. One take = one voice run, inside the robotd run folder (`~/runs/<run_id>-demo/`).

| Command | What it does |
|---|---|
| `(Pi) pi/tools/demo_up.sh --film` | Go home and Tier 0 takes: frames and tags, no YOLO |
| `(Pi) pi/tools/demo_up.sh --film --yolo` | Find the orange takes: frames, tags and YOLO objects |
| `(Pi) R=$(ls -td ~/runs/*-demo \| head -1); tail -3 $R/takes.jsonl` | The newest robotd run folder and its takes: one line each, `run_id`, `t_start` / `t_end` (Pi ms), `frames_saved`, `frames_dropped`, `grids`, `why` (complete or timeout) |
| `(Pi) grep -E " film_(start\|end) " $R/robotd.log` | The same takes in robotd.log (frames dropped should be 0) |
| `(Pi) python3 pi/tools/render_take.py <run> --from <s> --to <s>` | A run folder to a car-eye MP4 for editing, no car needed: 1280x720 at the recording's frame rate, boxes and tag outlines, 8x8 ToF heatmap, speed / ToF / event strip, spoken lines as captions. Writes `<run>/renders/<name>.mp4` and `.srt`. `<run>` is a folder or run ID; `--from` / `--to` are t_pi seconds (it lists each take's values; without them, the whole run with the time between takes cut). `--no-heatmap`, `--no-text`, `--out file.mp4`. Prints the sync point |
| `(Pi) python3 pi/tools/test_render_take.py` | render_take tests on a made-up run folder, about 10 s |
| The sync point | The start of the car's first spoken line in the render, printed by render_take.py as t_pi and video time; match it to the line on the camera's audio. Do not take it from voice.log's first number: that is the END of the line, 1 to 2.5 s later |
| `(Pi) python3 pi/tools/record.py --seconds 120 --grid-hz 5` | "How it sees", robotd stopped (`demo_down.sh`), the car still: frames at 10 fps plus the GRID at 5 Hz |

### Map overlays for the video (2026-12-07)

Offline, files only: no car, no serial port, robotd can be up or down, nothing written to `~/robot_state`. They
read the published graph (`~/robot_state/house_graph.json`, v12 reviewed) unless `--graph` names another.

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/render_route.py <run>` | Lists the run's trips (go_to_landmark, and go_home from another zone: go_home_trail plus its reactive finish), each with its `--from` / `--to` and result. With one trip it draws it |
| `(Pi) python3 pi/tools/check_landmark_viewpoints.py` | Offline, read-only: for every landmark go_to_landmark accepts, plans from the dock, the hallway trail's midpoint and the kitchen place nearest the island, and grades each viewpoint: clearance to obstacle landmarks and the ToF edges of every refusal under ~/runs (FAIL under half width + 100), the side the landmark was seen from, the final pivot, the distance to known floor, confidence. Writes `artifacts/landmark_viewpoints/report.md` (worst first) and a PNG per landmark; the old island viewpoint is a sanity row that must FAIL. `--no-tof-edges`, `--wheels B`, `--graph FILE` |
| `(Pi) python3 pi/tools/render_route.py <run> --trip 2` | One trip on the house map, 1920x1080: the plan line's stages (direct drives coral, trail stages cyan, numbered), the viewpoint circle round the landmark, the driven path from bridge.log's ST poses, the car's outline at the end. Writes `<run>/renders/route_<from>-<to>.png` and `.mp4`, where the path grows with the Pi clock and the clock and the latest event show under the legend |
| `(Pi) python3 pi/tools/render_route.py <run> --from <s> --to <s>` | The same with a window in t_pi seconds, used as given: video 0:00 is `--from`. To sit beside render_take.py's car-eye video, give both tools the same `--from` / `--to`; each prints the t_pi of its video 0:00. render_take cuts camera gaps over 2 s (it prints them); this one does not |
| `(Pi) python3 pi/tools/render_route.py <run> --trip 1 --no-video` | The PNG only, about 10 s. Also `--fps N` (default 10), `--out STEM`, `--graph FILE` |
| `(Pi) python3 pi/tools/render_rays.py "digital piano"` | Why a landmark sits where it does: the places it was seen from, each ray from the lens toward Gemini's point, where rays from different places cross, the uncertainty circle and the arc it was seen from; a table of crossing angles per pair of places (under `min_crossing_deg` in red). Also each sighting's panorama crop with Gemini's point marked. Writes `~/maps/<session>/labels/rays/<id>_<label>/` (`rays.png`, `crops/`, `crops.jpg`, `rays.json`) |
| `(Pi) python3 pi/tools/render_rays.py <landmark id> --out ~/piano --force` | By id (needed when a label matches two, like couch), elsewhere, replacing an earlier render |
| `(Pi) python3 pi/tools/render_map_video.py ~/robot_state/house_graph.json` | The six map frames of the reviewed graph: its 25 kept landmarks only (a candidate graph is drawn as before). Writes `~/maps/<session>/labels/video_v12/`; refuses an existing folder. `--output-name NAME`, `--out DIR`, `--all-landmarks` (every recorded one) |
| `(Pi) cd pi && python3 -m unittest test_render_route_rays test_map_video` | The overlay tests on made-up graphs and runs, about 10 s |

A take's files, all in the run folder and all on the Pi clock (t_pi, ms):
- `frames/<t_pi>.jpg`: every camera frame, 10 fps, 640x360, JPEG quality 85 (about 40 kB each, 25 to 30 MB a
  minute). Written by a writer thread; a frame the disk could not keep up with is dropped and counted.
- `detections.jsonl`: one line per frame, with its file name, the tags (distance, bearing, outline pose) and, with
  `--yolo`, the objects (class, box, distance).
- `bridge.log`: `RX GRID` lines (the 8x8 ToF, 5 Hz; during follow_path its own watch asks instead, about 3 Hz),
  `RX TOF` (10 Hz), `RX ST` (pose), every command sent.
- `robotd.log`, `controller.log`, `voice.log` (what the car said, with t_pi), `takes.jsonl`.

## Continuous go_home (2026-11-01 evening, docs/go_home_test_sheet.md)

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/robotctl.py go_home` | The go-home alone (no strategist): continuous VEL toward the home tag, one pivot per change of direction round what the ToF sees, then the DOCK final. Home not in view: it looks round first. Blocks until it ends. Prints arrived, why, gap_mm, elapsed_ms and route (pivots, searches, backups, edge_follows, tier0, turn_caps, find_deg, driven_mm, max_v, obstacles). |
| `(Pi) nano pi/config/go_home.yaml` | The go_home tuning (side margin, decide distance, open_preset and the speed zones, hold_deg, pivot margins, memory, give-up limits). Read at every go_home: save and run again, no restart. `open_preset` med or fast is capped by robotd's `--max-speed` (demo_up's default 420). |
| `(Pi) grep go_home <run folder>/controller.log \| grep -v event=tick` | What go_home decided: `vel` (every 5th tick and every note: pose, gap, goal bearing, free corridor, blk = the nearest blocking point, lane, commit = obstacle and side kept, v, steer, squeeze / close / edge), `turn` (a pivot: why lane, look, search, align), `back`, `turn_cap` (a TURN ended on the ESP32's wheel travel cap, carried on), `tier0_recover`, `found` (home seen after looking round), `handoff`, `finish`. |
| `(Pi) ROBOT_SPEAKER_VOLUME=20 python3 pi/test_go_home.py` | The go_home tests on the fake (unit, pivot_exit, open, one, edge, two, gap, behind, dead, couch, couch_close, dockfix, watchdog; about 4 minutes, run alone: a busy Pi slows the fake). `GO_HOME_LOGS=<folder>` keeps each case's logs. `dockfix`: a dock with nothing anchored anchors the pose (2026-11-21); `watchdog`: the watchdog's IDLE keeps the anchor; `couch_close`: home behind, the couch 0.2 m ahead and an armchair beside, it backs up and looks round (2026-11-22). |
| `(Pi) ROBOT_SPEAKER_VOLUME=20 python3 pi/test_navigation.py fake island_exit /tmp/s7exit` | The dock exit on the fake (2026-12-07, also `piano_exit`): set C docked with the ToF at 119 and a box on the right; prints the exit pivot's lowest ToF against the ESP32's t0 and fails on any Tier 0. Run alone, a few minutes each |
| `(Pi) python3 pi/tools/replay_pivot_sweep.py ~/runs/<run> [more runs]` | Each pivot started near something (ToF under 350): the remembered points against the live ToF (offset, mm) and go_home's sweep check, from the run's own GRIDs. Reads logs only, no robotd needed |
| `(Pi) cd pi && ROBOT_SPEAKER_VOLUME=20 python3 test_stage8_find.py sim all ~/runs/s8sim` | Every stage 8 find_ball sim, one after another (ahead, side, out_of_range, absent, lost, stop, teleop_active, tilted, tilted_stays, close_edge, wide50, beside, two_balls, lost_returns, wiggle_rug; about 6 minutes). Keep the output folder's path short (a Unix socket path is at most 107 characters). `python3 test_stage8_find.py` alone: the unit checks. |
| `(Pi) python3 pi/tools/list_parameters.py` | Regenerates docs/parameters.md (every tunable, its file and how a change takes effect) from the sources. Run after changing any setting. |

## Phone joystick (semantic stage 3, docs/joystick_test_sheet.md)

The page talks to robotd only (the teleop ops, docs/control.md); robotd drives. Home Wi-Fi only: no password. One page drives at a time. Quiet hours: `--quiet`.

| Command | What it does |
|---|---|
| `(Pi) pi/tools/demo_up.sh --joystick --quiet` | robotd, the voice adapter, the strategist and the joystick page on port 8092. Prints the URL. `--quiet` (speaker at `voice.QUIET_VOLUME`) from 21:00 to 08:00. `pi/tools/demo_down.sh` stops it all, the joystick first after the STOP. |
| `(Phone) http://<pi-hostname>.local:8092` | The page (or `http://<the Pi's IP>:8092`, printed by demo_up). Start driving, then centre the stick once. Up: straight (heading held on the gyro; a little sideways trims it). Sideways: pivot on the spot. Pull down past the ring: one back-up of teleop.yaml `back_mm` per pull. Let go: stop. STOP: robotd's stop op, ends the session. Camera: the live view (toggle). |
| `(Pi) python3 pi/tools/joystick.py --serve` | The page alone, next to a robotd already running (demo_up without `--joystick`, or robotd by hand). `--http-port 8093` for another port. Ctrl+C ends any session (the car stops). |
| `(Pi) nano pi/config/teleop.yaml` | The joystick tuning (dead zone, cones, pivot speed, slew, heading hold, back-up length, release stop, dead-man). Read at every Start: save, tap End and Start again. |
| `(Pi) python3 pi/tools/robotctl.py teleop_state` | What the page sees: active, mode, armed, speed, stops, Tier 0, ToF. `robotctl.py teleop_end` ends a session from the Pi; `robotctl.py stop` stops anything. |
| `(Pi) grep teleop <run folder>/controller.log \| grep -v event=tick` | The session: start, arm, stop (why: release, deadman, page_hidden, tier0, before_back, back_cancel; at the end stopped, end, idle, taken_over), back, end. `grep teleop_stop <run folder>/robotd.log` lists every stop. |
| `(Pi) python3 pi/tools/check_s3_joystick.py` | PASS or FAIL per stage 3 criterion for the newest run with a teleop session (or give a run ID). Thresholds: exit_criteria.yaml s3_joystick. |
| `(Pi) python3 pi/test_teleop.py unit` | The teleop mapping's unit tests (a second). |
| `(Pi) python3 pi/tools/test_joystick_page.py` | The real page in headless Chromium against the fake: Start, drag to drive, let go to stop, pivot, camera on from the start, speed, STOP, leaving the page; then iPhone screens (SE, 14, 15 Pro Max) fit without scrolling, no zoom on pinch or double-tap, Reset view, touch driving with the camera off, STOP on the touch. About 40 s. |
| `(Pi) python3 pi/tools/camera_delay.py` | The joystick page's camera delay, capture on the Pi to shown in the page (headless Chromium on the Pi, robotd on the fake ESP32: nothing moves; needs the camera free, so robotd down). `--sim` without the camera. On the phone the same number is in the camera's corner. |
| `(Pi) python3 pi/test_teleop.py fake` | The joystick against the fake ESP32: release, dead-man, page closed, STOP button, Tier 0, exclusive control, back-ups, pivots, speed, the HTTP page, then check_s3_joystick. About 75 s; run it alone. `cap` (--max-speed 275) about 10 s. |

## Mapping drive (semantic stage 4, docs/mapping_drive_test_sheet.md)

On the joystick page: Start mapping / Finish mapping, and Panorama here while driving. The recorder's files go to `~/maps/<YYYYMMDD-HHMMSS>/`; the graph to `~/robot_state/house_graph.json` (docs/house-graph.md). Quiet hours: `--quiet`.

| Command | What it does |
|---|---|
| `(Pi) pi/tools/demo_up.sh --joystick --max-speed 420 --quiet` | As for the joystick. Stand still in front of tag 10 until the page's mapping row says heading anchored, then Start mapping. |
| `(Phone) Start mapping` / `Finish mapping` | Starts the recorder (trail, tag sightings, frames, Wi-Fi); Finish asks to confirm, then builds the graph and shows the report and the map. When the house graph already holds another session's places it asks again: OK replaces them, Cancel keeps the graph (the session stays on disk). A STOP or a new Start driving does not end mapping. The chooser beside it picks Full map (this), Anchor pass or Check drive (stage 5, below). |
| `(Phone) Panorama here` | While driving and mapping: six pivots to headings 0, 60 ... 300 (home frame when anchored) with a still frame at each, about 10 s. Touch the stick or tap STOP to cancel; nothing is kept unless all six were taken. Thumbnails appear when it is done. |
| `(Pi) python3 pi/tools/robotctl.py mapping_state` | What the mapping row shows: session, minutes, metres, places, heading, Wi-Fi; after Finish the last report. `robotctl.py mapping_finish` finishes from the Pi (`write_tags=none` to write no anchor). |
| `(Pi) python3 pi/tools/check_s4_mapping.py` | PASS or FAIL per stage 4 criterion for the newest full mapping session (~/maps, then ~/runs/maps), or give an id or folder. Thresholds: exit_criteria.yaml s4_mapping. |
| `(Pi) python3 pi/tools/map_session.py report <id>` | The Finish report again: places, metres, each anchor's position, facing and spread (and why it was not written), the loop closure. |
| `(Pi) python3 pi/tools/map_session.py build <id>` | Builds the graph and map.png again from the session's files (after a robotd restart, or a mapping.yaml change). Nothing reaches map.json; `--write-tags unset` (or `all`, replacing taped ones) with robotd running writes the anchors that pass; `--state-dir ~/robot_state` also replaces the state's house_graph.json. |
| `(Pi) python3 pi/tools/map_session.py from-run ~/runs/<run> --out /tmp/s` | A recorded robotd run as a session folder (trail and tag sightings only), for the builder. Then `build /tmp/s --tags test --any-pose`. |
| `(Pi) nano pi/config/mapping.yaml` | The recorder's rates, the panorama (pivot preset, settle, retries, link timeout), the anchor estimate's weights, the loop closure. Read at every Start mapping and Panorama here. |
| `(Pi) python3 pi/test_mapping.py unit` | The mapping unit tests: panorama plan, anchor estimate on synthetic sightings, loop closure, store, map image (a few seconds). `recorded`: run 20261112-090000-demo through the builder (a second). |
| `(Pi) python3 pi/test_mapping.py fake` | The panorama and recorder against the fake ESP32: 6 headings, cancel by stick and by STOP, anchor 11 learned, loop closure, then check_s4_mapping. About 30 s; run it alone. `relative` (not anchored, and the page's routes) about 15 s. |

## Map validation and drift correction (semantic stage 5, docs/map_validation_test_sheet.md)

A session is an id (looked for in `~/maps`, then `~/runs/maps`) or a folder. The correction writes into `<session>/correction/` and never changes the recording.

| Command | What it does |
|---|---|
| `(Phone) chooser: Anchor pass, then Start anchor pass` | Records extra tag passes for the house graph's session (head-on at an anchor). Finish corrects the drift with every anchor pass, updates the graph's place poses and anchors (places kept) and writes each anchor within s5_validation to map.json. About 3 s. |
| `(Phone) chooser: Check drive, then Start check drive` | Records a validation drive and reports it at Finish (loop closure, repeat passes). Writes nothing. |
| `(Pi) python3 pi/tools/robotctl.py mapping_start kind=anchors` | The same from the Pi (`kind=check`, or `map`). |
| `(Pi) python3 pi/tools/map_session.py correct <id>` | Drift correction of a mapping session with every anchor pass recorded against it: prints the loop closure, repeat passes and each anchor before and after; writes correction/ (corrected trail and places, anchors with 1-sigma, residuals, map_corrected.png). Nothing reaches the state folder. About 3 s. |
| `(Pi) python3 pi/tools/map_session.py correct <id> --state-dir ~/robot_state --write-tags unset` | Also updates house_graph.json (version + 1, raw poses kept) and writes the anchors that pass through robotd's tag_set (robotd running: `unset` only fills empty ones, `all` replaces). Back up ~/robot_state first. |
| `(Pi) python3 pi/tools/map_session.py correct <id> --cam-yaw` | Also solves a camera yaw (printed, never applied). `--with <id> ...` picks the anchor passes by hand. |
| `(Pi) python3 pi/tools/map_session.py camyaw <id> [<id> ...]` | The camera's yaw off the car's axis from straight drives toward a tag (anchor passes): per segment, the median and whether they agree. |
| `(Pi) python3 pi/tools/check_s5_validation.py` | PASS or FAIL per stage 5 criterion for the newest Check drive (or give an id). Thresholds: exit_criteria.yaml s5_validation. |
| `(Pi) python3 pi/tools/replay_check_drive.py ~/runs/<run id> <check drive id>` | Replays the run's tag sightings through the old and the fixed pose correction offline (2026-11-13 diagnosis): per policy the heading against tag 10 per visit, the loop closure, the anchor estimates, every return to tag 10 and the s5 criteria. `--json out.json` keeps the numbers. About 3 s. |
| `(Pi) nano pi/config/pose_filter.yaml`, then `demo_down.sh` and `demo_up.sh --joystick` | Live anchors on or off (`live_anchors: true` / `false`; off since 2026-11-13) and the anchor guard's limits. robotd reads it at start; demo_status says `live anchors: on/off`. |
| `(Pi) grep -E "anchor_refused\|pose_set_skipped\|stationary_reanchor" ~/runs/<run id>/robotd.log` | What the guard refused, the corrections not sent in a turn, the still windows that re-set the heading. |
| `(Pi) python3 pi/test_posefilter.py --only stage5` | The 2026-11-13 fixes in the pose filter: turning, deadband, the guard, a synthetic drive with a wrong-facing anchor, PoseSetter. Under 1 s. |
| `(Pi) ~/venvs/robot/bin/python pi/test_stage5_fixes.py` | Camera stall watch (fake capture, then through robotd), map_session report on an anchor pass, the replay (the recorded run when it is on the Pi). About 30 s; run alone. |
| `(Pi) ~/venvs/robot/bin/python pi/test_anchor_tags.py` | Anchors off by default, on, and the guard refusing a facing 180 off, through robotd on the fake. About 45 s; run alone. |
| `(Pi) python3 pi/test_map_correction.py unit synthetic merge folders recorded` | The correction's tests: helpers and Jacobians, a synthetic drive with known drift and anchors, an anchor pass merged, the session folders, 20261113-090000. About 30 s. `fake` (robotd's session kinds) and `camera` (the page's camera delay) about 20 s each: run them alone. |

## Stage 6: offline semantic panorama labels

Merged into semantic on 2026-11-14 (built by Codex on codex-s6). No robot process needs to start or stop. No motion occurs.
The session is found in ~/maps first, then ~/runs/maps. The live graph is read only.

Preview the frame count, planned calls and estimated cost (no key, writes or network):

```bash
cd ~/llm-robot-car-codex
python3 pi/tools/label_session.py run 20261113-090000 --dry-run
```

The person first runs this smoke command for Gemini after placing the key in ~/robot_secrets/gemini_mapping_key.
Do not paste the key into a command, log or chat:

```bash
cd ~/llm-robot-car-codex
python3 pi/tools/label_session.py run 20261113-090000 --limit 1
```

Check the printed endpoint, thinking field, raw response keys, finish reason/status and token counts. The default
uses interactions. If switching endpoints, edit `endpoint` and `thinking_field` in `pi/config/labeling.yaml`:
`interactions` with `generation_config.thinking_level`, or `generateContent` with
`generationConfig.thinkingConfig.thinkingLevel`. Both settings are part of the cache fingerprint. Re-run the
smoke command after a settings change. Use `--refresh --limit 1` to explicitly re-ask an already cached smoke frame.

After the smoke response parses successfully, run the full session. Its successful smoke frame is reused:

```bash
cd ~/llm-robot-car-codex
python3 pi/tools/label_session.py run 20261113-090000
```

The command prints its new output directory under the session's labels/gemini/ folder. Inspect the contact sheets,
map, room votes, triangulated landmarks, single-view estimates and unpositioned observations. Failed frames are
never cached: a plain rerun retries them while reusing good frames. Refresh re-asks every selected frame. HTTP 4xx
except 429 aborts immediately with a safe status code; fix settings before rerunning. The aborted report retains
the endpoint and response shapes without printing error bodies or keys. Check the latest real report:

```bash
python3 pi/tools/label_session.py report 20261113-090000
```

Check the candidate using its printed path:

```bash
python3 pi/tools/check_s6_labels.py /path/printed/by/run/house_graph_candidate.json
```

PASS requires every place to have a clear vote or human override, all required recognizable landmarks and key
landmark uncertainty within the configured limit. Low-confidence key labels count as present with a WARN. Ties, weak room votes and unreliable positions require review. Single-place estimates are
explicitly low confidence and normally exceed the acceptance uncertainty threshold. Passing does not publish
anything. Claude Code reviews and integrates; never copy synthetic output to the live graph.

Publish a reviewed candidate into the live graph (robotd down; it refuses otherwise). It backs up ~/robot_state to
~/robot_state_backups/<YYYYMMDD-HHMM>-before-s6-publish first, then writes version + 1 with zones, landmarks and the
sees / contains edges added; places, trail and tags stay. `--dry-run` runs every check and writes nothing:

| Command | What it does |
|---|---|
| `(Pi) python3 pi/tools/publish_s6_labels.py <run or rebuild folder> --dry-run` | All the checks (built from the live graph, real, nothing but semantics changed, checker without FAIL), no write |
| `(Pi) python3 pi/tools/publish_s6_labels.py <run or rebuild folder>` | Backup, then the write. A known limit (exit_criteria `s6_labels.known_limits`) is a WARN, not a FAIL |
| `(Pi) python3 pi/tools/publish_s6_labels.py <rebuild folder> --replace-places [--dry-run]` | For a `--corrected` candidate: also publishes the pose-graph corrected places, trail and tags of the live session; the shift per place is logged in `labeling.published.replace_places` |

Offline tests (no network, fake ESP32 or robotd):

```bash
PYTHONPATH=pi python3 -m unittest pi/test_labeling.py -v
```

`--fake-vlm` writes clearly marked synthetic outputs in a separate namespace and never reads the Gemini key.
It exercises the pipeline, not the actual semantic correctness of the recorded house.


Rebuild the real Stage 6 run without any API or key access (missing responses abort):

```bash
cd ~/llm-robot-car-codex
python3 pi/tools/label_session.py rebuild 20261113-090000 --from-run ~/runs/maps/20261113-090000/labels/gemini/20261114T090700-7af8a90e
```

Open the printed output folder's `zone_review.png` or one-page `zone_review.pdf`. Fill the place-to-zone mapping
in `pi/config/label_zones.yaml`, choosing the room each place stands in. Then repeat the same rebuild command.
The file starts empty for human review. Landmark-cue suggestions are separate from room votes and overrides.
The new map hides large uncertainty circles; add `--show-uncertainty` for a diagnostic map. Inspect
`merged_landmarks.md` and `report.json` for estimated positions, ignored labels and all source observations.

Offline labels for a new corrected mapping session (run correction first):

```bash
python3 pi/tools/label_session.py run 20261115-090100 --corrected --dry-run
# Person only, uses the existing Gemini key through the adapter:
python3 pi/tools/label_session.py run 20261115-090100 --corrected
```

## Gyro scale and ball range (2026-11-15; the ladder is now steps 1 and 2 of docs/stage7_nav_test_sheet.md)

| Command | What it does |
|---|---|
| `(ESP32) 25 IMU SCALE 0.994` | fw 2.4.4: the saved gyro scale factor (see the ESP32 commands above). `IMU SCALE 1.000` is the default again |
| `(Pi) python3 pi/tools/check_gyro_scale.py [session]` | Part A (dropped from the sheet 2026-11-17: the drift now comes from stage 7's go_home runs, `check_s7_navigation.py`; this stays for a future full Check drive): the newest Check drive (or the one named) against the baseline in exit_criteria.yaml `gyro_scale` (2026-11-14 07:46, anchors off): firmware and gscale, same route, heading and loop closure at tag 10, repeat passes. PASS or FAIL each |
| `(Pi) pi/tools/vpython pi/tools/ball_check.py ladder --surface hardwood\|tile [--wheels B]` | The evening sheet steps 1 and 2, robotd down (it owns the camera), the car still: prints the setup card, then a SETUP line per mark (1.0 to 3.0 m ahead, 1.5 m at each image edge), Enter records 6 s with YOLO; `s` skips a mark, `q` stops. One frame per mark in `<run>/ladder/`. The table: YOLO's share of frames, median range, error, PASS or FAIL (exit_criteria.yaml `ball_ladder`) |
| `(Pi) python3 pi/tools/ball_check.py ladder-judge <run>` | The ladder's table again from the recording, offline, no YOLO |
| `(Pi) python3 pi/tools/ball_check.py ladder-gemini <run> [--dry-run]` | Optional, offline: Gemini Robotics-ER 2 (labeling.yaml's model, label_session.py's client and key file; the key is never printed) points at and boxes the ball in each saved frame; its range from the box bottom against YOLO's and the mark's, AGREE or DIFFER. Replies cached in `<run>/gemini/`: a second run sends nothing. `--dry-run`: the estimate, no key, no network |

## Stage 7: semantic landmark navigation

Person-operated floor tests: docs/stage7_nav_test_sheet.md. Keep live anchors off and start
anchored at home or after seeing tag 10. Run robotd under `--max-speed 420`.

```bash
python3 pi/tools/robotctl.py landmarks
python3 pi/tools/robotctl.py go_to_landmark landmark_id=piano
python3 pi/tools/robotctl.py go_to_landmark 'landmark_id=couch in the family area'
python3 pi/tools/robotctl.py go_to_landmark landmark_id=island   # from 2026-12-07: ends at the door face (tag 13), front tyres 200 mm out; viewpoint_mm is ignored there (navigation.yaml landmark_faces)
python3 pi/tools/robotctl.py go_home      # from another room: the trail back first, then the dock
scp pi@<pi-hostname>.local:<result frame> . && open <file>   # (Mac) the end frame: landmark in the middle third?
python3 pi/tools/check_s7_navigation.py path/to/s7_measurements.json
python3 pi/tools/check_s7_navigation.py s07_run1.json --run 20261117-090000-demo   # more trips from a run
```

The checker's drift lines (INFO, WARN, never FAIL): for every go_to_landmark followed by go_home
in the rows' robotd runs, the pose error at tag 10 (what tag 10 corrected over the trip) per metre
driven, against the anchors-off baseline `gyro_scale.baseline`, then pooled over the trips.

The result names the chosen landmark and the planned camera-lens range (`viewpoint_mm` is a lens
range; `beyond_requested` when the trail cannot get that close). It stops facing the
landmark. Do not start a scan or approach as part of this stage. Legacy `landmark_id=L1`
still uses tag docking and `standoff_mm`.

### Stage 8 ball by a landmark

With camera, YOLO and the published house graph, "find the ball by the island"
uses `find_ball` (robotd with `demo_up.sh --yolo`). Floor sheet: [Stage 8](stage8_find_test_sheet.md).

```bash
python3 pi/tools/robotctl.py find_ball landmark=island
python3 pi/tools/robotctl.py find_ball 'landmark=couch in the family area'
python3 pi/tools/robotctl.py stop
python3 pi/tools/check_s8_find.py s08_run1.json
python3 pi/tools/robotctl.py --timeout 120 status      # --timeout: the reply wait in seconds (default 660)
```

Set `find_ball.detect_range_mm` in `pi/config/vision.yaml` from the ball ladder.

Landmark review (2026-11-23; offline, robotd not needed, never moves the car):

```bash
python3 pi/tools/landmark_review.py --serve       # laptop browser: http://<pi-hostname>.local:8093
python3 pi/tools/landmark_review.py build         # ~/maps/<session>/landmark_review_graph.json, nothing published
pi/tools/demo_down.sh && python3 pi/tools/landmark_review.py publish --dry-run
python3 pi/tools/landmark_review.py publish       # robotd down: backs up ~/robot_state, writes the reviewed graph
```

Keep, Rename, Merge into or Exclude per landmark, and per crop "Not this object" or "Move to..." (another landmark
or a new one; the landmark is re-triangulated and its new position shown); the box at the top lists the kept
landmarks whose crops to check. Each decision is saved at once to
`~/maps/<session>/landmark_review.json`. Once published, navigation and find_ball use only the kept (and renamed)
landmarks: keep every target first ("Keep the undecided here" keeps a zone's remaining ones).
The result gives the looks, turns, search creep, the gap before the celebration, `frame` (the measuring point's
view: the ball in its middle third?) and `tier0`. Found: the tune (about 5 s), "Found it!" and a creep wiggle
(`find_ball.wiggle_deg`, smaller or none when the ToF or a landmark beside the car says it is tight: `celebration`
`wiggle_small` or `no_room`). From 2026-11-23 a ball seen on the way near the landmark stops the drive there
(`diverted: true`), and a blocked line to the ball sends the car round first (`repositions`).
