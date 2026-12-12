# fw 2.4.8-pinfix: flash log, jumper move, bench check

What it does: saves the ESP32's stored log of the two runaway spins on 2026-12-06 (docs/issues.md), proves the cause
with a meter (GPIO 14 high while the ESP32 is held in reset), moves R_IN2 from GPIO 14 to GPIO 33, flashes 2.4.8
and checks on the stand that the failsafe, the loop watchdog, a held reset and a power-up leave every wheel still.
Order matters: the jumper moves BEFORE 2.4.8 is flashed.

## Setup card

- Room: any table for steps 1 to 4 (nothing can move: the LiPo stays unplugged); the floor for steps 5 and 6, car
  on its stand, all four wheels in the air.
- Props: a multimeter (DC volts), the Mac with a USB-C cable, Prasad's hand on the LiPo plug for steps 5 and 6.
- Power: steps 1 to 4 the ESP32 on USB from the Mac ONLY (LiPo unplugged: the motors cannot run). Steps 5 and 6 the
  LiPo on, the Pi on its bank. Every LiPo plug-in with the car on its stand.
- Deadline: step 1 today before about 18:00 (the ESP32 deletes logs 6 h old once its clock is set), and it must be
  the ESP32's FIRST power-up (each boot opens new log files and the oldest go past 8 files).

```
   ESP32 30-pin board, component side up, antenna at the top, USB at the bottom.
   Left header from the top:
     EN  VP  VN  D34  D35  D32  [D33]  D25  D26  D27  [D14]  D12  D13  GND  VIN
                               new R_IN2  L_IN1 L_IN2 R_IN1  old R_IN2
```

| Step | Floor or stand | Moves | Power | Props | What to measure | Pass mark |
|---|---|---|---|---|---|---|
| 1 | Table | No | USB only | Mac | Serial monitor `l` then `d` | A log file list and the dump, saved |
| 2 | Table | No | USB only | Meter | D14 to GND with EN held; D33 to GND with EN held | D14 over 1.5 V (the cause), D33 under 0.5 V |
| 3 | Table | No | None | - | The R_IN2 wire moved, D14 to D33 | Continuity: right driver IN2 to D33; nothing to D14 |
| 4 | Table | No | USB only | Mac, meter | Flash 2.4.8; boot line; right IN2 with EN held | `fw 2.4.8-pinfix`, `==== BOOT`; IN2 under 0.5 V |
| 5 | Stand | Wheels, creep | LiPo + bank | Hand on the LiPo plug | `pi/tools/fw248_bench.py` | ALL PASS |
| 6 | Stand | No | LiPo + bank | - | robotd, EN held 3 s | The speaker says the warning within 1 s |

## Steps

1. Flash log (USB only, LiPo unplugged). Plug the ESP32 into the Mac; Arduino IDE serial monitor at 115200, line
   ending Newline. Within the first minute: type `l` Enter (the file list), then `d` Enter (every stored file,
   oldest first, ends `---- end of stored logs ----`). Copy everything into `pinfix_flashlog_run1.txt` and put it in
   `~/llm-robot-car/` on the Pi. Claude Code matches its `==== BOOT` lines and reset reasons to runs
   20261206-090000-demo and 20261206-090200-s06floor. (2.4.7 writes its BOOT line to flash only at the first log
   flush, about 1.5 s after boot: a boot that died sooner left nothing.)
2. Meter, still 2.4.7, still USB only. Black probe on a GND pin, red on D14. Hold EN down and read; release.
   Then the same on D33. Expected: D14 about 2 to 3 V while EN is held (its reset pull-up against the driver's
   pull-down: the right side would run), D33 about 0 V. Note both readings.
3. Unplug USB. Jumper: find the wire from the RIGHT driver's IN2 (the one that today reaches D14). Unplug its ESP32
   end (at the board or the blue breakout); the driver end stays where it is. Plug it onto D33, two pins below D32,
   directly above D25 (L_IN1). Leave D14 empty. On the blue breakout the labels lie on some terminals (CLAUDE.md):
   check with the meter's continuity beeper from the board pin D33 to the terminal, and from the driver's IN2 pin to
   the board pin D33. D25, D26 and D27 do not move.
4. USB again. Arduino IDE: copy the firmware from the Pi (docs/cheatsheet.md, ESP32 flashing), Erase All Flash
   Before Sketch Upload at Disabled, upload over USB. Serial monitor: `robot_v21 fw 2.4.8-pinfix` and
   `==== BOOT 1, reset reason ... earlier boots, oldest first: none recorded ====`. Then hold EN and measure the
   right driver's IN2 (or D33) to GND: under 0.5 V.
5. CHANGE: car on its stand on the floor, wheels in the air, nothing 0.5 m in front of the ToF. Unplug USB. Plug
   in the LiPo with your hand ready to pull it: the right wheels must NOT twitch (the 2.4.7 boot twitch is gone).
   On the Pi, robotd down: `python3 pi/tools/fw248_bench.py`. It runs hello, failsafe (creep, then a 300 ms stall:
   the wheels stop at the stall), wdt (creep, then a 1.5 s stall: they stop at the stall, the ESP32 reboots, still
   no twitch), reset (you hold EN 3 s: nothing moves) and power (you unplug and replug the LiPo: nothing moves).
6. robotd's warning: `ROBOT_SPEAKER_VOLUME=30 python3 pi/robotd.py --tag fw248`. When it says "Remote mode. Ready.",
   hold EN 3 s. Within about a second the speaker says "Motor controller not responding, cut power." and robotd
   prints the same; it says it again every 10 s while the ESP32 is silent. Release EN, Ctrl+C robotd. Its
   robotd.log has `esp32_silent` and `latched why=esp32_silent`.

Log: the fw248 run folder (`~/runs/<id>-fw248`) and `pinfix_flashlog_run1.txt` to Claude Code. A FAIL in step 2
(D14 low with EN held) means the cause is something else: stop and send the readings before flashing.
