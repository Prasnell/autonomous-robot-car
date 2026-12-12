# Issues log

Faults found on the car: what happened, the evidence, the cause, the fix and how it was checked. Newest first.
Open items stay open until their bench or floor check passes.

## 2026-12-06: runaway spin with the ESP32 not running (R_IN2 on GPIO 14). Safety. Open

**What happened.** Twice on fw 2.4.7-cstart (set C, on the floor), the car spun left in place at full power when Prasad
touched the front left wheel, and kept spinning until the ESP32's power was cut.

- Run 20261206-090000-demo: idle in REMOTE after a DRIVE 1000 slow. Last ST at Pi 352322: `cmd=0 vl=0 vr=0 pl=0 pr=0
  il=0 ir=0`, encoders still. The line stream stops after a TOF at Pi 352875 (ESP ms 427656). The camera lost home tag
  10 between Pi 352971 and 353071: the spin began within 0.2 s of the silence. 20.3 s of silence, then the power cut;
  the next line is a fresh boot's garbled byte and HELLO.
- Run 20261206-090200-s06floor (f_tier0): after EVT TIER0 and STOP 80, the car sat while the gap was measured. Last
  ST at Pi 100020: `cmd=0 pl=0 pr=0 il=0 ir=0`; TOF lines go on, steady, to Pi 117432 (ESP ms 997485), then nothing for
  73.6 s: no ACK to STOP 89, STATUS 90 to 97, STOP 98, MODE IDLE 99, and no HELLO.

**Cause.** No firmware path drives the motors without a command, and a frozen ESP32 would hold the last PWM, which
was 0. Full power with no program running means the ESP32 was in reset or early boot, before `motorsBegin()`: then
GPIO 14 (JTAG MTMS, R_IN2) is pulled up and toggled by the boot ROM, the DRV8871's 100k pull-down loses, and the right
driver sees IN1 LOW, IN2 HIGH: the right side forward at 100% (`R_SIDE_INVERTED`), the left coasting. The car turns
left. Cutting the ESP32's power removes the pull-up, which stops it. It stayed in reset or boot, never reaching HELLO,
most likely because the full-power motor on the shared LiPo kept browning it out. The same mechanism made the right
wheels twitch at every ESP32 boot since day one (noted 2026-10-31, parked as harmless).

**Trigger (likely, to confirm).** Static discharge from a hand on the wheel. Set C's metal hubs give a conductive path
from the wheel into the motor; set B's nylon did not. The ESP32's reset reasons (`d` dump, HELLO `rst=` from 2.4.8)
will tell brownout, panic or an external reset apart.

**Set B.** Same pins, same exposure on every firmware since Phase 1; only the trigger is new with set C.

**Fix (fw 2.4.8-pinfix, Pi on the same commit).**
- Hardware: R_IN2 moved from GPIO 14 to GPIO 33 (no pull-up at reset, no boot role). GPIO 14 is now a spare, driven
  LOW first in `setup()`.
- Firmware: the motor pins LOW before anything else in `setup()`; a hardware-timer interrupt on core 0 forces them LOW
  if `loop()` stalls (`FAILSAFE_STALL_MS`, EVT 0 FAILSAFE, IDLE); the task watchdog reboots after `LOOP_WDT_MS`, pins
  LOW first; the reset reason in NVS at boot, HELLO `rst= boot=`; `wrapDeg()` bounded (an infinite heading would have
  hung the loop); `FAILSAFE TEST <ms>` to check it.
- robotd: `esp32_silent` (no line for `ESP32_SILENT_MS` when one was due): latched, and the speaker says "Motor
  controller not responding, cut power.", repeated while it lasts. After any HELLO it stays IDLE (it never sends MODE
  REMOTE by itself after a fault).
- Still to do: a power cut-off for the motors within reach (the ESP32 and the motors share the LiPo), and later a
  hardware watchdog on the motor supply. Tools that use the bridge directly (`s06_floor.py`, ...) do not have the
  esp32_silent warning yet.

**Check.** docs/cheatsheet.md, "fw 2.4.8 bench check": the flash log dump, the jumper move, power-up with no twitch,
`FAILSAFE TEST 300` and `1500` while a wheel turns on the stand, the EN button held with motor power on.
