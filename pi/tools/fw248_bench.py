#!/usr/bin/env python3
"""fw 2.4.8-pinfix bench check, car on its stand, wheels in the air (docs/fw248_bench_check.md).

After the jumper move (R_IN2 from GPIO 14 to GPIO 33) and the flash. robotd must be down: this script owns the port.
Each step prints SETUP / NEXT / WATCH, waits for Enter, runs, asks its y/n and prints PASS or FAIL:

  hello      HELLO says fw 2.4.8-pinfix and carries rst= and boot=                        (nothing moves)
  failsafe   VEL creep on both sides, then FAILSAFE TEST 300: the loop stalls 300 ms. EVT 0 FAILSAFE stall>=100
             and HELLO mode=IDLE; the wheels stop at the stall, not when the VEL would have ended
  wdt        VEL creep again, then FAILSAFE TEST 1500: the failsafe at 100 ms, the task watchdog reboots at 1 s.
             A boot HELLO with rst=task_wdt and boot one higher; no wheel moves at the reboot
  reset      you press and hold EN for 3 s with the LiPo on: no wheel moves; a boot HELLO after release
  power      you unplug the LiPo and plug it back in: no twitch of the right wheels (the 2.4.7 boot twitch)

One run, one bridge.log: ~/runs/<run_id>-fw248/bridge.log, NOTE event=check_start / check_end / answer lines.
--auto-yes answers Enter and y (the fake ESP32 only: it skips the reset and power steps, which need hands).
"""

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

FW = "2.4.8-pinfix"
VEL_MM_S = 130                  # creep, both sides; wheels in the air
VEL_MS = 3000                   # VEL_MAX_MS: a stop at the stall (1 s in) is plainly not the VEL ending
STALL_AFTER_S = 1.0             # the wheels run this long before the stall
BOOT_WAIT_S = 25.0              # a boot HELLO within this (WiFi takes up to 10 s, the ToF a few)

CARD = """
SETUP CARD (docs/fw248_bench_check.md)
  Room: any; the car on its stand ON THE FLOOR, all four wheels clear of the stand and the floor.
  Nothing within 0.5 m in front of the ToF (Tier 0 would stop the VEL). Hands clear of the wheels.
  Power: LiPo on (ESP32 and motors), Pi on its bank. Your hand on the LiPo plug: pull it if anything runs on.
  Firmware: 2.4.8-pinfix, flashed after the jumper moved (R_IN2 wire on the ESP32 pin D33, nothing on D14).
  robotd down (this script owns /dev/ttyAMA0).

       ToF  ->  0.5 m clear
     +-----------+
     |  car on   |   wheels up, LiPo plug in reach
     |  stand    |
     +-----------+
"""


class Bench:
    def __init__(self, br, auto):
        self.br, self.auto = br, auto
        self.results = []

    def ask(self, text, yn=False):
        if self.auto:
            print(f"{text} [auto: {'y' if yn else 'Enter'}]")
            return True
        while True:
            a = input(f"{text} {'[y/n] ' if yn else '[Enter] '}").strip().lower()
            if not yn:
                return True
            if a in ("y", "n"):
                self.br.note(event="answer", q=text[:40].replace(" ", "_"), a=a)
                return a == "y"

    def step(self, sid, setup, nxt, watch):
        print(f"\n=== {sid}\nSETUP: {setup}\nNEXT: {nxt}\nWATCH: {watch}")
        self.ask("Ready?")
        self.br.note(event="check_start", id=sid)

    def verdict(self, sid, ok, detail):
        self.br.note(event="check_end", id=sid, result="PASS" if ok else "FAIL")
        self.results.append((sid, ok, detail))
        print(f"{'PASS' if ok else 'FAIL'} {sid}: {detail}")

    def hello_after(self, mark, timeout_s, pred=lambda m: True):
        return self.br.wait_for(lambda m: m["type"] == "HELLO" and pred(m), timeout_s, mark)

    def remote(self):
        self.br.go_remote()

    def run_and_stall(self, ms):
        """VEL creep, then FAILSAFE TEST ms after STALL_AFTER_S. Returns (mark, pl/pr before the stall)."""
        self.remote()
        self.br.send(f"VEL {VEL_MM_S} {VEL_MM_S} {VEL_MS}")
        time.sleep(STALL_AFTER_S)
        st = self.br.send("STATUS")
        self.br.wait_done(st, 1.0)
        pwm = (st.st.get("pl"), st.st.get("pr")) if st.st else (None, None)
        mark = self.br.mark()
        self.br.send(f"FAILSAFE TEST {ms}")
        return mark, pwm

    def check_hello(self):
        sid = "hello"
        self.step(sid, "Car on the stand, LiPo on.", "Nothing moves: read the HELLO.", "-")
        h = self.br.hello[1] if self.br.hello else {}
        ok = h.get("fw") == FW and "rst" in h and "boot" in h
        self.verdict(sid, ok, f"fw={h.get('fw')} rst={h.get('rst')} boot={h.get('boot')}")

    def check_failsafe(self):
        sid = "failsafe"
        self.step(sid, "Car on the stand, wheels clear, nothing in front of the ToF.",
                  f"Both sides at creep for {STALL_AFTER_S} s, then the ESP32's loop stalls 300 ms on purpose.",
                  f"The wheels stop at about {STALL_AFTER_S} s, at the stall. Not at {VEL_MS / 1000:.0f} s.")
        mark, pwm = self.run_and_stall(300)
        evt = self.br.wait_for(lambda m: m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "FAILSAFE", 2.0, mark)
        idle = self.hello_after(mark, 2.0, lambda m: m["mode"] == "IDLE")
        seen = self.ask(f"Did the wheels stop at the stall (about {STALL_AFTER_S:.0f} s in, not {VEL_MS / 1000:.0f} s)?", yn=True)
        ok = bool(pwm[0]) and bool(pwm[1]) and evt is not None and evt[2].get("stall", 0) >= 100 and idle and seen
        self.verdict(sid, ok, f"pl/pr before {pwm}, EVT 0 FAILSAFE {evt[1] if evt else 'none'}, "
                              f"HELLO IDLE {'yes' if idle else 'no'}, stopped at the stall: {'y' if seen else 'n'}")

    def check_wdt(self):
        sid = "wdt"
        self.step(sid, "As before.",
                  f"Creep again, then a 1.5 s stall: the failsafe at 0.1 s, then the watchdog reboots the ESP32.",
                  "The wheels stop at the stall and stay still through the reboot (no twitch). "
                  f"A boot HELLO within {BOOT_WAIT_S:.0f} s.")
        boot0 = (self.br.hello[1] if self.br.hello else {}).get("boot", 0)
        mark, pwm = self.run_and_stall(1500)
        boot = self.hello_after(mark, BOOT_WAIT_S, lambda m: m.get("rst") == "task_wdt")
        seen = self.ask("Did the wheels stop at the stall and stay still through the reboot?", yn=True)
        ok = bool(pwm[0]) and boot is not None and boot[2].get("boot", 0) == boot0 + 1 and seen
        self.verdict(sid, ok, f"pl/pr before {pwm}, boot HELLO {boot[1] if boot else 'none'} (was boot={boot0}), "
                              f"still: {'y' if seen else 'n'}")

    def check_hands(self, sid, setup, nxt, watch, question):
        self.step(sid, setup, nxt, watch)
        mark = self.br.mark()
        self.ask("Done (released / plugged back in)?")
        boot = self.hello_after(mark, BOOT_WAIT_S)
        still = self.ask(question, yn=True)
        self.verdict(sid, bool(boot) and still,
                     f"boot HELLO {boot[1] if boot else 'none'}, no wheel moved: {'y' if still else 'n'}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--auto-yes", action="store_true", help="Enter and y everywhere (fake ESP32 only)")
    ap.add_argument("--tag", default="fw248")
    ap.add_argument("--runs-dir", default=None)
    args = ap.parse_args(argv)
    run_id, run_dir = new_run(args.tag, {"tool": "fw248_bench", "port": args.port, "args": vars(args)}, frames=False,
                              **({"runs_dir": args.runs_dir} if args.runs_dir else {}))
    print(f"run_id={run_id}  log={run_dir / 'bridge.log'}")
    print(CARD)
    br = Bridge(args.port, run_dir / "bridge.log", PiClock())
    b = Bench(br, args.auto_yes)
    try:
        br.go_remote()
        b.check_hello()
        b.check_failsafe()
        b.check_wdt()
        if not args.auto_yes:
            print("\nCHANGE: the next two steps need your hands on the car. Wheels still in the air.")
            b.check_hands("reset", "LiPo on, car on the stand, IDLE.", "Press and HOLD the ESP32's EN button 3 s, "
                          "then release.", "No wheel moves while EN is held (2.4.7: the right side ran forward).",
                          "Did every wheel stay still while EN was held?")
            b.check_hands("power", "LiPo on, car on the stand.", "Unplug the LiPo, wait 5 s, plug it back in.",
                          "The right wheels at power-up: no twitch.", "Did every wheel stay still at power-up?")
    except (BridgeError, KeyboardInterrupt) as e:
        print(f"\nStopped: {e or 'Ctrl+C'}")
        b.results.append(("run", False, f"stopped: {e or 'Ctrl+C'}"))
    finally:
        try:
            br.send("STOP", "MODE IDLE")
            time.sleep(0.3)
        except BridgeError:
            pass
        br.close()
    print("\nfw 2.4.8 bench check:")
    for sid, ok, d in b.results:
        print(f"  {'PASS' if ok else 'FAIL'}  {sid}: {d}")
    passed = b.results and all(ok for _, ok, _ in b.results)
    print("ALL PASS" if passed else "NOT ALL PASS", f"(log {run_dir / 'bridge.log'})")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
