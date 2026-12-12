#!/usr/bin/env python3
"""Stage 06 bench run, wheels up: the 6a, 6c, 6d and 6e checks in order, stopping at the first failure.

Runs on the bridge (pi/robot/bridge.py) against robot_v21 fw 2.1.3-s06cde or 2.2.0-imu / 2.2.1-imu. Logic and signs only: direction,
counts, cancellation, limits, events, stalls, Tier 0 with a target in front. Accuracy waits for a floor run
(exit_criteria.yaml s06.floor_only; check_s06.py lists those as NOT RUN). One run, one bridge.log:
~/runs/<run_id>/bridge.log, with `NOTE event=check_start id=<id>` / `NOTE event=check_end id=<id>` around
each check and `NOTE event=phase ...` / `NOTE event=answer ...` inside. After each check this script judges
it with check_s06.py (the same code you can rerun on the log later) and stops at the first FAIL.

fw 2.2.0-imu (stage 04): wheels up, the car body does not turn, so the gyro sees no turn and an ST h from it would
not follow TURN. The bench sends IMU OFF at the start (the pose heading from the encoders, as on 2.1.3) and IMU ON
at the end, each with a NOTE event=imu line.

Every move is one step: it prints NEXT (what is about to move) and WATCH (what to look for), waits for Enter,
moves, stops, asks its y/n if it has one, then prints that step's PASS or FAIL before the next prompt. A check
still runs all its steps and the run stops after the first check with a FAIL.

Setup: the car on its stand ON THE FLOOR (not a table), all four wheels clear of the surface. The target for the
ToF checks (6c until, 6d hand_far, hand_near) is a flat object, a book or a box, standing upright and centered in
front of the sensor at its height, on its own: resting on something solid (a box or a stack of books on the
floor), never held. Once it is placed, hands out of the ToF's view. While you place it the ToF center is shown live
with IN RANGE. Right before each move that needs it the range is checked again on two fresh frames; out of range,
the move is skipped (nothing sent), check_s06.py shows its rows as SKIPPED (not FAIL) and the run carries on. After
the move it is read again: if it changed by more than 20 mm the target moved (wheels up, the car cannot), and a
FAIL of that move is shown as SKIPPED, target moved, repeat. (Two 2.2.0 runs on 2026-10-29 failed the creep move
because the target came 80 to 100 mm closer while the wheels spun.)

Checks (about 5 minutes, prompts in capitals):
  6a  fw         HELLO says fw 2.1.3 or later (exit_criteria s06 fw_min)
      signs      VEL forward, backward, pivot clockwise, then faster: measured speed signs (y/n by eye)
      stall      hold the LEFT REAR wheel, then the RIGHT REAR: EVT STALL each time
  6c  drive      DRIVE 300 slow, DRIVE -100 creep: EVT DONE, dist and sign (y/n by eye)
      turn       TURN 90 slow, TURN -90 slow: deg and sign (y/n by eye)
      arc        ARC 400 90 slow: right wheel faster, deg and dist
      until      UNTIL with nothing ahead (why=max), then with the TARGET at about 25 cm (why=tof)
      preempt    TURN cancels DRIVE, STOP and BRAKE cancel DRIVE
      limits     out-of-range arguments are REJ with the right reason; DRIVE in IDLE is REJ mode
  6d  scale      ST t0 at rest, at creep, at fast (nothing in front)
      hand_far   TARGET at about 23 cm: fast VEL is stopped by Tier 0, creep VEL is not
      hand_near  TARGET at about 11 cm (9 to 14, over the 80 mm DOCK threshold): creep stopped (t0 150), backward allowed, pivot stopped, DOCK lets one
                 creep DRIVE through, the next one is stopped, DOCK with slow is REJ dock_needs_creep
  6e  pose       POSE RESET, DRIVE, TURN, POSE SET: ST x / y / h follow
      status     ST cmd and preset during a DRIVE, GRID
      types      every message type the bench can produce, with the stage 06 fields
      link       every command answered, nothing garbled

Usage:
  python3 pi/tools/s06_bench.py                     # the real car, wheels up, E-stop in hand
  python3 pi/tools/s06_bench.py --from 6c           # start at a stage (6a, 6c, 6d, 6e) after fixing something
  python3 pi/tools/s06_bench.py --from 6a_stall     # or at a check; then check_s06.py OLD_RUN NEW_RUN
  python3 pi/tools/test_s06_bench.py                # the whole run against the fake ESP32
"""

import argparse
import select
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_s06  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

POLL_S = 0.1
REST_S = 0.8                    # after a stop: brake hold (300 ms) and the wheels at rest
UNTIL_TARGET = (200, 290)       # 6c_until: the target inside UNTIL's 300 mm, outside creep's Tier 0


class Stop(Exception):
    pass


class Bench:
    def __init__(self, br, ask, criteria, log_path):
        self.br, self.ask_fn, self.cr, self.log_path = br, ask, criteria, log_path
        self.check_id = None

    # ---------------- prompts and notes ----------------
    def ask(self, prompt, key, live=None):
        """key tells test_s06_bench.py what the prompt wants (hand:215, stall:L, yn:...). live: a function
        whose text the console shows, refreshed 4 times a second, while it waits for Enter."""
        if live is not None and self.ask_fn is console_ask:
            return live_input(prompt, live)
        return self.ask_fn(prompt, key)

    def yn(self, prompt, key):
        while True:
            a = self.ask(prompt + " y/n ", f"yn:{key}").strip().lower()
            if a in ("y", "n"):
                self.br.note(event="answer", id=self.check_id, q=key, ok=a)
                return a
            print("  please type y or n")

    def number(self, prompt, key, lo=None, hi=None):
        """A typed number (a tape reading, a voltage), or s to skip it. Logged as NOTE event=measure."""
        while True:
            a = self.ask(prompt + " (number, or s to skip) ", f"num:{key}").strip().lower()
            if a == "s":
                self.br.note(event="measure", id=self.check_id, q=key, value="skip")
                return None
            try:
                v = float(a)
            except ValueError:
                print("  please type a number, or s")
                continue
            if (lo is not None and v < lo) or (hi is not None and v > hi):
                print(f"  {v:g} looks wrong: expected {lo} to {hi}. Type it again, or s to skip")
                continue
            self.br.note(event="measure", id=self.check_id, q=key, value=f"{v:g}")
            return v

    def phase(self, name, **kw):
        self.br.note(event="phase", id=self.check_id, name=name, **kw)

    # ---------------- commands ----------------
    def cmd(self, body, wait_s=1.0):
        c = self.br.send(body)
        self.br.wait_done(c, wait_s)
        return c

    def rest(self):
        t0 = time.monotonic()
        while time.monotonic() - t0 < REST_S:
            self.br.send("STATUS")
            time.sleep(POLL_S)

    def run(self, body, timeout_s, poll=True):
        """Send a motion command and poll STATUS until its EVT (or the timeout). Returns the Command."""
        c = self.br.send(body)
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and c.evt is None and not (c.reply and c.reply["type"] == "REJ"):
            if poll:
                self.br.send("STATUS")
            time.sleep(POLL_S)
        self.br.wait_done(c, 0.5)
        return c

    def tof_center(self):
        t0 = time.monotonic()
        last = self.br.last_tof
        while time.monotonic() - t0 < 0.5:
            cur = self.br.last_tof
            if cur is not None and cur is not last:
                return cur[1]["c"]
            time.sleep(0.03)
        return self.br.last_tof[1]["c"] if self.br.last_tof else None

    def target(self, lo, hi, where, key):
        """Ask for the target (a book or a box) and show the ToF center live until Enter. Each move that needs it
        rechecks the range right before it is sent (step(need=...)), so an out-of-range target skips that move."""
        print(f"  TARGET: stand a flat object (a book or a box) upright {where} in front of the ToF: face square to "
              "the sensor, centered left to right, its middle at the sensor's height. It must stand on its own, "
              "resting on something solid (a box or a stack of books on the floor), never held. Once it is placed, "
              "hands out of the ToF's view, and do not touch it while the wheels spin. Nothing else within 50 cm. "
              "Leave it there until the bench asks you to take it away.")
        self.ask(f"Move it until the readout says IN RANGE ({lo} to {hi} mm), then press Enter ", key,
                 live=lambda: self.readout(lo, hi))
        c = self.tof_center()
        self.br.note(event="target", id=self.check_id, center=c, lo=lo, hi=hi)

    def readout(self, lo, hi):
        t = self.br.last_tof
        c = t[1]["c"] if t else None
        tag = "no ToF" if c is None else "IN RANGE" if lo <= c <= hi else "too close" if c < lo else "too far"
        return f"ToF center {c if c is not None else '-':>5} mm  {tag}"

    def in_range(self, lo, hi):
        """Two fresh ToF frames, both inside lo to hi. Returns (ok, [center 1, center 2])."""
        cs = [self.tof_center(), self.tof_center()]
        return all(c is not None and lo <= c <= hi for c in cs), cs

    # ---------------- checks ----------------
    def check(self, cid, fn):
        self.check_id = cid
        self.printed = {}
        print(f"\n[{cid}] {check_s06.TITLES[cid]}")
        self.br.note(event="check_start", id=cid)
        try:
            fn()
        finally:
            self.br.send("STOP")
            self.rest()
            self.br.note(event="check_end", id=cid)
        time.sleep(0.1)                                  # the log file is line buffered; let the last lines land
        rows = check_s06.judge_check(self.log_path.read_text(errors="replace"), cid, self.cr)
        for r in rows:                                   # whatever no step printed, and any row that changed
            if self.printed.get(r.name) != r.status:
                print("  " + r.line())
        if any(r.status == "FAIL" for r in rows):
            raise Stop(cid)

    def report(self, prefixes):
        """Print the rows this step settles (names starting with one of prefixes), judged on the log so far."""
        prefixes = check_s06.STEP_ROWS.get((self.check_id, prefixes), ()) if isinstance(prefixes, str) else prefixes
        time.sleep(0.1)
        for r in check_s06.judge_partial(self.log_path.read_text(errors="replace"), self.check_id, self.cr):
            if any(r.name.startswith(x) for x in prefixes) and r.name not in self.printed:
                print("  " + r.line())
                self.printed[r.name] = r.status

    def step(self, name, moves, watch, fn, rows=None, question=None, key=None, need=None, after=None, **phase_kw):
        """One move: say what moves and what to watch, wait for Enter, move, stop, ask y/n, print its result.
        after: called once the car is at rest, before the y/n (tape readings on the floor).
        need=(lo, hi): the ToF center must read lo to hi mm on two fresh frames right before the move, or the
        move is skipped (NOTE event=skip; check_s06 shows its rows as SKIPPED, not FAIL). After the move, once the
        wheels are at rest, the center is read again on two fresh frames (NOTE event=target_after). Wheels up the
        car does not move, so a change of more than target_moved_max_mm means the target moved: the checkers show
        a FAIL of that move as SKIPPED, target moved, repeat."""
        print(f"  NEXT: {moves}")
        print(f"  WATCH: {watch}")
        self.ask("Press Enter to start ", key or f"go:{self.check_id}:{name}",
                 live=(lambda: self.readout(*need)) if need else None)
        self.phase(name, **phase_kw)
        if need:
            ok, cs = self.in_range(*need)
            if not ok:
                print(f"  SKIPPED: ToF center {cs[0]} then {cs[1]} mm, need both {need[0]} to {need[1]}. "
                      "Nothing was sent.")
                self.br.note(event="skip", id=self.check_id, name=name, center=cs[1], c1=cs[0], c2=cs[1],
                             lo=need[0], hi=need[1])
                self.report(rows or name)
                return
            print(f"  ToF center {cs[0]} then {cs[1]} mm: in range, moving")
        fn()
        self.br.send("STOP")
        self.rest()
        if need:
            self.target_after(name, cs[1])
        if after:
            after()
        if question:
            self.yn(question[0], question[1])
        self.report(rows or name)

    def target_after(self, name, before):
        after = [self.tof_center(), self.tof_center()]
        self.br.note(event="target_after", id=self.check_id, name=name, before=before, c1=after[0], c2=after[1])
        lim = self.cr["target_moved_max_mm"]
        if before is not None and any(a is not None and abs(a - before) > lim for a in after):
            print(f"  TARGET MOVED: ToF center {before} mm before the move, {after[0]} and {after[1]} mm after (more "
                  f"than {lim} mm). Stand it on its support, hands clear, and repeat this check.")

    def stream(self, body, secs):
        """Send body every 250 ms for secs, polling STATUS (a VEL refreshed the way the local controller will)."""
        t0 = time.monotonic()
        nxt = t0
        while time.monotonic() - t0 < secs:
            if time.monotonic() >= nxt:
                self.br.send(body)
                nxt += 0.25
            self.br.send("STATUS")
            time.sleep(POLL_S)

    # 6a
    def a_fw(self):
        self.cmd("STATUS")

    def a_signs(self):
        self.ask("Car on its stand on the floor, wheels clear, E-stop in hand, nothing within 50 cm in front of the "
                 "ToF? Press Enter ",
                 "clear")
        self.step("fwd", "VEL 275 275: all four wheels FORWARD at slow speed, refreshed for 1.5 s.",
                  "every wheel turns forward, then stops.", lambda: self.stream("VEL 275 275 1000", 1.5),
                  question=("Did all four wheels turn FORWARD?", "fwd_wheels"))
        self.phase("fwd_end")
        self.step("back", "VEL -130 -130: all four wheels BACKWARD at creep for 1 s.",
                  "every wheel turns backward, then stops.", lambda: self.run("VEL -130 -130 1000", 1.6))
        self.phase("back_end")
        self.step("pivot_cw", "VEL 200 -200: pivot clockwise for 1 s.",
                  "left wheels forward, right wheels backward.", lambda: self.run("VEL 200 -200 1000", 1.6),
                  question=("Left front and left rear FORWARD, right front and right rear BACKWARD?", "pivot_wheels"))
        self.phase("pivot_cw_end")
        self.step("med", "VEL 420 420: all four wheels FORWARD at medium speed, refreshed for 1.5 s.",
                  "forward again, clearly faster than the first run.", lambda: self.stream("VEL 420 420 1000", 1.5))
        self.phase("med_end")

    def a_stall(self):
        for side, word in (("L", "LEFT REAR"), ("R", "RIGHT REAR")):
            self.step("stall", f"VEL 130 130: creep power on all four wheels for up to 2 s. HOLD THE {word} WHEEL "
                      "STILL with your hand before you press Enter, and keep holding.",
                      "the motors stop by themselves within about 1 s (EVT STALL).",
                      lambda: self.run("VEL 130 130 2000", 2.5), rows=f"stall:{side}", key=f"stall:{side}",
                      side=side)
            self.phase("stall_end", side=side)
            self.ask("Let go of the wheel. Press Enter ", "stall_off")

    # 6c
    def c_drive(self):
        self.step("fwd", "DRIVE 300 slow: all four wheels forward for 300 mm of wheel travel.",
                  "forward, then the car stops by itself.", lambda: self.run("DRIVE 300 slow", 5),
                  question=("DRIVE 300: all four wheels FORWARD, then stopped by themselves?", "drive_wheels"))
        self.step("back", "DRIVE -100 creep: all four wheels backward for 100 mm.",
                  "backward, then stops by itself.", lambda: self.run("DRIVE -100 creep", 4))

    def c_turn(self):
        self.step("left", "TURN 90 slow: pivot left 90 degrees.",
                  "left wheels backward, right wheels forward, then stop.", lambda: self.run("TURN 90 slow", 5),
                  question=("TURN 90: left wheels BACKWARD, right wheels FORWARD?", "turn_wheels"))
        self.step("right", "TURN -90 slow: pivot right 90 degrees.",
                  "left wheels forward, right wheels backward, then stop.", lambda: self.run("TURN -90 slow", 5))

    def c_arc(self):
        self.step("arc", "ARC 400 90 slow: a left arc, all wheels forward.",
                  "the right wheels turn faster than the left, then stop.", lambda: self.run("ARC 400 90 slow", 8))

    def c_until(self):
        self.ask("Nothing within 50 cm in front of the ToF? Press Enter ", "clear")
        self.step("max", "UNTIL 300 slow 400: forward until the ToF reads 300 mm or 400 mm of travel.",
                  "forward, stops after 400 mm (nothing in front).", lambda: self.run("UNTIL 300 slow 400", 5))
        lo, hi = UNTIL_TARGET
        self.target(lo, hi, "about 25 cm", "hand:250")
        self.step("tof", "UNTIL 300 creep 2000 with the target in range.",
                  "stops almost at once (the target is already inside 300 mm).",
                  lambda: self.run("UNTIL 300 creep 2000", 5), need=(lo, hi))
        self.ask("Take the target away. Press Enter ", "hand_off")

    def c_preempt(self):
        for name, first, second, what in (
                ("turn", "DRIVE 2000 slow", "TURN 30 slow", "forward, then a short pivot left, then stop"),
                ("stop", "DRIVE 2000 med", "STOP", "forward at medium speed, then a stop after half a second"),
                ("brake", "DRIVE 2000 med", "BRAKE", "forward at medium speed, then a hard stop after half a second")):
            def go(first=first, second=second):
                self.br.send(first)
                time.sleep(0.5)
                self.run(second, 4)
                time.sleep(0.2)
            self.step(name, f"{first}, replaced after 0.5 s by {second}.", what + ".", go)

    def c_limits(self):
        for body in check_s06.LIMIT_CASES_BODIES:
            self.cmd(body)
        self.cmd("MODE IDLE")
        self.cmd("DRIVE 100 slow")
        self.br.go_remote()

    # 6d
    def d_scale(self):
        self.ask("Nothing within 50 cm in front of the ToF? Press Enter ", "clear")
        self.phase("rest")
        for _ in range(3):
            self.cmd("STATUS")
        self.step("creep", "VEL 130 130: creep for 1.5 s.", "forward at creep, then stop.",
                  lambda: self.run("VEL 130 130 1500", 2.0))
        self.step("fast", "VEL 555 555: FAST for 1.5 s, the fastest move of the run.", "forward fast, then stop.",
                  lambda: self.run("VEL 555 555 1500", 2.0))

    def d_hand_far(self):
        need = tuple(self.cr["hand_far"])
        self.target(*need, f"about 23 cm ({need[0] // 10} to {need[1] // 10})", f"hand:{sum(need) // 2}")
        self.step("fast", "VEL 555 555: FAST toward the target.", "Tier 0 stops it almost at once.",
                  lambda: self.run("VEL 555 555 2000", 2.5), need=need)
        self.step("creep", "VEL 130 130: creep for 1.5 s, same target.", "it is NOT stopped: runs the full 1.5 s.",
                  lambda: self.run("VEL 130 130 1500", 2.0), need=need)
        self.ask("Take the target away. Press Enter ", "hand_off")

    def d_hand_near(self):
        need = tuple(self.cr["hand_near"])
        self.target(*need, f"about 11 cm ({need[0] // 10} to {need[1] // 10})", f"hand:{sum(need) // 2}")
        for name, body, moves, watch in (
                ("creep", "VEL 130 130 1000", "VEL 130 130: creep toward the target.", "Tier 0 stops it at once."),
                ("back", "VEL -130 -130 800", "VEL -130 -130: creep backward, away from the target.",
                 "it backs for the full 0.8 s (backward is allowed)."),
                ("pivot", "VEL 200 -200 800", "VEL 200 -200: pivot with the target there.",
                 "Tier 0 stops it at once.")):
            self.step(name, moves, watch, lambda body=body: self.run(body, 1.5), need=need)

        def dock():
            self.cmd("DOCK ON")
            self.cmd("STATUS")
            self.run("DRIVE 40 creep", 3)
        self.step("dock", "DOCK ON, then DRIVE 40 creep toward the target.",
                  "it creeps 40 mm (DOCK lets it through).", dock, need=need)
        self.step("after_dock", "DRIVE 40 creep again, without DOCK.", "Tier 0 stops it at once.",
                  lambda: self.run("DRIVE 40 creep", 3), need=need)

        def dock_slow():
            self.cmd("DOCK ON")
            self.cmd("DRIVE 40 slow")
            self.cmd("STATUS")
        self.step("dock_slow", "DOCK ON, then DRIVE 40 slow.", "nothing moves (DOCK needs creep, the DRIVE is REJ).",
                  dock_slow)
        self.ask("Take the target away. Press Enter ", "hand_off")

    # 6e
    def e_pose(self):
        self.cmd("POSE RESET")
        self.phase("reset")
        self.cmd("STATUS")

        def drive():
            self.run("DRIVE 200 slow", 4, poll=False)
            self.cmd("STATUS")
        self.step("drive", "DRIVE 200 slow: forward 200 mm.", "forward, then stop.", drive)

        def turn():
            self.run("TURN 90 slow", 5, poll=False)
            self.cmd("STATUS")
        self.step("turn", "TURN 90 slow: pivot left 90 degrees.", "pivot left, then stop.", turn)
        self.phase("set")
        self.cmd("POSE SET 1000 -500 45")
        self.cmd("STATUS")
        self.phase("done")
        self.cmd("POSE RESET")

    def e_status(self):
        self.ask("Nothing within 50 cm in front of the ToF? Press Enter ", "clear")

        def drive():
            self.br.send("DRIVE 1000 slow")
            time.sleep(0.6)
            self.cmd("STATUS")
        self.step("drive", "DRIVE 1000 slow, stopped after 0.6 s.", "forward, then stop.", drive)
        self.phase("grid")
        self.cmd("GRID")

    def e_types(self):
        self.cmd("STATUS")

    def e_link(self):
        self.cmd("STATUS")

    def steps(self):
        return [("6a", "fw", self.a_fw), ("6a", "signs", self.a_signs), ("6a", "stall", self.a_stall),
                ("6c", "drive", self.c_drive), ("6c", "turn", self.c_turn), ("6c", "arc", self.c_arc),
                ("6c", "until", self.c_until), ("6c", "preempt", self.c_preempt), ("6c", "limits", self.c_limits),
                ("6d", "scale", self.d_scale), ("6d", "hand_far", self.d_hand_far),
                ("6d", "hand_near", self.d_hand_near),
                ("6e", "pose", self.e_pose), ("6e", "status", self.e_status), ("6e", "types", self.e_types),
                ("6e", "link", self.e_link)]


def imu_firmware(fw):
    """fw 2.2.0 and later have the IMU commands (stage 04)."""
    try:
        return tuple(int(x) for x in str(fw).split("-")[0].split(".")[:2]) >= (2, 2)
    except ValueError:
        return False


def console_ask(prompt, key):
    return input(prompt)


def live_input(prompt, live, period_s=0.25):
    """Print prompt, then refresh live() on one line until Enter. Returns the line typed."""
    print(prompt)
    try:
        while True:
            sys.stdout.write("\r  " + live().ljust(40))
            sys.stdout.flush()
            ready, _, _ = select.select([sys.stdin], [], [], period_s)
            if ready:
                return sys.stdin.readline().strip()
    finally:
        sys.stdout.write("\n")


def auto_ask(prompt, key):
    a = "y" if key.startswith("yn:") else ""
    print(prompt + a)
    return a


def main(argv=None, ask=console_ask, runs_dir=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--from", dest="start", choices=("6a", "6c", "6d", "6e", *check_s06.CHECKS), default="6a",
                    help="start at this stage or check, e.g. 6c or 6a_stall (the checker then judges only what ran)")
    ap.add_argument("--only", help="comma-separated checks to run, in this order (instead of --from), e.g. "
                    "6c_turn,6c_arc; the checker lists the others as not run")
    ap.add_argument("--auto-yes", action="store_true", help="Enter and y for every prompt (fake ESP32 only)")
    ap.add_argument("--tag", default="s06")
    args = ap.parse_args(argv)
    only = [c.strip() for c in args.only.split(",") if c.strip()] if args.only else None
    bad = [c for c in only or () if c not in check_s06.CHECKS]
    if bad:
        ap.error(f"--only: unknown check {', '.join(bad)} (checks: {', '.join(check_s06.CHECKS)})")
    if args.auto_yes:
        ask = auto_ask
    cr = check_s06.load_criteria()

    extra = {"tool": "s06_bench", "port": args.port, "args": vars(args)}
    run_id, run_dir = new_run(args.tag, extra, frames=False, **({"runs_dir": runs_dir} if runs_dir else {}))
    log_path = run_dir / "bridge.log"
    print(f"run_id={run_id}  log={log_path}")
    br = Bridge(args.port, log_path, PiClock())
    bench = Bench(br, ask, cr, log_path)
    result = "incomplete"
    imu_fw = False
    try:
        hello = br.go_remote()
        print(f"ESP32: {hello[1]}")
        imu_fw = imu_firmware(br.hello[1].get("fw") if br.hello else None)
        if imu_fw:                                   # wheels up: the gyro sees no turn, so h from the encoders
            br.wait_done(br.send("IMU OFF"), 1.0)
            br.note(event="imu", set="off", why="wheels_up")
            print("IMU OFF for the bench (wheels up: the gyro sees no turn); IMU ON again at the end")
        st = br.send("STATUS")
        br.wait_done(st, 1.0)
        if st.st and (st.st.get("wcal") == 0 or st.st.get("ycal") == 0):   # fw 2.3.0 / 2.3.1: REJ uncalibrated
            which = ("DRIVE, TURN, ARC and UNTIL are" if st.st.get("wcal") == 0 else
                     "TURN and ARC are (no yaw calibration for the set, fw 2.3.1; with IMU OFF, fw 2.4.0 cannot end "
                     "them on the gyro either)")
            print(f"\nWARNING: wheel set {st.st.get('wheels')} is not calibrated: {which} refused (REJ uncalibrated) "
                  "and their checks will FAIL. Run the bench on set A (WHEELS A) or a calibrated set.")
            br.note(event="wheels_uncalibrated", set=st.st.get("wheels"))
        br.note(event="bench_start", start=args.start, **({"only": ",".join(only)} if only else {}))
        print("\nStage 06 bench run, WHEELS UP, E-stop in hand. Stops at the first failure.")
        steps = bench.steps()
        ids = [f"{stage}_{name}" for stage, name, _ in steps]
        by_id = dict(zip(ids, steps))
        if only:
            todo = [(cid, by_id[cid][2]) for cid in only if cid in by_id]
        else:
            first = ids.index(args.start) if args.start in ids else next(k for k, (st, _, _) in enumerate(steps)
                                                                           if st == args.start)
            todo = [(cid, fn) for cid, (_, _, fn) in list(zip(ids, steps))[first:]]
        for cid, fn in todo:
            bench.check(cid, fn)
        br.note(event="bench_end")
        result = "pass"
    except Stop as e:
        print(f"\nSTOPPED at the first failure: {e}")
        br.note(event="bench_abort", id=e)
        result = "fail"
    except BridgeError as e:
        print(f"\nFAILED: {e}")
        result = "error"
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        if imu_fw:
            try:
                br.wait_done(br.send("IMU ON"), 1.0)
                br.note(event="imu", set="on")
            except BridgeError:
                pass
        br.close(stop=True)

    rep = check_s06.analyze(log_path.read_text(errors="replace"), cr)
    print(f"\npython3 pi/tools/check_s06.py {run_id}")
    print(rep.text())
    return 0 if result == "pass" and rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
