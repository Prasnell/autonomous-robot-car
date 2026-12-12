#!/usr/bin/env python3
"""Stage 04 IMU bench session: the I2C scan, drift, hand turns, then wheels up: timing and Tier 0. fw 2.2.0-imu or 2.2.1-imu.

The test sheet is docs/s04_imu_test_sheet.md; this prints its setup card first, then before every step a SETUP line
(where the car is, surface, Pi power, props), and a CHANGE banner that waits when the setup changes (table to stand).
Inside a step every action prints NEXT (what is about to happen) and WATCH (what to look at), waits for Enter, and the
step's PASS or FAIL rows follow at once, judged by check_s04.py on the log so far (the same code you can rerun on the
log later). The session stops after the first step with a FAIL.

Runs on the bridge (pi/robot/bridge.py) on /dev/ttyAMA0, so robotd must be stopped (demo_down.sh). One run, one
bridge.log: ~/runs/<run_id>-s04/bridge.log, with `NOTE event=check_start id=<id>` / `check_end` around each step and
`NOTE event=phase ...` inside, as s06_bench.py.

Steps (about 15 minutes, 5 of them standing still):
  table  4_scan    the I2C scan in ST (ToF 0x33, the IMU at 0x6A or 0x6B), imu=ok with the gyro heading in use
         4_drift   IMU ZERO, then the car untouched for 5 minutes: STATUS every second
         4_turns   by hand against a straight edge, each from both front tyres on the edge: 90 left (to the right
                   tyres), 90 right (to the left tyres), 360 left (to the front tyres again). STATUS at 10 Hz while
                   you turn, so the heading can be unwrapped
  stand  4_timing  (the stand on the floor, wheels clear) IMU POLL OFF (no IMU traffic: 2.1.3's I2C bus), 11 s to flush, 30 s of ST; IMU POLL ON, the same
         4_tier0   the target at about 23 cm: VEL fast is stopped, creep is not; at about 11 cm: creep is stopped
At the end (or on Ctrl+C) it sends IMU POLL ON and IMU ON, so the car is left as it booted.

Usage:
  python3 pi/tools/s04_imu.py                      # the real car, robotd stopped
  python3 pi/tools/s04_imu.py --from 4_timing      # resume at a step; then check_s04.py OLD_RUN NEW_RUN
  python3 pi/tools/test_s04_imu.py                 # the whole session against the fake ESP32
"""

import argparse
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_s04  # noqa: E402
import s06_bench  # noqa: E402
from demo2_session import setup_card  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

SHEET = Path(__file__).resolve().parents[2] / "docs" / "s04_imu_test_sheet.md"
POLL_S = 0.1
BANK = "power bank, on the car (the turns carry it round: no cables)"
# Where each step runs (the test sheet's step table): (car, surface, Pi power, props). A change of surface, power
# or props between two steps is a CHANGE banner that waits.
SETUPS = {
    "table": ("on its wheels on the table, both front tyres touching the straight edge", "table", BANK,
              "straight edge taped or clamped to the table"),
    "stand": ("on its stand on the floor (not a table), all four wheels clear of the floor, nothing within 50 cm in "
              "front of the ToF", "floor, car on its stand", BANK,
              "none in front (4b asks for the book or box, standing on its own on something solid, never held)"),
}
STEP_SETUP = {"4_scan": "table", "4_drift": "table", "4_turns": "table", "4_timing": "stand", "4_tier0": "stand"}
TURN_WORDS = {"left90": ("90 degrees LEFT (counter-clockwise from above)", "RIGHT"),
              "right90": ("90 degrees RIGHT (clockwise from above)", "LEFT"),
              "left360": ("a full 360 degrees LEFT (counter-clockwise from above)", "FRONT")}


class ImuBench(s06_bench.Bench):
    """s06_bench's prompts, commands, target placement and steps, judged by check_s04 instead."""

    def __init__(self, br, ask, cr, log_path, drift_minutes=None):
        super().__init__(br, ask, cr, log_path)
        self.drift_minutes = drift_minutes or cr["drift_minutes"]
        self.prev_setup = None

    # ---------------- judging ----------------
    def check(self, cid, fn):
        self.check_id = cid
        self.printed = {}
        print(f"\n[{cid}] {check_s04.TITLES[cid]}")
        self.br.note(event="check_start", id=cid)
        try:
            fn()
        finally:
            self.br.send("STOP")
            self.rest()
            self.br.note(event="check_end", id=cid)
        time.sleep(0.1)                                  # the log file is line buffered; let the last lines land
        rows = check_s04.judge_check(self.log_path.read_text(errors="replace"), cid, self.cr)
        for r in rows:
            if self.printed.get(r.name) != r.status:
                print("  " + r.line())
        if any(r.status == "FAIL" for r in rows):
            raise s06_bench.Stop(cid)

    def report(self, prefixes):
        prefixes = check_s04.STEP_ROWS.get((self.check_id, prefixes), ()) if isinstance(prefixes, str) else prefixes
        time.sleep(0.1)
        for r in check_s04.judge_partial(self.log_path.read_text(errors="replace"), self.check_id, self.cr):
            if any(r.name.startswith(x) for x in prefixes) and r.name not in self.printed:
                print("  " + r.line())
                self.printed[r.name] = r.status

    # ---------------- setup ----------------
    def setup(self, cid, resumed):
        setup = SETUPS[STEP_SETUP[cid]]
        where, surface, power, props = setup
        prev = self.prev_setup
        if resumed or (prev is not None and prev != setup):
            what = ([f"car {where}", f"surface: {surface}", f"Pi power: {power}", f"props: {props}"] if prev is None
                    else [f"{label}: {a} -> {b}" for label, a, b in (("surface", prev[1], surface),
                          ("Pi power", prev[2], power), ("props", prev[3], props)) if a != b] + [f"then the car {where}"])
            print("\n  " + "!" * 70)
            print(f"  CHANGE before {cid}" + (" (resuming here: set up for this step)" if prev is None else ""))
            for w in what:
                print(f"    {w}")
            print("  " + "!" * 70)
            self.br.note(event="change", id=cid, to=STEP_SETUP[cid])
            self.ask("  Press Enter when that is done ", "change")
        self.prev_setup = setup
        print(f"  SETUP: car {where}. Surface: {surface}. Pi power: {power.split(',')[0]}. Props: {props}.")

    # ---------------- helpers ----------------
    def statuses(self, secs, period_s=1.0, progress=None):
        """STATUS every period_s for secs; progress(elapsed s) may print a line now and then."""
        t0 = time.monotonic()
        nxt = t0
        while (el := time.monotonic() - t0) < secs:
            if time.monotonic() >= nxt:
                self.br.send("STATUS")
                if progress:
                    progress(el)
                nxt += period_s
            time.sleep(min(0.05, period_s))

    def last_st(self):
        c = self.br.send("STATUS")
        self.br.wait_done(c, 1.0)
        return c.st

    def poll_during(self, fn, period_s=POLL_S):
        """Run fn (a prompt) while a thread sends STATUS every period_s, so a hand turn is sampled at 10 Hz."""
        stop = threading.Event()

        def loop():
            while not stop.is_set():
                try:
                    self.br.send("STATUS")
                except BridgeError:
                    return
                stop.wait(period_s)
        th = threading.Thread(target=loop, daemon=True)
        th.start()
        try:
            return fn()
        finally:
            stop.set()
            th.join(1.0)

    # ---------------- steps ----------------
    def s_scan(self):
        print("  NEXT: STATUS until the IMU reports ok (its boot bias needs the car still for 2.5 s).")
        print("  WATCH: nothing moves. Do not touch the car.")
        self.ask("Press Enter to start ", "go:4_scan")
        self.phase("scan")
        st, end = None, time.monotonic() + self.cr["imu_ok_wait_s"]
        while time.monotonic() < end:
            st = self.last_st()
            if st and st.get("imu") == "ok":
                break
            time.sleep(0.5)
        if st:
            print(f"  I2C scan: {st.get('i2c')}. IMU {st.get('imu')}, heading source {st.get('hs')}, bias "
                  f"{st.get('gb')} deg/s")
            found = [a for a in self.cr["imu_addrs"] if a in check_s04.addrs(st)]
            if found:
                print(f"  The IMU answers at {found[0]}: put that in CLAUDE.md's hardware section.")

    def s_drift(self):
        mins = self.drift_minutes
        print(f"  NEXT: IMU ZERO, then {mins:g} minutes of STATUS once a second. Nothing moves.")
        print("  WATCH: nobody touches the car or the table (no leaning on it, no typing on a laptop on it).")
        self.ask("Hands off the car and the table, then press Enter ", "go:4_drift")
        self.cmd("IMU ZERO")
        self.phase("drift")

        def progress(el):
            if int(el) % 30 == 0 and int(el) > 0 and self.br.last_st:
                m = self.br.last_st[1]
                print(f"  {int(el) // 60}:{int(el) % 60:02d}  gyro heading {m.get('hg')} deg, encoders {m.get('he')}, "
                      f"bias {m.get('gb')} deg/s")
        self.statuses(mins * 60 + 1.0, 1.0, progress)
        self.last_st()
        self.phase("drift_end")
        self.report(["4 drift"])

    def s_turns(self):
        still = self.cr["turn_still_s"]
        for name, (words, end_tyres) in TURN_WORDS.items():
            self.phase("before", turn=name)
            print(f"  NEXT: turn {name}: put the car down with both FRONT tyres touching the straight edge, let go.")
            print("  WATCH: both front tyres touch the edge along their whole width, nothing else holds the car.")
            self.ask("Press Enter when it sits there on its own ", f"place:{name}")
            time.sleep(still)
            for _ in range(3):
                self.last_st()
            self.phase("turning", turn=name)
            print(f"  NEXT: turn the car by hand {words}, smoothly (a quarter turn a second or slower), until both "
                  f"{end_tyres} tyres touch the edge. Let go.")
            print("  WATCH: the tyres touch the edge along their whole width; the car is not held.")
            deg = {"left90": 90, "right90": -90, "left360": 360}[name]
            self.poll_during(lambda: self.ask("Press Enter when it sits there on its own ", f"turn:{deg}"))
            self.phase("after", turn=name)
            time.sleep(still)
            for _ in range(3):
                self.last_st()
            self.report(name)

    def s_timing(self):
        flush, win = self.cr["timing_flush_s"], self.cr["timing_window_s"]
        print(f"  NEXT: IMU POLL OFF (the I2C bus as on 2.1.3), {flush} s to flush, {win} s of timing; then IMU POLL "
              f"ON, the same. About {2 * (flush + win) // 60 + 1} minutes, nothing moves.")
        print("  WATCH: nothing in front of the ToF within 50 cm; nobody near the car.")
        self.ask("Press Enter to start ", "go:4_timing")
        for state in ("off", "on"):
            self.cmd(f"IMU POLL {state.upper()}")
            self.phase(f"flush_{state}")
            self.statuses(flush)
            self.phase(state)
            self.statuses(win)
            self.last_st()
        self.phase("timing_end")

    def s_tier0(self):
        lo, hi = self.cr["hand_far"]
        self.target(lo, hi, f"about 23 cm ({lo // 10} to {hi // 10})", f"hand:{(lo + hi) // 2}")
        self.step("fast", "VEL 555 555: FAST toward the target.", "Tier 0 stops it almost at once.",
                  lambda: self.run("VEL 555 555 2000", 2.5), need=(lo, hi))
        self.step("creep", "VEL 130 130: creep for 1.5 s, same target.", "it is NOT stopped: runs the full 1.5 s.",
                  lambda: self.run("VEL 130 130 1500", 2.0), need=(lo, hi))
        lo, hi = self.cr["hand_near"]
        self.target(lo, hi, f"about 11 cm ({lo // 10} to {hi // 10})", f"hand:{(lo + hi) // 2}")
        self.step("near", "VEL 130 130: creep toward the target.", "Tier 0 stops it at once (t0 150).",
                  lambda: self.run("VEL 130 130 1000", 1.5), need=(lo, hi))
        self.ask("Take the target away. Press Enter ", "hand_off")

    def steps(self):
        return [("4_scan", self.s_scan), ("4_drift", self.s_drift), ("4_turns", self.s_turns),
                ("4_timing", self.s_timing), ("4_tier0", self.s_tier0)]


def main(argv=None, ask=s06_bench.console_ask, runs_dir=None, cr=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--from", dest="start", choices=check_s04.CHECKS, default="4_scan",
                    help="start at this step (the checker then judges only what ran)")
    ap.add_argument("--drift-minutes", type=float, help="tests only: shorter than exit_criteria.yaml's")
    ap.add_argument("--auto-yes", action="store_true", help="Enter and y for every prompt (fake ESP32 only)")
    ap.add_argument("--tag", default="s04")
    args = ap.parse_args(argv)
    if args.auto_yes:
        ask = s06_bench.auto_ask
    cr = cr or check_s04.load_criteria()

    print(setup_card(SHEET))
    extra = {"tool": "s04_imu", "port": args.port, "args": vars(args)}
    run_id, run_dir = new_run(args.tag, extra, frames=False, **({"runs_dir": runs_dir} if runs_dir else {}))
    log_path = run_dir / "bridge.log"
    print(f"\nrun_id={run_id}  log={log_path}")
    br = Bridge(args.port, log_path, PiClock())
    bench = ImuBench(br, ask, cr, log_path, args.drift_minutes)
    result = "incomplete"
    try:
        br.go_remote()
        print(f"ESP32: {br.hello[1] if br.hello else '?'}")
        br.note(event="bench_start", start=args.start)
        steps = bench.steps()
        ids = [cid for cid, _ in steps]
        for k, (cid, fn) in enumerate(steps[ids.index(args.start):]):
            print(f"\n=== {cid}")
            bench.setup(cid, resumed=k == 0 and args.start != ids[0])
            bench.check(cid, fn)
        br.note(event="bench_end")
        result = "pass"
    except s06_bench.Stop as e:
        print(f"\nSTOPPED at the first failure: {e}")
        br.note(event="bench_abort", id=e)
        result = "fail"
    except BridgeError as e:
        print(f"\nFAILED: {e}")
        result = "error"
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        try:                                         # leave the IMU as it booted
            for body in ("IMU POLL ON", "IMU ON"):
                br.wait_done(br.send(body), 1.0)
        except BridgeError:
            pass
        br.close(stop=True)

    rep = check_s04.analyze(log_path.read_text(errors="replace"), cr)
    print(f"\npython3 pi/tools/check_s04.py {run_id}")
    print(rep.text())
    if args.start != check_s04.CHECKS[0]:
        print(f"Started at {args.start}: the steps before it are NOT RUN in this run. Judge both runs together with\n"
              f"  python3 pi/tools/check_s04.py <the earlier run> {run_id}")
    return 0 if result == "pass" and rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
