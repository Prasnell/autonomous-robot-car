#!/usr/bin/env python3
"""Wheel trial: one guided floor session per wheel set, then the two runs side by side (fw 2.3.1-wheels or 2.4.0-gyro).

The test sheet is docs/wheel_trial_test_sheet.md; this prints its setup card first, then before every step a SETUP
line, and inside a step NEXT (what will move) and WATCH (what to look at), Enter to go, and that step's rows at once,
judged by check_trial.py on the log so far (the same code you can rerun later). After each step it asks for one line
of notes (what you saw; Enter skips), logged as NOTE event=observation. Hardwood, about 2.5 x 1 m clear, a
light-coloured empty cardboard box as the target, one start mark. VEL, the gyro and the ToF only: never DRIVE or
TURN (an uncalibrated set refuses them, and the trial is what calibrates it).

Roles (2026-10-30): set B is the chosen set, set A the baseline and backup. 2026-12-04: set C (REV DUO 90 mm, omni
fronts, fw 2.4.5-wheelc) is fitted and runs as a chosen set (the same gate, save prompts default to y); B the fallback. --set A runs the same steps, judges only
whether the data are valid, and its save prompts default to n (Enter keeps set A's values). --set B has one hard gate,
the creep spin reaching 360 with no STALL; its save prompts default to y.

Steps (about 13 minutes per set):
  t1_scale     from the start mark, creep toward the box face until the ToF reads about 0.6 m. Ticks/mm from the ToF
               change (reference only: the ToF reads 5% to 8% short, docs/tof_far_range.md) and, if you type the
               optional tape readings before and after, by tape; only the tape value is offered (WHEELS CAL).
  t2_spin      where t1 ended: VEL with opposite wheel speeds until the gyro says 360, at creep (left), then slow
               (right). STALL EVTs, stuck time, time to 360, encoder ticks per degree against the gyro, the slip.
               Offers to save the slow spin's ticks per degree as the yaw calibration (WHEELS YAW) when both spins are clean and it is
               inside the range the firmware accepts (tpd_range_frac, from measured values).
  t3_straight  from the start mark: VEL slow for about 1.2 m on the encoders, the gyro heading change, the per-wheel
               speed ripple. Asks for the tape from the front tyres to the target face before and after: ticks/mm by
               tape, with an allowance for the curve, offered for saving (WHEELS CAL)
  t4_brake     from the start mark: VEL slow toward the box until Tier 0 stops it, then (after a warning) med. The
               gap at the tyres is the ToF at rest less the set's setback (50 mm; set C 57); also the encoder distance after the
               trigger. For safety med is not run if slow stopped closer than 50 mm or without Tier 0.
Never stops early except for that: every step's numbers are wanted for the comparison.

Runs on the bridge on /dev/ttyAMA0, so robotd must be stopped (demo_down.sh). One run per set:
~/runs/<run_id>-trialA/bridge.log, or -trialB. If the ESP32's wheel set (ST wheels=) is not --set, it asks whether
those wheels are on the car and sends WHEELS <set>.

Usage:
  python3 pi/tools/wheel_trial.py --set A          # the real car, set A on it
  python3 pi/tools/wheel_trial.py --set B          # after the swap (sends WHEELS B if the ESP32 is still on A)
  python3 pi/tools/wheel_trial.py --set C          # set C's floor calibration (fw 2.4.5-wheelc; WHEELS C if needed)
  python3 pi/tools/wheel_trial.py --set B --from t3_straight   # resume at a step
  python3 pi/tools/wheel_trial.py --set B --only t3_straight   # that step alone (the calibration day's "after" drift)
  python3 pi/tools/wheel_trial.py --compare        # newest trialA and trialB side by side (check_trial.py), and
                                                   # the same as markdown in docs/wheel_decision.md
  python3 pi/tools/test_wheel_trial.py             # both sets against the fake ESP32
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_trial  # noqa: E402
import s06_bench  # noqa: E402
from demo2_session import setup_card  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

SHEET = Path(__file__).resolve().parents[2] / "docs" / "wheel_trial_test_sheet.md"
DECISION = Path(__file__).resolve().parents[2] / "docs" / "wheel_decision.md"
POLL_S = 0.1                   # STATUS while moving: ST at 10 Hz (headings, encoder counts)
REFRESH_S = 0.25               # a streamed VEL is sent again this often, each for VEL_MS (the local controller's way)
VEL_MS = 600
SPEED = {"creep": 130, "slow": 275, "med": 420}
SETUP = ("on the floor at the start mark, square to the box face", "hardwood",
         "power bank, on the car (no cables)", "the empty cardboard box, its face square to the car")


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


class Trial(s06_bench.Bench):
    def __init__(self, br, ask, cr, log_path, wheel_set):
        super().__init__(br, ask, cr, log_path)
        self.wheel_set = wheel_set
        self.role = check_trial.ROLES[wheel_set]
        self.save_default = "n" if self.role == "baseline" else "y"
        self.printed = {}

    def yn(self, prompt, key, default=None):
        """y or n; with a default, Enter takes it (shown in capitals)."""
        if default is None:
            return super().yn(prompt, key)
        while True:
            a = self.ask(prompt + (" Y/n " if default == "y" else " y/N "), f"yn:{key}").strip().lower() or default
            if a in ("y", "n"):
                self.br.note(event="answer", id=self.check_id, q=key, ok=a)
                return a
            print("  please type y or n, or Enter for " + default)

    def observe(self, cid):
        """One line of free text after a step, Enter skips. Logged as NOTE event=observation (text last)."""
        text = " ".join(self.ask("  NOTES: anything you saw in this step, one line (Enter skips): ",
                                 f"note:{cid}").split())
        if text:
            self.br.note(event="observation", id=cid, text=text)

    # ---------------- judging ----------------
    def check(self, cid, fn):
        self.check_id = cid
        self.printed = {}
        print(f"\n[{cid}] {check_trial.TITLES[cid]}")
        self.br.note(event="check_start", id=cid)
        try:
            fn()
        finally:
            self.br.send("STOP")
            self.br.note(event="check_end", id=cid)
        time.sleep(0.1)
        rows = check_trial.judge_check(self.log_path.read_text(errors="replace"), cid, self.cr)
        for r in rows:
            if self.printed.get(r.name) != r.status:
                print("  " + r.line())
        self.observe(cid)

    def report(self, key):
        time.sleep(0.1)
        prefixes = check_trial.STEP_ROWS.get((self.check_id, key), ())
        for r in check_trial.judge_partial(self.log_path.read_text(errors="replace"), self.check_id, self.cr):
            if any(r.name.startswith(x) for x in prefixes) and r.name not in self.printed:
                print("  " + r.line())
                self.printed[r.name] = r.status

    # ---------------- moving and reading ----------------
    def st(self):
        c = self.br.send("STATUS")
        self.br.wait_done(c, 1.0)
        return c.st

    def settle(self):
        """After a stop: STATUS at 10 Hz for rest_s (brake hold, coast)."""
        end = time.monotonic() + self.cr["rest_s"]
        while time.monotonic() < end:
            self.br.send("STATUS")
            time.sleep(POLL_S)

    def rest_read(self, name, **kw):
        """A rest phase: rest_lines TOF lines and a final ST, then a hold note so whatever comes next (a prompt, the
        car being carried) is outside it. Returns the TOF center median."""
        self.phase(name, **kw)
        time.sleep(self.cr["rest_lines"] * 0.1 + 0.05)
        st = self.st()
        self.phase("hold")
        r = check_trial.rest(check_trial.s05.parse_log(self.log_path.read_text(errors="replace")), self.check_id,
                             (0, 10 ** 9), name, **kw)
        return (r or {}).get("median"), st

    def travel_mm(self, st0):
        st = self.br.last_st[1] if self.br.last_st else None
        if not st or "el" not in st or not st0:
            return 0.0
        return ((st["el"] - st0["el"]) + (st["er"] - st0["er"])) / 2 / st0["tpm"]

    def stream(self, body, until, max_s, stop_kinds=("TIER0", "STALL", "TIMEOUT")):
        """Send body every REFRESH_S and STATUS every POLL_S until until() is true, a sent VEL ends with one of
        stop_kinds or is refused, or max_s. Returns why it ended."""
        sent, t0, nxt = [], time.monotonic(), 0.0
        while True:
            el = time.monotonic() - t0
            if el >= nxt:
                sent.append(self.br.send(body))
                nxt += REFRESH_S
            self.br.send("STATUS")
            for c in sent:
                if c.reply and c.reply["type"] == "REJ":
                    return f"REJ {c.reply['reason']}"
                if c.evt and c.evt["kind"] in stop_kinds:
                    return c.evt["kind"]
            if until():
                return "done"
            if el >= max_s:
                return "time"
            time.sleep(POLL_S)

    def tof(self):
        return self.br.last_tof[1]["c"] if self.br.last_tof else None

    def readout_far(self):
        lo, hi = self.cr["start_tof"]
        c = self.tof()
        tag = "no ToF" if c is None else "IN RANGE" if lo <= c <= hi else "too close" if c < lo else "too far"
        return f"ToF center {c if c is not None else '-':>5} mm  {tag}"

    def place(self, what):
        """The car at the start mark: SETUP line, live ToF readout, Enter."""
        lo, hi = self.cr["start_tof"]
        print(f"  SETUP: {what}: front tyres on the start mark, about 1.55 m from the box face, square to it, the box "
              f"centred ahead. Hands clear. The readout should say IN RANGE ({lo} to {hi} mm at the ToF).")
        self.ask("Press Enter when the car is placed ", "place:start", live=self.readout_far)

    def go(self, moves, watch, key):
        print(f"  NEXT: {moves}")
        print(f"  WATCH: {watch}")
        self.ask("Press Enter to start ", key)

    # ---------------- steps ----------------
    def t1_scale(self):
        cr = self.cr
        self.place("carry the car to the start mark")
        self.number("Optional: tape from the FRONT TYRES to the box face now, mm", "tape_before", 1000, 2200)
        self.go("VEL 130 130 (creep), refreshed, straight toward the box until the ToF reads about 0.6 m.",
                "the car creeps straight and stops by itself about 0.55 m from the box. Do not touch the box.",
                "go:t1_scale:scale")
        c0, st0 = self.rest_read("scale_start")
        lo, hi = cr["start_tof"]
        if c0 is None or not lo <= c0 <= hi:
            print(f"  ToF at rest {c0} mm, need {lo} to {hi}: not moving. Place the car again and rerun "
                  f"--from t1_scale.")
            return
        self.phase("scale")
        why = self.stream("VEL 130 130 %d" % VEL_MS, lambda: (self.tof() or 9999) <= cr["scale_stop_tof_mm"]
                          or self.travel_mm(st0) >= cr["scale_max_mm"], 20)
        self.br.send("STOP")
        self.br.note(event="stop", id=self.check_id, why=why)
        self.settle()
        self.rest_read("scale_rest")
        self.number("Optional: tape from the FRONT TYRES to the box face now, mm", "tape_after", 300, 1200)
        self.report("scale")
        m = self.metrics()
        if m.get("tpm_tape") is None:
            print("  No tape readings: the ToF's ticks/mm is not offered (it reads short, docs/tof_far_range.md). "
                  "Step 3 measures ticks/mm by tape.")
        else:
            self.offer("tpm", m.get("tpm_tape") if m.get("tpm_tape_ok") else None)

    def metrics(self):
        m = {}
        check_trial.judge_partial(self.log_path.read_text(errors="replace"), self.check_id, self.cr, m)
        return m

    def offer(self, what, value):
        """Offer to save a measured value for the set: tpm (WHEELS CAL) or tpd (WHEELS YAW). Set A's prompts default
        to n (the baseline keeps its values unless you say so), set B's to y."""
        verb, event, unit, key = {"tpm": ("CAL", "wheels_cal", "ticks/mm", "save"),
                                  "tpd": ("YAW", "wheels_yaw", "ticks/deg", "save_yaw")}[what]
        if value is None:
            print(f"  No usable {unit} to save (see the rows above). Nothing saved.")
            return
        body = f"WHEELS {verb} {self.wheel_set} {value:.3f}"
        keep = " Enter keeps the saved value (baseline)." if self.save_default == "n" else ""
        if self.yn(f"Save {value:.3f} {unit} for wheel set {self.wheel_set} ({body})?{keep}", key,
                   self.save_default) != "y":
            self.br.note(event=event, id=self.check_id, set=self.wheel_set, **{what: f"{value:.3f}"}, result="declined")
            return
        c = self.br.send(body)
        self.br.wait_done(c, 1.0)
        res = "ACK" if c.reply and c.reply["type"] == "ACK" else f"REJ_{c.reply['reason']}" if c.reply else "no_reply"
        st = self.st()
        self.br.note(event=event, id=self.check_id, set=self.wheel_set, **{what: f"{value:.3f}"}, result=res)
        print(f"  {body}: {res}; ST now wheels={st and st.get('wheels')} tpm={st and st.get('tpm')} "
              f"wcal={st and st.get('wcal')} tpd={st and st.get('tpd')} ycal={st and st.get('ycal')}")

    def t2_spin(self):
        self.ask("SETUP: the car stays where step 1 left it. Nothing within 40 cm of it. Press Enter ", "place:spin")
        for speed, way in check_trial.SPINS:
            v = SPEED[speed]
            body = f"VEL {-v} {v} {VEL_MS}" if way == "left" else f"VEL {v} {-v} {VEL_MS}"
            self.go(f"{body}: spin in place to the {way.upper()} at {speed}, refreshed, until the gyro says 360.",
                    "one full turn on the spot; it stops by itself (at most %d s). Note any wheel that stops or hops."
                    % self.cr["spin_timeout_s"], f"go:t2_spin:{speed}")
            st = self.st()
            if not st or st.get("imu") != "ok":
                print(f"  WARNING: imu={st and st.get('imu')}: the gyro is not ready, so the turn cannot be measured.")
            turned = {"deg": 0.0, "ms": st["ms"] if st else None, "hg": st.get("hg") if st else None}

            def full():
                s = self.br.last_st[1] if self.br.last_st else None
                if s and turned["hg"] is not None and s["ms"] != turned["ms"] and "hg" in s:
                    turned["deg"] += wrap(s["hg"] - turned["hg"])
                    turned["hg"], turned["ms"] = s["hg"], s["ms"]
                return abs(turned["deg"]) >= 360

            self.phase("spin", speed=speed, dir=way)
            why = self.stream(body, full, self.cr["spin_timeout_s"], stop_kinds=("TIER0", "TIMEOUT"))
            self.br.send("STOP")
            self.br.note(event="stop", id=self.check_id, why=why, speed=speed)
            self.phase("spin_rest", speed=speed)
            self.settle()
            self.st()
            self.phase("hold")
            self.report(speed)
        m = self.metrics()
        self.offer("tpd", m.get("tpd_offer") if m.get("tpd_ok") else None)

    def t3_straight(self):
        cr = self.cr
        self.place("carry the car back to the start mark")
        self.number("Tape from the FRONT TYRES (the middle between them) to the target face (box or wall), square to "
                    "it, now, mm", "tape_before", 1000, 2200)
        self.go(f"VEL 275 275 (slow), refreshed, straight toward the box for about {cr['straight_mm'] / 1000:.1f} m on "
                "the encoders.", "it runs straight and stops by itself well short of the box. Do not touch the car "
                "afterwards until the tape reading.", "go:t3_straight:straight")
        c0, st0 = self.rest_read("straight_start")
        self.phase("straight")
        why = self.stream("VEL 275 275 %d" % VEL_MS, lambda: self.travel_mm(st0) >= cr["straight_mm"]
                          or (self.tof() or 9999) <= cr["straight_stop_tof_mm"], 10)
        self.br.send("STOP")
        self.br.note(event="stop", id=self.check_id, why=why)
        self.settle()
        self.rest_read("straight_rest")
        self.number("Tape from the FRONT TYRES (the middle between them) to the same face, square to it, now, mm",
                    "tape_after", 100, 1500)
        self.report("straight")
        m = self.metrics()
        if m.get("tpm_tape3") is None:
            print("  No tape readings: no ticks/mm by tape to save.")
        else:
            self.offer("tpm", m.get("tpm_tape3") if m.get("tpm_tape3_ok") else None)

    def t4_brake(self):
        cr = self.cr
        for speed in check_trial.BRAKES:
            v = SPEED[speed]
            self.place("carry the car back to the start mark")
            if speed == "med":
                b = self.metrics().get("brake_slow") or {}
                if not b.get("stopped") or b.get("gap", 0) < cr["brake_gap_min_mm"]:
                    print(f"  MED NOT RUN, for safety: the slow run stopped closer than {cr['brake_gap_min_mm']} mm "
                          "or without Tier 0 (row above).")
                    self.br.note(event="skip", id=self.check_id, name="med", why="slow_short")
                    return
                print("  !! MED: 420 mm/s straight at the box. Tier 0 should stop it short; if not, the empty "
                      "cardboard box takes the touch. E-stop in hand, nobody in front of the box.")
            self.go(f"VEL {v} {v} ({speed}), refreshed, straight at the box until Tier 0 stops it.",
                    "it stops by itself short of the box (EVT TIER0). Hit the E-stop if it touches anything else.",
                    f"go:t4_brake:{speed}")
            c0, st0 = self.rest_read("brake_start", speed=speed)
            self.phase("brake", speed=speed)
            why = self.stream(f"VEL {v} {v} {VEL_MS}", lambda: self.travel_mm(st0) >= cr["brake_max_mm"],
                              cr["brake_timeout_s"])
            self.br.send("STOP")
            self.br.note(event="stop", id=self.check_id, why=why, speed=speed)
            self.settle()
            self.rest_read("brake_rest", speed=speed)
            self.report(speed)

    def steps(self):
        return [(cid, getattr(self, cid)) for cid in check_trial.CHECKS]


def ensure_set(br, bench, want):
    """The ESP32's wheel set must be the one on the car. Returns False to stop."""
    st = bench.st()
    have = st.get("wheels") if st else None
    if have is None or "tpd" not in st:
        print("ESP32 sends no wheels= or tpd= in ST: firmware older than 2.3.1. Flash 2.4.0-gyro first.")
        return False
    if have != want:
        if bench.yn(f"The ESP32 says wheel set {have}. Are set {want}'s wheels on the car now (y sends WHEELS {want})?",
                    "set") != "y":
            print(f"Not changed. Put set {want} on, or run with --set {have}.")
            return False
        c = br.send(f"WHEELS {want}")
        br.wait_done(c, 1.0)
        st = bench.st()
        print(f"WHEELS {want}: {c.reply and c.reply['type']}; ST wheels={st and st.get('wheels')}")
        if want == "C" and c.reply and c.reply["type"] == "REJ":
            print("This firmware has no set C: flash 2.4.5-wheelc first (docs/cheatsheet.md).")
        if not st or st.get("wheels") != want:
            return False
    print(f"Wheel set {want} ({check_trial.ROLES[want]}): {st.get('tpm')} ticks/mm, "
          f"{'calibrated' if st.get('wcal') else 'UNCALIBRATED (fine for the trial: VEL only)'}; {st.get('tpd')} "
          f"ticks/deg, {'yaw calibrated' if st.get('ycal') else 'NO YAW CALIBRATION (the spin step measures it)'}")
    br.note(event="wheels", set=want, tpm=st.get("tpm"), wcal=st.get("wcal"), tpd=st.get("tpd"), ycal=st.get("ycal"))
    return True


def main(argv=None, ask=s06_bench.console_ask, runs_dir=None, cr=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--set", choices=tuple(check_trial.ROLES), help="the wheel set on the car")
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--from", dest="start", choices=check_trial.CHECKS, default=check_trial.CHECKS[0])
    ap.add_argument("--only", choices=check_trial.CHECKS, help="run just this step (the calibration day's straight "
                    "run: --only t3_straight)")
    ap.add_argument("--compare", nargs="*", metavar="RUN", help="print runs side by side (default: newest A and B) "
                    "and write them as markdown")
    ap.add_argument("--md", default=str(DECISION), help="--compare writes here (default docs/wheel_decision.md)")
    args = ap.parse_args(argv)
    if args.compare is not None:
        return check_trial.main(args.compare + ["--md", args.md])
    if not args.set:
        ap.error("--set A, B or C (or --compare)")
    cr = cr or check_trial.load_criteria()

    print(setup_card(SHEET))
    extra = {"tool": "wheel_trial", "port": args.port, "args": vars(args)}
    run_id, run_dir = new_run(f"trial{args.set}", extra, frames=False, **({"runs_dir": runs_dir} if runs_dir else {}))
    log_path = run_dir / "bridge.log"
    print(f"\nrun_id={run_id}  log={log_path}")
    br = Bridge(args.port, log_path, PiClock())
    bench = Trial(br, ask, cr, log_path, args.set)
    ok = False
    try:
        br.go_remote()
        print(f"ESP32: {br.hello[1] if br.hello else '?'}")
        if ensure_set(br, bench, args.set):
            br.wait_done(br.send("IMU ON"), 1.0)          # the gyro measures the turns (s06_bench leaves it ON too)
            print(f"  SETUP: car {SETUP[0]}. Surface: {SETUP[1]}. Pi power: {SETUP[2]}. Props: {SETUP[3]}.")
            br.note(event="bench_start", start=args.start, set=args.set)
            steps = bench.steps()
            ids = [cid for cid, _ in steps]
            for cid, fn in ([s for s in steps if s[0] == args.only] if args.only else steps[ids.index(args.start):]):
                print(f"\n=== {cid}")
                bench.check(cid, fn)
            br.note(event="bench_end")
            ok = True
    except BridgeError as e:
        print(f"\nFAILED: {e}")
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        br.close(stop=True)

    rep = check_trial.analyze(log_path.read_text(errors="replace"), cr)
    print(f"\npython3 pi/tools/check_trial.py {run_id}")
    print(rep.text())
    if args.set == "A":
        print("Next: LiPo off, swap to set B, measure B's diameter (foam in) into pi/config/wheels.yaml, then "
              "python3 pi/tools/wheel_trial.py --set B")
    elif args.set == "C":
        print("Against set B: python3 pi/tools/check_trial.py <newest trialB run> " + run_id
              + "  (WHEELS B switches back; set B's saved values are untouched)")
    else:
        print("Then: python3 pi/tools/wheel_trial.py --compare  (newest trialA and trialB, writes "
              "docs/wheel_decision.md)")
    return 0 if ok and rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
