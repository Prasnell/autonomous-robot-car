#!/usr/bin/env python3
"""Stage 06 floor session: one evening on hardwood, Pi on the power bank, E-stop in hand.

Same style as s06_bench.py: before each move it prints NEXT (what moves) and WATCH (what to look for or measure),
waits for Enter, moves, asks for the tape readings it needs, and prints that move's PASS or FAIL at once.
check_s06.py judges the floor rows from the log (exit_criteria.yaml s06.floor_only). One run, one bridge.log:
~/runs/<run_id>-s06floor/bridge.log. A typed reading can be skipped with s; its row is then SKIPPED.

Checks, in order (about 1 h 50 min including setting up; times per check below):
  f_power      vcgencmd get_throttled and the Pi's 5 V input, battery voltage you type in          3 min
  f_setup      car measurements, each shown as saved (Enter accepts it): point spacings, sizes, ToF  2 min
  f_grids      GRID: 3 on open floor, then a box, a shoe and a fruit at 10, 20, 30 and 50 cm      20 min
  f_speed      VEL held 2 s at creep, slow, med and fast: measured speed per side                  6 min
  f_drive      DRIVE 1000 slow twice: distance and heading by tape                                10 min
  f_turn       TURN 90, -90 and 180 slow: angle against line A                                   10 min
  f_arc        ARC 500 -90 slow: angle against line A                                              4 min
  f_until      UNTIL 300 slow toward a box from about 1 m: ToF at rest, front-most gap by tape    4 min
  f_tier0      VEL toward a box at creep and slow: Tier 0 stop gap by tape                         6 min
               (exit_criteria floor_only tier0_presets; med and fast are SKIPPED, not FAIL: they come
               later, with the arm on. Stops the session at the first preset not stopped by Tier 0)
  f_dock       DOCK ON, UNTIL <75 + setback> creep toward a box face, twice: gap by tape           6 min

Every gap typed in is from the box face to the FRONT-MOST point of the car (the front tyres). The ToF reads from
its face, tof_setback mm further back: typed in f_setup (carried over with --from), else the wheel set's from
pi/config/wheels.yaml for the set the ESP32 reports in HELLO (set B 50, set C 59). f_dock aims the front-most point
at 75 mm: UNTIL 125 with set B's 50, UNTIL 132 with set C's 57.

At the start: HELLO fw must be exit_criteria s06 fw_min or later (by number, 2.4.5-wheelc passes), and the active
wheel set should be calibrated (ST wcal=1 ycal=1, wheel_trial.py --set <set>): without it the ESP32 refuses DRIVE,
TURN, ARC and UNTIL, and the session asks before it carries on.
  f_square     POSE RESET, 4 x (DRIVE 1000 slow, TURN -90 slow): end position by tape vs pose    12 min
  f_power_end  the power check again                                                               2 min

f_setup shows each fixed measurement as saved, Enter to accept it or type what you measured: the body's in
pi/config/car.yaml (the grey box, the ToF's side offset, the taped points' spacings), the wheel set's in
pi/config/wheels.yaml (length and width including the wheels, wheelbase, ToF setback, rear axle to the front-most
point; a set without its own takes car.yaml's or the derived one). A typed value that differs is used for the session
and pointed out; the files are not changed.

A tape reading typed wrong: when a move's rows FAIL, the session lists that move's readings and asks whether to measure
one again (type its number; Enter keeps them). The new reading replaces the old one (the checker takes the last).

Line A: a straight line of painter's tape on the floor along the car's start heading, about 30 cm to the LEFT of
the car, at least 2.5 m long. The angle checks measure the distance from line A to two points on one face of the
car (the same two points every time, chosen in f_setup); the difference over the points' spacing gives the angle.
All moves that turn go right (clockwise) where they can, away from line A.

Usage:
  python3 pi/tools/s06_floor.py                    # the real car, on the floor
  python3 pi/tools/s06_floor.py --from f_tier0     # start at a check; car measurements carry over from the last run
  python3 pi/tools/s06_floor.py --resume           # carry on the newest floor run, in its own log, from the check it
                                                   # stopped at (or --from); its car measurements carry over
  python3 pi/tools/s06_floor.py --resume 20261205-090100-s06floor --from f_tier0   # a given run, from a check
  python3 pi/tools/s06_floor.py --only f_power,f_setup,f_tier0,f_dock   # just these checks, in this order (the
                                                   # calibration day, docs/calibration_day_test_sheet.md)
  python3 pi/tools/test_s06_floor.py               # the whole session against the fake ESP32 (wheels down)
"""

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_s06  # noqa: E402
import s06_bench  # noqa: E402
import yaml  # noqa: E402

from robot import car, wheels  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from run_common import fw_at_least  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import RUNS_DIR, PiClock, new_run  # noqa: E402
from s06_bench import Stop  # noqa: E402

TAG = "s06floor"
STOP_ON_FAIL = {"f_power", "f_tier0"}           # low battery or a Tier 0 miss: stop, the rest depends on them
GYRO_CHECKS = {"f_turn", "f_drive", "f_arc", "f_square"}   # fw 2.4.0: these measure the gyro's TURN and heading hold
GYRO_WAIT_S = 10
BACKUP_BRAKE_MM = 100                           # Pi-side backup during f_tier0: BRAKE if the ToF center reads under
SETUP_HINTS = {"tof_setback": " (0 if the ToF face is the front-most point)", "tof_side": " (negative if right of center)",
               "pivot_ahead": " (rear wheel centers to the front-most point, along the car)",
               "wheelbase": " (front wheel centers to rear wheel centers)"}
FACE_ORDER = {"left": "front point first, then rear", "front": "left point first, then right",
              "rear": "left point first, then right", "right": "front point first, then rear"}


def read_power():
    """{'throttled': '0x0', 'ext5v': '4.88'} from vcgencmd, 'none' where it cannot be read."""
    out = {}
    for key, args, pat in (("throttled", ["get_throttled"], r"throttled=(0x[0-9a-fA-F]+)"),
                           ("ext5v", ["pmic_read_adc", "EXT5V_V"], r"=([0-9.]+)V")):
        try:
            text = subprocess.run(["vcgencmd", *args], capture_output=True, text=True, timeout=5).stdout
            m = re.search(pat, text)
            out[key] = m.group(1) if m else "none"
        except (OSError, subprocess.SubprocessError):
            out[key] = "none"
    return out


def saved_setup(ws=None):
    """{f_setup key: the saved value or None}: the body's from pi/config/car.yaml, the wheel set's from
    pi/config/wheels.yaml (robot/wheels.py), for the set the ESP32 reported."""
    c = yaml.safe_load(car.CONFIG.read_text())
    tp, box = c.get("tape_points_mm") or {}, c.get("body_box_mm") or [None, None]
    per = (lambda k, dflt: wheels.own(ws, k) if wheels.own(ws, k) is not None else dflt)
    return {"side_spacing": tp.get("side"), "front_spacing": tp.get("front"), "rear_spacing": tp.get("rear"),
            "box_length": box[0], "box_width": box[1],
            "length": per("length_mm", c.get("length_mm")), "width": per("width_mm", c.get("width_mm")),
            "tof_setback": wheels.tof_setback_mm(ws), "tof_side": c.get("tof_side_mm"),
            "pivot_ahead": wheels.front_mm(ws), "wheelbase": per("wheelbase_mm", c.get("wheelbase_mm"))}


def stopped_at(log_text):
    """The check a floor run stopped at: its floor_abort's, else the last check started and not ended, else the one
    after the last that ended. None if it finished (floor_end) or never started one."""
    log = check_s06.s05.parse_log(log_text)
    ev = [d for i, t, d in log.notes if d.get("event") in ("check_start", "check_end", "floor_abort", "floor_end")]
    if ev and ev[-1].get("event") == "floor_end":
        return None
    if ev and ev[-1].get("event") == "floor_abort" and str(ev[-1].get("id")) in check_s06.FLOOR_CHECKS:
        return str(ev[-1]["id"])
    started = [d for d in ev if d.get("event") == "check_start"]
    if not started:
        return None
    last = str(started[-1]["id"])
    ended = any(d.get("event") == "check_end" and str(d.get("id")) == last for d in ev[ev.index(started[-1]):])
    if not ended:
        return last
    ids = check_s06.FLOOR_CHECKS
    return ids[ids.index(last) + 1] if last in ids and ids.index(last) + 1 < len(ids) else None


class ResumedClock(PiClock):
    """t_pi carrying on from an earlier log's last line (docs/logging.md: monotonic within one log)."""

    def __init__(self, start_ms):
        super().__init__()
        self.t0 -= start_ms / 1000


def last_ms(log_path):
    t = 0
    for line in Path(log_path).read_text(errors="replace").splitlines():
        head = line.split(" ", 1)[0]
        if head.isdigit():
            t = max(t, int(head))
    return t


class Floor(s06_bench.Bench):
    def __init__(self, br, ask, criteria, log_path, power=read_power):
        super().__init__(br, ask, criteria, log_path)
        self.f = criteria["floor_only"]
        self.power = power
        self.setup = {}
        self.typed = []                      # (prompt, key, lo, hi) typed since the last report: re-entry on a FAIL

    def number(self, prompt, key, lo=None, hi=None):
        v = super().number(prompt, key, lo, hi)
        self.typed.append((prompt, key, lo, hi))
        return v

    def saved_number(self, label, key, saved, lo, hi):
        """A fixed measurement shown as saved: Enter accepts it, a number replaces it for this session, s skips it.
        Logged as NOTE event=measure (src=saved when accepted)."""
        if saved is None:
            return self.number(f"  {label}, mm", key, lo, hi)
        while True:
            a = self.ask(f"  {label}: saved {saved:g} mm. Enter to accept, or the measured value (s to skip) ",
                         f"num:{key}").strip().lower()
            if a == "":
                self.br.note(event="measure", id=self.check_id, q=key, value=f"{float(saved):g}", src="saved")
                return float(saved)
            if a == "s":
                self.br.note(event="measure", id=self.check_id, q=key, value="skip")
                return None
            try:
                v = float(a)
            except ValueError:
                print("  please press Enter, type a number, or s")
                continue
            if lo <= v <= hi:
                self.br.note(event="measure", id=self.check_id, q=key, value=f"{v:g}")
                if abs(v - float(saved)) > 0.5:
                    print(f"  NOTE: {v:g} is {v - float(saved):+g} from the saved {saved:g}: used for this session. If "
                          "it is right, update it in pi/config/car.yaml (the body) or wheels.yaml (the wheel set).")
                return v
            print(f"  {v:g} looks wrong: expected {lo} to {hi}")

    def report(self, prefixes):
        """Bench.report, but first: if this move's rows FAIL and readings were typed for it, offer to measure one
        again (a mistyped tape reading no longer ends the session, 2026-12-05)."""
        keys = check_s06.STEP_ROWS.get((self.check_id, prefixes), ()) if isinstance(prefixes, str) else prefixes
        while self.typed:
            time.sleep(0.1)
            bad = [r for r in check_s06.judge_partial(self.log_path.read_text(errors="replace"), self.check_id, self.cr)
                   if any(r.name.startswith(x) for x in keys) and r.status == "FAIL"]
            if not bad:
                break
            for r in bad:
                print("  " + r.line())
            print("  Readings typed for this:")
            for k, (prompt, key, lo, hi) in enumerate(self.typed, 1):
                print(f"    {k}. {prompt.strip()}: {self.last_typed(key)}")
            a = self.ask("  A reading typed wrong? Its number to measure it again, Enter to keep them ",
                         f"reenter:{self.check_id}").strip()
            if not a.isdigit() or not 1 <= int(a) <= len(self.typed):
                break
            prompt, key, lo, hi = self.typed[int(a) - 1]
            self.br.note(event="reenter", id=self.check_id, q=key)
            s06_bench.Bench.number(self, prompt, key, lo, hi)
        self.typed = []
        super().report(prefixes)

    def last_typed(self, key):
        log = check_s06.s05.parse_log(self.log_path.read_text(errors="replace"))
        v = [d.get("value") for i, t, d in log.notes if d.get("event") == "measure" and str(d.get("id")) == self.check_id
             and str(d.get("q")) == key]
        return v[-1] if v else None

    def check(self, cid, fn):
        if cid in GYRO_CHECKS:
            self.wait_gyro(cid)
        try:
            super().check(cid, fn)
        except Stop:
            if cid in STOP_ON_FAIL:
                raise
            print(f"  ({cid} has a FAIL; the session carries on)")

    def wait_gyro(self, cid):
        """fw 2.4.0 ends TURN and holds DRIVE on the gyro, but only once its boot bias is ready (the car still for
        2.5 s). Before a check that measures that, wait for ST imu=ok, up to GYRO_WAIT_S, with the car still."""
        st = self.cmd("STATUS").st or {}
        if "imu" not in st or st.get("imu") == "ok":
            return
        print(f"  imu={st.get('imu')}: keep the car still, waiting for the gyro (fw 2.4.0 turns on it) ...")
        end = time.monotonic() + GYRO_WAIT_S
        while time.monotonic() < end:
            time.sleep(0.5)
            st = self.cmd("STATUS").st or {}
            if st.get("imu") == "ok":
                print("  imu=ok")
                return
        self.br.note(event="gyro_not_ready", id=cid, imu=st.get("imu"))
        print(f"  WARNING: imu={st.get('imu')} after {GYRO_WAIT_S} s: {cid} runs on the encoders (EVT hs=enc).")

    # ---------------- helpers ----------------
    def at_rest_tof(self, n=5):
        """Median ToF center over n fresh frames, logged as NOTE event=tof_after."""
        cs = sorted(c for c in (self.tof_center() for _ in range(n)) if c is not None)
        c = cs[len(cs) // 2] if cs else None
        self.br.note(event="tof_after", id=self.check_id, center=c)
        print(f"  ToF center at rest: {c} mm")
        return c

    def face(self, name, face, suffix=("a", "b")):
        """Two readings from line A to the chosen points on one face."""
        print(f"  Measure from line A to the two {face.upper()} points you chose ({FACE_ORDER[face]}), "
              "square to the line.")
        return [self.number(f"  line A to {face} point {k + 1}, mm", f"{name}_{s}", 0, 3000)
                for k, s in enumerate(suffix)]

    def align(self, name, where="at the start mark"):
        """Car parallel to line A: the two left-side readings agree within align_max_mm."""
        lim = self.f["align_max_mm"]
        while True:
            print(f"  Put the car {where}, its left side parallel to line A, about 30 cm from it.")
            a, b = self.face(name, "left", ("d0f", "d0r"))
            if a is None or b is None or abs(a - b) <= lim:
                return
            print(f"  The two readings differ by {abs(a - b):g} mm (at most {lim}). Turn the car a little by hand "
                  "and measure again.")

    def setback(self):
        """ToF face behind the front-most point: f_setup's value (or carried over), else the wheel set's
        (wheels.yaml, for the set the ESP32 reported)."""
        v = self.setup.get("tof_setback")
        if v is not None:
            return v, "f_setup"
        return wheels.tof_setback_mm(), f"wheel set {wheels.active()}, not typed in f_setup"

    def wheel_set(self, hello):
        """The start: firmware minimum, the wheel set and its calibration. Logs NOTE event=wheel_set (check_s06 takes
        the setback from it when f_setup has none). Raises Stop below fw_min, or uncalibrated and not carried on."""
        fw, want = hello.get("fw"), str(self.cr["fw_min"])
        ws = wheels.active()
        st = self.cmd("STATUS").st or {}
        self.br.note(event="wheel_set", ws=ws, fw=fw, setback=f"{wheels.tof_setback_mm():g}",
                     front=f"{wheels.front_mm():g}", tpm=st.get("tpm"), wcal=st.get("wcal"), ycal=st.get("ycal"))
        print(f"  firmware {fw} (need {want} or later), wheel set {ws}: ToF setback {wheels.tof_setback_mm():g} mm, "
              f"front tyres {wheels.front_mm():g} mm ahead of the rear axle, ticks/mm {st.get('tpm')} "
              f"(wcal={st.get('wcal')} ycal={st.get('ycal')})")
        if not fw_at_least(fw, want):
            print(f"  STOP: firmware {fw} is older than {want}")
            raise Stop("fw")
        if st.get("wcal") == 0 or st.get("ycal") == 0:
            print(f"  WARNING: wheel set {ws} is not calibrated: the ESP32 refuses DRIVE, TURN, ARC and UNTIL "
                  f"(REJ uncalibrated). Run python3 pi/tools/wheel_trial.py --set {ws} first.")
            if self.yn("  Carry on anyway (only f_power, f_setup, f_grids, f_speed and f_tier0 can pass)?",
                       "uncalibrated") != "y":
                raise Stop("uncalibrated")

    def go_floor(self, prompt="Car on the floor, area clear, E-stop in hand?"):
        self.ask(prompt + " Press Enter ", "clear")

    def place(self, what, lo, hi, key):
        """A box or an object at a tape distance, with the live ToF readout as a guide (not a gate)."""
        self.ask(f"Put {what}. The live ToF center is a guide ({lo} to {hi} expected); press Enter when placed ",
                 key, live=lambda: self.readout(lo, hi))

    def stream_until(self, speed, max_s):
        """VEL at speed, refreshed every 250 ms until an EVT other than CANCELLED or max_s. Brakes as a backup
        if the ToF center reads under BACKUP_BRAKE_MM (logged as NOTE event=pi_backup)."""
        t0 = time.monotonic()
        nxt = t0
        last = None
        while time.monotonic() - t0 < max_s:
            if last is not None and last.evt is not None and last.evt["kind"] != "CANCELLED":
                break
            if time.monotonic() >= nxt:
                last = self.br.send(f"VEL {speed} {speed} 1000")
                nxt += 0.25
            t = self.br.last_tof
            if t and t[1]["c"] < BACKUP_BRAKE_MM and (last is None or last.evt is None):
                self.br.send("BRAKE")
                self.br.note(event="pi_backup", id=self.check_id, center=t[1]["c"])
                print(f"  BACKUP BRAKE from the Pi: ToF center {t[1]['c']} mm and no Tier 0")
                break
            self.br.send("STATUS")
            time.sleep(0.05)
        if last is not None:
            self.br.wait_done(last, 1.0)
        return last

    # ---------------- checks ----------------
    def f_power(self, end=False):
        p = self.power()
        self.br.note(event="power", id=self.check_id, **p)
        print(f"  Pi: throttled={p['throttled']}, 5 V input {p['ext5v']} V")
        self.number("Battery voltage (multimeter or LiPo checker on the balance plug), V", "battery", 9.0, 13.0)
        self.report(["floor power"])

    def f_power_end(self):
        self.f_power(end=True)

    def f_setup(self):
        saved = saved_setup()
        print(f"  Wheel set {wheels.active()}: the saved measurements follow (pi/config/car.yaml for the body, "
              "wheels.yaml for the set). Enter accepts each; type a value only if you measured something different.")
        print("  The taped points: the same two on each face all evening (the side spacings are for the angle readings "
              "against line A).")
        for key, label in check_s06.SETUP_KEYS:
            v = self.saved_number(f"{label}{SETUP_HINTS.get(key, '')}", key, saved.get(key), -200, 1000)
            if v is not None:
                self.setup[key] = v
        self.typed = []                      # all shown and confirmed one by one: no re-entry list here
        self.report(["floor setup"])

    def carry_setup(self, runs_dir):
        """--from past f_setup: copy the car measurements from the newest earlier floor run that has them."""
        for d in sorted(Path(runs_dir).glob(f"*-{TAG}"), reverse=True):
            log = d / "bridge.log"
            if d == self.log_path.parent or not log.exists():
                continue
            vals = check_s06.setup_values(check_s06.s05.parse_log(log.read_text(errors="replace")))
            if vals:
                self.br.note(event="setup", **{"from": d.name}, **{k: f"{v:g}" for k, v in vals.items()})
                print(f"Car measurements from {d.name}: " + ", ".join(f"{k} {v:g}" for k, v in vals.items()))
                self.setup.update(vals)
                return vals
        print("No earlier car measurements found: the angle checks will be SKIPPED unless f_setup runs.")
        return {}

    def f_grids(self):
        self.go_floor("Car on open floor, nothing within 1.5 m ahead or 50 cm to the sides?")
        self.phase("open")
        for _ in range(3):
            self.cmd("GRID")
            time.sleep(0.15)
        self.report("open")
        for obj, what in (("box", "the BOX (at least 30 cm wide and 25 cm tall), face square to the car"),
                          ("shoe", "the SHOE, toe pointing at the car"), ("fruit", "the FRUIT")):
            for d in check_s06.GRID_DISTS:
                self.place(f"{what}, centered, {d} mm from the ToF face by tape", d - 60, d + 60, f"obj:{obj}:{d}")
                self.phase(f"{obj}_{d}")
                for _ in range(3):
                    self.cmd("GRID")
                    time.sleep(0.15)
                self.report(f"{obj}_{d}")
            self.ask(f"Take the {obj} away. Press Enter ", "obj_off")
        self.save_grids()

    def save_grids(self):
        log = check_s06.s05.parse_log(self.log_path.read_text(errors="replace"))
        w = (log.note("check_start", id="f_grids")[0], 10 ** 9)
        sets = check_s06.grid_sets(log, "f_grids", w)
        out = self.log_path.parent / "floor_grids.json"
        out.write_text(json.dumps(sets))
        print(f"  grids saved to {out}")

    def f_speed(self):
        for name, v in check_s06.FLOOR_PRESETS:
            self.step(name, f"VEL {v} {v}: {name}, refreshed for 2 s ({v * 2 / 1000:.1f} m of floor).",
                      "a straight run, then stop. Point the car at clear floor first.",
                      lambda v=v: self.stream(f"VEL {v} {v} 1000", 2.0))

    def f_drive(self):
        print("  LINE A: lay a straight line of painter's tape on the floor, at least 2.5 m long, along where the car "
              "will drive, about 30 cm to the LEFT of the car. Leave it there for the rest of the session.")
        for name in ("run1", "run2"):
            self.align(name)
            self.ask("Put a tape mark on the floor at the car's REAR face (the start mark). Press Enter ", "mark")
            self.step(name, "DRIVE 1000 slow: forward 1 m.", "a straight run that stops by itself.",
                      lambda: self.run("DRIVE 1000 slow", 7), after=lambda name=name: self.after_drive(name))

    def after_drive(self, name):
        self.number("  start mark to the rear face now, along line A, mm", f"{name}_travel", 0, 3000)
        self.face(name, "left", ("d1f", "d1r"))

    # Where the car should point after each turn (it starts with line A on its left), so the named face is square
    # to line A. A face that is crossways to the line means the turn did not finish (2026-10-31: a TURN -90 that
    # stopped at -7 deg was measured on a crossways face and read -85.5).
    AFTER = {"front": "the car now points AT line A, so its FRONT face is square to the line, facing it",
             "rear": "the car now points AWAY from line A, so its REAR face is square to the line, facing it",
             "right": "the car now points back the way it came, so its RIGHT side is parallel to line A, facing it"}

    def f_turn(self):
        for name, cmd, want, face in check_s06.TURNS:
            self.align(name, "where you like, clear of line A by 30 cm,")
            self.step(name, f"{cmd}: pivot in place, {'left' if want > 0 else 'right'} {abs(want)} degrees.",
                      f"the pivot. If it turned fully, {self.AFTER[face]}. If the {face.upper()} face is not facing "
                      f"line A, the turn stopped short: measure it anyway (the checker fails it on the EVT angle). "
                      f"Then measure the {face.upper()} face to line A.",
                      lambda cmd=cmd: self.run(cmd, 8), after=lambda name=name, face=face: self.face(name, face))

    def f_arc(self):
        self.align("arc", "with 80 cm of clear floor ahead and to the right,")
        self.step("arc", "ARC 500 -90 slow: a right arc of 50 cm radius, a quarter turn.",
                  f"the arc. If it turned fully, {self.AFTER['rear']}. Then measure the REAR face to line A.",
                  lambda: self.run("ARC 500 -90 slow", 10), after=lambda: self.face("arc", "rear"))

    def f_until(self):
        self.go_floor()
        self.place("the BOX square to the car, about 1 m ahead of the ToF face", 900, 1100, "box:1000")
        sb, _ = self.setback()
        self.step("until", "UNTIL 300 slow 1500: forward until the ToF reads 300 mm.",
                  f"it stops by itself with the ToF 30 cm from the box, the front-most point about {300 - sb:g} mm.",
                  lambda: self.run("UNTIL 300 slow 1500", 8), after=self.after_until)
        self.ask("Take the box away. Press Enter ", "box_off")

    def after_until(self):
        self.at_rest_tof()
        self.number("  gap from the box face to the FRONT-MOST point of the car, mm", "until_gap", 0, 2000)

    def f_tier0(self):
        print("  Tier 0 toward the box, slowest first. The box should be EMPTY CARDBOARD, at least 30 cm wide and "
              f"25 cm tall. The Pi also brakes if the ToF reads under {BACKUP_BRAKE_MM} mm without a Tier 0 (that "
              "counts as a FAIL and ends the session).")
        skip = [n for n, _ in check_s06.FLOOR_PRESETS if n not in dict(check_s06.tier0_presets(self.cr))]
        if skip:
            print(f"  {', '.join(skip)}: SKIPPED ({self.f.get('tier0_skip_why', 'exit_criteria tier0_presets')}).")
        for name, v in check_s06.tier0_presets(self.cr):
            start = check_s06.TIER0_START_MM[name]
            self.go_floor()
            self.place(f"the BOX square to the car, {start} mm ahead of the ToF face", start - 100, start + 100,
                       f"box:{start}")
            self.step(name, f"VEL {v} {v} toward the box ({name}).",
                      "Tier 0 stops it before the box. Hand on the E-stop.",
                      lambda v=v, start=start: self.stream_until(v, start / v + 1.5),
                      after=lambda name=name: self.after_tier0(name))
            self.ask("Take the box away. Press Enter ", "box_off")
            rows = check_s06.judge_partial(self.log_path.read_text(errors="replace"), self.check_id, self.cr)
            if any(r.status == "FAIL" and r.name.startswith(f"floor Tier 0 at {name}") for r in rows):
                raise Stop(self.check_id)

    def after_tier0(self, name):
        self.at_rest_tof()
        self.number("  gap from the box face to the FRONT-MOST point of the car, mm", f"{name}_gap", 0, 2000)

    def f_dock(self):
        sb, src = self.setback()
        center = check_s06.dock_center(sb)
        self.br.note(event="dock_target", id=self.check_id, gap=check_s06.DOCK_GAP_MM, setback=f"{sb:g}",
                     center=center, src=src.split(",")[0])
        print(f"  Aim: front-most point {check_s06.DOCK_GAP_MM} mm from the box. ToF setback {sb:g} mm ({src}), so "
              f"UNTIL {center}.")
        if center <= check_s06.DOCK_HARD_STOP_MM:
            print(f"  WARNING: UNTIL {center} is at or under the DOCK Tier 0 ({check_s06.DOCK_HARD_STOP_MM} mm): "
                  "Tier 0 will end it, not the UNTIL. Check the setback typed in f_setup.")
        for name in ("dock1", "dock2"):
            self.go_floor()
            self.place("the BOX square to the car, about 40 cm ahead of the ToF face", 300, 500, "box:400")

            def dock():
                self.cmd("DOCK ON")
                self.run(f"UNTIL {center} creep 600", 8)
            self.step(name, f"DOCK ON, then UNTIL {center} creep 600: creep up to the box face.",
                      f"it stops by itself with the front-most point about {check_s06.DOCK_GAP_MM / 10:g} cm from "
                      "the box, without touching it.", dock, after=lambda name=name: self.after_dock(name))
            self.ask("Take the box away. Press Enter ", "box_off")

    def after_dock(self, name):
        self.at_rest_tof()
        self.number("  gap from the box face to the FRONT-MOST point of the car, mm", f"{name}_gap", 0, 1000)

    def f_square(self):
        self.align("square", "at a start mark with 1.3 m of clear floor ahead and to the right,")
        self.ask("Put a tape mark on the floor at the car's REAR face (the start mark). Press Enter ", "mark")

        def square():
            self.cmd("POSE RESET")
            for _ in range(4):
                for body, t in (("DRIVE 1000 slow", 7), ("TURN -90 slow", 6)):
                    c = self.run(body, t)
                    if c.evt is None or c.evt["kind"] != "DONE":
                        print(f"  {body}: {check_s06.evt_str(c)}, square abandoned")
                        return
            self.cmd("STATUS")
        self.step("square", "POSE RESET, then 4 x (DRIVE 1000 slow, TURN -90 slow): a 1 m square to the RIGHT, "
                  "back to the start.", "eight moves, about 40 s. It should end near the start mark.", square,
                  after=self.after_square)

    SQUARE_RECHECK_MM = 300     # a tape reading this far from the pose's x is shown and asked again (2026-10-31: 393
                                # was typed for a real -60, which made a 15 mm square error look like 470)

    def after_square(self):
        self.cmd("STATUS")
        st = self.br.last_st[1] if self.br.last_st else {}
        px = float(st["x"]) if "x" in st else None
        prompt = ("  Tape from the start mark to the car's REAR face, measured parallel to line A, mm. Rear face behind "
                  "the mark = negative, e.g. -60 (rear face 60 mm behind the mark); past the mark = positive")
        while True:
            v = self.number(prompt, "square_x", -1000, 1000)
            if v is None or px is None or abs(v - px) <= self.SQUARE_RECHECK_MM:
                break
            print(f"  You typed {v:g} mm, but the pose says x = {px:.0f} mm ({v - px:+.0f} apart, more than "
                  f"{self.SQUARE_RECHECK_MM}). Check the sign (behind the mark is negative) and that the tape runs "
                  "parallel to line A.")
            if self.yn(f"  Record {v:g} as it is? (n: measure again)", "square_recheck") == "y":
                break
        self.face("square", "left", ("d1f", "d1r"))

    def steps(self):
        return [("f_power", self.f_power), ("f_setup", self.f_setup), ("f_grids", self.f_grids),
                ("f_speed", self.f_speed), ("f_drive", self.f_drive), ("f_turn", self.f_turn),
                ("f_arc", self.f_arc), ("f_until", self.f_until), ("f_tier0", self.f_tier0),
                ("f_dock", self.f_dock), ("f_square", self.f_square), ("f_power_end", self.f_power_end)]


def main(argv=None, ask=s06_bench.console_ask, runs_dir=None, power=read_power):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--from", dest="start", choices=check_s06.FLOOR_CHECKS, default=None,
                    help="start at this check (car measurements carry over from the newest earlier floor run)")
    ap.add_argument("--resume", nargs="?", const="latest", metavar="RUN_ID",
                    help="carry on an earlier floor run in its own log (the newest if no run id): from the check it "
                    "stopped at, or --from; a check run again is judged on its newest run")
    ap.add_argument("--only", help="comma-separated checks to run, in this order (instead of --from); FLOOR: ALL PASS "
                    "then judges only these")
    ap.add_argument("--tag", default=TAG)
    args = ap.parse_args(argv)
    only = [c.strip() for c in args.only.split(",") if c.strip()] if args.only else None
    bad = [c for c in only or () if c not in check_s06.FLOOR_CHECKS]
    if bad:
        ap.error(f"--only: unknown check {', '.join(bad)} (checks: {', '.join(check_s06.FLOOR_CHECKS)})")
    if args.resume and only:
        ap.error("--resume carries on in order: use --from, not --only")
    cr = check_s06.load_criteria()
    runs_dir = runs_dir or RUNS_DIR

    if args.resume:
        if args.resume == "latest":
            runs = sorted(d for d in Path(runs_dir).glob(f"*-{args.tag}") if (d / "bridge.log").exists())
            if not runs:
                ap.error(f"--resume: no *-{args.tag} run in {runs_dir}")
            run_dir = runs[-1]
        else:
            run_dir = Path(runs_dir) / args.resume
            if not (run_dir / "bridge.log").exists():
                ap.error(f"--resume: no bridge.log in {run_dir}")
        run_id, log_path = run_dir.name, run_dir / "bridge.log"
        at = stopped_at(log_path.read_text(errors="replace"))
        args.start = args.start or at
        if args.start is None:
            ap.error(f"--resume: {run_id} finished; give --from to run a check again")
        print(f"run_id={run_id}  log={log_path} (resumed at {args.start}; it stopped at {at})")
        clock = ResumedClock(last_ms(log_path) + 1000)
    else:
        args.start = args.start or "f_power"
        extra = {"tool": "s06_floor", "port": args.port, "args": vars(args)}
        run_id, run_dir = new_run(args.tag, extra, frames=False, runs_dir=runs_dir)
        log_path = run_dir / "bridge.log"
        print(f"run_id={run_id}  log={log_path}")
        clock = PiClock()
    br = Bridge(args.port, log_path, clock)
    fl = Floor(br, ask, cr, log_path, power)
    result = "incomplete"
    try:
        hello = br.go_remote()
        print(f"ESP32: {hello[1]}")
        br.note(event="floor_resume" if args.resume else "floor_start", start=args.start,
                **({"only": ",".join(only)} if only else {}))
        fl.wheel_set(hello[2])
        print("\nStage 06 FLOOR session, hardwood, Pi on the power bank, E-stop in hand. About 1 h 50 min in all.")
        steps = dict(fl.steps())
        ids = list(steps)
        run = only or ids[ids.index(args.start):]
        before = run[:run.index("f_setup")] if "f_setup" in run else run
        if args.resume:                             # the run's own car measurements, from its f_setup
            vals = check_s06.setup_values(check_s06.s05.parse_log(log_path.read_text(errors="replace")))
            fl.setup.update(vals)
            if vals:
                print("Car measurements from this run: " + ", ".join(f"{k} {v:g}" for k, v in vals.items()))
        elif any(c != "f_power" for c in before):   # a check runs before f_setup: the last run's car measurements
            fl.carry_setup(runs_dir)
        for cid in run:
            fl.check(cid, steps[cid])
        br.note(event="floor_end")
        result = "done"
    except Stop as e:
        print(f"\nSTOPPED: {e} failed and the rest depends on it")
        br.note(event="floor_abort", id=e)
        result = "stopped"
    except BridgeError as e:
        print(f"\nFAILED: {e}")
        result = "error"
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        br.close(stop=True)

    rep = check_s06.analyze(log_path.read_text(errors="replace"), cr)
    print(f"\npython3 pi/tools/check_s06.py <bench runs> {run_id}")
    for r in rep.rows:
        if r.name.startswith("floor "):
            print(r.line())
    floor = [r for r in rep.rows if r.name.startswith("floor ")]
    if only:                                  # judge just the checks run
        text = log_path.read_text(errors="replace")
        floor = [r for cid in only for r in check_s06.judge_check(text, cid, cr)]
    ok = result == "done" and all(r.status == "PASS" or check_s06.planned_skip(r) for r in floor)
    planned = [r.name for r in floor if check_s06.planned_skip(r)]
    print(("FLOOR: ALL PASS" if ok else "FLOOR: NOT PASSED")
          + (f" ({len(planned)} SKIPPED on purpose: {'; '.join(planned)})" if planned else ""))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
