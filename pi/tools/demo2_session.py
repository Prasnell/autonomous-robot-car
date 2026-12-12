#!/usr/bin/env python3
"""demo2 guided session: the test sheet (docs/demo2_test_sheet.md), one step at a time.

Same style as s06_floor.py: it prints the sheet's setup card first, then before each step SETUP (car position,
surface, Pi power, props), NEXT (what will move) and WATCH (what to look at), and waits for Enter (s skips the step, q
ends the session). When a step needs the setup changed (stand to floor, a prop added, the Pi's power) it shows a
CHANGE banner and waits until you press Enter. It runs the step, asks for the tape readings it needs in exact words,
and prints PASS or FAIL at once. Steps where Claude acts (describe, turn and look, the Claude-planned go home) ask
you to type or say the request, then read the robotd run's planner.jsonl and robotd.log to check what Claude called.

It works alongside demo_up.sh: everything goes through robotd's control socket (docs/control.md), never the serial
port. Ctrl+C while the car moves sends stop at once. One log per session: ~/runs/<run_id>-demo2s/session.log (every
step, reading and result) and session.jsonl (the same, one JSON object per line).

Steps, in order (part numbers as on the test sheet). The order follows the physical setup: the stand, then open
floor, then the home box, then the tissue boxes, so nothing is set up twice.
  p0_preflight  branch demo2 and up to date, demo_status all up, batteries typed in, the car sees the tag
  p1u_turns     stand: turn 90, -180, 360: measured within 5 degrees
  p1u_arc       stand: arc radius 400 through 360
  p1u_med       stand: turn at med must be refused (275 mm/s cap)
  p1f_turn90, p1f_turn180, p1f_turn360   floor: heading by tape within 5 degrees, drift within 50 mm
  p1f_circle    floor: arc 400 / 360: back within 150 mm of the start mark, heading within 10 degrees
  p1f_look      Claude: "turn 90 degrees left and tell me what you see"
  p2_capture    robotctl capture: the note lists tag 10 with a distance close to the tape            no motion
  p2_describe   Claude: "what do you see?"                                                           no motion
  p2_home1..3   raised-tag go_home from 2.5 m (square on, then 15 degrees off each side): gap 50 to 100 mm
  p3_obstacles  world_state lists both tissue boxes
  p3_path       follow_path with fixed waypoints around them: arrived, no Tier 0, end gap 750 to 950 mm
  p3_home       go_home from there: gap 50 to 100 mm
  p4_typed      Claude plans "go home" around the boxes, typed in the strategist
  p4_voice      the same by voice on the remote

A preflight FAIL ends the session: fix it and start again.

Usage:
  python3 pi/tools/demo2_session.py                  # with demo_up.sh running
  python3 pi/tools/demo2_session.py --from p2_home1  # resume at a step (shows that step's setup as a CHANGE)
"""

import argparse
import json
import math
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.runs import RUNS_DIR, new_run  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402

TAG = "demo2s"
REPO = Path(__file__).resolve().parents[2]
SHEET = REPO / "docs" / "demo2_test_sheet.md"
WHEELBASE_MM = 172.5            # the tape method: two tyres on one side, this far apart
WAYPOINTS = [[2750, 150], [2200, 250], [1400, -200], [850, -120]]
BOXES = {"A": (2300, -90), "B": (1250, 130)}
DOCK_GAP = (50, 100)
PATH_END_GAP = (750, 950)
PATH_END_SIDE_MM = 120          # the last waypoint: 12 cm to the car's own left of the centre line
TURN_TOL_DEG = 5.0
DRIFT_MM = 50
CIRCLE_BACK_MM = 150
CIRCLE_HEADING_DEG = 10.0
CAPTURE_TOL = 0.10
OBSTACLE_TOL_MM = 150
LIPO_MIN_V = 11.1
BANK_MIN_PCT = 50
PI_5V_MIN = 4.7                 # docs/cheatsheet.md: trouble below about 4.7 V

# Where each step runs, as on the test sheet's step table. A change of surface, power or props between two steps is
# a CHANGE (banner, wait); a new position on the same surface is only the SETUP line.
BANK = "power bank (never wall power: changing it means sudo shutdown now first)"
HOME_ONLY = "home box only, nothing else within 1.2 m of the centre line"
WITH_BOXES = "home box, tissue boxes A (2.30 m, 9 cm left of the line) and B (1.25 m, 13 cm right), stood on end"
SETUPS = {
    "stand": ("on its stand, wheels free, front tyres over the 1.5 m mark, facing the home box", "stand", BANK,
              HOME_ONLY),
    "turns": ("front tyres on the 2.0 m mark (T), facing the home box", "floor", BANK, HOME_ONLY),
    "capture": ("front tyres on the 1.5 m mark, square on to the home box", "floor", BANK, HOME_ONLY),
    "home_sq": ("front tyres on the 2.5 m mark (H), square on to the home box", "floor", BANK, HOME_ONLY),
    "home_l": ("front tyres on the 2.5 m mark (H), turned 15 degrees to the left", "floor", BANK, HOME_ONLY),
    "home_r": ("front tyres on the 2.5 m mark (H), turned 15 degrees to the right", "floor", BANK, HOME_ONLY),
    "path": ("front tyres on the 3.0 m mark (P), square on to the home box", "floor", BANK, WITH_BOXES),
    "path_end": ("where the path ended (about 0.85 m out), do not move it", "floor", BANK, WITH_BOXES),
}


class Quit(Exception):
    pass


def console_ask(prompt, key):
    return input(prompt)


def setup_card(path=SHEET):
    """The test sheet's '## Setup card' section, as printed at the start of a session."""
    try:
        text = Path(path).read_text()
    except OSError:
        return f"(no setup card: {path} is missing)"
    m = re.search(r"^## Setup card\n(.*?)(?=^## )", text, re.S | re.M)
    return m.group(1).strip() if m else f"(no '## Setup card' section in {path})"


def git_info():
    """Branch, commit, and how far behind origin/demo2 (None when the fetch fails)."""
    def git(*a, timeout=5):
        return subprocess.run(["git", "-C", str(REPO), *a], capture_output=True, text=True, timeout=timeout)
    out = {"branch": git("rev-parse", "--abbrev-ref", "HEAD").stdout.strip(),
           "commit": git("rev-parse", "--short", "HEAD").stdout.strip(), "behind": None}
    try:
        if git("fetch", "-q", "origin", "demo2", timeout=20).returncode == 0:
            out["behind"] = int(git("rev-list", "--count", "HEAD..origin/demo2").stdout.strip() or 0)
    except (subprocess.SubprocessError, ValueError):
        pass
    return out


def demo_status():
    """demo_status.sh: (all three up, its output)."""
    try:
        r = subprocess.run([str(REPO / "pi" / "tools" / "demo_status.sh")], capture_output=True, text=True,
                           timeout=30)
        return r.returncode == 0, r.stdout.strip()
    except (OSError, subprocess.SubprocessError) as e:
        return False, f"demo_status.sh did not run: {e}"


def read_power():
    """The Pi's supply from vcgencmd (as s06_floor.py): throttled, 5 V input, the advertised current."""
    out = {}
    for key, args, pat in (("throttled", ["vcgencmd", "get_throttled"], r"throttled=(0x[0-9a-fA-F]+)"),
                           ("ext5v", ["vcgencmd", "pmic_read_adc", "EXT5V_V"], r"=([0-9.]+)V"),
                           ("max_ma", ["od", "-An", "--endian=big", "-tu4",
                                       "/proc/device-tree/chosen/power/max_current"], r"(\d+)")):
        try:
            m = re.search(pat, subprocess.run(args, capture_output=True, text=True, timeout=5).stdout)
            out[key] = m.group(1) if m else None
        except (OSError, subprocess.SubprocessError):
            out[key] = None
    return out


PROBES = {"git": git_info, "demo_status": demo_status, "power": read_power}


def heading_error(front, rear):
    """Degrees off parallel from the tape readings at two tyres WHEELBASE_MM apart."""
    return math.degrees(math.atan2(front - rear, WHEELBASE_MM))


class Session:
    def __init__(self, client, ask, run_dir, state_dir, out=print, before_step=None, probes=None):
        self.c, self.ask_fn, self.run_dir, self.state_dir = client, ask, Path(run_dir), Path(state_dir)
        self.out = out
        self.probes = {**PROBES, **(probes or {})}  # tests: no git, no demo_status.sh, no vcgencmd
        self.before_step = before_step      # tests: callback(step id) to place the simulated car
        self.stopper = Client(self.state_dir / SOCKET_NAME, timeout_s=5)
        self.log = open(self.run_dir / "session.log", "a", buffering=1)
        self.jlog = open(self.run_dir / "session.jsonl", "a", buffering=1)
        self.results = {}
        self.robotd_run = None

    # ---------------- logging and asking ----------------
    def note(self, step, event, **kw):
        t = time.strftime("%H:%M:%S")
        self.log.write(f"{t} step={step} event={event}" + "".join(
            f' {k}="{v}"' if isinstance(v, str) and " " in v else f" {k}={v}" for k, v in kw.items()) + "\n")
        self.jlog.write(json.dumps({"t": time.time(), "step": step, "event": event, **kw}) + "\n")

    def ask(self, step, prompt, key):
        a = self.ask_fn(prompt, f"{step}:{key}").strip()
        self.note(step, "answer", key=key, value=a)
        if a.lower() == "q":
            raise Quit()
        return a

    def number(self, step, prompt, key, unit="mm"):
        while True:
            a = self.ask(step, f"  {prompt} ({unit}, s to skip): ", key)
            if a.lower() == "s":
                return None
            try:
                return float(a)
            except ValueError:
                self.out(f"  a number in {unit}, please")

    def yn(self, step, prompt, key):
        while True:
            a = self.ask(step, f"  {prompt} (y/n): ", key).lower()
            if a in ("y", "n"):
                return a == "y"

    def verdict(self, step, row, ok, detail=""):
        status = "SKIPPED" if ok is None else ("PASS" if ok else "FAIL")
        self.out(f"  {status}  {row}" + (f": {detail}" if detail else ""))
        self.note(step, "row", row=row, status=status, detail=detail)
        self.results.setdefault(step, []).append(status)
        return ok

    # ---------------- robotd ----------------
    def call(self, op, **kw):
        r = self.c.call(op, **kw)
        self.note("-", "op", op=op, ok=int(bool(r.get("ok"))), error=r.get("error", ""))
        return r

    def move(self, op, **kw):
        """A blocking op on its own thread; Ctrl+C sends stop at once."""
        box = {}
        th = threading.Thread(target=lambda: box.update(r=self.c.call(op, **kw)), daemon=True)
        th.start()
        try:
            while th.is_alive():
                th.join(0.1)
        except KeyboardInterrupt:
            self.stopper.call("stop", why="session_ctrl_c")
            self.out("\n  STOP sent (Ctrl+C)")
            th.join(10)
            raise Quit() from None
        r = box.get("r", {"ok": False, "error": "no_reply"})
        self.note("-", "move", op=op, args=json.dumps(kw), ok=int(bool(r.get("ok"))),
                  result=json.dumps(r.get("result") if r.get("ok") else r)[:600])
        return r

    def status(self):
        r = self.call("status")
        if not r.get("ok"):
            raise Quit(f"robotd does not answer ({r.get('error')}): is demo_up running?")
        s = r["result"]
        self.robotd_run = Path(s["run_dir"])
        return s

    def ready(self):
        s = self.status()
        if s["latched"]:
            raise Quit(f"robotd is latched ({s['latched']}): demo_down, check the ESP32, demo_up")
        if s["mode"] != "REMOTE":
            raise Quit(f"the ESP32 is in {s['mode']}, not REMOTE")
        return s

    def mark(self):
        """Where robotd's logs stand now, to read only what a step adds."""
        def size(name):
            try:
                return (self.robotd_run / name).stat().st_size
            except OSError:
                return 0
        return {n: size(n) for n in ("planner.jsonl", "robotd.log", "controller.log", "voice.log")}

    def since(self, mark, name):
        try:
            with open(self.robotd_run / name, errors="replace") as f:
                f.seek(mark.get(name, 0))
                return f.read()
        except OSError:
            return ""

    def planner_since(self, mark):
        out = []
        for line in self.since(mark, "planner.jsonl").splitlines():
            try:
                r = json.loads(line)
                out.append((r["response"]["tool_call"]["name"], r["validation"]["accepted"], r))
            except (ValueError, KeyError):
                pass
        return out

    # ---------------- the steps ----------------
    def steps(self):
        """(id, setup, what moves, what to watch, run)."""
        return [
            ("p0_preflight", "stand", "nothing (branch, demo_up, batteries, the tag)", "the camera faces the tag",
             self.s_preflight),
            ("p1u_turns", "stand", "wheels up: turn 90 left, 180 right, 360 left", "both wheels turn opposite ways, "
             "smooth start and stop", self.s_turns_up),
            ("p1u_arc", "stand", "wheels up: a circle, radius 400, to the left", "both wheels forward, the left one "
             "slower", self.s_arc_up),
            ("p1u_med", "stand", "nothing (turn at med must be refused)", "nothing moves", self.s_med),
            ("p1f_turn90", "turns", "floor: turn 90 left in place", "the car stays on its spot",
             lambda st: self.s_turn_floor(st, 90)),
            ("p1f_turn180", "turns", "floor: turn 180 left in place", "the car stays on its spot",
             lambda st: self.s_turn_floor(st, 180)),
            ("p1f_turn360", "turns", "floor: spin 360 left in place", "the car stays on its spot",
             lambda st: self.s_turn_floor(st, 360)),
            ("p1f_circle", "turns", "floor: a circle, radius 400, to the left (about 1 m across)", "the widest point "
             "from the start mark", self.s_circle),
            ("p1f_look", "turns", "floor: Claude turns about 90 left", "one turn, then a description", self.s_look),
            ("p2_capture", "capture", "nothing", "the note it prints; the JPEG's path", self.s_capture),
            ("p2_describe", "capture", "nothing", "Claude's answer in the strategist", self.s_describe),
            ("p2_home1", "home_sq", "floor: go_home from 2.5 m, square on", "slows down, keeps going when the tag "
             "leaves the picture near 70 cm, stops at the box face", self.s_home),
            ("p2_home2", "home_l", "floor: go_home from 2.5 m, 15 degrees off to the left", "turns toward the tag "
             "first", self.s_home),
            ("p2_home3", "home_r", "floor: go_home from 2.5 m, 15 degrees off to the right", "turns toward the tag "
             "first", self.s_home),
            ("p3_obstacles", "path", "nothing", "both tissue boxes in the obstacle list", self.s_obstacles),
            ("p3_path", "path", "floor: one curve right of box A and left of box B (the car's side about 15 cm past "
             "each), ending about 0.85 m from the home box", "no stops, no box touched; E-stop ready", self.s_path),
            ("p3_home", "path_end", "floor: go_home from the end of the path", "docks at the box face",
             self.s_path_home),
            ("p4_typed", "path", "floor: Claude's own path around the boxes, then go_home", "the plan sentence, then "
             "one curve and the dock", lambda st: self.s_claude(st, "typed")),
            ("p4_voice", "path", "floor: the same, asked by voice", "the car says the plan, then the same",
             lambda st: self.s_claude(st, "voice")),
        ]

    def s_preflight(self, step):
        g = self.probes["git"]()
        self.out(f"  git: branch {g['branch']}, commit {g['commit']}, behind origin/demo2: "
                 f"{'unknown (fetch failed)' if g['behind'] is None else g['behind']}")
        self.verdict(step, "branch demo2", g["branch"] == "demo2", g["branch"])
        self.verdict(step, "up to date with origin/demo2", None if g["behind"] is None else g["behind"] == 0,
                     "fetch failed: check the Wi-Fi" if g["behind"] is None else f"{g['behind']} commits behind: "
                     "q, git pull, demo_down.sh, demo_up.sh, start again" if g["behind"] else "")
        up, text = self.probes["demo_status"]()
        self.out("  " + text.replace("\n", "\n  "))
        self.verdict(step, "demo_status: robotd, voice adapter and strategist up", up)
        p = self.probes["power"]()
        kind = {"3000": "looks like the power bank", "5000": "looks like a 5 A wall supply"}.get(p.get("max_ma"), "")
        self.out(f"  Pi: throttled={p.get('throttled')}, 5 V input {p.get('ext5v')} V, supply offers "
                 f"{p.get('max_ma')} mA" + (f" ({kind})" if kind else ""))
        self.verdict(step, "Pi on the power bank", self.yn(step, "is the Pi on the power bank (not wall power)?",
                                                           "on_bank"), kind)
        v = p.get("ext5v")
        self.verdict(step, f"Pi 5 V input at least {PI_5V_MIN} V", None if v is None else float(v) >= PI_5V_MIN,
                     f"{v} V")
        th = p.get("throttled")
        self.verdict(step, "Pi not throttled or under-voltage now", None if th is None else int(th, 16) & 0xF == 0,
                     th or "")
        lipo = self.number(step, "LiPo voltage on the LM2596 display", "lipo_v", "V")
        self.verdict(step, f"LiPo at least {LIPO_MIN_V} V", None if lipo is None else lipo >= LIPO_MIN_V,
                     "" if lipo is None else f"{lipo:.2f} V")
        bank = self.number(step, "power bank charge (its display, or lights lit out of 4 times 25)", "bank_pct", "%")
        self.verdict(step, f"power bank at least {BANK_MIN_PCT}%", None if bank is None else bank >= BANK_MIN_PCT,
                     "" if bank is None else f"{bank:.0f}%")
        s = self.ready()
        seen = [t for t in s["tags_visible"] if t["id"] == s["home_tag"]]
        self.verdict(step, f"camera on and the car sees tag {s['home_tag']}", bool(s["camera"]) and bool(seen),
                     f"{seen[0].get('dist_mm', '?')} mm" if seen else "not in view: turn the car toward the tag")
        self.verdict(step, "pose anchored on the tag", s["pose"]["src"] != "none", f"src={s['pose']['src']}")
        if "FAIL" in self.results.get(step, []):
            raise Quit("preflight failed: fix the FAIL rows above, then start the session again")

    def s_capture(self, step):
        tape = self.number(step, "measure from the front of the front tyres straight to the box face", "tape_gap")
        r = self.call("capture")
        if not r.get("ok"):
            return self.verdict(step, "capture", False, f"{r.get('error')}: {r.get('detail')}")
        res = r["result"]
        self.out("  " + res["annotation"].replace("\n", "\n  "))
        self.out(f"  JPEG: {res['path']}")
        tag = next((t for t in res["tags"] if t["id"] == 10), None)
        self.verdict(step, "tag 10 in the note", tag is not None)
        if tag and tape is not None:
            cam = tape + 35                     # the camera lens is 35 mm behind the front tyres
            self.verdict(step, f"distance within {CAPTURE_TOL:.0%} of the tape", abs(tag["dist_mm"] - cam) <= CAPTURE_TOL
                         * cam, f"note {tag['dist_mm']} mm, tape {cam:.0f} mm at the lens")
        self.verdict(step, "picture sharp, shows the box and the tag",
                     self.yn(step, "open the JPEG: is it sharp and does it show the box and the tag?", "picture"))

    def s_describe(self, step):
        m = self.mark()
        self.ask(step, "  In the strategist (tmux attach -t car) type:  what do you see?\n  Press Enter here when "
                 "Claude has answered: ", "done")
        calls = self.planner_since(m)
        names = [n for n, a, _ in calls if a]
        self.verdict(step, "Claude called capture_image", "capture_image" in names, " ".join(names))
        moved = [n for n in names if n in ("turn", "arc", "drive", "follow_path", "go_home", "go_to_landmark")]
        self.verdict(step, "nothing moved", not moved, " ".join(moved))
        self.verdict(step, "answer: one or two sentences, mentions the box or the tag, no wrong distances",
                     self.yn(step, "was the answer short, about the box / tag, and right?", "answer"))

    def s_turns_up(self, step):
        for d in (90, -180, 360):
            r = self.move("turn", deg=d)
            res = r.get("result", {})
            self.verdict(step, f"turn {d}: DONE, within {TURN_TOL_DEG:.0f} degrees", r.get("ok") and res.get("kind")
                         == "DONE" and abs(res.get("deg", 999) - d) <= TURN_TOL_DEG, json.dumps(res or r)[:120])

    def s_arc_up(self, step):
        r = self.move("arc", radius_mm=400, deg=360)
        res = r.get("result", {})
        self.verdict(step, "arc: DONE, about 360 degrees", r.get("ok") and res.get("kind") == "DONE"
                     and abs(res.get("deg", 999) - 360) <= 10, json.dumps(res or r)[:160])
        self.verdict(step, "both wheels forward, the left one slower",
                     self.yn(step, "did both wheels turn forward, the left slower?", "wheels"))

    def s_med(self, step):
        r = self.call("turn", deg=90, preset="med")
        self.verdict(step, "med refused (275 mm/s cap)", r.get("error") == "bad_args" and "275" in r.get("detail", ""),
                     r.get("detail", ""))

    def tape_heading(self, step, side="left"):
        f = self.number(step, f"measure from the tape strip to the outside of the FRONT {side} tyre", f"front_{side}")
        r = self.number(step, f"measure from the tape strip to the outside of the REAR {side} tyre", f"rear_{side}")
        return None if f is None or r is None else heading_error(f, r)

    def s_turn_floor(self, step, deg):
        side = "right" if deg == 180 else "left"
        self.out("  Tape strip (60 cm) along the car's left side, touching both left tyres." + (
            " After the turn, measure to the car's RIGHT tyres (they face the strip)." if deg == 180 else "")
            + (" For 90: the second strip, square to the first, is where the left side should end up." if deg == 90
               else ""))
        r = self.move("turn", deg=deg)
        res = r.get("result", {})
        self.verdict(step, f"turn {deg}: DONE", r.get("ok") and res.get("kind") == "DONE", json.dumps(res or r)[:120])
        err = self.tape_heading(step, side)
        self.verdict(step, f"heading within {TURN_TOL_DEG:.0f} degrees", None if err is None else abs(err)
                     <= TURN_TOL_DEG, "" if err is None else f"{err:+.1f} deg by tape, encoders {res.get('deg')}")
        drift = self.number(step, "how far did the middle of the car move from where it started", "drift")
        self.verdict(step, f"drift within {DRIFT_MM} mm", None if drift is None else drift <= DRIFT_MM,
                     "" if drift is None else f"{drift:.0f} mm")

    def s_circle(self, step):
        self.out("  Mark the floor at the outside of the front left tyre, and lay the tape strip along the left "
                 "tyres.")
        r = self.move("arc", radius_mm=400, deg=360)
        res = r.get("result", {})
        self.verdict(step, "circle: DONE", r.get("ok") and res.get("kind") == "DONE", json.dumps(res or r)[:160])
        back = self.number(step, "measure from the start mark to the outside of the front left tyre now", "back")
        self.verdict(step, f"back within {CIRCLE_BACK_MM} mm of the start mark", None if back is None else back
                     <= CIRCLE_BACK_MM, "" if back is None else f"{back:.0f} mm")
        err = self.tape_heading(step)
        self.verdict(step, f"heading within {CIRCLE_HEADING_DEG:.0f} degrees", None if err is None else abs(err)
                     <= CIRCLE_HEADING_DEG, "" if err is None else f"{err:+.1f} deg")
        wide = self.number(step, "the widest point of the circle from the start mark (for the record)", "widest")
        self.note(step, "record", widest_mm=wide)

    def s_look(self, step):
        m = self.mark()
        self.ask(step, "  In the strategist type:  turn 90 degrees left and tell me what you see\n  Press Enter when "
                 "Claude has answered: ", "done")
        calls = self.planner_since(m)
        turns = [r for n, a, r in calls if n == "turn" and a]
        names = [n for n, a, _ in calls if a]
        ok = (len(turns) == 1 and abs(turns[0]["response"]["tool_call"]["args"].get("deg", 0) - 90) <= 5
              and "capture_image" in names and names.index("capture_image") > names.index("turn"))
        self.verdict(step, "one turn of about 90 left, then capture_image", ok, " ".join(names))
        self.verdict(step, "then a short description", self.yn(step, "did Claude describe what it saw?", "answer"))

    def gap_row(self, step, lo_hi, what="gap"):
        g = self.number(step, "measure from the front of the front tyres straight to the box face", what)
        lo, hi = lo_hi
        self.verdict(step, f"front tyres to the box face {lo} to {hi} mm", None if g is None else lo <= g <= hi,
                     "" if g is None else f"{g:.0f} mm")
        return g

    def lost_gap(self, clog):
        """The gap at the last controller tick that still had the camera."""
        last = None
        for line in clog.splitlines():
            if " event=tick " in line and " src=cam" in line and " gap=" in line:
                last = int(line.split(" gap=")[1].split()[0])
        return last

    def s_home(self, step):
        s = self.ready()
        tags = [t for t in s["tags_visible"] if t["id"] == s["home_tag"]]
        if not tags:
            return self.verdict(step, "home tag in view", False, "not in view: turn the car toward it, then s / again")
        m = self.mark()
        r = self.move("go_home")
        res = r.get("result", {})
        self.out(f"  {json.dumps(res or r)[:300]}")
        dock = res.get("dock") or {}
        self.verdict(step, "arrived on the box face, the ToF confirming the gap", r.get("ok") and res.get("arrived")
                     and res.get("face") and res.get("gap_src") == "tof",
                     f"why {res.get('why')}, until_why {dock.get('until_why')}, gap {res.get('gap_mm')} "
                     f"({res.get('gap_src')})")
        clog = self.since(m, "controller.log")
        lg = self.lost_gap(clog)
        self.verdict(step, "tag left the picture at a gap of 550 to 800 mm", None if lg is None else 550 <= lg <= 800,
                     f"last camera gap {lg}")
        ho = [int(x.split("vel_to_ack_ms=")[1].split()[0]) for x in clog.splitlines() if "vel_to_ack_ms=" in x]
        self.verdict(step, "no pause at the handoff (under 400 ms)", bool(ho) and ho[-1] < 400, f"{ho[-1:]} ms")
        self.gap_row(step, DOCK_GAP)

    def s_obstacles(self, step):
        r = self.call("world_state")
        obs = r.get("result", {}).get("obstacles") or []
        text = r.get("result", {}).get("text", "")
        self.out("  " + "\n  ".join(l for l in text.splitlines() if l.startswith(("pose", "front", "obstacles", "  O"))))
        for name, (x, y) in BOXES.items():
            face = (x + 45, y)                  # the near face (boxes 90 deep)
            hit = [o for o in obs if "x_mm" in o and math.dist((o["x_mm"], o["y_mm"]), face) <= OBSTACLE_TOL_MM]
            self.verdict(step, f"box {name} listed within {OBSTACLE_TOL_MM} mm of its near face", bool(hit),
                         f"{[(o['id'], o.get('x_mm'), o.get('y_mm')) for o in obs]}")

    def s_path(self, step):
        s = self.ready()
        if s["pose"]["src"] == "none":
            return self.verdict(step, "pose anchored (the car has seen the tag)", False, "src=none")
        m = self.mark()
        r = self.move("follow_path", waypoints=WAYPOINTS)
        res = r.get("result", {})
        self.out(f"  {json.dumps(res or r)[:300]}")
        rlog = self.since(m, "robotd.log")
        self.verdict(step, "arrived on one curve, no Tier 0", r.get("ok") and res.get("arrived")
                     and " tier0 " not in rlog, f"why {res.get('why') or r.get('error')}")
        self.gap_row(step, PATH_END_GAP, "path_gap")
        side = self.number(step, "measure from the centre line tape to the middle of the car's front, + if the car "
                           "is to its own left of the line", "path_side")
        self.verdict(step, f"{PATH_END_SIDE_MM // 10} cm to the car's left of the line, within 150 mm", None
                     if side is None else abs(side - PATH_END_SIDE_MM) <= 150, "" if side is None else f"{side:+.0f} mm")
        self.verdict(step, "neither tissue box touched or moved", self.yn(step, "were both boxes untouched?", "boxes"))

    def s_path_home(self, step):
        self.ready()
        r = self.move("go_home")
        res = r.get("result", {})
        self.verdict(step, "arrived", r.get("ok") and res.get("arrived"), f"why {res.get('why') or r.get('error')}")
        self.gap_row(step, DOCK_GAP)

    def s_claude(self, step, how):
        self.ready()
        m = self.mark()
        if how == "typed":
            self.ask(step, "  In the strategist type:  go home\n  Press Enter when Claude has finished: ", "done")
        else:
            self.ask(step, "  On the remote say:  go home\n  Press Enter when the remote has read the answer: ", "done")
        calls = self.planner_since(m)
        names = [n for n, a, _ in calls if a]
        self.out(f"  Claude called: {' '.join(n + ('' if a else '(refused)') for n, a, _ in calls)}")
        last_home = max((i for i, n in enumerate(names) if n == "go_home"), default=-1)
        self.verdict(step, "follow_path, then go_home", "follow_path" in names and names.index("follow_path") < last_home)
        rlog = self.since(m, "robotd.log")
        self.verdict(step, "no Tier 0", " tier0 " not in rlog)
        gh = [r for n, a, r in calls if n == "go_home" and a]
        arrived = bool(gh) and '"arrived": true' in gh[-1]["result"]["detail"]
        self.verdict(step, "go_home arrived", arrived)
        if how == "voice":
            said = [l for l in self.since(m, "voice.log").splitlines() if "say event=speak" in l]
            spoke = "speak" in names and names.index("speak") < names.index("follow_path") if "follow_path" in names \
                else False
            self.verdict(step, "Claude spoke the plan before the path", spoke, said[0].split('text="')[1].split('"')[0]
                         if said else "(voice.log has no speak line)")
        else:
            self.verdict(step, "Claude wrote its plan in one sentence first",
                         self.yn(step, "did Claude write a one-sentence plan before moving?", "plan"))
        self.verdict(step, "neither tissue box touched or moved", self.yn(step, "were both boxes untouched?", "boxes"))
        self.gap_row(step, DOCK_GAP)

    # ---------------- running ----------------
    def change(self, sid, prev, setup):
        """CHANGE banner when surface, power or props differ from the step before (or on a resume); waits."""
        where, surface, power, props = setup
        if prev is None:
            what = [f"car {where}", f"surface: {surface}", f"Pi power: {power}", f"props: {props}"]
        else:
            what = [f"{label}: {a} -> {b}" for label, a, b in (("surface", prev[1], surface), ("Pi power", prev[2],
                    power), ("props", prev[3], props)) if a != b]
            if not what:
                return
            what.append(f"then the car {where}")
        self.out("\n  " + "!" * 70)
        self.out(f"  CHANGE before {sid}" + (" (resuming here: set up for this step)" if prev is None else ""))
        for w in what:
            self.out(f"    {w}")
        self.note(sid, "change", what="; ".join(what))
        if prev is not None and prev[2] != power:
            self.out("    The Pi's supply changes: this ends the session. q here, sudo shutdown now, change it, boot,")
            self.out(f"    demo_up.sh, then: python3 pi/tools/demo2_session.py --from {sid}")
        self.out("  " + "!" * 70)
        self.ask(sid, "  Press Enter when that is done (q to stop): ", "change")
        if prev is not None and prev[2] != power:
            raise Quit(f"power change before {sid}: resume with --from {sid}")

    def run(self, start=None):
        steps = self.steps()
        ids = [s[0] for s in steps]
        first = ids.index(start) if start else 0
        prev = None
        for sid, setup_key, moves, watch, fn in steps[first:]:
            setup = SETUPS[setup_key]
            self.out(f"\n=== {sid}")
            if prev is not None or start:       # a fresh start has just printed the setup card
                self.change(sid, prev, setup)
            prev = setup
            where, surface, power, props = setup
            self.out(f"  SETUP: car {where}. Surface: {surface}. Pi power: {power.split(' (')[0]}. Props: {props}.")
            self.out(f"  NEXT:  {moves}")
            self.out(f"  WATCH: {watch}")
            a = self.ask(sid, "  Enter to go, s to skip, q to stop: ", "go").lower()
            if a == "s":
                self.verdict(sid, "step", None, "skipped")
                continue
            if self.before_step:
                self.before_step(sid)
            self.note(sid, "start", setup=setup_key)
            try:
                fn(sid)
            except Quit:
                raise
            except Exception as e:              # noqa: BLE001 - a bad reply must not end the session silently
                self.verdict(sid, "step ran", False, f"{type(e).__name__}: {e}")
            self.note(sid, "end", results=",".join(self.results.get(sid, [])))

    def summary(self):
        self.out("\n=== summary")
        allok = True
        for sid, rows in self.results.items():
            st = "FAIL" if "FAIL" in rows else ("SKIPPED" if all(r == "SKIPPED" for r in rows) else "PASS")
            allok &= st != "FAIL"
            self.out(f"  {st:8s} {sid}")
        self.out(f"  log: {self.run_dir / 'session.log'}")
        return allok


def main(argv=None, ask=console_ask, runs_dir=None, out=print, before_step=None, probes=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ids = [s[0] for s in Session.steps(Session.__new__(Session))]
    ap.add_argument("--from", dest="start", choices=ids, default=None, help="start at this step")
    ap.add_argument("--state-dir", default=str(STATE_DIR), help="robotd's state folder (default ~/robot_state)")
    ap.add_argument("--tag", default=TAG)
    a = ap.parse_args(argv)
    state = Path(a.state_dir)
    if not (state / SOCKET_NAME).exists():
        out(f"robotd is not running (no {state / SOCKET_NAME}): start pi/tools/demo_up.sh first")
        return 2
    run_id, run_dir = new_run(a.tag, {"tool": "demo2_session", "args": vars(a)}, frames=False,
                              runs_dir=runs_dir or RUNS_DIR)
    out(f"run_id={run_id}  log={run_dir / 'session.log'}")
    ses = Session(Client(state / SOCKET_NAME, timeout_s=120), ask, run_dir, state, out, before_step, probes)
    if a.start:
        out(f"Setup card: {SHEET}")
    else:
        out("\n=== setup card (docs/demo2_test_sheet.md)\n" + setup_card())
    try:
        s = ses.status()
        out(f"robotd {s['run_id']}: mode {s['mode']}, fw {s['fw']}, home tag {s['home_tag']}, camera "
            f"{'on' if s['camera'] else 'OFF'}")
        ses.note("-", "session_start", start=a.start or ids[0], robotd_run=s["run_id"])
        ses.run(a.start)
    except Quit as e:
        if str(e):
            out(f"\nSTOPPED: {e}")
        ses.note("-", "session_quit", why=str(e) or "q")
    except KeyboardInterrupt:
        ses.stopper.call("stop", why="session_ctrl_c")
        out("\nInterrupted (STOP sent)")
    ok = ses.summary()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
