#!/usr/bin/env python3
"""Tests pi/tools/demo2_session.py against the fake ESP32 and the simulated room (robotd in a thread, raised home
tag 10 on its box, the two tissue boxes from part 4 on). No hardware, never /dev/ttyAMA0, never ~/robot_state.

The answers a person would type come from the simulated car's true pose: the tape gap to the box face, the drift,
the heading. The Claude steps are stood in for by the same control calls plus planner/1 records, as the MCP server
would write them. git, demo_status.sh and vcgencmd are stood in for (PROBES_OK). Checks: the setup card prints
first, every step has its SETUP line and a CHANGE banner comes exactly where the surface or the props change, every
step is in the sheet's step table, every step PASSes on a good run, the log has every step and reading, --from
resumes with the step's setup as a CHANGE, a wrong tape reading FAILs its row at once, a preflight FAIL ends the
session, a power change ends it with the --from line, and q ends the session cleanly with a summary.

Run: ~/venvs/robot/bin/python pi/tools/test_demo2_session.py    (about 3 minutes)
"""

import json
import math
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "sim"))
sys.path.insert(0, str(HERE))
import demo2_session as ds  # noqa: E402
from test_demo2 import test_yaml  # noqa: E402
from test_go_to_tag import Rig  # noqa: E402

from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.wheels import front_mm  # noqa: E402
from sim.sim_car import home_scene  # noqa: E402
from sim.sim_world import Box  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


PROBES_OK = {"git": lambda: {"branch": "demo2", "commit": "abc1234", "behind": 0},
             "demo_status": lambda: (True, "robotd         up: mode REMOTE"),
             "power": lambda: {"throttled": "0x0", "ext5v": "4.88", "max_ma": "3000"}}


def front_gap(pose):
    return pose[0] + front_mm() * math.cos(math.radians(pose[2]))


class Person:
    """Answers the session's questions from the simulated truth."""

    def __init__(self, rig, client, bad=None, quit_at=None):
        self.rig, self.c, self.bad, self.quit_at = rig, client, bad or {}, quit_at
        self.start = None
        self.asked = []
        self.prompts = []

    def truth(self):
        return self.rig.sim.truth[:]

    def planner(self, name, args, r):
        run = Path(self.c.call("status")["result"]["run_dir"])
        rec = {"schema": "planner/1", "response": {"tool_call": {"name": name, "args": args}},
               "validation": {"accepted": bool(r.get("ok"))},
               "result": {"detail": json.dumps(r.get("result") if r.get("ok") else r.get("detail"))}}
        with open(run / "planner.jsonl", "a") as f:
            f.write(json.dumps(rec) + "\n")

    def claude(self, *calls):
        for name, op, args in calls:
            r = self.c.call(op, **args)
            self.planner(name, args, r)

    def __call__(self, prompt, key):
        self.asked.append(key)
        self.prompts.append(prompt)
        step, k = key.split(":", 1)
        if key in self.bad:
            a = self.bad[key]
        elif k == "go":
            a = "q" if step == self.quit_at else ""
            self.start = self.truth()
        elif k in ("tape_gap", "gap", "path_gap"):
            a = f"{front_gap(self.truth()):.0f}"
        elif k.startswith(("front_", "rear_")):
            a = "100"                           # the fake turns true: parallel again
        elif k in ("drift", "back"):
            a = f"{math.dist(self.truth()[:2], self.start[:2]):.0f}"
        elif k == "widest":
            a = "900"
        elif k == "path_side":
            p = self.truth()
            a = f"{-(p[1] + front_mm() * math.sin(math.radians(p[2]))):.0f}"   # car's left of the line
        elif k == "done" and step == "p2_describe":
            self.claude(("capture_image", "capture", {}))
            a = ""
        elif k == "done" and step == "p1f_look":
            self.claude(("turn", "turn", {"deg": 90}), ("capture_image", "capture", {}))
            a = ""
        elif k == "done" and step.startswith("p4"):
            self.claude(("get_world_state", "world_state", {}),
                        ("follow_path", "follow_path", {"waypoints": ds.WAYPOINTS}), ("go_home", "go_home", {}))
            if step == "p4_voice":
                self.planner("speak", {"text": "I'll go right of the first box, then dock."}, {"ok": True,
                                                                                               "result": {"queued": True}})
                run = Path(self.c.call("status")["result"]["run_dir"])
                lines = (run / "planner.jsonl").read_text().splitlines()
                lines.insert(-3, lines.pop())   # the speak record before the follow_path, as Claude does it
                (run / "planner.jsonl").write_text("\n".join(lines) + "\n")
            a = ""
        elif k in ("picture", "answer", "wheels", "boxes", "plan", "on_bank"):
            a = "y"
        elif k == "lipo_v":
            a = "11.8"
        elif k == "bank_pct":
            a = "75"
        else:
            a = ""
        print(prompt + a)
        return a


def place(rig, step):
    """The car where the test sheet puts it for each step."""
    start = {"p0_preflight": (1500 + 205, 0, 180), "p2_capture": (1500 + 205, 0, 180),
             "p2_home1": (2500 + 205, 0, 180), "p2_home2": (2700, 60, 165), "p2_home3": (2700, -60, -165),
             "p3_obstacles": (3205, 0, 180), "p4_typed": (3205, 0, 180), "p4_voice": (3205, 0, 180)}
    if step.startswith("p1"):
        pose = (2000, 600, 90)                  # open floor, facing away from everything
    else:
        pose = start.get(step)
    if step == "p3_obstacles":
        rig.world.boxes += [Box(x, y, name=f"box{n}") for n, (x, y) in ds.BOXES.items()]
    if pose:
        rig.fake.pose = list(pose)
        rig.sim.truth = list(pose)
        time.sleep(2.0)                         # carried: the pose filter restarts its median and re-anchors robotd's
                                                # pose after STILL_MIN sightings (2026-10-27; was 1.2 s, one sighting)


def session(tmp, argv=(), probes=None, **person_kw):
    hb, hp = home_scene()
    rig = Rig(tmp, (1705, 0, 180), tags={10: hp}, tags_yaml=test_yaml(tmp), boxes=hb)
    c = Client(rig.state / SOCKET_NAME, timeout_s=120)
    person = Person(rig, c, **person_kw)
    lines = []

    def out(s=""):
        print(s)
        lines.append(s)
    code = ds.main(["--state-dir", str(rig.state), *argv], ask=person, runs_dir=Path(tmp) / "sess", out=out,
                   before_step=lambda sid: place(rig, sid), probes={**PROBES_OK, **(probes or {})})
    rig.close()
    run = next((Path(tmp) / "sess").glob("*-demo2s"))
    return code, "\n".join(lines), run, person


def power_change():
    """A step whose Pi power differs from the one before ends the session with the --from line."""
    lines = []
    ses = ds.Session.__new__(ds.Session)
    ses.out, ses.note, ses.ask = lines.append, lambda *a, **k: None, lambda *a: ""
    a = ("on the stand", "stand", "wall power", "home box")
    b = ("on the floor", "floor", "power bank", "home box")
    try:
        ses.change("p1f_turn90", a, b)
        return False, "\n".join(lines)
    except ds.Quit as e:
        return "--from p1f_turn90" in "\n".join(lines) and "sudo shutdown now" in "\n".join(lines), str(e)


def main():
    n = len(ds.Session.steps(ds.Session.__new__(ds.Session)))
    sheet = ds.SHEET.read_text()
    table = [l for l in sheet.split("## Setup card", 1)[-1].split("\n## ", 1)[0].splitlines() if l.startswith("| `p")]
    missing = [sid for sid, *_ in ds.Session.steps(ds.Session.__new__(ds.Session)) if not any(f"`{sid}`" in l
                                                                                               for l in table)]
    check("every step is in the setup card's step table", not missing and len(table) == n, f"missing {missing}")
    ok, detail = power_change()
    check("a power change shows the shutdown and --from lines, then ends the session", ok, detail)

    with tempfile.TemporaryDirectory() as tmp:
        code, out, run, person = session(tmp)
        log = (run / "session.log").read_text()
        recs = [json.loads(l) for l in (run / "session.jsonl").read_text().splitlines()]
    summary = out.split("=== summary", 1)[-1]
    fails = [l for l in out.splitlines() if l.strip().startswith("FAIL")]
    check("full session: every step PASSes, exit 0", code == 0 and "FAIL" not in summary
          and summary.count("PASS") == n, "\n".join(fails))
    check("full session: the setup card prints before the first step", "=== setup card" in out and "Room" in
          out.split("=== p0_preflight")[0])
    check("full session: SETUP, NEXT and WATCH before every step", out.count("  SETUP:") == out.count("  NEXT:")
          == out.count("  WATCH:") == n)
    changes = [l.split("CHANGE before ")[1] for l in out.splitlines() if "CHANGE before " in l]
    check("full session: CHANGE only stand to floor (p1f_turn90) and the tissue boxes (p3_obstacles)",
          changes == ["p1f_turn90", "p3_obstacles"], f"{changes}")
    check("full session: the CHANGE waits for Enter", sum(k.endswith(":change") for k in person.asked) == 2)
    check("full session: preflight asks for both batteries", "p0_preflight:lipo_v" in person.asked
          and "p0_preflight:bank_pct" in person.asked)
    check("full session: the exact tape wording is asked", any("measure from the front of the front tyres straight to "
                                                               "the box face" in p for p in person.prompts))
    check("full session: one log, every step's start and end, every reading", log.count("event=start") == n
          and log.count("event=end") == n and "key=gap" in log and any(r["event"] == "row" for r in recs))

    with tempfile.TemporaryDirectory() as tmp:
        code, out, run, person = session(tmp, ["--from", "p2_home1"], bad={"p2_home1:gap": "160"},
                                         quit_at="p2_home3")
        log = (run / "session.log").read_text()
    check("--from p2_home1: starts there (no p0 / p1 steps), its setup shown as a CHANGE", "=== p2_home1" in out
          and "=== p0_preflight" not in out and "=== p1" not in out and "CHANGE before p2_home1 (resuming" in out)
    check("a tape gap of 160 mm FAILs that row at once", "FAIL  front tyres to the box face 50 to 100 mm: 160 mm" in out)
    check("q at p2_home3 ends cleanly with a summary, exit 1 (a FAIL)", code == 1 and "=== summary" in out
          and "=== p3_obstacles" not in out and "session_quit" in log)

    with tempfile.TemporaryDirectory() as tmp:
        code, out, run, person = session(tmp, probes={"git": lambda: {"branch": "main", "commit": "abc1234",
                                                                       "behind": 0}}, bad={"p0_preflight:lipo_v": "10.9"})
    check("preflight on the wrong branch with a low LiPo: both FAIL, the session ends there, exit 1", code == 1
          and "FAIL  branch demo2: main" in out and "FAIL  LiPo at least 11.1 V: 10.90 V" in out
          and "=== p1u_turns" not in out and "preflight failed" in out)
    print()
    print("ALL OK" if not failures else f"{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
