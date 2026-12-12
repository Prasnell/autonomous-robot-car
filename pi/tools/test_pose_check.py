#!/usr/bin/env python3
"""Tests for pi/tools/pose_check.py against the fake ESP32, robotd and simulated tag 10 (test_go_to_tag.py's Rig).
No hardware, never /dev/ttyAMA0, voice off.

  near     the car at tape 1500 (rear axle 1705), the ESP32 booted at (0, 0, 0): the anchor comes, x / y / h within
           the limits, steady: PASS, exit 0, the yaw spread line printed
  far      tape 3000: no anchor (the tag past anchor_max_mm), the heading stays unknown with heading=too_far: PASS
  wrong    the car at tape 1500 but --dist 1300 given: x off by 200: FAIL, exit 1
  carry    the floor gate: anchored at tape 1500 (PASS), then the car carried square to tape 3000 with robotd still
           running: pose_check --dist 3000 judges the gyro-carried heading and the position fix at it, says
           "heading: anchored (carried)", and waits for a fix after it started (x 3205 within 80): PASS. The same
           carry with --dist 2800 FAILs on x
  replay   tonight's 3 m sightings (run 20261031-090800, which anchored 13 deg off): PASS with the heading unknown

Run: ~/venvs/robot/bin/python pi/tools/test_pose_check.py
"""

import contextlib
import io
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PI = HERE.parent
sys.path.insert(0, str(PI))
sys.path.insert(0, str(PI / "sim"))
sys.path.insert(0, str(HERE))
import pose_check  # noqa: E402
from test_go_to_tag import Rig  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def run(rig, *args):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = pose_check.main(["--state-dir", str(rig.state), "--wait", "12", "--gap", "2", *args])
    return code, out.getvalue()


def rig_for(tmp, tape, **kw):
    yaml_path = Path(tmp) / "tags.yaml"
    yaml_path.write_text((PI / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    rig = Rig(tmp, (tape + 205, 0, 180), boot_pose=(0, 0, 0), tags={10: (0, 0, 0)}, tags_yaml=yaml_path, **kw)
    if rig.sim is not None:
        rig.sim.dist_noise, rig.sim.bearing_noise, rig.sim.theta_noise = 0.003, 0.05, 1.0
    return rig


def main():
    with tempfile.TemporaryDirectory() as tmp:
        rig = rig_for(tmp, 1500)
        try:
            code, out = run(rig, "--dist", "1500")
            print(out)
            check("near: tape 1500, anchored: PASS, exit 0, the yaw spread and the anchor line printed",
                  code == 0 and "RESULT: PASS" in out and "middle 7 spread" in out and "heading: anchored" in out
                  and "stationary_anchor" in out, out.strip().splitlines()[-1])
            code, out = run(rig, "--dist", "1300")
            check("wrong: the car at tape 1500, --dist 1300: FAIL on x, exit 1",
                  code == 1 and "FAIL  x read 1" in out and "RESULT: FAIL" in out, out.strip().splitlines()[-1])
            rig.world.truth.carry((3000 + 205, 0, 180))     # lifted and set down square at the 3.0 m mark
            code, out = run(rig, "--dist", "3000")
            print(out)
            check("carry: robotd not restarted, carried to tape 3000: heading anchored (carried), a position fix after "
                  "the check began, x / y / h within the limits: PASS, exit 0",
                  code == 0 and "heading: anchored (carried" in out and "tag fix since the check began" in out
                  and "RESULT: PASS" in out and "PASS  h read 2" in out, out.strip().splitlines()[-1])
            code, out = run(rig, "--dist", "2800")
            check("carry: the same car with --dist 2800: FAIL on x, exit 1",
                  code == 1 and "FAIL  x read 1" in out, out.strip().splitlines()[-1])
        finally:
            rig.close()
    with tempfile.TemporaryDirectory() as tmp:
        rig = rig_for(tmp, 3000)
        try:
            code, out = run(rig, "--dist", "3000")
            print(out)
            check("far: tape 3000: no anchor, heading unknown (too_far): PASS, exit 0",
                  code == 0 and "heading: unknown" in out and "RESULT: PASS" in out and "heading=too_far" in out,
                  out.strip().splitlines()[-1])
        finally:
            rig.close()
    from sim.sim_tags import ReplayTagSource
    fx = json.loads((PI / "sim" / "recorded" / "anchor_20261031.json").read_text())
    rows = fx["runs"]["20261031-090800-demo"]["sightings"]
    with tempfile.TemporaryDirectory() as tmp:
        rig = rig_for(tmp, 3000, source=lambda clock: ReplayTagSource(clock, rows))
        try:
            code, out = run(rig, "--dist", "3000")
            print(out)
            check("replay: tonight's 3 m sightings (anchored 13 deg off on the car): PASS with the heading unknown, the "
                  "spread printed over 3 deg", code == 0 and "heading: unknown" in out and "RESULT: PASS" in out,
                  out.strip().splitlines()[-1])
        finally:
            rig.close()
    print()
    print("ALL OK" if not failures else f"{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
