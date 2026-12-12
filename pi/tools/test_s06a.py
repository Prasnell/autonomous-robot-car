#!/usr/bin/env python3
"""Laptop-level test for s06a_speed.py and check_s06a.py against the fake ESP32. No hardware.

  up         wheels-up sweep with the stall test: every criterion passes
  floor      floor sweep (floor thresholds, stall test optional): every criterion passes
  oscillate  the fake's controller with Kp 2.0 instead of 0.10: "no oscillation" fails
  weak side  open loop with the right wheel 25% weak: the presets fail
  no stall   the fake's STALL time raised to 5 s: "stall detected" fails

Run: python3 pi/tools/test_s06a.py   (about 2.5 minutes)
"""

import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s06a  # noqa: E402
import s06a_speed  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402

failures = []
CR = check_s06a.load_criteria()


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def sweep(surface, fake_kw=None, patch=None, extra=()):
    saved = {k: getattr(fe, k) for k in (patch or {})}
    for k, v in (patch or {}).items():
        setattr(fe, k, v)
    fake = fe.FakeEsp32(**(fake_kw or {}))

    def ask(prompt):
        print(prompt)
        if "hold the LEFT REAR" in prompt or "Holding it" in prompt:
            t = time.monotonic() - fake.t0
            fake.scene.wheel_stalls.append((t, t + 3.0, "L"))
        return ""
    try:
        with tempfile.TemporaryDirectory() as runs:
            s06a_speed.main(["--surface", surface, "--port", fake.port, "--hold", "2", *extra], ask=ask, runs_dir=runs)
            text = next(Path(runs).glob("*-s06a/bridge.log")).read_text()
    finally:
        fake.close()
        for k, v in saved.items():
            setattr(fe, k, v)
    rep = check_s06a.analyze(text, CR)
    return rep, {n.split("] ", 1)[1]: (ok, d) for n, ok, d in rep.rows}


def main():
    rep, _ = sweep("up")
    print(rep.text())
    check("up: ALL PASS", rep.passed)

    rep, rows = sweep("floor")
    print(rep.text())
    check("floor: ALL PASS (stall optional)", rep.passed and "not run" in rows["stall detected"][1])

    _, rows = sweep("up", patch={"SPD_KP": 2.0}, extra=("--no-stall",))
    check("oscillating controller: no oscillation fails", not rows["no oscillation"][0], rows["no oscillation"][1])

    _, rows = sweep("up", fake_kw={"speed_control": False, "gains": (1.0, 0.75)}, extra=("--no-stall",))
    bad = [n for n in check_s06a.PRESETS if not rows[f"preset {n}"][0]]
    check("weak side, open loop: presets fail", len(bad) >= 2, f"failed: {bad}")

    _, rows = sweep("up", patch={"STALL_MS": 5000, "STALL_SLOW_MS": 5000})
    check("no STALL from the firmware: stall detected fails", not rows["stall detected"][0], rows["stall detected"][1])

    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
