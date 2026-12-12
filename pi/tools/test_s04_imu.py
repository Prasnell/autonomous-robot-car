#!/usr/bin/env python3
"""Laptop-level test for s04_imu.py and check_s04.py against the fake ESP32 (IMU model, fw 2.2.1). No hardware.

The prompts are answered by a script that does what your hands would: "turn:<deg>" turns the fake car's body by hand
over 1 s (the gyro sees it, the encoders do not), "hand:<mm>" puts a target that far in front of the ToF until
"hand_off". Short drift and timing phases (criteria overridden), the thresholds otherwise as in exit_criteria.yaml.

  full run       every check passes
  scale error    the gyro reads 2% high: 90s pass (1.8 deg), the 360 fails (7.2 deg), stops at 4_turns
  bias           0.05 deg/s left in the gyro: 3 deg/min, stops at 4_drift
  IMU expensive  POLL ON adds 10 ms of ToF data age: 4_timing fails on that row only
  no IMU         the scan finds 0x33 only: stops at 4_scan
  IMU slows loop POLL ON adds 10 ms to the longest control cycle gap: 4_timing fails on that row only
  target moved   the target comes 80 mm closer during the creep move: Tier 0 stops it, and the row is SKIPPED,
                 target moved, repeat, not FAIL; the near step still runs and passes
  no min=        the same full-run log with min= taken out of every EVT TIER0 (fw 2.2.0) judges the same
  resume         --from 4_timing: CHANGE banner for the stand, both steps pass; check_s04 on both runs takes
                 each step from the newest run that has it

Run: python3 pi/tools/test_s04_imu.py   (about 4 minutes)
"""

import contextlib
import io
import re
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s04  # noqa: E402
import s04_imu  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402

failures = []
CR = check_s04.load_criteria()
CR.update(drift_minutes=0.25, timing_flush_s=1, timing_window_s=6)


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def scripted(fake, move_in=None):
    """move_in: (prompt key, mm): from 0.5 s after that prompt (after the range recheck) the target is that far."""
    hand = []

    def ask(prompt, key):
        print(prompt + " <" + key + ">")
        t = time.monotonic() - fake.t0
        if key.startswith("turn:"):
            fake.scene.hand_turns.append((t, t + 1.0, float(key.split(":")[1])))
            time.sleep(1.3)
        elif key.startswith("hand:"):
            for o in hand:
                fake.scene.obstacles.remove(o)
            hand.clear()
            o = (t, 1e9, int(key.split(":")[1]), 2, 5)
            fake.scene.obstacles.append(o)
            hand.append(o)
            time.sleep(0.3)
        elif key == "hand_off":
            for o in hand:
                fake.scene.obstacles.remove(o)
            hand.clear()
        elif move_in and key == move_in[0]:                 # a hand pushes the target in while the wheels spin
            for o in hand:
                fake.scene.obstacles.remove(o)
                fake.scene.obstacles.append((o[0], t + 0.5, *o[2:]))
            o = (t + 0.5, 1e9, move_in[1], 2, 5)
            fake.scene.obstacles.append(o)
            hand[:] = [o]
        return "y" if key.startswith("yn:") else ""
    return ask


def session(extra=(), runs=None, move_in=None, **fake_kw):
    fake = fe.FakeEsp32(fe.Scene(on_stand=True), **fake_kw)
    buf = io.StringIO()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            runs = runs or tmp
            before = set(Path(runs).glob("*-s04"))
            with contextlib.redirect_stdout(buf):
                rc = s04_imu.main(["--port", fake.port, "--drift-minutes", str(CR["drift_minutes"]), *extra],
                                  ask=scripted(fake, move_in), runs_dir=runs, cr=CR)
            new = sorted(set(Path(runs).glob("*-s04")) - before)
            text = (new[-1] / "bridge.log").read_text()
    finally:
        fake.close()
    return rc, check_s04.analyze(text, CR), text, buf.getvalue()


def st(rep, part):
    return [r.status for r in rep.rows if part in r.name]


def main():
    rc, rep, text, out = session()
    print(rep.text())
    check("full run: exit 0, every row PASS", rc == 0 and rep.passed)
    check("full run: EVT TIER0 carries min=", " TIER0 " in text and all(" min=" in ln for ln in text.splitlines()
                                                                      if " TIER0 " in ln))
    old = re.sub(r" min=\d+", "", text)
    rep2 = check_s04.analyze(old, CR)
    check("no min= (fw 2.2.0 EVT TIER0): the same log judges the same", " min=" not in old
          and [(r.name, r.status) for r in rep2.rows] == [(r.name, r.status) for r in rep.rows])
    check("full run: setup card, SETUP before each step, one CHANGE (table to stand)",
          out.startswith("```") and out.count("  SETUP: car") == 5 and out.count("CHANGE before") == 1
          and "CHANGE before 4_timing" in out, f"{out.count('  SETUP: car')} SETUP, {out.count('CHANGE before')} CHANGE")
    check("full run: the IMU address is printed for CLAUDE.md", "The IMU answers at 0x6A" in out)
    check("full run: turn rows printed right after each turn, before the next prompt",
          out.index("PASS    4 turn 90 left") < out.index("<turn:-90>") < out.index("PASS    4 turn 90 right"))

    rc, rep, _, _ = session(gyro_scale=1.02)
    check("scale error: 90 left and right PASS, 360 FAIL, exit 1",
          rc == 1 and st(rep, "turn 90 left") == ["PASS"] and st(rep, "turn 90 right") == ["PASS"]
          and st(rep, "turn 360") == ["FAIL"], str([(r.name, r.status) for r in rep.rows if "turn" in r.name]))
    check("scale error: stopped there, timing NOT RUN", st(rep, "4_timing") == ["NOT RUN"])

    rc, rep, _, _ = session(gyro_bias_dps=0.05)
    r = next(r for r in rep.rows if r.name == "4 drift rate")
    check("bias 0.05 deg/s: drift rate FAIL (about 3 deg/min), stopped before the turns",
          rc == 1 and r.status == "FAIL" and st(rep, "4_turns") == ["NOT RUN"], r.detail)

    rc, rep, _, _ = session(imu_cost={**fe.IMU_COST, "tam": 10})
    bad = [r.name for r in rep.rows if r.status == "FAIL"]
    check("IMU expensive: only the ToF data age mean row fails", rc == 1 and bad == ["4 ToF data age mean"], str(bad))

    rc, rep, _, _ = session(imu_cost={**fe.IMU_COST, "lgx": 10})
    bad = [r.name for r in rep.rows if r.status == "FAIL"]
    check("IMU slows the loop by 10 ms: only the control cycle gap max row fails", rc == 1
          and bad == ["4 control cycle gap max"], str(bad))

    rc, rep, _, out = session(("--from", "4_tier0"), move_in=("go:4_tier0:creep", 150))
    r = next((r for r in rep.rows if r.name.startswith("4 Tier 0 creep VEL, target at")), None)
    check("target moved in during creep: row SKIPPED target moved, repeat; no FAIL; near PASS; printed at once",
          r is not None and r.status == "SKIPPED" and r.detail.startswith("target moved, repeat")
          and "TIER0" in r.detail and not [x for x in rep.rows if x.status == "FAIL"]
          and st(rep, "target under") == ["PASS"] and "TARGET MOVED" in out and rc == 1, r.line() if r else "no row")

    rc, rep, _, _ = session(imu=False)
    bad = [r.name for r in rep.rows if r.status == "FAIL"]
    check("no IMU: the scan's IMU rows fail, nothing after it ran", rc == 1 and "4 I2C scan: IMU" in bad
          and "4 I2C scan: ToF" not in bad and st(rep, "4_drift") == ["NOT RUN"], str(bad))

    with tempfile.TemporaryDirectory() as runs:
        session(runs=runs, gyro_scale=1.02)                       # stops at 4_turns
        rc, rep, _, out = session(("--from", "4_timing"), runs=runs)
        logs = [p.read_text() for p in sorted(Path(runs).glob("*-s04/bridge.log"))]
    check("resume --from 4_timing: CHANGE banner for the stand, no FAIL, the earlier steps NOT RUN with a hint",
          "resuming here" in out and not [r for r in rep.rows if r.status == "FAIL"] and st(rep, "4_scan") == ["NOT RUN"]
          and "check_s04.py <the earlier run>" in out)
    both = check_s04.analyze(logs, CR)
    check("resume: check_s04 on both runs takes each step from the newest run that has it, 360 still FAIL",
          st(both, "turn 360") == ["FAIL"] and st(both, "4 Tier 0 fast") == ["PASS"]
          and st(both, "4 ToF data age mean") == ["PASS"])

    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
