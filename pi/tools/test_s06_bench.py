#!/usr/bin/env python3
"""Laptop-level test for s06_bench.py and check_s06.py against the fake ESP32. No hardware.

The prompts are answered by a script that changes the fake's scene the way your hand would: "hand:<mm>"
puts something that far in front of the ToF until "hand_off", "stall:L" / "stall:R" holds that wheel.

  full run       every bench check passes, the floor-only criteria are NOT RUN
  answer n       "all four wheels forward?" answered n: stops after 6a_signs, later checks NOT RUN
  no scaling     the fake's Tier 0 latency set to 0 (t0 fast 175): stops at 6d_scale
  bad DOCK       the fake's DOCK threshold set to 150: stops at 6d_hand_near
  from 6d        --from 6d, then check_s06 with both runs: each check from the run that has it
  target moved   --from 6c_until, target out of range before the 6d_hand_far creep move: that move SKIPPED
                 (nothing sent), no FAIL, the run goes on to the end, NOT PASSED
  pushed in      --from 6c_until, the target comes 80 mm closer during the creep move: Tier 0 stops it,
                 the row is SKIPPED, target moved, repeat (not FAIL), and the run goes on to the end
  dragging       --from 6a_stall with each held wheel dragging at 4% of its speed: STALL in time, and each
                 wheel's PASS printed before the next prompt

Run: python3 pi/tools/test_s06_bench.py   (about 6 minutes)
"""

import contextlib
import io
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s06  # noqa: E402
import s06_bench  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402

failures = []
CR = check_s06.load_criteria()


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class Tee:
    """stdout to the console and to a buffer, so the test can check the order of what was printed."""

    def __init__(self, buf):
        self.buf, self.out = buf, sys.stdout

    def write(self, s):
        self.buf.write(s)
        return self.out.write(s)

    def flush(self):
        self.out.flush()


def scripted(fake, answers=None, drag=None, move_away=None, move_in=None):
    hand = []

    def ask(prompt, key):
        print(prompt + " <" + key + ">")
        t = time.monotonic() - fake.t0
        if key.startswith("hand:"):
            for o in hand:
                fake.scene.obstacles.remove(o)
            hand.clear()
            o = (t, 1e9, int(key.split(":")[1]), 2, 5)
            fake.scene.obstacles.append(o)
            hand.append(o)
            time.sleep(0.3)                         # a fresh ToF frame with the hand in it
        elif key == "hand_off":
            for o in hand:
                fake.scene.obstacles.remove(o)
                fake.scene.obstacles.append((o[0], t, *o[2:]))
            hand.clear()
            time.sleep(0.3)
        elif key == move_away:                       # the target slides back out of range before this move
            for o in hand:
                fake.scene.obstacles.remove(o)
                fake.scene.obstacles.append((o[0], t, *o[2:]))
                far = (t, 1e9, 600, *o[3:])
                fake.scene.obstacles.append(far)
            hand[:] = [far]
            time.sleep(0.3)
        elif move_in and key == move_in[0]:          # a hand pushes the target in after the recheck, wheels spinning
            for o in hand:
                fake.scene.obstacles.remove(o)
                fake.scene.obstacles.append((o[0], t + 0.5, *o[2:]))
            near = (t + 0.5, 1e9, move_in[1], 2, 5)
            fake.scene.obstacles.append(near)
            hand[:] = [near]
        elif key.startswith("stall:"):
            fake.scene.wheel_stalls.append((t, t + 2.5, key.split(":")[1], *([drag] if drag is not None else [])))
        if key.startswith("yn:"):
            return (answers or {}).get(key[3:], "y")
        return ""
    return ask


def bench(patch=None, answers=None, extra=(), runs=None, drag=None, move_away=None, move_in=None):
    saved = {k: getattr(fe, k) for k in (patch or {})}
    for k, v in (patch or {}).items():
        setattr(fe, k, v)
    fake = fe.FakeEsp32(fe.Scene(on_stand=True))     # wheels up on a stand: the gyro sees no turn (fw 2.2.0)
    try:
        tmp = None
        if runs is None:
            tmp = tempfile.TemporaryDirectory()
            runs = tmp.name
        before = set(Path(runs).glob("*-s06"))
        rc = s06_bench.main(["--port", fake.port, *extra], ask=scripted(fake, answers, drag, move_away, move_in),
                             runs_dir=runs)
        new = sorted(set(Path(runs).glob("*-s06")) - before)
        text = (new[-1] / "bridge.log").read_text()
        if tmp:
            tmp.cleanup()
    finally:
        fake.close()
        for k, v in saved.items():
            setattr(fe, k, v)
    rep = check_s06.analyze(text, CR)
    return rc, rep, text


def status(rep, name_part):
    return [r.status for r in rep.rows if name_part in r.name]


def main():
    rc, rep, _ = bench()
    print(rep.text())
    check("full run: exit 0, ALL BENCH CHECKS PASS", rc == 0 and rep.passed)
    floor = [r for r in rep.rows if r.name.startswith("floor ")]
    check("full run: every floor-only criterion listed as NOT RUN", floor and all(r.status == "NOT RUN" for r in floor),
          f"{len(floor)} rows")

    rc, rep, _ = bench(answers={"fwd_wheels": "n"})
    later = [r for r in rep.rows if r.name.startswith("6c") or r.name.startswith("6d")]
    check("answer n: stops at 6a_signs, later checks NOT RUN", rc == 1 and "FAIL" in status(rep, "by eye: all four")
          and later and all(r.status == "NOT RUN" for r in later), str(status(rep, "by eye: all four")))

    rc, rep, _ = bench(patch={"TIER0_LATENCY_MS": 0, "COAST_MM": [0] * 8})
    check("no Tier 0 scaling: 6d t0 at fast FAILs, run stops there", rc == 1 and status(rep, "t0 at fast") == ["FAIL"]
          and all(r.status == "NOT RUN" for r in rep.rows if r.name.startswith("6e")), str(status(rep, "t0 at fast")))

    rc, rep, _ = bench(patch={"DOCK_HARD_STOP_MM": 150})
    check("DOCK threshold not lowered: the DOCK check FAILs", rc == 1 and "FAIL" in status(rep, "DOCK ON, DRIVE 40 creep"),
          str(status(rep, "DOCK ON, DRIVE 40 creep")))

    with tempfile.TemporaryDirectory() as runs:
        bench(answers={"turn_wheels": "n"}, runs=runs)          # stops in 6c
        bench(extra=("--from", "6c"), runs=runs)                # the rerun from 6c
        logs = sorted(Path(runs).glob("*-s06/bridge.log"))
        rep = check_s06.analyze([p.read_text() for p in logs], CR)
        check("two runs (first stopped in 6c, rerun --from 6c): ALL BENCH CHECKS PASS together", rep.passed,
              rep.text().splitlines()[-1])

    rc, rep, text = bench(extra=("--from", "6c_until"), move_away="go:6d_hand_far:creep")
    cr = [r for r in rep.rows if r.name.startswith("6d creep VEL")]
    check("target moved: 6d creep VEL SKIPPED, nothing sent, no FAIL, 6e ran, NOT PASSED",
          [r.status for r in cr] == ["SKIPPED"] and "VEL 130 130 1500" not in text.split("name=creep", 2)[-1][:400]
          and not any(r.status == "FAIL" for r in rep.rows) and status(rep, "6e POSE SET") == ["PASS"]
          and rc == 1 and not rep.passed and "1 SKIPPED" in rep.text(), cr[0].line() if cr else "no row")
    check("target moved: --from 6c_until ran 6c_until (UNTIL hand row PASS), 6c_arc not run",
          status(rep, "6c UNTIL 300 creep") == ["PASS"] and status(rep, "6c_arc") == ["NOT RUN"],
          f"{status(rep, '6c UNTIL 300 creep')} {status(rep, '6c_arc')}")

    rc, rep, text = bench(extra=("--from", "6c_until"), move_in=("go:6d_hand_far:creep", 150))
    r = next((r for r in rep.rows if r.name.startswith("6d creep VEL")), None)
    check("pushed in: 6d creep VEL SKIPPED target moved, repeat (Tier 0 fired), no FAIL, 6e ran, NOT PASSED",
          r is not None and r.status == "SKIPPED" and r.detail.startswith("target moved, repeat") and "TIER0" in r.detail
          and not any(x.status == "FAIL" for x in rep.rows) and status(rep, "6e POSE SET") == ["PASS"] and rc == 1
          and "target_after" in text, r.line() if r else "no row")

    out = io.StringIO()
    with contextlib.redirect_stdout(Tee(out)):
        rc, rep, _ = bench(extra=("--from", "6a_stall"), drag=0.04)
    text = out.getvalue()
    check("dragging at 4%, --from 6a_stall: both stall rows PASS, 6a_fw not run, rest of the run passes",
          status(rep, "6a stall") == ["PASS", "PASS"] and status(rep, "6a_fw") == ["NOT RUN"]
          and all(r.status == "PASS" for r in rep.rows if r.name[:2] == "6c"), str(status(rep, "6a stall")))
    i_left, i_right = text.find("PASS    6a stall left rear held"), text.find("<stall:R>")
    check("left wheel's PASS printed before the right wheel's prompt", 0 <= i_left < i_right, f"{i_left} {i_right}")
    i_fwd = text.find("PASS    6c DRIVE 300 slow")
    i_back = text.find("NEXT: DRIVE -100 creep")
    check("DRIVE 300's result printed before the next step's NEXT", 0 <= i_fwd < i_back, f"{i_fwd} {i_back}")

    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
