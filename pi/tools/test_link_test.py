#!/usr/bin/env python3
"""Laptop-level test for link_test.py and check_s05.py, no ESP32 needed.

The fake ESP32 (pi/sim/fake_esp32.py) answers on a pseudo-terminal the way robot_v21 does. The test runs the
full link test (checks, a short soak, the silent watchdog test), then the wire-pull variant, expects every
criterion to pass, then damages copies of the log and expects the matching criterion to fail.

Run: python3 pi/tools/test_link_test.py
"""

import re
import sys
import tempfile
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import check_s05  # noqa: E402
import link_test  # noqa: E402
from sim.fake_esp32 import FakeEsp32 as FakeEsp  # noqa: E402


def run(fake, runs, args=("--checks", "--watchdog", "--minutes", "0.1")):
    def ask(prompt):
        print(prompt)
        if "pull the wire" in prompt:
            threading.Timer(0.5, lambda: setattr(fake, "pulled", True)).start()
        if "Put the wire back" in prompt:
            fake.pulled = False
        return "y" if "y/n" in prompt else ""
    link_test.main(["--port", fake.port, *args], ask=ask, runs_dir=runs)
    return next(Path(runs).glob("*-s05/bridge.log")).read_text()


def main():
    cr = check_s05.load_criteria()
    cr["soak_minutes"] = 0.1
    failures = []

    def expect(text, name, want_ok, label):
        rows = {n: (ok, d) for n, ok, d in check_s05.analyze(text, cr).rows}
        ok, detail = rows[name]
        status = "ok" if ok == want_ok else "WRONG"
        print(f"[{status}] {label}: {name} -> {'PASS' if ok else 'FAIL'} ({detail})")
        if ok != want_ok:
            failures.append(label)

    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp()
        text = run(fake, runs)
        fake.close()
    rep = check_s05.analyze(text, cr)
    print(rep.text())
    if not rep.passed:
        failures.append("clean run should pass every criterion")

    # One ACK lost inside the soak.
    s0 = text.index("event=soak_start")
    m = re.compile(r"^\d+ RX ACK \d+\n", re.M).search(text, s0 + 2000)
    expect(text[:m.start()] + text[m.end():], "soak: no lost or unanswered lines", False, "lost ACK")
    # A garbled line inside the soak.
    i = text.index("\n", s0 + 3000) + 1
    t = text[i:].split(" ", 1)[0]
    expect(text[:i] + f"{t} RX TOF ms=1 l=9\x0000\n" + text[i:], "soak: no lost or unanswered lines", False,
           "garbled RX")
    # Answer n for (c).
    expect(text.replace("step=c wheels_ok=y", "step=c wheels_ok=n"), "check (c) backward, all wheels", False,
           "answer n")
    # Watchdog 200 ms late.
    late = re.sub(r"EVT 0 WATCHDOG ms=(\d+)", lambda mm: f"EVT 0 WATCHDOG ms={int(mm.group(1)) + 200}", text)
    expect(late, "watchdog trip time", False, "late watchdog")

    # Several runs: a full run whose (d) answer was n, then a checks-only rerun. Each phase comes
    # from the newest run that has it, so the pair passes, with (d) from the rerun.
    old = text.replace("step=d wheels_ok=y", "step=d wheels_ok=n")
    expect(old, "check (d) pivot clockwise", False, "full run, (d) answered n")
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp()
        rerun = run(fake, runs, ("--checks-only",))
        fake.close()
    combined = check_s05.analyze_runs([("old", old), ("rerun", rerun)], cr)
    rows = {n: (ok, d) for n, ok, d in combined.rows}
    good = (combined.passed and rows["check (d) pivot clockwise"][1].endswith("[rerun]")
            and rows["soak duration"][1].endswith("[old]") and rows["watchdog trip time"][1].endswith("[old]"))
    print(f"[{'ok' if good else 'WRONG'}] combined runs: {'ALL PASS' if combined.passed else 'NOT PASSED'}, "
          f"(d) {rows['check (d) pivot clockwise'][1]}")
    if not good:
        failures.append("combined runs")

    # A fake with a 700 ms watchdog fails the trip-time criterion end to end.
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp(watchdog_ms=700)
        text = run(fake, runs)
        fake.close()
    expect(text, "watchdog trip time", False, "700 ms watchdog")

    # The wire-pull version still works.
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp()
        text = run(fake, runs, ("--watchdog-wire", "--minutes", "0"))
        fake.close()
    expect(text, "watchdog trip time", True, "wire pull")
    expect(text, "watchdog: car stopped, stays IDLE", True, "wire pull")

    # --auto-yes against the fake: the stage 05 run with no prompts, and every criterion passes.
    with tempfile.TemporaryDirectory() as runs:
        fake = FakeEsp()
        link_test.main(["--port", fake.port, "--checks", "--watchdog", "--minutes", "0.1", "--auto-yes"],
                       runs_dir=runs)
        fake.close()
        auto = next(Path(runs).glob("*-s05/bridge.log")).read_text()
    rep = check_s05.analyze(auto, cr)
    print(f"[{'ok' if rep.passed else 'WRONG'}] --auto-yes against the fake: {'ALL PASS' if rep.passed else rep.text()}")
    if not rep.passed:
        failures.append("--auto-yes run")
    # The same automatic answers from a real ESP32 do not count.
    real = re.sub(r"(fw=\S+)-fake", r"\1", auto)
    expect(real, "check (d) pivot clockwise", False, "automatic answer from a real ESP32")

    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
