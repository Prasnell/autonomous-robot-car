#!/usr/bin/env python3
"""Laptop-level test for tof_scale.py against the fake ESP32. No hardware.

The scripted hand "places" the car by setting the fake ToF's wall: every zone reads 0.93 x the tape - 5 mm (a scale
error like 2026-10-30's), one case adds a zone 12% short (crosstalk) at 1.5 m, one a row 6 that reads short (the
floor). Checks: the fit recovers k and b, the cause is named, --save writes a config tofcal reads back, the correction
is identity before that, and a bad fit is not saved.
Run: python3 pi/tools/test_tof_scale.py   (about 1 minute)
"""

import contextlib
import io
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import sim.fake_esp32 as fe  # noqa: E402
import tof_scale  # noqa: E402
from robot import tofcal  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class WallScene(fe.Scene):
    """A flat wall: every zone at reading(d); crosstalk / floor tweak one zone or row 6."""

    def __init__(self, k=0.93, b=-5.0, crosstalk_at=None, floor=False):
        super().__init__(background=[2000] * 8)
        self.d, self.k, self.b, self.crosstalk_at, self.floor = 2000, k, b, crosstalk_at, floor

    def frame(self, t_s, travel_at):
        v = int(self.k * self.d + self.b)
        grid = [v] * 56 + [self.floor_mm] * 8
        if self.crosstalk_at == self.d:
            grid[6 * 8 + 3] = int(v * 0.88)
        if self.floor and self.d >= 1000:
            for c in range(8):
                grid[6 * 8 + c] = int(v * 0.85)
        return grid


def run(scene, tapes=None, extra=(), config=None):
    fake = fe.FakeEsp32(scene)
    tapes = tapes or {}

    def ask(prompt, key):
        print(prompt + " <" + key + ">")
        if key.startswith("place:"):
            scene.d = int(key.split(":")[1])
            import time
            time.sleep(0.4)
        if key == "num:tape":
            return str(tapes.get(scene.d, scene.d))
        return ""
    buf = io.StringIO()
    try:
        with tempfile.TemporaryDirectory() as runs, contextlib.redirect_stdout(buf):
            rc = tof_scale.main(["--port", fake.port, *extra], ask=ask, runs_dir=runs, config=config)
    finally:
        fake.close()
    return rc, buf.getvalue()


def main():
    check("before calibration day: identity (measured: false in the repo's config)",
          not tofcal.measured() and tofcal.correct(1563) == 1563 and tofcal.raw_for(125) == 125)
    with tempfile.TemporaryDirectory() as tmp:
        cfg = Path(tmp) / "tof_correction.yaml"
        cfg.write_text(Path(tofcal.CONFIG).read_text())
        rc, out = run(WallScene(), extra=("--save",), config=cfg)
        print(out[-1500:])
        doc = tofcal.reload(cfg)
        check("scale 0.93, -5 mm: fit k = 1 / 0.93 = 1.0753, b = 5.4, exit 0", rc == 0 and abs(doc["k"] - 1.0753) < 0.002
              and abs(doc["b"] - 5.4) < 1.5, str(doc))
        check("cause: scale named", "cause: scale" in out, "")
        check("--save wrote it: 1563 raw corrects to about 1686 (the 2026-10-30 wall), raw_for inverts it",
              doc["measured"] and abs(tofcal.correct(1563) - 1686) < 3 and abs(tofcal.raw_for(tofcal.correct(900)) - 900) < 0.5,
              f"{tofcal.correct(1563):.0f}")
        check("outside the fitted range a reading passes unchanged", tofcal.correct(3000) == 3000)
        check("the config keeps its comment header", cfg.read_text().startswith("# ToF range correction"))
        tofcal.reload()

        cfg.write_text(Path(tofcal.CONFIG).read_text())
        rc, out = run(WallScene(crosstalk_at=1500), config=cfg)
        check("crosstalk at 1.5 m: named with the zone (row 6 col 3)", "crosstalk" in out and "row 6 col 3" in out,
              out[-600:])
        rc, out = run(WallScene(floor=True), config=cfg)
        check("row 6 short from 1 m: floor named (not crosstalk)", "cause: floor" in out and "crosstalk" not in out,
              out[-400:])
        rc, out = run(WallScene(), tapes={1000: 1150}, extra=("--save",), config=cfg)
        check("one tape typed 150 mm wrong: fit TOO LARGE, not saved, exit 1", rc == 1 and "NOT written" in out
              and "measured: false" in cfg.read_text(), out[-400:])
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
