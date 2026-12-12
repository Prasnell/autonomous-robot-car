#!/usr/bin/env python3
"""Laptop-level test for yolo_check.py: a simulated camera (blank 640x360 frames at 10 Hz) and a simulated detector
that draws the orange's box with the real lens model where the scripted hand put it. No camera, no YOLO, no ESP32.

  good      every mark detected, bearings within 5 deg, side distances within 20%: ALL PASS; the range steps stop
            at the first miss (detected out to 2.5 m): longest 2500 mm; frames and detections saved
  bad       the detector reads the ground 30% long and misses the right side at 2 m: those rows FAIL
  analyze   --analyze on the saved run gives the same rows
Run: python3 pi/tools/test_yolo_check.py   (about 2 minutes)
"""

import contextlib
import io
import math
import random
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import yolo_check  # noqa: E402
from robot.lens import Lens  # noqa: E402

failures = []
CR = {**yolo_check.load_criteria(), "sample_s": 0.6}


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class FakeCamera:
    def __init__(self):
        self.n, self.t0 = 0, time.monotonic()
        self.frame = np.zeros((360, 640, 3), np.uint8)
        self.lock = threading.Lock()

    def get(self):
        n = int((time.monotonic() - self.t0) * 10)
        return self.frame, n, int((time.monotonic() - self.t0) * 1000)


class FakeDetector:
    """The orange where the hand put it: (d from the front tyres, deg at the lens)."""

    def __init__(self, scale=1.0, miss=(), max_mm=2500):
        self.lens, self.pos, self.scale, self.miss, self.max_mm = Lens(), None, scale, set(miss), max_mm
        self.rng = random.Random(3)

    def __call__(self, frame):
        if self.pos is None or self.pos[2] in self.miss or self.pos[0] > self.max_mm:
            return []
        d, deg, _ = self.pos
        dist = yolo_check.true_dist(d, deg) * self.scale
        b = deg + self.rng.gauss(0, 0.5)
        hc, r = self.lens.height_mm, 38
        z, x = dist * math.cos(math.radians(b)), -dist * math.sin(math.radians(b))
        px = self.lens.project_level([(x, hc, z), (x - r, hc - r, z), (x + r, hc - r, z), (x, hc - 2 * r, z)])
        return [("orange", 0.8, (float(min(px[:, 0])), float(min(px[:, 1])), float(max(px[:, 0])), float(px[0][1])))]


def run(det, runs, extra=()):
    def ask(prompt, key):
        print(prompt + " <" + key + ">")
        if key.startswith("place:"):
            name = key.split(":")[1]
            side, d = name.split("_")
            deg = {"ahead": 0.0, "left": 20.0, "right": -20.0, "range": 0.0}[side]
            det.pos = (int(d), deg, name)
        return ""
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = yolo_check.main(["--no-esp32", *extra], ask=ask, runs_dir=runs, cam=FakeCamera(), detector=det, cr=CR)
    return rc, buf.getvalue()


def main():
    with tempfile.TemporaryDirectory() as runs:
        rc, out = run(FakeDetector(), runs)
        print(out[-1800:])
        run_dir = sorted(Path(runs).glob("*-yolocheck"))[-1]
        check("good: ALL PASS, exit 0", rc == 0 and "YOLO CHECK: ALL PASS" in out)
        check("good: 12 marks, 3 rows each for the side marks", out.count("PASS    left") == 12 or
              out.count(": detected") >= 12, "")
        check("good: range stops at the first miss, longest 2500 mm", "longest range straight ahead: 2500 mm" in out
              and "place:range_2750" in out and "place:range_3000" not in out, "")
        check("good: frames and detections saved", len(list((run_dir / "frames").glob("*.jpg"))) > 50
              and (run_dir / "detections.jsonl").stat().st_size > 1000)
        rc2, out2 = io.StringIO(), None
        with contextlib.redirect_stdout(rc2):
            r = yolo_check.main(["--analyze", str(run_dir)], cr=CR)
        check("--analyze on the saved run: the same verdict", r == 0 and "ALL PASS" in rc2.getvalue())

        rc, out = run(FakeDetector(scale=1.3, miss={"right_2000"}), runs, extra=("--no-range",))
        check("bad: ground 30% long FAILs the side distances, straight ahead only reported",
              "FAIL    left 1000 mm: distance" in out and "INFO    ahead 1000 mm: distance" in out, out[-900:])
        check("bad: right 2000 not detected FAILs, exit 1", "FAIL    right 2000 mm: detected" in out and rc == 1, "")
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
