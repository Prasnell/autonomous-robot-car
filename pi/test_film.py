#!/usr/bin/env python3
"""Filming (2026-11-01, robotd --film): frames for a whole voice run on a writer thread, GRID at 5 Hz. No hardware,
never /dev/ttyAMA0, voice off.

  writer   the vision loop with a slow disk (each write 300 ms): frames past the queue are dropped and counted, the
           loop keeps its 10 Hz (never waits for the disk), every queued frame is written by close(), no frame
           saved while saving is off
  grid     robotd --film with a take on: GRID at about 5 Hz in bridge.log; none from the film thread while
           follow_path's watch asks for it itself; the take off: one takes.jsonl line, film_end in robotd.log; a take
           that never hears its off ends after FILM_MAX_S (why timeout); without --film the op answers film false

Run: ROBOT_SPEAKER_VOLUME=20 python3 pi/test_film.py
"""

import json
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
import robotd  # noqa: E402
from robot import tagloop  # noqa: E402
from test_go_to_tag import Rig  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class FrameSource:
    """A camera stand-in: a new 640x360 frame on every read, no tags."""

    def __init__(self):
        self.n, self.frame = 0, None

    def read(self):
        self.n += 1
        self.frame = np.full((360, 640, 3), self.n % 255, np.uint8)
        return self.n * 100, [], {"tags": 0.0}

    def close(self):
        pass


def test_writer():
    import cv2
    real = cv2.imwrite

    def slow(*a, **kw):
        time.sleep(0.3)
        return real(*a, **kw)
    cv2.imwrite = slow
    try:
        with tempfile.TemporaryDirectory() as tmp:
            loop = tagloop.TagLoop(FrameSource(), lambda t, tags: None, tmp)
            loop.start()
            time.sleep(0.5)
            check("writer: saving off: no frame saved", loop.stats()["saved"] == 0 and not (Path(tmp) / "frames").exists())
            f0 = loop.frames
            loop.saving = True
            time.sleep(4.0)
            loop.saving = False
            f1 = loop.frames - f0
            st = loop.stats()
            loop.close()
            files = len(list((Path(tmp) / "frames").glob("*.jpg")))
            recs = [json.loads(l) for l in open(Path(tmp) / "detections.jsonl")]
            named = sum(1 for r in recs if r["frame"])
            check("writer: a slow disk (300 ms a frame): the loop keeps about 10 Hz (35 or more frames in 4 s)",
                  f1 >= 35, f"{f1} frames")
            check("writer: frames past the queue are dropped and counted; every queued frame is on disk after close; "
                  "the detections records name exactly the saved frames",
                  st["dropped"] > 0 and files == named and files + st["dropped"] >= f1 - 2,
                  f"dropped {st['dropped']}, files {files}, named {named}, loop frames {f1}")
    finally:
        cv2.imwrite = real


def test_grid():
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), vision=True)
        try:
            off = rig.call("film", run_id="r0", on=True)
            check("grid: without --film the op answers film false", off.get("ok") and off["result"]["film"] is False,
                  str(off))
            rig.d.film = True
            import threading
            threading.Thread(target=rig.d.film_loop, daemon=True).start()
            bridge = rig.d.run_dir / "bridge.log"

            def grids():
                import re
                return len(re.findall(r" TX (?:\d+ )?GRID\b", bridge.read_text())) if bridge.exists() else 0
            r = rig.call("film", run_id="run_a", on=True)
            g0 = grids()
            time.sleep(2.0)
            g1 = grids()
            check("grid: a take on: GRID at about 5 Hz (8 to 12 in 2 s), RX GRID lines in bridge.log",
                  r["result"]["recording"] and 8 <= g1 - g0 <= 12 and " RX GRID " in bridge.read_text(),
                  f"{g1 - g0} in 2 s")
            rig.d.beh = {"name": "follow_path"}                 # follow_path's watch asks for GRID itself
            time.sleep(0.3)
            g2 = grids()
            time.sleep(1.0)
            g3 = grids()
            rig.d.beh = None
            check("grid: none from the film thread while follow_path runs", g3 - g2 == 0, f"{g3 - g2} in 1 s")
            r = rig.call("film", run_id="run_a", on=False)
            takes = [json.loads(l) for l in open(rig.d.run_dir / "takes.jsonl")]
            log = (rig.d.run_dir / "robotd.log").read_text()
            check("grid: the take off: a takes.jsonl line (why complete, grids counted), film_start and film_end",
                  takes and takes[-1]["run_id"] == "run_a" and takes[-1]["why"] == "complete"
                  and takes[-1]["grids"] >= 8 and " film_start " in log and " film_end " in log, str(takes[-1:]))
            time.sleep(0.5)
            g4 = grids()
            time.sleep(1.0)
            check("grid: no take: no GRID from the film thread", grids() - g4 == 0)
            old = robotd.FILM_MAX_S
            robotd.FILM_MAX_S = 0.5
            try:
                rig.call("film", run_id="run_b", on=True)
                time.sleep(1.5)
            finally:
                robotd.FILM_MAX_S = old
            takes = [json.loads(l) for l in open(rig.d.run_dir / "takes.jsonl")]
            check("grid: a take that never hears its off ends after FILM_MAX_S, why timeout",
                  takes[-1]["run_id"] == "run_b" and takes[-1]["why"] == "timeout" and not rig.d.film_takes,
                  str(takes[-1]))
        finally:
            rig.close()


def main():
    test_writer()
    test_grid()
    print("\nALL TESTS PASSED" if not failures else f"\n{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
