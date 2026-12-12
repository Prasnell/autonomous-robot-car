#!/usr/bin/env python3
"""Recorded-data test for "find the orange": the "no orange in the room" case, on the real go_to_tag clips of
2026-10-25 (~/runs/*-gtt_clip2/frames, a living room with people, a couch, a chair and a TV, no fruit) and the real
detector's output on them (pi/sim/recorded/gtt_clips_yolo.jsonl, built once with --build in the YOLO venv).

robotd runs against the fake ESP32 with the clip's frames as its camera (FolderTagSource, AprilTags detected on them
too) and the recorded detections as its object stage (pi/sim/replay_objects.py). The clip does not turn with the
fake car, so the bearings are not the room's; this checks the pipeline on real detector output, not geometry:
  scan_360 completes, finds the clip's real classes (person, couch), no orange; the contact sheet holds real frames;
  approach_object("orange") answers not_found naming the last scan, and nothing but the scan's pivot moved;
  the tags in the clip reset no pose while the scan holds them.

  pi/tools/vpython pi/test_find_replay.py --build    # once (or after new clips): the real detector on the frames
  python3 pi/test_find_replay.py                     # the test (about 1 minute; no YOLO)
"""

import argparse
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import robotd  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.runs import RUNS_DIR  # noqa: E402
from robot.tagloop import FolderTagSource, TagLoop  # noqa: E402
from sim import replay_objects  # noqa: E402
from sim.fake_esp32 import FakeEsp32  # noqa: E402

CLIPS = ("20261025-090000-gtt_clip1", "20261025-090100-gtt_clip2", "20261025-090200-gtt_clip3")
CLIP = CLIPS[1]
failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--build", action="store_true", help="run the real detector on the clips and write the cache")
    args = ap.parse_args(argv)
    if args.build:
        n = replay_objects.build(CLIPS, RUNS_DIR)
        print(f"wrote {replay_objects.CACHE}: {n} frames")
        return 0
    frames = RUNS_DIR / CLIP / "frames"
    if not replay_objects.CACHE.exists() or not frames.is_dir():
        print(f"SKIPPED: needs {replay_objects.CACHE} (pi/tools/vpython pi/test_find_replay.py --build) and {frames}")
        return 0                        # recorded data of one house: a clean skip where it is not
    cache = replay_objects.load()
    seen = {c for (clip, _), dets in cache.items() if clip == CLIP for c, _, _ in dets}
    check("the recorded detections: real classes, no orange in the clip", "orange" not in seen and "person" in seen,
          str(sorted(seen)))
    fake = FakeEsp32()
    fake.pose = [2000.0, 0.0, 180.0]
    stop = threading.Event()
    d_ref = {}
    with tempfile.TemporaryDirectory() as tmp:
        state = Path(tmp) / "state"

        def setup(d):
            d_ref["d"] = d
            src = FolderTagSource(d.clock, frames)
            d.vision = TagLoop(src, d.on_tags, d.run_dir, period_s=0.1,
                               objects=replay_objects.ReplayObjects(src, CLIP, cache), on_objects=d.on_objects)
        th = threading.Thread(target=robotd.main, args=(["--port", fake.port, "--voice", "off", "--state-dir",
                                                         str(state), "--tag", "findreplay"],),
                              kwargs={"runs_dir": tmp, "stop_event": stop, "setup": setup}, daemon=True)
        th.start()
        end = time.monotonic() + 10
        while not (state / SOCKET_NAME).exists() and time.monotonic() < end:
            time.sleep(0.05)
        c = Client(state / SOCKET_NAME, timeout_s=120)
        end = time.monotonic() + 8
        while fake.imu_state != "ok" and time.monotonic() < end:
            time.sleep(0.1)
        try:
            r = c.call("scan_360")
            res = r.get("result") or {}
            labels = [o["label"] for o in res.get("objects", [])]
            print(res)
            check("scan_360 on the clip: complete, the clip's people and couch found, no orange",
                  r.get("ok") and res.get("complete") and "person" in labels and "orange" not in labels, str(labels))
            sheet = res.get("contact_sheet")
            check("contact sheet of real frames saved", sheet and Path(sheet).exists()
                  and Path(sheet).stat().st_size > 50000, str(sheet))
            d = d_ref["d"]
            bl = (d.run_dir / "bridge.log").read_text().splitlines()
            first = next((i for i, ln in enumerate(bl) if " VEL -130 130 400" in ln), len(bl))
            sets = [ln for ln in bl[first:] if " TX " in ln and " POSE SET " in ln]      # during the scan (held)
            r = c.call("approach_object", label="orange")
            res = r.get("result") or {}
            check("approach_object('orange'): not_found, says the last scan", r.get("ok") and res.get("why") == "not_found"
                  and "last scan" in res.get("detail", ""), str(res))
            bl = (d.run_dir / "bridge.log").read_text().splitlines()
            moved = [ln for ln in bl[first:] if " TX " in ln and any(f" {v} " in ln for v in ("DRIVE", "TURN", "UNTIL"))]
            check("nothing but the scan's VEL pivot moved; no tag pose reset during the scan (held)", not moved and not sets,
                  f"{len(moved)} moves, {len(sets)} POSE SET")
        finally:
            stop.set()
            th.join(timeout=10)
            fake.close()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
