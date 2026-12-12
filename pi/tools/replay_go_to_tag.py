#!/usr/bin/env python3
"""Replay the go_to_tag controller (pi/robot/gototag.py) on a recorded frame folder and print what it would command.
No bridge, no ESP32, the car never moves.

Input: a run folder from pi/tools/record.py (frames.jsonl gives each frame's Pi time and the ToF line at that
moment; with --no-esp32 there is no ToF), or a bare folder of JPEGs named by Pi time in ms (frames 100 ms apart
when the names are not numbers). Every frame goes through robot.tags.TagDetector; the newest sighting of the tag
and the ToF go to GoToTag.step() at the frame's time, the same call robotd makes at 10 Hz.

Read the output knowing the clip was not driven by the controller: between frames it dead-reckons on the speed it
commanded, which is not what the car did while the clip was recorded. What the replay shows well: whether the tag
is read on every frame and how far out, the gap and bearing it steers on, the speed it picks for that gap, when it
would hand over to the DOCK final, and how it reacts to frames without the tag.

Usage:
  python3 pi/tools/replay_go_to_tag.py ~/runs/<run_id> --tag 10 --standoff 75
  python3 pi/tools/replay_go_to_tag.py ~/runs/<run_id> --tag 10 --standoff 400 --restart   # a fresh controller
                                                                                          # after each end
"""

import argparse
import json
import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import gototag as g  # noqa: E402
from robot.tags import TagDetector  # noqa: E402


def frames_of(folder):
    """[(t_pi, jpg path, tof dict or None)] in time order."""
    folder = Path(folder).expanduser()
    fj = folder / "frames.jsonl"
    if fj.exists():
        out = []
        for line in fj.read_text().splitlines():
            r = json.loads(line)
            tof = r.get("tof")
            if tof:
                tof = {"c": tof["c"], "age_ms": r["t_pi"] - tof["t_pi"]}
            out.append((r["t_pi"], folder / r["frame"], tof))
        return out
    jpgs = sorted((folder / "frames").glob("*.jpg")) or sorted(folder.glob("*.jpg"))
    if not jpgs:
        raise SystemExit(f"no frames.jsonl and no .jpg in {folder}")
    try:
        return [(int(p.stem), p, None) for p in jpgs]
    except ValueError:
        return [(i * 100, p, None) for i, p in enumerate(jpgs)]


def fmt(t, s, d):
    seen = (f"tag {s.dist_mm:5.0f} mm {s.bearing_deg:+5.1f} deg gap {s.gap_mm:5.0f}" if s is not None
            else "tag   not seen" + " " * 21)
    if d.action == "vel":
        act = f"VEL {d.vl:4d} {d.vr:4d} {g.VEL_MS}"
    elif d.action == "dock":
        act = f"DOCK ON + UNTIL {d.center_mm} creep {d.max_mm}"
    else:
        act = f"STOP why={d.why}"
    gap = "" if d.gap_mm is None else f"gap {d.gap_mm:5.0f} ({d.src})"
    return f"{t:8d}  {seen}  | {d.phase:6s} {act:32s} {gap}" + (f"  {d.note}" if d.note else "")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("folder", help="a record.py run folder, or a folder of JPEGs")
    ap.add_argument("--tag", type=int, required=True, help="the printed tag id to drive to")
    ap.add_argument("--standoff", type=int, default=250, help="front-most point to the tag face, mm (default 250)")
    ap.add_argument("--restart", action="store_true", help="start a fresh controller on the next frame after each end")
    a = ap.parse_args(argv)
    frames = frames_of(a.folder)
    det = TagDetector()
    print(f"{len(frames)} frames, tag {a.tag}, stand-off {a.standoff} mm, "
          f"{'DOCK final under ' + str(g.HANDOFF_GAP_MM) + ' mm' if a.standoff < g.HANDOFF_GAP_MM else 'VEL only'}")
    print(f"{'t_pi':>8s}  {'what the camera read':35s}  | decision")
    ctl, last, seen, ends = None, None, 0, 0
    for t, path, tof in frames:
        img = cv2.imread(str(path))
        if img is None:
            print(f"{t:8d}  cannot read {path}")
            continue
        tag = next((x for x in det.detect(img) if x.id == a.tag), None)
        s = g.Sighting.from_tag(tag, t) if tag is not None else None
        if s is not None:
            last, seen = s, seen + 1
        if ctl is None:
            ctl = g.GoToTag(a.tag, a.standoff, t)
        d = ctl.step(t, last, tof)
        print(fmt(t, s, d))
        if d.action != "vel":
            ends += 1
            print(f"          -> the behavior would end here ({d.action}"
                  + (f", why {d.why}" if d.why else "") + ")")
            if not a.restart:
                break
            ctl, last = None, None
    print(f"tag {a.tag} read on {seen} of {len(frames)} frames; {ends} end(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
