#!/usr/bin/env python3
"""Pose check: is the car's pose from the home tag right, with the car still at a taped distance (2026-10-31).

The car stands on its stand (wheels clear, not moving), front tyres on a tape centre line straight out from the home
tag's box, square to it and pointing at the tag; robotd is already running with the camera (pi/tools/demo_up.sh).
The tool waits for the heading anchor (robot/posefilter.py, Trusted heading), or reports that none came and why,
then reads the pose twice GAP seconds apart and judges it against the tape:

  x       dist + 205 (the rear axle, the pose point, is 205 mm behind the front tyres), within 50 mm up to 2000 mm,
          80 mm beyond
  y       0, within the same limit
  h       180, within 3 deg, on both reads
  steady  the two reads within 30 mm of each other

It also prints the tag's yaw spread over the last 9 still sightings (robotd.log tag_seen raw h; the anchor needs the
middle 7 within 3 deg) and whether the heading is anchored or unknown. The heading is set only from a tag whose
camera distance (tape + 35 mm, the lens behind the front tyres) is within the anchor limit (2000 mm for the 162.6 mm
test tag).

Anchor, then carry (the floor gate, 2026-11-01): anchor at 1.5 m (pose_check --dist 1500), carry the car square to
the 3.0 m mark WITHOUT restarting robotd, then pose_check --dist 3000. There the heading is already anchored and the
gyro has carried it; the tag is too far to set it again, so it only corrects the position at the current heading
(robotd.log tag_seen why=stationary_position). The check then says "heading: anchored (carried)", waits for a
position fix logged after it started (so a read from before the carry is never judged), and judges h, x and y as
above. With no anchor at all beyond the limit, the right answer is the heading staying unknown (heading=too_far):
that passes too, and says the gate needs the anchor at 1.5 m first.

Usage (robotd running from demo_up; no motion, no serial port: it only talks to robotd's control socket):
  python3 pi/tools/pose_check.py --dist 3000
  python3 pi/tools/pose_check.py --dist 1500 --wait 30 --gap 10
"""

import argparse
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import posefilter  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.tags import load_config  # noqa: E402
from robot import wheels  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402

NEAR_LIMIT_MM = 50              # x and y, tape up to NEAR_TAPE_MM
FAR_LIMIT_MM = 80               # beyond it
NEAR_TAPE_MM = 2000
H_LIMIT_DEG = 3.0
STEADY_MM = 30
WINDOW = posefilter.ANCHOR_N
FIX_WHYS = ("stationary_anchor", "stationary", "stationary_position", "stationary_agrees")   # a still tag fix


def fields(line):
    parts = line.split()
    return parts[0], parts[1] if len(parts) > 1 else "", dict(p.split("=", 1) for p in parts[2:] if "=" in p)


def log_view(run_dir):
    """(still home-tag sightings [(dist, h)], the stationary_anchor line's fields or None, anchor_wait fields list)."""
    still, anchor, waits = [], None, []
    path = Path(run_dir) / "robotd.log"
    if not path.exists():
        return still, anchor, waits
    for line in path.read_text().splitlines():
        _, kind, f = fields(line)
        if kind == "anchor_wait":
            waits.append(f)
        if kind != "tag_seen" or f.get("tag") != "0":
            continue
        if f.get("why") == "stationary_anchor":
            anchor = f
        if f.get("mode") == "stationary" and "raw" in f and f.get("why") != "stationary_restart":
            still.append((float(f["dist"]), float(f["raw"].split(",")[2])))
        elif f.get("why") == "stationary_restart":
            still = []
    return still, anchor, waits


def log_size(run_dir):
    path = Path(run_dir) / "robotd.log"
    return path.stat().st_size if path.exists() else 0


def fixes_since(run_dir, offset):
    """Still home-tag fixes (tag_seen why in FIX_WHYS) logged after byte offset: [fields]."""
    path = Path(run_dir) / "robotd.log"
    if not path.exists():
        return []
    with open(path, "rb") as f:
        f.seek(offset)
        text = f.read().decode(errors="replace")
    out = []
    for line in text.splitlines():
        _, kind, f_ = fields(line)
        if kind == "tag_seen" and f_.get("tag") == "0" and f_.get("why") in FIX_WHYS:
            out.append(f_)
    return out


def spread_line(still):
    if len(still) < 2:
        return f"yaw: {len(still)} still sightings of the home tag in robotd.log, too few for a spread", None
    w = still[-WINDOW:]
    hs = [h for _, h in w]
    med = posefilter.circ_median(hs)
    dev = [posefilter.wrap(h - med) for h in hs]
    trim = posefilter.yaw_spread(hs)
    return (f"yaw over the last {len(w)} still sightings: median h {med:.1f}, middle {max(len(w) - 2, 1)} spread "
            f"{trim:.1f} deg (anchor needs <= {posefilter.ANCHOR_SPREAD_DEG:g}), full spread {max(dev) - min(dev):.1f}, "
            f"sd {statistics.pstdev(dev):.1f}; median tag distance {statistics.median(d for d, _ in w):.0f} mm"), trim


def judge(label, ok, detail):
    print(f"  {'PASS' if ok else 'FAIL'}  {label}: {detail}")
    return ok


def main(argv=None, client=None, sleep=time.sleep):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dist", type=float, required=True, help="tape distance, box face to the front tyres, mm")
    ap.add_argument("--wait", type=float, default=30.0, help="seconds to wait for the anchor (default 30)")
    ap.add_argument("--gap", type=float, default=10.0, help="seconds between the two pose reads (default 10)")
    ap.add_argument("--state-dir", default=str(STATE_DIR))
    a = ap.parse_args(argv)
    c = client or Client(Path(a.state_dir) / SOCKET_NAME, timeout_s=10)

    def status():
        r = c.call("status")
        if not r.get("ok"):
            raise SystemExit(f"robotd status failed: {r}")
        return r["result"]

    st = status()
    lim_xy = NEAR_LIMIT_MM if a.dist <= NEAR_TAPE_MM else FAR_LIMIT_MM
    want_x = a.dist + wheels.front_mm()             # the wheel set's front tyres (205 on set B)
    cam = a.dist + wheels.camera_to_front_mm()      # camera lens behind them (35 on set B)
    tags, _ = load_config()
    printed = st.get("home_tag", 0)
    size = float(tags.get(printed, {}).get("size_mm", posefilter.ANCHOR_REF_SIZE_MM))
    lim_anchor = posefilter.anchor_max_mm(size)
    expect_anchor = cam <= lim_anchor
    print(f"SETUP: car on its stand, still, front tyres on the tape line {a.dist:.0f} mm from the home box face, square "
          "to the tag and pointing at it; robotd running (demo_up)")
    print(f"pose_check run {st.get('run_id')}: expect x {want_x:.0f} y 0 h 180; limits x/y {lim_xy} mm, h "
          f"{H_LIMIT_DEG:g} deg, steady {STEADY_MM} mm")
    print(f"home tag {printed} ({size:g} mm) sets the heading from at most {lim_anchor:.0f} mm (camera to tag); the "
          f"camera here is about {cam:.0f} mm away: " + ("anchor expected" if expect_anchor else
                                                           "no anchor expected, the heading should stay unknown"))
    if not st.get("camera"):
        print("RESULT: FAIL (robotd has no camera: start it with demo_up)")
        return 1

    run_dir = st["run_dir"]
    start_off = log_size(run_dir)
    t_end = time.monotonic() + a.wait
    while True:
        pose = st.get("pose") or {}
        fixes = fixes_since(run_dir, start_off)
        if (pose.get("heading") == "anchored" and fixes) or time.monotonic() >= t_end:
            break
        sleep(0.5)
        st = status()
    pose = st.get("pose") or {}
    fixes = fixes_since(run_dir, start_off)
    still, anchor, waits = log_view(st["run_dir"])
    text, trim = spread_line(still)
    print(text)
    if anchor:
        print(f"anchor: tag_seen why=stationary_anchor est={anchor.get('est')} spread={anchor.get('spread')} "
              f"dist={anchor.get('dist')}")
    for w in waits[-3:]:
        print(f"anchor_wait: heading={w.get('heading')} dist={w.get('dist')} spread={w.get('spread')}")

    if pose.get("heading") != "anchored":
        note = pose.get("heading_note", "no pose yet")
        print(f"heading: unknown ({note})")
        if expect_anchor:
            print(f"RESULT: FAIL (no anchor within {a.wait:.0f} s at a distance that should anchor)")
            return 1
        last = "too_far" if any(w.get("heading") == "too_far" for w in waits) else (
            waits[-1].get("heading") if waits else None)
        ok = last == "too_far" and pose.get("src") == "none"
        print(f"RESULT: {'PASS' if ok else 'FAIL'} (beyond {lim_anchor:.0f} mm: " + (
            "the heading stays unknown, nothing applied, as designed. For the carry gate: anchor at 1.5 m first, "
            "then carry the car here without restarting robotd)" if ok else
            f"expected an anchor_wait heading=too_far and src none, got {last} src {pose.get('src')})"))
        return 0 if ok else 1

    carried = not expect_anchor
    if carried:
        print(f"heading: anchored (carried: set earlier by a tag within {lim_anchor:.0f} mm, held by the gyro since; "
              f"the tag here corrects the position only, at the current heading; src {pose.get('src')})")
    else:
        print(f"heading: anchored (src {pose.get('src')})" + ("" if anchor else
                                                              ", set before this run's own anchor line (pose_home or op)"))
    if not fixes:
        print(f"RESULT: FAIL (no still fix from the home tag in {a.wait:.0f} s since the check began: is the tag in "
              "view, the car still?)")
        return 1
    print(f"tag fix since the check began: why={fixes[-1].get('why')} est={fixes[-1].get('est')} "
          f"({len(fixes)} fixes)")
    r1 = pose
    print(f"read 1: x {r1['x']} y {r1['y']} h {r1['h']}; read 2 in {a.gap:.0f} s")
    sleep(a.gap)
    r2 = status().get("pose") or {}
    print(f"read 2: x {r2.get('x')} y {r2.get('y')} h {r2.get('h')}")
    ok = True
    for i, r in ((1, r1), (2, r2)):
        if "x" not in r:
            ok = judge(f"read {i}", False, "no pose")
            continue
        ok &= judge(f"x read {i}", abs(r["x"] - want_x) <= lim_xy, f"{r['x']} vs {want_x:.0f} "
                    f"({r['x'] - want_x:+.0f}, limit {lim_xy})")
        ok &= judge(f"y read {i}", abs(r["y"]) <= lim_xy, f"{r['y']} (limit {lim_xy})")
        dh = posefilter.wrap(float(r["h"]) - 180)
        ok &= judge(f"h read {i}", abs(dh) <= H_LIMIT_DEG, f"{r['h']} ({dh:+.1f} from 180, limit {H_LIMIT_DEG:g})")
    if "x" in r1 and "x" in r2:
        d = math.hypot(r2["x"] - r1["x"], r2["y"] - r1["y"])
        ok &= judge("steady", d <= STEADY_MM, f"{d:.0f} mm between the reads (limit {STEADY_MM})")
    print(f"RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
