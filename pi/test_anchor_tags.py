#!/usr/bin/env python3
"""Anchor tags (semantic stage 2, 2026-11-08): tags 11, 12 and 13 on fixed walls correct the pose and are never a
target. robotd against the fake ESP32 with simulated tags, no hardware, no camera.

  start      state_loaded names home tag 10, no doorway, anchors 11 to 13; the map gains them, unset
  unset      an anchor in view before its spot is taped: tag_seen why=tag_pose_unknown, no pose reset
  refused    go_to_tag on an anchor: bad_args, naming the anchor and home; nothing sent to move the car; no landmark
  off        live_anchors false (pi/config/pose_filter.yaml, the default since 2026-11-13): after tag_set the anchor
             is logged (tag_seen why=anchors_off), never applied; status says anchors_live false
  taped      live_anchors true: tag_set on the anchor: the still car anchors from it (pose_reset src=tag12) to within
             60 mm and 3 deg
  guard      live_anchors true, the car anchored on tag 10, anchor 12 beside it entered with its facing 180 off (a
             convention flip): every correction it asks for is refused (tag_seen why=anchor_guard, anchor_refused
             lines), no pose_reset src=tag12, the heading stays within 3 deg of the truth

Run: ~/venvs/robot/bin/python pi/test_anchor_tags.py   (about 45 s)
"""

import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
import robotd  # noqa: E402
from test_go_to_tag import Rig  # noqa: E402

failures = []
TAG12 = (3000.0, 2000.0, -90.0, 280)            # family area wall, the face toward -y (home frame)
START = (3000.0, 900.0, 90.0)                   # facing it, camera about 930 mm from the wall


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def test_yaml(tmp):
    path = Path(tmp) / "tags.yaml"
    path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    return path


def pose_filter_yaml(tmp, live):
    path = Path(tmp) / f"pose_filter_{int(live)}.yaml"
    path.write_text((HERE / "config" / "pose_filter.yaml").read_text().replace(
        "live_anchors: false", f"live_anchors: {'true' if live else 'false'}"))
    return path


def wait_src(rig, src, timeout=10):
    end = time.monotonic() + timeout
    st = None
    while time.monotonic() < end:
        st = rig.call("status")["result"]["pose"]
        if st and st.get("src") == src:
            break
        time.sleep(0.2)
    return st


def motion_tx(bridge):
    return [line for line in bridge.splitlines() if " TX " in line and
            any(f" {v} " in line + " " for v in ("VEL", "DRIVE", "TURN", "ARC", "UNTIL"))]


def test_off(tmp):
    robotd.POSE_FILTER_YAML = None              # the repo's pi/config/pose_filter.yaml
    rig = Rig(tmp, START, tags={10: (0.0, 0.0, 0.0, 280), 12: TAG12}, tags_yaml=test_yaml(tmp))
    try:
        time.sleep(1.0)
        rig.call("tag_set", tag_id=12, x_mm=TAG12[0], y_mm=TAG12[1], heading_deg=TAG12[2])
        time.sleep(4.0)
        rlog = rig.log("robotd.log")
        seen = [line for line in rlog.splitlines() if "tag_seen" in line and "tag=12" in line]
        check("off: live_anchors false (the repo default): anchor 12 is logged why=anchors_off, never applied",
              any("why=anchors_off" in line for line in seen) and "src=tag12" not in rlog,
              seen[-1] if seen else "no tag_seen tag=12")
        check("off: status says anchors_live false; the start logs pose_filter_config",
              rig.call("status")["result"]["anchors_live"] is False and "pose_filter_config live_anchors=False" in rlog)
    finally:
        rig.close()


def test_guard(tmp):
    robotd.POSE_FILTER_YAML = pose_filter_yaml(tmp, True)
    tag12 = (0.0, 450.0, 0.0, 280)              # on the home tag's wall, 450 mm to its left
    start = (1500.0, 0.0, 180.0)                # facing tag 10, tag 12 in view too
    rig = Rig(tmp, start, tags={10: (0.0, 0.0, 0.0, 280), 12: tag12}, tags_yaml=test_yaml(tmp))
    try:
        st = wait_src(rig, "tag0")
        check("guard: the still car anchors on tag 10 first", st is not None and st.get("src") == "tag0", str(st))
        rig.call("tag_set", tag_id=12, x_mm=tag12[0], y_mm=tag12[1], heading_deg=180.0)    # facing 180 off
        time.sleep(5.0)
        rlog = rig.log("robotd.log")
        refused = [line for line in rlog.splitlines() if "anchor_refused" in line and "tag=12" in line]
        guarded = [line for line in rlog.splitlines() if "tag_seen" in line and "tag=12" in line
                   and "why=anchor_guard" in line]
        check("guard: anchor 12 entered with its facing 180 off: its corrections are refused and logged "
              "(anchor_guard, anchor_refused), never a pose_reset src=tag12",
              bool(refused) and bool(guarded) and "src=tag12" not in rlog,
              refused[0] if refused else "no anchor_refused line")
        p = rig.call("status")["result"]["pose"]
        x, y, h = rig.world.truth.pose
        check("guard: the heading stays within 3 deg of the truth", abs((p["h"] - h + 180) % 360 - 180) <= 3,
              f"pose {p} truth {h:.0f}")
    finally:
        rig.close()


def main():
    with tempfile.TemporaryDirectory() as tmp:
        test_off(tmp)
    with tempfile.TemporaryDirectory() as tmp:
        test_guard(tmp)
    with tempfile.TemporaryDirectory() as tmp:
        robotd.POSE_FILTER_YAML = pose_filter_yaml(tmp, True)
        rig = Rig(tmp, START, tags={10: (0.0, 0.0, 0.0, 280), 12: TAG12}, tags_yaml=test_yaml(tmp))
        try:
            time.sleep(1.0)
            rlog = rig.log("robotd.log")
            loaded = next((line for line in rlog.splitlines() if "state_loaded" in line), "")
            check("start: home tag 10, no doorway, anchors 11 to 13",
                  "home_tag=10" in loaded and "doorway_tag=none" in loaded and "anchors=11,12,13" in loaded, loaded)
            tags = rig.call("landmarks")["result"]["tags"]
            check("start: the map has the anchors, unset", [(t["id"], t["source"]) for t in tags if t["id"] > 1] ==
                  [(11, "unset"), (12, "unset"), (13, "unset")], str(tags))
            seen = [line for line in rlog.splitlines() if "tag_seen" in line and "tag=12" in line]
            check("unset: anchor 12 in view goes to the pose filter, refused as tag_pose_unknown",
                  bool(seen) and all("why=tag_pose_unknown" in line for line in seen)
                  and "pose_reset" not in rlog, seen[-1] if seen else "no tag_seen tag=12")

            before = len(motion_tx(rig.log("bridge.log")))
            r = rig.call("go_to_tag", tag_id=12, standoff_mm=300)
            check("refused: go_to_tag on an anchor is bad_args, naming it an anchor",
                  not r["ok"] and r["error"] == "bad_args" and "anchor" in r["detail"] and "tag 10" in r["detail"],
                  str(r))
            r = rig.call("go_to_tag", tag_id=11, standoff_mm=75)
            check("refused: a docking stand-off on an anchor too (out of view)", not r["ok"] and r["error"] == "bad_args",
                  str(r))
            check("refused: nothing sent to move the car",
                  len(motion_tx(rig.log("bridge.log"))) == before == 0, str(motion_tx(rig.log("bridge.log"))[:3]))

            r = rig.call("tag_set", tag_id=12, x_mm=TAG12[0], y_mm=TAG12[1], heading_deg=TAG12[2])
            check("taped: tag_set on anchor 12", r["ok"] and r["result"]["tag"]["source"] == "measured", str(r))
            lms = rig.call("landmarks")["result"]["landmarks"]
            check("taped: no landmark for an anchor (go_to_landmark cannot reach it)",
                  not any(lm.get("tag") in (11, 12, 13) for lm in lms), str([lm["label"] for lm in lms]))
            st = wait_src(rig, "tag12")
            x, y, h = rig.world.truth.pose
            ok = (st and st.get("src") == "tag12" and abs(st["x"] - x) <= 60 and abs(st["y"] - y) <= 60
                  and abs((st["h"] - h + 180) % 360 - 180) <= 3)
            check("taped: the still car anchors its pose from anchor 12, close to the truth", ok,
                  f"pose {st} truth {x:.0f},{y:.0f},{h:.0f}")
            check("taped: still nothing sent to move the car", not motion_tx(rig.log("bridge.log")))
        finally:
            rig.close()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
