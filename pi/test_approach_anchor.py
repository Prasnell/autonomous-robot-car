#!/usr/bin/env python3
"""Approach to anchor (2026-11-01, robot/approach.py): with the heading unknown, robotd gives a spot near enough to
the home tag to set it, and follow_path frame=car drives there and waits for the anchor. Fake ESP32, robotd and
simulated tags (test_go_to_tag.py's Rig); no hardware, never /dev/ttyAMA0, voice off.

  unit hide    a box on the line from every on-axis spot to the tag: those spots are never chosen (an angled one is,
               the tag in clear view from it); boxes on every candidate's line: none, why hidden
  unit dead    every path refused (path_ok always says no): none, why no_clear_spot; try 3: none, tries_used
  unit frame   to_car of the car's own front is (0, 0); tag_xy from a sighting straight ahead
  cold P       Part A: a cold start at P (front tyres 3.0 m from the box face, the ESP32 booted at 0, 0, 0), tissue
               box A (2.30 m, 9 cm left of the line) and B (1.25 m, 13 cm right), tag 10 280 mm up on the home box:
               the heading is unknown; world_state gives an anchor spot inside 2 m with the tag in view from it and
               a frame=car path that passes box A; follow_path drives there and its result says heading: anchored
               (a stationary_anchor line in robotd.log, the camera within 2000 mm of the tag at the stop, the
               heading within 3 deg of the truth); then a home-frame path round box B and go_home: docks 50 to
               100 mm by the ToF; no Tier 0, the car's outline never within 60 mm of a box
  dead P       the same start with a wide box (1500 mm, its height unknown to the car) between the tag and every spot
               near enough: no spot (hidden); the heading note says do not move, stop and ask

Run: ROBOT_SPEAKER_VOLUME=20 python3 pi/test_approach_anchor.py
"""

import math
import re
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
from robot import approach  # noqa: E402
from sim.sim_car import home_scene  # noqa: E402
from sim.sim_world import Box, min_gap  # noqa: E402
from test_go_to_tag import Rig, front_gap, tx_lines  # noqa: E402

failures = []
START = (3205, 0, 180)                       # front tyres at the 3.0 m mark, facing the tag
BOXES_A = [(2300, -90), (1250, 130)]        # Part A: box A 9 cm left of the line (facing -x, left is -y), B right


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def box_ob(oid, x, y, w=120, seen_from=(1e6, 0)):
    """A cluster as robot/obstacles.place gives it with a pose: the face toward seen_from (+x here)."""
    return {"id": oid, "x_mm": x + 45, "y_mm": y, "edges_home": [[x + 45, y - w / 2], [x + 45, y + w / 2]]}


def test_unit():
    pose = (3000.0, 0.0, 180.0)                  # odometry = home here; camera at 2830, the tag at 0, 0
    cam = approach.camera_of(pose)
    ok_all = lambda wps: None                    # noqa: E731
    sight = (cam[0], 0.0)                         # straight ahead
    check("unit frame: to_car of the car's own front is (0, 0); the tag from a sighting straight ahead is at (0, 0)",
          all(abs(v) < 1e-6 for v in approach.to_car(pose, [(pose[0] - 205, 0)])[0])
          and math.dist(approach.tag_xy(pose, *sight), (0, 0)) < 1e-6)
    plan = approach.plan(pose, sight, [], ok_all)
    check("unit open floor: the spot 1700 mm from the tag, straight on, facing it; waypoints in the car frame ahead",
          plan.get("camera_to_tag_mm") == 1700 and plan.get("spread_deg") == 0
          and abs(math.dist(plan["spot"], (0, 0)) - 1700) < 2 and plan["waypoints_car"][-1][0] > 900, str(plan))
    # a box right on the line between the on-axis spots (1600 to 1800) and the tag
    hide = [box_ob("O1", 900, 0)]
    plan = approach.plan(pose, sight, hide, ok_all)
    blocked = plan.get("spot") and approach.view_blocker(plan["spot"], (0, 0), 90, 280, hide, cam)
    check("unit hide: a box on the line to the tag: no on-axis spot is chosen; the one chosen sees the tag clear",
          "spot" in plan and plan["spread_deg"] != 0 and not blocked, str(plan))
    many = [box_ob(f"O{i}", 600, y, w=200) for i, y in enumerate(range(-1100, 1101, 180))]
    plan = approach.plan(pose, sight, many, ok_all)
    check("unit hide: boxes across every candidate's line: no spot, why hidden", plan.get("none") == "hidden", str(plan))
    plan = approach.plan(pose, sight, [], lambda wps: "blocked")
    check("unit dead: every path refused: no spot, why no_clear_spot", plan.get("none") == "no_clear_spot", str(plan))
    plan = approach.plan(pose, sight, [], ok_all, tries=3)
    check("unit dead: a third try: none, tries_used", plan.get("none") == "tries_used", str(plan))
    plan = approach.plan(pose, sight, [], ok_all, tries=2)
    check("unit retry: the second try is 1400 mm from the tag", plan.get("camera_to_tag_mm") == 1400, str(plan))


def test_yaml(tmp):
    path = Path(tmp) / "tags.yaml"
    path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    return path


def test_cold_p():
    hb, home_pose = home_scene(tag_height=280.0)
    others = [Box(x, y, name=f"box{'AB'[i]}") for i, (x, y) in enumerate(BOXES_A)]
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, START, boot_pose=(0, 0, 0), tags={10: home_pose}, tags_yaml=test_yaml(tmp),
                  boxes=hb + others)
        closest = [math.inf]
        try:
            time.sleep(3.0)
            ws = rig.call("world_state")["result"]
            line = next((ln for ln in ws["text"].splitlines() if ln.startswith("heading:")), "")
            spot = ws.get("anchor_spot") or {}
            check("cold P: heading unknown, the world state gives an anchor spot 1600 to 1800 mm from the tag with a "
                  "frame=car path, and says get closer (not ask)",
                  "heading: unknown" in line and "Anchor spot" in line and "follow_path" in line
                  and "ask" not in line and 1600 <= spot.get("camera_to_tag_mm", 0) <= 1800, line[:400])
            # the spot's camera sees the tag over box B (true geometry)
            cam_t = None
            r = None
            if spot.get("waypoints_car"):
                stop = [False]

                def watch():
                    while not stop[0]:
                        g, _ = min_gap(tuple(rig.world.truth.follow()), others)
                        closest[0] = min(closest[0], g)
                        time.sleep(0.05)
                import threading
                th = threading.Thread(target=watch, daemon=True)
                th.start()
                r = rig.call("follow_path", waypoints=spot["waypoints_car"], frame="car")
                res = r.get("result", {})
                truth = rig.world.truth.follow()
                cam_t = (truth[0] + 170 * math.cos(math.radians(truth[2])),
                         truth[1] + 170 * math.sin(math.radians(truth[2])))
                st = rig.call("status")["result"]["pose"]
                log = (rig.d.run_dir / "robotd.log").read_text()
                check("cold P: follow_path frame=car arrives at the spot, waits, and its result says heading: "
                      "anchored; the camera within 2000 mm of the tag at the stop; a stationary_anchor line; the "
                      "heading within 3 deg of the truth",
                      res.get("arrived") and res.get("heading") == "anchored" and math.hypot(*cam_t) < 2000
                      and "why=stationary_anchor" in log and abs((st["h"] - truth[2] + 180) % 360 - 180) < 3,
                      f"{ {k: res.get(k) for k in ('arrived', 'why', 'heading', 'anchor_wait_ms')} } camera "
                      f"{math.hypot(*cam_t):.0f} mm from the tag; pose {st} truth {[round(v) for v in truth]}")
                p = rig.call("follow_path", waypoints=[[1300, -210], [1000, -210], [700, -40]], frame="home")
                check("cold P: then a home-frame path round box B (on its left) arrives",
                      p.get("ok") and p["result"].get("arrived"), str(p)[:300])
                gh = rig.call("go_home")
                truth = rig.world.truth.follow()
                stop[0] = True
                gap = front_gap(truth)
                bridge = (rig.d.run_dir / "bridge.log").read_text()
                check("cold P: go_home docks 50 to 100 mm (front tyres to the box face), no Tier 0, the car's outline "
                      "never within 60 mm of box A or B",
                      gh.get("ok") and gh["result"].get("arrived") and 50 <= gap <= 100 and " TIER0 " not in bridge
                      and closest[0] >= 60, f"{gh.get('result', {}).get('why')} gap {gap:.0f}, closest box "
                      f"{closest[0]:.0f} mm, tier0 {bridge.count(' TIER0 ')}")
        finally:
            rig.close()


def test_dead_p():
    hb, home_pose = home_scene(tag_height=280.0)
    # a wide low box near the tag (1500 wide, 120 tall, 1.5 m from the tag): the camera still sees the tag over it from P, but its height
    # is unknown to the car (the ToF does not measure it), so it hides the tag from every spot near enough
    wall = [Box(1500, 0, width=1500, height=120, name="wide")]
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, START, boot_pose=(0, 0, 0), tags={10: home_pose}, tags_yaml=test_yaml(tmp), boxes=hb + wall)
        try:
            time.sleep(3.0)
            ws = rig.call("world_state")["result"]
            line = next((ln for ln in ws["text"].splitlines() if ln.startswith("heading:")), "")
            check("dead P: a wide box between every near spot and the tag: no spot (hidden), the note says so and that "
                  "go_home needs no heading (facts, no instructions: 2026-11-01)", "heading: unknown" in line
                  and "no anchor spot" in line and "need no heading" in line and "waypoints=" not in line, line[:400])
        finally:
            rig.close()


def main():
    test_unit()
    test_cold_p()
    test_dead_p()
    print("\nALL TESTS PASSED" if not failures else f"\n{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
