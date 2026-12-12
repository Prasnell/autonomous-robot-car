#!/usr/bin/env python3
"""Tests for the demo2 additions (2026-10-25). No hardware, no camera, never /dev/ttyAMA0: the fake ESP32 on a
pseudo-terminal, robotd in a thread on a temporary state folder, simulated tags and a simulated room (pi/sim/).

describe (fake camera)
  capture      robotd's capture op: a JPEG in the run folder's images/, 640x360, a note with the tags in view (distance,
               bearing) and the ToF; after a move it waits for a frame taken after the car settled; no motion
  refused      without --camera: not_available
  mcp          capture_image over stdio: one text block with the note, one image/jpeg block; a planner/1 record with
               the image path (needs the robot venv)

moves (turn and arc, one whole command each, Tier 0 on the ESP32)
  turn         90, 180 and 360 measured within 5 degrees, one TURN each, no VEL; refused at 155 mm (needs 160), the
               med preset refused (this week's 275 mm/s cap)
  arc          a circle (radius 400, 360) at slow: one ARC; refused when the ToF is short of the sweep + 150, when it
               would outlast one command (creep circle), under radius 300; mcp turn and arc tools

raised (home tag 10 raised to 300 mm on a box face, tags.yaml height_mm and mount: box)
  vision       a raised tag rendered through the real lens model at 0.8, 1.5 and 2.5 m: distance_mm is the horizontal
               distance (within 2%), not the slant range; the measured height is about 300
  unit         lost close in and lined up with the ToF seeing the face: the DOCK final at once (UNTIL 125, the rest
               of the way); the ToF sees no face: no_face; something much nearer: blocked; lost 8 degrees off: tag_lost
  fake         go_home from 2.5 m: the camera loses the tag near 70 cm, the DOCK final ends on the box face, front
               75 mm (within 20); the same with no box under the tag: why no_face, the car stops without going blind

paths (follow_path with fixed waypoints, no Claude; obstacles ahead in get_world_state)
  unit         a kinematic car: straight, an S around two boxes, a first waypoint 90 degrees off (pivot first); within
               80 mm of the curve, front within 50 mm of the last waypoint, speed up to the cap and creep at the end; a
               tight bend refused with where; a pose jump ends it off_path
  obstacles    two boxes ahead: get_world_state lists both (bearing side, distance and home position within 120 mm)
  fake         around two boxes: one curve of streamed VEL (no DRIVE, TURN, STOP or BRAKE between), no Tier 0, the
               true front within 80 mm of the last waypoint, never over 275 mm/s; then go_home from there docks
  car frame    waypoints relative to the car
  guard        a path through a box the ToF sees: path_blocked, nothing moved; home frame before the pose is anchored:
               refused
  watch        a box put down beside the path after it started: why obstacle before it brushes the car
  aborts       something appears ahead: why tier0, no VEL after the TIER0 EVT; a stop op: why stopped
  mcp          follow_path over stdio

Run: ~/venvs/robot/bin/python pi/test_demo2.py [--only describe|moves|raised|paths|...]   (python3 skips the mcp parts)
"""

import argparse
import asyncio
import json
import math
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
import robotd  # noqa: E402
from robot import gototag as g  # noqa: E402
from robot import wheels  # noqa: E402
from robot import pathfollow as pf  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from test_go_to_tag import Rig, front_gap, tx_lines  # noqa: E402

from sim.fake_esp32 import Scene  # noqa: E402
from sim.sim_car import home_scene  # noqa: E402
from sim.sim_world import Box  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def mcp_session(state, calls):
    """Run calls(call) in an MCP client session against pi/mcp_server.py; returns its result, or None without the
    SDK. call(name, **args) returns the raw CallToolResult."""
    try:
        from mcp import ClientSession, StdioServerParameters
        from mcp.client.stdio import stdio_client
    except ImportError:
        print("[skip] mcp: the MCP SDK is not installed here (run with ~/venvs/robot/bin/python)")
        return None

    async def run():
        params = StdioServerParameters(command=sys.executable, args=[str(HERE / "mcp_server.py"), "--state-dir",
                                                                      str(state), "--adapter", "http://127.0.0.1:9"])
        async with stdio_client(params) as (r, w):
            async with ClientSession(r, w) as s:
                await s.initialize()

                async def call(name, **args):
                    return await s.call_tool(name, args)
                return await calls(call)
    return asyncio.run(run())


def text_of(r):
    return json.loads(r.content[0].text) if r.content and r.content[0].type == "text" else None


# ---------------- describe ----------------
def test_describe():
    import cv2
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 100, 178), boxes=[Box(900, -350, name="box")])
        c1 = rig.call("capture")
        t = rig.call("turn", deg=20, preset="slow")
        c2 = rig.call("capture")
        st = rig.call("status")["result"]
        r1 = c1.get("result", {})
        img = cv2.imread(r1.get("path", "")) if c1.get("ok") else None
        exists2 = Path(c2.get("result", {}).get("path", "/nonexistent")).exists()
        run_dir = rig.close()
        bridge = (run_dir / "bridge.log").read_text()
        rlog = (run_dir / "robotd.log").read_text()
    note = r1.get("annotation", "")
    print("    " + note.replace("\n", "\n    "))
    check("describe capture: a 640x360 JPEG in the run folder's images/", c1.get("ok") and img is not None
          and img.shape[:2] == (360, 640) and "/images/" in r1.get("path", ""), str(c1)[:200])
    check("describe capture: the note gives the tag in view with distance and bearing, and the ToF",
          "tag 0 (home)" in note and " m, " in note and "ToF" in note and "centre" in note
          and r1.get("tags") and r1["tags"][0]["id"] == 0, note[:200])
    check("describe capture: the picture shows something (the tag and the box are drawn, not a blank frame)",
          img is not None and float(img.std()) > 20, f"std {img.std() if img is not None else None:.1f}")
    r2 = c2.get("result", {})
    check("describe capture: after a turn, the frame is one taken after the car settled",
          t.get("ok") and c2.get("ok") and r2.get("settled") and exists2, f"{t.get('result')} {r2.get('settled')}")
    check("describe capture: capture moves nothing (no VEL; the only motion is the TURN asked for)",
          not tx_lines(bridge, "VEL") and len(tx_lines(bridge, "TURN")) == 1 and "capture file=" in rlog)
    check("describe capture: the robot is still idle after", not st["busy"])

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), vision=False)
        r = rig.call("capture")
        rig.close()
    check("describe refused: without --camera capture is not_available", r.get("error") == "not_available", str(r))

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 100, 178))

        async def calls(call):
            return await call("capture_image")
        r = mcp_session(rig.state, calls)
        run_dir = rig.close()
        recs = [json.loads(line) for line in (run_dir / "planner.jsonl").read_text().splitlines()] \
            if (run_dir / "planner.jsonl").exists() else []
    if r is not None:
        kinds = [(c.type, getattr(c, "mimeType", None)) for c in r.content]
        head = text_of(r) or {}
        rec = next((x for x in recs if x["response"]["tool_call"]["name"] == "capture_image"), None)
        check("describe mcp: capture_image gives a text block (ok, the note) and an image/jpeg block",
              not r.isError and kinds == [("text", None), ("image", "image/jpeg")] and head.get("ok")
              and "Tags in view: tag 0" in head["result"]["annotation"] and len(r.content[1].data) > 1000,
              f"{kinds} {str(head)[:150]}")
        check("describe mcp: the planner/1 record lists the image", rec is not None and rec["validation"]["accepted"]
              and rec["inputs"]["images"] and rec["inputs"]["images"][0].endswith(".jpg"), str(rec)[:200])


# ---------------- moves ----------------
def test_moves():
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), vision=False)
        turns = {d: rig.call("turn", deg=d) for d in (90, -180, 360)}
        med = rig.call("turn", deg=90, preset="med")
        circle = rig.call("arc", radius_mm=400, deg=360)
        creep = rig.call("arc", radius_mm=400, deg=360, preset="creep")
        tight = rig.call("arc", radius_mm=250, deg=90)
        run_dir = rig.close()
        bridge = (run_dir / "bridge.log").read_text()
    for d, r in turns.items():
        res = r.get("result", {})
        check(f"moves turn {d}: DONE, measured within 5 degrees", r.get("ok") and res.get("kind") == "DONE"
              and abs(res.get("deg", 0) - d) <= 5, str(r)[:160])
    check("moves turn: one TURN per request, no VEL (one whole move, not steered step by step)",
          len(tx_lines(bridge, "TURN")) == 3 and not tx_lines(bridge, "VEL"))
    check("moves turn: med is refused (this week's cap is the slow preset)", med.get("error") == "bad_args"
          and "275" in med.get("detail", ""), str(med))
    res = circle.get("result", {})
    check("moves arc: a circle of radius 400 at slow is one ARC, DONE, about 360 degrees",
          circle.get("ok") and res.get("kind") == "DONE" and abs(res.get("deg", 0) - 360) <= 10
          and len(tx_lines(bridge, "ARC")) == 1 and "ARC 400 360 slow" in tx_lines(bridge, "ARC")[0], str(circle)[:200])
    check("moves arc: a creep circle is refused (outlasts one command); radius 250 is refused",
          creep.get("error") == "bad_args" and "smaller radius" in creep.get("detail", "")
          and tight.get("error") == "bad_args", f"{creep} {tight}")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), vision=False, scene=Scene(obstacles=[(0, 999, 155, 3, 4)]))
        t = rig.call("turn", deg=90)
        rig.close()
    # the pivot clearance comes from pi/config/car.yaml (robotd.TURN_CLEAR_MM): 159 for the 220 mm car since the
    # 2026-10-31 re-measure (160 at 225); the ToF at 155 is under it either way
    check(f"moves turn: refused with the ToF at 155 mm (needs at least {robotd.TURN_CLEAR_MM}, from car.yaml)",
          t.get("error") == "not_safe_to_move" and 155 < robotd.TURN_CLEAR_MM
          and f"at least {robotd.TURN_CLEAR_MM}" in t.get("detail", ""), str(t))
    need = round(robotd.Robotd.arc_reach_mm(400, 360)) + 150
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), vision=False, scene=Scene(obstacles=[(0, 999, need - 20, 3, 4)]))
        a = rig.call("arc", radius_mm=400, deg=360)
        t = rig.call("turn", deg=45)

        async def calls(call):
            return [await call("turn", deg=-30), await call("arc", radius_mm=300, deg=30),
                    await call("arc", radius_mm=400, deg=360)]
        m = mcp_session(rig.state, calls)
        rig.close()
    check(f"moves arc: refused with the ToF at {need - 20} mm (a radius 400 circle needs more than {need}); a turn "
          "still goes", a.get("error") == "not_safe_to_move" and f"more than {need}" in a.get("detail", "")
          and t.get("ok"), f"{a} {t.get('ok')}")
    if m is not None:
        mt, ma, mb = (text_of(x) for x in m)
        check("moves mcp: turn and arc tools reach robotd; the arc's refusal comes back with the clearance it needs",
              mt.get("ok") and ma.get("ok") and ma["result"].get("clear_needed_mm")
              and mb.get("error") == "not_safe_to_move", f"{mt} {ma} {mb}"[:300])


# ---------------- raised home tag ----------------
def test_yaml(tmp):
    path = Path(tmp) / "tags.yaml"
    path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    return path


def test_raised():
    import cv2
    import numpy as np
    sys.path.insert(0, str(HERE / "tools"))
    from test_vision import R_FACING, render_tag

    from robot.lens import Lens
    from robot.tags import TagDetector
    lens, det = Lens(), TagDetector()
    rows = []
    for d in (800, 1500, 2500):
        t = np.array([60.0, lens.height_mm - 300.0, float(d)])     # y is down: the tag centre 300 mm up
        img = render_tag(lens, 10, 162.6, R_FACING, t, np.full((360, 640, 3), 128, np.uint8))
        tags = det.detect(img)
        horiz = float(np.hypot(t[0], t[2]))
        rows.append((d, tags[0] if tags else None, horiz, float(np.linalg.norm(t))))
    print("    " + "; ".join(f"{d} mm: dist {tg.distance_mm:.0f} (horizontal {h:.0f}, slant {sl:.0f}), height "
                             f"{tg.height_mm:.0f}" if tg else f"{d} mm: not seen" for d, tg, h, sl in rows))
    check("raised vision: a tag 300 mm up reads its horizontal distance (within 2%), not the slant range",
          all(tg and abs(tg.distance_mm - h) <= 0.02 * h and abs(tg.slant_mm - sl) <= 0.02 * sl for _, tg, h, sl in rows))
    check("raised vision: the measured centre height is about 300 mm (within 25)",
          all(tg and abs(tg.height_mm - 300) <= 25 for _, tg, _, _ in rows))

    def lost_at(gap, brg, tof_c, v0=275):
        ctl = g.GoToTag(10, 75, 0, vmax=275, face=True)
        ctl.step(0, g.Sighting(0, 10, gap + wheels.camera_to_front_mm(), brg, gap + wheels.camera_to_front_mm()),
                 {"c": tof_c, "age_ms": 30})
        ctl.phase, ctl.v = "drive", float(v0)
        out = []
        for t in range(100, 1600, 100):
            cf = wheels.camera_to_front_mm()
            d = ctl.step(t, g.Sighting(0, 10, gap + cf, brg, gap + cf),
                         {"c": tof_c, "age_ms": 30})
            out.append(d)
            if d.action != "vel":
                break
        return out
    out = lost_at(620, 1.5, 620 + 50)
    last = out[-1]
    check("raised unit: lost 620 mm out, lined up, the ToF sees the face: the DOCK final, UNTIL 125 for the rest "
          "plus the face headroom",
          last.action == "dock" and last.center_mm == 75 + wheels.tof_setback_mm()
          and 400 + g.FACE_EXTRA_MM <= last.max_mm <= 560 + g.FACE_EXTRA_MM
          and "box face" in last.note, f"{last.action} {last.center_mm} {last.max_mm} {last.note}")
    last = lost_at(620, 1.5, 2000)[-1]
    check("raised unit: the ToF sees no face where the camera put it: STOP why no_face, with the readings",
          last.action == "stop" and last.why == "no_face" and "2000" in last.note, f"{last.why} {last.note}")
    last = lost_at(620, 1.5, 250)[-1]
    check("raised unit: the ToF sees something much nearer: STOP why blocked", last.why == "blocked", last.why)
    out = lost_at(620, 8.0, 670)
    check("raised unit: lost 8 degrees off: no DOCK final, tag_lost", out[-1].why == "tag_lost"
          and not any(d.action == "dock" for d in out), out[-1].why)
    ctl = g.GoToTag(10, 75, 0, face=False)
    ctl.step(0, g.Sighting(0, 10, 655, 1.0, 655), {"c": 2000, "age_ms": 30})
    ctl.phase, ctl.v = "drive", 275.0
    d = [ctl.step(t, g.Sighting(0, 10, 655, 1.0, 655), None) for t in range(100, 1500, 100)][-1]
    check("raised unit: a flat tag (no mount: box) lost that far out is still tag_lost", d.why == "tag_lost", d.why)

    for with_box in (True, False):
        with tempfile.TemporaryDirectory() as tmp:
            boxes, pose = home_scene()
            rig = Rig(tmp, (2500 + 205, 80, 178), tags={10: pose}, tags_yaml=test_yaml(tmp),
                      boxes=boxes if with_box else [], scene=None if with_box else None)
            r = rig.call("go_home")
            truth = rig.sim.truth[:]
            run_dir = rig.close()
            clog = (run_dir / "controller.log").read_text()
        res = r.get("result", {})
        lost = [l for l in clog.splitlines() if "age=" in l and "src=dr" in l]
        # where the camera loses the raised tag (gototag.tag_lost_dist_mm: VFOV_UP_DEG and the camera pitch, about
        # 370 mm on set A for tag 10 at 280; it was 665 before the 2026-10-31 pitch measurement)
        import re
        m = re.search(r"lost_at_gap=(\d+)", clog)
        lost_gap = int(m.group(1)) if m else 0
        if with_box:
            dock = res.get("dock", {})
            check("raised fake: go_home from 2.5 m: tag lost close in, the DOCK final ends on the box face, front 75 mm "
                  "(within 20)", res.get("arrived") and res.get("face") and dock.get("until_why") == "tof"
                  and "finishing_on_the_box_face" in clog and abs(front_gap(truth) - 75) <= 20
                  and abs(dock.get("start_gap", 0) - lost_gap) <= 150 and 300 <= lost_gap <= 450,
                  f"{res.get('why')} dock {dock} true gap {front_gap(truth):.0f}, lost_at_gap {lost_gap}")
            check("raised fake: the controller logs where it expected to lose the tag",
                  "lost_at_gap=" in clog and "mount=wall" in clog, clog.splitlines()[0][:200])
            with tempfile.TemporaryDirectory() as tmp2:      # off to one side: an angled approach to the face
                rig = Rig(tmp2, (2200, 450, -168), tags={10: pose}, tags_yaml=test_yaml(tmp2), boxes=boxes)
                r2 = rig.call("go_home")
                truth2 = rig.sim.truth[:]
                rig.close()
            res2 = r2.get("result", {})
            # the true gap along the face's normal from the nearer front tyre corner (the car may be a little angled)
            corners = [truth2[0] + 205 * math.cos(math.radians(truth2[2])) - s * 112.5 * math.sin(math.radians(truth2[2]))
                       for s in (-1, 1)]
            check("raised fake: from 450 mm off to the side the angled final still ends on the ToF: the front centre 50 "
                  "to 100 mm from the box face, the nearer corner at least 30 (go_to_tag points at the tag, it does "
                  "not square up)", res2.get("arrived") and res2.get("dock", {}).get("until_why") == "tof"
                  and 50 <= front_gap(truth2) <= 100 and min(corners) >= 30,
                  f"{res2.get('why')} dock {res2.get('dock')} heading {truth2[2]:.0f}, centre {front_gap(truth2):.0f}, "
                  f"nearest corner {min(corners):.0f} mm")
        else:
            check("raised fake: no box under the tag: why no_face, a clear detail, the car stops short (no blind run)",
                  res.get("why") == "no_face" and not res.get("arrived") and "ToF" in res.get("detail", "")
                  and front_gap(truth) > lost_gap - 100 > 200,
                  f"{res.get('why')} {res.get('detail')} true gap {front_gap(truth):.0f}, lost_at_gap {lost_gap}")


# ---------------- paths ----------------
BOXES2 = [(2300, -90), (1250, 130)]                     # the test sheet's part 4: A left, B right of the centre line
WAYPOINTS2 = [[2750, 150], [2200, 250], [1400, -200], [850, -120]]
START2 = (3205, 0, 180)                                 # front tyres at the 3.0 m mark


def kin_follow(pose, wps, vmax=275, jump=None):
    ctl = pf.FollowPath(wps, pose, 0, vmax=vmax)
    x, y, h = pose
    out, t = [], 0
    while t < 60000:
        if jump and t == jump[0]:
            y += jump[1]
        d = ctl.step(t, (x, y, h))
        out.append(d)
        if d.action != "vel":
            break
        dt = 0.1
        ds, dh = (d.vl + d.vr) / 2 * dt, math.degrees((d.vr - d.vl) / (2 * wheels.half_track_mm()) * dt)
        mid = math.radians(h + dh / 2)
        x, y, h = x + ds * math.cos(mid), y + ds * math.sin(mid), (h + dh + 180) % 360 - 180
        t += 100
    return out, (x, y, h), ctl


def test_paths():
    for label, pose, wps in (("straight", (2500, 0, 180), [[1500, 0]]), ("S around two boxes", START2, WAYPOINTS2),
                             ("pivot first", (2500, 0, 180), [[2400, 700], [2400, 1300]])):
        out, end, ctl = kin_follow(pose, wps)
        sp = [(d.vl + d.vr) / 2 for d in out if d.action == "vel" and d.phase == "follow"]
        err = math.dist(pf.front_of(end), wps[-1])
        check(f"paths unit {label}: arrives, within 80 mm of the curve, front within 50 mm of the last waypoint, "
              "up to the cap, creep at the end", out[-1].why == "arrived" and ctl.max_xt <= 80 and err <= 50
              and max(sp) >= 250 and max(sp) <= 276 and sp[-1] <= g.CREEP_MM_S + 40,
              f"{out[-1].why} xt {ctl.max_xt:.0f} err {err:.0f} speeds {max(sp):.0f}..{sp[-1]:.0f}")
        if label == "pivot first":
            check("paths unit pivot first: the first waypoint 90 degrees off: turns in place first, then the curve",
                  out[0].phase == "turn" and out[0].vl == -out[0].vr and abs(ctl.pivot) > 80, f"{ctl.pivot:.0f}")
    try:
        pf.plan((2500, 0, 180), [[2200, 300], [2150, -300]])
        refused = ""
    except pf.PathError as e:
        refused = str(e)
    check("paths unit: a bend tighter than 350 mm is refused, saying near which waypoint", "near waypoint" in refused
          and "radius" in refused, refused)
    try:
        pf.plan((2500, 300, -172), [[1900, 520], [1500, 600], [1000, 330]])     # boxes layout 3, 2026-10-26
        refused = ""
    except pf.PathError as e:
        refused = str(e)
    check("paths unit: the 291 mm bend Claude planned in boxes layout 3 (side 48 mm from a box) is refused",
          "tighter than 350" in refused, refused)
    sw_pose, sw_wps = (2500, 0, 180), [[1800, 0], [1300, -350], [900, -600]]
    sw = pf.FollowPath(sw_wps, sw_pose, 0, vmax=275)
    inside = {"id": "O1", "x_mm": 1900, "y_mm": -180, "edges_home": [[1900, -180], [1900, -180]]}
    cd = pf.obstacle_clearances(sw.pts, [inside])["O1"][0]
    od = pf.outline_clearances(pf.planned_sweep(sw, sw_pose), [inside])["O1"][0]
    check("paths unit: a point inside a bend passes the centre-line check (190) but the swept outline comes under "
          f"{pf.OUTLINE_CLEAR_MM}", cd >= pf.CLEAR_MIN_MM and od < pf.OUTLINE_CLEAR_MM, f"centre {cd}, outline {od}")
    out, end, ctl = kin_follow((2500, 0, 180), [[1200, 0]], jump=(1500, 450))
    check("paths unit: a 450 mm pose jump ends it off_path", out[-1].why == "off_path", out[-1].why)

    boxes = [Box(x, y) for x, y in BOXES2]
    with tempfile.TemporaryDirectory() as tmp:
        hb, home_pose = home_scene()
        rig = Rig(tmp, START2, tags={10: home_pose}, tags_yaml=test_yaml(tmp), boxes=hb + boxes)
        rig.anchor()                            # anchored earlier (the vision loop does not past 2 m)
        ws = rig.call("world_state")
        import threading
        from sim.sim_world import min_gap
        closest, done = [], threading.Event()
        threading.Thread(target=lambda: [closest.append(min_gap(tuple(rig.sim.truth), boxes)[0])
                                         for _ in iter(lambda: done.wait(0.03), True)], daemon=True).start()
        r = rig.call("follow_path", waypoints=WAYPOINTS2)
        done.set()
        truth = rig.sim.truth[:]
        gh = rig.call("go_home")
        truth2 = rig.sim.truth[:]
        run_dir = rig.close()
        bridge = (run_dir / "bridge.log").read_text()
        clog = (run_dir / "controller.log").read_text()
    obs = ws.get("result", {}).get("obstacles") or []
    text = ws.get("result", {}).get("text", "")
    print("    " + "\n    ".join(l for l in text.splitlines() if l.startswith(("obstacles", "  O", "front"))))
    near_a = [o for o in obs if math.dist((o.get("x_mm", 9e9), o.get("y_mm", 9e9)), (2345, -90)) <= 150]
    near_b = [o for o in obs if math.dist((o.get("x_mm", 9e9), o.get("y_mm", 9e9)), (1295, 130)) <= 150]
    check("paths obstacles: get_world_state lists both boxes, each within 150 mm of its near face, A left and B right",
          near_a and near_b and near_a[0]["bearing_deg"] > 0 > near_b[0]["bearing_deg"] and "obstacles ahead:" in text,
          str(obs)[:300])
    res = r.get("result", {})
    lines = bridge.splitlines()
    first = next(i for i, l in enumerate(lines) if " TX " in l and " VEL " in l)
    last_fp = next(i for i in range(first, len(lines)) if " TX " in lines[i] and lines[i].endswith(" STOP"))
    fp = lines[first:last_fp]                   # follow_path's stretch, up to its closing STOP (go_home follows)
    vel = [l for l in fp if " TX " in l and " VEL " in l]
    body = "\n".join(fp)
    stops = [l for l in body.splitlines() if " TX " in l and (" STOP" in l or " BRAKE" in l or " DRIVE " in l
                                                               or " TURN " in l)]
    speeds = [abs(int(a)) + abs(int(b)) for a, b in (l.split(" VEL ")[1].split()[:2] for l in vel)]
    err = math.dist(pf.front_of(truth), WAYPOINTS2[-1])
    check("paths fake: around two boxes on one curve of streamed VEL, no stop and go, no Tier 0, true front within "
          "80 mm of the last waypoint", r.get("ok") and res.get("arrived") and len(vel) > 30 and not stops
          and " TIER0 " not in body and err <= 80,
          f"{res.get('why')} {len(vel)} VEL, {len(stops)} stops, true err {err:.0f}, reported {res.get('end_error_mm')}")
    check("paths fake: the car's true outline stayed at least 100 mm from both boxes", closest and min(closest) >= 100,
          f"closest {min(closest) if closest else None:.0f} mm")
    check("paths fake: never over 275 mm/s on either wheel", max(abs(int(v)) for l in vel for v in
                                                                 l.split(" VEL ")[1].split()[:2]) <= 276,
          f"max wheel {max(abs(int(v)) for l in vel for v in l.split(' VEL ')[1].split()[:2])}")
    check("paths fake: the controller log has the start (waypoints), ticks with the pose and the end",
          "follow_path event=start" in clog and "waypoints=2750,150;" in clog and "follow_path event=end why=arrived"
          in clog and clog.count("follow_path event=tick") >= len(vel), f"{clog.count('follow_path event=tick')} ticks")
    check("paths fake: go_home from the end of the path docks at the raised home tag, front 75 mm (within 20)",
          gh.get("ok") and gh["result"]["arrived"] and abs(front_gap(truth2) - 75) <= 20,
          f"{gh.get('result', {}).get('why')} true gap {front_gap(truth2):.0f}")

    with tempfile.TemporaryDirectory() as tmp:         # a box put down beside the path after it started
        rig = Rig(tmp, (2700, 0, 180), boxes=[Box(-500, 3000, name="far")])
        rig.anchor()                            # anchored earlier (the vision loop does not past 2 m)
        import threading
        closest, done = [], threading.Event()

        def drop_and_watch():
            from sim.sim_world import min_gap
            done.wait(1.0)
            rig.world.boxes.append(Box(1500, 150, name="new"))      # 150 left of a straight path: it would brush
            while not done.wait(0.03):
                closest.append(min_gap(tuple(rig.sim.truth), [b for b in rig.world.boxes if b.name == "new"])[0])
        threading.Thread(target=drop_and_watch, daemon=True).start()
        r = rig.call("follow_path", waypoints=[[1000, 0]])
        done.set()
        run_dir = rig.close()
        clog = (run_dir / "controller.log").read_text()
        bridge = (run_dir / "bridge.log").read_text()
    res = r.get("result", {})
    check("paths watch: a box put down beside the path after the start (it would brush the side, Tier 0 would not "
          "fire): why obstacle, stopped clear of it, no Tier 0", res.get("why") == "obstacle" and "event=watch" in clog
          and closest and min(closest) >= 30 and " TIER0 " not in bridge and "ToF sees something" in res.get("detail", ""),
          f"{res.get('why')}, closest {min(closest) if closest else None}, {res.get('detail')}")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2500, 0, 180))
        r = rig.call("follow_path", waypoints=[[600, 0], [1200, 400]], frame="car")
        truth = rig.sim.truth[:]
        rig.close()
    want = pf.to_home((2500, 0, 180), [(1200, 400)])[0]
    err = math.dist(pf.front_of(truth), want)
    check("paths car frame: waypoints relative to the car's front, front ends within 80 mm of the last",
          r.get("ok") and r["result"]["arrived"] and err <= 80, f"{r.get('result', {}).get('why')} err {err:.0f}")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, START2, boxes=boxes)
        rig.anchor()                            # anchored earlier (the vision loop does not past 2 m)
        blocked = rig.call("follow_path", waypoints=[[1500, -150], [1000, 0]])
        rig.close()
        bridge = (rig.d.run_dir / "bridge.log").read_text()
    check("paths guard: a path through a box the ToF sees: path_blocked, nothing moved",
          blocked.get("error") == "path_blocked" and f"keep {pf.CAR_HALF_WIDTH_MM + 100:.0f} mm" in blocked.get("detail", "")
          and not tx_lines(bridge, "VEL"),
          str(blocked))
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 0), vision=False)
        r = rig.call("follow_path", waypoints=[[2000, 0]])
        bad = rig.call("follow_path", waypoints=[[2000]])
        rig.close()
    check("paths guard: home frame before the pose is anchored is refused; a malformed waypoint is bad_args",
          r.get("error") == "not_safe_to_move" and "frame" in r.get("detail", "") and bad.get("error") == "bad_args",
          f"{r} {bad}")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2500, 0, 180), scene=Scene(obstacles=[(3.0, 99, 120, 2, 5)]))
        rig.anchor()                            # anchored earlier (the vision loop does not past 2 m)
        r = rig.call("follow_path", waypoints=[[1500, 0]])
        rig.close()
        bridge = (rig.d.run_dir / "bridge.log").read_text()
    after = bridge.split(" TIER0 ", 1)[-1]
    check("paths aborts: something appears ahead: why tier0, STOP sent, no VEL after the TIER0 EVT",
          r.get("result", {}).get("why") == "tier0" and " TIER0 " in bridge and not tx_lines(after, "VEL")
          and tx_lines(after, "STOP"), str(r)[:200])
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2500, 0, 180))
        rig.anchor()
        other = Client(rig.state / SOCKET_NAME)
        import threading
        threading.Timer(1.5, lambda: other.call("stop", why="test")).start()
        r = rig.call("follow_path", waypoints=[[1000, 0]])

        async def calls(call):
            return await call("follow_path", waypoints=[[500, 150], [1000, 300]], frame="car")
        m = mcp_session(rig.state, calls)
        rig.close()
    check("paths aborts: a stop op ends it: why stopped", r.get("result", {}).get("why") == "stopped"
          and r["result"].get("stopped_by") == "test", str(r)[:200])
    if m is not None:
        mr = text_of(m) or {}
        check("paths mcp: follow_path over stdio drives and answers arrived", mr.get("ok") and mr["result"]["arrived"],
              str(mr)[:200])


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=("describe", "moves", "raised", "paths"))
    a = ap.parse_args(argv)
    if a.only in (None, "describe"):
        test_describe()
    if a.only in (None, "moves"):
        test_moves()
    if a.only in (None, "raised"):
        test_raised()
    if a.only in (None, "paths"):
        test_paths()
    print()
    print("ALL OK" if not failures else f"{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
