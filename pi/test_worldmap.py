#!/usr/bin/env python3
"""Tests for the map, the mission state and robotd's control socket (stage 10 store, docs/world-state.md,
docs/control.md). No hardware.

  map        a new map: home tag at the origin, home landmark, doorway tag unset; detections merge by class
             within 500 mm; versions rise by one per write; atomic writes; unknown schemas and bad JSON refused
  tags       the doorway tag's measured pose; the car's pose from a sighting of each tag
  mission    start, update, finish, refusals; a restart puts an active mission's nav back to idle
  text       the world-state text
  robotd     robotd against the fake ESP32 through the control socket: tag sightings correct the ESP32 pose
             (POSE SET), pose_home, a debug DRIVE moves the pose the right way in the home frame, landmarks and
             mission through the socket, clear rejections, then a restart that reloads the map and the mission,
             and a map file with an unknown schema that robotd refuses to start with

Run: python3 pi/test_worldmap.py   (about 40 s)
"""

import json
import math
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import robotd  # noqa: E402
from robot import worldmap  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from sim.fake_esp32 import FakeEsp32  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def raises(fn, exc=ValueError):
    try:
        fn()
    except exc as e:
        return str(e) or True
    return False


def test_map(d):
    p = Path(d) / "map.json"
    m = worldmap.MapStore(p)
    disk = json.loads(p.read_text())
    check("map: new map written at version 1, schema map/2, frame home_tag",
          disk["version"] == 1 and disk["schema"] == "map/2" and disk["frame"] == "home_tag", str(disk["version"]))
    home = m.tag(0)
    check("map: home tag at the origin, doorway tag unset, home landmark L1 at 0, 0",
          (home["x_mm"], home["y_mm"], home["heading_deg"], home["source"]) == (0, 0, 0, "origin")
          and m.tag(1)["source"] == "unset" and m.landmark("L1")["kind"] == "home"
          and (m.landmark("L1")["x_mm"], m.landmark("L1")["y_mm"]) == (0, 0))
    a, merged_a = m.observe("chair", "chair", "furniture", 2000, 500, 0.7)
    b, merged_b = m.observe("chair", "chair", "furniture", 2300, 600, 0.8)
    c, merged_c = m.observe("table", "dining table", "furniture", 2100, 500, 0.6)
    e, merged_e = m.observe("chair", "chair", "furniture", 3000, 500, 0.6)
    check("map: a chair 316 mm from a chair merges; a table there and a chair 850 mm away do not",
          not merged_a and merged_b and b["id"] == a["id"] and b["seen_count"] == 2 and not merged_c
          and not merged_e and len({a["id"], c["id"], e["id"]}) == 3, f"{a['id']} {b['id']} {c['id']} {e['id']}")
    check("map: merged position is the mean, confidence the higher",
          (b["x_mm"], b["y_mm"], b["conf"]) == (2150, 550, 0.8), f"{b['x_mm']} {b['y_mm']} {b['conf']}")
    disk = json.loads(p.read_text())
    check("map: version up by one per write (1 + 4 detections = 5), no temporary file left",
          disk["version"] == 5 == m.version and not list(Path(d).glob("*.tmp")), str(disk["version"]))
    lm = m.label(a["id"], "grandad's chair")
    check("map: a label from the model sets source claude", lm["label"] == "grandad's chair" and lm["source"] == "claude")
    check("map: bad detections refused", all(raises(f) for f in (
        lambda: m.observe("", "chair", "furniture", 0, 0, 0.5),
        lambda: m.observe("x", "x", "planet", 0, 0, 0.5),
        lambda: m.observe("x", "x", "object", 1e9, 0, 0.5),
        lambda: m.observe("x", "x", "object", float("nan"), 0, 0.5),
        lambda: m.observe("x", "x", "object", 0, 0, 1.5),
        lambda: m.label("L1", "not home"))) and raises(lambda: m.label("L99", "x"), KeyError))
    m2 = worldmap.MapStore(p)
    check("map: reloads the same", m2.snapshot() == m.snapshot())

    bad = Path(d) / "old.json"
    bad.write_text(json.dumps({"schema": "map/1", "version": 3, "landmarks": []}))
    msg = raises(lambda: worldmap.MapStore(bad), worldmap.MapError)
    check("map: a map/1 file is refused, not guessed at", bool(msg) and "map/1" in str(msg), str(msg))
    bad.write_text("{not json")
    check("map: a broken file is refused", bool(raises(lambda: worldmap.MapStore(bad), worldmap.MapError)))
    return m


def test_tags(m):
    check("tags: the home tag cannot move, an unknown tag cannot be set",
          bool(raises(lambda: m.set_tag(0, 10, 0, 0))) and bool(raises(lambda: m.set_tag(7, 10, 0, 0))))
    check("tags: no pose from a doorway sighting while its pose is unset", m.car_pose_from_tag(1, 1000, 0, 180) is None)
    v = m.version
    t = m.set_tag(1, 3000, -1200, 90)
    door = next(lm for lm in m.d["landmarks"] if lm.get("tag") == 1)
    check("tags: doorway tag measured, one write, a doorway landmark at the tag",
          t["source"] == "measured" and m.version == v + 1 and door["kind"] == "doorway"
          and (door["x_mm"], door["y_mm"]) == (3000, -1200), f"{t} {door}")
    m.set_tag(1, 3000, -1200, 90)
    check("tags: setting it again moves the same landmark", sum(1 for lm in m.d["landmarks"] if lm.get("tag") == 1) == 1)
    p0 = m.car_pose_from_tag(0, 800, 100, 175)
    check("tags: home sighting is the pose itself", p0 == (800, 100, 175), str(p0))
    # Heading 90: the doorway tag's face points along +y. A car 1000 mm in front of it, facing it (theta 180 in
    # the tag frame), stands at (3000, -200) facing -y (heading -90).
    p1 = m.car_pose_from_tag(1, 1000, 0, 180)
    ok = abs(p1[0] - 3000) < 1e-6 and abs(p1[1] + 200) < 1e-6 and abs(p1[2] + 90) < 1e-6
    p2 = m.car_pose_from_tag(1, 500, 300, 150)
    ok2 = abs(p2[0] - 2700) < 1e-6 and abs(p2[1] + 700) < 1e-6 and abs(p2[2] - 240 + 360) < 1e-6
    check("tags: doorway sighting turned into the home frame", ok and ok2, f"{p1} {p2}")


def test_anchors(d):
    """Anchor tags (2026-11-08): added unset to new and old maps, entered by tape, no landmark, a pose from them."""
    from robot import tags as rtags
    cfg = rtags.CONFIG
    an = rtags.anchors(cfg)
    info, _ = rtags.load_config(cfg)
    check("tags.yaml: 11, 12, 13 are anchors with tag 10's family, size and height, on a wall",
          sorted(an) == [11, 12, 13] and all(an[i]["size_mm"] == info[10]["size_mm"] and an[i].get("height_mm") ==
                                               info[10]["height_mm"] == 280 and an[i].get("mount") == "wall" for i in an)
          and info[10].get("mount") == "wall", str(an))
    check("tags.yaml: test plays 10 as home and no doorway; full plays 0 and 1; anchors are never targets",
          rtags.stand_ins(cfg, "test") == {0: 10} and rtags.stand_ins(cfg, "full") == {0: 0, 1: 1}
          and not any(rtags.is_target(an[i]) for i in an) and rtags.is_target(info[10]) and rtags.is_target(info[0]))
    bad = Path(d) / "bad_tags.yaml"
    bad.write_text("family: tag36h11\ntags:\n  - {id: 0, role: home, size_mm: 1}\n  - {id: 1, role: anchor, size_mm: 1}\n")
    check("tags.yaml: an anchor on map id 1 is refused", bool(raises(lambda: rtags.anchors(bad))))
    p = Path(d) / "anchors.json"
    sizes = {i: an[i]["size_mm"] for i in an}
    m = worldmap.MapStore(p, anchors=sizes)
    check("map: a new map has the anchors, unset, after home and the doorway",
          [t["id"] for t in m.d["tags"]] == [0, 1, 11, 12, 13] and all(m.tag(i)["source"] == "unset" and
                                                                     m.tag(i)["role"] == "anchor" for i in an)
          and m.version == 1)
    old = Path(d) / "old_map.json"
    worldmap.MapStore(old)                              # a map from before anchors: home and doorway only
    v = json.loads(old.read_text())["version"]
    m2 = worldmap.MapStore(old, anchors=sizes)
    check("map: an existing map gains the anchors once (one write), nothing else changes",
          [t["id"] for t in m2.d["tags"]] == [0, 1, 11, 12, 13] and m2.version == v + 1
          and worldmap.MapStore(old, anchors=sizes).version == v + 1 and len(m2.d["landmarks"]) == 1)
    n = len(m.d["landmarks"])
    t = m.set_tag(12, 4000, 2500, -90)
    check("map: an anchor's pose by tape, no landmark made", t["source"] == "measured" and len(m.d["landmarks"]) == n
          and not any(lm.get("tag") == 12 for lm in m.d["landmarks"]))
    pose = m.car_pose_from_tag(12, 1000, 0, 180)
    check("map: a sighting of a taped anchor gives the car's home-frame pose (1 m out of a wall facing -y)",
          pose is not None and abs(pose[0] - 4000) < 1e-6 and abs(pose[1] - 1500) < 1e-6 and abs(pose[2] - 90) < 1e-6,
          str(pose))
    check("map: an untaped anchor gives no pose", m.car_pose_from_tag(13, 1000, 0, 180) is None)


def test_mission(d):
    p = Path(d) / "mission.json"
    ms = worldmap.MissionStore(p)
    check("mission: none yet, nothing on disk", ms.lines() == ["mission: none"] and not p.exists())
    m = ms.start("go to the chair and stop in front of it", "L2")
    check("mission: start writes m-0001 active, version 1", m["mission_id"] == "m-0001" and m["status"] == "active"
          and json.loads(p.read_text())["version"] == 1)
    check("mission: a second start while active is refused", bool(raises(lambda: ms.start("another"))))
    ms.update(nav_state="navigating", last_action={"tool": "go_to_landmark", "args": {"landmark_id": "L2"},
                                                   "result": "DONE"}, failure=True)
    check("mission: bad nav state refused", bool(raises(lambda: ms.update(nav_state="flying"))))
    ms2 = worldmap.MissionStore(p)
    changed = ms2.restarted()
    check("mission: reloads; a restart puts nav back to idle and writes it",
          changed and ms2.d["nav_state"] == "idle" and ms2.d["failure_count"] == 1
          and json.loads(p.read_text())["nav_state"] == "idle")
    ms2.finish("done")
    check("mission: finish, then finishing again is refused; bad status refused",
          ms2.d["status"] == "done" and bool(raises(lambda: ms2.finish("done")))
          and bool(raises(lambda: ms2.finish("exploded"))))
    m = ms2.start("go home")
    check("mission: next mission is m-0002", m["mission_id"] == "m-0002")
    return ms2


def test_text(m, ms):
    t = worldmap.world_state_text("RUN", 1234, {"x": 10, "y": -5, "h": 12, "age_ms": 40, "src": "tag0"},
                                  {"mode": "REMOTE", "preset": "none", "cmd": 0, "last_event": "DONE",
                                   "latched": None}, {"l": 820, "c": 1450, "r": 900, "age_ms": 30}, ms,
                                  [{"label": "chair", "bearing": -12, "dist": 1480, "src": "tof", "conf": 0.81}], m)
    print(t)
    need = ["schema: world-state/2", "pose: x=10 y=-5 h=12.0 age_ms=40 src=tag0", "tof: l=820 c=1450 r=900",
            "mission: id=m-0002 status=active", "chair  bearing=-12 dist=1480 src=tof conf=0.81",
            f"map: version={m.version}", "tags: 0 home x=0 y=0 h=0; 1 doorway x=3000 y=-1200 h=90"]
    check("text: the world-state text has every part", all(n in t for n in need),
          str([n for n in need if n not in t]))


# ---------------- robotd through the control socket ----------------
class Robotd:
    def __init__(self, fake, runs, state):
        self.stop = threading.Event()
        self.code = None
        self.sock = Path(state) / SOCKET_NAME
        self.t = threading.Thread(target=self._run, args=(fake, runs, state), daemon=True)
        self.t.start()
        end = time.monotonic() + 10
        while not self.sock.exists() and time.monotonic() < end and self.code is None:
            time.sleep(0.05)
        self.c = Client(self.sock, timeout_s=30)

    def _run(self, fake, runs, state):
        self.code = robotd.main(["--port", fake.port, "--voice", "off", "--state-dir", str(state), "--tag", "t10"],
                                runs_dir=runs, stop_event=self.stop)

    def close(self):
        self.c.close()
        self.stop.set()
        self.t.join(timeout=10)


def test_robotd():
    with tempfile.TemporaryDirectory() as runs:
        state = Path(runs) / "st"
        fake = FakeEsp32()
        rd = Robotd(fake, runs, state)
        c = rd.c
        s = c.call("status")
        check("robotd: control socket answers status; pose not anchored yet",
              s["ok"] and s["result"]["mode"] == "REMOTE" and s["result"]["pose"]["src"] == "none", str(s)[:200])
        check("robotd: map.json created in the state folder at version 1",
              json.loads((state / "map.json").read_text())["version"] == 1)

        r = c.call("tag_seen", tag_id=1, x_mm=1000, y_mm=0, theta_deg=180, distance_mm=1000)
        check("robotd: a doorway sighting before its pose is measured changes nothing",
              r["ok"] and not r["result"]["applied"], str(r))
        r = c.call("tag_set", tag_id=1, x_mm=3000, y_mm=-1200, heading_deg=90)
        check("robotd: doorway tag pose entered", r["ok"] and r["result"]["tag"]["source"] == "measured", str(r))
        r = c.call("tag_seen", tag_id=1, x_mm=1000, y_mm=0, theta_deg=180, distance_mm=1000)
        s = c.call("status")["result"]
        check("robotd: doorway sighting sets the ESP32 pose (POSE SET) to 3000, -200, -90",
              r["ok"] and r["result"]["applied"] and (s["pose"]["x"], s["pose"]["y"], s["pose"]["h"]) == (3000, -200, -90)
              and s["pose"]["src"] == "tag1", f"{r} {s['pose']}")
        r = c.call("tag_seen", tag_id=0, x_mm=900, y_mm=0, theta_deg=180, distance_mm=4500)
        check("robotd: a sighting 4.5 m away is not used", r["ok"] and not r["result"]["applied"], str(r))
        r = c.call("tag_seen", tag_id=0, x_mm=900, y_mm=50, theta_deg=178, distance_mm=900)
        s = c.call("status")["result"]
        check("robotd: home sighting sets the pose to 900, 50, 178",
              r["result"]["applied"] and (s["pose"]["x"], s["pose"]["y"], s["pose"]["h"]) == (900, 50, 178)
              and s["pose"]["src"] == "tag0", str(s["pose"]))

        r = c.call("pose_home")
        x0, y0, h0 = worldmap.home_spot()
        r = c.call("drive", mm=300, preset="slow")
        s = c.call("status")["result"]
        p = s["pose"]
        # facing the home tag (180), a forward drive moves toward the tag: x falls by about 300
        check("robotd: debug DRIVE 300 slow from the home spot: EVT DONE, x falls by about 300 (car faces the tag)",
              r["ok"] and r["result"]["kind"] == "DONE" and abs((x0 - p["x"]) - r["result"]["dist"]) <= 15
              and abs(r["result"]["dist"] - 300) <= 30 and abs(p["y"]) <= 15, f"{r} {p}")
        r = c.call("turn", deg=-90, preset="slow")
        s = c.call("status")["result"]
        check("robotd: debug TURN -90: EVT DONE, heading 180 - 90 = 90",
              r["ok"] and r["result"]["kind"] == "DONE" and abs(s["pose"]["h"] - 90) <= 8, f"{r} {s['pose']}")

        r = c.call("landmark_add", label="chair", x_mm=2000, y_mm=500, kind="furniture", conf=0.7, source="yolo")
        lid = r["result"]["landmark"]["id"] if r["ok"] else None
        r2 = c.call("landmark_label", landmark_id=lid, label="kitchen chair")
        r3 = c.call("mission_start", text="go to the kitchen chair", target=lid)
        r4 = c.call("mission_update", nav_state="navigating",
                    last_action={"tool": "go_to_landmark", "args": {"landmark_id": lid}, "result": "running"})
        ws = c.call("world_state")["result"]["text"]
        print(ws)
        check("robotd: landmark, label and mission through the socket show in the world state",
              all(x["ok"] for x in (r, r2, r3, r4)) and "kitchen chair" in ws and "nav: navigating" in ws
              and "src=home_spot" in ws and "1 doorway x=3000 y=-1200 h=90" in ws, ws[-300:])
        lms = c.call("landmarks")["result"]
        check("robotd: landmarks lists home, the doorway, the chair and both tags",
              [lm["kind"] for lm in lms["landmarks"]] == ["home", "doorway", "furniture"] and
              [t["id"] for t in lms["tags"]] == [0, 1, 11, 12, 13],
              str([lm["label"] for lm in lms["landmarks"]]))

        bad = {
            "unknown op": (c.call("fly"), "unknown_op"),
            "missing argument": (c.call("drive"), "bad_args"),
            "unexpected argument": (c.call("drive", mm=100, speed=3), "bad_args"),
            "drive too far": (c.call("drive", mm=2000), "bad_args"),
            "drive back past 150": (c.call("drive", mm=-200), "bad_args"),
            "drive 0": (c.call("drive", mm=0), "bad_args"),
            "fractional mm": (c.call("drive", mm=10.5), "bad_args"),
            "fast preset": (c.call("drive", mm=100, preset="fast"), "bad_args"),
            "turn 400": (c.call("turn", deg=400), "bad_args"),
            "unknown landmark label": (c.call("landmark_label", landmark_id="L99", label="x"), "unknown_landmark"),
            "mission target unknown": (c.call("mission_update", target="L42"), "unknown_landmark"),
            "second mission": (c.call("mission_start", text="another"), "bad_args"),
            "speak with voice off": (c.call("speak", text="hello"), "not_available"),
            "move the home tag": (c.call("tag_set", tag_id=0, x_mm=1, y_mm=0, heading_deg=0), "bad_args"),
        }
        wrong = {k: v[0] for k, v in bad.items() if v[0].get("ok") or v[0].get("error") != v[1]}
        check("robotd: bad requests get the right error code and never move the car", not wrong, str(wrong)[:400])
        log = (next(Path(runs).glob("*-t10")) / "robotd.log").read_text()
        check("robotd: every rejected request is a control line in robotd.log",
              log.count(" control op=") >= len(bad) and "error=unknown_op" in log)

        r = c.call("stop")
        check("robotd: stop is acknowledged", r["ok"] and r["result"]["acked"], str(r))
        rd.close()
        check("robotd: clean exit", rd.code == 0, str(rd.code))
        fake.close()

        # restart on the same state folder
        fake = FakeEsp32()
        rd = Robotd(fake, runs, state)
        m = rd.c.call("mission")["result"]
        lms = rd.c.call("landmarks")["result"]
        s = rd.c.call("status")["result"]
        rd.close()
        fake.close()
        check("robotd restart: the map and the mission reload; the active mission's nav is back to idle; "
              "the pose is not anchored again until a sighting",
              lms["version"] == json.loads((state / "map.json").read_text())["version"] and len(lms["landmarks"]) == 3
              and m["status"] == "active" and m["nav_state"] == "idle" and s["pose"]["src"] == "none",
              f"map v{lms['version']} mission {m['mission_id']} {m['status']} {m['nav_state']} src {s['pose']['src']}")

        # a map with a schema this code does not know: robotd refuses to start
        (state / "map.json").write_text(json.dumps({"schema": "map/9", "version": 1}))
        fake = FakeEsp32()
        code = robotd.main(["--port", fake.port, "--voice", "off", "--state-dir", str(state), "--tag", "t10b"],
                           runs_dir=runs, stop_event=threading.Event())
        fake.close()
        check("robotd: refuses to start with a map/9 file (exit 1)", code == 1, str(code))


def test_side():
    """obstacles.side_of and place(): the side as seen from the car, both signs, the dead band, end to end from a
    ToF column (column 0 is the car's leftmost) to the world-state line."""
    from robot import obstacles
    sides = [obstacles.side_of(b) for b in (30, 6, 5, 0, -5, -6, -30)]
    check("side: +30 left, +6 left, +5 ahead, 0 ahead, -5 ahead, -6 right, -30 right (left positive)",
          sides == ["left", "left", "ahead", "ahead", "ahead", "right", "right"], str(sides))
    far = obstacles.FAR_MM
    for col, want in ((0, "left"), (1, "left"), (6, "right"), (7, "right")):
        cols = [far] * 8
        cols[col] = 900
        cl = obstacles.place(obstacles.clusters(cols)[0])
        ok = cl["side"] == want and (cl["left_mm"] > 0) == (want == "left")
        check(f"side: an obstacle in ToF column {col} is on the car's {want} (left_mm sign agrees), the line says "
              f"side={want}", ok and f"side={want}" in obstacles.lines([cl])[1], f"{cl['side']} left_mm {cl['left_mm']}")
    cols = [far] * 8
    cols[3] = cols[4] = 900
    cl = obstacles.place(obstacles.clusters(cols)[0])
    check("side: columns 3 and 4 (straight on) are ahead", cl["side"] == "ahead", cl["side"])
    # facing the tag (h 180), box B at home y +130 is on the car's right: the side does not come from the home y
    cols = [far] * 8
    cols[5] = 1000
    cl = obstacles.place(obstacles.clusters(cols)[0], (1863, 111, 180))
    check("side: facing the home tag, an obstacle on the car's right has home y > the car's y and side right",
          cl["side"] == "right" and cl["y_mm"] > 111, f"{cl['side']} y {cl['y_mm']}")


def main():
    test_side()
    with tempfile.TemporaryDirectory() as d:
        m = test_map(d)
        test_tags(m)
        test_anchors(d)
        ms = test_mission(d)
        test_text(m, ms)
    test_robotd()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
