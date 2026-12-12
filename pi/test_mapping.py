#!/usr/bin/env python3
"""The mapping drive (semantic stage 4): robot/mapping.py, robot/housegraph.py, robot/mapimage.py, robotd's panorama
and mapping ops, pi/tools/map_session.py and check_s4_mapping.py. No hardware.

  unit      config (defaults, unknown key, a step that does not divide 360); the panorama plan (nearest first, then
            round the same way; relative base); /proc/net/wireless parsing; the anchor estimate on synthetic sightings
            with known answers (clean: exact; near fresh sightings outweigh far drifted ones; a noisy tag fails the
            spread limit; unanchored sightings are not used; the heading only from near ones); the loop closure on a
            synthetic return with a known dead-reckoning error and tag corrections applied meanwhile; trail edges and
            gaps; the store (version + 1, an older graph with later-stage data archived); map.png
  recorded  run 20261112-090000-demo (anchor 11 seen while driving, never nearer than 4.9 m) through map_session.py
            from-run and the builder: the trail's length and gaps, tag 11's position in the odometry frame but no face
            heading (nothing within heading_max_dist_mm), so not written; check_s4_mapping runs
  fake      the fake ESP32 (set B), robotd with simulated tags (home at the origin, anchor 11 on a side wall) and camera:
            mapping_start; teleop; a panorama in the home frame (6 headings, each within 5 deg, the thumbnails, the
            frames settled); pivot away and drive; a panorama cancelled by the stick (nothing kept, the car stopped);
            the dead reckoning knocked 150 mm off; a panorama cancelled by STOP; back to face tag 10; Finish: anchor
            11 estimated and written with tag_set, tag 12 not, the loop closure reports the 150 mm, house_graph.json
            version 1, map.png, Wi-Fi rows; check_s4_mapping on the session: ALL PASS (test criteria)
  relative  robotd never anchored: the panorama runs relative to its start heading and the place says so

Run: python3 pi/test_mapping.py [unit|recorded|fake|relative]   (fake about 60 s; run the fake cases alone, CLAUDE.md)
"""

import json
import math
import random
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tools"))
sys.path.insert(0, str(HERE / "sim"))
from robot import housegraph, mapimage, mapping  # noqa: E402
from robot.control import SOCKET_NAME  # noqa: E402
from robot.tags import CAMERA_AHEAD_MM  # noqa: E402

failures = []
TURN_B = (1.0, 0.15)
RUN = Path.home() / "runs" / "20261112-090000-demo"
CRIT = {"min_panoramas": 10, "heading_tol_deg": 5, "max_trail_gap_ms": 1000, "tags_seen": [10, 11, 12, 13],
        "anchors_judged": [11, 12, 13], "anchor_spread_mm": 200, "anchor_heading_spread_deg": 6,
        "anchor_min_sightings": 10, "anchor_min_heading_sightings": 5}


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def wrap(a):
    return (a + 180) % 360 - 180


# ---------------------------------------------------------------- synthetic sightings
def sight(tag, car, t=0, dr=(0, 0, 0), noise=None, rng=None, fix_mm=0, fix_ms=0, anchor="tag0", tid=11):
    """A sighting row of tag (x, y, H) seen from the true car pose; the recorded pose is the truth + dr (the dead
    reckoning's error). noise: (mm along the line of sight, bearing deg, theta deg) standard deviations."""
    x, y, h = car
    cx, cy = x + CAMERA_AHEAD_MM * math.cos(math.radians(h)), y + CAMERA_AHEAD_MM * math.sin(math.radians(h))
    vx, vy = tag[0] - cx, tag[1] - cy
    dist, brg = math.hypot(vx, vy), wrap(math.degrees(math.atan2(vy, vx)) - h)
    th = wrap(h - tag[2])
    H = math.radians(tag[2])
    dx, dy = x - tag[0], y - tag[1]
    tx, ty = dx * math.cos(H) + dy * math.sin(H), -dx * math.sin(H) + dy * math.cos(H)
    if noise:
        dist += rng.gauss(0, noise[0])
        brg += rng.gauss(0, noise[1])
        th += rng.gauss(0, noise[2])
    return {"t": t, "id": tid, "map_id": tid, "role": "anchor", "dist": dist, "brg": brg, "tag_h": 0,
            "tpose": [tx, ty, th], "pose": [x + dr[0], y + dr[1], h + dr[2]], "anchor": anchor,
            "home_fix_ms": fix_ms, "home_fix_mm": fix_mm}


def facing(tag, x, y):
    """The car's heading at (x, y) looking at the tag."""
    return math.degrees(math.atan2(tag[1] - y, tag[0] - x)) - 0.0


def sess_of(sightings, trail=(), fixes=(), places=()):
    return {"dir": None, "info": {"id": "synthetic"}, "trail": list(trail), "fixes": list(fixes),
            "sightings": list(sightings), "wifi": [], "frames": [], "places": list(places)}


def refused(tmp, text):
    p = Path(tmp) / "m.yaml"
    p.write_text(text)
    try:
        mapping.load(p)
        return False
    except ValueError:
        return True


def test_unit(tmp):
    cfg = mapping.load(Path(tmp) / "none.yaml")
    check("unit config: a missing file gives the defaults", cfg == mapping.DEFAULTS)
    check("unit config: the shipped mapping.yaml loads", mapping.load() == mapping.DEFAULTS,
          "shipped differs from DEFAULTS" if mapping.load() != mapping.DEFAULTS else "")
    check("unit config: an unknown key is refused", refused(tmp, "trail_hzz: 10\n"))
    check("unit config: pano_step_deg 70 (does not divide 360) is refused", refused(tmp, "pano_step_deg: 70\n"))
    check("unit config: link_lost_ms 5000 (over its limit) is refused", refused(tmp, "link_lost_ms: 5000\n"))

    p = mapping.pano_plan(170.0)
    check("unit plan: at 170, 180 first then round left: 180, -120, -60, 0, 60, 120",
          [round(a) % 360 for a in p] == [180, 240, 300, 0, 60, 120], str(p))
    p = mapping.pano_plan(-25.0)
    check("unit plan: at -25, 0 first then left (the way of the first pivot)",
          [round(a) % 360 for a in p] == [0, 60, 120, 180, 240, 300], str(p))
    p = mapping.pano_plan(40.0)
    check("unit plan: at 40, 60 first then left", [round(a) for a in p][:2] == [60, 120], str(p))
    p = mapping.pano_plan(-35.0)
    check("unit plan: at -35, -60 first then right", [round(a) % 360 for a in p][:3] == [300, 240, 180], str(p))
    p = mapping.pano_plan(37.0, 60, base=37.0)
    check("unit plan relative: the start heading first, every step 60 from it",
          abs(p[0] - 37) < 1e-9 and sorted(round(wrap(a - 37)) % 360 for a in p) == [0, 60, 120, 180, 240, 300], str(p))

    w = Path(tmp) / "wireless"
    w.write_text("Inter-| sta-|   Quality        |   Discarded packets               | Missed | WE\n"
                 " face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22\n"
                 " wlan0: 0000   52.  -58.  -256        0      0      0      0      0        0\n")
    check("unit wifi: /proc/net/wireless parsed", mapping.read_wifi(w) == {"iface": "wlan0", "quality": 52.0,
                                                                          "dbm": -58.0}, str(mapping.read_wifi(w)))
    check("unit wifi: no file: None", mapping.read_wifi(Path(tmp) / "nope") is None)

    # anchor estimate
    rng = random.Random(5)
    tag = (1500.0, 2200.0, -90.0)
    clean = []
    for i in range(30):
        x, y = 1000 + 40 * i, 900 + rng.uniform(-200, 200)
        clean.append(sight(tag, (x, y, facing(tag, x, y) + rng.uniform(-20, 20)), t=i * 100, fix_mm=500, fix_ms=5000))
    e = housegraph.estimate_tag(clean, cfg)
    check("unit anchor clean: position within 2 mm, heading within 0.2 deg, spread under 2 mm",
          math.hypot(e["x_mm"] - tag[0], e["y_mm"] - tag[1]) <= 2 and abs(wrap(e["heading_deg"] - tag[2])) < 0.2
          and e["spread_mm"] < 2, str(e))
    check("unit anchor clean: passes the limits", housegraph.judge_tag(e, CRIT)[0], housegraph.judge_tag(e, CRIT)[1])

    near = []
    for i in range(25):
        x, y = 1300 + 20 * i, 1000 + rng.uniform(-150, 150)
        near.append(sight(tag, (x, y, facing(tag, x, y)), noise=(15, 0.5, 2), rng=rng, fix_mm=800, fix_ms=8000))
    far = []
    for i in range(60):                      # far and long after the fix: the dead reckoning 640 mm off
        x, y = -1500 + 30 * i, -800
        far.append(sight(tag, (x, y, facing(tag, x, y)), dr=(500, -400, 4), noise=(80, 1, 5), rng=rng,
                         fix_mm=25000, fix_ms=180000))
    e = housegraph.estimate_tag(near + far, cfg)
    flat = dict(cfg, tag_err_frac=0, drift_frac=0, drift_mm_s=0, outlier_k=10, outlier_min_mm=10000)
    u = housegraph.estimate_tag(near + far, flat)
    de = math.hypot(e["x_mm"] - tag[0], e["y_mm"] - tag[1])
    du = math.hypot(u["x_mm"] - tag[0], u["y_mm"] - tag[1])
    check("unit anchor weights: near fresh sightings outweigh 60 far drifted ones (weighted within 40 mm; equal "
          "weights over 150 mm off)", de <= 40 and du > 150, f"weighted {de:.0f} mm, equal weights {du:.0f} mm")
    check("unit anchor weights: the heading only from sightings within heading_max_dist_mm",
          e["n_heading"] <= len(near) and abs(wrap(e["heading_deg"] - tag[2])) < 2, str(e))
    noisy = [sight(tag, (1300 + 20 * i, 1100, facing(tag, 1300 + 20 * i, 1100)), noise=(350, 6, 15), rng=rng,
                   fix_mm=500, fix_ms=4000) for i in range(30)]
    en = housegraph.estimate_tag(noisy, cfg)
    ok, why = housegraph.judge_tag(en, CRIT)
    check("unit anchor gate: a noisy tag's spread is over the limit: not passed", not ok and "spread" in why, why)
    few = housegraph.estimate_tag(clean[:5], cfg)
    check("unit anchor gate: 5 sightings is too few", not housegraph.judge_tag(few, CRIT)[0],
          housegraph.judge_tag(few, CRIT)[1])
    un = [dict(r, anchor="none", home_fix_ms=None, home_fix_mm=None) for r in clean]
    check("unit anchor: sightings taken while not anchored are not used", housegraph.estimate_tag(un, cfg)["n"] == 0)
    check("unit anchor: ...unless need_anchored is false",
          housegraph.estimate_tag(un, dict(cfg, need_anchored=False))["n"] == 30)

    # loop closure: tag 10 at the origin facing +x; out and back with the dead reckoning off at the return
    home = (0.0, 0.0, 0.0)
    rows, trail, fixes = [], [], []
    t = 0
    for i in range(15):                      # visit 1, at 1.2 m, pose = truth
        car = (1200.0, 0.0, 180.0)
        rows.append(sight(home, car, t=t, tid=10, noise=(5, 0.3, 1.5), rng=rng))
        trail.append({"k": "pose", "t": t, "x": 1200, "y": 0, "h": 180})
        t += 100
    for i in range(80):                      # away: 8 m out and back, no sightings
        x = 1200 + 100 * min(i, 79 - i)
        trail.append({"k": "pose", "t": t, "x": x, "y": 0, "h": 0})
        t += 500
    err = (-150.0, 80.0, -3.0)               # dead reckoning minus truth at the return
    corr = [0.0, 0.0, 0.0]
    for i in range(20):                      # visit 2: the filter corrects 25 mm / 0.5 deg per sighting meanwhile
        truth = (1300.0, 50.0, 180.0)
        dr = (err[0] + corr[0], err[1] + corr[1], err[2] + corr[2])
        rows.append(sight(home, truth, t=t, tid=10, dr=dr, noise=(5, 0.3, 1.5), rng=rng))
        trail.append({"k": "pose", "t": t, "x": truth[0] + dr[0], "y": truth[1] + dr[1], "h": 180 + dr[2]})
        if i % 2 == 0:
            step = (math.copysign(min(25, abs(dr[0])), -dr[0]), math.copysign(min(25, abs(dr[1])), -dr[1]),
                    math.copysign(min(0.5, abs(dr[2])), -dr[2]))
            before = [truth[0] + dr[0], truth[1] + dr[1], 180 + dr[2]]
            fixes.append({"k": "fix", "t": t + 10, "src": "tag0", "home": 1, "before": before,
                          "after": [before[0] + step[0], before[1] + step[1], before[2] + step[2]]})
            corr = [corr[0] + step[0], corr[1] + step[1], corr[2] + step[2]]
        t += 100
    lc = housegraph.loop_closure(sess_of(rows, trail, fixes), dict(cfg, loop_min_mm=3000), 10)
    check("unit loop closure: the known error comes back (truth minus dead reckoning 150, -80 mm, 3 deg; within 15 "
          "mm and 1.5 deg) though the filter corrected meanwhile",
          lc["reported"] and abs(lc["dx_mm"] - 150) <= 15 and abs(lc["dy_mm"] + 80) <= 15 and abs(lc["dh_deg"] - 3) <= 1.5,
          str(lc))
    check("unit loop closure: the loop's length", lc.get("loop_mm", 0) > 7000, str(lc.get("loop_mm")))
    one = housegraph.loop_closure(sess_of(rows[:15], trail[:15]), cfg, 10)
    check("unit loop closure: one visit only: not reported, says why", not one["reported"] and "one visit" in one["why"])

    trail = [{"k": "pose", "t": i * 100, "x": i * 10, "y": 0, "h": 0} for i in range(300)]
    trail.insert(150, {"k": "pose", "t": 14_950, "x": 1495, "y": 0, "h": 0})
    trail = sorted(trail, key=lambda r: r["t"])
    trail[-1]["t"] = trail[-2]["t"] + 1500
    check("unit gaps: the longest gap found", housegraph.gaps(trail)[0] == 1500, str(housegraph.gaps(trail)))
    pl = [{"id": "p01", "t": 1000, "t_end": 3000, "pose": [300, 0, 0]},
          {"id": "p02", "t": 20000, "t_end": 22000, "pose": [2000, 0, 0]}]
    ed = housegraph.trail_edges(pl, trail, 100)
    check("unit edges: one trail edge p01 to p02, its length and a point every 100 mm",
          len(ed) == 1 and ed[0]["from"] == "p01" and abs(ed[0]["length_mm"] - 1700) < 15
          and 15 <= len(ed[0]["polyline"]) <= 19, str({k: v for k, v in ed[0].items() if k != "polyline"}))

    st = housegraph.Store(tmp)
    g1, _ = st.write(dict(housegraph.empty(), session="a"))
    g2, arch = st.write(dict(housegraph.empty(), session="a"))
    check("unit store: version + 1 per write, schema checked on load", g1["version"] == 1 and g2["version"] == 2
          and st.load()["version"] == 2 and arch is None)
    old = st.load()
    old["landmarks"] = [{"id": "L1"}]
    housegraph.write_atomic(st.path, old)
    g3, arch = st.write(dict(housegraph.empty(), session="b"))
    check("unit store: a graph with later-stage data from another session is archived first",
          g3["version"] == 3 and arch is not None and json.loads(Path(arch).read_text())["landmarks"] == [{"id": "L1"}],
          str(arch))

    g = dict(housegraph.empty(), places=[{"id": "p01", "pose": [500, 200, 90], "frame": "home"}],
             tags=[{"id": 10, "role": "home", "x_mm": 0, "y_mm": 0, "heading_deg": 0},
                   {"id": 11, "role": "anchor", "x_mm": 1500, "y_mm": 2200, "heading_deg": -90, "spread_mm": 40,
                    "ok": True}])
    sess = sess_of([], [{"t": i * 100, "x": 300 + 20 * i, "y": 10 * i, "h": 0} for i in range(50)])
    sess["wifi"] = [{"t": i * 1000, "dbm": -50 - 5 * i} for i in range(6)]
    out = Path(tmp) / "map.png"
    wh = mapimage.save(out, g, sess, cfg, "unit")
    check("unit map.png written", out.exists() and out.stat().st_size > 2000 and wh[0] >= 480, str(wh))


# ---------------------------------------------------------------- recorded
def test_recorded(tmp):
    import check_s4_mapping
    import map_session
    if not RUN.exists():
        print(f"[skip] recorded: {RUN} not on this machine")
        return
    d = map_session.from_run(RUN, Path(tmp) / "s", "test")
    sess = mapping.load_session(d)
    n_st = sum(1 for ln in (RUN / "bridge.log").read_text().splitlines() if " RX ST " in ln)
    check("recorded: every ST line is a trail row", len(sess["trail"]) == n_st, f"{len(sess['trail'])} of {n_st}")
    check("recorded: 1575 sightings of tag 11", sum(r["id"] == 11 for r in sess["sightings"]) == 1575)
    cfg = dict(mapping.load(), need_anchored=False, max_dist_mm=6000)
    rep = housegraph.finish(d, 10, [11, 12, 13], None, cfg=cfg, crit=CRIT)
    a = rep["anchors"]["11"]
    check("recorded: the trail is 13 m, the longest gap about a second", 12000 < rep["trail_mm"] < 15000
          and rep["max_gap_ms"] < 1500, f"{rep['trail_mm']} mm, gap {rep['max_gap_ms']} ms")
    check("recorded: tag 11 from 4.9 m and more: a position estimate, but no sighting near enough for the face "
          "heading, so not passed and nothing written",
          a["n"] > 500 and a["n_heading"] == 0 and not a["ok"] and "heading" in a["why"] and rep["written"] == [],
          f"n {a['n']}, spread {a['spread_mm']} mm, nearest {a['nearest_mm']}, {a['why']}")
    check("recorded: no tag 10 in that run: the loop closure says so", not rep["loop_closure"]["reported"],
          rep["loop_closure"].get("why"))
    check("recorded: house_graph.json and map.png in the session", (d / "house_graph.json").exists()
          and (d / "map.png").exists())
    r = check_s4_mapping.analyze_dir(d, CRIT)
    print(r.text())
    check("recorded: check_s4_mapping runs (and fails: it was not a mapping drive)", r.rows and not r.passed)


# ---------------------------------------------------------------- fake
def poll(rig, cond, s, op="teleop_state", **kw):
    end = time.monotonic() + s
    r = None
    while time.monotonic() < end:
        r = rig.call(op, **kw)
        if r.get("ok") and cond(r["result"]):
            return r["result"]
        time.sleep(0.1)
    return r and r.get("result")


def pivot_to(rig, st, h, s=8):
    """Pivot with the stick until the true heading is within 8 deg of h, then centre."""
    end = time.monotonic() + s
    while time.monotonic() < end:
        d = wrap(h - rig.world.truth.pose[2])
        if abs(d) < 8:
            break
        st.set(0.6 if d < 0 else -0.6, 0)
        time.sleep(0.05)
    st.set(0, 0)
    time.sleep(0.6)


def test_config(tmp, **over):
    p = Path(tmp) / "mapping_test.yaml"
    p.write_text("".join(f"{k}: {v}\n" for k, v in over.items()))
    return p


def test_fake(tmp):
    import check_s4_mapping
    from sim.sim_world import WorldScene
    from test_go_to_tag import Rig
    from test_teleop import Stick
    mapping.CONFIG = test_config(tmp, loop_min_mm=400, visit_gap_s=2)
    tag11 = (1500.0, 1700.0, -90.0, 280)
    rig = Rig(tmp, (1500.0, 0.0, 180.0), tags={0: (0, 0, 0), 11: tag11}, scene=WorldScene(turn=TURN_B),
              args=["--max-speed", "420"])
    sock = rig.state / SOCKET_NAME
    wifi = Path(tmp) / "wireless"
    wifi.write_text("h\nh\n wlan0: 0000   48.  -61.  -256 0 0 0 0 0 0\n")
    rig.d.wifi_path = wifi
    st = None
    try:
        rig.anchor()
        r = rig.call("mapping_start")
        check("fake: mapping_start: a session folder", r["ok"] and r["result"]["active"] and
              Path(r["result"]["dir"]).is_dir(), str(r)[:200])
        sdir = Path(r["result"]["dir"])
        r = rig.call("teleop_panorama", owner="pageA")
        check("fake: a panorama without a teleop session is refused (not_active)", not r["ok"] and
              r["error"] == "not_active", str(r)[:120])
        r = rig.call("teleop_start", owner="pageA", speed="slow")
        st = Stick(sock, "pageA")
        st.on.set()
        time.sleep(0.4)
        r = rig.call("go_home")
        check("fake: other motion ops still refused while mapping and teleop run", not r["ok"] and
              r["error"] == "teleop_active")
        t_req = time.monotonic()
        r = rig.call("teleop_panorama", owner="pageA")
        check("fake: teleop_panorama starts (the state shows it)", r["ok"] and r["result"]["pano"] is not None,
              str(r)[:200])
        res = poll(rig, lambda s: s.get("pano") is None and s.get("pano_last"), 40, owner="pageA")
        took = time.monotonic() - t_req
        pl = res and res["pano_last"]
        check("fake panorama: kept with 6 frames", pl and pl["kept"] and pl["frames"] == 6, str(pl))
        place = json.loads((sdir / "places.jsonl").read_text().splitlines()[0])
        errs = [abs(wrap(f["heading_deg"] - f["target_deg"])) for f in place["frames"]]
        targets = sorted(round(f["target_deg"]) % 360 for f in place["frames"])
        check("fake panorama: home frame, targets 0, 60 ... 300", place["frame"] == "home" and
              targets == [0, 60, 120, 180, 240, 300], f"{place['frame']} {targets}")
        check("fake panorama: every heading reached within 5 deg (the gyro's)", max(errs) <= 5, str(errs))
        truth = rig.world.truth.pose[2]
        check("fake panorama: the true heading at the end matches the last frame within 5 deg",
              abs(wrap(truth - place["frames"][-1]["heading_deg"])) <= 5,
              f"truth {truth:.1f}, frame {place['frames'][-1]['heading_deg']}")
        files = [sdir / f["file"] for f in place["frames"]]
        thumbs = [sdir / t for t in pl["thumbs"]]
        check("fake panorama: six frames and six thumbnails on disk, full 640x360",
              all(f.exists() for f in files + thumbs) and _size(files[0]) == (640, 360), str(_size(files[0])))
        clog = rig.log("controller.log")
        settled = all(f["t"] >= _evt_t(clog, place["id"], f["k"]) + 300 for f in place["frames"])
        check("fake panorama: each frame taken at least 300 ms after its pivot ended", settled)
        check("fake panorama: the place lists the tags seen and the ToF per heading", 0 in place["tags_seen"] and
              len(place["tof"]) == 6 and all("c" in t for t in place["tof"]), str(place["tags_seen"]))
        check("fake panorama: it took under 25 s", took < 25, f"{took:.1f} s")
        check("fake panorama: the pose filter is not held after it", not rig.d.posefilter.holding)

        # face away from tag 10 and drive out
        pivot_to(rig, st, 0)
        st.set(0, 1)
        time.sleep(2.0)
        st.set(0, 0)
        time.sleep(0.6)
        x_out = rig.world.truth.pose[0]
        check("fake: drove away from tag 10", x_out > 1900, f"x {x_out:.0f}")

        # cancel by the stick
        r = rig.call("teleop_panorama", owner="pageA")
        s1 = poll(rig, lambda s: s.get("pano") and s["pano"]["k"] >= 1 and s["pano"]["phase"] == "turning", 15,
                  owner="pageA")
        p_before = list(rig.world.truth.pose)
        st.set(0.8, 0)
        res = poll(rig, lambda s: s.get("pano") is None, 3, owner="pageA")
        st.set(0, 0)
        time.sleep(0.6)
        moved = abs(wrap(rig.world.truth.pose[2] - p_before[2]))
        pl = res and res["pano_last"]
        check("fake cancel by stick: cancelled at once, nothing kept", s1 is not None and pl and not pl["kept"] and
              pl["result"] == "stick", str(pl))
        check("fake cancel by stick: the car stopped (under 25 deg after the cancel)", moved < 25, f"{moved:.0f} deg")
        check("fake cancel by stick: no partial folder left, one place in places.jsonl",
              not list((sdir / "panoramas").glob(".*")) and len((sdir / "places.jsonl").read_text().splitlines()) == 1)
        tx = [ln for ln in rig.log("bridge.log").splitlines() if " TX " in ln and (" STOP" in ln or " BRAKE" in ln)]
        check("fake cancel by stick: STOP on the wire", any(int(ln.split()[0]) >= rig.d.clock.ms() - 3000 for ln in tx))

        # knock the dead reckoning 150 mm off (the car carried sideways)
        tr = rig.world.truth.pose
        rig.sim.truth = [tr[0], tr[1] + 150, tr[2]]

        # cancel by STOP
        r = rig.call("teleop_panorama", owner="pageA")
        poll(rig, lambda s: s.get("pano") and s["pano"]["k"] >= 1, 15, owner="pageA")
        rig.call("stop", why="joystick")
        res = poll(rig, lambda s: not s.get("active"), 3, owner="pageA")
        pl = res and res.get("pano_last")
        check("fake cancel by STOP: the session ends, the panorama is not kept", pl and not pl["kept"] and
              pl["result"] == "stopped", str(pl))
        st.close()

        # back to tag 10
        r = rig.call("teleop_start", owner="pageA", speed="slow")
        st = Stick(sock, "pageA")
        st.on.set()
        time.sleep(0.4)
        pivot_to(rig, st, 180)
        time.sleep(3.0)
        r = rig.call("mapping_finish")
        check("fake: mapping_finish: the report", r["ok"], str(r)[:300])
        rep = r["result"]
        a11, a12 = rep["anchors"]["11"], rep["anchors"]["12"]
        d11 = math.hypot(a11.get("x_mm", 0) - tag11[0], a11.get("y_mm", 0) - tag11[1]) if a11.get("n") else None
        check("fake anchors: tag 11 estimated within 60 mm and 3 deg of where it is", d11 is not None and d11 <= 60
              and abs(wrap(a11["heading_deg"] - tag11[2])) <= 3, f"{d11} mm, {a11}")
        check("fake anchors: tag 11 passed and was written with tag_set; map.json has it", 11 in rep["written"] and
              rig.d.map.tag(11)["source"] == "measured", str(rig.d.map.tag(11)))
        check("fake anchors: tag 12 never seen: not written, says why", 12 not in rep["written"] and not a12["ok"],
              a12.get("why"))
        lc = rep["loop_closure"]
        check("fake loop closure: reported, about the 150 mm the car was knocked (dy 150 +- 50, dx under 60)",
              lc.get("reported") and abs(lc["dy_mm"] - 150) <= 50 and abs(lc["dx_mm"]) <= 60, str(lc))
        g = json.loads((rig.state / "house_graph.json").read_text())
        check("fake graph: the state folder's house_graph.json, version 1, one place, tags 0 and 11 to 13",
              g["schema"] == housegraph.SCHEMA and g["version"] == 1 and len(g["places"]) == 1
              and sorted(t["id"] for t in g["tags"]) == [0, 11, 12, 13], str({k: g[k] for k in ("version", "session")}))
        check("fake graph: map.png in the session", (sdir / "map.png").exists())
        wf = mapping.read_jsonl(sdir / "wifi.jsonl")
        check("fake recorder: Wi-Fi rows at about 1 Hz with the dBm, the pose and the page's stick age",
              len(wf) >= 10 and wf[-1]["dbm"] == -61 and wf[-1]["pose"] and any(w["stick_age_ms"] is not None for w in wf),
              f"{len(wf)} rows, last {wf[-1] if wf else None}")
        sess = mapping.load_session(sdir)
        rate = len(sess["trail"]) / ((sess["trail"][-1]["t"] - sess["trail"][0]["t"]) / 1000)
        check("fake recorder: the trail at about 10 Hz, no gap over 1 s", 8 <= rate <= 12 and
              housegraph.gaps(sess["trail"])[0] <= 1000, f"{rate:.1f} Hz, gap {housegraph.gaps(sess['trail'])[0]} ms")
        check("fake recorder: tag fixes in the trail (the return)", any(f["home"] for f in sess["fixes"]))
        check("fake recorder: driving frames at about 2 Hz with poses", len(sess["frames"]) >= 20 and
              all(f["pose"] for f in sess["frames"]) and (sdir / sess["frames"][0]["file"]).exists(),
              str(len(sess["frames"])))
        sg = [s for s in sess["sightings"] if s["id"] == 11]
        check("fake recorder: sightings carry the pose, the anchor and the time since the home fix",
              sg and all(s["pose"] and s["anchor"] != "none" and s["home_fix_ms"] is not None for s in sg))
        crit = dict(CRIT, min_panoramas=1, tags_seen=[0, 11], anchors_judged=[11])
        rr = check_s4_mapping.analyze_dir(sdir, crit)
        print(rr.text())
        check("fake: check_s4_mapping on the session (test criteria): ALL PASS", rr.passed)
        r = rig.call("mapping_state")
        check("fake: mapping_state after Finish: not active, the last report", r["ok"] and not r["result"]["active"]
              and r["result"]["last"]["id"] == sdir.name)
    finally:
        if st is not None:
            st.close()
        rig.close()
        mapping.CONFIG = HERE / "config" / "mapping.yaml"


def test_relative(tmp):
    from sim.sim_world import WorldScene
    from test_go_to_tag import Rig
    from test_teleop import Stick
    rig = Rig(tmp, (1500.0, 0.0, 30.0), tags={0: (0, 0, 0)}, scene=WorldScene(turn=TURN_B))
    st = None
    try:
        r = rig.call("status")
        check("relative: robotd's heading is unknown", r["result"]["pose"]["heading"] == "unknown",
              r["result"]["pose"].get("src"))
        rig.call("mapping_start")
        rig.call("teleop_start", owner="pageA")
        st = Stick(rig.state / SOCKET_NAME, "pageA")
        st.on.set()
        time.sleep(0.4)
        h0 = rig.call("status")["result"]["pose"]["h"]
        rig.call("teleop_panorama", owner="pageA")
        res = poll(rig, lambda s: s.get("pano") is None and s.get("pano_last"), 40, owner="pageA")
        r = rig.call("mapping_finish")
        sdir = Path(r["result"].get("id") and rig.d.maps_dir / r["result"]["id"])
        place = mapping.read_jsonl(sdir / "places.jsonl")
        place = place[0] if place else {}
        offs = sorted(round(wrap(f["target_deg"] - h0)) % 360 for f in place.get("frames", []))
        errs = [abs(wrap(f["heading_deg"] - f["target_deg"])) for f in place.get("frames", [])]
        check("relative: kept, flagged relative, not anchored", res and res["pano_last"]["kept"] and
              place.get("frame") == "relative" and place["quality"]["anchored"] is False, str(place.get("quality")))
        check("relative: targets every 60 deg from the start heading, each reached within 5 deg",
              offs == [0, 60, 120, 180, 240, 300] and errs and max(errs) <= 5, f"{offs} {errs}")
        check("relative: no anchor from sightings during the panorama (the filter held, the car moving)",
              rig.call("status")["result"]["pose"]["heading"] == "unknown")
        # the page's routes (pi/tools/joystick.py)
        import threading
        import joystick
        from test_teleop import http
        srv = joystick.make_server(rig.state, 0, "127.0.0.1")
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        port = srv.server_address[1]
        try:
            code, _, body = http(port, "/")
            check("page: the mapping row and Panorama here are on the page", code == 200 and b"Start mapping" in body
                  and b"Panorama here" in body)
            code, _, body = http(port, "/map/state")
            ms = json.loads(body)
            check("page: /map/state gives the last session", ms["ok"] and ms["result"]["last"]["id"] == sdir.name)
            code, ctype, body = http(port, f"/mapfile/{sdir.name}/map.png")
            check("page: the map image is served", code == 200 and ctype == "image/png" and body[:4] == b"\x89PNG")
            code, ctype, body = http(port, f"/mapfile/{sdir.name}/{place['frames'][0]['file'].replace('/h0', '/t0')}")
            check("page: a panorama thumbnail is served", code == 200 and ctype == "image/jpeg")
            bad = []
            for path in (f"/mapfile/{sdir.name}/session.json", f"/mapfile/{sdir.name}/..%2F..%2Fstate%2Fmap.json",
                         f"/mapfile/{sdir.name}/../../x.png", "/mapfile/other/map.png"):
                try:
                    code = http(port, path)[0]
                except Exception as e:      # noqa: BLE001 - urllib raises on 404
                    code = getattr(e, "code", None)
                if code != 404:
                    bad.append((path, code))
            check("page: only .jpg and .png inside the session folder robotd names", not bad, str(bad))
            r = json.loads(http(port, "/map/start", {})[2])
            check("page: Start mapping through the page", r["ok"] and r["result"]["active"])
            r = json.loads(http(port, "/pano", {"owner": "pageA"})[2])
            check("page: Panorama here through the page starts one", r["ok"] and r["result"]["pano"] is not None,
                  str(r)[:160])
            time.sleep(1.0)
            r = json.loads(http(port, "/stick", {"owner": "pageA", "seq": 10 ** 6, "x": 0, "y": 1, "rtt_ms": 42})[2])
            check("page: a stick push through the page cancels it", r["ok"] and r["result"]["pano"] is None and
                  r["result"]["pano_last"]["result"] == "stick", str(r.get("result", {}).get("pano_last")))
            check("page: the page's round trip reached robotd", rig.d.page_rtt and rig.d.page_rtt[0] == 42)
            r = json.loads(http(port, "/map/finish", {})[2])
            check("page: Finish mapping through the page", r["ok"] and r["result"]["places"] == 0, str(r)[:160])
        finally:
            srv.shutdown()
            srv.server_close()
            srv.link.close()
    finally:
        if st is not None:
            st.close()
        rig.close()


def _size(p):
    import cv2
    img = cv2.imread(str(p))
    return None if img is None else (img.shape[1], img.shape[0])


def _evt_t(clog, pid, k):
    """Pi ms of the panorama's TURN EVT before frame k (or its plan line when the first heading needed no pivot)."""
    t = None
    for ln in clog.splitlines():
        if f" panorama event=plan id={pid} " in ln or (f" panorama event=evt id={pid} k={k} " in ln):
            t = int(ln.split()[0])
        if f" panorama event=frame id={pid} k={k} " in ln:
            return t or 0
    return t or 0


def main():
    which = sys.argv[1:] or ["unit", "recorded", "fake", "relative"]
    for w in which:
        with tempfile.TemporaryDirectory() as tmp:
            {"unit": test_unit, "recorded": test_recorded, "fake": test_fake, "relative": test_relative}[w](tmp)
    print("ALL OK" if not failures else f"FAILED: {failures}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
