#!/usr/bin/env python3
"""Map validation and drift correction (semantic stage 5): robot/posegraph.py, robot/mapcorrect.py, map_session.py
correct, the session folders, robotd's session kinds, the camera delay measurement. No hardware.

  unit       SE(2) helpers; the raw odometry takes POSE SET fixes back out; keyframes at pivots and every
             pg_kf_step_mm; the Jacobians against numeric differences; the structured solve against a dense one
  synthetic  a drive with known truth (out along a straight, round a loop, back the same way, panoramas), odometry
             with a distance scale error, a turn scale error and gyro bias, two tag corrections in the recording, tag
             sightings with noise and flipped angles: the correction must recover anchors 12 and 13 (position and
             facing), leave 11's facing unmeasured (never near), bring the trail and the repeat passes nearer the
             truth, and shrink the held-out loop closure; with a 2 deg camera yaw in the sightings, the solved yaw
  merge      an anchor pass (head-on to tag 11 from 2.5 m to 1 m) added to the drive: 11's facing measured and within
             the limits, the base's places kept, anchor_sessions_of finds the pass, the house graph updated (version
             + 1, pose_raw kept), refused for another session's graph
  folders    find_session by path, by id in the maps folder and in the old one, the newest of a kind; robotd started
             with --runs-dir (as demo_up does) writes sessions to the maps folder, not runs-dir/maps
  recorded   session 20261113-090000 (when it is on this Pi): the numbers stage 5 reported
  fake       robotd's session kinds on the fake ESP32: a full map writes the graph; a second one keeps it unless
             replace_places; an anchor pass corrects (places kept, anchor_sessions); a check drive writes nothing
  camera     camera_delay.py on the simulated camera: frames shown, the delay measured and under its limit

Run: python3 pi/test_map_correction.py [unit|synthetic|merge|folders|recorded|fake|camera]
(fake and camera about 20 s each; run them alone, CLAUDE.md)
"""

import json
import math
import random
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402

from robot import housegraph, mapcorrect, mapping, posegraph as pg  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""), flush=True)
    if not ok:
        failures.append(label)


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


CRIT = {"anchor_min_sightings": 10, "anchor_min_heading_sightings": 5, "anchor_sd_mm": 60, "anchor_sd_per_m_mm": 12,
        "anchor_heading_sd_deg": 2.5, "anchor_visits_agree_mm": 150}
SIZES = {10: 162.6, 11: 162.6, 12: 162.6, 13: 162.6}
# Tag 12 on a side wall of the straight, facing across it: seen on the way out and on the way back (a tag seen on one
# pass only anchors nothing: its place and that pass's heading trade off). Tag 11 at the far end of the line south.
TAGS = {10: (0.0, 0.0, 0.0), 11: (1500.0, -4800.0, 90.0), 12: (2500.0, 4000.0, 180.0), 13: (-3200.0, 7300.0, 0.0)}


# ---------------------------------------------------------------- a synthetic drive
def route_main():
    """Out from in front of tag 10, south toward 11, north up a straight, round a loop past 13, back down the
    straight past 12, home. ("drive", mm), ("pivot", to heading), ("wait", s), ("pano",), ("place",)."""
    return [("wait", 3), ("place",), ("pano",), ("pivot", -90), ("drive", 2000), ("place",), ("pano",), ("pivot", 90),
            ("drive", 8000), ("pivot", 0), ("drive", 2000), ("place",), ("pano",), ("pivot", 90), ("drive", 2000),
            ("pivot", 180), ("drive", 6000), ("wait", 2), ("place",), ("pivot", -90), ("drive", 1500), ("pivot", 0),
            ("drive", 4000), ("pivot", -90), ("drive", 5800), ("pivot", 180), ("wait", 4)]


def route_anchor():
    """Anchor pass: in front of tag 10, then head-on to tag 11 from about 4.6 m to 1.0 m, and back."""
    return [("wait", 3), ("pivot", -90), ("drive", 3600), ("wait", 2), ("pivot", 90), ("drive", 3600), ("pivot", 180),
            ("wait", 3)]


def simulate(route, start, rng, t0=100000, yaw_deg=0.0, scale=0.015, turn=0.012, bias_dps=0.006, fixes=True,
             outliers=0.08):
    """(truth [(t, x, y, h)], session dict as mapping.load_session gives it). The recording: robotd's pose is the
    dead reckoning (drifting) from the true start, with two tag corrections on the way out."""
    dt = 0.1
    x, y, h = start
    rx, ry, rh = start
    t = t0
    truth, trail, fixrows, sight, places = [], [], [], [], []
    pending_fix = []

    def step(ds, dh):
        nonlocal x, y, h, rx, ry, rh, t
        h = wrap(h + dh)
        x += ds * math.cos(math.radians(h))
        y += ds * math.sin(math.radians(h))
        rh = wrap(rh + dh * (1 + turn) + bias_dps * dt + rng.gauss(0, 0.02))
        dsm = ds * (1 + scale) + rng.gauss(0, 0.3)
        rx += dsm * math.cos(math.radians(rh))
        ry += dsm * math.sin(math.radians(rh))
        t += int(dt * 1000)
        truth.append((t, x, y, h))
        row = {"k": "pose", "t": t, "x": round(rx), "y": round(ry), "h": round(rh, 1), "src": "gyro", "anchor": "tag0",
               "vl": round(ds / dt), "vr": round(ds / dt)}
        if pending_fix:
            row["fixed"] = 1
            pending_fix.clear()
        trail.append(row)
        see()

    def see():
        for tid, (X, Y, F) in TAGS.items():
            hr = math.radians(h)
            cx, cy = x + 170 * math.cos(hr), y + 170 * math.sin(hr)
            vx, vy = X - cx, Y - cy
            d = math.hypot(vx, vy)
            brg = wrap(math.degrees(math.atan2(vy, vx)) - h)
            facing = abs(wrap(math.degrees(math.atan2(-vy, -vx)) - F))
            if d > 5000 or abs(brg) > 40 or facing > 65:
                continue
            th = wrap(h + yaw_deg - F + rng.gauss(0, max(1.0, 1.5 * d / 1000)))
            if rng.random() < outliers:
                th = wrap(th + rng.choice((-1, 1)) * rng.uniform(12, 25))
            Fr = math.radians(F)
            px, py = x - X, y - Y
            tx = math.cos(Fr) * px + math.sin(Fr) * py + rng.gauss(0, 0.02 * d)
            ty = -math.sin(Fr) * px + math.cos(Fr) * py + rng.gauss(0, 0.03 * d)
            sight.append({"t": t, "id": tid, "map_id": 0 if tid == 10 else tid, "role": "test_home" if tid == 10 else
                          "anchor", "dist": round(d * (1 + rng.gauss(0, 0.01)) + rng.gauss(0, 8)),
                          "brg": round(brg - yaw_deg + rng.gauss(0, 0.4), 2), "tag_h": 0.0,
                          "tpose": [round(tx), round(ty), round(th, 2)], "pose": [round(rx), round(ry), round(rh, 2)],
                          "anchor": "tag0", "home_fix_ms": 0, "home_fix_mm": 0})

    n_drive = 0
    for cmd in route:
        if cmd[0] == "wait":
            for _ in range(int(cmd[1] / dt)):
                step(0.0, 0.0)
        elif cmd[0] == "drive":
            n_drive += 1
            n = int(abs(cmd[1]) / 25)
            for _ in range(n):
                step(25.0 if cmd[1] > 0 else -25.0, 0.0)
            if fixes and n_drive in (1, 2):                     # on the way out: two tag corrections
                before = (rx, ry, rh)
                rx, ry, rh = x + rng.gauss(0, 15), y + rng.gauss(0, 15), wrap(h + rng.gauss(0, 0.5))
                fixrows.append({"k": "fix", "t": t + 1, "src": "tag0", "why": "blended", "home": 1,
                                "before": [round(before[0]), round(before[1]), round(before[2], 1)],
                                "after": [round(rx), round(ry), round(rh)]})
                rh = float(round(rh))
                pending_fix.append(1)
        elif cmd[0] == "pivot":
            d = wrap(cmd[1] - h)
            n = max(1, int(abs(d) / 6))
            for _ in range(n):
                step(0.0, d / n)
        elif cmd[0] == "pano":
            for _ in range(5):
                for _ in range(10):
                    step(0.0, 6.0)
                for _ in range(3):
                    step(0.0, 0.0)
        elif cmd[0] == "place":
            places.append({"id": f"p{len(places) + 1:02d}", "t": t, "t_end": t + 100, "pose": [round(rx), round(ry),
                           round(rh, 1)], "frame": "home", "frames": []})
            step(0.0, 0.0)
    sess = {"dir": None, "info": {"id": None, "home_tag": 10}, "trail": trail, "fixes": fixrows, "sightings": sight,
            "wifi": [], "frames": [], "places": places}
    return truth, sess


def write_session(base, sid, sess, kind="map", base_id=None):
    d = Path(base) / sid
    (d / "frames").mkdir(parents=True)
    info = {"schema": mapping.SESSION_SCHEMA, "id": sid, "home_tag": 10, "kind": kind, "config": mapping.load(),
            "t_start": sess["trail"][0]["t"], "t_end": sess["trail"][-1]["t"]}
    if base_id:
        info["base"] = base_id
    (d / "session.json").write_text(json.dumps(info))
    rows = sorted(sess["trail"] + sess["fixes"], key=lambda r: (r["t"], r["k"] == "pose"))
    (d / "trail.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    for k in ("sightings", "places", "wifi", "frames"):
        (d / f"{k}.jsonl").write_text("".join(json.dumps(r) + "\n" for r in sess[k]))
    return d


def rms_vs_truth(trail_t, poses, truth):
    tt = {t: (x, y) for t, x, y, _ in truth}
    e = [math.hypot(p[0] - tt[t][0], p[1] - tt[t][1]) for t, p in zip(trail_t, poses) if t in tt]
    return math.sqrt(sum(v * v for v in e) / len(e))


# ---------------------------------------------------------------- cases
def unit():
    a, b = (100.0, 50.0, math.radians(30)), (-20.0, 10.0, math.radians(-75))
    c = pg.compose(a, pg.between(a, b))
    check("compose(a, between(a, b)) is b", max(abs(c[0] - b[0]), abs(c[1] - b[1]), abs(pg.wrapr(c[2] - b[2]))) < 1e-9)
    rows = [{"t": i * 100, "x": 10.0 * i, "y": 0.0, "h": 0.0} for i in range(10)]
    for r in rows[5:]:                                  # a POSE SET at t=450 moved the pose +200 mm in y and 10 deg
        r["y"] = 200.0
        r["h"] = 10.0
        r["x"] = 40 + 10 * math.cos(math.radians(10)) * (r["t"] / 100 - 4)
        r["y"] = 200 + 10 * math.sin(math.radians(10)) * (r["t"] / 100 - 4)
    fx = [{"t": 450, "before": [45, 0, 0], "after": [45, 200, 10]}]
    tr = pg.Trail("u", rows, fx)
    end = tr.raw[-1]
    check("raw odometry takes the POSE SET back out", abs(end[1]) < 2 and abs(end[0] - 90) < 6 and abs(end[2]) < 1e-6,
          f"{end[0]:.0f}, {end[1]:.0f}, {math.degrees(end[2]):.1f}")
    cfg = mapping.load()
    rows = [{"t": i * 100, "x": 25.0 * i, "y": 0.0, "h": 0.0} for i in range(81)]       # 2 m straight
    rows += [{"t": 8100 + i * 100, "x": 2000.0, "y": 0.0, "h": 6.0 * (i + 1)} for i in range(15)]  # a 90 deg pivot
    rows += [{"t": 9600 + i * 100, "x": 2000.0, "y": 25.0 * (i + 1), "h": 90.0} for i in range(10)]
    kf = pg.Trail("k", rows, []).keyframes(cfg)
    check("keyframes every pg_kf_step_mm and at the pivot's start and end", {20, 40, 60, 80, 95} <= set(kf) and len(kf) <= 12,
          str(kf))
    # Jacobians and the structured solve
    rng = random.Random(3)
    truth, sess = simulate(route_main()[:9], (1800.0, 0.0, 180.0), rng, fixes=False)
    c2 = dict(cfg, pg_cam_yaw=True)
    P = pg.Problem(c2, 10, [11, 12, 13], SIZES, True)
    P.add_trail(pg.Trail("s", sess["trail"], sess["fixes"]))
    P.add_sightings(0, sess["sightings"])
    P.init_tags({i: TAGS[i] for i in (11, 12, 13)})
    x = np.array(P.x0) + np.random.default_rng(1).normal(0, 0.01, len(P.x0))
    blocks = P.linearize(x)
    worst = 0.0
    for bi, (k, r, idx, J, _) in enumerate(blocks):
        for row in range(0, len(r), max(1, len(r) // 6)):
            for v in range(idx.shape[1]):
                vi = idx[row, v]
                if vi < 0:
                    continue
                xp, xm = x.copy(), x.copy()
                xp[vi] += 1e-6
                xm[vi] -= 1e-6
                num = (P.linearize(xp)[bi][1][row] - P.linearize(xm)[bi][1][row]) / 2e-6
                ana = sum(J[row, :, u] for u in range(idx.shape[1]) if idx[row, u] == vi)
                worst = max(worst, float(np.max(np.abs(num - ana)) / (np.max(np.abs(num)) + 1e-6)))
    check("Jacobians match numeric differences", worst < 1e-3, f"worst relative {worst:.1e}")
    P.nk = 3 * len(P.kf)
    ws = P.robust_w(blocks)
    H, g = P.normal(blocks, ws, len(x))
    dx, cov = P.structured_solve(H, g, P.nk, want_cov=True)
    dense = np.linalg.solve(H, g)
    cd = np.linalg.inv(H)[P.nk:, P.nk:]
    check("structured solve equals the dense one (step and tag covariance)",
          np.allclose(dx, dense, atol=1e-6 * max(1, np.abs(dense).max())) and np.allclose(cov, cd, rtol=1e-6, atol=1e-9))


def synthetic():
    rng = random.Random(7)
    truth, sess = simulate(route_main(), (1800.0, 0.0, 180.0), rng)
    with tempfile.TemporaryDirectory() as tmp:
        d = write_session(tmp, "20261201-090000", sess)
        cfg = mapping.load()
        rep = mapcorrect.correct(d, (), cfg=cfg, crit=CRIT, home_id=10, anchor_ids=[11, 12, 13], tag_sizes=SIZES)
        for i in (12, 13):
            a = rep["anchors"][str(i)]
            err = math.hypot(a["x_mm"] - TAGS[i][0], a["y_mm"] - TAGS[i][1])
            lim = mapcorrect.sd_limit(a, CRIT)            # the criterion's own allowance for this far from home
            check(f"tag {i}: position within its limit and 3 sigma of the truth", err <= lim and err <= 3 * a["sd_mm"] + 20,
                  f"{err:.0f} mm off, 1-sigma {a['sd_mm']}, limit {lim:.0f}")
            check(f"tag {i}: facing within 3 deg, passes", abs(wrap(a["heading_deg"] - TAGS[i][2])) <= 3 and a["ok"],
                  f"{a['heading_deg']} (truth {TAGS[i][2]}), {a['why']}")
        a11 = rep["anchors"]["11"]
        check("tag 11: never near, facing not measured, not passed", not a11["heading_measured"] and not a11["ok"],
              a11["why"])
        tt = [r["t"] for r in sess["trail"]]
        raw = [(r["x"], r["y"], r["h"]) for r in sess["trail"]]
        e0, e1 = rms_vs_truth(tt, raw, truth), rms_vs_truth(*rep["_trail"], truth)
        check("the corrected trail is nearer the truth", e1 < 0.5 * e0, f"RMS {e0:.0f} -> {e1:.0f} mm")
        v = rep["validation"]
        lb, lh = v["loop_closure"]["before"], v["loop_closure"]["after_held_out"]
        check("loop closure: big before, held out after much smaller", lb.get("reported") and lh.get("reported")
              and lb["dist_mm"] > 250 and lh["dist_mm"] < 0.5 * lb["dist_mm"],
              f"{lb.get('dist_mm')} -> {lh.get('dist_mm')} mm")
        s0, s1 = v["separation"]["before"], v["separation"]["after"]
        check("repeat passes nearer after", s0.get("n", 0) > 10 and s1["p90_mm"] < s0["p90_mm"],
              f"p90 {s0.get('p90_mm')} -> {s1.get('p90_mm')} mm over {s0.get('length_m')} m")
        out = Path(d) / mapcorrect.OUT
        files = sorted(p.name for p in out.iterdir())
        check("outputs in correction/, the recording untouched", {"correction.json", "map_corrected.png", "places_corrected.jsonl",
              "residuals.jsonl", "trail_corrected.jsonl"} <= set(files) and (Path(d) / "trail.jsonl").stat().st_size > 0,
              str(files))
        pl = [json.loads(ln) for ln in open(out / "places_corrected.jsonl")]
        check("places: corrected pose with pose_raw kept", len(pl) == len(sess["places"]) and all("pose_raw" in p for p in pl))
    # a camera yaw in the sightings: solved
    rng = random.Random(11)
    truth, sess = simulate(route_main(), (1800.0, 0.0, 180.0), rng, yaw_deg=2.0)
    with tempfile.TemporaryDirectory() as tmp:
        d = write_session(tmp, "20261201-090100", sess)
        rep = mapcorrect.correct(d, (), cfg=mapping.load(), crit=CRIT, home_id=10, anchor_ids=[11, 12, 13],
                                 tag_sizes=SIZES, solve_cam_yaw=True, image=False)
        cy = rep["camera_yaw"]
        check("camera yaw of 2 deg recovered", abs(cy["deg"] - 2.0) <= max(0.8, 2.5 * cy["sd_deg"]),
              f"{cy['deg']:+.2f} +/- {cy['sd_deg']}")


def merge():
    rng = random.Random(21)
    truth, sess = simulate(route_main(), (1800.0, 0.0, 180.0), rng)
    _, ap = simulate(route_anchor(), (1500.0, 0.0, 180.0), rng, t0=2000000, fixes=False)
    with tempfile.TemporaryDirectory() as tmp:
        maps = Path(tmp) / "maps"
        b = write_session(maps, "20261201-090000", sess)
        a = write_session(maps, "20261201-090200", ap, kind="anchors", base_id="20261201-090000")
        write_session(maps, "20261201-090300", ap, kind="anchors", base_id="someother")
        found = mapcorrect.anchor_sessions_of("20261201-090000", dirs=(maps,))
        check("anchor_sessions_of finds the pass recorded against the base", found == [a], str(found))
        cfg = mapping.load()
        r0 = mapcorrect.correct(b, (), cfg=cfg, crit=CRIT, home_id=10, anchor_ids=[11, 12, 13], tag_sizes=SIZES,
                                image=False)
        r1 = mapcorrect.correct(b, found, cfg=cfg, crit=CRIT, home_id=10, anchor_ids=[11, 12, 13], tag_sizes=SIZES)
        a0, a1 = r0["anchors"]["11"], r1["anchors"]["11"]
        err = math.hypot(a1["x_mm"] - TAGS[11][0], a1["y_mm"] - TAGS[11][1])
        check("tag 11 without the pass: facing not measured", not a0["heading_measured"] and not a0["ok"])
        check("tag 11 with the pass: facing measured, within 3 deg and 100 mm, passes", a1["heading_measured"] and
              abs(wrap(a1["heading_deg"] - TAGS[11][2])) <= 3 and err <= 100 and a1["ok"],
              f"facing {a1['heading_deg']}, {err:.0f} mm off, {a1['why']}")
        check("the base's places are kept (none from the pass)", len(r1["_places"]) == len(sess["places"]))
        check("the pass's corrected trail written beside the base's",
              (Path(b) / mapcorrect.OUT / "trail_corrected_20261201-090200.jsonl").is_file())
        st = Path(tmp) / "state"
        st.mkdir()
        s = mapping.load_session(b)
        g, _ = housegraph.build(s, cfg, housegraph.load_criteria(), 10, [11, 12, 13])
        housegraph.Store(st).write(g)
        g2, why = mapcorrect.update_state_graph(st, r1, cfg, written=[11])
        p0 = g["places"][1]
        p1 = g2["places"][1]
        check("graph updated: version + 1, corrected poses with pose_raw, anchor_sessions, tag 11 learned",
              g2["version"] == 2 and p1["pose_raw"] == p0["pose"] and g2["anchor_sessions"] == ["20261201-090200"]
              and next(t for t in g2["tags"] if t["id"] == 11)["learned"] == "correction", why or "")
        g3 = dict(g2, session="20261130-090000")
        housegraph.Store(st).write(g3)
        g4, why = mapcorrect.update_state_graph(st, r1, cfg)
        check("refused for a graph from another session", g4 is None and "20261130-090000" in (why or ""), why)


def folders():
    with tempfile.TemporaryDirectory() as tmp:
        new, old = Path(tmp) / "maps", Path(tmp) / "runs" / "maps"
        for base, sid, kind in ((old, "20261113-090000", "map"), (new, "20261114-090200", "anchors"),
                                (new, "20261114-090300", "map"), (old, "20261114-090600", "check")):
            (base / sid).mkdir(parents=True)
            (base / sid / "session.json").write_text(json.dumps({"id": sid, "kind": kind} if kind != "map" or
                                                                sid != "20261113-090000" else {"id": sid}))
        dirs = (new, old)
        check("an id in the old folder", mapping.find_session("20261113-090000", dirs) == old / "20261113-090000")
        check("a path", mapping.find_session(str(new / "20261114-090300"), dirs) == new / "20261114-090300")
        check("the newest of any kind, across both", mapping.find_session(None, dirs) == old / "20261114-090600")
        check("the newest full map", mapping.find_session(None, dirs, kinds=("map",)) == new / "20261114-090300")
        check("a session with no kind is a full map", mapping.session_kind(old / "20261113-090000") == "map")
        check("unknown id: None", mapping.find_session("20990101-000000", dirs) is None)
    # robotd with --runs-dir (demo_up's way): sessions still go to the maps folder
    import robotd
    from robot.control import SOCKET_NAME, Client
    from sim.fake_esp32 import FakeEsp32
    with tempfile.TemporaryDirectory() as tmp:
        old_dir = mapping.MAPS_DIR
        mapping.MAPS_DIR = Path(tmp) / "maps"
        fake = FakeEsp32()
        stop = threading.Event()
        st = Path(tmp) / "state"
        th = threading.Thread(target=robotd.main, args=(["--port", fake.port, "--voice", "off", "--state-dir", str(st),
                                                         "--runs-dir", str(Path(tmp) / "runs"), "--tag", "folders"],),
                              kwargs={"stop_event": stop}, daemon=True)
        th.start()
        try:
            c = None
            for _ in range(100):
                if (st / SOCKET_NAME).exists():
                    c = Client(st / SOCKET_NAME, timeout_s=10)
                    if c.call("ping").get("ok"):
                        break
                time.sleep(0.1)
            r = c.call("mapping_start")
            got = Path(r["result"]["dir"]).parent if r.get("ok") else None
            check("robotd --runs-dir: the session goes to the maps folder", got == mapping.MAPS_DIR, f"{got}")
            c.call("mapping_finish")
        finally:
            stop.set()
            th.join(timeout=15)
            mapping.MAPS_DIR = old_dir


def recorded():
    d = mapping.find_session("20261113-090000")
    if d is None:
        print("session 20261113-090000 is not on this Pi: skipped")
        return
    rep = mapcorrect.correct(d, (), home_id=10, anchor_ids=[11, 12, 13], write=False, image=False)
    v = rep["validation"]
    lb, lh = v["loop_closure"]["before"], v["loop_closure"]["after_held_out"]
    check("20261113-090000: loop closure 704 mm before, under 300 held out", lb["dist_mm"] == 704 and lh["dist_mm"] < 300,
          f"{lb['dist_mm']} -> {lh['dist_mm']} mm, {lh['dh_deg']} deg")
    s0, s1 = v["separation"]["before"], v["separation"]["after"]
    check("20261113-090000: repeat passes, median nearer after", s1["median_mm"] < s0["median_mm"],
          f"median {s0['median_mm']} -> {s1['median_mm']}, p90 {s0['p90_mm']} -> {s1['p90_mm']}")
    for i, lim in ((11, 100), (12, 150), (13, 150)):
        a = rep["anchors"][str(i)]
        check(f"20261113-090000: tag {i}'s visits agree after (within {lim} mm)",
              a["visits_after"]["max_disagree_mm"] <= lim < a["visits_before"]["max_disagree_mm"],
              f"{a['visits_before']['max_disagree_mm']} -> {a['visits_after']['max_disagree_mm']} mm")
    ok = {i: rep["anchors"][str(i)]["ok"] for i in (11, 12, 13)}
    check("20261113-090000: 12 and 13 pass, 11 not (facing unmeasured)", ok == {11: False, 12: True, 13: True}, str(ok))


def fake():
    """robotd's session kinds: the decisions at Finish (the drive itself is stage 4's test_mapping.py fake)."""
    from test_go_to_tag import Rig
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500.0, 0.0, 180.0), tags={0: (0, 0, 0)})
        try:
            time.sleep(1.5)
            gpath = rig.state / housegraph.FILE

            def session(kind, **finish):
                r = rig.call("mapping_start", kind=kind)
                assert r.get("ok"), r
                rig.call("drive", dist_mm=300, preset="slow")
                time.sleep(2.5)
                rec, now = rig.d.mapping, rig.d.clock.ms()   # one place, as a kept panorama leaves it (stage 4's test
                place = {"id": "p01", "session": rec.id, "t": now - 500, "t_end": now - 100,   # runs real ones)
                         "pose": [1200, 0, 180.0], "frame": "home", "frames": []}
                rec.places.append(place)
                rec._line("places", place)
                return rig.call("mapping_finish", **finish)
            r = rig.call("mapping_start", kind="anchors")
            check("anchor pass refused without a house graph", not r.get("ok") and r.get("error") == "not_available",
                  str(r.get("detail"))[:80])
            r = session("map")
            g1 = json.loads(gpath.read_text())
            check("first full map: graph written", r.get("ok") and r["result"]["graph_written"] and g1["session"] == r["result"]["id"],
                  str(r.get("error")))
            r = session("map")
            g2 = json.loads(gpath.read_text())
            check("second full map without replace_places: graph kept, the page told why",
                  r.get("ok") and r["result"]["graph_written"] is False and g2["session"] == g1["session"]
                  and "kept" in r["result"]["graph_why"], r.get("result", {}).get("graph_why", ""))
            st = rig.call("mapping_state")["result"]
            check("mapping_state says what the graph holds", st["graph"]["session"] == g1["session"], str(st["graph"]))
            r = session("anchors")
            g3 = json.loads(gpath.read_text())
            check("anchor pass: correction run, places kept, anchor_sessions has it",
                  r.get("ok") and r["result"]["kind"] == "anchors" and g3["session"] == g1["session"]
                  and len(g3["places"]) == len(g1["places"]) and r["result"]["id"] in g3.get("anchor_sessions", []),
                  json.dumps(r.get("result", {}).get("correction"))[:160])
            v3 = g3["version"]
            r = session("check")
            g4 = json.loads(gpath.read_text())
            check("check drive: reported, the graph untouched", r.get("ok") and r["result"]["kind"] == "check"
                  and g4["version"] == v3 and r["result"]["graph_written"] is False)
            r = session("map", replace_places=True)
            g5 = json.loads(gpath.read_text())
            check("full map with replace_places: graph replaced", r.get("ok") and g5["session"] == r["result"]["id"])
            r = rig.call("mapping_start", kind="lap")
            check("an unknown kind is refused", not r.get("ok"))
        finally:
            rig.close()


def camera():
    sys.path.insert(0, str(HERE / "tools"))
    import camera_delay
    r = camera_delay.measure(seconds=5, sim=True)
    check("camera delay measured on the page (simulated camera)", r["n"] >= 10 and r["median"] <= camera_delay.LIMIT_MS,
          f"{r.get('n')} frames, median {r.get('median')} ms, p90 {r.get('p90')}")


CASES = {"unit": unit, "synthetic": synthetic, "merge": merge, "folders": folders, "recorded": recorded, "fake": fake,
         "camera": camera}


def main():
    which = sys.argv[1:] or list(CASES)
    for w in which:
        print(f"--- {w}", flush=True)
        CASES[w]()
    print("ALL OK" if not failures else f"FAILED: {failures}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
