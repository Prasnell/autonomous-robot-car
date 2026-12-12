#!/usr/bin/env python3
"""Mapping sessions offline (semantic stages 4 and 5, docs/house-graph.md): build the house graph again from a session
folder, correct its drift and validate it, print a session's report, or turn a recorded robotd run into a session
folder for the graph builder. A session is a folder or an id: ~/maps/<id>, then ~/runs/maps/<id> (where robotd under
demo_up wrote them until 2026-11-13).

  build     what Finish mapping does, on a session folder: anchors, loop closure, house_graph.json, map.png. Without
            --write-tags nothing reaches map.json; with it, each anchor that passes is written through robotd's
            tag_set (robotd must be running). --state-dir also writes the state folder's house_graph.json.
  report    the session's report from its session.json (Finish, or the last build)
  from-run  a robotd run (bridge.log ST lines, robotd.log pose resets, detections.jsonl tag sightings) as a session
            folder: trail and sightings only (no frames, no Wi-Fi, no places). For the builder on recorded data.
  correct   drift correction (robot/posegraph.py, robot/mapcorrect.py): the session with every anchor pass recorded
            against it (or --with ...), into <session>/correction/ (the recording is untouched): corrected trail and
            places, anchors with their 1-sigma, residuals, map_corrected.png; prints the validation before and after.
            --state-dir updates that house_graph.json (version + 1, raw poses kept); --write-tags writes the anchors
            within exit_criteria.yaml s5_validation through robotd's tag_set (robotd running).
  camyaw    the camera's yaw off the car's axis from straight drives toward a tag (an anchor pass), per segment

Usage:
  python3 pi/tools/map_session.py build ~/maps/20261113-090100
  python3 pi/tools/map_session.py build ~/maps/20261113-090100 --write-tags unset --state-dir ~/robot_state
  python3 pi/tools/map_session.py report ~/maps/20261113-090100
  python3 pi/tools/map_session.py from-run ~/runs/20261112-090000-demo --out /tmp/s
  python3 pi/tools/map_session.py build /tmp/s --any-pose   # sightings while not anchored too (odometry frame)
  python3 pi/tools/map_session.py correct 20261113-090000                         # numbers and pictures only
  python3 pi/tools/map_session.py correct 20261113-090000 --state-dir ~/robot_state --write-tags unset
  python3 pi/tools/map_session.py camyaw 20261114-090400 20261114-090500
"""

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from robot import housegraph, mapping  # noqa: E402
from robot.protocol import parse_rx  # noqa: E402
from robot.tags import anchors, load_config, stand_ins  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402

ST_MATCH_MS = 300               # a sighting gets the pose of the ST lines around it within this (robotd POSE_AT_MAX_MS)


def tag_ids(tags_in_use=None, session=None):
    """(home printed id, [anchor ids]): the home tag the session recorded (session.json home_tag) unless tags_in_use
    names one, else tags.yaml's."""
    home = None
    if session is not None and tags_in_use is None:
        try:
            home = json.loads((Path(session) / "session.json").read_text()).get("home_tag")
        except (OSError, ValueError):
            pass
    return (stand_ins(use=tags_in_use)[0] if home is None else home), sorted(anchors())


def kv(tokens):
    return dict(t.split("=", 1) for t in tokens if "=" in t)


def from_run(run, out, tags_in_use=None):
    """Write a session folder from a robotd run. Returns the folder."""
    run, out = Path(run), Path(out)
    home, _ = tag_ids(tags_in_use)
    info_tags, _ = load_config()
    (out / "frames").mkdir(parents=True, exist_ok=True)
    (out / "panoramas").mkdir(exist_ok=True)
    st = []
    for ln in (run / "bridge.log").read_text().splitlines():
        p = ln.split(" ", 2)
        if len(p) == 3 and p[1] == "RX" and p[2].startswith("ST "):
            m = parse_rx(p[2])
            if m and "x" in m and "h" in m:
                st.append((int(p[0]), float(m["x"]), float(m.get("y", 0)), float(m["h"]),
                           "gyro" if m.get("hs") == "gyro" else "encoder", m.get("vl"), m.get("vr")))
    resets = []
    for ln in (run / "robotd.log").read_text().splitlines():
        p = ln.split()
        if len(p) > 2 and p[1] == "pose_reset":
            d = kv(p[2:])
            resets.append((int(p[0]), d.get("src", "?"), float(d["x"]), float(d["y"]), float(d["h"]), d.get("why")))

    def src_at(t):
        s = "none"
        for r in resets:
            if r[0] <= t:
                s = r[1]
        return s

    def pose_at(t):
        import bisect
        i = bisect.bisect_left([e[0] for e in st], t) if st else 0
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(st) and abs(st[j][0] - t) <= ST_MATCH_MS and (best is None or abs(st[j][0] - t) <
                                                                          abs(best[0] - t)):
                best = st[j]
        return None if best is None else best[1:4]
    trail, cum, last = [], 0.0, None
    with open(out / "trail.jsonl", "w") as f:
        events = [(e[0], 0, e) for e in st] + [(r[0], 1, r) for r in resets]
        for t, kind, e in sorted(events, key=lambda z: (z[0], z[1])):
            if kind == 0:
                f.write(json.dumps({"k": "pose", "t": t, "x": round(e[1]), "y": round(e[2]), "h": round(e[3], 1),
                                    "src": e[4], "anchor": src_at(t), "vl": e[5], "vr": e[6]}) + "\n")
                if last is not None:
                    cum += ((e[1] - last[1]) ** 2 + (e[2] - last[2]) ** 2) ** 0.5
                last = e
                trail.append((t, cum))
            else:
                before = pose_at(t - 1)
                f.write(json.dumps({"k": "fix", "t": t, "src": e[1], "why": e[5], "home": int(e[1] in ("tag0", "home_spot")),
                                    "before": mapping.pose_list(before), "after": [e[2], e[3], e[4]]}) + "\n")
    homefix = [r[0] for r in resets if r[1] in ("tag0", "home_spot")]

    def trail_mm(t):
        v = 0.0
        for tt, c in trail:
            if tt > t:
                break
            v = c
        return v
    n = 0
    with open(out / "sightings.jsonl", "w") as f:
        for ln in open(run / "detections.jsonl"):
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            for tg in r.get("tags", []):
                t = r["t_pi"]
                hf = [x for x in homefix if x <= t]
                map_id = 0 if tg["id"] == home else (tg["id"] if info_tags.get(tg["id"], {}).get("role") == "anchor"
                                                      else None)
                f.write(json.dumps({"t": t, "id": tg["id"], "map_id": map_id, "role": tg.get("role"),
                                    "dist": tg["dist_mm"], "brg": tg["bearing_deg"], "tag_h": tg.get("heading_deg"),
                                    "tpose": tg["pose"], "pose": mapping.pose_list(pose_at(t)), "anchor": src_at(t),
                                    "home_fix_ms": t - hf[-1] if hf else None,
                                    "home_fix_mm": round(trail_mm(t) - trail_mm(hf[-1])) if hf else None}) + "\n")
                n += 1
    for k in ("wifi", "frames", "places"):
        (out / f"{k}.jsonl").write_text("")
    info = {"schema": mapping.SESSION_SCHEMA, "id": out.name, "run_id": run.name, "run_dir": str(run),
            "from_run": True, "home_tag": home, "t_start": st[0][0] if st else None, "t_end": st[-1][0] if st else None,
            "counts": {"pose": len(st), "fix": len(resets), "sightings": n}}
    (out / "session.json").write_text(json.dumps(info, indent=2) + "\n")
    return out


def print_report(rep):
    print(f"places {rep['places']}, trail {rep['trail_mm'] / 1000:.1f} m, longest trail gap {rep['max_gap_ms']} ms")
    for i, a in rep["anchors"].items():
        head = f"tag {i}" + (" (home tag, a check of the method)" if a["role"] == "home_check" else "")
        if not a.get("n"):
            print(f"  {head}: {a.get('why')}")
            continue
        if "spread_mm" in a:            # a raw estimate (Full map, Check drive): spread of the sightings
            quality = f"spread {a['spread_mm']} mm, {a['heading_spread_deg']} deg"
        else:                           # an anchor pass: the corrected estimate's 1-sigma (robot/mapcorrect.py)
            quality = f"1-sigma {a.get('sd_mm')} mm, {a.get('sd_heading_deg')} deg"
        extra = [f"{a['n_heading']} for the heading"]
        if a.get("nearest_mm") is not None:
            extra.append(f"nearest {a['nearest_mm']} mm")
        if a.get("dropped") is not None:
            extra.append(f"{a['dropped']} dropped")
        print(f"  {head}: x {a['x_mm']} y {a['y_mm']} mm, facing {a['heading_deg']} deg; {quality}; {a['n']} sightings "
              f"({', '.join(extra)})" + ("" if a.get("ok") is None else f": {'PASS' if a['ok'] else 'no'}, {a['why']}"))
    lc = rep.get("loop_closure") or {}
    print("  loop closure: " + (f"{lc['dist_mm']} mm (dx {lc['dx_mm']}, dy {lc['dy_mm']}), {lc['dh_deg']} deg after "
                                f"{lc['loop_mm'] / 1000:.1f} m and {lc['loop_s']} s ({lc['n']} sightings)"
                                if lc.get("reported") else f"not reported: {lc.get('why')}"))
    print(f"  written to map.json: {rep['written'] or 'none'}; image: {rep.get('image')}")


def session_arg(arg):
    d = mapping.find_session(arg)
    if d is None:
        raise SystemExit(f"no mapping session {arg!r} (looked in {mapping.MAPS_DIR} and {', '.join(map(str, mapping.OLD_MAPS_DIRS))})")
    return d


def fmt_lc(lc):
    return (f"{lc['dist_mm']} mm (dx {lc['dx_mm']}, dy {lc['dy_mm']}), {lc['dh_deg']} deg" if lc.get("reported")
            else f"not reported ({lc.get('why')})")


def fmt_sep(sp):
    return (f"median {sp['median_mm']} mm, p90 {sp['p90_mm']}, max {sp['max_mm']} over {sp['length_m']} m of repeat passes"
            if sp.get("n") else "no repeat passes")


def print_correction(rep, crit):
    from robot.mapcorrect import sd_limit
    sv = rep["solver"]
    print(f"session {rep['session']}" + (f" + anchor passes {', '.join(rep['anchor_sessions'])}" if rep["anchor_sessions"]
                                         else "") + f": {sv['keyframes']} keyframes, {sv['sightings']} sightings "
          f"({sv['theta_sightings']} with the tag's angle), {sv['iterations']} iterations, chi2/dof {sv['chi2_per_dof']}")
    v = rep["validation"]
    print(f"  loop closure at tag {rep['home_tag']}: before {fmt_lc(v['loop_closure']['before'])}")
    print(f"                       after  {fmt_lc(v['loop_closure']['after_held_out'])} (its return held out of the "
          f"solve); fitted {fmt_lc(v['loop_closure']['after_fit'])}")
    print(f"  trail separation: before {fmt_sep(v['separation']['before'])}")
    print(f"                    after  {fmt_sep(v['separation']['after'])}")
    for i, a in rep["anchors"].items():
        if not a.get("n"):
            print(f"  tag {i}: {a.get('why')}")
            continue
        vb, va = a["visits_before"], a["visits_after"]
        face = (f"facing {a['heading_deg']} +/- {a['sd_heading_deg']} deg" if a["heading_measured"]
                else "facing not measured (no sighting near enough)")
        print(f"  tag {i}: x {a['x_mm']} y {a['y_mm']} mm +/- {a['sd_mm']} (limit {sd_limit(a, crit):.0f}), {face}; "
              f"{a['n']} sightings ({a['n_heading']} with its angle, nearest {a['nearest_mm']} mm, "
              f"{a['downweighted']} down-weighted)")
        print(f"          visits: {len(vb['visits'])}, disagree before {vb['max_disagree_mm']} mm, after "
              f"{va['max_disagree_mm']} mm: {'PASS' if a['ok'] else 'no'}, {a['why']}")
    if rep.get("camera_yaw"):
        cy = rep["camera_yaw"]
        print(f"  camera yaw (solved): {cy['deg']:+.2f} +/- {cy['sd_deg']} deg (positive: the camera points left)")
    hc = rep.get("home_check")
    if hc:
        print(f"  tag {rep['home_tag']} residuals (median): distance {hc['median_res_dist_mm']} mm, bearing "
              f"{hc['median_res_brg_deg']} deg, angle {hc['median_res_theta_deg']} deg")
    print(f"  written to map.json: {rep['written'] or 'none'}; image: {rep.get('image')}")


def cmd_correct(a):
    from robot import mapcorrect
    base = session_arg(a.session)
    extra = [session_arg(x) for x in a.with_] if a.with_ is not None else mapcorrect.anchor_sessions_of(base.name)
    home, anc = tag_ids(a.tags, base)
    cfg = mapping.load()
    crit = mapcorrect.load_criteria()
    rep = mapcorrect.correct(base, extra, cfg=cfg, crit=crit, home_id=home, anchor_ids=anc,
                             solve_cam_yaw=True if a.cam_yaw else None)
    written = []
    if a.write_tags and a.write_tags != "none":
        from robot.control import SOCKET_NAME, Client
        client = Client(Path(a.state_dir or STATE_DIR) / SOCKET_NAME, timeout_s=10)
        lm = client.call("landmarks")
        if not lm.get("ok"):
            print(f"robotd is not answering ({lm.get('error')}): start it, or correct without --write-tags")
            return 1
        stored = {t["id"]: t for t in lm["result"]["tags"]}
        for i, e in rep["anchors"].items():
            src = stored.get(int(i), {}).get("source")
            if not e.get("ok") or (a.write_tags == "unset" and src not in (None, "unset")):
                continue
            r = client.call("tag_set", tag_id=int(i), x_mm=e["x_mm"], y_mm=e["y_mm"], heading_deg=e["heading_deg"])
            if not r.get("ok"):
                print(f"tag_set {i}: {r}")
                return 1
            written.append(int(i))
    rep["written"] = written
    if a.state_dir:
        g, why = mapcorrect.update_state_graph(a.state_dir, rep, cfg, written, force=a.force)
        print(f"house graph: {why}" if g is None else f"house graph: version {g['version']}, {len(g['places'])} places "
              "with corrected poses (pose_raw kept)")
    out = Path(base) / mapcorrect.OUT / "correction.json"
    out.write_text(json.dumps(mapcorrect.public(rep), indent=1) + "\n")
    print_correction(rep, crit)
    return 0


def cmd_camyaw(a):
    from robot import mapcorrect
    from robot.tags import load_config
    tags, _ = load_config()
    sizes = {i: t.get("size_mm") for i, t in tags.items()}
    segs = []
    for x in a.sessions:
        d = session_arg(x)
        for sg in mapcorrect.camera_yaw_segments(mapping.load_session(d), sizes):
            sg["session"] = d.name
            segs.append(sg)
    if not segs:
        print(f"no straight drive toward a tag: need {mapcorrect.YAW_MIN_MM} mm or more on a steady heading, with "
              f"{mapcorrect.YAW_MIN_N} sightings within the tag's trusted range")
        return 1
    for sg in segs:
        print(f"  {sg['session']} tag {sg['tag']} {sg['dir']} {sg['moved_mm']} mm, {sg['dist_mm'][0]} to "
              f"{sg['dist_mm'][1]} mm, {sg['n']} sightings: yaw {sg['yaw_deg']:+.2f} deg (line fit {sg['fit_mm']} mm)")
    ys = sorted(sg["yaw_deg"] for sg in segs)
    import statistics
    med = statistics.median(ys)
    spread = ys[-1] - ys[0]
    ok = len(ys) >= 3 and spread <= 2.0
    print(f"camera yaw: median {med:+.2f} deg over {len(ys)} segments, spread {spread:.2f} deg: " +
          (f"consistent. Add {med:+.1f} to camera_yaw_deg in pi/config/wheels.yaml" if ok else
           "not consistent enough to apply (need 3 or more segments within 2 deg)"))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    b = sub.add_parser("build")
    b.add_argument("session")
    b.add_argument("--write-tags", choices=("unset", "all", "none"), default=None,
                   help="write the anchors that pass through robotd's tag_set (robotd running)")
    b.add_argument("--state-dir", default=None, help=f"also write house_graph.json there (robotd's is {STATE_DIR})")
    b.add_argument("--tags", choices=("full", "test"), default=None, help="which tag plays home (default tags.yaml)")
    b.add_argument("--any-pose", action="store_true", help="use sightings taken while not anchored (a recorded run "
                   "without a home fix: the estimate is in the odometry frame)")
    r = sub.add_parser("report")
    r.add_argument("session")
    c = sub.add_parser("correct")
    c.add_argument("session")
    c.add_argument("--with", dest="with_", nargs="*", default=None, help="anchor-pass sessions to add (default: every "
                   "anchor pass recorded against this session)")
    c.add_argument("--cam-yaw", action="store_true", help="also solve a camera yaw (reported, never applied)")
    c.add_argument("--state-dir", default=None, help=f"update that house_graph.json (robotd's is {STATE_DIR})")
    c.add_argument("--write-tags", choices=("unset", "all", "none"), default=None,
                   help="write the anchors within s5_validation through robotd's tag_set (robotd running)")
    c.add_argument("--force", action="store_true", help="update a house graph built from another session")
    c.add_argument("--tags", choices=("full", "test"), default=None)
    y = sub.add_parser("camyaw")
    y.add_argument("sessions", nargs="+")
    f = sub.add_parser("from-run")
    f.add_argument("run")
    f.add_argument("--out", required=True)
    f.add_argument("--tags", choices=("full", "test"), default=None)
    a = ap.parse_args(argv)
    if a.cmd == "correct":
        return cmd_correct(a)
    if a.cmd == "camyaw":
        return cmd_camyaw(a)
    if a.cmd == "report":
        info = json.loads((session_arg(a.session) / "session.json").read_text())
        if "report" not in info:
            print("no report yet: run build")
            return 1
        print_report(info["report"])
        return 0
    if a.cmd == "from-run":
        print(from_run(a.run, a.out, a.tags))
        return 0
    a.session = str(session_arg(a.session))
    home, anc = tag_ids(a.tags, a.session)
    cfg = mapping.load()
    if a.any_pose:
        cfg["need_anchored"] = False
    write_fn, map_tags, client = None, None, None
    if a.write_tags:
        from robot.control import SOCKET_NAME, Client
        client = Client(Path(a.state_dir or STATE_DIR) / SOCKET_NAME, timeout_s=10)
        lm = client.call("landmarks")
        if not lm.get("ok"):
            print(f"robotd is not answering ({lm.get('error')}): start it, or build without --write-tags")
            return 1
        map_tags = lm["result"]["tags"]

        def write_fn(i, x, y, h):
            res = client.call("tag_set", tag_id=i, x_mm=x, y_mm=y, heading_deg=h)
            if not res.get("ok"):
                raise RuntimeError(f"tag_set {i}: {res}")
    rep = housegraph.finish(a.session, home, anc, map_tags, write_fn=write_fn, write_tags=a.write_tags or "none",
                            state_dir=a.state_dir, cfg=cfg)
    p = Path(a.session) / "session.json"
    info = json.loads(p.read_text()) if p.exists() else {"id": Path(a.session).name}
    info["report"] = rep
    p.write_text(json.dumps(info, indent=2) + "\n")
    print_report(rep)
    return 0


if __name__ == "__main__":
    sys.exit(main())
