"""Drift correction and map validation of mapping sessions (semantic stage 5, 2026-11-13; docs/house-graph.md, Drift
correction and Validation). robot/posegraph.py is the solver; this module loads the sessions, writes the results and
measures the map before and after.

correct() solves one base session (a full mapping drive: its places) together with any anchor-only sessions (extra
tag passes: their sightings and their own trails, never their places), and writes into the base session folder's
correction/ (the recording itself is never touched):
  correction.json        the summary: settings, solver, anchors (estimate and 1-sigma), camera yaw, validation
  trail_corrected.jsonl  the base trail, corrected ({t, x, y, h} per recorded pose row); trail_corrected_<id>.jsonl for
                         each anchor session
  places_corrected.jsonl the places with the corrected pose (pose_raw keeps the recorded one)
  residuals.jsonl        one row per sighting: distance, bearing and angle residuals and the robust weight
  map_corrected.png      the raw trail and the corrected trail in two colours, places and tags

Validation (before = the recorded trail, robotd's pose; after = the corrected trail):
  loop closure     at the home tag on the last visit (robot/housegraph.py loop_closure). After: the same measure with
                   the last visit's home-tag sightings left out of the solve (held out), so it says how far the
                   corrected trail (anchors and all) is from the tag when it comes back, not how well it fits it
  separation       where the trail passes the same stretch again (repeat passes): points mapping.yaml overlap_gap_s or
                   more apart in time, driving parallel or opposite within 25 deg, within overlap_mm: the distance from
                   each point of the earlier pass to the later pass; median and 90th percentile. The pairs are found on
                   the recorded trail and measured on both (after_own_pairs: the corrected trail's own pairs)
  anchor visits    each anchor's position from each visit (sightings with no gap over visit_gap_s) on its own: whether
                   the passes agree (the largest distance between two visits' means)
"""

import json
import math
import statistics
from pathlib import Path

import numpy as np

from robot import housegraph, mapping, posegraph as pg
from robot.tags import CAMERA_AHEAD_MM

OUT = "correction"
MIN_VISIT_N = 5                 # a visit with fewer usable sightings is not compared (one glance is not a pass)
PARALLEL_DEG = 25               # repeat passes: headings within this of each other or of the opposite
PAIR_WINDOW_MS = 15000          # a pair's later pass is searched this long either side of where it was found


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def load_criteria(path=None):
    import yaml
    return yaml.safe_load(Path(path or housegraph.CRITERIA).read_text())["s5_validation"]


# ---------------------------------------------------------------- measures on any trail
def _poses_at(ts, trail_t, poses):
    """Poses (x, y, h deg) at times ts, linearly between trail rows; None outside."""
    out = []
    tt = np.asarray(trail_t)
    for t in ts:
        if not len(tt) or t < tt[0] or t > tt[-1]:
            out.append(None)
            continue
        i = int(np.searchsorted(tt, t, side="right")) - 1
        i = min(max(i, 0), len(tt) - 1)
        if i == len(tt) - 1 or tt[i + 1] == tt[i]:
            out.append(poses[i])
            continue
        f = (t - tt[i]) / (tt[i + 1] - tt[i])
        a, b = poses[i], poses[i + 1]
        out.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), wrap(a[2] + f * wrap(b[2] - a[2]))))
    return out


def repeat_pairs(trail_t, poses, cfg, step_mm=100):
    """Where the trail passes the same stretch again (module docstring): [(t_i, t_a, t_b)], a point of the earlier
    pass (resampled every step_mm driven) and the segment of the later pass nearest it (two trail row times)."""
    T = np.asarray(trail_t, dtype=float)
    idx, last = [], None
    for i, p in enumerate(poses):
        if last is None or math.hypot(p[0] - last[0], p[1] - last[1]) >= step_mm:
            idx.append(i)
            last = p
    if len(idx) < 3:
        return []
    P = np.array([[poses[i][0], poses[i][1]] for i in idx])
    Ts = T[idx]
    Hh = np.array([poses[i][2] for i in idx])
    gap, rad = cfg["overlap_gap_s"] * 1000, cfg["overlap_mm"]
    out = []
    for k in range(len(idx)):
        later = np.nonzero(Ts - Ts[k] >= gap)[0]
        later = later[later < len(idx) - 1]
        if not len(later):
            continue
        a, b = P[later], P[later + 1]
        d = _seg_dist(P[k], a, b)
        j = int(np.argmin(d))
        if d[j] > rad or Ts[later[j] + 1] - Ts[later[j]] > 3000:
            continue
        dh = abs(wrap(Hh[later[j]] - Hh[k]))
        if min(dh, 180 - dh) > PARALLEL_DEG:
            continue
        out.append((int(Ts[k]), int(Ts[later[j]]), int(Ts[later[j] + 1])))
    return out


def _seg_dist(p, a, b):
    ab = b - a
    L2 = np.maximum(np.sum(ab ** 2, 1), 1e-9)
    u = np.clip(np.sum((p - a) * ab, 1) / L2, 0, 1)
    return np.hypot(*(a + u[:, None] * ab - p).T)


def separation(trail_t, poses, cfg, pairs=None, step_mm=100):
    """The distance between repeat passes: pairs (repeat_pairs) found on this trail unless given (the recorded
    trail's, so a corrected trail is measured on the same stretches). {n, median_mm, p90_mm, max_mm, length_m}."""
    if pairs is None:
        pairs = repeat_pairs(trail_t, poses, cfg, step_mm)
    if not pairs:
        return {"n": 0}
    T = np.asarray(trail_t, dtype=float)
    P = np.array([[p[0], p[1]] for p in poses])
    at = {t: i for i, t in enumerate(trail_t)}
    out = []
    for ti, ta, tb in pairs:                # the nearest part of the later pass within PAIR_WINDOW_MS of the pair's
        if ti not in at:                    # segment: a corrected pass may slide along the stretch
            continue
        js = np.nonzero((T >= ta - PAIR_WINDOW_MS) & (T <= tb + PAIR_WINDOW_MS))[0]
        js = js[js < len(T) - 1]
        if not len(js):
            continue
        out.append(float(np.min(_seg_dist(P[at[ti]], P[js], P[js + 1]))))
    if not out:
        return {"n": 0}
    s = sorted(out)
    return {"n": len(s), "median_mm": round(statistics.median(s)), "p90_mm": round(s[min(len(s) - 1, int(0.9 * len(s)))]),
            "max_mm": round(s[-1]), "length_m": round(len(s) * step_mm / 1000, 1)}


def tag_xy(pose, dist, brg):
    x, y, h = pose
    hr, a = math.radians(h), math.radians(h + brg)
    return (x + CAMERA_AHEAD_MM * math.cos(hr) + dist * math.cos(a), y + CAMERA_AHEAD_MM * math.sin(hr) + dist * math.sin(a))


def visits(rows, gap_s):
    rows = sorted(rows, key=lambda r: r["t"])
    out = []
    for r in rows:
        if not out or r["t"] - out[-1][-1]["t"] > gap_s * 1000:
            out.append([])
        out[-1].append(r)
    return out


def visit_agreement(rows, poses, cfg):
    """Each visit's tag position from its sightings alone (poses: {id(row): (x, y, h) or None}; None skips the row),
    the median over the visit: [{t, n, x_mm, y_mm, nearest_mm}], and the largest distance between two visits."""
    res = []
    for v in visits(rows, cfg["visit_gap_s"]):
        pts = []
        for r in v:
            p = poses.get(id(r))
            if p is None or r["dist"] > cfg["max_dist_mm"]:
                continue
            pts.append(tag_xy(p, r["dist"], r["brg"]))
        if len(pts) < MIN_VISIT_N:
            continue
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        mx, my = statistics.median(xs), statistics.median(ys)   # median: a visit has its own wobbles
        res.append({"t": v[0]["t"], "n": len(pts), "x_mm": round(mx), "y_mm": round(my),
                    "nearest_mm": round(min(r["dist"] for r in v))})
    worst = 0.0
    for i in range(len(res)):
        for j in range(i + 1, len(res)):
            worst = max(worst, math.hypot(res[i]["x_mm"] - res[j]["x_mm"], res[i]["y_mm"] - res[j]["y_mm"]))
    return {"visits": res, "max_disagree_mm": round(worst) if len(res) > 1 else None}


def loop_after(sess, cfg, home_id, trail_t, poses, lc_before):
    """The loop closure measured on a corrected trail: tag 10's car pose (tpose, the home frame) minus the corrected
    pose at the same sightings as the before figure used."""
    rows = sorted((r for r in sess["sightings"] if r["id"] == home_id), key=lambda r: r["t"])
    if not lc_before.get("reported"):
        return {"reported": False, "why": lc_before.get("why")}
    t0 = lc_before["t_return"]
    use = [r for r in rows if r["t"] >= t0 and r["dist"] <= cfg["loop_max_dist_mm"]][:cfg["loop_n"]]
    ps = _poses_at([r["t"] for r in use], trail_t, poses)
    ex = [r["tpose"][0] - p[0] for r, p in zip(use, ps) if p]
    ey = [r["tpose"][1] - p[1] for r, p in zip(use, ps) if p]
    eh = [wrap(r["tpose"][2] - p[2]) for r, p in zip(use, ps) if p]
    if not ex:
        return {"reported": False, "why": "no pose at the return"}
    dx, dy = statistics.median(ex), statistics.median(ey)
    return {"reported": True, "dx_mm": round(dx), "dy_mm": round(dy), "dist_mm": round(math.hypot(dx, dy)),
            "dh_deg": round(statistics.median(eh), 1), "n": len(ex)}


# ---------------------------------------------------------------- the correction
def _guesses(sightings, cfg, ids):
    c = dict(cfg, need_anchored=False, max_dist_mm=8000)
    out = {}
    for i in ids:
        e = housegraph.estimate_tag([r for r in sightings if r["id"] == i], c)
        if e.get("n"):
            out[i] = (e["x_mm"], e["y_mm"], e.get("heading_deg"))
    return out


def solve(sessions, cfg, home_id, anchor_ids, tag_sizes=None, solve_cam_yaw=None, drop=None):
    """The pose graph over loaded sessions (mapping.load_session; the first is the base). drop(row) -> True leaves a
    sighting out. Returns (problem, solver report)."""
    P = pg.Problem(cfg, home_id, anchor_ids, tag_sizes, solve_cam_yaw)
    every = []
    for k, s in enumerate(sessions):
        tr = pg.Trail(s["info"].get("id", f"s{k}"), s["trail"], s["fixes"])
        force = [p["t"] for p in s["places"]] + [p.get("t_end", p["t"]) for p in s["places"]] if k == 0 else []
        P.add_trail(tr, force)
        rows = [r for r in s["sightings"] if not (drop and drop(r))]
        P.add_sightings(k, rows)
        every += [r for r in s["sightings"] if r.get("pose")]
    P.init_tags(_guesses(every, cfg, anchor_ids))
    return P, P.solve()


def sd_limit(est, crit):
    """The 1-sigma limit for an anchor this far from the home tag: anchor_sd_mm plus anchor_sd_per_m_mm a metre (the
    trail to a far anchor carries the drift the correction can only bound, and the places there share it)."""
    return crit["anchor_sd_mm"] + crit["anchor_sd_per_m_mm"] * math.hypot(est["x_mm"], est["y_mm"]) / 1000


def judge(est, crit):
    """(ok, why) of a corrected anchor against exit_criteria.yaml s5_validation."""
    if est["n"] < crit["anchor_min_sightings"]:
        return False, f"{est['n']} sightings, need {crit['anchor_min_sightings']}"
    if est["n_heading"] < crit["anchor_min_heading_sightings"]:
        return False, (f"{est['n_heading']} sightings near enough for the tag's angle, need "
                       f"{crit['anchor_min_heading_sightings']}: an anchor pass head-on, nearer")
    lim = sd_limit(est, crit)
    if est["sd_mm"] > lim:
        return False, f"position 1-sigma {est['sd_mm']:.0f} mm, over {lim:.0f} at {math.hypot(est['x_mm'], est['y_mm']) / 1000:.1f} m"
    if est["sd_heading_deg"] > crit["anchor_heading_sd_deg"]:
        return False, f"facing 1-sigma {est['sd_heading_deg']:.1f} deg, over {crit['anchor_heading_sd_deg']}"
    agree = est.get("visits_after", {}).get("max_disagree_mm")
    if agree is not None and agree > crit["anchor_visits_agree_mm"]:
        return False, f"visits disagree by {agree} mm after correction, over {crit['anchor_visits_agree_mm']}"
    return True, "within the limits"


def correct(base_dir, extra_dirs=(), cfg=None, crit=None, home_id=None, anchor_ids=None, tag_sizes=None,
            solve_cam_yaw=None, write=True, image=True):
    """Correct the base session (with the anchor sessions' sightings) and validate it. Returns the report (also
    correction/correction.json when write)."""
    from robot.tags import anchors as tag_anchors, load_config, stand_ins
    cfg = dict(cfg or mapping.load())
    crit = crit or load_criteria()
    base = mapping.load_session(base_dir)
    extra = [mapping.load_session(d) for d in extra_dirs]
    if home_id is None:
        home_id = base["info"].get("home_tag", stand_ins()[0])
    if anchor_ids is None:
        anchor_ids = sorted(tag_anchors())
    if tag_sizes is None:
        tags, _ = load_config()
        tag_sizes = {i: t.get("size_mm") for i, t in tags.items()}
    sessions = [base] + extra
    P, rep = solve(sessions, cfg, home_id, anchor_ids, tag_sizes, solve_cam_yaw)
    trails = {k: P.corrected_trail(k) for k in range(len(sessions))}
    deg = [[(p[0], p[1], math.degrees(p[2])) for p in trails[k]] for k in range(len(sessions))]
    bt = [r["t"] for r in sorted(base["trail"], key=lambda r: r["t"])]
    raw_poses = [(r["x"], r["y"], r["h"]) for r in sorted(base["trail"], key=lambda r: r["t"])]

    # anchors, and each visit before (robotd's poses) and after (corrected)
    out_tags = {}
    allrows = [(k, r) for k, s in enumerate(sessions) for r in s["sightings"]]
    for tid in anchor_ids:
        if tid not in P.tag_var:
            out_tags[tid] = {"n": 0, "why": "never seen", "ok": False}
            continue
        e = P.tag_result(tid)
        rows = [r for k, r in allrows if r["id"] == tid]
        before = {id(r): (tuple(r["pose"]) if r.get("pose") else None) for r in rows}
        after = {}
        for k, s in enumerate(sessions):
            ts = [r["t"] for r in s["sightings"] if r["id"] == tid]
            t_k = [r["t"] for r in sorted(s["trail"], key=lambda r: r["t"])]
            for r, p in zip([r for r in s["sightings"] if r["id"] == tid], _poses_at(ts, t_k, deg[k])):
                after[id(r)] = p
        e["visits_before"] = visit_agreement(rows, before, cfg)
        e["visits_after"] = visit_agreement(rows, after, cfg)
        e["ok"], e["why"] = judge(e, crit)
        out_tags[tid] = e

    # loop closure: before, after (fitted) and held out
    lc0 = housegraph.loop_closure(base, cfg, home_id)
    lc_fit = loop_after(base, cfg, home_id, bt, deg[0], lc0)
    lc_hold = {"reported": False, "why": lc0.get("why")}
    if lc0.get("reported"):
        vs = visits([r for r in base["sightings"] if r["id"] == home_id], cfg["visit_gap_s"])
        t_last = vs[-1][0]["t"]
        P2, _ = solve(sessions, cfg, home_id, anchor_ids, tag_sizes, solve_cam_yaw,
                      drop=lambda r: r["id"] == home_id and r["t"] >= t_last)
        lc_hold = loop_after(base, cfg, home_id, bt, [(p[0], p[1], math.degrees(p[2])) for p in P2.corrected_trail(0)],
                             lc0)
        lc_hold["note"] = "the last visit's home-tag sightings left out of the solve"
    pairs = repeat_pairs(bt, raw_poses, cfg)     # the stretches found on the recorded trail, measured on both
    sep0 = separation(bt, raw_poses, cfg, pairs)
    sep1 = separation(bt, deg[0], cfg, pairs)
    sep1_own = separation(bt, deg[0], cfg)

    # places
    places = []
    for p in sorted(base["places"], key=lambda p: p["t"]):
        q = json.loads(json.dumps(p))
        c = _poses_at([p["t"]], bt, deg[0])[0]
        if c is not None:
            q["pose_raw"] = p["pose"]
            q["pose"] = [round(c[0]), round(c[1]), round(c[2], 1)]
            for f in q.get("frames", []):
                cf = _poses_at([f["t"]], bt, deg[0])[0]
                if cf is not None:
                    f["pose_raw"] = f.get("pose")
                    f["pose"] = [round(cf[0]), round(cf[1]), round(cf[2], 1)]
        places.append(q)

    report = {"schema": "map-correction/1", "session": base["info"].get("id"),
              "anchor_sessions": [s["info"].get("id") for s in extra], "home_tag": home_id,
              "solver": rep, "settings": {k: v for k, v in cfg.items() if k.startswith(("pg_", "overlap_"))},
              "camera_yaw": P.cam_yaw(), "anchors": {str(k): v for k, v in out_tags.items()},
              "home_check": _home_check(P, base, home_id),
              "validation": {"loop_closure": {"before": lc0, "after_fit": lc_fit, "after_held_out": lc_hold},
                             "separation": {"before": sep0, "after": sep1, "after_own_pairs": sep1_own}},
              "written": []}
    if write:
        d = Path(base_dir) / OUT
        d.mkdir(exist_ok=True)
        with open(d / "trail_corrected.jsonl", "w") as f:
            for t, p in zip(bt, deg[0]):
                f.write(json.dumps({"t": t, "x": round(p[0]), "y": round(p[1]), "h": round(p[2], 1)}) + "\n")
        for k, s in enumerate(extra, 1):
            tk = [r["t"] for r in sorted(s["trail"], key=lambda r: r["t"])]
            with open(d / f"trail_corrected_{s['info'].get('id')}.jsonl", "w") as f:
                for t, p in zip(tk, deg[k]):
                    f.write(json.dumps({"t": t, "x": round(p[0]), "y": round(p[1]), "h": round(p[2], 1)}) + "\n")
        with open(d / "places_corrected.jsonl", "w") as f:
            for q in places:
                f.write(json.dumps(q) + "\n")
        with open(d / "residuals.jsonl", "w") as f:
            for r in P.residuals():
                f.write(json.dumps(r) + "\n")
        if image:
            from robot import mapimage
            try:
                mapimage.save_compare(d / "map_corrected.png", base, raw_poses, deg[0], places, report, cfg,
                                      extra=[(s, deg[k]) for k, s in enumerate(extra, 1)])
                report["image"] = str(d / "map_corrected.png")
            except Exception as e:              # noqa: BLE001 - the numbers are the result; the picture is extra
                report["image"] = None
                report["image_error"] = f"{type(e).__name__}: {e}"[:200]
        (d / "correction.json").write_text(json.dumps(report, indent=1) + "\n")
    report["_places"] = places
    report["_trail"] = (bt, deg[0])
    return report


def _home_check(P, base, home_id):
    """The home tag's own sightings' residuals in the corrected solution: the method's check (should be near 0)."""
    rs = [r for r in P.residuals() if r["tag"] == home_id]
    if not rs:
        return None
    return {"n": len(rs), "median_res_dist_mm": round(statistics.median(r["res_dist_mm"] for r in rs), 1),
            "median_res_brg_deg": round(statistics.median(r["res_brg_deg"] for r in rs), 2),
            "median_res_theta_deg": round(statistics.median(r["res_theta_deg"] for r in rs if "res_theta_deg" in r), 2)
            if any("res_theta_deg" in r for r in rs) else None}


def public(report):
    """The report without the in-memory extras (places and trail), for JSON."""
    return {k: v for k, v in report.items() if not k.startswith("_")}


# ---------------------------------------------------------------- the house graph
def apply_to_graph(g, report, cfg, written=()):
    """The house graph with the corrected place poses (pose_raw keeps the recorded ones), the trail edges redrawn on
    the corrected trail, each anchor's corrected estimate, and the correction's summary. Returns a new dict; Store
    write adds the version."""
    g = json.loads(json.dumps(g))
    bt, poses = report["_trail"]
    rows = [{"t": t, "x": round(p[0]), "y": round(p[1])} for t, p in zip(bt, poses)]
    g["places"] = report["_places"]
    g["edges"] = [e for e in g.get("edges", []) if e.get("kind") != "trail"] + housegraph.trail_edges(
        g["places"], rows, cfg["edge_step_mm"])
    g["anchor_sessions"] = report["anchor_sessions"]
    for t in g.get("tags", []):
        e = report["anchors"].get(str(t["id"]))
        if t.get("role") != "anchor" or not e or not e.get("n"):
            continue
        t["raw"] = {k: t.get(k) for k in ("x_mm", "y_mm", "heading_deg", "spread_mm", "heading_spread_deg")}
        t.update(x_mm=e["x_mm"], y_mm=e["y_mm"], heading_deg=e["heading_deg"], sd_mm=e["sd_mm"],
                 sd_heading_deg=e["sd_heading_deg"], n=e["n"], n_heading=e["n_heading"], ok=e["ok"], why=e["why"],
                 learned="correction" if t["id"] in written else "correction_not_written",
                 visits_disagree_mm=e["visits_after"]["max_disagree_mm"])
    v = report["validation"]
    g["correction"] = {"session": report["session"], "anchor_sessions": report["anchor_sessions"],
                       "loop_closure_before_mm": v["loop_closure"]["before"].get("dist_mm"),
                       "loop_closure_held_out_mm": v["loop_closure"]["after_held_out"].get("dist_mm"),
                       "separation_before_p90_mm": v["separation"]["before"].get("p90_mm"),
                       "separation_after_p90_mm": v["separation"]["after"].get("p90_mm"),
                       "camera_yaw": report["camera_yaw"], "written": sorted(written),
                       "file": f"{OUT}/correction.json"}
    return g


def update_state_graph(state_dir, report, cfg, written=(), force=False):
    """The state folder's house_graph.json with the correction applied (version + 1). Refused when the graph is from
    another session (its places would be replaced) unless force. Returns (graph, None) or (None, why)."""
    st = housegraph.Store(state_dir)
    g = st.load()
    if g is None:
        return None, "no house graph in the state folder"
    if g.get("session") != report["session"] and not force:
        return None, (f"the house graph is from session {g.get('session')}, not {report['session']}: build that session "
                      "first (map_session.py build --state-dir), or correct the graph's own session")
    g2, _ = st.write(apply_to_graph(g, report, cfg, written))
    return g2, None


def anchor_sessions_of(base_id, dirs=None):
    """The anchor-pass session folders recorded against a base session (their session.json base)."""
    out = []
    for d in mapping.session_dirs(dirs, kinds=("anchors",)):
        try:
            if json.loads((d / "session.json").read_text()).get("base") == base_id:
                out.append(d)
        except (OSError, ValueError):
            pass
    return out


# ---------------------------------------------------------------- camera yaw from straight drives
YAW_STEADY_DEG = 1.0            # the gyro heading moved at most this over the segment (driving straight)
YAW_MIN_MM = 400                # driven at least this far on the encoders...
YAW_MIN_N = 10                  # ...with at least this many sightings of one tag within its trusted range


def camera_yaw_segments(sess, tag_sizes=None):
    """Where the car drove straight while seeing a tag close enough for its angle: the tag's angle (the camera's
    heading in the tag's frame) minus the direction the car moved in that frame (a line through the tag's car
    positions). The difference is the camera's yaw off the car's axis (positive: the camera points left), plus noise:
    the car positions come from the camera's place around the tag, which needs no camera heading. Returns the
    segments [{tag, t0, t1, n, moved_mm, dist_mm, yaw_deg, fit_mm}]."""
    from robot.posefilter import anchor_max_mm
    trail = sorted(sess["trail"], key=lambda r: r["t"])
    T = np.array([r["t"] for r in trail])
    rows_by = {}
    for r in sess["sightings"]:
        size = (tag_sizes or {}).get(r["id"])
        if r.get("tpose") and r["dist"] <= anchor_max_mm(size):
            rows_by.setdefault(r["id"], []).append(r)
    out = []
    for tid, rows in rows_by.items():
        rows.sort(key=lambda r: r["t"])
        segs, cur = [], []
        for r in rows:
            i = min(int(np.searchsorted(T, r["t"])), len(T) - 1) if len(T) else 0
            h = trail[i]["h"] if len(T) else None
            if cur and (r["t"] - cur[-1][0]["t"] > 400 or abs(wrap(h - cur[0][1])) > YAW_STEADY_DEG):
                segs.append(cur)
                cur = []
            cur.append((r, h, i))
        if cur:
            segs.append(cur)
        for sg in segs:
            if len(sg) < YAW_MIN_N:
                continue
            a, b = trail[sg[0][2]], trail[sg[-1][2]]
            moved = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
            if moved < YAW_MIN_MM:
                continue
            fwd = math.cos(math.atan2(b["y"] - a["y"], b["x"] - a["x"]) - math.radians(a["h"])) > 0
            P = np.array([[r["tpose"][0], r["tpose"][1]] for r, _, _ in sg], float)
            tt = np.array([r["t"] for r, _, _ in sg], float)
            A = np.c_[tt - tt.mean(), np.ones(len(tt))]
            cx, rx = np.linalg.lstsq(A, P[:, 0], rcond=None)[:2]
            cy, ry = np.linalg.lstsq(A, P[:, 1], rcond=None)[:2]
            mdir = math.degrees(math.atan2(cy[0], cx[0])) + (0 if fwd else 180)
            th = np.radians([r["tpose"][2] for r, _, _ in sg])
            thm = math.degrees(math.atan2(np.sin(th).mean(), np.cos(th).mean()))
            fit = math.sqrt((float(rx[0]) if len(rx) else 0) / len(sg) + (float(ry[0]) if len(ry) else 0) / len(sg))
            out.append({"tag": tid, "t0": sg[0][0]["t"], "t1": sg[-1][0]["t"], "n": len(sg), "moved_mm": round(moved),
                        "dir": "forward" if fwd else "back", "dist_mm": [sg[0][0]["dist"], sg[-1][0]["dist"]],
                        "yaw_deg": round(wrap(thm - mdir), 2), "fit_mm": round(fit)})
    return out
