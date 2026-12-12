"""The house graph (docs/house-graph.md, house-graph/1): the map's data model for the semantic stages. Stage 4 (the
mapping drive) fills places, trail edges and tags from one session folder (robot/mapping.py); zones, landmarks,
ball sightings and the other edge kinds come in later stages and are empty lists until then. map.json stays as it is
(docs/world-state.md); an anchor position learned here reaches map.json only through robotd's tag_set.

Pure functions over a loaded session (mapping.load_session) and a small store for the state folder's
house_graph.json (temp file then rename, version + 1, as map.json).
"""

import json
import math
import statistics
from datetime import datetime
from pathlib import Path

from robot.tags import CAMERA_AHEAD_MM
from robot.worldmap import read_checked, write_atomic

SCHEMA = "house-graph/1"
FILE = "house_graph.json"


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def now_iso():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def empty():
    return {"schema": SCHEMA, "version": 0, "updated": None, "frame": "home_tag", "session": None,
            "zones": [], "places": [], "landmarks": [], "tags": [], "ball_sightings": [], "edges": [],
            "loop_closure": None}


# ---------------------------------------------------------------- anchors
def tag_from_sighting(row):
    """(x, y, face heading) of the tag in the home frame from one sighting row: the tag's position from the car's pose,
    the camera's distance and bearing (as robot/posefilter.py estimate, inverted: the tag's own angle is not used for
    the position), its face heading from the car's heading less the car's angle in the tag frame (robot/worldmap.py
    car_pose_from_tag, inverted)."""
    x, y, h = row["pose"]
    hr, a = math.radians(h), math.radians(h + row["brg"])
    cx, cy = x + CAMERA_AHEAD_MM * math.cos(hr), y + CAMERA_AHEAD_MM * math.sin(hr)
    return cx + row["dist"] * math.cos(a), cy + row["dist"] * math.sin(a), wrap(h - row["tpose"][2])


def sigma_mm(row, cfg):
    """The sighting's expected position error (mapping.yaml): the tag reading grows with distance, the dead reckoning
    with the trail and the time since the last home-tag fix."""
    s = row.get("home_fix_mm") or 0
    t = (row.get("home_fix_ms") or 0) / 1000
    return math.sqrt(cfg["sigma0_mm"] ** 2 + (cfg["tag_err_frac"] * row["dist"]) ** 2 + (cfg["drift_frac"] * s) ** 2
                     + (cfg["drift_mm_s"] * t) ** 2)


def usable(row, cfg):
    if row.get("pose") is None or row["dist"] > cfg["max_dist_mm"]:
        return False
    if cfg["need_anchored"] and (row.get("anchor") in (None, "none") or row.get("home_fix_ms") is None):
        return False
    return True


def _wmean(vals, ws):
    sw = sum(ws)
    return sum(v * w for v, w in zip(vals, ws)) / sw


def _circ_wmean(angles, ws):
    s = sum(w * math.sin(math.radians(a)) for a, w in zip(angles, ws))
    c = sum(w * math.cos(math.radians(a)) for a, w in zip(angles, ws))
    return math.degrees(math.atan2(s, c))


def estimate_tag(rows, cfg):
    """One tag's floor position and face heading from its sighting rows (docs/house-graph.md, Anchor positions).
    Returns {x_mm, y_mm, heading_deg, spread_mm, heading_spread_deg, se_mm, n, n_heading, dropped, nearest_mm,
    used_from} or {n: 0, why} when no row is usable."""
    rows = [r for r in rows if usable(r, cfg)]
    if not rows:
        return {"n": 0, "why": "no usable sighting (none while anchored, or all too far)"}
    pts = [(tag_from_sighting(r), 1 / sigma_mm(r, cfg) ** 2, r) for r in rows]

    def fit(ps):
        ws = [w for _, w, _ in ps]
        return _wmean([p[0] for p, _, _ in ps], ws), _wmean([p[1] for p, _, _ in ps], ws)
    mx, my = fit(pts)
    dev = [math.hypot(p[0] - mx, p[1] - my) for p, _, _ in pts]
    lim = max(cfg["outlier_k"] * statistics.median(dev), cfg["outlier_min_mm"])
    kept = [q for q, d in zip(pts, dev) if d <= lim] or pts
    mx, my = fit(kept)
    ws = [w for _, w, _ in kept]
    sw = sum(ws)
    spread = math.sqrt(sum(w * ((p[0] - mx) ** 2 + (p[1] - my) ** 2) for p, w, _ in kept) / sw)
    near = [q for q in kept if q[2]["dist"] <= cfg["heading_max_dist_mm"]]
    out = {"x_mm": round(mx), "y_mm": round(my), "spread_mm": round(spread, 1), "se_mm": round(math.sqrt(1 / sw), 1),
           "n": len(kept), "dropped": len(pts) - len(kept), "nearest_mm": round(min(q[2]["dist"] for q in kept)),
           "n_heading": len(near), "heading_deg": None, "heading_spread_deg": None,
           "home_fix_mm_median": round(statistics.median(q[2].get("home_fix_mm") or 0 for q in kept))}
    if near:
        hs, hw = [p[2] for p, _, _ in near], [w for _, w, _ in near]
        H = _circ_wmean(hs, hw)
        dh = [abs(wrap(h - H)) for h in hs]
        hlim = max(cfg["outlier_k"] * statistics.median(dh), 5.0)
        keep = [(h, w) for h, w, d in zip(hs, hw, dh) if d <= hlim] or list(zip(hs, hw))
        H = _circ_wmean([h for h, _ in keep], [w for _, w in keep])
        swh = sum(w for _, w in keep)
        out["heading_deg"] = round(wrap(H), 1)
        out["heading_spread_deg"] = round(math.sqrt(sum(w * wrap(h - H) ** 2 for h, w in keep) / swh), 2)
        out["n_heading"] = len(keep)
    return out


def judge_tag(est, crit):
    """(ok, why) of an estimate against exit_criteria.yaml s4_mapping."""
    if not est.get("n"):
        return False, est.get("why", "no sightings")
    if est["n"] < crit["anchor_min_sightings"]:
        return False, f"{est['n']} usable sightings, need {crit['anchor_min_sightings']}"
    if est["heading_deg"] is None or est["n_heading"] < crit["anchor_min_heading_sightings"]:
        return False, (f"{est['n_heading']} sightings within the heading range, need "
                       f"{crit['anchor_min_heading_sightings']}: drive past it head-on, nearer")
    if est["spread_mm"] > crit["anchor_spread_mm"]:
        return False, f"position spread {est['spread_mm']:.0f} mm, over {crit['anchor_spread_mm']}"
    if est["heading_spread_deg"] > crit["anchor_heading_spread_deg"]:
        return False, f"heading spread {est['heading_spread_deg']:.1f} deg, over {crit['anchor_heading_spread_deg']}"
    return True, "within the limits"


def estimate_anchors(sess, cfg, crit, anchor_ids, home_id):
    """{printed id: estimate + ok + why} for each anchor, and the home tag's own estimate as a check of the method
    (it should come out at the origin, facing 0)."""
    by = {}
    for r in sess["sightings"]:
        by.setdefault(r["id"], []).append(r)
    out = {}
    for i in list(anchor_ids) + [home_id]:
        est = estimate_tag(by.get(i, []), cfg)
        est["seen"] = len(by.get(i, []))
        if i == home_id:
            est["role"] = "home_check"
            est["ok"], est["why"] = None, "the home tag is the origin: this is a check of the method"
        else:
            est["role"] = "anchor"
            est["ok"], est["why"] = judge_tag(est, crit)
        out[i] = est
    return out


# ---------------------------------------------------------------- trail
def cumulative(trail):
    """Trail distance (mm) at each pose row."""
    out, s, last = [], 0.0, None
    for r in trail:
        if last is not None:
            s += math.hypot(r["x"] - last["x"], r["y"] - last["y"])
        out.append(s)
        last = r
    return out


def trail_at(trail, cum, t):
    """Trail distance at time t (the nearest pose row at or before t)."""
    lo, hi = 0, len(trail)
    while lo < hi:
        mid = (lo + hi) // 2
        if trail[mid]["t"] <= t:
            lo = mid + 1
        else:
            hi = mid
    return cum[lo - 1] if lo else 0.0


def gaps(trail):
    """The longest gap between pose rows (ms) and where."""
    worst = (0, None)
    for a, b in zip(trail, trail[1:]):
        if b["t"] - a["t"] > worst[0]:
            worst = (b["t"] - a["t"], a["t"])
    return worst


def loop_closure(sess, cfg, home_id):
    """How far the dead-reckoned pose was from the home tag when the car came back (docs/house-graph.md, Loop
    closure). Reported, not judged (stage 5's input)."""
    rows = sorted((r for r in sess["sightings"] if r["id"] == home_id), key=lambda r: r["t"])
    trail = sess["trail"]
    if not rows or not trail:
        return {"reported": False, "why": "no tag 10 sightings" if not rows else "no trail"}
    cum = cumulative(trail)
    visits = [[rows[0]]]
    for r in rows[1:]:
        if r["t"] - visits[-1][-1]["t"] > cfg["visit_gap_s"] * 1000:
            visits.append([])
        visits[-1].append(r)
    if len(visits) < 2:
        return {"reported": False, "why": "tag 10 was seen in one visit only: the drive did not come back to it",
                "visits": 1}
    first, last = visits[0], visits[-1]
    away = trail_at(trail, cum, last[0]["t"]) - trail_at(trail, cum, first[-1]["t"])
    if away < cfg["loop_min_mm"]:
        return {"reported": False, "why": f"only {away:.0f} mm driven between the first and last tag 10 visits "
                f"(loop_min_mm {cfg['loop_min_mm']})", "visits": len(visits)}
    use = [r for r in last if r.get("pose") is not None and r["dist"] <= cfg["loop_max_dist_mm"]][:cfg["loop_n"]]
    if not use:
        return {"reported": False, "why": f"no sighting within {cfg['loop_max_dist_mm']} mm on the return",
                "visits": len(visits)}
    t0 = use[0]["t"]
    fixes = [f for f in sess["fixes"] if f.get("before") and f.get("after") and f["t"] >= t0 - 50]
    ex, ey, eh = [], [], []
    for r in use:
        cx = sum(f["after"][0] - f["before"][0] for f in fixes if f["t"] <= r["t"])
        cy = sum(f["after"][1] - f["before"][1] for f in fixes if f["t"] <= r["t"])
        ch = sum(wrap(f["after"][2] - f["before"][2]) for f in fixes if f["t"] <= r["t"])
        tx, ty, th = r["tpose"]                     # the home tag's floor frame is the home frame
        ex.append(tx - r["pose"][0] + cx)
        ey.append(ty - r["pose"][1] + cy)
        eh.append(wrap(th - r["pose"][2] + ch))
    dx, dy, dh = statistics.median(ex), statistics.median(ey), statistics.median(eh)
    left = [f for f in sess["fixes"] if f.get("home") and f["t"] <= first[-1]["t"] + 1000]
    t_left = left[-1]["t"] if left else first[-1]["t"]
    return {"reported": True, "dx_mm": round(dx), "dy_mm": round(dy), "dist_mm": round(math.hypot(dx, dy)),
            "dh_deg": round(dh, 1), "n": len(use), "visits": len(visits), "loop_mm": round(away),
            "loop_s": round((last[0]["t"] - first[-1]["t"]) / 1000, 1), "t_return": t0,
            "nearest_mm": round(min(r["dist"] for r in use)), "last_fix_before_leaving_t": t_left,
            "note": "truth (tag 10) minus dead reckoning at the return; the median over the first sightings, the "
                    "tag corrections applied meanwhile added back"}


def trail_edges(places, trail, step_mm):
    """One trail edge per pair of consecutive places: the driven length and the polyline between them."""
    edges = []
    cum = cumulative(trail)
    ps = sorted(places, key=lambda p: p["t"])
    for a, b in zip(ps, ps[1:]):
        t0, t1 = a.get("t_end", a["t"]), b["t"]
        seg = [(r, c) for r, c in zip(trail, cum) if t0 <= r["t"] <= t1]
        poly, last = [], None
        for r, c in seg:
            if last is None or c - last >= step_mm:
                poly.append([r["x"], r["y"]])
                last = c
        if seg and (not poly or poly[-1] != [seg[-1][0]["x"], seg[-1][0]["y"]]):
            poly.append([seg[-1][0]["x"], seg[-1][0]["y"]])
        length = seg[-1][1] - seg[0][1] if seg else math.hypot(b["pose"][0] - a["pose"][0], b["pose"][1] - a["pose"][1])
        edges.append({"kind": "trail", "from": a["id"], "to": b["id"], "length_mm": round(length),
                      "duration_s": round((t1 - t0) / 1000, 1), "polyline": poly})
    return edges


# ---------------------------------------------------------------- the graph
def build(sess, cfg, crit, home_id, anchor_ids, map_tags=None, written=()):
    """The house graph from one session, and the Finish report. map_tags: map.json's tags (for each anchor's stored
    pose); written: the anchor ids whose estimate was written with tag_set."""
    anchors = estimate_anchors(sess, cfg, crit, anchor_ids, home_id)
    loop = loop_closure(sess, cfg, home_id)
    seen = {}
    for r in sess["sightings"]:
        seen[r["id"]] = seen.get(r["id"], 0) + 1
    stored = {t["id"]: t for t in (map_tags or [])}
    tags = [{"id": home_id, "role": "home", "x_mm": 0, "y_mm": 0, "heading_deg": 0, "learned": "origin",
             "spread_mm": 0, "sightings": seen.get(home_id, 0), "check": anchors[home_id]}]
    for i in anchor_ids:
        e = anchors[i]
        st = stored.get(i, {})
        tags.append({"id": i, "role": "anchor", "x_mm": e.get("x_mm"), "y_mm": e.get("y_mm"),
                     "heading_deg": e.get("heading_deg"),
                     "learned": "mapping_drive" if i in written else ("estimate_not_written" if e.get("n") else "unseen"),
                     "spread_mm": e.get("spread_mm"), "heading_spread_deg": e.get("heading_spread_deg"),
                     "se_mm": e.get("se_mm"), "n": e.get("n", 0), "n_heading": e.get("n_heading", 0),
                     "sightings": seen.get(i, 0), "ok": e["ok"], "why": e["why"], "session": sess["info"].get("id"),
                     "map": {k: st.get(k) for k in ("x_mm", "y_mm", "heading_deg", "source")} if st else None})
    places = sorted(sess["places"], key=lambda p: p["t"])
    g = empty()
    g.update(session=sess["info"].get("id"), places=places, tags=tags, loop_closure=loop,
             edges=trail_edges(places, sess["trail"], cfg["edge_step_mm"]),
             trail={"rows": len(sess["trail"]), "length_mm": round(cumulative(sess["trail"])[-1]) if sess["trail"] else 0,
                    "max_gap_ms": gaps(sess["trail"])[0]})
    report = {"places": len(places), "anchors": {str(k): v for k, v in anchors.items()}, "loop_closure": loop,
              "written": sorted(written), "trail_mm": g["trail"]["length_mm"], "max_gap_ms": g["trail"]["max_gap_ms"]}
    return g, report


class Store:
    """The state folder's house_graph.json. A graph from another session that already holds later-stage data (zones,
    landmarks, ball sightings) is kept beside it as house_graph.v<version>.json before it is replaced."""

    def __init__(self, state_dir):
        self.path = Path(state_dir) / FILE

    def load(self):
        return read_checked(self.path, SCHEMA) if self.path.exists() else None

    def write(self, g):
        old = self.load()
        g = dict(g)
        g["version"] = (old["version"] if old else 0) + 1
        g["updated"] = now_iso()
        archived = None
        if old and old.get("session") != g.get("session") and (old["zones"] or old["landmarks"] or old["ball_sightings"]):
            archived = self.path.with_name(f"house_graph.v{old['version']}.json")
            write_atomic(archived, old)
        write_atomic(self.path, g)
        return g, archived


def save_session_graph(d, g):
    (Path(d) / FILE).write_text(json.dumps(g, indent=1) + "\n")


CRITERIA = Path(__file__).resolve().parents[1] / "config" / "exit_criteria.yaml"


def load_criteria(path=None):
    import yaml
    return yaml.safe_load(Path(path or CRITERIA).read_text())["s4_mapping"]


def copy_detections(d, info, run_dir=None, t_now=None):
    """The run's YOLO detections (detections/1 rows with objects) of the session's time span, into the session's
    detections.jsonl. Returns how many."""
    t0, t1 = info.get("t_start") or 0, info.get("t_end") or t_now or float("inf")
    base = info.get("run_dir") or run_dir
    det = Path(base) / "detections.jsonl" if base else None
    if det is None or not det.is_file():
        return 0
    n = 0
    with open(det) as f, open(Path(d) / "detections.jsonl", "w") as out:
        for ln in f:
            try:
                r = json.loads(ln)
            except ValueError:
                continue
            if t0 <= r.get("t_pi", -1) <= t1 and r.get("objects"):
                out.write(ln if ln.endswith("\n") else ln + "\n")
                n += 1
    return n


def finish(d, home_id, anchor_ids, map_tags, write_fn=None, write_tags="unset", state_dir=None, run_dir=None,
           t_now=None, cfg=None, crit=None):
    """Everything Finish mapping does after the recorder stops, on a session folder: copy the YOLO detections,
    estimate the anchors, write each that passes with write_fn(id, x, y, heading) (robotd's tag_set) as write_tags
    allows (unset: only anchors map.json has no position for; all; none), build the graph, write it to the session
    folder and (state_dir) to the state folder's house_graph.json, draw map.png. Returns the report."""
    from robot import mapimage, mapping
    cfg = cfg or mapping.load()
    crit = crit or load_criteria()
    sess = mapping.load_session(d)
    info = sess["info"]
    n_det = copy_detections(d, info, run_dir, t_now)
    stored = {t["id"]: t for t in (map_tags or [])}
    est = estimate_anchors(sess, cfg, crit, anchor_ids, home_id)
    written = []
    for i in anchor_ids:
        e = est[i]
        if not e["ok"]:
            continue
        src = stored.get(i, {}).get("source")
        if write_fn is None or write_tags == "none" or (write_tags == "unset" and src not in (None, "unset")):
            e["why"] += (f"; not written (write_tags {write_tags}" + (f", map.json has it {src}" if src else "")
                         + (", no robotd" if write_fn is None else "") + ")")
            continue
        write_fn(i, e["x_mm"], e["y_mm"], e["heading_deg"])
        written.append(i)
    g, report = build(sess, cfg, crit, home_id, anchor_ids, map_tags, written)
    for k, e in est.items():                  # the why with the write note
        report["anchors"][str(k)]["why"] = e["why"]
        for t in g["tags"]:
            if t["id"] == k and t["role"] == "anchor":
                t["why"] = e["why"]
    archived = None
    if state_dir:
        g, archived = Store(state_dir).write(g)
    save_session_graph(d, g)
    try:
        mapimage.save(Path(d) / "map.png", g, sess, cfg, f"mapping {info.get('id')}: {len(g['places'])} places, "
                      f"{g['trail']['length_mm'] / 1000:.1f} m")
        report["image"] = "map.png"
    except Exception as e:                      # noqa: BLE001 - the graph is the result; the picture is extra
        report["image"] = None
        report["image_error"] = f"{type(e).__name__}: {e}"[:200]
    report.update(graph_version=g["version"], detections=n_det, archived=str(archived) if archived else None,
                  write_tags=write_tags)
    return report
