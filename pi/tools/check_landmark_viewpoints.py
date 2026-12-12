#!/usr/bin/env python3
"""Where would go_to_landmark stop for each landmark? An offline, read-only check of every planner viewpoint.

Reads files only: the published house graph (~/robot_state/house_graph.json; a reviewed graph lists the kept landmarks
only), map.json (the tags' measured poses, for navigation.yaml landmark_faces), pi/config/navigation.yaml, and the
ToF's blocking points from every controller.log refusal under ~/runs (`event=refused ... blk=`: real obstacle edges
the floor has shown, such as the island's side panel, which is in no graph). No robotd, no car, nothing written
outside the output folder.

For every landmark go_to_landmark accepts (robot/navigation.py landmarks()), it plans (navigation.plan(), with the
face for a landmark_faces entry) from three starts: the dock in front of tag 10, the hallway trail's midpoint, the
kitchen place nearest the island. Per landmark and start:
  viewpoint   the plan's end (rear axle), its method (trail, direct, direct_turned_<deg>, zone_place, face), its zone
  clearance   the car's centre line at the viewpoint (rear axle to the front point, facing the landmark) to the nearest
              obstacle edge: an obstacle landmark's point or a recorded ToF edge point. FAIL under the planner's own
              clearance, half the car's width + 100 (the refusals' "keep 208 mm" on set C)
  side        the angle from the landmark to the viewpoint against the arc of its ray origins (the places whose
              panoramas saw it): WARN more than SIDE_SLACK_DEG outside that arc (the side nobody has looked at)
  pivot       the heading change at the viewpoint from the final leg's direction to facing the landmark (a face: square
              to it): WARN over PIVOT_WARN_DEG (the 2026-12-05 and 06 island pivots swung the front into the panel)
  floor       the viewpoint's distance to the recorded trail (the floor the car has driven): WARN over FLOOR_WARN_MM
  confidence  the graph's conf and uncertainty_mm: WARN when low_confidence or the uncertainty is over UNCERTAIN_MM
A sanity row plans the island without its face (the old viewpoint, 1000 mm from the island's centre): its clearance
must FAIL, else the check itself is wrong (exit 2). --old-island X,Y also asks that row to end within 50 mm of X,Y (the
viewpoint your floor runs stopped at).

Output (default artifacts/landmark_viewpoints/): report.md (one row per landmark and start, worst first) and one PNG per
landmark: the viewpoints, the rays, the trail, the obstacle circles at the clearance, the ToF edge points and each
planned final leg. Prints a one-line summary. Exit 0 with no FAIL, 1 with one, 2 if the sanity row did not FAIL.

Run:
  python3 pi/tools/check_landmark_viewpoints.py
  options: --graph FILE, --map FILE, --runs DIR, --no-tof-edges, --wheels C, --out DIR
"""

import argparse
import json
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import car, navigation, wheels  # noqa: E402

GRAPH = Path.home() / "robot_state" / "house_graph.json"
MAP = Path.home() / "robot_state" / "map.json"
RUNS = Path.home() / "runs"
OUT = Path(__file__).resolve().parents[2] / "artifacts" / "landmark_viewpoints"
CLEARANCE_EXTRA_MM = 100        # the planner's clearance: half the car's width + this (pathfollow's path check)
SIDE_SLACK_DEG = 30             # side: WARN past the ray origins' arc by more than this
PIVOT_WARN_DEG = 45             # pivot: WARN over this
FLOOR_WARN_MM = 500             # floor: WARN farther than this from the recorded trail
UNCERTAIN_MM = 1000             # confidence: WARN over this uncertainty
HOME_GAP_MM = 75                # the dock: front tyres this far from tag 10 (docs/world-state.md)
RANK = {"PASS": 0, "WARN": 1, "FAIL": 2}


def wrap(deg):
    return (deg + 180) % 360 - 180


def bearing(a, b):
    """Degrees CCW from x of the direction a -> b."""
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def arc_of(angles):
    """The smallest arc holding every angle (degrees): (start, width), going CCW from start. None for no angles."""
    a = sorted(x % 360 for x in angles)
    if not a:
        return None
    if len(a) == 1:
        return a[0], 0.0
    gaps = [(a[(i + 1) % len(a)] - a[i]) % 360 for i in range(len(a))]
    i = max(range(len(a)), key=lambda k: gaps[k])           # the widest gap is outside the arc
    return a[(i + 1) % len(a)], 360 - gaps[i]


def outside_arc(angle, arc):
    """How far angle lies outside the arc (start, width), degrees; 0 inside."""
    start, width = arc
    d = (angle - start) % 360
    if d <= width:
        return 0.0
    return min(d - width, 360 - d)


def pivot_deg(arrive_heading, face_heading):
    """The heading change at the viewpoint: from the direction the final leg arrived in to facing the target."""
    return wrap(face_heading - arrive_heading)


def seg_dist(p, a, b):
    return navigation.seg_dist(p, a, b)


def tof_edges(runs_dir):
    """[(x, y, run id)] of the ToF's blocking points in every controller.log refusal (one per 20 mm cell)."""
    out, seen = [], set()
    for log in sorted(Path(runs_dir).glob("*/controller.log")):
        try:
            text = log.read_text(errors="replace")
        except OSError:
            continue
        for line in text.splitlines():
            if " event=refused " not in line:
                continue
            m = re.search(r" blk=(\S+)", line)
            if not m:
                continue
            for pt in m.group(1).split(";"):
                try:
                    x, y = map(float, pt.split(","))
                except ValueError:
                    continue
                key = (round(x / 20), round(y / 20))
                if key not in seen:
                    seen.add(key)
                    out.append((x, y, log.parent.name))
    return out


def trail_polylines(graph):
    places = {p["id"]: tuple(p["pose"][:2]) for p in graph["places"]}
    return [[places[e["from"]], *map(tuple, e.get("polyline", [])), places[e["to"]]]
            for e in graph["edges"] if e["kind"] == "trail"]


def starts(graph, cfg):
    """{name: (x, y, h)}: the dock, the hallway trail's midpoint (heading along it), the kitchen place nearest the
    island."""
    home = navigation.home_target(graph)
    h = math.radians(home["heading_deg"])
    d = HOME_GAP_MM + wheels.front_mm()
    out = {"dock": (home["x_mm"] + d * math.cos(h), home["y_mm"] + d * math.sin(h), wrap(home["heading_deg"] + 180))}
    names = {z["id"]: z["name"] for z in graph["zones"]}
    hall = {zid for zid, nm in names.items() if nm.casefold() == "hallway"}
    pts = [p for poly in trail_polylines(graph) for p in navigation.densify(poly, 50)
           if navigation.zones_at(graph, p) & hall]
    if pts:
        # the hallway's own stretch of trail, in order along its longest run
        best = max((poly for poly in trail_polylines(graph)),
                   key=lambda poly: sum(1 for p in navigation.densify(poly, 50) if navigation.zones_at(graph, p) & hall))
        run = [p for p in navigation.densify(best, 50) if navigation.zones_at(graph, p) & hall]
        i = len(run) // 2
        a, b = run[max(0, i - 1)], run[min(len(run) - 1, i + 1)]
        out["hallway"] = (*run[i], bearing(a, b))
    try:
        island, _ = navigation.choose(graph, "island", out["dock"], cfg)
        kitchen = next(z for z in graph["zones"] if z["name"].casefold() == "kitchen")
        ps = [p for p in graph["places"] if p["id"] in kitchen["places"]]
        p = min(ps, key=lambda q: math.dist(q["pose"][:2], navigation.xy(island)))
        out["kitchen"] = tuple(p["pose"][:3])
    except (ValueError, StopIteration):
        pass
    return out


def ray_origins(graph, lm):
    places = {p["id"]: tuple(p["pose"][:2]) for p in graph["places"]}
    ids = list(lm.get("seen_from") or []) + [f.get("place") for f in lm.get("source_frames") or []]
    return [places[i] for i in dict.fromkeys(ids) if i in places]


def final_leg(plan):
    """(from, to) of the plan's last move: a direct stage's line, or a trail stage's last two points."""
    st = plan["stages"][-1]
    if st["kind"] == "direct":
        return tuple(st["from"]), tuple(st["goal"])
    pts = st["points"]
    if len(pts) >= 2:
        return tuple(pts[-2]), tuple(pts[-1])
    return tuple(pts[-1]), tuple(pts[-1])


def method_of(m):
    m = m or "direct"
    return "trail" if m == "trail_range" else m


def check(graph, cfg, lm, start, face, obstacles, edges, trails):
    """One row's columns for a landmark planned from start. face: navigation.face_points() or None."""
    row = {"landmark": lm["label"], "id": lm["id"], "face": face is not None}
    try:
        plan = navigation.plan(graph, lm, start, cfg=cfg, face=face)
    except ValueError as e:
        row["error"] = str(e)
        row["cols"] = {"plan": ("FAIL", f"refused: {e}")}
        return row, None
    vp = (plan["viewpoint"]["x_mm"], plan["viewpoint"]["y_mm"])
    target = face["F"] if face else navigation.xy(lm)
    facing = face["heading_deg"] if face else bearing(vp, target)
    leg = final_leg(plan)
    arrive = bearing(*leg) if math.dist(*leg) > 1 else start[2]
    row.update(viewpoint=vp, method=method_of(plan["viewpoint"]["method"]), leg=leg, facing=facing,
               zone="+".join(sorted({z["name"] for z in graph["zones"]
                                     if z["id"] in navigation.zones_at(graph, vp)})) or "-")
    cols = {}
    # clearance: the car's centre line at the viewpoint, facing the target
    need = car.half_width_mm() + CLEARANCE_EXTRA_MM
    fr = (vp[0] + wheels.front_mm() * math.cos(math.radians(facing)),
          vp[1] + wheels.front_mm() * math.sin(math.radians(facing)))
    cands = [(seg_dist((x, y), vp, fr), oid) for x, y, oid in obstacles if oid != lm["id"] or face]
    cands += [(seg_dist((x, y), vp, fr), f"ToF {run}") for x, y, run in edges]
    d, what = min(cands) if cands else (math.inf, "-")
    row["clear"] = (d, what)
    cols["clearance"] = ("FAIL" if d < need else "PASS", f"{d:.0f} mm ({what}), need {need:.0f}")
    # observed side
    origins = ray_origins(graph, lm)
    arc = arc_of([bearing(navigation.xy(lm), o) for o in origins])
    side = bearing(navigation.xy(lm), vp)
    if arc is None:
        cols["side"] = ("WARN", "no ray origins")
    else:
        off = outside_arc(side, arc)
        cols["side"] = ("WARN" if off > SIDE_SLACK_DEG else "PASS",
                        f"{side:.0f} deg, arc {arc[0]:.0f}+{arc[1]:.0f}, {off:.0f} outside")
    row["origins"] = origins
    # final pivot
    pv = pivot_deg(arrive, facing)
    cols["pivot"] = ("WARN" if abs(pv) > PIVOT_WARN_DEG else "PASS", f"{pv:+.0f} deg")
    # known floor
    fl = min((navigation.polyline_dist(vp, poly) for poly in trails), default=math.inf)
    cols["floor"] = ("WARN" if fl > FLOOR_WARN_MM else "PASS", f"{fl:.0f} mm")
    # confidence
    unc = lm.get("uncertainty_mm")
    low = bool(lm.get("low_confidence"))
    bad = low or (unc is not None and unc > UNCERTAIN_MM)
    cols["confidence"] = ("WARN" if bad else "PASS",
                          f"conf {lm.get('conf')}, {'?' if unc is None else round(unc)} mm" + (", low" if low else ""))
    row["cols"] = cols
    return row, plan


def worst(row):
    return max((RANK[s] for s, _ in row["cols"].values()), default=0)


def draw(path, graph, lm, rows, obstacles, edges, need):
    """One landmark's picture: trail, obstacle circles at the clearance, ToF edges, rays, viewpoints, final legs."""
    from PIL import Image, ImageDraw
    pts = [navigation.xy(lm)] + [o for r in rows for o in r.get("origins", [])]
    pts += [p for r in rows if "viewpoint" in r for p in (r["viewpoint"], *r["leg"])]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    pad = 1200
    x0, x1, y0, y1 = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    s = min(1100 / (x1 - x0), 900 / (y1 - y0))
    W, H = int((x1 - x0) * s), int((y1 - y0) * s)
    im = Image.new("RGB", (W, H + 70), "white")
    d = ImageDraw.Draw(im)

    def P(p):
        return (p[0] - x0) * s, (y1 - p[1]) * s

    for poly in trail_polylines(graph):
        d.line([P(p) for p in poly], fill=(120, 190, 230), width=3)
    for x, y, oid in obstacles:
        if x0 < x < x1 and y0 < y < y1:
            a, b = P((x, y))
            r = need * s
            d.ellipse([a - r, b - r, a + r, b + r], outline=(200, 60, 60))
            lab = next((m["label"] for m in graph["landmarks"] if m["id"] == oid), oid)
            d.text((a + 4, b + 3), lab, fill=(200, 60, 60))
    for x, y, _ in edges:
        if x0 < x < x1 and y0 < y < y1:
            a, b = P((x, y))
            d.rectangle([a - 2, b - 2, a + 2, b + 2], fill="black")
    c = P(navigation.xy(lm))
    for o in (rows[0].get("origins") if rows else []):
        d.line([P(o), c], fill=(170, 170, 170), width=1)
    d.ellipse([c[0] - 6, c[1] - 6, c[0] + 6, c[1] + 6], fill=(0, 140, 0))
    d.text((c[0] + 8, c[1] - 14), lm["label"], fill=(0, 110, 0))
    colours = {"PASS": (0, 140, 0), "WARN": (220, 140, 0), "FAIL": (210, 0, 0)}
    at = {}                                 # one label per viewpoint: the starts that end there
    for r in rows:
        if "viewpoint" not in r:
            continue
        st = ["PASS", "WARN", "FAIL"][worst(r)]
        d.line([P(r["leg"][0]), P(r["leg"][1])], fill=(255, 120, 96), width=3)
        key = (round(r["viewpoint"][0] / 20), round(r["viewpoint"][1] / 20))
        name = "old viewpoint (sanity)" if "sanity" in r["landmark"] else r["start"]
        at.setdefault(key, [r, []])[1].append((st, name))
    for r, names in at.values():
        st = max((n[0] for n in names), key=RANK.get)
        v = P(r["viewpoint"])
        h = math.radians(r["facing"])
        tip = P((r["viewpoint"][0] + 300 * math.cos(h), r["viewpoint"][1] + 300 * math.sin(h)))
        d.line([v, tip], fill=colours[st], width=2)
        d.ellipse([v[0] - 6, v[1] - 6, v[0] + 6, v[1] + 6], fill=colours[st])
        d.text((v[0] + 8, v[1] + 2), ", ".join(f"{n} {t}" for t, n in names), fill=colours[st])
    d.text((8, H + 6), f"{lm['label']} ({lm['id']}): viewpoints per start (dot, facing line; green pass, orange warn, "
                       f"red fail), final legs (orange-red), rays from the places that saw it (grey),\ntrail (blue), "
                       f"obstacle landmarks with the {need:.0f} mm clearance (red circles), ToF edges from refusals "
                       "(black squares).", fill="black")
    im.save(path)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--graph", type=Path, default=GRAPH)
    ap.add_argument("--map", type=Path, default=MAP)
    ap.add_argument("--runs", type=Path, default=RUNS)
    ap.add_argument("--no-tof-edges", action="store_true")
    ap.add_argument("--wheels", default="C", help="the wheel set whose outline and front point to use (default C)")
    ap.add_argument("--out", type=Path, default=OUT)
    ap.add_argument("--old-island", metavar="X,Y", default=None,
                    help="the island's old viewpoint (mm): the sanity row must also end within 50 mm of it")
    a = ap.parse_args(argv)
    wheels.set_active(a.wheels)
    graph = json.loads(a.graph.read_text())
    tags = {t["id"]: t for t in json.loads(a.map.read_text()).get("tags", [])}
    cfg = navigation.load()
    obstacles = navigation.obstacle_landmarks(graph, cfg)
    edges = [] if a.no_tof_edges else tof_edges(a.runs)
    trails = trail_polylines(graph)
    need = car.half_width_mm() + CLEARANCE_EXTRA_MM
    st = starts(graph, cfg)
    a.out.mkdir(parents=True, exist_ok=True)
    rows, per = [], {}
    for lm in navigation.landmarks(graph, cfg):
        face = None
        f = navigation.face_of(lm, cfg)
        if f is not None:
            t = tags.get(f["tag"])
            if t and t.get("x_mm") is not None:
                face = navigation.face_points((t["x_mm"], t["y_mm"], t["heading_deg"]), f["offset_mm"], f["gap_mm"],
                                              f["approach_mm"])
        for name, pose in st.items():
            r, _ = check(graph, cfg, lm, pose, face, obstacles, edges, trails)
            r["start"] = name
            if f is not None and face is None:
                r["cols"]["plan"] = ("FAIL", f"tag {f['tag']} has no measured pose in map.json")
            rows.append(r)
            per.setdefault(lm["id"], (lm, []))[1].append(r)
    # the sanity row: the island without its face, from the dock (the old viewpoint)
    sanity = None
    try:
        island, _ = navigation.choose(graph, "island", st["dock"], cfg)
        sanity, _ = check(graph, cfg, island, st["dock"], None, obstacles, edges, trails)
        sanity.update(start="dock", landmark="island, no face (sanity: old viewpoint)")
        rows.append(sanity)
    except ValueError:
        pass
    rows.sort(key=lambda r: (-worst(r), r["landmark"], r["start"]))
    cols = ["plan", "clearance", "side", "pivot", "floor", "confidence"]
    lines = ["# Landmark viewpoints", "",
             f"Graph {a.graph} (version {graph.get('version')}, session {graph.get('session')}), wheel set "
             f"{a.wheels} (clearance {need:.0f} mm), {len(obstacles)} obstacle landmarks, {len(edges)} ToF edge points "
             f"from refusals under {a.runs}. Starts: " + ", ".join(f"{k} ({v[0]:.0f}, {v[1]:.0f}, {v[2]:.0f})"
                                                                   for k, v in st.items()) + ".", "",
             "| Worst | Landmark | Start | Viewpoint | Method | Zone | Clearance | Side | Pivot | Floor | Confidence | Plan |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        vp = r.get("viewpoint")
        c = r["cols"]

        def cell(k):
            return f"{c[k][0]} {c[k][1]}" if k in c else ""
        lines.append(f"| {['PASS', 'WARN', 'FAIL'][worst(r)]} | {r['landmark']} ({r['id']}) | {r['start']} | "
                     + (f"{vp[0]:.0f}, {vp[1]:.0f}" if vp else "-") + f" | {r.get('method', '-')} | {r.get('zone', '-')} | "
                     + " | ".join(cell(k) for k in cols[1:]) + f" | {cell('plan') or 'PASS'} |")
    counts = {s: sum(1 for r in rows if ["PASS", "WARN", "FAIL"][worst(r)] == s) for s in ("FAIL", "WARN", "PASS")}
    old = tuple(float(v) for v in a.old_island.split(",")) if a.old_island else None
    sane = sanity is not None and sanity["cols"].get("clearance", ("",))[0] == "FAIL" \
        and (old is None or math.dist(sanity.get("viewpoint", (0, 0)), old) < 50)
    summary = (f"{len(per)} landmarks x {len(st)} starts: {counts['FAIL']} FAIL, {counts['WARN']} WARN, "
               f"{counts['PASS']} PASS; sanity (old island viewpoint{'' if old is None else ' ' + str(old)}) "
               + ("FAILs clearance as it must" if sane else "did NOT fail clearance: the check is wrong"))
    lines += ["", summary, ""]
    (a.out / "report.md").write_text("\n".join(lines))
    for lid, (lm, rs) in per.items():
        extra = [sanity] if sanity is not None and lid == sanity["id"] else []
        safe = re.sub(r"[^a-z0-9]+", "_", lm["label"].casefold()).strip("_")
        draw(a.out / f"{lid}_{safe}.png", graph, lm, rs + extra, obstacles, edges, need)
    print(summary)
    print(f"report: {a.out / 'report.md'}")
    return 2 if not sane else (1 if counts["FAIL"] else 0)


if __name__ == "__main__":
    sys.exit(main())
