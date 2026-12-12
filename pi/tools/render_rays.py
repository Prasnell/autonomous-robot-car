#!/usr/bin/env python3
"""Why a landmark sits where the house graph puts it: the places it was seen from, each sighting's ray from the lens
toward Gemini's point, where the rays cross and the uncertainty circle. Reads files only: no car, no serial port, no
Gemini call, nothing written to ~/robot_state.

Input: a landmark id or label in the house graph (default ~/robot_state/house_graph.json, read only). A reviewed graph
looks among the kept landmarks first. The sightings are the review's (review_sightings: merged and moved ones
included), else the landmark's own source_frames. Each ray is robot/labeling.py's ray(): the lens 170 mm ahead of the
frame's rear-axle pose, turned by the fisheye bearing of the point. Positions and uncertainty are the graph's.

Output, a new folder (default <session>/labels/rays/<id>_<label>/, --out elsewhere, --force to replace):
  rays.png     1920x1080. Left: the zoomed map in render_map_video.py's orientation and zone colours, one colour per
               place, each ray drawn past the landmark, the crossings of rays from different places (x), the graph
               position and its uncertainty circle, the position before the review merge (hollow) and the arc the
               landmark was seen from (the fan). Right: per ray its range and how far it passes from the position, per
               pair of places the widest crossing angle and the baseline, those under labeling's min_crossing_deg in
               red, and a summary of the geometry.
  crops/       each sighting's panorama frame, cropped round Gemini's point and marked; crops.jpg puts them together.
  rays.json    the numbers behind the figure.

Run:
  python3 pi/tools/render_rays.py "digital piano"
  python3 pi/tools/render_rays.py <landmark id> --out /tmp/piano
  options: --graph FILE, --out DIR, --force
"""

import argparse
import itertools
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import labeling, landmarkreview  # noqa: E402
from robot.navigation import KEPT  # noqa: E402
from tools import render_map_video as rmv  # noqa: E402

GRAPH = Path.home() / "robot_state" / "house_graph.json"
MAP_W = 1240                    # the map's share of the 1920 frame; the table gets the rest
RAY_PAST_MM = 1200              # each ray drawn this far past the landmark (or past its nearest point)
CROSS_MAX_MM = 4000             # crossings further than this from the position are counted, not drawn
CROP_W, CROP_H = 320, 200       # the panorama crop round Gemini's point, in frame pixels, shown at 2x
PALETTE = ["#ff7b72", "#4dd6ff", "#ffd166", "#8be28b", "#c39bff", "#ff9ecf", "#7ee0d0", "#ffad5c", "#a0b4ff",
           "#e6e6e6"]


def find_landmark(graph, query):
    """The landmark for an id or a label: exact id, else an exact label (kept landmarks first on a reviewed graph).
    ValueError listing the choices when several match."""
    q = query.casefold().strip()
    for lm in graph["landmarks"]:
        if lm["id"].casefold() == q:
            return lm
    pools = [graph["landmarks"]]
    if graph.get("review"):
        pools.insert(0, [lm for lm in graph["landmarks"] if lm.get("review") in KEPT])
    for pool in pools:
        hits = [lm for lm in pool if lm["label"].casefold() == q] or \
               [lm for lm in pool if q in lm["label"].casefold()]
        if len(hits) == 1:
            return hits[0]
        if hits:
            raise ValueError("several landmarks match: " + ", ".join(f"{lm['id']} {lm['label']!r} "
                                                                    f"({lm.get('review', 'unreviewed')})"
                                                                    for lm in hits) + "; give the id")
    raise ValueError(f"no landmark {query!r}")


def sightings_of(graph, lm):
    """The landmark's sightings: [{'lm', 'k', 'file', 'point', 'place'}]."""
    by_id = {l["id"]: l for l in graph["landmarks"]}
    refs = lm.get("review_sightings") or [{"lm": lm["id"], "k": k} for k in range(len(lm.get("source_frames", [])))]
    out = []
    for r in refs:
        src = by_id.get(r["lm"])
        if src is None or r["k"] >= len(src.get("source_frames", [])):
            continue
        sf = src["source_frames"][r["k"]]
        out.append({"lm": r["lm"], "k": r["k"], "file": sf["file"], "point": sf["point"], "place": sf.get("place")})
    return out


def crossing(a, b):
    """Where two rays cross: (point, crossing angle deg) or (None, angle) for near-parallel or behind a lens."""
    ang = math.degrees(math.asin(min(1.0, abs(labeling.cross2(a["direction"], b["direction"])))))
    m = np.column_stack([a["direction"], -b["direction"]])
    if abs(np.linalg.det(m)) < 1e-6:
        return None, ang
    t = np.linalg.solve(m, b["origin"] - a["origin"])
    if t[0] <= 0 or t[1] <= 0:
        return None, ang
    return a["origin"] + t[0] * a["direction"], ang


def arc_deg(angles):
    """The smallest arc (deg) that holds every direction."""
    a = sorted(x % 360 for x in angles)
    if len(a) < 2:
        return 0.0
    gaps = [(a[(i + 1) % len(a)] - a[i]) % 360 for i in range(len(a))]
    return 360 - max(gaps)


def analyse(graph, lm, rs, cfg):
    pos = np.array([lm["x_mm"], lm["y_mm"]], float)
    rays = []
    for r in rs:
        rng = float((pos - r["origin"]) @ r["direction"])
        miss = float(np.linalg.norm((np.eye(2) - np.outer(r["direction"], r["direction"])) @ (pos - r["origin"])))
        rays.append({"place": r["place"], "file": r["file"], "point": r["point"], "sighting": f"{r['landmark']}/{r['k']}",
                     "bearing_deg": round(r["bearing_deg"], 1), "range_mm": round(rng), "miss_mm": round(miss)})
    pairs, crosses = {}, []
    for a, b in itertools.combinations(rs, 2):
        if a["place"] == b["place"]:
            continue
        pt, ang = crossing(a, b)
        key = tuple(sorted((a["place"], b["place"])))
        base = float(np.linalg.norm(a["origin"] - b["origin"]))
        if key not in pairs or ang > pairs[key]["crossing_deg"]:
            pairs[key] = {"places": list(key), "crossing_deg": round(ang, 1), "baseline_mm": round(base)}
        if pt is not None:
            crosses.append({"places": list(key), "x_mm": float(pt[0]), "y_mm": float(pt[1]), "crossing_deg": ang})
    seen_from = [math.degrees(math.atan2(*(r["origin"] - pos)[::-1])) for r in rs]
    # the crossings near the position, along the mean line of sight and across it: rays from one narrow arc pin the
    # bearing (across) far better than the range (along)
    look = -np.mean([r["direction"] for r in rs], axis=0)
    look = look / (np.linalg.norm(look) or 1.0)
    near = [np.array([c["x_mm"], c["y_mm"]]) - pos for c in crosses
            if math.dist((c["x_mm"], c["y_mm"]), pos) <= CROSS_MAX_MM]
    spread = None
    if len(near) > 1:
        along = [float(v @ look) for v in near]
        across = [float(v @ np.array([-look[1], look[0]])) for v in near]
        spread = {"along_mm": round(max(along) - min(along)), "across_mm": round(max(across) - min(across)),
                  "crossings": len(near)}
    fit = labeling.triangulate(rs, cfg) if rs else None
    return {"rays": rays, "pairs": sorted(pairs.values(), key=lambda p: p["crossing_deg"]), "crossings": crosses,
            "arc_deg": round(arc_deg(seen_from), 1), "seen_from_deg": seen_from, "crossing_spread": spread,
            "places": sorted({r["place"] for r in rs}),
            "refit_all_rays": None if fit is None else {"x_mm": round(float(fit[0][0])), "y_mm": round(float(fit[0][1])),
                                                        "uncertainty_mm": round(float(fit[1]))}}


def summary_lines(lm, an, cfg):
    """Plain statements of the geometry, for the panel and the terminal."""
    lim = cfg["min_crossing_deg"]
    weak = [p for p in an["pairs"] if p["crossing_deg"] < lim]
    lines = [f"{len(an['rays'])} rays from {len(an['places'])} places, all seen from a {an['arc_deg']:.0f} deg arc"]
    if an["pairs"]:
        lines.append(f"{len(weak)} of {len(an['pairs'])} place pairs cross under {lim} deg "
                     f"(min_crossing_deg): {', '.join('-'.join(p['places']) for p in weak) or 'none'}")
        sp = an.get("crossing_spread")
        if sp:
            lines.append(f"the {sp['crossings']} crossings within {CROSS_MAX_MM/1000:g} m spread "
                         f"{sp['along_mm']/1000:.1f} m along the line of sight, {sp['across_mm']/1000:.1f} m across it")
        best = an["pairs"][-1]
        lines.append(f"widest crossing {best['crossing_deg']:.0f} deg ({'-'.join(best['places'])}); "
                     f"90 deg pins a point best")
    far = max((r["range_mm"] for r in an["rays"]), default=0)
    lines.append(f"ranges {min((r['range_mm'] for r in an['rays']), default=0)/1000:.1f} to {far/1000:.1f} m: "
                 f"{cfg['bearing_sigma_deg']} deg of bearing is {far*math.tan(math.radians(cfg['bearing_sigma_deg'])):.0f} mm "
                 "across the far ray")
    lines.append(f"uncertainty {lm['uncertainty_mm']:.0f} mm ({(lm.get('merge_fit') or {}).get('method') or lm.get('position_method', '?')})")
    return lines


def draw_map(graph, lm, rs, an, cfg, colors):
    """The zoomed map: MAP_W x height, RGBA."""
    size = (MAP_W, cfg["height"])
    pos = np.array([lm["x_mm"], lm["y_mm"]], float)
    unc = lm["uncertainty_mm"]
    ends = []
    for r in rs:
        rng = max(float((pos - r["origin"]) @ r["direction"]), 0.0)
        ends.append(r["origin"] + (rng + RAY_PAST_MM) * r["direction"])
    focus = [tuple(r["origin"]) for r in rs] + [tuple(e) for e in ends]
    focus += [(pos[0] + unc * math.cos(a), pos[1] + unc * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 16)]
    if lm.get("position_before_merge"):
        focus.append(tuple(lm["position_before_merge"]))
    view = rmv.layout(graph, {**cfg, "margin_px": 90}, focus=focus, size=size)
    xy, scale = view["xy"], view["scale"]
    img = Image.new("RGBA", size, cfg["background"])
    img = Image.alpha_composite(img, rmv.zone_areas(size, view["polygons"], xy, cfg))
    ink = Image.new("RGBA", size)
    d = ImageDraw.Draw(ink)
    for edge in graph["edges"]:
        if edge["kind"] == "trail" and len(edge.get("polyline", [])) > 1:
            d.line([xy(p) for p in edge["polyline"]], fill=(176, 191, 205, 65), width=1)
    # the arc it was seen from: a fan at the position out to the places
    c = xy(pos)
    if len(an["seen_from_deg"]) > 1:
        reach = max(np.linalg.norm(r["origin"] - pos) for r in rs)
        a = sorted(an["seen_from_deg"])
        # the fan starts after the widest gap and runs arc_deg
        gaps = [((a[(i + 1) % len(a)] - a[i]) % 360, i) for i in range(len(a))]
        start = a[(max(gaps)[1] + 1) % len(a)]
        fan = [tuple(pos)] + [(pos[0] + reach * math.cos(math.radians(start + an["arc_deg"] * k / 40)),
                               pos[1] + reach * math.sin(math.radians(start + an["arc_deg"] * k / 40)))
                              for k in range(41)]
        d.polygon([xy(p) for p in fan], fill=(255, 255, 255, 18), outline=(255, 255, 255, 60))
    r_px = unc * scale
    d.ellipse((c[0] - r_px, c[1] - r_px, c[0] + r_px, c[1] + r_px), fill=(255, 230, 140, 40),
              outline=(255, 230, 140, 200), width=2)
    for r, end in zip(rs, ends):
        col = colors[r["place"]]
        d.line([xy(r["origin"]), xy(end)], fill=col + "d0", width=2)
    for r in rs:
        x, y = xy(r["origin"])
        d.ellipse((x - 4, y - 4, x + 4, y + 4), outline=colors[r["place"]], width=2)
    for cr in an["crossings"]:
        p = np.array([cr["x_mm"], cr["y_mm"]])
        if np.linalg.norm(p - pos) > CROSS_MAX_MM:
            continue
        x, y = xy(p)
        d.line((x - 5, y - 5, x + 5, y + 5), fill=(235, 240, 245, 200), width=2)
        d.line((x - 5, y + 5, x + 5, y - 5), fill=(235, 240, 245, 200), width=2)
    for place in an["places"]:
        pose = next(p["pose"] for p in graph["places"] if p["id"] == place)
        x, y = xy(pose)
        d.ellipse((x - 8, y - 8, x + 8, y + 8), fill=colors[place])
        d.text((x + 12, y - 12), place, font=rmv.font(22), fill=colors[place], stroke_width=2,
               stroke_fill=(17, 20, 24, 230))
    if lm.get("position_before_merge"):
        x, y = xy(lm["position_before_merge"])
        d.ellipse((x - 7, y - 7, x + 7, y + 7), outline=(200, 210, 220, 220), width=2)
    d.ellipse((c[0] - 7, c[1] - 7, c[0] + 7, c[1] + 7), fill="#ffffff")
    d.text((c[0] + 14, c[1] + 8), lm["label"], font=rmv.font(26), fill="#ffffff", stroke_width=2,
           stroke_fill=(17, 20, 24, 230))
    bar = 1000 if 1000 * scale < MAP_W / 3 else 500
    x, y = 40, size[1] - 48
    d.line((x, y, x + bar * scale, y), fill="#e2e8f0", width=3)
    d.text((x, y - 32), f"{bar/1000:g} m", font=rmv.font(22), fill="#e2e8f0")
    return Image.alpha_composite(img, ink)


def draw_panel(lm, an, cfg, colors, height, version):
    w = 1920 - MAP_W
    img = Image.new("RGBA", (w, height), (24, 28, 34, 255))
    d = ImageDraw.Draw(img)
    x, y = 28, 26
    d.text((x, y), f"{lm['label']}  ({lm['id']})", font=rmv.font(32), fill="#ffffff")
    y += 46
    d.text((x, y), f"graph v{version}, review {lm.get('review', 'none')}", font=rmv.font(18), fill="#a6b4c4")
    y += 34
    for line in summary_lines(lm, an, cfg):
        for part in wrap(d, line, rmv.font(19), w - 2 * x):
            d.text((x, y), part, font=rmv.font(19), fill="#e2e8f0")
            y += 25
    y += 14
    f = rmv.font(17)
    d.text((x, y), "rays            image bearing   range   passes the position", font=f, fill="#a6b4c4")
    y += 24
    for r in sorted(an["rays"], key=lambda r: r["place"]):
        name = Path(r["file"]).stem
        d.text((x, y), f"{r['place']} {name}", font=f, fill=colors[r["place"]])
        d.text((x + 150, y), f"{r['bearing_deg']:+6.1f} deg   {r['range_mm']/1000:4.1f} m   {r['miss_mm']:4d} mm",
               font=f, fill="#e2e8f0")
        y += 22
        if y > height - 330:
            d.text((x, y), f"... {len(an['rays'])} rays in all (rays.json)", font=f, fill="#a6b4c4")
            y += 22
            break
    y += 14
    d.text((x, y), "place pairs     widest crossing   baseline", font=f, fill="#a6b4c4")
    y += 24
    for p in an["pairs"]:
        weak = p["crossing_deg"] < cfg["min_crossing_deg"]
        d.text((x, y), "-".join(p["places"]), font=f, fill="#e2e8f0")
        d.text((x + 150, y), f"{p['crossing_deg']:5.1f} deg        {p['baseline_mm']/1000:4.1f} m"
               + ("   under min" if weak else ""), font=f, fill="#ff7b72" if weak else "#e2e8f0")
        y += 22
        if y > height - 150:
            d.text((x, y), f"... {len(an['pairs'])} pairs in all (rays.json)", font=f, fill="#a6b4c4")
            y += 22
            break
    y = height - 90
    for line in ("x  two rays from different places cross      fan  the arc it was seen from",
                 "yellow circle  uncertainty      small ring  a ray's lens (170 mm ahead of the pose)",
                 "hollow dot  the position before the review merge"):
        d.text((x, y), line, font=rmv.font(16), fill="#a6b4c4")
        y += 24
    return img


def wrap(d, text, font, width):
    out, cur = [], ""
    for word in text.split():
        trial = (cur + " " + word).strip()
        if d.textlength(trial, font=font) > width and cur:
            out.append(cur)
            cur = word
        else:
            cur = trial
    return out + ([cur] if cur else [])


def crops(session, sights, rs, colors, out):
    """One marked crop per sighting, and a contact sheet. Returns the crop paths."""
    folder = out / "crops"
    folder.mkdir()
    bearing = {(r["landmark"], r["k"]): r["bearing_deg"] for r in rs}
    tiles = []
    for s in sights:
        path = session / s["file"]
        if not path.exists():
            continue
        im = Image.open(path).convert("RGB")
        W, H = im.size
        py, px = s["point"]
        u, v = px * (W - 1) / 1000, py * (H - 1) / 1000
        x0 = int(min(max(u - CROP_W / 2, 0), W - CROP_W))
        y0 = int(min(max(v - CROP_H / 2, 0), H - CROP_H))
        tile = im.crop((x0, y0, x0 + CROP_W, y0 + CROP_H)).resize((CROP_W * 2, CROP_H * 2), Image.LANCZOS)
        d = ImageDraw.Draw(tile)
        cx, cy = (u - x0) * 2, (v - y0) * 2
        col = colors.get(s["place"], "#ffffff")
        d.ellipse((cx - 16, cy - 16, cx + 16, cy + 16), outline=col, width=3)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            d.line((cx + 22 * dx, cy + 22 * dy, cx + 40 * dx, cy + 40 * dy), fill=col, width=3)
        b = bearing.get((s["lm"], s["k"]))
        cap = f"{s['place']} {Path(s['file']).stem}  sighting {s['lm']}/{s['k']}" + (
            f"  bearing {b:+.1f} deg" if b is not None else "  (no ray: frame not in the graph)")
        d.rectangle((0, CROP_H * 2 - 34, CROP_W * 2, CROP_H * 2), fill=(17, 20, 24))
        d.text((10, CROP_H * 2 - 30), cap, font=rmv.font(19), fill=col)
        name = folder / f"{s['place']}_{Path(s['file']).stem}_{s['lm']}_{s['k']}.jpg"
        tile.save(name, quality=92)
        tiles.append(tile)
    if tiles:
        cols = min(3, len(tiles))
        rows = math.ceil(len(tiles) / cols)
        sheet = Image.new("RGB", (cols * CROP_W * 2 + (cols + 1) * 8, rows * CROP_H * 2 + (rows + 1) * 8), (17, 20, 24))
        for i, t in enumerate(tiles):
            sheet.paste(t, (8 + (i % cols) * (CROP_W * 2 + 8), 8 + (i // cols) * (CROP_H * 2 + 8)))
        sheet.save(out / "crops.jpg", quality=90)
    return len(tiles)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("landmark", help="landmark id (as listed by the review page) or label (\"digital piano\")")
    ap.add_argument("--graph", type=Path, default=GRAPH, help="house graph (read only), default the published one")
    ap.add_argument("--out", type=Path, help="output folder, default <session>/labels/rays/<id>_<label>")
    ap.add_argument("--force", action="store_true", help="replace an existing output folder")
    ap.add_argument("--config", type=Path, default=rmv.CONFIG)
    a = ap.parse_args(argv)
    graph = json.loads(a.graph.expanduser().read_text())
    try:
        lm = find_landmark(graph, a.landmark)
    except ValueError as e:
        sys.exit(str(e))
    from robot.mapping import find_session
    session = find_session(graph["session"])
    if session is None:
        sys.exit(f"session {graph['session']} not found in ~/maps")
    session = Path(session)
    slug = "".join(ch if ch.isalnum() else "_" for ch in lm["label"].casefold()).strip("_")
    out = a.out.expanduser() if a.out else session / "labels" / "rays" / f"{lm['id']}_{slug}"
    if out.exists():
        if not a.force:
            sys.exit(f"{out} exists: --force replaces it, --out picks another folder")
        if not (out / "rays.json").exists():
            sys.exit(f"{out} is not a render_rays folder; not replacing it")
        shutil.rmtree(out)
    out.mkdir(parents=True)
    cfg = yaml.safe_load(a.config.read_text())
    sem_cfg, _ = landmarkreview._setup()
    sights = sightings_of(graph, lm)
    rs = landmarkreview.rays(graph, sights)
    if not rs:
        sys.exit(f"{lm['id']}: no sighting with a frame pose in the graph")
    an = analyse(graph, lm, rs, sem_cfg)
    places = an["places"]
    colors = {p: PALETTE[i % len(PALETTE)] for i, p in enumerate(places)}
    view_graph, _ = rmv.reviewed(graph)
    left = draw_map(view_graph, lm, rs, an, cfg, colors)
    right = draw_panel(lm, an, sem_cfg, colors, cfg["height"], graph.get("version"))
    fig = Image.new("RGBA", (1920, cfg["height"]))
    fig.paste(left, (0, 0))
    fig.paste(right, (MAP_W, 0))
    fig.convert("RGB").save(out / "rays.png")
    n = crops(session, sights, rs, colors, out)
    report = {"landmark": {k: lm.get(k) for k in ("id", "label", "x_mm", "y_mm", "uncertainty_mm", "review",
                                                  "position_method", "merge_fit", "position_before_merge")},
              "graph": str(a.graph.expanduser().resolve()), "graph_version": graph.get("version"),
              "session": str(session), "summary": summary_lines(lm, an, sem_cfg),
              "min_crossing_deg": sem_cfg["min_crossing_deg"], "bearing_sigma_deg": sem_cfg["bearing_sigma_deg"],
              **{k: v for k, v in an.items() if k != "seen_from_deg"},
              "sightings_without_ray": len(sights) - len(rs), "crops": n}
    (out / "rays.json").write_text(json.dumps(report, indent=2, default=float) + "\n")
    for line in report["summary"]:
        print(line)
    print(f"figure: {out / 'rays.png'}\ncrops: {out / 'crops.jpg'} ({n})")


if __name__ == "__main__":
    main()
