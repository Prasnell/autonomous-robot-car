"""Landmark review (2026-11-23): Prasad's decisions on the house graph's landmarks, and the graph rebuilt from them.

The VLM labels (stage 6) include things that are not there (living room: no desk, no potted plant; the "armchair" is
probably the couch). pi/tools/landmark_review.py serves a page that shows every landmark with its crops and its spot
on the map; each decision lands in the session's reviewed-labels file:

    ~/maps/<session>/landmark_review.json   (schema landmark_review/1)
    {"schema", "session", "graph_version", "updated",
     "decisions": {<landmark id>: {"action": "keep" | "rename" | "merge" | "exclude", "label": <rename>,
                                   "into": <merge target id>, "role": "destination" (keep or rename only:
                                   go_to_landmark yes, find_ball no), "zone": <zone id override>, "time"}}}

apply() rebuilds a graph from the live one and the decisions. Nothing recorded is deleted: every landmark stays in
the graph with review = keep, rename, merged or exclude (or none, undecided); a rename keeps the recorded label in
recorded_label; a merge re-triangulates the target from every member's panorama sightings (robot/labeling.py
triangulate, the stage 6 rays; the best consistent group of rays when they do not all agree; the inverse-variance
mean of the positions when no group triangulates), records it in merge_fit and lists the merged ids in merged_from
(the merged one keeps its own position, review merged, merged_into). A kept landmark whose position is triangulated
within the stage 6 uncertainty limit (exit_criteria s6_labels) is no longer low-confidence: Prasad confirmed it. graph["review"] marks the graph
as reviewed: robot/navigation.py landmarks() then lists only kept and renamed landmarks (find_ball and go_to_landmark
take theirs from it), so an undecided landmark is not a target until it is kept.

Sightings (2026-11-23, evening; a "cabinet" landmark mixed the living room's room divider seen from p05 with the
cabinet beside the fireplace seen from p15): review["sightings"] = {"<landmark id>/<source_frames index>":
{"action": "drop"} | {"action": "move", "to": <landmark id>}}, review["new_landmarks"] = {"r001": {"label"}} for
sightings moved to a landmark of their own. Every landmark whose sightings changed is re-triangulated from what it
has now (review_sightings, merge_fit); its recorded source_frames stay as they were. flags() lists kept landmarks
whose sightings come from places in different zones or whose rays do not agree.
"""
import copy
import math
from pathlib import Path

import yaml

SCHEMA = "landmark_review/1"
FILE = "landmark_review.json"
ACTIONS = ("keep", "rename", "merge", "exclude")
CONFIG = Path(__file__).resolve().parents[1] / "config" / "landmark_review.yaml"


def load_config(path=None):
    cfg = yaml.safe_load(Path(path or CONFIG).read_text())
    if not isinstance(cfg.get("key_terms"), list) or not all(isinstance(t, str) and t for t in cfg["key_terms"]):
        raise ValueError("landmark_review key_terms must be a list of nonempty strings")
    for key in ("far_sighting_mm", "ray_disagree_mm"):
        if type(cfg.get(key)) not in (int, float) or cfg[key] <= 0:
            raise ValueError(f"landmark_review {key} must be a positive number")
    if not isinstance(cfg.get("http_port"), int) or not 1024 <= cfg["http_port"] <= 65535:
        raise ValueError("landmark_review http_port must be a port number from 1024")
    return cfg


def empty(graph):
    return {"schema": SCHEMA, "session": graph.get("session"), "graph_version": graph.get("version"),
            "updated": None, "decisions": {}}


def recorded_label(lm):
    return lm.get("recorded_label", lm["label"])


def check_decision(graph, lid, d, extra_ids=()):
    """The decision cleaned up, or ValueError. extra_ids: the review's new landmarks."""
    ids = {lm["id"] for lm in graph["landmarks"]} | set(extra_ids)
    if lid not in ids:
        raise ValueError(f"no landmark {lid!r}")
    if not isinstance(d, dict) or d.get("action") not in ACTIONS:
        raise ValueError(f"action must be one of {', '.join(ACTIONS)}")
    out = {"action": d["action"]}
    if d["action"] == "rename":
        label = " ".join(str(d.get("label") or "").split())
        if not label or len(label) > 60:
            raise ValueError("a rename needs a label of 1 to 60 characters")
        out["label"] = label
    if d["action"] == "merge":
        into = d.get("into")
        if into not in ids or into == lid:
            raise ValueError("a merge needs another landmark's id in into")
        out["into"] = into
    if d.get("role") not in (None, "", "hiding_spot", "destination"):
        raise ValueError("role must be hiding_spot or destination")
    if d.get("role") == "destination":
        if d["action"] not in ("keep", "rename"):
            raise ValueError("only a kept or renamed landmark can be a destination")
        out["role"] = "destination"
    if d.get("zone"):
        if d["action"] not in ("keep", "rename"):
            raise ValueError("only a kept or renamed landmark takes a zone")
        if d["zone"] not in {z["id"] for z in graph.get("zones", [])}:
            raise ValueError(f"no zone {d['zone']!r}")
        out["zone"] = d["zone"]
    return out


def sighting_key(lid, k):
    """A recorded sighting's key in the review file: the landmark it was recorded under and its source_frames index."""
    return f"{lid}/{k}"


def check_sighting(graph, review, key, d):
    """A sighting edit cleaned up, or ValueError. d: {"action": "drop"} | {"action": "move", "to": <landmark id or
    a new landmark id>} | {"action": "move", "new_label": <label>} (makes a new landmark) | None (back as recorded)."""
    lid, _, k = str(key).partition("/")
    lm = next((l for l in graph["landmarks"] if l["id"] == lid), None)
    if lm is None or not k.isdigit() or not 0 <= int(k) < len(lm.get("source_frames", [])):
        raise ValueError(f"no sighting {key!r}")
    if not isinstance(d, dict) or d.get("action") not in ("drop", "move"):
        raise ValueError("a sighting's action must be drop or move")
    if d["action"] == "drop":
        return {"action": "drop"}
    ids = {l["id"] for l in graph["landmarks"]} | set(review.get("new_landmarks", {}))
    if d.get("new_label"):
        label = " ".join(str(d["new_label"]).split())
        if len(label) > 60:
            raise ValueError("a new landmark's label is 1 to 60 characters")
        return {"action": "move", "new_label": label}
    if d.get("to") not in ids or d.get("to") == lid:
        raise ValueError("a move needs another landmark's id in to")
    return {"action": "move", "to": d["to"]}


def sightings(graph, review):
    """{landmark id: [sighting]} after the review's sighting edits: each landmark's recorded sightings that were not
    dropped or moved, plus those moved to it (new landmarks included). A sighting: {"lm": recorded under, "k": its
    index there, "file", "point", "place"}. Recorded source_frames are never changed."""
    edits = review.get("sightings", {})
    out = {lid: [] for lid in review.get("new_landmarks", {})}
    for lm in graph["landmarks"]:
        out.setdefault(lm["id"], [])
        for k, sf in enumerate(lm.get("source_frames", [])):
            e = edits.get(sighting_key(lm["id"], k))
            to = lm["id"] if e is None else (e.get("to") if e["action"] == "move" else None)
            if to is not None:
                out.setdefault(to, []).append({"lm": lm["id"], "k": k, "file": sf["file"], "point": sf["point"],
                                               "place": sf.get("place")})
    return out


def edited(graph, review):
    """Landmark ids whose sightings the review changed (one dropped, moved out or moved in)."""
    out = set(review.get("new_landmarks", {}))
    for key, e in review.get("sightings", {}).items():
        out.add(key.partition("/")[0])
        if e["action"] == "move":
            out.add(e["to"])
    return out


_LENS = {}


def _setup():
    from robot import labeling, wheels
    from robot.lens import Lens
    if "cfg" not in _LENS:
        cfg = labeling.load_config()
        _LENS.update(cfg=cfg, lens=Lens(height_mm=wheels.camera_height_mm(cfg["wheel_set"])))
    return _LENS["cfg"], _LENS["lens"]


def rays(graph, sights):
    """The stage 6 observations (robot/labeling.py ray) of sightings, from the graph's frame poses."""
    from robot import labeling
    cfg, lens = _setup()
    frames = {f["file"]: (p["id"], f["pose"]) for p in graph["places"] for f in p.get("frames", [])}
    out = []
    for s in sights:
        if s["file"] not in frames:
            continue
        place, pose = frames[s["file"]]
        origin, direction, bearing = labeling.ray(s["point"], pose, lens)
        out.append({"origin": origin, "direction": direction, "bearing_deg": bearing, "place": place,
                    "file": s["file"], "point": s["point"], "landmark": s["lm"], "k": s["k"]})
    return out


def retriangulate(graph, sights, members=()):
    """One position from sightings of one thing: (x, y, uncertainty mm, method, rays used, rays in all). Every ray
    (triangulated_all), else associate's best consistent group (triangulated_group), else the largest subset that
    triangulates (triangulated_subset, best_subset), else, with the sightings as
    recorded, the members' inverse-variance mean (weighted_mean), else stage 6's single-view estimate along the rays
    (single_view_estimate). None without a ray or a member."""
    from robot import labeling
    import numpy as np
    cfg, _ = _setup()
    rs = rays(graph, sights)
    fit = labeling.triangulate(rs, cfg) if rs else None
    if fit is not None:
        return float(fit[0][0]), float(fit[0][1]), float(fit[1]), "triangulated_all", len(rs), len(rs)
    groups = [gr for gr in labeling.associate(rs, cfg) if gr[2] == "triangulated"] if rs else []
    if groups:
        rows, (pos, unc), _ = groups[0]          # associate's best group first: most places, most rays
        return float(pos[0]), float(pos[1]), float(unc), "triangulated_group", len(rows), len(rs)
    best = best_subset(rs, cfg)
    if best is not None:
        rows, (pos, unc) = best
        return float(pos[0]), float(pos[1]), float(unc), "triangulated_subset", len(rows), len(rs)
    pts = [m for m in members if math.isfinite(m["x_mm"]) and math.isfinite(m["y_mm"])]
    if pts:
        ws = [1 / max(50.0, m.get("uncertainty_mm") or 1000.0) ** 2 for m in pts]
        x = sum(w * m["x_mm"] for w, m in zip(ws, pts)) / sum(ws)
        y = sum(w * m["y_mm"] for w, m in zip(ws, pts)) / sum(ws)
        return x, y, 1 / math.sqrt(sum(ws)), "weighted_mean", 0, len(rs)
    if rs:
        pos = np.mean([r["origin"] + cfg["single_range_mm"] * r["direction"] for r in rs], axis=0)
        return float(pos[0]), float(pos[1]), float(cfg["single_uncertainty_mm"]), "single_view_estimate", len(rs), len(rs)
    return None


SUBSET_MAX_RAYS = 14            # best_subset tries every subset up to this many rays (2^14 small fits)


def best_subset(rs, cfg):
    """The largest subset of rays that triangulates (most places, then most rays, then the smallest uncertainty):
    (rays, (position, uncertainty)) or None. associate() grows a seed pair with every ray near it and gives up when
    the grown set fails, which a weak ray can cause (2026-11-23: a cabinet without its p05 sighting, p15 and p08
    triangulate, p07 spoils the set)."""
    import itertools
    from robot import labeling
    if len(rs) > SUBSET_MAX_RAYS or len({r["place"] for r in rs}) < 2:
        return None
    best = None
    for n in range(len(rs), 1, -1):
        for sub in itertools.combinations(rs, n):
            if len({r["place"] for r in sub}) < 2:
                continue
            fit = labeling.triangulate(list(sub), cfg)
            if fit is None:
                continue
            score = (len({r["place"] for r in sub}), n, -fit[1])
            if best is None or score > best[0]:
                best = (score, list(sub), fit)
        if best is not None and best[0][1] == n:
            break                       # nothing smaller can have more rays
    return None if best is None else (best[1], best[2])


def merge_target(decisions, lid):
    """Where a chain of merges ends (a into b, b into c: c), or None for a loop."""
    seen = set()
    while decisions.get(lid, {}).get("action") == "merge":
        if lid in seen:
            return None
        seen.add(lid)
        lid = decisions[lid]["into"]
    return lid


POSITION = ("x_mm", "y_mm", "uncertainty_mm", "position_method", "conf", "low_confidence")


def apply(graph, review, file=None, time=None):
    """The graph with the review applied (a copy). ValueError for a merge loop or a merge into an excluded one."""
    g = copy.deepcopy(graph)
    decisions = review.get("decisions", {})
    g["landmarks"] = [lm for lm in g["landmarks"] if lm.get("source") != "review"]     # made by an earlier review
    by_id = {lm["id"]: lm for lm in g["landmarks"]}
    for lm in g["landmarks"]:
        lm["label"] = recorded_label(lm)
        lm.pop("recorded_label", None)
        if "recorded_zone" in lm:
            lm["zone"] = lm.pop("recorded_zone")
        for key in POSITION:
            if key in lm.get("recorded", {}):
                lm[key] = lm["recorded"][key]
        for k in ("review", "merged_into", "merged_from", "position_before_merge", "merge_fit", "role", "recorded",
                  "review_sightings"):
            lm.pop(k, None)
    for nid, nl in review.get("new_landmarks", {}).items():       # landmarks Prasad made from moved sightings
        lm = {"id": nid, "label": nl["label"], "kind": "fixed", "source": "review", "conf": 0.7,
              "low_confidence": False, "x_mm": float("nan"), "y_mm": float("nan"), "uncertainty_mm": None,
              "position_method": None, "seen_from": [], "source_frames": []}
        g["landmarks"].append(lm)
        by_id[nid] = lm
    merges = {}
    for lid, d in decisions.items():
        lm = by_id.get(lid)
        if lm is None:
            continue
        a = d["action"]
        if a == "rename":
            lm["recorded_label"], lm["label"] = lm["label"], d["label"]
        if d.get("role"):
            lm["role"] = d["role"]
        if d.get("zone"):
            lm["recorded_zone"], lm["zone"] = lm.get("zone"), d["zone"]
        if a == "merge":
            into = merge_target(decisions, lid)
            if into is None:
                raise ValueError(f"merge loop through {lid}")
            if decisions.get(into, {}).get("action") == "exclude":
                raise ValueError(f"{lid} merges into {into}, which is excluded")
            lm["review"], lm["merged_into"] = "merged", into
            merges.setdefault(into, []).append(lid)
        else:
            lm["review"] = a
    for nid in review.get("new_landmarks", {}):
        by_id[nid].setdefault("review", "keep")
    sights = sightings(g, review)
    changed = edited(g, review)
    limit = None
    for lid in sorted(set(merges) | changed):
        t = by_id.get(lid)
        if t is None or t.get("review") == "merged":
            continue
        ids = merges.get(lid, [])
        if t.get("review") is None and ids:
            t["review"] = "keep"            # a merge target is kept
        members = [t] + [by_id[i] for i in ids]
        mine = [s for m in members for s in sights.get(m["id"], [])]
        as_recorded = not (changed & {m["id"] for m in members})
        fit = retriangulate(g, mine, members if as_recorded else ())
        t["recorded"] = {k: t.get(k) for k in POSITION}
        t["review_sightings"] = [{"lm": s["lm"], "k": s["k"]} for s in mine]
        if fit is None:
            t["merge_fit"] = {"method": "none", "rays_used": 0, "rays": 0}
            continue
        x, y, unc, method, used, n = fit
        if math.isfinite(t["x_mm"]):
            t["position_before_merge"] = [t["x_mm"], t["y_mm"]]
        t["x_mm"], t["y_mm"], t["uncertainty_mm"] = x, y, unc
        t["merge_fit"] = {"method": method, "rays_used": used, "rays": n}
        t["conf"] = max(m.get("conf", 0) for m in members)
        t["position_method"] = "triangulated" if method.startswith("triangulated") else method
        if method.startswith("triangulated"):
            if limit is None:
                from robot import labeling
                limit = labeling.uncertainty_limit()
            if unc <= limit and t.get("low_confidence"):
                t["low_confidence"] = False         # confirmed by the review and placed within the stage 6 limit
                from robot import navigation
                t["conf"] = max(t["conf"], navigation.load()["high_confidence"])
        elif method == "single_view_estimate" and t.get("source") == "review":
            t["low_confidence"] = True
        if t.get("source") == "review" and not t.get("zone"):
            t["zone"] = zone_of(g, t)               # the nearest place's zone (a low-confidence one needs it)
        if ids:
            t["merged_from"] = sorted(ids)
        t["seen_from"] = sorted({s["place"] for s in mine if s.get("place")})
    g["landmarks"] = [lm for lm in g["landmarks"] if lm.get("source") != "review" or math.isfinite(lm["x_mm"])]
    counts = {a: 0 for a in ("keep", "rename", "merged", "exclude", "undecided")}
    for lm in g["landmarks"]:
        counts[lm.get("review") or "undecided"] += 1
    g["review"] = {"file": str(file) if file else None, "time": time, "graph_version": graph.get("version"),
                   "counts": counts}
    return g


IN_USE = ("keep", "rename")


def place_zones(graph):
    return {p: z["id"] for z in graph.get("zones", []) for p in z.get("places", [])}


def flags(built, original, review, cfg):
    """Kept landmarks whose sightings may be of more than one object, for Prasad to check their crops. Per sighting
    (its ray against the landmark's position now): seen from a place in another zone more than far_sighting_mm away
    (2026-11-23: a "cabinet" by the fireplace had a sighting from p05 in the living room, 6.6 m off, of the room
    divider on the same bearing: a ray alone agrees), its ray more than ray_disagree_mm off the position, or the
    position behind the camera; per landmark: rays from two or more places that do not triangulate together.
    [{id, label, zone, reasons, suspects: [{key, place, zone, range_mm, off_mm, why}], sightings}]."""
    import numpy as np
    from robot import labeling
    zones = {z["id"]: z["name"] for z in built.get("zones", [])}
    pz = place_zones(built)
    sights = sightings(original, review)
    out = []
    for lm in built["landmarks"]:
        if lm.get("review") not in IN_USE or not (math.isfinite(lm["x_mm"]) and math.isfinite(lm["y_mm"])):
            continue
        mine = sights.get(lm["id"], []) + [s for m in lm.get("merged_from", []) for s in sights.get(m, [])]
        rs = rays(built, mine)
        lz = zone_of(built, lm)
        pos = np.array([lm["x_mm"], lm["y_mm"]])
        suspects = []
        for r in rs:
            v = pos - r["origin"]
            rng = float(v @ r["direction"])
            off = abs(float(r["direction"][0] * v[1] - r["direction"][1] * v[0]))
            z = pz.get(r["place"])
            why = []
            if z != lz and rng > cfg["far_sighting_mm"]:
                why.append(f"from {r['place']} in the {zones.get(z, 'no zone')}, {rng / 1000:.1f} m away")
            if off > cfg["ray_disagree_mm"]:
                why.append(f"its ray passes {off:.0f} mm from the position")
            if rng <= 0:
                why.append("the position is behind this camera")
            if why:
                suspects.append({"key": sighting_key(r["landmark"], r["k"]), "place": r["place"],
                                 "zone": zones.get(z, "no zone"), "range_mm": round(rng), "off_mm": round(off),
                                 "why": "; ".join(why)})
        reasons = [f"{s['key']}: {s['why']}" for s in suspects]
        if len({r["place"] for r in rs}) >= 2 and labeling.triangulate(rs, _setup()[0]) is None:
            reasons.append("its rays do not triangulate together (weak or inconsistent geometry)")
        if reasons:
            out.append({"id": lm["id"], "label": lm["label"], "zone": zones.get(lz), "reasons": reasons,
                        "suspects": suspects, "sightings": len(mine)})
    return out


def zone_of(graph, lm):
    """A landmark's zone id: its own, a contains edge, else the nearest place's zone (as navigation does)."""
    if lm.get("zone"):
        return lm["zone"]
    membership = {e["to"]: e["from"] for e in graph.get("edges", []) if e["kind"] == "contains"}
    if lm["id"] in membership:
        return membership[lm["id"]]
    if graph.get("places") and math.isfinite(lm["x_mm"]) and math.isfinite(lm["y_mm"]):
        p = min(graph["places"], key=lambda p: math.dist(p["pose"][:2], (lm["x_mm"], lm["y_mm"])))
        return membership.get(p["id"])
    return None


def is_key(lm, cfg):
    label = recorded_label(lm).casefold()
    return any(t.casefold() in label for t in cfg["key_terms"])
