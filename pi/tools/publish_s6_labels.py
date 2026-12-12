#!/usr/bin/env python3
"""Publish a reviewed stage 6 candidate into the live house graph. Never moves the car or talks to robotd.

    python3 pi/tools/publish_s6_labels.py <run or rebuild folder, or its house_graph_candidate.json> [--dry-run]
        [--replace-places]

Refuses unless: robotd is down; the candidate is real (not synthetic) and was built from exactly the live graph
(the run's source_graph.json equals the live file, same session, live version + 1); the live graph has no zones or
landmarks yet; everything but zones, landmarks, the sees / contains edges and the labeling record is unchanged; and
check_s6_labels.py gives no FAIL (a known limit's WARN is fine). Then it backs the whole state folder up to
<backups>/<YYYYMMDD-HHMM>-before-s6-publish and writes the graph with housegraph.Store (version + 1, atomic).

--replace-places (off by default): the candidate was built on the stage 5 pose-graph correction of the live graph's
own session (label_session.py --corrected). Its source_graph.json must be that: same session, schema, frame, loop
closure and ball sightings as live, the same place ids, every place's pose_raw equal to the live pose, and a
correction record. The candidate is then compared with its source instead of live, and the corrected places, trail
edges, tags, anchor_sessions and correction are published with the semantics. labeling.published.replace_places
records the live version replaced and each place's shift.
"""
import argparse
import copy
import json
import math
import shutil
import stat
import subprocess
import sys
from datetime import datetime
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import housegraph  # noqa: E402
from tools.check_s6_labels import check, verdicts  # noqa: E402

KEEP = ("schema", "frame", "session", "places", "tags", "ball_sightings", "loop_closure", "trail", "anchor_sessions",
        "correction")
SEMANTIC_EDGES = ("sees", "contains")


def robotd_running():
    r = subprocess.run(["pgrep", "-f", r"robotd\.py"], capture_output=True, text=True)
    return [p for p in r.stdout.split() if p.strip()]


FIXED = ("schema", "frame", "session", "ball_sightings", "loop_closure")


def corrected_source_problems(live, source):
    """Why source_graph.json is not the pose-graph correction of the live graph's own places ([] when it is)."""
    out = [f"{k} of the corrected source differs from the live graph" for k in FIXED if source.get(k) != live.get(k)]
    if not source.get("correction"):
        out.append("the source has no correction record (not built with label_session.py --corrected)")
    if [p["id"] for p in source.get("places", [])] != [p["id"] for p in live["places"]]:
        out.append("the corrected source's place ids differ from the live graph")
    elif any(s.get("pose_raw") != p["pose"] for s, p in zip(source["places"], live["places"])):
        out.append("the corrected source's pose_raw is not the live place poses")
    return out


def place_shifts(live, g):
    return {p["id"]: round(math.hypot(q["pose"][0] - p["pose"][0], q["pose"][1] - p["pose"][1]))
            for p, q in zip(live["places"], g["places"])}


def problems(live, cand, source, replace_places=False):
    out = []
    if replace_places:
        out += corrected_source_problems(live, source)
        ref = source
    else:
        ref = live
        if source != live:
            out.append("the candidate was not built from the live graph (source_graph.json differs)")
    if cand.get("version") != live.get("version", 0) + 1:
        out.append(f"candidate version {cand.get('version')} is not live {live.get('version')} + 1")
    if live.get("zones") or live.get("landmarks") or any(e["kind"] in SEMANTIC_EDGES for e in live["edges"]):
        out.append("the live graph already has zones or landmarks")
    meta = cand.get("labeling") or {}
    if meta.get("synthetic") is not False:
        out.append("the candidate is synthetic or has no provenance")
    what = "its corrected source" if replace_places else "the live graph"
    for k in KEEP:
        if cand.get(k) != ref.get(k):
            out.append(f"{k} differs from {what}")
    if [e for e in cand["edges"] if e["kind"] not in SEMANTIC_EDGES] != ref["edges"]:
        out.append(f"the trail edges differ from {what}")
    extra = set(cand) - set(ref) - {"labeling"}
    if extra:
        out.append(f"unexpected top-level keys {sorted(extra)}")
    return out


def backup(state_dir, backups):
    dest = Path(backups) / (datetime.now().strftime("%Y%m%d-%H%M") + "-before-s6-publish")
    if dest.exists():
        raise SystemExit(f"publish_s6_labels: {dest} exists already")
    # Sockets (robotd.sock) cannot be copied and mean nothing in a backup.
    shutil.copytree(state_dir, dest, ignore=lambda d, names: [n for n in names
                    if stat.S_ISSOCK((Path(d) / n).lstat().st_mode)])
    return dest


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("candidate", type=Path)
    ap.add_argument("--state-dir", type=Path, default=Path.home() / "robot_state")
    ap.add_argument("--backups", type=Path, default=Path.home() / "robot_state_backups")
    ap.add_argument("--dry-run", action="store_true", help="all checks, no backup and no write")
    ap.add_argument("--replace-places", action="store_true",
                    help="also publish the corrected places, trail, tags and correction of the live session")
    args = ap.parse_args(argv)
    run = args.candidate if args.candidate.is_dir() else args.candidate.parent
    cand = json.loads((run / "house_graph_candidate.json").read_text())
    source = json.loads((run / "source_graph.json").read_text())
    store = housegraph.Store(args.state_dir)
    live = store.load()
    if live is None:
        raise SystemExit(f"publish_s6_labels: no {store.path}")
    if robotd_running():
        raise SystemExit("publish_s6_labels: robotd is running; stop it first (the graph is robotd's file)")
    bad = problems(live, cand, source, args.replace_places)
    criteria = yaml.safe_load((Path(__file__).resolve().parents[1] / "config/exit_criteria.yaml")
                              .read_text())["s6_labels"]
    results = verdicts(check(cand, criteria), criteria, cand.get("session"))
    for word, name in results:
        print(f"{word} {name}")
    bad += [f"checker FAIL: {name}" for word, name in results if word == "FAIL"]
    if bad:
        for b in bad:
            print("REFUSED: " + b)
        return 1
    base = source if args.replace_places else live
    g = copy.deepcopy(base)
    g["version"] = live["version"]
    g["zones"], g["landmarks"] = cand["zones"], cand["landmarks"]
    g["edges"] = base["edges"] + [e for e in cand["edges"] if e["kind"] in SEMANTIC_EDGES]
    published = {"time": housegraph.now_iso(), "from": str(run.resolve()),
                 "warn": [name for word, name in results if word == "WARN"]}
    if args.replace_places:
        shifts = place_shifts(live, g)
        published["replace_places"] = {"replaced_version": live["version"], "geometry": "stage 5 pose-graph correction",
                                       "correction_file": g["correction"].get("file"), "shift_mm": shifts,
                                       "max_shift_mm": max(shifts.values(), default=0)}
    g["labeling"] = dict(cand["labeling"], published=published)
    summary = {"session": g["session"], "version": f"{live['version']} -> {live['version'] + 1}",
               "zones": len(g["zones"]), "landmarks": len(g["landmarks"]),
               "edges_added": {k: sum(e["kind"] == k for e in g["edges"]) for k in SEMANTIC_EDGES},
               "replace_places": args.replace_places}
    if args.dry_run:
        print("DRY RUN, nothing written: " + json.dumps(summary))
        return 0
    dest = backup(args.state_dir, args.backups)
    written, _ = store.write(g)
    again = store.load()
    assert again["version"] == written["version"] and again["places"] == base["places"]
    print(f"backup {dest}")
    print(f"wrote {store.path}: " + json.dumps(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
