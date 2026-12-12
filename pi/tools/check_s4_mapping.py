#!/usr/bin/env python3
"""Semantic stage 4 exit check (the mapping drive): reads one mapping session folder (~/maps/<id>/, robot/mapping.py)
and prints PASS or FAIL per criterion. Thresholds in pi/config/exit_criteria.yaml (s4_mapping); the anchor estimate
uses the session's own mapping.yaml settings (session.json config), so a later edit does not change an old verdict.

Criteria:
  panoramas        at least min_panoramas complete panoramas (six frames each) in places.jsonl
  headings         every panorama frame within heading_tol_deg of its target (the gyro heading reached)
  trail gaps       no gap between trail pose rows over max_trail_gap_ms
  tags seen        each id in tags_seen sighted at least once
  anchors          each id in anchors_judged: an estimate within anchor_spread_mm and anchor_heading_spread_deg, from at
                   least anchor_min_sightings (anchor_min_heading_sightings for the heading)
  loop closure     reported (the drive came back to the home tag): the number is printed, not judged

Usage:
  python3 pi/tools/check_s4_mapping.py                         # the newest mapping session (~/maps, then ~/runs/maps)
  python3 pi/tools/check_s4_mapping.py 20261113-090000         # a session id, or its folder
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from robot import housegraph, mapping  # noqa: E402
from robot.tags import stand_ins  # noqa: E402

CRITERIA_FILE = HERE.parent / "config" / "exit_criteria.yaml"


class Report:
    def __init__(self):
        self.rows = []

    def add(self, name, ok, detail):
        self.rows.append((name, bool(ok), detail))

    @property
    def passed(self):
        return bool(self.rows) and all(ok for _, ok, _ in self.rows)

    def text(self):
        return "\n".join(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}" for name, ok, detail in self.rows)


def load_criteria(path=CRITERIA_FILE):
    return housegraph.load_criteria(path)


def analyze_dir(d, crit, home_id=None):
    sess = mapping.load_session(d)
    info = sess["info"]
    cfg = dict(mapping.DEFAULTS, **(info.get("config") or {}))
    rep = Report()
    places = [p for p in sess["places"] if len(p.get("frames", [])) == round(360 / cfg["pano_step_deg"])]
    rel = sum(p.get("frame") == "relative" for p in places)
    rep.add("panoramas", len(places) >= crit["min_panoramas"],
            f"{len(places)} complete (need {crit['min_panoramas']}); {rel} relative to their start heading; "
            f"{info.get('counts', {}).get('panoramas_cancelled', 0)} cancelled")
    errs = [(p["id"], f["k"], housegraph.wrap(f["heading_deg"] - f["target_deg"])) for p in places for f in p["frames"]]
    worst = max(errs, key=lambda e: abs(e[2]), default=None)
    bad = [e for e in errs if abs(e[2]) > crit["heading_tol_deg"]]
    rep.add("headings", errs and not bad, (f"worst {worst[2]:+.1f} deg ({worst[0]} frame {worst[1]}), "
                                           f"{len(bad)} of {len(errs)} over {crit['heading_tol_deg']}")
            if errs else "no panorama frames")
    gap, at = housegraph.gaps(sess["trail"])
    rep.add("trail gaps", sess["trail"] and gap <= crit["max_trail_gap_ms"],
            f"{len(sess['trail'])} pose rows, longest gap {gap} ms" + (f" at t={at}" if at else "")
            + f" (max {crit['max_trail_gap_ms']})")
    seen = {}
    for r in sess["sightings"]:
        seen[r["id"]] = seen.get(r["id"], 0) + 1
    missing = [i for i in crit["tags_seen"] if not seen.get(i)]
    rep.add("tags seen", not missing, ", ".join(f"{i}: {seen.get(i, 0)}" for i in crit["tags_seen"])
            + (f"; never seen: {missing}" if missing else ""))
    if home_id is None:
        home_id = info.get("home_tag", stand_ins()[0])
    est = housegraph.estimate_anchors(sess, cfg, crit, crit["anchors_judged"], home_id)
    parts, ok_all = [], True
    for i in crit["anchors_judged"]:
        e = est[i]
        ok_all &= bool(e["ok"])
        parts.append(f"{i}: " + (f"{e['spread_mm']:.0f} mm / {e['heading_spread_deg']} deg, n {e['n']}" if e.get("n")
                                 and e.get("heading_spread_deg") is not None else "-") + ("" if e["ok"] else f" ({e['why']})"))
    rep.add("anchors", ok_all, "; ".join(parts) + f" (limits {crit['anchor_spread_mm']} mm, "
            f"{crit['anchor_heading_spread_deg']} deg)")
    lc = housegraph.loop_closure(sess, cfg, home_id)
    rep.add("loop closure", lc.get("reported"), (f"reported: {lc['dist_mm']} mm (dx {lc['dx_mm']}, dy {lc['dy_mm']}), "
                                                 f"{lc['dh_deg']} deg after {lc['loop_mm'] / 1000:.1f} m, "
                                                 f"{lc['loop_s']} s") if lc.get("reported") else lc.get("why"))
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("session", nargs="?", help="a session folder or id (default: the newest full mapping session)")
    a = ap.parse_args(argv)
    d = mapping.find_session(a.session, kinds=None if a.session else ("map",))
    if d is None:
        print("no mapping session found")
        return 1
    rep = analyze_dir(d, load_criteria())
    print(f"session {d}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
