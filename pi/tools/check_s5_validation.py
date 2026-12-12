#!/usr/bin/env python3
"""Semantic stage 5 exit check (map validation, docs/map_validation_test_sheet.md): reads one Check drive session (a
mapping session of kind check, recorded with the anchors in map.json and live in robotd's pose filter) and prints PASS
or FAIL per criterion. Thresholds in pi/config/exit_criteria.yaml s5_validation; the measures are robot/mapcorrect.py's
on the session as recorded (robotd's own poses: what the anchors did live, no offline correction).

Criteria:
  anchors live     each id in anchors_live corrected the pose at least anchor_fixes_min times (trail fix rows)
  drive            the trail is at least min_trail_m long, with at least min_home_visits visits to the home tag
  loop closure     at the home tag on the last visit: robotd's pose against the tag, within loop_closure_max_mm and
                   loop_closure_max_deg
  repeat passes    at least min_repeat_m of repeat passes, 90% within separation_p90_max_mm
  anchor visits    each anchor's visits (its position from each visit's sightings on robotd's poses) within
                   visits_agree_max_mm of each other

Usage:
  python3 pi/tools/check_s5_validation.py                    # the newest Check drive (~/maps, then ~/runs/maps)
  python3 pi/tools/check_s5_validation.py 20261114-090400    # a session id or folder
"""

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from robot import housegraph, mapcorrect, mapping  # noqa: E402
from robot.tags import stand_ins  # noqa: E402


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


def analyze_dir(d, crit=None, home_id=None):
    return analyze_session(mapping.load_session(d), crit, home_id)


def analyze_session(sess, crit=None, home_id=None):
    """The criteria on a loaded session (mapping.load_session), or one rebuilt in memory with the same keys
    (pi/tools/replay_check_drive.py: the Check drive's own sightings on replayed poses)."""
    crit = crit or mapcorrect.load_criteria()
    info = sess["info"]
    cfg = dict(mapping.DEFAULTS, **{k: v for k, v in (info.get("config") or {}).items() if k in mapping.DEFAULTS})
    cfg.update({k: v for k, v in mapping.load().items() if k.startswith(("pg_", "overlap_"))})
    if home_id is None:
        home_id = info.get("home_tag", stand_ins()[0])
    rep = Report()
    fixes = {}
    for f in sess["fixes"]:
        fixes[f.get("src")] = fixes.get(f.get("src"), 0) + 1
    n = {i: fixes.get(f"tag{i}", 0) for i in crit["anchors_live"]}
    rep.add("anchors live", all(v >= crit["anchor_fixes_min"] for v in n.values()),
            ", ".join(f"tag {i}: {v} corrections" for i, v in n.items()) + f" (need {crit['anchor_fixes_min']} each)")
    trail = sorted(sess["trail"], key=lambda r: r["t"])
    length = housegraph.cumulative(trail)[-1] / 1000 if trail else 0
    home_rows = [r for r in sess["sightings"] if r["id"] == home_id]
    nv = len(mapcorrect.visits(home_rows, cfg["visit_gap_s"])) if home_rows else 0
    rep.add("drive", length >= crit["min_trail_m"] and nv >= crit["min_home_visits"],
            f"{length:.1f} m (need {crit['min_trail_m']}), {nv} visits to tag {home_id} (need {crit['min_home_visits']})")
    lc = housegraph.loop_closure(sess, cfg, home_id)
    rep.add("loop closure", lc.get("reported") and lc["dist_mm"] <= crit["loop_closure_max_mm"]
            and abs(lc["dh_deg"]) <= crit["loop_closure_max_deg"],
            (f"{lc['dist_mm']} mm (dx {lc['dx_mm']}, dy {lc['dy_mm']}), {lc['dh_deg']} deg after {lc['loop_mm'] / 1000:.1f} m"
             if lc.get("reported") else f"not reported: {lc.get('why')}")
            + f" (max {crit['loop_closure_max_mm']} mm, {crit['loop_closure_max_deg']} deg)")
    sep = mapcorrect.separation([r["t"] for r in trail], [(r["x"], r["y"], r["h"]) for r in trail], cfg)
    rep.add("repeat passes", sep.get("n") and sep["length_m"] >= crit["min_repeat_m"]
            and sep["p90_mm"] <= crit["separation_p90_max_mm"],
            (f"{sep['length_m']} m of repeat passes, median {sep['median_mm']} mm, p90 {sep['p90_mm']} mm"
             if sep.get("n") else "no repeat passes") + f" (need {crit['min_repeat_m']} m, p90 at most "
            f"{crit['separation_p90_max_mm']} mm)")
    parts, ok_all = [], True
    for i in crit["anchors_live"]:
        rows = [r for r in sess["sightings"] if r["id"] == i]
        va = mapcorrect.visit_agreement(rows, {id(r): (tuple(r["pose"]) if r.get("pose") else None) for r in rows}, cfg)
        d_ = va["max_disagree_mm"]
        ok = d_ is not None and d_ <= crit["visits_agree_max_mm"]
        ok_all &= ok
        parts.append(f"tag {i}: {len(va['visits'])} visits, " + (f"within {d_} mm" if d_ is not None else
                                                                  "fewer than 2 visits to compare"))
    rep.add("anchor visits", ok_all, "; ".join(parts) + f" (max {crit['visits_agree_max_mm']} mm)")
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("session", nargs="?", help="a session folder or id (default: the newest Check drive)")
    a = ap.parse_args(argv)
    d = mapping.find_session(a.session, kinds=None if a.session else ("check",))
    if d is None:
        print("no Check drive session found (Start a Check drive on the joystick page)")
        return 1
    rep = analyze_dir(d)
    print(f"session {d}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
