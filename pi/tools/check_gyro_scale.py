#!/usr/bin/env python3
"""Gyro scale check (docs/gyro_scale_ball_range_test_sheet.md part A): one Check drive with the saved gyro scale
(fw 2.4.4 IMU SCALE) and live anchors off, against the baseline Check drive of 2026-11-14 (also anchors off, gyro
scale 1.0). PASS or FAIL per criterion; thresholds and the baseline in pi/config/exit_criteria.yaml gyro_scale. The
measures are check_s5_validation.py's, on robotd's own poses as recorded (no offline correction).

Criteria:
  firmware        the drive's robotd run saw HELLO fw min_fw or later with gscale= the scale under test
  same route      the trail within route_len_frac of the baseline's length, at least min_home_visits to tag 10
  heading         loop closure heading at tag 10 at most loop_closure_max_deg, and no worse than the baseline's
  loop closure    loop closure distance no worse than the baseline's (reported with both)
  repeat passes   p90 separation of the repeat passes no worse than the baseline's

One drive against one drive: a PASS says the scale did not hurt and the heading closed within the mark, not that
0.994 is proven. A FAIL by a little with the rest PASS: say which, with the numbers.

Usage:
  python3 pi/tools/check_gyro_scale.py                  # the newest Check drive
  python3 pi/tools/check_gyro_scale.py 20261116-090000  # a session id or folder
"""

import argparse
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
from robot import housegraph, mapcorrect, mapping  # noqa: E402
from robot.tags import stand_ins  # noqa: E402
from check_s5_validation import Report  # noqa: E402

CRITERIA = HERE.parent / "config" / "exit_criteria.yaml"


def measures(sess):
    """{length_m, visits, loop (housegraph.loop_closure), sep (mapcorrect.separation)} of a loaded session."""
    info = sess["info"]
    cfg = dict(mapping.DEFAULTS, **{k: v for k, v in (info.get("config") or {}).items() if k in mapping.DEFAULTS})
    cfg.update({k: v for k, v in mapping.load().items() if k.startswith(("pg_", "overlap_"))})
    home = info.get("home_tag", stand_ins()[0])
    trail = sorted(sess["trail"], key=lambda r: r["t"])
    home_rows = [r for r in sess["sightings"] if r["id"] == home]
    return {"length_m": housegraph.cumulative(trail)[-1] / 1000 if trail else 0.0,
            "visits": len(mapcorrect.visits(home_rows, cfg["visit_gap_s"])) if home_rows else 0,
            "loop": housegraph.loop_closure(sess, cfg, home),
            "sep": mapcorrect.separation([r["t"] for r in trail], [(r["x"], r["y"], r["h"]) for r in trail], cfg)}


def run_meta(sess, runs_dir=None):
    run = sess["info"].get("run_id")
    d = Path(sess["info"].get("run_dir") or (Path(runs_dir or Path.home() / "runs") / str(run)))
    try:
        return json.loads((d / "meta.json").read_text())
    except (OSError, ValueError):
        return {}


def fw_at_least(fw, want):
    def num(v):
        try:
            return tuple(int(x) for x in str(v).split("-")[0].split("."))
        except ValueError:
            return (0,)
    return num(fw) >= num(want)


def judge(new, base, meta, crit):
    rep = Report()
    fw, gs = meta.get("esp32_fw"), meta.get("esp32_gyro_scale")
    rep.add("firmware", fw_at_least(fw, crit["min_fw"]) and gs is not None and abs(gs - crit["scale"]) < 5e-5,
            f"fw {fw}, gscale {gs} (need fw {crit['min_fw']} or later, gscale {crit['scale']})")
    ratio = new["length_m"] / base["length_m"] if base["length_m"] else 0
    rep.add("same route", abs(ratio - 1) <= crit["route_len_frac"] and new["visits"] >= crit["min_home_visits"],
            f"{new['length_m']:.1f} m against {base['length_m']:.1f} m ({ratio:.0%}), {new['visits']} visits to tag 10 "
            f"(need within {crit['route_len_frac']:.0%}, {crit['min_home_visits']} visits)")
    ln, lb = new["loop"], base["loop"]
    if not ln.get("reported"):
        rep.add("heading", False, f"no loop closure: {ln.get('why')}")
        rep.add("loop closure", False, f"no loop closure: {ln.get('why')}")
    else:
        rep.add("heading", abs(ln["dh_deg"]) <= crit["loop_closure_max_deg"] and abs(ln["dh_deg"]) <= abs(lb["dh_deg"]),
                f"{ln['dh_deg']:+.1f} deg after {ln['loop_mm'] / 1000:.1f} m; baseline {lb['dh_deg']:+.1f} deg after "
                f"{lb['loop_mm'] / 1000:.1f} m (need at most {crit['loop_closure_max_deg']} deg and no worse)")
        rep.add("loop closure", ln["dist_mm"] <= lb["dist_mm"],
                f"{ln['dist_mm']} mm (dx {ln['dx_mm']}, dy {ln['dy_mm']}); baseline {lb['dist_mm']} mm "
                f"(dx {lb['dx_mm']}, dy {lb['dy_mm']}) (need no worse)")
    sn, sb = new["sep"], base["sep"]
    rep.add("repeat passes", bool(sn.get("n")) and sn["p90_mm"] <= sb["p90_mm"],
            (f"p90 {sn['p90_mm']} mm, median {sn['median_mm']} mm over {sn['length_m']} m" if sn.get("n")
             else "no repeat passes") + f"; baseline p90 {sb['p90_mm']} mm, median {sb['median_mm']} mm (need no worse)")
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("session", nargs="?", help="a Check drive session folder or id (default: the newest)")
    ap.add_argument("--baseline", help="the baseline session (default: exit_criteria.yaml gyro_scale.baseline)")
    a = ap.parse_args(argv)
    crit = yaml.safe_load(CRITERIA.read_text())["gyro_scale"]
    d = mapping.find_session(a.session, kinds=None if a.session else ("check",))
    b = mapping.find_session(a.baseline or str(crit["baseline"]))
    if d is None or b is None:
        print("session not found: " + ("the Check drive" if d is None else f"baseline {a.baseline or crit['baseline']}"))
        return 1
    sess = mapping.load_session(d)
    rep = judge(measures(sess), measures(mapping.load_session(b)), run_meta(sess), crit)
    print(f"session {d}\nbaseline {b}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
