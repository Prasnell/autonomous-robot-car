#!/usr/bin/env python3
"""Check Stage 8 floor measurements from docs/stage8_find_test_sheet.md.

A row per find_ball: `target`, the complete control `result`, `ball_middle_third` (the result's `frame`, taken at the
approach's measuring point: the ball in its middle third, true or false) and `stopped`. From 2026-11-21 the frame is
the only floor check: `tyre_gap_mm` (a tape, front tyres to the ball after the wiggle) and `heard_chime` are judged
only when a row has them. Tier 0, the dock gap and the graph sighting come from the result. 2026-11-23: the search
may start with the watch's look (the drive stopped on a ball seen on the way), looks after going round something on
the line to the ball do not count against search_looks_max, and the celebration may be a smaller wiggle or none."""
import argparse
import json
import math
from pathlib import Path

import yaml

CRITERIA = Path(__file__).resolve().parents[1] / "config" / "exit_criteria.yaml"


def check(data, cfg=None):
    if cfg is None:
        cfg = yaml.safe_load(CRITERIA.read_text())["s8_find"]
    rows = data["runs"]
    checks = []
    for target in cfg["required_targets"]:          # a list: any one of them
        names = target if isinstance(target, list) else [target]
        checks.append((f"{' or '.join(names)} setup recorded", any(row["target"] in names for row in rows)))
    for i, row in enumerate(rows, 1):
        result = row["result"]
        prefix = f"run {i} {row['target']}"

        def add(name, passed):
            checks.append((f"{prefix} {name}", bool(passed)))

        def in_range(value, lo, hi):
            return type(value) in (int, float) and math.isfinite(value) and lo <= value <= hi

        reported = result.get("dock_gap_mm")
        lo, hi = cfg["dock_gap_min_mm"], cfg["dock_gap_max_mm"]
        add("docked", result["found"] is True and result["why"] == "docked")
        if "tyre_gap_mm" in row:
            measured = row["tyre_gap_mm"]
            add("dock gap", in_range(measured, lo, hi) and in_range(reported, lo, hi)
                and abs(measured - reported) <= cfg["dock_error_max_mm"])
        else:
            add("dock gap", in_range(reported, lo, hi))
        add("elapsed", in_range(result["elapsed_ms"], 1, cfg["elapsed_max_s"] * 1000))
        looks, pivots = result["looks"], result["pivots"]
        # a look that saw the ball with the car not level (level false) is followed by one creep and a look: it does
        # not count against search_looks_max
        level_looks = sum(1 for look in looks if look.get("level") is False)
        # 2026-11-23: a look after going round something on the line to the ball (after_reposition) does not count
        # either; the search starts ahead, or with the watch's look where the drive stopped on a ball seen on the way
        extra = sum(1 for look in looks if look["where"] == "after_reposition")
        # from 2026-11-22 every search look is taken (ahead, left, right) before facing the best sighting, so an
        # earlier look may see the ball; the last (facing, after a level creep, or a resumed approach's) must
        add("looks", 1 <= len(looks) - level_looks - extra <= cfg["search_looks_max"]
            and looks[0]["where"] in ("ahead", "watch") and looks[-1]["seen"] is True)
        degrees = [p.get("turned_deg") for p in pivots]
        add("pivot travel", result["pivot_count"] == len(pivots)
            and all(in_range(d, -360, 390) for d in degrees)
            and in_range(result["total_pivot_deg"], 0, cfg["total_pivot_max_deg"])
            and abs(result["total_pivot_deg"] - sum(map(abs, degrees))) <= 0.1)
        add("centred", row["ball_middle_third"] is True and bool(result.get("frame")))
        # 2026-11-23: a wiggle the ToF or a landmark beside the car does not clear shrinks (wiggle_small) or is
        # left out (no_room); the tune and the words play either way
        add("celebration", result["celebration"] in ("wiggle", "wiggle_small", "no_room")
            and row.get("heard_chime", True) is True)
        add("graph sighting", result["sighting_written"] is True)
        add("stopped", row["stopped"] is True and in_range(result.get("tier0"), 0, cfg["tier0_max"]))
    return checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path)
    args = parser.parse_args()
    try:
        checks = check(json.loads(args.measurements.read_text()))
    except (ValueError, OSError, TypeError, KeyError) as e:
        print(f"FAIL measurements: {e}")
        return 1
    for name, passed in checks:
        print(f"{'PASS' if passed else 'FAIL'} {name}")
    return int(not all(passed for _, passed in checks))


if __name__ == "__main__":
    raise SystemExit(main())
