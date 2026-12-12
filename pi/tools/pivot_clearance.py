#!/usr/bin/env python3
"""Pivot clearance: how much closer the car's corners get to an obstacle ahead during a pivot in place.

The car is taken as its bounding box (full width, front-most and rear-most points), which is conservative: any
real corner is inside it. A skid-steer pivot turns about a point between the axles; it is taken as the midpoint,
then shifted forward by --shift mm as well (a forward shift makes the front corners sweep further ahead of the
front-most point, so it is the worse case). For each pivot angle the script finds the furthest-forward point of the
box; the reach past the front-most point at rest is how much closer the car gets to a wall ahead.

    reach(theta) = max over the 4 corners of (x cos theta + |y| sin |theta|) - a      a = pivot to front-most point
    worst for small turns:  sqrt(a^2 + (W/2)^2) - a    at theta = atan(W/2 / a)
    up to 180 degrees:      the rear corners can come round further if the pivot is ahead of the box's middle

The ToF reads from its face, setback mm behind the front-most point, so a pivot clears a wall ahead when
    ToF center (or minimum over columns) > reach + setback + margin.

Usage:
  python3 pi/tools/pivot_clearance.py                          # the car as in pi/config/car.yaml (below)
  python3 pi/tools/pivot_clearance.py 20261024-090100-s06floor # from a floor session's car measurements (f_setup)
  python3 pi/tools/pivot_clearance.py --length 250 --width 195 --wheelbase 145 --pivot-ahead 190 --setback 5
"""

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import car  # noqa: E402

# The real car: length, width and wheelbase from pi/config/car.yaml (one setting with the path checks; width and track
# to be measured after the washers, 2026-10-30), the rest measured 2026-10-24 (docs/measurements.md). The front tyres
# are the front-most point.
MEASURED = {"length": car.LENGTH_MM, "width": car.WIDTH_MM, "wheelbase": car.WHEELBASE_MM, "pivot_ahead": 205,
            "tof_setback": 50}
MARGIN_MM = 30          # tape and ToF error, wheel slip moving the pivot point
SHIFT_MM = 20           # skid-steer pivot point uncertainty along the car


reach = car.pivot_reach_mm   # furthest-forward point of the box past the front-most point at rest, after theta (mm)


def analyse(d, shift=SHIFT_MM, margin=MARGIN_MM, angles=(15, 30, 45, 60, 90, 135, 180)):
    a0 = d["pivot_ahead"] - d["wheelbase"] / 2           # pivot (axle midpoint) to the front-most point
    out = {}
    for s in (0, shift):
        a = a0 - s                                       # pivot shifted forward by s
        rear = d["length"] - a
        half = d["width"] / 2
        rows = [(th, reach(th, a, rear, half)) for th in angles]
        fine = [reach(th / 2, a, rear, half) for th in range(0, 361)]
        upto90, upto180 = max(fine[:181]), max(fine)
        out[s] = {"a": a, "rear": rear, "rows": rows, "upto90": upto90, "upto180": upto180,
                  "corner_r": math.hypot(a, half),
                  "need90": upto90 + d["tof_setback"] + margin, "need180": upto180 + d["tof_setback"] + margin}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", nargs="?", help="a floor session run ID or folder (uses its f_setup measurements)")
    for k in ("length", "width", "wheelbase", "pivot-ahead", "setback"):
        ap.add_argument(f"--{k}", type=float)
    ap.add_argument("--shift", type=float, default=SHIFT_MM)
    ap.add_argument("--margin", type=float, default=MARGIN_MM)
    args = ap.parse_args(argv)
    d, source = dict(MEASURED), "pi/config/car.yaml"
    if args.run:
        import check_s06
        from run_common import RUNS_DIR
        p = Path(args.run) if Path(args.run).exists() else RUNS_DIR / args.run
        vals = check_s06.setup_values(check_s06.s05.parse_log((p / "bridge.log").read_text(errors="replace")))
        d.update({k: v for k, v in vals.items() if k in d})
        source = f"floor session {p.name}" + ("" if all(k in vals for k in d) else " (the rest from pi/config/car.yaml)")
    for k, key in (("length", "length"), ("width", "width"), ("wheelbase", "wheelbase"),
                   ("pivot_ahead", "pivot_ahead"), ("setback", "tof_setback")):
        v = getattr(args, k)
        if v is not None:
            d[key] = v
            source = "given on the command line"
    res = analyse(d, args.shift, args.margin)
    print(f"Car: length {d['length']:g}, width {d['width']:g}, wheelbase {d['wheelbase']:g}, rear axle to front-most "
          f"{d['pivot_ahead']:g}, ToF face {d['tof_setback']:g} mm behind the front-most point. Source: {source}.")
    print(f"Track (pi/config/car.yaml): {f'{car.TRACK_MM:g} mm' if car.TRACK_MM else 'not measured yet'}. The pivot "
          "sweep uses the width (the tyres' outside), not the track.")
    for s, r in res.items():
        print(f"\nPivot point {'at the axle midpoint' if s == 0 else f'{s:g} mm ahead of it'}: "
              f"{r['a']:.0f} mm behind the front-most point, front corners at radius {r['corner_r']:.0f} mm")
        print("  turn (deg):      " + "".join(f"{th:>6}" for th, _ in r["rows"]))
        print("  reach ahead (mm):" + "".join(f"{x:>6.0f}" for _, x in r["rows"]))
        print(f"  worst reach past the front-most point: {r['upto90']:.0f} mm for turns up to 90 deg, "
              f"{r['upto180']:.0f} mm up to 180")
        print(f"  ToF must read more than {r['need90']:.0f} mm (up to 90 deg) / {r['need180']:.0f} mm (up to 180) "
              f"ahead to pivot clear of a wall (reach + setback + {args.margin:g} mm margin)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
