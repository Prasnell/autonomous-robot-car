#!/usr/bin/env python3
"""ToF scale against a flat wall (calibration day, docs/calibration_day_test_sheet.md step 3b; why: docs/tof_far_range.md).

The car stands square to a flat, light-coloured wall at five distances by tape, ToF face to wall: 300, 500, 1000, 1500
and 2000 mm. At each, 3 GRIDs and 2 s of the TOF stream. Then it fits the correction the Pi applies to distance
estimates, true = k x reading + b on the TOF centre reading (c, the minimum over columns 2 to 5), and says which of
docs/tof_far_range.md's causes the grids point to:
  scale      every centre zone short by about the same share: the correction fits it
  crosstalk  one zone (the minimum) much shorter than the other centre zones: a reflection into the window; the
             correction still fits c, but a shroud or a small tilt change is the real fix
  floor      row 6 shorter than row 5 on the wall: the floor in the lowest row the firmware uses; tilt up a notch
Nothing moves: the car is carried between distances. --save writes pi/config/tof_correction.yaml (robot/tofcal.py),
used on the Pi only, never by Tier 0.

Usage:
  python3 pi/tools/tof_scale.py                       # the guided session (robotd stopped: demo_down.sh)
  python3 pi/tools/tof_scale.py --save                # the same, then writes the correction if the fit is good
  python3 pi/tools/tof_scale.py --analyze RUN [--save]   # an earlier run's log again
  python3 pi/tools/test_tof_scale.py                  # against the fake ESP32
"""

import argparse
import datetime
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402

import check_s05 as s05  # noqa: E402
import s06_bench  # noqa: E402
from robot import tofcal  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import RUNS_DIR, PiClock, new_run  # noqa: E402

TAG = "tofscale"
DISTANCES = (300, 500, 1000, 1500, 2000)        # ToF face to the wall by tape, mm
GRIDS = 3
STREAM_S = 2.0
PLACE_TOL = 0.25                                # the live readout says IN RANGE within this share of the distance
CENTRE_COLS = range(2, 6)                       # the TOF line's c: columns 2 to 5
ROWS = range(0, 7)                              # row 7 is the floor (IGNORE_BOTTOM_ROWS = 1)
FAR = 4000
FIT_MAX_RESID_MM = 25                           # a fit worse than this at any distance is not saved
ZONE_SPREAD_SCALE = 0.04                        # centre zones within this share of each other: one scale for all
CROSSTALK_FRAC = 0.05                           # the minimum zone this much shorter than the centre zones' median
FLOOR_FRAC = 0.05                               # row 6 this much shorter than row 5 (at 1 m and beyond)


class Session(s06_bench.Bench):
    def tof_c(self):
        t = self.br.last_tof
        return t[1]["c"] if t else None

    def place(self, d):
        lo, hi = d * (1 - PLACE_TOL), d * (1 + PLACE_TOL)

        def live():
            c = self.tof_c()
            tag = "no ToF" if c is None else "IN RANGE" if lo <= c <= hi else "too close" if c < lo else "too far"
            return f"ToF center {c if c is not None else '-':>5} mm  {tag}"
        print(f"\n  SETUP: carry the car so the ToF FACE is {d} mm from the wall by tape, the car square to the wall "
              "(the two front tyres the same distance from it), the wall's flat part centred ahead. Hands clear, "
              "nothing between the car and the wall.")
        self.ask("Press Enter when the car is placed ", f"place:{d}", live=live)

    def measure(self, d):
        self.check_id = f"d{d}"
        self.br.note(event="check_start", id=self.check_id)
        self.place(d)
        tape = self.number(f"  Tape now, ToF face to the wall, mm (type {d} if it is exactly that)",
                           "tape", d * 0.5, d * 1.5)
        self.phase("read", d=d)
        for _ in range(GRIDS):
            self.cmd("GRID")
            time.sleep(0.15)
        t_end = time.monotonic() + STREAM_S
        while time.monotonic() < t_end:
            time.sleep(0.1)
        self.phase("hold")
        self.br.note(event="check_end", id=self.check_id)
        r = analyze_step(s05.parse_log(self.log_path.read_text(errors="replace")), d)
        if r:
            print("  " + step_line(r))
        return tape


# ---------------- analysis ----------------

def _window(log, d):
    a = log.note("phase", id=f"d{d}", name="read")
    b = log.note("check_end", id=f"d{d}")
    return (a[0], b[0]) if a and b else None


def analyze_step(log, d):
    """The readings at one distance: tape, the TOF c median, and per-zone medians of the centre zones."""
    w = _window(log, d)
    if w is None:
        return None
    n = log.note("measure", id=f"d{d}", q="tape")
    tape = n[2].get("value") if n else None
    tape = float(tape) if tape not in (None, "skip") else None
    cs = [m["c"] for i, t, k, _, m in log.entries if w[0] < i < w[1] and k == "RX" and m and m["type"] == "TOF"]
    grids = [m["grid"] for i, t, k, _, m in log.entries if w[0] < i < w[1] and k == "RX" and m and m["type"] == "GRID"]
    zones = {}
    for r in ROWS:
        for c in CENTRE_COLS:
            vals = [g[r * 8 + c] for g in grids if 0 < g[r * 8 + c] < FAR]
            if vals:
                zones[(r, c)] = statistics.median(vals)
    if not cs and not zones:
        return None
    c_med = statistics.median(cs) if cs else min(zones.values())
    out = {"d": d, "tape": tape, "c": c_med, "c_spread": (max(cs) - min(cs)) if cs else None, "n_tof": len(cs),
           "n_grid": len(grids), "zones": zones}
    if zones:
        zmin = min(zones, key=zones.get)
        zmed = statistics.median(zones.values())
        out.update(zone_min=zmin, zone_min_mm=zones[zmin], zone_med=zmed,
                   zone_spread=(max(zones.values()) - min(zones.values())) / zmed if zmed else None)
        row = {r: statistics.median([v for (rr, _), v in zones.items() if rr == r]) for r in (5, 6)
               if any(rr == r for rr, _ in zones)}
        out["row5"], out["row6"] = row.get(5), row.get(6)
    return out


def step_line(r):
    t = r["tape"]
    s = f"{r['d']} mm: tape {t:g}, ToF c {r['c']:.0f}" if t is not None else f"{r['d']} mm: ToF c {r['c']:.0f}"
    if t:
        s += f" ({(r['c'] / t - 1) * 100:+.1f}%)"
    if r.get("zone_min") is not None:
        s += (f"; centre zones median {r['zone_med']:.0f}, minimum {r['zone_min_mm']:.0f} at row {r['zone_min'][0]} "
              f"col {r['zone_min'][1]}")
    if r.get("row5") and r.get("row6"):
        s += f"; row 5 {r['row5']:.0f}, row 6 {r['row6']:.0f}"
    return s


def fit(steps):
    """Least squares true = k x c + b over the steps with a tape reading. Returns (k, b, residuals) or None."""
    pts = [(s["c"], s["tape"]) for s in steps if s and s["tape"] is not None]
    if len(pts) < 2:
        return None
    mx, my = statistics.fmean(x for x, _ in pts), statistics.fmean(y for _, y in pts)
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    if sxx <= 0:
        return None
    k = sum((x - mx) * (y - my) for x, y in pts) / sxx
    b = my - k * mx
    return k, b, [y - (k * x + b) for x, y in pts]


def diagnose(steps):
    """Which cause the grids point to, as short findings."""
    out = []
    good = [s for s in steps if s and s.get("zone_med") and s["tape"]]
    if not good:
        return ["no grids with a tape reading: cannot tell"]
    ratios = [s["zone_med"] / s["tape"] for s in good]
    spread = max(s["zone_spread"] for s in good if s.get("zone_spread") is not None)
    if all(r < 0.98 for r in ratios) and spread <= ZONE_SPREAD_SCALE:
        out.append(f"scale: the centre zones read {min(ratios):.3f} to {max(ratios):.3f} of the tape, all within "
                   f"{spread * 100:.1f}% of each other; the correction fits it")
    fl = [s for s in good if s["d"] >= 1000 and s.get("row5") and s.get("row6") and s["row6"] < s["row5"] * (1 - FLOOR_FRAC)]
    xt = [s for s in good if s["zone_min_mm"] < s["zone_med"] * (1 - CROSSTALK_FRAC)
          and not (s in fl and s["zone_min"][0] == 6)]      # a whole short row 6 is the floor, not one zone
    if xt:
        zs = sorted({s["zone_min"] for s in xt})
        out.append(f"crosstalk: the minimum zone ({', '.join(f'row {r} col {c}' for r, c in zs)}) reads over "
                   f"{CROSSTALK_FRAC * 100:.0f}% shorter than the other centre zones at "
                   f"{', '.join(str(s['d']) for s in xt)} mm; look for the bracket or the camera in its view")
    if fl:
        out.append(f"floor: row 6 reads shorter than row 5 at {', '.join(str(s['d']) for s in fl)} mm; tilt the "
                   "ToF up a notch (docs/measurements.md)")
    if not out:
        out.append(f"no clear pattern: centre zones {min(ratios):.3f} to {max(ratios):.3f} of the tape")
    return out


def analyze(text):
    log = s05.parse_log(text)
    steps = [analyze_step(log, d) for d in DISTANCES]
    f = fit(steps)
    return steps, f, diagnose(steps)


def report(steps, f, diag):
    lines = [step_line(s) for s in steps if s] or ["no readings"]
    if f:
        k, b, res = f
        worst = max(abs(r) for r in res)
        lines.append(f"fit: true = {k:.4f} x reading {b:+.1f} mm; residuals " + ", ".join(f"{r:+.0f}" for r in res)
                     + f" mm; worst {worst:.0f} ({'good' if worst <= FIT_MAX_RESID_MM else 'TOO LARGE: not saved'})")
        for s in steps:
            if s and s["tape"]:
                lines.append(f"  at {s['d']}: reads {s['c']:.0f}, corrected {k * s['c'] + b:.0f}, tape {s['tape']:g}")
    else:
        lines.append("fit: not enough tape readings (need 2 or more)")
    lines += ["cause: " + d for d in diag]
    return "\n".join(lines)


def save(f, run_id, steps, path=tofcal.CONFIG):
    k, b, res = f
    used = [s["c"] for s in steps if s and s["tape"] is not None]
    doc = {"measured": True, "k": round(k, 5), "b": round(b, 1),
           "valid_mm": [int(min(used) * 0.85), int(max(used) * 1.1)], "run": run_id,
           "date": datetime.date.today().isoformat(), "worst_residual_mm": round(max(abs(r) for r in res), 1)}
    head = [ln for ln in Path(path).read_text().splitlines() if ln.startswith("#")] if Path(path).exists() else []
    Path(path).write_text("\n".join(head) + "\n" + yaml.safe_dump(doc, sort_keys=False))
    return doc


def main(argv=None, ask=s06_bench.console_ask, runs_dir=None, config=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--analyze", metavar="RUN", help="analyse an earlier run instead of measuring")
    ap.add_argument("--save", action="store_true", help="write pi/config/tof_correction.yaml when the fit is good")
    args = ap.parse_args(argv)
    config = config or tofcal.CONFIG
    if args.analyze:
        p = Path(args.analyze)
        p = p if p.exists() else (Path(runs_dir) if runs_dir else RUNS_DIR) / args.analyze
        log_path, run_id = (p / "bridge.log" if p.is_dir() else p), (p.name if p.is_dir() else p.parent.name)
    else:
        run_id, run_dir = new_run(TAG, {"tool": "tof_scale", "port": args.port, "args": vars(args)}, frames=False,
                                  **({"runs_dir": runs_dir} if runs_dir else {}))
        log_path = run_dir / "bridge.log"
        print(f"run_id={run_id}  log={log_path}")
        print("ToF scale: the car square to a flat, light-coloured wall at 300, 500, 1000, 1500 and 2000 mm (ToF face "
              "to wall, by tape). Nothing moves: carry the car between distances. Curtains closed.")
        br = Bridge(args.port, log_path, PiClock())
        s = Session(br, ask, {}, log_path)
        try:
            br.go_remote()
            for d in DISTANCES:
                s.measure(d)
        except BridgeError as e:
            print(f"\nFAILED: {e}")
        except KeyboardInterrupt:
            print("\nInterrupted")
        finally:
            br.close(stop=True)
    steps, f, diag = analyze(log_path.read_text(errors="replace"))
    print(f"\n=== {run_id}\n" + report(steps, f, diag))
    ok = f is not None and max(abs(r) for r in f[2]) <= FIT_MAX_RESID_MM
    if args.save:
        if ok:
            doc = save(f, run_id, steps, config)
            print(f"\nwrote {config}: k {doc['k']}, b {doc['b']}, valid {doc['valid_mm']} (commit it)")
        else:
            print(f"\n{config} NOT written: the fit is missing or worse than {FIT_MAX_RESID_MM} mm somewhere")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
