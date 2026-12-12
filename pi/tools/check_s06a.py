#!/usr/bin/env python3
"""Stage 06a exit check: reads one s06a_speed.py run and prints PASS or FAIL per criterion.

Thresholds are in pi/config/exit_criteria.yaml (s06a): a common block, overridden by `up` (wheels up)
or `floor`, chosen by the surface the sweep recorded. Samples are the measured vl / vr from ST lines,
timed by when the Pi received them, from `settle_ms` after each target change to the next one.

Criteria:
  each preset (creep, slow, med, fast): mean measured speed of each side within speed_tol_pct of target
  no oscillation, defined numerically over every settled preset window and side:
      ripple   = standard deviation of the samples / target       <= ripple_max_pct
      peak     = largest |sample - target| / target                <= peak_dev_max_pct
  step change (200 -> 420 -> 200): overshoot past the new target, as a share of the step, <= step_overshoot_max_pct,
      and every sample within speed_tol_pct of the new target from step_settle_ms on
  stall detected: the held-wheel VEL ends in EVT STALL within stall_max_ms (required wheels up)
  no false stops: no STALL or TIER0 during the sweep, every command answered

Usage:
  python3 pi/tools/check_s06a.py                       # newest ~/runs/*-s06a run
  python3 pi/tools/check_s06a.py 20261022-090000-s06a
"""

import argparse
import statistics
import sys
from pathlib import Path

import yaml

import check_s05 as s05
from run_common import RUNS_DIR

PRESETS = ("creep", "slow", "med", "fast")


def load_criteria(path=s05.CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["s06a"]


def thresholds(cr, surface):
    out = {k: v for k, v in cr.items() if not isinstance(v, dict)}
    out.update(cr.get(surface, {}))
    return out


def phases(log):
    """[(seg, target, first line, last line, t_start)] from the phase notes, each ending at the next note."""
    notes = log.notes
    out = []
    for k, (i, t, d) in enumerate(notes):
        if d.get("event") != "phase":
            continue
        j = notes[k + 1][0] if k + 1 < len(notes) else len(log.entries)
        out.append((d.get("seg"), d.get("target"), i, j, t))
    return out


def samples(log, i, j):
    """[(t_pi, vl, vr)] from ST lines between two log lines."""
    return [(t, m["vl"], m["vr"]) for k, t, kind, _, m in log.entries
            if i < k < j and kind == "RX" and m and m["type"] == "ST"]


def side_stats(vals, target):
    mean = statistics.fmean(vals)
    return {"mean": mean, "err": abs(mean - target) / target * 100,
            "ripple": statistics.pstdev(vals) / target * 100,
            "peak": max(abs(v - target) for v in vals) / target * 100}


def check_presets(log, th, rep):
    worst = {"ripple": (0, ""), "peak": (0, "")}
    for name in PRESETS:
        ph = next((p for p in phases(log) if p[0] == name), None)
        label = f"preset {name}"
        if ph is None:
            rep.missing(label, f"phase seg={name}")
            continue
        _, target, i, j, t0 = ph
        s = [x for x in samples(log, i, j) if x[0] >= t0 + th["settle_ms"]]
        if len(s) < th["min_samples"]:
            rep.add(label, False, f"only {len(s)} settled samples (need {th['min_samples']})")
            continue
        L, R = side_stats([x[1] for x in s], target), side_stats([x[2] for x in s], target)
        ok = L["err"] <= th["speed_tol_pct"] and R["err"] <= th["speed_tol_pct"]
        rep.add(label, ok, f"target {target}: L {L['mean']:.0f} ({L['err']:.1f}%), R {R['mean']:.0f} ({R['err']:.1f}%), "
                f"tolerance {th['speed_tol_pct']}%, {len(s)} samples")
        for side, st in (("L", L), ("R", R)):
            for k in worst:
                if st[k] > worst[k][0]:
                    worst[k] = (st[k], f"{name} {side}")
    ok = worst["ripple"][0] <= th["ripple_max_pct"] and worst["peak"][0] <= th["peak_dev_max_pct"]
    rep.add("no oscillation", ok,
            f"worst ripple {worst['ripple'][0]:.1f}% ({worst['ripple'][1]}, max {th['ripple_max_pct']}%), "
            f"worst peak deviation {worst['peak'][0]:.1f}% ({worst['peak'][1]}, max {th['peak_dev_max_pct']}%)")


def check_step(log, th, rep):
    st = [p for p in phases(log) if p[0] == "step"]
    if len(st) < 2:
        rep.missing("step change", "phase seg=step")
        return
    parts, ok = [], True
    for (_, old, _, _, _), (_, new, i, j, t0) in zip(st, st[1:]):
        s = samples(log, i, j)
        size = abs(new - old)
        up = 1 if new > old else -1
        for side, col in (("L", 1), ("R", 2)):
            over = max(0.0, max((x[col] - new) * up for x in s)) / size * 100 if s else 100
            late = [x for x in s if x[0] >= t0 + th["step_settle_ms"]]
            out_of_band = [x for x in late if abs(x[col] - new) / new * 100 > th["speed_tol_pct"]]
            good = s and late and over <= th["step_overshoot_max_pct"] and not out_of_band
            ok = ok and bool(good)
            parts.append(f"{old}->{new} {side}: overshoot {over:.0f}%, "
                         f"{len(out_of_band)} of {len(late)} late samples outside {th['speed_tol_pct']}%")
    rep.add("step change", ok, "; ".join(parts) + f" (overshoot max {th['step_overshoot_max_pct']}%, "
            f"settled by {th['step_settle_ms']} ms)")


def check_stall(log, th, rep, surface):
    ph = next((p for p in phases(log) if p[0] == "stall"), None)
    if ph is None:
        if th["stall_required"]:
            rep.missing("stall detected", "phase seg=stall")
        else:
            rep.add("stall detected", True, f"not run ({surface}: optional)")
        return
    _, _, i, j, _ = ph
    vel = next((c for c in log.cmds if i < c.i < j and c.verb == "VEL"), None)
    e = vel.evt if vel else None
    ok = e is not None and e["kind"] == "STALL" and vel.evt_t - vel.t <= th["stall_max_ms"]
    rep.add("stall detected", ok, (f"EVT {e['kind']} {vel.evt_t - vel.t} ms after the VEL" if e else "no EVT")
            + f" (max {th['stall_max_ms']} ms)")


def check_false_stops(log, rep):
    start, end = log.note("sweep_start"), log.note("sweep_end")
    if not start or not end:
        rep.missing("no false stops", "sweep_start / sweep_end")
        return
    stall_ph = next((p for p in phases(log) if p[0] == "stall"), None)
    excl = (stall_ph[2], stall_ph[3]) if stall_ph else (-1, -1)
    cmds = [c for c in log.cmds if start[0] < c.i < end[0] and not excl[0] < c.i < excl[1]]
    stops = [c for c in cmds if c.evt and c.evt["kind"] in ("STALL", "TIER0")]
    unanswered = [c for c in cmds if c.reply is None]
    rej = [c for c in cmds if c.reply and c.reply["type"] == "REJ"]
    ok = not stops and not unanswered and not rej
    rep.add("no false stops", ok, f"{len(stops)} STALL/TIER0 outside the stall test"
            + (f" (first {stops[0].evt['kind']} {stops[0].evt.get('why', '')})" if stops else "")
            + f", {len(unanswered)} unanswered, {len(rej)} REJ, {len(cmds)} commands")


def analyze(text, cr):
    log = s05.parse_log(text)
    start = log.note("sweep_start")
    surface = start[2].get("surface", "up") if start else "up"
    th = thresholds(cr, surface)
    rep = s05.Report()
    check_presets(log, th, rep)
    check_step(log, th, rep)
    check_stall(log, th, rep, surface)
    check_false_stops(log, rep)
    rep.rows = [(f"[{surface}] {n}", ok, d) for n, ok, d in rep.rows]
    return rep


def find_log(arg):
    if arg:
        p = Path(arg)
        p = p if p.exists() else RUNS_DIR / arg
        return p / "bridge.log" if p.is_dir() else p
    runs = sorted(d for d in RUNS_DIR.glob("*-s06a") if (d / "bridge.log").exists())
    if not runs:
        raise SystemExit(f"no *-s06a run with a bridge.log in {RUNS_DIR}")
    return runs[-1] / "bridge.log"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", nargs="?", help="run ID, run folder or bridge.log (default: newest *-s06a run)")
    args = ap.parse_args()
    path = find_log(args.run)
    rep = analyze(path.read_text(errors="replace"), load_criteria())
    print(f"Stage 06a check: {path}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
