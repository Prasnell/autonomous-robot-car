#!/usr/bin/env python3
"""Replay a run's pivots near something through go_home's sweep check (2026-12-07, after 392fae2).

For every TURN sent with the live ToF (TOF line, all 8 columns) under --near mm: the two GRIDs and the ST pose taken
just before it go into a fresh go_home memory (GoHome.look, as robotd's _gh_look), then:
  - mem_raw: the nearest remembered point in the ToF's view at the pivot's start, as the ToF would read it
    (tofcal.raw_for of its distance from the ToF face, the sweep check's own conversion), against live: the TOF line's
    minimum. offset = live - mem_raw: how much nearer memory puts it than the ToF reads (the fake: about 60 mm at a
    wall, its rows reading the horizontal range).
  - the sweep check with the old rule (any remembered point under the threshold in view blocks) and the new one (a
    point already in view blocks only if the spin brings it nearer than the live margin allows), for the commanded deg
    and preset, both at the same threshold (GoHome.pivot_t0).

Run: python3 pi/tools/replay_pivot_sweep.py ~/runs/20261207-090000-demo [more runs] [--near 350]
Pure Python: no Claude."""

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import gohome, tofcal, wheels  # noqa: E402


def kv(line):
    return dict(p.split("=", 1) for p in line.split() if "=" in p)


def sweep_old(ctl, pose, deg, pts, preset):
    """go_home's sweep check before 392fae2's in-view rule, at today's threshold."""
    m, t0 = ctl.cfg["spin_margin_mm"], ctl.pivot_t0(preset)
    steps = max(1, int(math.ceil(abs(deg) / 5)))
    x, y, _ = pose
    for q in [q for q in pts if math.dist((x, y), q[:2]) < 600]:
        for centre in sorted({0.0, gohome.pivot_centre_mm()}):
            a0, l0 = gohome.local(pose, q, centre)
            d0 = gohome.body_dist(a0 + centre, l0)
            for i in range(1, steps + 1):
                r = math.radians(-deg * i / steps)
                a = a0 * math.cos(r) - l0 * math.sin(r)
                l = a0 * math.sin(r) + l0 * math.cos(r)
                d = gohome.body_dist(a + centre, l)
                if d < m and d < d0 - 1:
                    return q
                ta, tl = a + centre - gohome.TOF_AHEAD_MM, l
                if ta > 0 and abs(math.degrees(math.atan2(tl, ta))) <= gohome.TOF_VIEW_DEG \
                        and tofcal.raw_for(math.hypot(ta, tl)) < t0:
                    return q
    return None


def mem_in_view(ctl, pose):
    """(raw-equivalent distance, point) of the nearest remembered point in the ToF's view at pose."""
    best = None
    for q in ctl.mem.points():
        a, l = gohome.local(pose, q, 0.0)
        ta = a - gohome.TOF_AHEAD_MM
        if ta > 0 and abs(math.degrees(math.atan2(l, ta))) <= gohome.TOF_VIEW_DEG:
            raw = tofcal.raw_for(math.hypot(ta, l))
            if best is None or raw < best[0]:
                best = (raw, q)
    return best


def replay(run, near_mm):
    lines = (Path(run).expanduser() / "bridge.log").read_text().splitlines()
    for ln in lines:
        if " RX HELLO " in ln:
            h = kv(ln)
            wheels.set_active(h.get("wheels", wheels.BASE_SET))
            wheels.note_fw(h.get("wheels", wheels.BASE_SET), t0x=h.get("t0x", 0), slide=h.get("slide", 0),
                           fw=h.get("fw"))
            lat = int(h.get("t0lat", 150))
            break
    grids, st, tof, rows = [], None, None, []
    for i, ln in enumerate(lines):
        if " RX GRID " in ln:
            grids.append((st, [int(v) for v in ln.split()[-1].split(",")]))
        elif " RX ST " in ln:
            k = kv(ln)
            st = (float(k["x"]), float(k["y"]), float(k["h"]))
        elif " RX TOF " in ln:
            k = kv(ln)
            tof = {s: int(k[s]) for s in ("l", "c", "r")}
        elif " TX " in ln and " TURN " in ln and tof and min(tof.values()) < near_mm and len(grids) >= 2:
            parts = ln.split()
            deg, preset = int(parts[4]), parts[5]
            (p1, g1), (p2, g2) = grids[-2], grids[-1]
            if p2 is None:
                continue
            ctl = gohome.GoHome(vmax=420, t0_latency_ms=lat)
            ctl.look(g1, g2, p2)
            live = min(tof.values())
            mv = mem_in_view(ctl, p2)
            pts = ctl.mem.points()
            old = sweep_old(ctl, p2, deg, pts, preset)
            ctl.tof_min = live
            new = ctl.sweep_block(p2, deg, pts, preset)
            ev = next((x for x in lines[i + 1:i + 400] if f" EVT {parts[2]} " in x), "")
            rows.append(dict(t=int(parts[0]), turn=f"TURN {deg} {preset}", live=live, tof=tof,
                             mem=None if mv is None else round(mv[0]), offset=None if mv is None else round(live - mv[0]),
                             thr=round(ctl.pivot_t0(preset)), old="block" if old else "clear",
                             new="block" if new else "clear", evt=ev.split()[4] if ev else "?"))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--near", type=int, default=350, help="replay TURNs with the live ToF under this (mm)")
    a = ap.parse_args()
    for run in a.runs:
        rows = replay(run, a.near)
        print(f"{Path(run).name}: {len(rows)} pivots with the ToF under {a.near}")
        for r in rows:
            print(f"  {r['t']:>8} {r['turn']:<16} live {r['live']:>4} (l{r['tof']['l']} c{r['tof']['c']} r{r['tof']['r']})"
                  f"  mem {r['mem']}  offset {r['offset']}  thr {r['thr']}  old {r['old']:<5} new {r['new']:<5}"
                  f"  evt {r['evt']}")
        offs = [r["offset"] for r in rows if r["offset"] is not None]
        if offs:
            print(f"  offset live - memory: min {min(offs)}, median {sorted(offs)[len(offs) // 2]}, max {max(offs)}")
    wheels.set_active(wheels.BASE_SET)


if __name__ == "__main__":
    main()
