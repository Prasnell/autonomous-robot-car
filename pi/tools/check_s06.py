#!/usr/bin/env python3
"""Stage 06 bench check: reads an s06_bench.py run and prints PASS, FAIL or NOT RUN per criterion.

Thresholds are in pi/config/exit_criteria.yaml (s06). Every check is cut out of bridge.log by its
`NOTE event=check_start id=<id>` / `check_end` pair, and inside that by `NOTE event=phase` lines
(by line order, docs/logging.md). The bench criteria are logic and signs; the accuracy criteria in
s06.floor_only wait for a floor run and are listed as NOT RUN. Behaviors the bench cannot produce
(EVT TIMEOUT, EVT 0 WATCHDOG, REJ no_cal) are listed as NOT RUN with where they are tested instead.

Usage:
  python3 pi/tools/check_s06.py                      # newest ~/runs/*-s06 run and newest *-s06floor run
  python3 pi/tools/check_s06.py 20261023-090100-s06
  python3 pi/tools/check_s06.py RUN1 RUN2            # each check from the newest run that has it
                                                     # (after a rerun with s06_bench.py --from)
"""

import argparse
import math
import statistics
import sys
from pathlib import Path

import yaml

import check_s05 as s05
from run_common import RUNS_DIR, fw_at_least

TITLES = {
    "6a_fw": "firmware version",
    "6a_signs": "measured speed signs: forward, backward, pivot, faster",
    "6a_stall": "stall on each side",
    "6c_drive": "DRIVE forward and backward",
    "6c_turn": "TURN left and right",
    "6c_arc": "ARC left",
    "6c_until": "UNTIL: max distance, then the ToF",
    "6c_preempt": "preemption: TURN, STOP and BRAKE cancel a DRIVE",
    "6c_limits": "argument limits and REJ reasons",
    "6d_scale": "Tier 0 threshold scales with speed",
    "6d_hand_far": "target at about 23 cm: fast stops, creep does not",
    "6d_hand_near": "target at about 10 cm: hard stop, backward, pivot, DOCK",
    "6e_pose": "pose: RESET, DRIVE, TURN, SET",
    "6e_status": "ST during a DRIVE, GRID",
    "6e_types": "every message type and field",
    "6e_link": "every command answered, nothing garbled",
}
CHECKS = list(TITLES)

# (check, phase): the rows that phase settles, by name prefix. s06_bench.py prints them right after the move,
# and a phase skipped because its target was out of range turns them into SKIPPED.
STEP_ROWS = {
    ("6a_signs", "fwd"): ["6a signs fwd", "6a by eye: all four"],
    ("6a_signs", "back"): ["6a signs back"],
    ("6a_signs", "pivot_cw"): ["6a signs pivot_cw", "6a by eye: pivot"],
    ("6a_signs", "med"): ["6a signs med", "6a faster target"],
    ("6a_stall", "stall:L"): ["6a stall left"],
    ("6a_stall", "stall:R"): ["6a stall right"],
    ("6c_drive", "fwd"): ["6c DRIVE 300 slow", "6c by eye: DRIVE"],
    ("6c_drive", "back"): ["6c DRIVE -100 creep"],
    ("6c_turn", "left"): ["6c TURN 90 slow", "6c by eye: TURN"],
    ("6c_turn", "right"): ["6c TURN -90 slow"],
    ("6c_arc", "arc"): ["6c ARC"],
    ("6c_until", "max"): ["6c UNTIL 300 slow 400"],
    ("6c_until", "tof"): ["6c UNTIL 300 creep"],
    ("6c_preempt", "turn"): ["6c TURN cancels"],
    ("6c_preempt", "stop"): ["6c STOP cancels"],
    ("6c_preempt", "brake"): ["6c BRAKE cancels"],
    ("6d_scale", "creep"): ["6d t0 at rest", "6d t0 at creep"],
    ("6d_scale", "fast"): ["6d t0 at fast"],
    ("6d_hand_far", "fast"): ["6d fast VEL"],
    ("6d_hand_far", "creep"): ["6d creep VEL"],
    ("6d_hand_near", "creep"): ["6d creep, target"],
    ("6d_hand_near", "back"): ["6d backward"],
    ("6d_hand_near", "pivot"): ["6d pivot"],
    ("6d_hand_near", "dock"): ["6d DOCK ON, DRIVE 40"],
    ("6d_hand_near", "after_dock"): ["6d next DRIVE 40"],
    ("6d_hand_near", "dock_slow"): ["6d DOCK ON, DRIVE slow"],
    ("6e_pose", "drive"): ["6e POSE RESET", "6e after DRIVE"],
    ("6e_pose", "turn"): ["6e after TURN"],
    ("6e_status", "drive"): ["6e ST during"],
}

# (command, expected REJ reason): run by s06_bench.py check 6c_limits, in REMOTE
LIMIT_CASES = [
    ("DRIVE 0 slow", "bad_args"), ("DRIVE 3001 slow", "bad_args"), ("DRIVE 100 warp", "bad_args"),
    ("DRIVE 100", "bad_args"), ("DRIVE -151 creep", "backward_cap"), ("TURN 0 slow", "bad_args"),
    ("TURN 361 slow", "bad_args"), ("ARC 299 90 slow", "bad_args"), ("ARC 400 0 slow", "bad_args"),
    ("ARC 400 400 slow", "bad_args"), ("UNTIL 10 slow 500", "bad_args"), ("UNTIL 300 slow 3001", "bad_args"),
    ("VEL 200 200 3001", "bad_args"), ("VEL -300 -300 1000", "backward_cap"), ("DOCK MAYBE", "bad_args"),
    ("POSE SET 1 2", "bad_args"), ("FLY 1", "bad_verb"),
]
LIMIT_CASES_BODIES = [b for b, _ in LIMIT_CASES]
ST_FIELDS = ("ms", "mode", "cmd", "x", "y", "h", "vl", "vr", "preset", "dock", "t0")


def load_criteria(path=s05.CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["s06"]


class Row:
    def __init__(self, name, status, detail):
        self.name, self.status, self.detail = name, status, detail

    def line(self):
        return f"{self.status:7s} {self.name}: {self.detail}"


def row(name, ok, detail):
    return Row(name, "PASS" if ok else "FAIL", detail)


# ---------------- log helpers ----------------

def check_window(log, cid):
    """(check_start line, check_end line) of the newest run of a check: s06_floor.py --resume can run a check again in
    the same log (2026-12-05), and the newer run is the one that counts."""
    starts = [n[0] for n in log.notes if n[2].get("event") == "check_start" and str(n[2].get("id")) == cid]
    if not starts:
        return None
    ends = [n[0] for n in log.notes if n[2].get("event") == "check_end" and str(n[2].get("id")) == cid
            and n[0] > starts[-1]]
    return (starts[-1], ends[0]) if ends else None


def phases(log, cid, w):
    """[(name, attrs, first line, last line, t_start)], each phase ending at the next phase note or the check end."""
    ns = [n for n in log.notes if w[0] < n[0] < w[1] and n[2].get("event") == "phase" and str(n[2].get("id")) == cid]
    out = []
    for k, (i, t, d) in enumerate(ns):
        j = ns[k + 1][0] if k + 1 < len(ns) else w[1]
        out.append((d.get("name"), d, i, j, t))
    return out


def phase(log, cid, w, name, **match):
    for p in phases(log, cid, w):
        if p[0] == name and all(str(p[1].get(k)) == str(v) for k, v in match.items()):
            return p
    return None


def cmds_in(log, a, b):
    return [c for c in log.cmds if a < c.i < b]


def body(c):
    return " ".join([c.verb] + c.args)


def first(cmds, b):
    want = b.upper().split()
    return next((c for c in cmds if [c.verb] + [x.upper() for x in c.args] == want), None)


def sts(log, a, b, t_from=None, t_to=None):
    return [(t, m) for i, t, kind, _, m in log.entries if a < i < b and kind == "RX" and m and m["type"] == "ST"
            and (t_from is None or t >= t_from) and (t_to is None or t <= t_to)]


def answer(log, cid, q):
    n = log.note("answer", id=cid, q=q)
    return n[2].get("ok") if n else None


def evt_str(c):
    if c is None:
        return "command missing from the log"
    if c.reply and c.reply["type"] == "REJ":
        return f"REJ {c.reply['reason']}"
    e = c.evt
    if e is None:
        return "no EVT" if c.reply else "no reply"
    return f"EVT {e['kind']} " + " ".join(f"{k}={v}" for k, v in e.items() if k not in ("type", "seq", "kind"))


def kind(c):
    return c.evt["kind"] if c is not None and c.evt else None


def near(v, want, tol):
    return v is not None and abs(v - want) <= tol


def mean(vals):
    return statistics.fmean(vals) if vals else None


# ---------------- 6a ----------------

def j_6a_fw(log, w, cr):
    hellos = [m for i, t, k, _, m in log.entries if i < w[1] and k == "RX" and m and m["type"] == "HELLO"]
    fw = hellos[-1]["fw"] if hellos else None
    want = str(cr["fw_min"])        # stage 06 firmware 2.1.3-s06cde or any later build (exit_criteria s06 fw_min)
    return [row("6a fw version", fw_at_least(fw, want), f"HELLO fw={fw} (need {want} or later)")]


def j_6a_signs(log, w, cr):
    cid, out, means = "6a_signs", [], {}
    want = {"fwd": (1, 1), "back": (-1, -1), "pivot_cw": (1, -1), "med": (1, 1)}
    for name, (sl, sr) in want.items():
        p = phase(log, cid, w, name)
        if p is None:
            out.append(Row(f"6a signs {name}", "FAIL", "phase missing from the log"))
            continue
        _, _, a, b, t0 = p
        s = sts(log, a, b, t0 + cr["settle_ms"], t0 + (1500 if name in ("fwd", "med") else 1000))
        vl, vr = mean([m["vl"] for _, m in s]), mean([m["vr"] for _, m in s])
        means[name] = (vl, vr)
        ok = vl is not None and sl * vl >= cr["sign_min_mm_s"] and sr * vr >= cr["sign_min_mm_s"]
        out.append(row(f"6a signs {name}", ok, (f"measured L {vl:.0f}, R {vr:.0f} mm/s" if vl is not None else "no ST")
                       + f", {len(s)} samples (need {'+' if sl > 0 else '-'}/{'+' if sr > 0 else '-'}, "
                       f"at least {cr['sign_min_mm_s']})"))
    if "fwd" in means and "med" in means and None not in means["fwd"] + means["med"]:
        dl = means["med"][0] - means["fwd"][0]
        dr = means["med"][1] - means["fwd"][1]
        out.append(row("6a faster target, faster wheels", dl >= cr["faster_min_mm_s"] and dr >= cr["faster_min_mm_s"],
                       f"med minus slow: L {dl:+.0f}, R {dr:+.0f} mm/s (need +{cr['faster_min_mm_s']})"))
    for q, label in (("fwd_wheels", "all four wheels forward"), ("pivot_wheels", "pivot: left forward, right back")):
        a = answer(log, cid, q)
        out.append(row(f"6a by eye: {label}", a == "y", f"answer {a}"))
    return out


def j_6a_stall(log, w, cr):
    out = []
    for side in ("L", "R"):
        p = phase(log, "6a_stall", w, "stall", side=side)
        if p is None:
            out.append(Row(f"6a stall {side}", "FAIL", "phase missing from the log"))
            continue
        v = first(cmds_in(log, p[2], p[3]), "VEL 130 130 2000")
        took = v.evt_t - v.t if v is not None and v.evt else None
        out.append(row(f"6a stall {'left' if side == 'L' else 'right'} rear held",
                       kind(v) == "STALL" and took <= cr["stall_max_ms"],
                       f"{evt_str(v)}" + (f", {took} ms after the VEL" if took is not None else "")
                       + f" (need STALL within {cr['stall_max_ms']} ms)"))
    return out


# ---------------- 6c ----------------

def _done(name, c, key, want, tol_abs, extra_ok=True, extra=""):
    v = c.evt.get(key) if c is not None and c.evt else None
    ok = kind(c) == "DONE" and near(v, want, tol_abs) and extra_ok
    return row(name, ok, f"{evt_str(c)} (need DONE, {key} {want} +/- {tol_abs:.0f}{extra})")


def j_6c_drive(log, w, cr):
    cid, out, tol = "6c_drive", [], cr["count_tol_pct"] / 100
    p = phase(log, cid, w, "fwd")
    c = first(cmds_in(log, p[2], p[3]), "DRIVE 300 slow") if p else None
    out.append(_done("6c DRIVE 300 slow", c, "dist", 300, 300 * tol,
                     c is not None and c.evt is not None and abs(c.evt.get("deg", 99)) <= cr["straight_max_deg"],
                     f", |deg| <= {cr['straight_max_deg']}"))
    p = phase(log, cid, w, "back")
    c = first(cmds_in(log, p[2], p[3]), "DRIVE -100 creep") if p else None
    out.append(_done("6c DRIVE -100 creep", c, "dist", -100, 100 * tol))
    a = answer(log, cid, "drive_wheels")
    out.append(row("6c by eye: DRIVE wheels forward, stopped by themselves", a == "y", f"answer {a}"))
    return out


def j_6c_turn(log, w, cr):
    cid, out = "6c_turn", []
    for name, cmd, want in (("left", "TURN 90 slow", 90), ("right", "TURN -90 slow", -90)):
        p = phase(log, cid, w, name)
        c = first(cmds_in(log, p[2], p[3]), cmd) if p else None
        out.append(_done(f"6c {cmd}", c, "deg", want, cr["deg_tol"],
                         c is not None and c.evt is not None and abs(c.evt.get("dist", 99)) <= cr["straight_max_mm"],
                         f", |dist| <= {cr['straight_max_mm']}"))
    a = answer(log, cid, "turn_wheels")
    out.append(row("6c by eye: TURN 90 left wheels back, right forward", a == "y", f"answer {a}"))
    return out


def j_6c_arc(log, w, cr):
    c = first(cmds_in(log, *w), "ARC 400 90 slow")
    out = [_done("6c ARC 400 90 slow: deg", c, "deg", 90, cr["deg_tol"])]
    want = 400 * 3.14159 / 2
    out.append(_done("6c ARC 400 90 slow: dist", c, "dist", round(want), want * cr["arc_dist_tol_pct"] / 100))
    if c is not None and c.evt:
        s = sts(log, c.i, w[1], c.t + cr["settle_ms"], c.evt_t)
        vl, vr = mean([m["vl"] for _, m in s]), mean([m["vr"] for _, m in s])
        out.append(row("6c ARC left: right (outer) wheel faster", vl is not None and vr > vl,
                       f"measured L {vl:.0f}, R {vr:.0f} mm/s over {len(s)} samples" if vl is not None else "no ST"))
    else:
        out.append(Row("6c ARC left: right (outer) wheel faster", "FAIL", "no EVT"))
    return out


def j_6c_until(log, w, cr):
    cid, out = "6c_until", []
    p = phase(log, cid, w, "max")
    c = first(cmds_in(log, p[2], p[3]), "UNTIL 300 slow 400") if p else None
    out.append(_done("6c UNTIL 300 slow 400, nothing ahead", c, "dist", 400, 400 * cr["count_tol_pct"] / 100,
                     c is not None and c.evt is not None and c.evt.get("why") == "max", ", why=max"))
    p = phase(log, cid, w, "tof")
    c = first(cmds_in(log, p[2], p[3]), "UNTIL 300 creep 2000") if p else None
    ok = kind(c) == "DONE" and c.evt.get("why") == "tof" and abs(c.evt.get("dist", 999)) <= cr["until_tof_max_mm"]
    out.append(row("6c UNTIL 300 creep, target at about 25 cm", ok,
                   f"{evt_str(c)} (need DONE why=tof, dist <= {cr['until_tof_max_mm']})"))
    return out


def j_6c_preempt(log, w, cr):
    cid, out = "6c_preempt", []
    for name, first_cmd, second in (("turn", "DRIVE 2000 slow", "TURN 30 slow"), ("stop", "DRIVE 2000 med", "STOP"),
                                    ("brake", "DRIVE 2000 med", "BRAKE")):
        p = phase(log, cid, w, name)
        cs = cmds_in(log, p[2], p[3]) if p else []
        a, b = first(cs, first_cmd), first(cs, second)
        lag = a.evt_t - b.reply_t if a is not None and a.evt and b is not None and b.reply_t is not None else None
        ok = kind(a) == "CANCELLED" and lag is not None and lag <= cr["preempt_evt_max_ms"]
        if second.startswith("TURN"):
            ok = ok and kind(b) == "DONE"
        out.append(row(f"6c {second.split()[0]} cancels {first_cmd}", ok,
                       f"{first_cmd}: {evt_str(a)}" + (f", {lag} ms after the {second.split()[0]} ACK" if lag is not None else "")
                       + (f"; {second}: {evt_str(b)}" if second.startswith("TURN") else "")
                       + f" (need CANCELLED within {cr['preempt_evt_max_ms']} ms)"))
    return out


def j_6c_limits(log, w, cr):
    cs = cmds_in(log, *w)
    bad = []
    for b, reason in LIMIT_CASES:
        c = first(cs, b)
        got = c.reply["reason"] if c is not None and c.reply and c.reply["type"] == "REJ" else (
            "ACK" if c is not None and c.reply else "nothing")
        if got != reason:
            bad.append(f"{b!r}: {got} (need {reason})")
    out = [row("6c limits: REJ reasons", not bad, "; ".join(bad) if bad else f"{len(LIMIT_CASES)} cases as expected")]
    idle = [c for c in cs if c.verb == "MODE" and c.args and c.args[0].upper() == "IDLE"]
    c = first([c for c in cs if idle and c.i > idle[0].i], "DRIVE 100 slow")
    out.append(row("6c DRIVE in IDLE is REJ mode", c is not None and c.reply and c.reply.get("reason") == "mode",
                   evt_str(c)))
    return out


# ---------------- 6d ----------------

def t0_set(log):
    """(extra mm, slide mm at 100 mm/s) the log's last HELLO reports for its wheel set (fw 2.4.6 t0x= slide=; 0 and 0
    before, and on sets A and B), so the 6d rows judge set C's raised thresholds by set B's bands (exit_criteria)."""
    h = [m for _, _, k, _, m in log.entries if k == "RX" and m and m["type"] == "HELLO"]
    return (float(h[-1].get("t0x", 0)), float(h[-1].get("slide", 0.0))) if h else (0.0, 0.0)


def t0_shift(log, v):
    """mm a wheel set's scaled Tier 0 sits above set B's at v mm/s: its extra plus its slide (fw 2.4.6)."""
    x, k = t0_set(log)
    return x + k * (v / 100) ** 2

def _t0_band(log, cid, w, name, band, cr):
    sh = t0_shift(log, dict(FLOOR_PRESETS)[name])
    band = [round(band[0] + sh), round(band[1] + sh)]
    p = phase(log, cid, w, name)
    if p is None:
        return Row(f"6d t0 {name}", "FAIL", "phase missing from the log"), None
    v = next((c for c in cmds_in(log, p[2], p[3]) if c.verb == "VEL"), None)
    s = sts(log, p[2], p[3], p[4] + cr["settle_ms"], v.evt_t if v is not None and v.evt else None)
    t0 = statistics.median([m["t0"] for _, m in s]) if s and all("t0" in m for _, m in s) else None
    ok = t0 is not None and band[0] <= t0 <= band[1] and kind(v) == "DONE"
    return row(f"6d t0 at {name}", ok, f"ST t0 median {t0} over {len(s)} samples (need {band[0]} to {band[1]}), "
               f"VEL {evt_str(v)} (need DONE)"), t0


def j_6d_scale(log, w, cr):
    cid = "6d_scale"
    p = phase(log, cid, w, "rest")
    s = sts(log, p[2], p[3]) if p else []
    t0s = [m.get("t0") for _, m in s]
    rest_max = cr["t0_rest_max"] + t0_set(log)[0]
    out = [row("6d t0 at rest", s and None not in t0s and max(t0s) <= rest_max,
               f"ST t0 {t0s} (need <= {rest_max:g})")]
    r1, a = _t0_band(log, cid, w, "creep", cr["t0_creep"], cr)
    r2, b = _t0_band(log, cid, w, "fast", cr["t0_fast"], cr)
    return out + [r1, r2]


def j_6d_hand_far(log, w, cr):
    cid = "6d_hand_far"
    out = []
    p = phase(log, cid, w, "fast")
    v = next((c for c in cmds_in(log, p[2], p[3]) if c.verb == "VEL"), None) if p else None
    lo = round(cr["t0_fast"][0] + t0_shift(log, 555))
    ok = kind(v) == "TIER0" and v.evt.get("why") == "near" and v.evt.get("t0", 0) >= lo
    out.append(row("6d fast VEL with the target at about 23 cm: Tier 0 (scaled)", ok,
                   f"{evt_str(v)} (need TIER0 why=near, t0 >= {lo})"))
    p = phase(log, cid, w, "creep")
    v = next((c for c in cmds_in(log, p[2], p[3]) if c.verb == "VEL"), None) if p else None
    out.append(row("6d creep VEL, same target: no Tier 0", kind(v) == "DONE", f"{evt_str(v)} (need DONE)"))
    return out


def j_6d_hand_near(log, w, cr):
    cid = "6d_hand_near"
    out = []
    x = round(t0_set(log)[0])                   # fw 2.4.6: set C's thresholds are 9 mm higher (0 on A and B)
    hard, dock = 150 + x, DOCK_HARD_STOP_MM + x

    def in_phase(name, pred=lambda c: c.verb in s05.MOTION_VERBS):
        p = phase(log, cid, w, name)
        cs = cmds_in(log, p[2], p[3]) if p else []
        return next((c for c in cs if pred(c)), None), cs, p

    v, _, _ = in_phase("creep")
    out.append(row(f"6d creep, target at about 10 cm: Tier 0 at {hard} on one frame",
                   kind(v) == "TIER0" and v.evt.get("why") == "near" and v.evt.get("t0") == hard,
                   f"{evt_str(v)} (need TIER0 why=near t0={hard})"))
    v, _, _ = in_phase("back")
    out.append(row("6d backward with the target there: allowed", kind(v) == "DONE" and v.evt.get("dist", 0) < 0,
                   f"{evt_str(v)} (need DONE, dist < 0)"))
    v, _, _ = in_phase("pivot")
    out.append(row("6d pivot with the target there: Tier 0 (pivot rule unchanged)", kind(v) == "TIER0",
                   f"{evt_str(v)} (need TIER0)"))
    v, cs, p = in_phase("dock")
    st = next((c.st for c in cs if c.verb == "STATUS" and c.st), None)
    out.append(row(f"6d DOCK ON, DRIVE 40 creep: through (Tier 0 at {dock})",
                   kind(v) == "DONE" and st is not None and st.get("dock") == 1,
                   f"{evt_str(v)}, ST dock={st.get('dock') if st else None} (need DONE, dock=1)"))
    v, _, _ = in_phase("after_dock")
    out.append(row(f"6d next DRIVE 40 creep without DOCK: Tier 0 at {hard}",
                   kind(v) == "TIER0" and v.evt.get("t0") == hard, f"{evt_str(v)} (need TIER0 t0={hard})"))
    v, cs, _ = in_phase("dock_slow")
    st = next((c.st for c in cs if c.verb == "STATUS" and c.st), None)
    ok = v is not None and v.reply and v.reply.get("reason") == "dock_needs_creep" and st is not None and st.get("dock") == 0
    out.append(row("6d DOCK ON, DRIVE slow: REJ dock_needs_creep, DOCK used up", ok,
                   f"{evt_str(v)}, ST dock={st.get('dock') if st else None} (need REJ dock_needs_creep, dock=0)"))
    return out


# ---------------- 6e ----------------

def _st_after(log, cid, w, name):
    p = phase(log, cid, w, name)
    cs = cmds_in(log, p[2], p[3]) if p else []
    st = [c.st for c in cs if c.verb == "STATUS" and c.st]
    mv = next((c for c in cs if c.verb in s05.MOTION_VERBS), None)
    return (st[-1] if st else None), mv


def j_6e_pose(log, w, cr):
    cid, out, mm, dg = "6e_pose", [], cr["pose_match_mm"], cr["pose_match_deg"]
    st, _ = _st_after(log, cid, w, "reset")
    out.append(row("6e POSE RESET: x=y=h=0", st is not None and (st["x"], st["y"], st["h"]) == (0, 0, 0),
                   f"ST x={st and st['x']} y={st and st['y']} h={st and st['h']}"))
    st, c = _st_after(log, cid, w, "drive")
    dist = c.evt.get("dist") if c is not None and c.evt else None
    ok = st is not None and dist is not None and near(st["x"], dist, mm) and abs(st["y"]) <= mm and abs(st["h"]) <= dg
    out.append(row("6e after DRIVE 200 slow: x follows dist", ok,
                   f"EVT dist={dist}, ST x={st and st['x']} y={st and st['y']} h={st and st['h']} "
                   f"(need x within {mm} of dist, |y| <= {mm}, |h| <= {dg})"))
    h0 = st["h"] if st else 0
    st, c = _st_after(log, cid, w, "turn")
    deg = c.evt.get("deg") if c is not None and c.evt else None
    ok = st is not None and deg is not None and near(st["h"], h0 + deg, dg)
    out.append(row("6e after TURN 90 slow: h follows deg", ok,
                   f"EVT deg={deg}, ST h={st and st['h']} (need {h0} + deg within {dg})"))
    st, _ = _st_after(log, cid, w, "set")
    ok = st is not None and near(st["x"], 1000, 2) and near(st["y"], -500, 2) and near(st["h"], 45, 1)
    out.append(row("6e POSE SET 1000 -500 45", ok, f"ST x={st and st['x']} y={st and st['y']} h={st and st['h']}"))
    return out


def j_6e_status(log, w, cr):
    cid = "6e_status"
    p = phase(log, cid, w, "drive")
    cs = cmds_in(log, p[2], p[3]) if p else []
    d = first(cs, "DRIVE 1000 slow")
    st = next((c.st for c in cs if c.verb == "STATUS" and c.st), None)
    ok = d is not None and st is not None and st.get("cmd") == d.seq and st.get("preset") == "slow"
    out = [row("6e ST during DRIVE 1000 slow: cmd and preset", ok,
               f"ST cmd={st and st.get('cmd')} preset={st and st.get('preset')} (need cmd={d and d.seq} preset=slow)")]
    p = phase(log, cid, w, "grid")
    g = next((c for c in cmds_in(log, p[2], p[3]) if c.verb == "GRID"), None) if p else None
    out.append(row("6e GRID: 64 values", g is not None and g.reply and g.reply["type"] == "ACK"
                   and any(m and m["type"] == "GRID" for i, t, k, _, m in log.entries if g.i < i < p[3]),
                   "GRID line received" if g else "no GRID command"))
    return out


# EVT kinds and the checks that produce them on the bench. A kind is required when its check is in the runs given.
KIND_SOURCES = {"DONE": "6c_drive", "CANCELLED": "6c_preempt", "TIER0": "6d_hand_near", "STALL": "6a_stall"}


def j_6e_types(log, w, cr, others=()):
    """Types and kinds over this run up to the check and every other run given (a rerun --from 6c has no STALL)."""
    rx = [m for i, t, k, _, m in log.entries if i < w[1] and k == "RX" and m]
    rx += [m for lg in others for _, _, k, _, m in lg.entries if k == "RX" and m]
    seen = {m["type"] for m in rx}
    kinds = {m["kind"] for m in rx if m["type"] == "EVT"}
    ran = {cid for lg in (log, *others) for cid in CHECKS
           if check_window(lg, cid) and not skips(lg, cid, check_window(lg, cid))}
    out = []
    need = ["HELLO", "ACK", "REJ", "EVT", "ST", "TOF", "GRID"]
    out.append(row("6e message types", all(t in seen for t in need),
                   f"seen {sorted(seen)} (need {need})"))
    need_k = [k for k, src in KIND_SOURCES.items() if src in ran]
    skipped = [f"{k} ({src} not run or a move skipped)" for k, src in KIND_SOURCES.items() if src not in ran]
    out.append(row("6e EVT kinds", all(k in kinds for k in need_k), f"seen {sorted(kinds)} (need {need_k})"
                   + (f"; not required: {', '.join(skipped)}" if skipped else "")))
    st = [m for m in rx if m["type"] == "ST"]
    short = [m for m in st if not all(f in m for f in ST_FIELDS)]
    out.append(row("6e ST fields", st and not short, f"{len(st)} ST lines, {len(short)} missing one of {ST_FIELDS}"))
    t0 = [m for m in rx if m["type"] == "EVT" and m["kind"] == "TIER0"]
    out.append(row("6e EVT TIER0 has t0", t0 and all("t0" in m for m in t0), f"{len(t0)} TIER0 events"))
    until = [c for lg in (log, *others) for c in lg.cmds if (lg is not log or c.i < w[1])
             and c.verb == "UNTIL" and c.evt and c.evt["kind"] == "DONE"]
    out.append(row("6e UNTIL's EVT DONE has why", until and all(c.evt.get("why") in ("tof", "max") for c in until),
                   f"{len(until)} UNTIL DONE events over {1 + len(others)} run(s)"))
    out.append(Row("6e EVT TIMEOUT", "NOT RUN", "the bench cannot slow a wheel without stalling it: "
                   "pi/sim/test_fake_esp32.py covers it"))
    out.append(Row("6e EVT 0 WATCHDOG", "NOT RUN", "stage 05 watchdog test (link_test.py --watchdog)"))
    out.append(Row("6e REJ no_cal", "NOT RUN", "needs the yaw calibration erased: pi/sim/test_fake_esp32.py covers it"))
    return out


def j_6e_link(log, w, cr):
    start = log.note("bench_start")
    a = start[0] if start else 0
    cs = cmds_in(log, a, w[1])
    unanswered = [c for c in cs if c.reply is None or c.reply_t - c.t > cr["reply_timeout_ms"]]
    late = [c for c in cs if c.reply is not None and c.reply_t - c.t > cr["ack_max_ms"]]
    garbled = [g for g in log.garbled if a < g[0] < w[1]]
    timeouts = [c for c in cs if kind(c) == "TIMEOUT"]
    return [row("6e every command answered", not unanswered,
                f"{len(cs)} commands, {len(unanswered)} without a reply in {cr['reply_timeout_ms']} ms"),
            row("6e ACK latency", not late, f"{len(late)} replies later than {cr['ack_max_ms']} ms, worst "
                f"{max((c.reply_t - c.t for c in cs if c.reply is not None), default=0)} ms"),
            row("6e nothing garbled", not garbled, f"{len(garbled)} garbled RX lines"
                + (f" (first {garbled[0][2]!r})" if garbled else "")),
            row("6e no false timeouts", not timeouts, f"{len(timeouts)} EVT TIMEOUT on the bench")]



# ---------------- floor session (s06_floor.py) ----------------
# Judged from the newest run that has each check. Tape readings are NOTE event=measure q=<key> value=<number|skip>;
# a skipped reading makes its row SKIPPED. Angles from two points on a car face measured to line A (a straight tape
# line along the start heading, about 30 cm left of the car): the difference of two distances to a line is the
# points' spacing times the sine of the face's angle to it. Heading is counter-clockwise positive from line A.

FLOOR_TITLES = {
    "f_power": "power before the session",
    "f_setup": "car measurements",
    "f_grids": "ToF grids on the floor at the current tilt",
    "f_speed": "speed holding per preset on the floor",
    "f_drive": "DRIVE 1000 slow against the tape",
    "f_turn": "TURN 90, -90 and 180 slow against line A",
    "f_arc": "ARC 500 -90 slow against line A",
    "f_until": "UNTIL 300 slow toward a box",
    "f_tier0": "Tier 0 stop distance at each preset, toward a box",
    "f_dock": "DOCK to a box face",
    "f_square": "1 m square on the encoders (6b)",
    "f_power_end": "power after the session",
}
FLOOR_CHECKS = list(FLOOR_TITLES)
FLOOR_PRESETS = [("creep", 130), ("slow", 275), ("med", 420), ("fast", 555)]
GRID_OBJECTS = ("box", "shoe", "fruit")
GRID_DISTS = (100, 200, 300, 500)
# Floor gaps are judged at the front-most point (the front tyres). The ToF reads from its face, tof_setback mm
# further back: f_setup's value, else the wheel set's (s06_floor.py logs NOTE event=wheel_set with the set the ESP32
# reported and its setback from pi/config/wheels.yaml: 50 on set B, 59 on C), else this (older logs: set B's).
SETBACK_DEFAULT_MM = 50
# Tier 0 stop distance on the floor: only exit_criteria floor_only tier0_presets run; the others are SKIPPED with
# tier0_skip_why (2026-12-04: creep and slow on set C, med and fast later, with the arm on). Such a row starts with
# PLANNED_SKIP, and s06_floor.py counts it as not a failure.
PLANNED_SKIP = "not run on purpose"
DOCK_GAP_MM = 75                # f_dock aims the front-most point here (go_home's stand-off)
DOCK_HARD_STOP_MM = 80          # firmware config.h from 2.1.3: DOCK's Tier 0 on the ToF


def dock_center(setback):
    """f_dock's UNTIL threshold: the ToF reading with the front-most point DOCK_GAP_MM from the box."""
    return int(round(DOCK_GAP_MM + setback))


def floor_setback(log):
    """(setback mm, where it came from) for the floor rows: typed in f_setup, else the wheel set's (NOTE
    event=wheel_set), else SETBACK_DEFAULT_MM."""
    v = setup_values(log).get("tof_setback")
    if v is not None:
        return v, "f_setup"
    n = [d for i, t, d in log.notes if d.get("event") == "wheel_set" and d.get("setback") not in (None, "None")]
    if n:
        return float(n[-1]["setback"]), f"wheel set {n[-1].get('ws')}"
    return SETBACK_DEFAULT_MM, "default"


def tier0_presets(cr):
    """[(name, mm/s)] the floor Tier 0 check runs (exit_criteria floor_only tier0_presets; all four if absent)."""
    want = cr["floor_only"].get("tier0_presets")
    return [(n, v) for n, v in FLOOR_PRESETS if want is None or n in want]


def planned_skip(r):
    """A row skipped on purpose (exit_criteria), not for a missing reading: not a failure."""
    return r.status == "SKIPPED" and r.detail.startswith(PLANNED_SKIP)
TIER0_START_MM = {"creep": 600, "slow": 900, "med": 1200, "fast": 1500}
TURNS = [("left", "TURN 90 slow", 90, "front"), ("right", "TURN -90 slow", -90, "rear"),
         ("back", "TURN 180 slow", 180, "right")]
SETUP_KEYS = [("side_spacing", "spacing of the two side points"), ("front_spacing", "spacing of the two front points"),
              ("rear_spacing", "spacing of the two rear points"),
              ("box_length", "grey chassis box length, without the wheels"),
              ("box_width", "grey chassis box width, without the wheels"),
              ("length", "length including the wheels, front-most to rear-most"),
              ("width", "width including the wheels, the widest point"),
              ("tof_setback", "ToF face behind the front-most point"),
              ("tof_side", "ToF center left of the car's center line"),
              ("pivot_ahead", "rear axle to front-most point"), ("wheelbase", "front axle to rear axle")]


NEW_SETUP_KEYS = {"box_length", "box_width"}     # added 2026-12-05


def measure(log, cid, w, q):
    """A typed reading: float, None if skipped, or KeyError if never asked."""
    n = [d for i, t, d in log.notes if w[0] < i < w[1] and d.get("event") == "measure" and str(d.get("id")) == cid
         and str(d.get("q")) == q]
    if not n:
        raise KeyError(q)
    v = n[-1].get("value")
    return None if str(v) == "skip" else float(v)


def setup_values(log):
    """Car measurements: from f_setup in this log, or carried in by s06_floor.py (NOTE event=setup)."""
    out = {}
    for i, t, d in log.notes:
        if d.get("event") == "measure" and str(d.get("id")) == "f_setup" and str(d.get("value")) != "skip":
            out[str(d.get("q"))] = float(d.get("value"))
        if d.get("event") == "setup":
            out.update({k: float(v) for k, v in d.items() if k not in ("event", "from")})
    return out


def face_heading(face, a, b, spacing):
    """Heading (deg, CCW positive) of the car from the readings to line A of two points on one face.
    left side: front then rear; front face: left then right; rear face: left then right; right side: front then rear."""
    s = max(-1.0, min(1.0, (a - b) / spacing))
    e = math.degrees(math.asin(s))
    return {"left": -e, "front": 90 + e, "rear": -90 - e, "right": 180 + e}[face]


def tof_after(log, cid, w, name):
    p = phase(log, cid, w, name)
    n = [d for i, t, d in log.notes if p and p[2] < i < p[3] and d.get("event") == "tof_after"]
    return n[-1].get("center") if n else None


def _sk(name, why):
    return Row(name, "SKIPPED", why)


def j_f_power(log, w, cr, cid="f_power", label="floor power"):
    f = cr["floor_only"]
    n = [d for i, t, d in log.notes if w[0] < i < w[1] and d.get("event") == "power"]
    d = n[-1] if n else {}
    out = [row(f"{label}: Pi not throttled", str(d.get("throttled")) == "0x0",
               f"vcgencmd get_throttled {d.get('throttled')} (need 0x0)")]
    v = d.get("ext5v")
    out.append(row(f"{label}: Pi 5 V input", v not in (None, "none") and float(v) >= f["ext5v_min_v"],
                   f"EXT5V {v} V (need {f['ext5v_min_v']} or more)"))
    b = measure(log, cid, w, "battery")
    out.append(_sk(f"{label}: battery", "not measured") if b is None else
               row(f"{label}: battery", b >= f["battery_min_v"], f"{b:g} V typed in (need {f['battery_min_v']} or more)"))
    return out


def j_f_power_end(log, w, cr):
    return j_f_power(log, w, cr, "f_power_end", "floor power at the end")


def j_f_setup(log, w, cr):
    out = []
    for k, label in SETUP_KEYS:
        try:
            v = measure(log, "f_setup", w, k)
        except KeyError:
            if k in NEW_SETUP_KEYS:                 # never asked in a log before 2026-12-05: no row
                continue
            v = None
        need = k.endswith("spacing")
        out.append(_sk(f"floor setup: {label}", "not measured" + (" (the angle checks need it)" if need else ""))
                   if v is None else Row(f"floor setup: {label}", "PASS", f"{v:g} mm"))
    return out


def grid_sets(log, cid, w):
    """{phase name: [64-value grids]} for the GRID replies in each phase."""
    out = {}
    for name, d, a, b, t in phases(log, cid, w):
        out[name] = [m["grid"] for i, t2, k, _, m in log.entries if a < i < b and k == "RX" and m and m["type"] == "GRID"]
    return out


def baseline_flags(base, grids, frac=0.8):
    """Zones under frac x the open-floor baseline on two grids in a row (the planned 6d rule)."""
    flagged = set()
    for g1, g2 in zip(grids, grids[1:]):
        for z in range(64):
            if g1[z] < frac * base[z] and g2[z] < frac * base[z]:
                flagged.add(z)
    return flagged


def j_f_grids(log, w, cr):
    sets = grid_sets(log, "f_grids", w)
    opens = sets.get("open", [])
    out = [row("floor grids: open floor", len(opens) >= 3, f"{len(opens)} grids (need 3)")]
    base = [statistics.median(g[z] for g in opens) for z in range(64)] if opens else None
    for obj in GRID_OBJECTS:
        for d in GRID_DISTS:
            gs = sets.get(f"{obj}_{d}")
            name = f"floor grids: {obj} at {d} mm"
            if gs is None:
                out.append(Row(name, "FAIL", "phase missing from the log"))
                continue
            detail = f"{len(gs)} grids"
            if base and len(gs) >= 2:
                fl = baseline_flags(base, gs)
                rows_ = sorted({z // 8 for z in fl})
                cols = sorted({z % 8 for z in fl})
                near = min((min(g[z] for g in gs) for z in fl), default=None)
                cen = min(g[r * 8 + c] for g in gs for r in range(7) for c in range(2, 6))
                detail += (f"; 80% rule: {len(fl)} zones" + (f" (rows {rows_}, cols {cols}), nearest {near} mm"
                                                              if fl else "") + f"; ToF center now {cen} mm")
            out.append(row(name, len(gs) >= 2, detail + " (need 2 or more)"))
    return out


def j_f_speed(log, w, cr):
    f, out = cr["floor_only"], []
    for name, v in FLOOR_PRESETS:
        p = phase(log, "f_speed", w, name)
        if p is None:
            out.append(Row(f"floor speed {name}", "FAIL", "phase missing from the log"))
            continue
        s = [m for t, m in sts(log, p[2], p[3], p[4] + f["speed_settle_ms"]) if m.get("cmd") != 0]
        vl, vr = mean([m["vl"] for m in s]), mean([m["vr"] for m in s])
        tol = v * f["speed_tol_pct"] / 100
        ok = vl is not None and abs(vl - v) <= tol and abs(vr - v) <= tol
        out.append(row(f"floor speed {name}", ok, (f"L {vl:.0f}, R {vr:.0f} mm/s over {len(s)} samples"
                                                   if vl is not None else "no ST") + f" (need {v} +/- {tol:.0f})"))
    return out


def _align(log, cid, w, name):
    """Start heading from the left side readings before the move."""
    sp = setup_values(log).get("side_spacing")
    a, b = measure(log, cid, w, f"{name}_d0f"), measure(log, cid, w, f"{name}_d0r")
    return face_heading("left", a, b, sp) if None not in (a, b, sp) else None


def j_f_drive(log, w, cr):
    f, out, sv = cr["floor_only"], [], setup_values(log)
    for name in ("run1", "run2"):
        p = phase(log, "f_drive", w, name)
        if p is None:
            out.append(Row(f"floor DRIVE 1000 slow {name}", "FAIL", "phase missing from the log"))
            continue
        c = first(cmds_in(log, p[2], p[3]), "DRIVE 1000 slow")
        travel = measure(log, "f_drive", w, f"{name}_travel")
        evt = f", {evt_str(c)}"
        out.append(_sk(f"floor DRIVE 1000 slow {name}: distance", "not measured") if travel is None else
                   row(f"floor DRIVE 1000 slow {name}: distance", kind(c) == "DONE"
                       and abs(travel - 1000) <= f["drive_dist_tol_mm"],
                       f"tape {travel:g} mm{evt} (need DONE, 1000 +/- {f['drive_dist_tol_mm']})"))
        h0 = _align(log, "f_drive", w, name)
        a, b = measure(log, "f_drive", w, f"{name}_d1f"), measure(log, "f_drive", w, f"{name}_d1r")
        if None in (h0, a, b) or not sv.get("side_spacing"):
            out.append(_sk(f"floor DRIVE 1000 slow {name}: heading", "a reading or the side spacing is missing"))
        else:
            dh = face_heading("left", a, b, sv["side_spacing"]) - h0
            out.append(row(f"floor DRIVE 1000 slow {name}: heading", abs(dh) <= f["drive_heading_tol_deg"],
                           f"heading change {dh:+.1f} deg by tape, EVT deg={c.evt.get('deg') if c and c.evt else None}"
                           f" (need within {f['drive_heading_tol_deg']})"))
    return out


def _turn_row(log, cid, w, name, cmd, want, face, tol, label, agree=10):
    sv = setup_values(log)
    p = phase(log, cid, w, name)
    if p is None:
        return Row(label, "FAIL", "phase missing from the log")
    c = first(cmds_in(log, p[2], p[3]), cmd)
    h0 = _align(log, cid, w, name)
    sp = sv.get("side_spacing" if face in ("left", "right") else f"{face}_spacing")
    a, b = measure(log, cid, w, f"{name}_a"), measure(log, cid, w, f"{name}_b")
    if None in (h0, a, b, sp):
        return _sk(label, f"a reading or the {face} spacing is missing; {evt_str(c)}")
    turned = face_heading(face, a, b, sp) - h0
    err = turned - want
    edeg = c.evt.get("deg") if c and c.evt else None
    # The tape alone cannot tell a finished turn from a face measured crossways to line A (asin clamps near +/-90),
    # so the EVT's own angle must agree with it (2026-10-31: TURN -90 at -85.5 by tape, EVT deg=-7).
    off = None if edeg is None else (turned - edeg + 180) % 360 - 180
    ok = kind(c) == "DONE" and abs(err) <= tol and off is not None and abs(off) <= agree
    why = ""
    if off is not None and abs(off) > agree:
        why = (f"; tape and EVT deg disagree by {off:+.1f} deg (at most {agree}): check that the {face.upper()} face "
               f"was the one facing line A")
    return row(label, ok, f"turned {turned:+.1f} deg by tape (error {err:+.1f}), {evt_str(c)} (need DONE, error "
                          f"within {tol}, EVT deg within {agree} of the tape){why}")


def j_f_turn(log, w, cr):
    tol, agree = cr["floor_only"]["turn_deg_tol"], cr["floor_only"].get("turn_evt_agree_deg", 10)
    return [_turn_row(log, "f_turn", w, n, c, want, face, tol, f"floor {c}", agree) for n, c, want, face in TURNS]


def j_f_arc(log, w, cr):
    r = _turn_row(log, "f_arc", w, "arc", "ARC 500 -90 slow", -90, "rear", cr["floor_only"]["arc_deg_tol"],
                  "floor ARC 500 -90 slow", cr["floor_only"].get("turn_evt_agree_deg", 10))
    f = moving_turn_factor(log, w)
    if f is not None:
        r.detail += (f"; moving-turn factor {f:.2f} (EVT deg / de: the gyro's turn over the encoders' yaw; "
                     "pi/config/wheels.yaml moving_turn_factor, config.h WHEEL_MOVE_TURN_*)")
    return [r]


def moving_turn_factor(log, w):
    """f_arc's EVT deg (the gyro) over de (the encoder yaw at the pivot calibration): the share of a wheel-speed turn
    the body makes while moving. None without a gyro ARC EVT."""
    p = phase(log, "f_arc", w, "arc")
    c = first(cmds_in(log, p[2], p[3]), "ARC 500 -90 slow") if p else None
    e = c.evt if c is not None else None
    if not e or e.get("hs") != "gyro" or not e.get("de"):
        return None
    return e["deg"] / e["de"]


def j_f_until(log, w, cr):
    tol = cr["floor_only"]["until_stop_tol_mm"]
    sb, src = floor_setback(log)
    p = phase(log, "f_until", w, "until")
    c = first(cmds_in(log, p[2], p[3]), "UNTIL 300 slow 1500") if p else None
    t = tof_after(log, "f_until", w, "until")
    try:
        gap = measure(log, "f_until", w, "until_gap")             # box face to the front-most point
    except KeyError:
        try:                                                     # logs before 2026-10-24: tape to the ToF face
            tape = measure(log, "f_until", w, "until_tape")
            gap = None if tape is None else tape - sb
        except KeyError:
            gap = None
    want = 300 - sb
    ok = (kind(c) == "DONE" and c.evt.get("why") == "tof" and t is not None and abs(t - 300) <= tol
          and (gap is None or abs(gap - want) <= tol))
    return [row("floor UNTIL 300 slow toward a box", ok, f"{evt_str(c)}, ToF center at rest {t} mm, front-most gap "
                f"by tape {f'{gap:g} mm' if gap is not None else 'not measured'} (need DONE why=tof, ToF 300 +/- "
                f"{tol}, front-most gap {want:g} +/- {tol} with the {sb:g} mm setback, {src})")]


def j_f_tier0(log, w, cr):
    sb, src = floor_setback(log)
    tof_lim, out = cr["floor_only"]["tier0_stop_min_tof_mm"], []
    lim = tof_lim - sb                                           # the same stop, judged at the front-most point
    run = dict(tier0_presets(cr))
    for name, v in FLOOR_PRESETS:
        label = f"floor Tier 0 at {name} ({v} mm/s)"
        p = phase(log, "f_tier0", w, name)
        if name not in run and p is None:
            out.append(_sk(label, f"{PLANNED_SKIP}: {cr['floor_only'].get('tier0_skip_why', 'not in tier0_presets')} "
                                  "(exit_criteria floor_only tier0_presets)"))
            continue
        if p is None:
            out.append(Row(label, "NOT RUN", "not reached (the session stops at the first Tier 0 failure)"))
            continue
        vs = [c for c in cmds_in(log, p[2], p[3]) if c.verb == "VEL"]
        stop = next((c for c in vs if kind(c) == "TIER0"), None)
        backup = any(d.get("event") == "pi_backup" for i, t, d in log.notes if p[2] < i < p[3])
        gap = measure(log, "f_tier0", w, f"{name}_gap")
        t = tof_after(log, "f_tier0", w, name)
        if stop is None or backup:
            out.append(row(label, False, f"no EVT TIER0{' (the Pi braked as a backup)' if backup else ''}; "
                           f"last VEL {evt_str(vs[-1]) if vs else 'none'}"))
        elif gap is None:
            out.append(_sk(label, f"{evt_str(stop)}, ToF center at rest {t} mm, gap not measured"))
        else:
            out.append(row(label, gap >= lim, f"front-most gap {gap:g} mm by tape, ToF center at rest {t} mm, "
                           f"{evt_str(stop)} (need TIER0, front-most gap {lim:g} or more: ToF face {tof_lim} less the "
                           f"{sb:g} mm setback, {src})"))
    return out


def j_f_dock(log, w, cr):
    lo, hi = cr["floor_only"]["dock_standoff_mm"]
    sb, src = floor_setback(log)
    center = dock_center(sb)
    out = []
    for name in ("dock1", "dock2"):
        p = phase(log, "f_dock", w, name)
        if p is None:
            out.append(Row(f"floor DOCK {name}", "FAIL", "phase missing from the log"))
            continue
        us = [x for x in cmds_in(log, p[2], p[3]) if x.verb == "UNTIL"]
        c = us[0] if us else None
        sent = " ".join([c.verb] + c.args) if c else "no UNTIL"
        gap = measure(log, "f_dock", w, f"{name}_gap")
        t = tof_after(log, "f_dock", w, name)
        aimed = c is not None and c.args[:2] == [str(center), "creep"]
        if gap is None:
            out.append(_sk(f"floor DOCK {name}", f"{sent}: {evt_str(c)}, ToF center {t} mm, gap not measured"))
            continue
        setback = (f"; ToF at rest minus the front-most gap is {t - gap:g} mm (setback in use {sb:g}, {src})"
                   if t is not None else "")
        out.append(row(f"floor DOCK {name}", aimed and kind(c) == "DONE" and lo <= gap <= hi,
                       f"{sent}: {evt_str(c)}, front-most gap {gap:g} mm by tape, ToF center at rest {t} mm{setback} "
                       f"(need UNTIL {center} creep = {DOCK_GAP_MM} + the {sb:g} mm setback ({src}), DONE, front-most "
                       f"gap {lo} to {hi})"))
    return out


def j_f_square(log, w, cr):
    f, sv = cr["floor_only"], setup_values(log)
    p = phase(log, "f_square", w, "square")
    if p is None:
        return [Row("floor square: pose error", "FAIL", "phase missing from the log")]
    cs = cmds_in(log, p[2], p[3])
    moves = [c for c in cs if c.verb in ("DRIVE", "TURN")]
    bad = [evt_str(c) for c in moves if kind(c) != "DONE"]
    st = [c.st for c in cs if c.verb == "STATUS" and c.st]
    end = st[-1] if st else None
    x_t = measure(log, "f_square", w, "square_x")
    h0 = _align(log, "f_square", w, "square")
    d0 = (measure(log, "f_square", w, "square_d0f"), measure(log, "f_square", w, "square_d0r"))
    d1 = (measure(log, "f_square", w, "square_d1f"), measure(log, "f_square", w, "square_d1r"))
    if bad or len(moves) != 8:
        return [row("floor square: pose error", False, f"{len(moves)} moves (need 8), not DONE: {bad}")]
    if None in (x_t, h0, end, *d0, *d1) or not sv.get("side_spacing"):
        return [_sk("floor square: pose error", "a reading, the side spacing or the final ST is missing")]
    y_t = (d0[0] + d0[1]) / 2 - (d1[0] + d1[1]) / 2          # nearer line A = further left
    h_t = face_heading("left", *d1, sv["side_spacing"]) - h0
    err = math.hypot(x_t - end["x"], y_t - end["y"])
    pct = 100 * err / 4000
    return [row("floor square: pose error", pct <= f["pose_drift_pct"],
                f"tape x {x_t:+.0f} y {y_t:+.0f} mm h {h_t:+.1f} deg, encoder pose x {end['x']} y {end['y']} "
                f"h {end['h']}: error {err:.0f} mm = {pct:.1f}% of 4 m (need {f['pose_drift_pct']}% or less); "
                f"the car ended {math.hypot(x_t, y_t):.0f} mm from where it started")]


FLOOR_STEP_ROWS = {
    ("f_speed", n): [f"floor speed {n}"] for n, _ in FLOOR_PRESETS}
FLOOR_STEP_ROWS.update({("f_drive", n): [f"floor DRIVE 1000 slow {n}"] for n in ("run1", "run2")})
FLOOR_STEP_ROWS.update({("f_turn", n): [f"floor {c}"] for n, c, _, _ in TURNS})
FLOOR_STEP_ROWS.update({("f_arc", "arc"): ["floor ARC"], ("f_until", "until"): ["floor UNTIL"],
                        ("f_square", "square"): ["floor square"]})
FLOOR_STEP_ROWS.update({("f_tier0", n): [f"floor Tier 0 at {n} "] for n, _ in FLOOR_PRESETS})
FLOOR_STEP_ROWS.update({("f_dock", n): [f"floor DOCK {n}"] for n in ("dock1", "dock2")})
FLOOR_STEP_ROWS.update({("f_grids", f"{o}_{d}"): [f"floor grids: {o} at {d} mm"]
                        for o in GRID_OBJECTS for d in GRID_DISTS})
FLOOR_STEP_ROWS[("f_grids", "open")] = ["floor grids: open floor"]
STEP_ROWS.update(FLOOR_STEP_ROWS)
TITLES.update(FLOOR_TITLES)

JUDGES = {cid: globals()["j_" + cid] for cid in CHECKS + FLOOR_CHECKS}


def skips(log, cid, w):
    """{phase name: note attrs} for the moves s06_bench.py skipped because the target was out of range.
    Runs before c1/c2 were logged: the two recheck frames are the last two TOF lines before the note."""
    out = {}
    for i, t, d in log.notes:
        if w[0] < i < w[1] and d.get("event") == "skip" and str(d.get("id")) == cid:
            d = dict(d)
            if "c1" not in d:
                tofs = [m["c"] for j, _, k, _, m in log.entries if j < i and k == "RX" and m and m["type"] == "TOF"]
                if len(tofs) >= 2:
                    d["c1"], d["c2"] = tofs[-2], tofs[-1]
            out[str(d.get("name"))] = d
    return out


def target_moves(log, cid, w, lim):
    """{phase name: (before, after 1, after 2, change)} for the moves whose ToF center, re-read on two fresh frames
    after the move (NOTE event=target_after), is more than lim mm from the reading before it. Wheels up the car does
    not move, so the target did: a hand, a book sliding."""
    out = {}
    for i, t, d in log.notes:
        if w[0] < i < w[1] and d.get("event") == "target_after" and str(d.get("id")) == cid:
            try:
                b, after = float(d["before"]), [float(d["c1"]), float(d["c2"])]
            except (KeyError, TypeError, ValueError):            # no ToF frame after the move: cannot tell
                continue
            ch = max(after, key=lambda a: abs(a - b)) - b
            if abs(ch) > lim:
                out[str(d.get("name"))] = (d["before"], d["c1"], d["c2"], ch)
    return out


def moved_row(r, m, lim):
    """A FAIL row whose target moved during the move: not judged, repeat it."""
    b, c1, c2, ch = m
    return Row(r.name, "SKIPPED", f"target moved, repeat: ToF center {b} mm before the move, {c1} and {c2} mm after "
                                  f"({ch:+.0f} mm, limit {lim}), not judged. Was: {r.detail}")


def apply_skips(log, cid, w, rows, cr):
    """Rows of skipped moves become SKIPPED; FAIL rows of moves whose target moved become SKIPPED, target moved."""
    out = []
    sk = skips(log, cid, w)
    lim = cr["target_moved_max_mm"]
    mv = target_moves(log, cid, w, lim)
    for r in rows:
        name = next((n for n in sk if any(r.name.startswith(x) for x in STEP_ROWS.get((cid, n), ()))), None)
        moved = next((n for n in mv if any(r.name.startswith(x) for x in STEP_ROWS.get((cid, n), ()))), None)
        if name is None and moved is not None and r.status == "FAIL":
            out.append(moved_row(r, mv[moved], lim))
        elif name is None:
            out.append(r)
        else:
            d = sk[name]
            frames = f"{d.get('c1')} and {d.get('c2')} mm" if "c1" in d else f"{d.get('center')} mm"
            out.append(Row(r.name, "SKIPPED", f"target out of range before the move: ToF center on the two recheck "
                                              f"frames {frames} (need both {d.get('lo')} to {d.get('hi')}), "
                                              "not moved, not judged"))
    return out


def judge_check(text, cid, cr, log=None, others=()):
    log = log or s05.parse_log(text)
    w = check_window(log, cid)
    if w is None:
        return [Row(f"{cid} {TITLES[cid]}", "NOT RUN", "check missing from the log")]
    try:
        if cid == "6e_types":
            return j_6e_types(log, w, cr, [lg for lg in others if lg is not log])
        return apply_skips(log, cid, w, JUDGES[cid](log, w, cr), cr)
    except (KeyError, TypeError, AttributeError) as e:          # a malformed run: say so instead of crashing
        return [Row(f"{cid} {TITLES[cid]}", "FAIL", f"could not judge: {type(e).__name__} {e}")]


def judge_partial(text, cid, cr):
    """judge_check on a check still running: from its check_start to the end of the log so far. Rows for phases
    that have not run yet come out as FAIL (phase missing); s06_bench.py prints only the rows a step names."""
    log = s05.parse_log(text)
    a = log.note("check_start", id=cid)
    if a is None or cid == "6e_types":
        return []
    try:
        return apply_skips(log, cid, (a[0], 10 ** 9), JUDGES[cid](log, (a[0], 10 ** 9), cr), cr)
    except (KeyError, TypeError, AttributeError):
        return []


class Report:
    def __init__(self, rows):
        self.rows = rows

    @property
    def passed(self):
        bench = [r for r in self.rows if not r.name.startswith("floor ")]
        return bool(bench) and all(r.status == "PASS" or (r.status == "NOT RUN" and "check missing" not in r.detail)
                                   for r in bench)        # SKIPPED is not a FAIL, but not a pass either

    def text(self):
        lines = [r.line() for r in self.rows]
        missing = sum(r.status == "NOT RUN" and "check missing" in r.detail for r in self.rows)
        fl = [r for r in self.rows if r.name.startswith("floor ")]
        if all(r.status == "NOT RUN" for r in fl):
            floor_line = f"({len(fl)} floor checks NOT RUN, they wait for the floor session)"
        else:
            floor_line = ("FLOOR: " + ", ".join(f"{sum(r.status == s for r in fl)} {s}"
                                                for s in ("PASS", "FAIL", "SKIPPED", "NOT RUN")))
        if self.passed:
            lines.append(f"ALL BENCH CHECKS PASS {floor_line}")
        else:
            bench = [r for r in self.rows if not r.name.startswith("floor ")]
            lines.append(f"BENCH NOT PASSED: {sum(r.status == 'FAIL' for r in bench)} FAIL, "
                         f"{sum(r.status == 'SKIPPED' for r in bench)} SKIPPED (target out of range or moved, rerun them), "
                         f"{missing} bench checks not run {floor_line}")
        return "\n".join(lines)


def analyze(texts, cr):
    """One log text or a list (oldest first): each check from the newest log that has it."""
    if isinstance(texts, str):
        texts = [texts]
    logs = [s05.parse_log(t) for t in texts]
    rows = []
    for cid in CHECKS:
        log = next((lg for lg in reversed(logs) if check_window(lg, cid)), logs[-1])
        rows += judge_check(None, cid, cr, log=log, others=logs)
    for cid in FLOOR_CHECKS:
        log = next((lg for lg in reversed(logs) if check_window(lg, cid)), None)
        if log is None:
            rows.append(Row(f"floor {cid}", "NOT RUN", f"{FLOOR_TITLES[cid]}: needs the floor session "
                                                       "(pi/tools/s06_floor.py)"))
        else:
            rows += judge_check(None, cid, cr, log=log)
    return Report(rows)


def find_logs(args):
    if not args:
        out = []
        for pat in ("*-s06", "*-s06floor"):
            runs = sorted(d for d in RUNS_DIR.glob(pat) if (d / "bridge.log").exists())
            out += [runs[-1] / "bridge.log"] if runs else []
        if not out:
            raise SystemExit(f"no *-s06 or *-s06floor run with a bridge.log in {RUNS_DIR}")
        return sorted(out, key=lambda p: p.parent.name)
    out = []
    for a in args:
        p = Path(a)
        p = p if p.exists() else RUNS_DIR / a
        out.append(p / "bridge.log" if p.is_dir() else p)
    return sorted(out, key=lambda p: p.parent.name)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="*", help="run IDs, run folders or bridge.logs (default: newest *-s06 run)")
    args = ap.parse_args()
    paths = find_logs(args.runs)
    rep = analyze([p.read_text(errors="replace") for p in paths], load_criteria())
    print("Stage 06 bench check: " + ", ".join(str(p) for p in paths))
    print(rep.text())
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
