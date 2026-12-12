#!/usr/bin/env python3
"""Stage 04 IMU check: reads an s04_imu.py run and prints PASS, FAIL, SKIPPED or NOT RUN per criterion.

Thresholds are in pi/config/exit_criteria.yaml (s04). Every check is cut out of bridge.log by its
`NOTE event=check_start id=<id>` / `check_end` pair, and inside that by `NOTE event=phase` lines (by line order,
docs/logging.md), as check_s06.py does. Headings come from ST (fw 2.2.0-imu): hg the gyro, he the encoders.

  4_scan    HELLO fw, the I2C scan (ToF and IMU addresses), imu=ok with the gyro heading in use, the bias
  4_drift   car untouched: gyro heading drift per minute, the encoders still, IMU reads at 200 Hz, none failed
  4_turns   hand turns against a straight edge: 90 left, 90 right, 360 left, the gyro heading change of each
  4_timing  IMU POLL OFF (2.1.3's I2C bus) against ON: loop time, ToF data age, ToF read time and frame gaps
  4_tier0   Tier 0 with the IMU polled: fast stopped and creep not at about 23 cm, creep stopped at about 11 cm

Usage:
  python3 pi/tools/check_s04.py                      # newest ~/runs/*-s04 run
  python3 pi/tools/check_s04.py 20261030-090300-s04
  python3 pi/tools/check_s04.py RUN1 RUN2            # each check from the newest run that has it (after --from)
"""

import argparse
import statistics
import sys
from pathlib import Path

import yaml

import check_s05 as s05
from check_s06 import Row, check_window, cmds_in, evt_str, first, kind, moved_row, phase, row, sts, target_moves
from run_common import RUNS_DIR, fw_at_least

TITLES = {
    "4_scan": "I2C scan, firmware, IMU healthy",
    "4_drift": "car untouched: gyro drift",
    "4_turns": "hand turns against a straight edge: 90 left, 90 right, 360 left",
    "4_timing": "loop time and ToF data age: IMU POLL OFF (2.1.3's bus) against ON",
    "4_tier0": "Tier 0 with the IMU polled, as on 2.1.3",
}
CHECKS = list(TITLES)
TURNS = [("left90", 90, "turn90_tol_deg", "90 left"), ("right90", -90, "turn90_tol_deg", "90 right"),
         ("left360", 360, "turn360_tol_deg", "360 left")]
# 4_timing rows: (label, ST key, mean or max, margin key, unit)
TIMING = [("loop time mean", "lpm", "mean", "margin_loop_mean_us", "us"),
          ("loop time max", "lpx", "max", "margin_loop_max_us", "us"),
          ("ToF data age mean", "tam", "mean", "margin_tof_age_mean_ms", "ms"),
          ("ToF data age max", "tax", "max", "margin_tof_age_max_ms", "ms"),
          ("ToF read mean", "trm", "mean", "margin_tof_read_mean_ms", "ms"),
          ("ToF frame gap max", "tfx", "max", "margin_tof_gap_max_ms", "ms"),
          ("control cycle gap max", "lgx", "max", "margin_loop_gap_max_ms", "ms")]
# (check, phase): the rows that phase settles, by name prefix. s04_imu.py prints them right after the step.
STEP_ROWS = {
    ("4_turns", "left90"): ["4 turn 90 left"],
    ("4_turns", "right90"): ["4 turn 90 right"],
    ("4_turns", "left360"): ["4 turn 360 left"],
    ("4_tier0", "fast"): ["4 Tier 0 fast VEL"],
    ("4_tier0", "creep"): ["4 Tier 0 creep VEL, target at"],
    ("4_tier0", "near"): ["4 Tier 0 creep VEL, target under"],
}


def load_criteria(path=s05.CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["s04"]


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def unwrap(hs):
    """Cumulative heading change along a list of wrapped headings, and the largest step between two of them."""
    total, jump = 0.0, 0.0
    for a, b in zip(hs, hs[1:]):
        d = wrap(b - a)
        total += d
        jump = max(jump, abs(d))
    return total, jump


def st_in(log, cid, w, name, **match):
    p = phase(log, cid, w, name, **match)
    return None if p is None else sts(log, p[2], p[3])


def addrs(st):
    return [] if st is None else [a.upper().replace("0X", "0x") for a in str(st.get("i2c", "")).split(",")]


# ---------------- checks ----------------

def j_4_scan(log, w, cr):
    hellos = [m for i, t, k, _, m in log.entries if i < w[1] and k == "RX" and m and m["type"] == "HELLO"]
    fw = hellos[-1]["fw"] if hellos else None
    s = sts(log, *w)
    last = s[-1][1] if s else None
    found = addrs(last)
    imu_at = [a for a in cr["imu_addrs"] if a in found]
    ok_st = next((m for _, m in s if m.get("imu") == "ok"), None)
    gb = ok_st.get("gb") if ok_st else None
    want = str(cr["fw_min"])
    return [row("4 fw version", fw_at_least(fw, want), f"HELLO fw={fw} (need {want} or later)"),
            row("4 I2C scan: ToF", cr["tof_addr"] in found, f"ST i2c={last and last.get('i2c')} "
                f"(need {cr['tof_addr']})"),
            row("4 I2C scan: IMU", len(imu_at) == 1, f"IMU at {', '.join(imu_at) or 'none'} (need one of "
                f"{', '.join(cr['imu_addrs'])})"),
            row("4 IMU healthy, gyro heading in use", ok_st is not None and ok_st.get("hs") == "gyro"
                and ok_st.get("imuon") == 1, f"first ST with imu=ok: hs={ok_st and ok_st.get('hs')} imuon="
                f"{ok_st and ok_st.get('imuon')}" if ok_st else f"no ST with imu=ok in {cr['imu_ok_wait_s']} s "
                f"(last imu={last and last.get('imu')})"),
            row("4 gyro bias", gb is not None and abs(gb) <= cr["bias_max_dps"],
                f"gb={gb} deg/s (need within +/-{cr['bias_max_dps']})")]


def j_4_drift(log, w, cr):
    s = st_in(log, "4_drift", w, "drift")
    if not s or len(s) < 2:
        return [Row("4 drift", "FAIL", "no ST lines in the drift phase")]
    t0, a = s[0]
    t1, b = s[-1]
    mins = (t1 - t0) / 60000
    hg, _ = unwrap([m["hg"] for _, m in s])
    he, _ = unwrap([m["he"] for _, m in s])
    excursion = max(abs(unwrap([m["hg"] for _, m in s[:k + 1]])[0]) for k in range(len(s)))
    rate = abs(hg) / mins if mins > 0 else None
    bad = [m for _, m in s if m.get("imu") != "ok" or m.get("hs") != "gyro"]
    full = [m["irn"] for _, m in s if m.get("lpm", 0) > 0]
    hz = min(full) / 5 if full else None
    fails, sat = b.get("ifl", 0) - a.get("ifl", 0), b.get("isat", 0) - a.get("isat", 0)
    gbs = [m.get("gb") for _, m in s if m.get("gb") is not None]
    return [row("4 drift duration", mins >= cr["drift_minutes"] * 0.98,
                f"{mins:.2f} min of ST (need {cr['drift_minutes']})"),
            row("4 drift rate", rate is not None and rate <= cr["drift_max_deg_per_min"],
                f"gyro heading {hg:+.2f} deg in {mins:.2f} min = {rate:.2f} deg/min (need at most "
                f"{cr['drift_max_deg_per_min']}); largest excursion {excursion:.2f} deg; bias "
                f"{min(gbs, default=0):.3f} to {max(gbs, default=0):.3f} deg/s" if rate is not None else "no time"),
            row("4 drift: the car untouched", abs(he) <= cr["still_he_max_deg"],
                f"encoder heading {he:+.2f} deg (need within {cr['still_he_max_deg']})"),
            row("4 drift: IMU ok and in use throughout", not bad, f"{len(bad)} of {len(s)} ST lines not imu=ok hs=gyro"),
            row("4 drift: IMU read rate", hz is not None and hz >= cr["imu_rate_min_hz"],
                f"slowest window {hz:.0f} Hz (need {cr['imu_rate_min_hz']})" if hz is not None else "no full window"),
            row("4 drift: no failed or clipped IMU reads", fails <= cr["imu_fail_max"] and sat == 0,
                f"{fails} failed (need at most {cr['imu_fail_max']}), {sat} clipped")]


def turn_row(log, w, cr, name, want, tol_key, label):
    before, during, after = (st_in(log, "4_turns", w, p, turn=name) for p in ("before", "turning", "after"))
    rname = f"4 turn {label}"
    if not before or not after:
        return Row(rname, "FAIL", "no ST before or after the turn")
    seq = [before[-1][1]["hg"]] + [m["hg"] for _, m in during or []] + [m["hg"] for _, m in after]
    got, jump = unwrap(seq)
    he, _ = unwrap([before[-1][1]["he"]] + [m["he"] for _, m in (during or []) + after])
    tol = cr[tol_key]
    if jump > cr["turn_jump_max_deg"]:
        return Row(rname, "FAIL", f"two ST lines {jump:.0f} deg apart (more than {cr['turn_jump_max_deg']}): turned too "
                                  "fast to follow, do it again more slowly")
    used = after[-1][1].get("hs") == "gyro"
    return row(rname, abs(got - want) <= tol and used,
               f"gyro {got:+.1f} deg (need {want:+d} +/- {tol}); encoders {he:+.1f}; hs={after[-1][1].get('hs')}")


def j_4_turns(log, w, cr):
    return [turn_row(log, w, cr, *t) for t in TURNS]


def agg(s, key, how):
    vals = [m[key] for _, m in s if m.get("lpm", 0) > 0 and key in m]
    if not vals:
        return None
    return statistics.fmean(vals) if how == "mean" else max(vals)


def tof_gap(log, a, b):
    ms = [m["ms"] for i, t, k, _, m in log.entries if a < i < b and k == "RX" and m and m["type"] == "TOF"]
    return max((y - x for x, y in zip(ms, ms[1:])), default=None), len(ms)


def j_4_timing(log, w, cr):
    cid, out = "4_timing", []
    ph = {n: phase(log, cid, w, n) for n in ("off", "on")}
    if None in ph.values():
        return [Row("4 timing", "FAIL", "the off or on phase is missing from the log")]
    s = {n: sts(log, p[2], p[3]) for n, p in ph.items()}
    full = {n: [m for _, m in v if m.get("lpm", 0) > 0] for n, v in s.items()}
    out.append(row("4 timing windows measured", all(full.values()),
                   f"full 5 s windows in ST: off {len(full['off'])} lines, on {len(full['on'])}"))
    if not all(full.values()):
        return out
    off_irn = {m.get("irn") for m in full["off"]}
    out.append(row("4 IMU POLL OFF: no IMU traffic", off_irn == {0} and all(m.get("imu") == "paused" for m in full["off"]),
                   f"IMU reads per window {sorted(off_irn)}, imu={sorted({m.get('imu') for m in full['off']})} "
                   "(need 0, paused)"))
    hz = min(m["irn"] for m in full["on"]) / 5
    out.append(row("4 IMU POLL ON: reads at 200 Hz", hz >= cr["imu_rate_min_hz"] and all(m.get("imu") == "ok"
                   for m in full["on"]), f"slowest window {hz:.0f} Hz (need {cr['imu_rate_min_hz']}), imu="
                   f"{sorted({m.get('imu') for m in full['on']})}"))
    for label, key, how, mkey, unit in TIMING:
        a, b = agg(s["off"], key, how), agg(s["on"], key, how)
        out.append(row(f"4 {label}", b - a <= cr[mkey], f"POLL OFF {a:.0f} {unit}, POLL ON {b:.0f} {unit}: "
                       f"{b - a:+.0f} (margin {cr[mkey]})"))
    for n in ("off", "on"):
        tax, lgx = agg(s[n], "tax", "max"), agg(s[n], "lgx", "max")
        gap, ntof = tof_gap(log, ph[n][2], ph[n][3])
        out.append(row(f"4 absolute, POLL {n.upper()}", tax <= cr["tof_age_max_ms"] and lgx <= cr["loop_gap_max_ms"]
                       and gap is not None and gap <= cr["tof_gap_max_ms"],
                       f"ToF age max {tax} ms (need {cr['tof_age_max_ms']}), control cycle gap max {lgx} ms (need "
                       f"{cr['loop_gap_max_ms']}), TOF line gap max {gap} ms over {ntof} lines "
                       f"(need {cr['tof_gap_max_ms']})"))
    fails = [m.get("ifl", 0) for m in full["off"] + full["on"]]
    out.append(row("4 timing: no failed IMU reads", max(fails) - min(fails) <= cr["imu_fail_max"],
                   f"ifl {min(fails)} to {max(fails)}"))
    return out


def j_4_tier0(log, w, cr):
    cid, out = "4_tier0", []
    skipped = {d.get("name"): d for i, t, d in log.notes
               if w[0] < i < w[1] and d.get("event") == "skip" and str(d.get("id")) == cid}
    lo, hi = cr["t0_fast"]
    lim = cr["target_moved_max_mm"]
    moved = target_moves(log, cid, w, lim)
    for name, body, label, want in (
            ("fast", "VEL 555 555 2000", "4 Tier 0 fast VEL, target at about 23 cm", "TIER0"),
            ("creep", "VEL 130 130 1500", "4 Tier 0 creep VEL, target at about 23 cm", "DONE"),
            ("near", "VEL 130 130 1000", "4 Tier 0 creep VEL, target under 150 mm", "TIER0")):
        if name in skipped:
            d = skipped[name]
            out.append(Row(label, "SKIPPED", f"target out of range before the move: ToF center {d.get('c1')} then "
                                             f"{d.get('c2')} mm (need {d.get('lo')} to {d.get('hi')}), not moved"))
            continue
        p = phase(log, cid, w, name)
        c = first(cmds_in(log, p[2], p[3]), body) if p else None
        t0 = c.evt.get("t0") if c is not None and c.evt else None
        if want == "DONE":
            ok, need = kind(c) == "DONE", "DONE (not stopped)"
        elif name == "fast":
            ok, need = kind(c) == "TIER0" and t0 is not None and lo <= t0 <= hi, f"TIER0 with t0 {lo} to {hi}"
        else:
            ok, need = kind(c) == "TIER0" and t0 == cr["t0_hard"], f"TIER0 with t0 {cr['t0_hard']}"
        r = row(label, ok, f"{evt_str(c)} (need {need})")
        out.append(moved_row(r, moved[name], lim) if r.status == "FAIL" and name in moved else r)
    return out


JUDGES = {cid: globals()["j_" + cid] for cid in CHECKS}


def judge_check(text, cid, cr, log=None):
    log = log or s05.parse_log(text)
    w = check_window(log, cid)
    if w is None:
        return [Row(f"{cid} {TITLES[cid]}", "NOT RUN", "check missing from the log")]
    try:
        return JUDGES[cid](log, w, cr)
    except (KeyError, TypeError, AttributeError, ZeroDivisionError) as e:   # a malformed run: say so, do not crash
        return [Row(f"{cid} {TITLES[cid]}", "FAIL", f"could not judge: {type(e).__name__} {e}")]


def judge_partial(text, cid, cr):
    """judge_check on a check still running: from its check_start to the end of the log so far."""
    log = s05.parse_log(text)
    a = log.note("check_start", id=cid)
    if a is None:
        return []
    try:
        return JUDGES[cid](log, (a[0], 10 ** 9), cr)
    except (KeyError, TypeError, AttributeError, ZeroDivisionError):
        return []


def link_rows(logs, cr):
    """Every command answered within reply_timeout_ms, nothing garbled, over all runs given."""
    cs = [c for lg in logs for c in lg.cmds]
    unanswered = [c for c in cs if c.reply is None or c.reply_t - c.t > cr["reply_timeout_ms"]]
    garbled = [g for lg in logs for g in lg.garbled]
    return [row("4 link: every command answered", cs and not unanswered,
                f"{len(cs)} commands, {len(unanswered)} without a reply in {cr['reply_timeout_ms']} ms"),
            row("4 link: nothing garbled", not garbled, f"{len(garbled)} garbled RX lines"
                + (f" (first {garbled[0][2]!r})" if garbled else ""))]


class Report:
    def __init__(self, rows):
        self.rows = rows

    @property
    def passed(self):
        return bool(self.rows) and all(r.status == "PASS" for r in self.rows)

    def text(self):
        lines = [r.line() for r in self.rows]
        n = {s: sum(r.status == s for r in self.rows) for s in ("PASS", "FAIL", "SKIPPED", "NOT RUN")}
        lines.append("ALL STAGE 04 CHECKS PASS" if self.passed else
                     "STAGE 04 NOT PASSED: " + ", ".join(f"{v} {k}" for k, v in n.items() if v and k != "PASS"))
        return "\n".join(lines)


def analyze(texts, cr):
    """One log text or a list (oldest first): each check from the newest log that has it."""
    if isinstance(texts, str):
        texts = [texts]
    logs = [s05.parse_log(t) for t in texts]
    rows = []
    for cid in CHECKS:
        log = next((lg for lg in reversed(logs) if check_window(lg, cid)), logs[-1])
        rows += judge_check(None, cid, cr, log=log)
    return Report(rows + link_rows(logs, cr))


def find_logs(args):
    if not args:
        runs = sorted(d for d in RUNS_DIR.glob("*-s04") if (d / "bridge.log").exists())
        if not runs:
            raise SystemExit(f"no *-s04 run with a bridge.log in {RUNS_DIR}")
        return [runs[-1] / "bridge.log"]
    out = []
    for a in args:
        p = Path(a)
        p = p if p.exists() else RUNS_DIR / a
        out.append(p / "bridge.log" if p.is_dir() else p)
    return sorted(out, key=lambda p: p.parent.name)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="*", help="run IDs, run folders or bridge.logs (default: newest *-s04 run)")
    args = ap.parse_args()
    paths = find_logs(args.runs)
    rep = analyze([p.read_text(errors="replace") for p in paths], load_criteria())
    print("Stage 04 IMU check: " + ", ".join(str(p) for p in paths))
    print(rep.text())
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
