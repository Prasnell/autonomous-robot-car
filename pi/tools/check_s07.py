#!/usr/bin/env python3
"""Stage 07 exit check: reads one robotd run folder and prints PASS or FAIL per criterion.

The run comes from `pi/robotd.py --minutes 10 --exercise` (wheels up, ToF clear). Thresholds are in
pi/config/exit_criteria.yaml (s07). Reads meta.json, bridge.log and robotd.log.

Criteria:
  run metadata: run ID, git commit, ESP32 firmware and protocol 1 from HELLO, schema versions
  link: duration, no lost or unanswered lines, ACK latency, Pi never silent (check_s05's soak logic,
        between the robotd_start and robotd_stop notes)
  exercise: enough cycles, every step's replies as robot_v21 should send them (judged from bridge.log)
  no Tier 0 stops (the ToF is clear)
  no faults: no EVT 0 WATCHDOG, no mode change nobody asked for, nothing latched in robotd.log
  bridge counters agree with the log: robotd's own count of sent commands matches bridge.log, and it
        counted no unanswered, orphan, garbled or rejected lines
  clean shutdown: STOP and MODE IDLE acknowledged, HELLO mode=IDLE, robotd.log says clean=1

Usage:
  python3 pi/tools/check_s07.py                       # newest ~/runs/*-s07 run
  python3 pi/tools/check_s07.py 20261022-090000-s07   # a run ID or run folder
"""

import argparse
import json
import sys
from pathlib import Path

import yaml

import check_s05 as s05
from run_common import RUNS_DIR

CRITERIA_FILE = s05.CRITERIA_FILE


def load_criteria(path=CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["s07"]


def parse_robotd_log(text):
    """[(t, event, {key: value})] from `<t_pi> <event> key=value ...` lines."""
    out = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].isdigit():
            out.append((int(parts[0]), parts[1], s05.kv(parts[2:])))
    return out


def check_meta(meta, rep):
    need = ("run_id", "git_pi", "esp32_fw", "esp32_proto", "schemas")
    missing = [k for k in need if not meta.get(k)]
    ok = not missing and meta.get("esp32_proto") == 1
    rep.add("run metadata", ok, f"fw={meta.get('esp32_fw')} proto={meta.get('esp32_proto')} git={meta.get('git_pi')}"
            + (f"; missing {', '.join(missing)}" if missing else ""))


def step_windows(log, win):
    """[(name, cycle, first line, last line)] for each `NOTE event=step` inside the run window."""
    notes = [(i, d) for i, _, d in log.notes if s05.in_win(i, win)]
    out = []
    for k, (i, d) in enumerate(notes):
        if d.get("event") != "step":
            continue
        j = notes[k + 1][0] if k + 1 < len(notes) else win[1]
        out.append((d.get("name"), d.get("cycle"), i, j))
    return out


def judge_step(log, cr, name, i, j):
    """(ok, detail) for one exercise step, from the lines between its note and the next one."""
    cmds = [c for c in log.cmds if i < c.i < j]
    vels = [c for c in cmds if c.verb == "VEL"]
    if name == "fwd":
        stop = next((c for c in cmds if c.verb == "STOP"), None)
        ok = (vels and stop and s05.acked(stop) and all(s05.acked(v) for v in vels)
              and all(v.evt and v.evt["kind"] == "CANCELLED" for v in vels))
        return ok, f"{len(vels)} VEL, last {s05.evt_str(vels[-1]) if vels else 'none'}"
    if name in ("back", "pivot_cw", "pivot_ccw"):
        v = vels[0] if vels else None
        e = v.evt if v else None
        good = e and e["kind"] == "DONE" and {
            "back": lambda: e["dist"] <= -cr["min_dist_mm"],
            "pivot_cw": lambda: e["deg"] <= -cr["min_deg"],
            "pivot_ccw": lambda: e["deg"] >= cr["min_deg"]}[name]()
        return bool(v and s05.acked(v) and good), s05.evt_str(v) if v else "no VEL"
    if name == "brake":
        v = vels[0] if vels else None
        b = next((c for c in cmds if c.verb == "BRAKE"), None)
        ok = (v and b and s05.acked(v) and s05.acked(b) and v.evt and v.evt["kind"] == "CANCELLED"
              and v.evt_t - b.reply_t <= cr["preempt_evt_max_ms"])
        return ok, s05.evt_str(v) if v else "no VEL"
    if name == "grid":
        grid = next((m for k, _, kind, _, m in log.entries if i < k < j and kind == "RX" and m
                     and m["type"] == "GRID"), None)
        return grid is not None and len(grid["grid"]) == 64, "GRID line" if grid else "no GRID line"
    return False, f"unknown step {name}"


def check_exercise(log, cr, rep, win):
    steps = step_windows(log, win)
    bad = []
    for name, cycle, i, j in steps:
        ok, detail = judge_step(log, cr, name, i, j)
        if not ok:
            bad.append(f"cycle {cycle} {name}: {detail}")
    cycles = len({c for n, c, _, _ in steps if n == "grid"})
    ok = cycles >= cr["min_cycles"] and not bad
    detail = f"{cycles} full cycles (need {cr['min_cycles']}), {len(steps)} steps, {len(bad)} wrong"
    if bad:
        detail += f" (first: {bad[0]})"
    rep.add("exercise", ok, detail)


def check_faults(log, rlog, cr, rep, win):
    rx = log.rx(win)
    tier0 = [m for _, _, m in rx if m["type"] == "EVT" and m["kind"] == "TIER0"]
    rep.add("no Tier 0 stops (ToF clear)", len(tier0) <= cr["tier0_max"],
            f"{len(tier0)} TIER0 (max {cr['tier0_max']})" +
            (f", first {tier0[0].get('why')} center={tier0[0].get('center')}" if tier0 else ""))
    trips = [m for _, _, m in rx if m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG"]  # not EVT 0 IMU
    hellos = [m for _, _, m in rx if m["type"] == "HELLO"]
    latched = [d for _, e, d in rlog if e == "latched"]
    ok = not trips and not hellos and not latched
    rep.add("no faults", ok, f"{len(trips)} watchdog trips, {len(hellos)} unrequested HELLO, "
            f"latched: {latched[0].get('why') if latched else 'no'}")


def check_counters(log, rlog, rep):
    stop = log.note("robotd_stop")
    health = [d for t, e, d in rlog if e == "health"]
    if not stop or not health:
        rep.add("bridge counters agree with the log", False, "no robotd_stop note or no health line")
        return
    h = health[-1]
    sent_in_log = sum(1 for c in log.cmds if c.i < stop[0])
    zero = {k: h.get(k) for k in ("unanswered", "orphans", "garbled", "rej", "late")}
    ok = h.get("sent") == sent_in_log and all(v == 0 for v in zero.values())
    rep.add("bridge counters agree with the log", ok,
            f"robotd sent={h.get('sent')}, bridge.log has {sent_in_log}; "
            + ", ".join(f"{k}={v}" for k, v in zero.items()))


def check_shutdown(log, rlog, rep):
    stop = log.note("robotd_stop")
    end = [d for _, e, d in rlog if e == "shutdown"]
    if not stop:
        rep.add("clean shutdown", False, "no robotd_stop note")
        return
    after = [c for c in log.cmds if c.i > stop[0]]
    s = next((c for c in after if c.verb == "STOP"), None)
    m = next((c for c in after if c.verb == "MODE"), None)
    hello = next((x for k, _, kind, _, x in log.entries if k > stop[0] and kind == "RX" and x
                  and x["type"] == "HELLO"), None)
    ok = (s and m and s05.acked(s) and s05.acked(m) and m.args == ["IDLE"] and hello and hello["mode"] == "IDLE"
          and end and end[-1].get("clean") == 1)
    rep.add("clean shutdown", ok, f"STOP {'ACK' if s and s05.acked(s) else 'missing'}, "
            f"MODE IDLE {'ACK' if m and s05.acked(m) else 'missing'}, HELLO mode={hello and hello['mode']}, "
            f"robotd.log clean={end[-1].get('clean') if end else 'missing'}")


def analyze(meta, bridge_text, robotd_text, cr):
    log = s05.parse_log(bridge_text)
    rlog = parse_robotd_log(robotd_text)
    rep = s05.Report()
    check_meta(meta, rep)
    s05.check_soak(log, cr, rep, start="robotd_start", end="robotd_stop", label="link", minutes=cr["run_minutes"])
    win = log.window("robotd_start", "robotd_stop")
    if win:
        check_exercise(log, cr, rep, win)
        check_faults(log, rlog, cr, rep, win)
    else:
        for n in ("exercise", "no Tier 0 stops (ToF clear)", "no faults"):
            rep.missing(n, "robotd_start / robotd_stop")
    check_counters(log, rlog, rep)
    check_shutdown(log, rlog, rep)
    return rep


def analyze_dir(run_dir, cr):
    d = Path(run_dir)
    meta = json.loads((d / "meta.json").read_text())
    read = lambda n: (d / n).read_text(errors="replace") if (d / n).exists() else ""   # noqa: E731
    return analyze(meta, read("bridge.log"), read("robotd.log"), cr)


def find_run(arg):
    if arg:
        p = Path(arg)
        return p if p.exists() else RUNS_DIR / arg
    runs = sorted(d for d in RUNS_DIR.glob("*-s07") if (d / "bridge.log").exists())
    if not runs:
        raise SystemExit(f"no *-s07 run with a bridge.log in {RUNS_DIR}")
    return runs[-1]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", nargs="?", help="run ID or run folder (default: newest *-s07 run)")
    args = ap.parse_args()
    run_dir = find_run(args.run)
    rep = analyze_dir(run_dir, load_criteria())
    print(f"Stage 07 check: {run_dir}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
