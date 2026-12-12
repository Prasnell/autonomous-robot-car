#!/usr/bin/env python3
"""Semantic stage 3 exit check (the phone joystick): reads one robotd run folder and prints PASS or FAIL per
criterion. Thresholds in pi/config/exit_criteria.yaml (s3_joystick); the session's own settings (deadman_ms, the
speed cap) come from its start line in controller.log.

The run: robotd with the joystick (demo_up.sh --joystick), driven by hand through docs/joystick_test_sheet.md. Reads
controller.log (teleop lines), robotd.log (control lines) and bridge.log (what went on the wire, ST and EVT lines).

Criteria:
  sessions          at least min_sessions teleop sessions, each with its end line
  ends in STOP      every session's end has a STOP on the wire within end_stop_max_ms
  stop commands     every stop line's BRAKE / STOP on the wire within stop_cmd_max_ms (Tier 0: the reader's STOP
                    after the EVT)
  release stops     every release (or page hidden) while moving: both wheels under still_mm_s within
                    release_stop_max_ms (ST lines)
  stopping distance from release to rest while driving straight, by the encoder pose (ST lines on the wire,
                    interpolated at the release): at slow and at med, each at most stop_dist_max_mm
  dead-man          at least one dead-man stop, each within deadman_ms + deadman_slack_ms of the last stick update
  no motion while disarmed  no VEL or DRIVE after a dead-man, Tier 0, STALL or TIMEOUT stop until the stick was
                    centred (event=arm)
  Tier 0            at least one Tier 0 during a session, each one a teleop stop (why=tier0) within 300 ms
  reverse cap       no net-backward VEL; every DRIVE backward, at most 150 mm (the ESP32's cap); at least one back-up
  speed cap         no VEL wheel over the session's speed choice in force, nor robotd's --max-speed
  pivots both ways  a pivot run each way turning at least pivot_min_deg (the tick lines' heading)
  exclusive control no other motion op succeeded during a session
  stick link        median stick age over the moving ticks at most stick_age_median_max_ms

Usage:
  python3 pi/tools/check_s3_joystick.py                       # newest run with a teleop session
  python3 pi/tools/check_s3_joystick.py 20261112-090100-demo  # a run ID or run folder
"""

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from robot.protocol import parse_rx  # noqa: E402
from robot.teleop import BACK_CAP_MM, SPEEDS  # noqa: E402

CRITERIA_FILE = HERE.parent / "config" / "exit_criteria.yaml"
RUNS_DIR = Path.home() / "runs"
MOTION_OPS = ("drive", "turn", "arc", "go_to_tag", "go_to_landmark", "go_home", "follow_path", "scan_360",
              "approach_object")
DISARMING = ("deadman", "tier0", "stall", "esp32_timeout")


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


def load_criteria(path=CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["s3_joystick"]


def kv(tokens):
    out = {}
    for tok in tokens:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def num(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def parse_controller(text):
    """[(t, event, {k: v})] of the teleop lines."""
    out = []
    for line in text.splitlines():
        p = line.split()
        if len(p) >= 3 and p[1] == "teleop" and p[2].startswith("event=") and p[0].isdigit():
            out.append((int(p[0]), p[2][6:], kv(p[3:])))
    return out


def parse_bridge(text):
    """(tx [(t, seq, verb, args)], st [(t, ST dict)], tier0 [(t, seq)])."""
    tx, st, t0 = [], [], []
    for line in text.splitlines():
        p = line.split(" ", 2)
        if len(p) < 3 or not p[0].isdigit():
            continue
        t = int(p[0])
        if p[1] == "TX":
            tok = p[2].split()
            if len(tok) >= 2 and tok[0].isdigit():
                tx.append((t, int(tok[0]), tok[1].upper(), tok[2:]))
        elif p[1] == "RX":
            m = parse_rx(p[2])
            if m is None:
                continue
            if m["type"] == "ST":
                st.append((t, m))
            elif m["type"] == "EVT" and m.get("kind") == "TIER0":
                t0.append((t, m["seq"]))
    return tx, st, t0


def parse_robotd(text):
    out = []
    for line in text.splitlines():
        p = line.split()
        if len(p) >= 2 and p[0].isdigit():
            out.append((int(p[0]), p[1], kv(p[2:])))
    return out


def sessions(ev):
    """[{start, end, t0, t1, vcaps [(t, vcap)], deadman_ms}] from the teleop lines."""
    out, cur = [], None
    for t, e, d in ev:
        if e == "start":
            cur = {"t0": t, "t1": None, "id": d.get("session"), "vcaps": [(t, num(d.get("vcap"), 0))],
                   "deadman_ms": num(d.get("deadman_ms"), 300), "end": None}
            out.append(cur)
        elif cur is not None and e == "speed":
            cur["vcaps"].append((t, num(d.get("vcap"), 0)))
        elif cur is not None and e == "end":
            cur["t1"], cur["end"] = t, d.get("why")
            cur = None
    return out


def in_session(t, ss):
    return next((s for s in ss if s["t0"] <= t <= (s["t1"] if s["t1"] is not None else math.inf)), None)


def vcap_at(s, t):
    v = s["vcaps"][0][1]
    for tt, c in s["vcaps"]:
        if tt <= t:
            v = c
    return v


def analyze(meta, ctl_text, robotd_text, bridge_text, cr):
    rep = Report()
    ev = parse_controller(ctl_text)
    tx, sts, t0s = parse_bridge(bridge_text)
    rl = parse_robotd(robotd_text)
    ss = sessions(ev)
    max_speed = num((meta or {}).get("max_speed_mm_s"), 555)

    ended = [s for s in ss if s["t1"] is not None]
    rep.add("sessions", len(ss) >= cr["min_sessions"] and len(ended) == len(ss),
            f"{len(ss)} session(s), {len(ended)} ended ({', '.join(f'{s['id']}:{s['end']}' for s in ss) or 'none'})")

    def tx_near(verb, t, before_ms, after_ms=5):
        return any(v == verb and t - before_ms <= tt <= t + after_ms for tt, _, v, _ in tx)

    bad = [s["id"] for s in ended if not tx_near("STOP", s["t1"], cr["end_stop_max_ms"])]
    rep.add("ends in STOP", ended and not bad, f"{len(ended) - len(bad)} of {len(ended)}" + (f"; no STOP: {bad}" if bad else ""))

    stops = [(t, d) for t, e, d in ev if e == "stop"]
    bad = []
    for t, d in stops:
        if not d.get("why"):
            bad.append(f"t={t} no reason")
        elif d.get("cmd") in ("BRAKE", "STOP"):
            if not tx_near(d["cmd"], t, cr["stop_cmd_max_ms"]):
                bad.append(f"t={t} {d['why']}: no {d['cmd']}")
        elif d.get("cmd") == "reader":
            evt = [tt for tt, _ in t0s if t - 1000 <= tt <= t]
            if d["why"] == "tier0" and not (evt and tx_near("STOP", evt[-1], 0, cr["stop_cmd_max_ms"])):
                bad.append(f"t={t} tier0: no STOP after the EVT")
    rep.add("stop commands", stops and not bad, f"{len(stops)} stops, reasons " + ", ".join(
        f"{w}:{n}" for w, n in sorted(_count(d.get("why") for _, d in stops).items())) + (f"; {bad[:4]}" if bad else ""))

    # release stops: wheels still in time, and the stopping distance by the encoder pose
    rel = [(t, d) for t, d in stops if d.get("why") in ("release", "page_hidden") and num(d.get("v"), 0) > 0]
    straight = {t for t, d in rel if d.get("mode") == "drive"}      # the stopping distance: straight drives only
    late, dist = [], {"slow": [], "med": []}
    for t, d in rel:
        after = [(tt, m) for tt, m in sts if tt > t]
        rest = next(((tt, m) for tt, m in after if abs(num(m.get("vl"), 0)) <= cr["still_mm_s"]
                     and abs(num(m.get("vr"), 0)) <= cr["still_mm_s"]), None)
        if rest is None or rest[0] - t > cr["release_stop_max_ms"]:
            late.append(f"t={t} v={d.get('v')}: " + ("never still" if rest is None else f"still after {rest[0] - t} ms"))
            continue
        settled = next(((tt, m) for tt, m in after if tt - t >= cr["settle_ms"]), rest)
        p = st_at(sts, t)
        if t in straight and p is not None and "x" in settled[1]:
            mm = math.hypot(num(settled[1]["x"]) - p[0], num(settled[1].get("y"), 0) - p[1])
            v = num(d.get("v"), 0)
            dist["slow" if v <= SPEEDS["slow"] + 5 else "med"].append((round(mm), round(v)))
    rep.add("release stops", rel and not late, f"{len(rel) - len(late)} of {len(rel)} releases while moving stopped "
            f"within {cr['release_stop_max_ms']} ms" + (f"; {late[:3]}" if late else "") +
            ("" if rel else " (none: drive and let go)"))
    for k in ("slow", "med"):
        got = dist[k]
        lim = cr["stop_dist_max_mm"][k]
        rep.add(f"stopping distance at {k}", got and max(m for m, _ in got) <= lim,
                (f"max {max(m for m, _ in got)} mm over {len(got)} stop(s) (limit {lim}): " +
                 ", ".join(f"{m} mm from {v}" for m, v in got[:6])) if got else
                f"not measured (drive at {k}, full push, and let go)")

    dm = [(t, d) for t, d in stops if d.get("why") == "deadman"]
    late = []
    for t, d in dm:
        s = in_session(t, ss)
        lim = (s["deadman_ms"] if s else 300) + cr["deadman_slack_ms"]
        if num(d.get("since_ms"), 1e9) > lim:
            late.append(f"t={t} after {d.get('since_ms')} ms (limit {lim:.0f})")
    rep.add("dead-man", dm and not late, (f"{len(dm)} dead-man stop(s), after " + ", ".join(
        str(d.get("since_ms")) for _, d in dm[:6]) + " ms") if dm else "not tested (phone Wi-Fi off mid-drive)"
            + (f"; late: {late}" if late else ""))

    # no motion while disarmed
    moves = [(t, v) for t, _, v, _ in tx if v in ("VEL", "DRIVE")]
    arms = [t for t, e, _ in ev if e == "arm"]
    bad = []
    for t, d in stops:
        if d.get("why") in DISARMING and d.get("end") != "1":
            s = in_session(t, ss)
            nxt = min([a for a in arms if a > t] + [s["t1"] if s and s["t1"] else math.inf])
            sent = [tt for tt, v in moves if t < tt < nxt]
            if sent:
                bad.append(f"t={t} {d['why']}: {len(sent)} moves before the stick was centred")
    rep.add("no motion while disarmed", not bad, "none" if not bad else "; ".join(bad[:3]))

    hits = [(t, q) for t, q in t0s if in_session(t, ss)]
    t0_stops = [t for t, d in stops if d.get("why") == "tier0"]
    unmatched = [t for t, _ in hits if not any(t <= u <= t + 300 for u in t0_stops)]
    rep.add("Tier 0", hits and not unmatched, (f"{len(hits)} Tier 0 EVT(s) in sessions, {len(hits) - len(unmatched)} "
                                               "stopped teleop") if hits else "not tested (drive at the box)")

    vel_back, drives, back_lines = [], [], [t for t, e, _ in ev if e == "back"]
    over = []
    for t, _, v, a in tx:
        s = in_session(t, ss)
        if s is None:
            continue
        if v == "VEL" and len(a) >= 2:
            vl, vr = int(a[0]), int(a[1])
            if vl + vr < 0:
                vel_back.append(t)
            cap = min(vcap_at(s, t), max_speed)
            if max(abs(vl), abs(vr)) > cap:
                over.append(f"t={t} VEL {vl} {vr} over {cap:.0f}")
        elif v == "DRIVE" and a:
            drives.append(int(a[0]))
    bad_drive = [mm for mm in drives if not -BACK_CAP_MM <= mm < 0]
    rep.add("reverse cap", drives and not vel_back and not bad_drive and len(drives) == len(back_lines),
            f"{len(drives)} back-up(s) ({', '.join(map(str, drives[:6]))} mm), {len(vel_back)} backward VEL"
            + (f", out of range {bad_drive}" if bad_drive else "") + ("" if drives else " (none: pull back)"))
    vels = sum(1 for t, _, v, _ in tx if v == "VEL" and in_session(t, ss))
    rep.add("speed cap", vels and not over, f"{vels} VEL, " + (f"{len(over)} over the cap: {over[:3]}" if over
                                                                else "none over the speed chosen or --max-speed"))

    turned = {"left": [], "right": []}
    run = None
    for t, e, d in ev:
        if e == "tick" and d.get("mode") == "pivot" and d.get("dir") in turned and num(d.get("h")) is not None:
            if run and run[0] == d["dir"]:
                run[2] = num(d["h"])
            else:
                if run:
                    turned[run[0]].append(_dh(run))
                run = [d["dir"], num(d["h"]), num(d["h"])]
        elif e == "tick" or e == "stop":
            if run and (e == "stop" or d.get("mode") != "pivot"):
                turned[run[0]].append(_dh(run))
                run = None
    if run:
        turned[run[0]].append(_dh(run))
    lmax = max(turned["left"], default=0)
    rmin = min(turned["right"], default=0)
    rep.add("pivots both ways", lmax >= cr["pivot_min_deg"] and rmin <= -cr["pivot_min_deg"],
            f"left up to {lmax:+.0f} deg, right down to {rmin:+.0f} deg (at least {cr['pivot_min_deg']} each way)")

    bad = [f"{d.get('op')} t={t}" for t, e, d in rl if e == "control" and d.get("op") in MOTION_OPS and d.get("ok") == "1"
           and in_session(t, ss)]
    refused = sum(1 for t, e, d in rl if e == "control" and d.get("error") == "teleop_active")
    rep.add("exclusive control", ss and not bad, (f"{len(bad)} motion op(s) ran during teleop: {bad[:3]}" if bad else
                                                   "no other motion op ran during teleop") + f"; {refused} refused")

    ages = [num(d.get("age"), 0) for t, e, d in ev if e == "tick" and d.get("mode") in ("drive", "pivot")]
    med = statistics.median(ages) if ages else None
    rep.add("stick link", med is not None and med <= cr["stick_age_median_max_ms"],
            f"median stick age {med:.0f} ms over {len(ages)} moving ticks" if med is not None else "no moving ticks")
    return rep


def st_at(sts, t, max_gap_ms=300):
    """(x, y) at Pi time t, interpolated between the ST lines either side (each within max_gap_ms), or None."""
    before = next(((tt, m) for tt, m in reversed(sts) if tt <= t and "x" in m), None)
    after = next(((tt, m) for tt, m in sts if tt > t and "x" in m), None)
    if before is None or after is None or t - before[0] > max_gap_ms or after[0] - t > max_gap_ms:
        return None
    f = (t - before[0]) / max(1, after[0] - before[0])
    return tuple(num(before[1][k], 0) + f * (num(after[1][k], 0) - num(before[1][k], 0)) for k in ("x", "y"))


def _dh(run):
    return (run[2] - run[1] + 180) % 360 - 180


def _count(items):
    out = {}
    for i in items:
        out[i] = out.get(i, 0) + 1
    return out


def analyze_dir(run_dir, cr):
    d = Path(run_dir)
    read = lambda n: (d / n).read_text(errors="replace") if (d / n).exists() else ""   # noqa: E731
    meta = json.loads(read("meta.json") or "{}")
    return analyze(meta, read("controller.log"), read("robotd.log"), read("bridge.log"), cr)


def find_run(arg, runs_dir=RUNS_DIR):
    if arg:
        p = Path(arg)
        return p if p.exists() else Path(runs_dir) / arg
    runs = sorted(d for d in Path(runs_dir).glob("*") if (d / "controller.log").exists()
                  and " teleop event=start" in (d / "controller.log").read_text(errors="replace"))
    if not runs:
        raise SystemExit(f"no run with a teleop session in {runs_dir}")
    return runs[-1]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", nargs="?", help="run ID or run folder (default: newest run with a teleop session)")
    args = ap.parse_args(argv)
    run_dir = find_run(args.run)
    rep = analyze_dir(run_dir, load_criteria())
    print(f"Stage 3 (joystick) check: {run_dir}")
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
