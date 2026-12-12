#!/usr/bin/env python3
"""Stage 05 exit check: reads one run's bridge.log and prints PASS or FAIL per criterion.

The run comes from pi/tools/link_test.py. Thresholds are in pi/config/exit_criteria.yaml (s05).
bridge.log lines are `<t_pi> TX|RX <serial line>` plus `<t_pi> NOTE <key=value ...>` markers
that link_test.py writes around each phase (docs/logging.md).

Criteria:
  soak: ran long enough; no lost or unanswered lines; ACK latency; Pi never silent too long
  checks (a) to (d): replies as expected, plus your y/n answers for (c) and (d)
  watchdog: EVT 0 WATCHDOG at the right time after the last line the ESP32 answered (Pi silent,
            or the wire pulled), the VEL in flight cancelled, and the ESP32 still IDLE afterwards

Usage:
  python3 pi/tools/check_s05.py                     # newest ~/runs/*-s05 run
  python3 pi/tools/check_s05.py 20261021-090000-s05 # a run ID, or a path to a run folder or bridge.log
  python3 pi/tools/check_s05.py RUN1 RUN2           # several runs: each phase (soak, each check, watchdog)
                                                    # is judged from the newest run that has it
"""

import argparse
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from run_common import REPO, RUNS_DIR

CRITERIA_FILE = REPO / "pi" / "config" / "exit_criteria.yaml"
MOTION_VERBS = ("VEL", "DRIVE", "TURN", "ARC", "UNTIL")      # commands that end with an EVT


def load_criteria(path=CRITERIA_FILE):
    return yaml.safe_load(Path(path).read_text())["s05"]


# ---------------- Parsing ----------------

DECIMAL = re.compile(r"-?\d+\.\d+")


def kv(tokens):
    """{key: value} from key=value tokens. Integers become ints, decimals (fw 2.2.0: he=12.3) floats; anything
    else (fw=2.2.0-imu, i2c=0x33,0x6A) stays a string."""
    out = {}
    for t in tokens:
        if "=" in t:
            k, v = t.split("=", 1)
            try:
                out[k] = int(v)
            except ValueError:
                out[k] = float(v) if DECIMAL.fullmatch(v) else v
    return out


def parse_rx(line):
    """Parse one ESP32 line. Returns a dict with 'type', or None if the line is not a known message."""
    tok = line.split()
    if not tok:
        return None
    head = tok[0]
    try:
        if head in ("ACK", "REJ") and len(tok) >= 2:
            if head == "ACK" and len(tok) != 2:
                return None
            if head == "REJ" and len(tok) != 3:
                return None
            return {"type": head, "seq": int(tok[1]), "reason": tok[2] if head == "REJ" else None}
        if head == "EVT" and len(tok) >= 4:
            d = kv(tok[3:])
            if "ms" not in d:
                return None
            return {"type": "EVT", "seq": int(tok[1]), "kind": tok[2], **d}
        if head in ("ST", "TOF", "HELLO"):
            d = kv(tok[1:])
            need = {"ST": ("ms", "mode", "cmd"), "TOF": ("ms", "l", "c", "r"), "HELLO": ("proto", "fw", "mode")}[head]
            if not all(k in d for k in need):
                return None
            return {"type": head, **d}
        if head == "GRID" and len(tok) == 3:
            vals = tok[2].split(",")
            if len(vals) != 64:
                return None
            return {"type": "GRID", **kv(tok[1:2]), "grid": [int(v) for v in vals]}
    except ValueError:
        return None
    return None


@dataclass
class Cmd:
    i: int                    # line number in bridge.log: phases are cut by line order, not time
    t: int
    seq: int
    verb: str
    args: list
    reply: dict = None        # ACK or REJ
    reply_t: int = None
    evt: dict = None
    evt_t: int = None
    st: dict = None           # the ST line answering a STATUS


@dataclass
class Log:
    entries: list = field(default_factory=list)   # (i, t, kind, text, parsed)
    cmds: list = field(default_factory=list)
    notes: list = field(default_factory=list)     # (i, t, {key: value})
    orphans: list = field(default_factory=list)   # (i, t, text): replies that match no command
    garbled: list = field(default_factory=list)   # (i, t, text): RX lines that are not a known message

    def note(self, event, **match):
        """First note with this event (and matching keys) as (i, t, {key: value}), or None."""
        for n in self.notes:
            d = n[2]
            if d.get("event") == event and all(str(d.get(k)) == str(v) for k, v in match.items()):
                return n
        return None

    def window(self, start_event, end_event, **match):
        """(first line, last line) between two notes, or None if either is missing."""
        a, b = self.note(start_event, **match), self.note(end_event, **match)
        return (a[0], b[0]) if a and b else None

    def rx(self, win):
        """(i, t, parsed) for the known RX lines inside a window."""
        return [(i, t, m) for i, t, k, _, m in self.entries if k == "RX" and m and in_win(i, win)]


def parse_log(text):
    log = Log()
    by_seq = {}
    for raw in text.splitlines():
        parts = raw.split(" ", 2)
        if len(parts) < 2:
            continue
        try:
            t = int(parts[0])
        except ValueError:
            continue
        kind, body = parts[1], parts[2] if len(parts) > 2 else ""
        i = len(log.entries)
        if kind == "NOTE":
            log.notes.append((i, t, kv(body.split())))
            log.entries.append((i, t, kind, body, None))
        elif kind == "TX":
            tok = body.split()
            if tok and tok[0].isdigit() and len(tok) >= 2:
                c = Cmd(i, t, int(tok[0]), tok[1].upper(), tok[2:])
                log.cmds.append(c)
                by_seq.setdefault(c.seq, []).append(c)
            log.entries.append((i, t, kind, body, None))
        elif kind == "RX":
            m = parse_rx(body)
            log.entries.append((i, t, kind, body, m))
            if m is None:
                log.garbled.append((i, t, body))
                continue
            if m["type"] in ("ACK", "REJ"):
                c = next((c for c in by_seq.get(m["seq"], []) if c.reply is None), None)
                if c is None:
                    log.orphans.append((i, t, body))
                else:
                    c.reply, c.reply_t = m, t
            elif m["type"] == "EVT" and m["seq"] != 0:
                c = next((c for c in by_seq.get(m["seq"], [])
                          if c.verb in MOTION_VERBS and c.reply and c.reply["type"] == "ACK" and c.evt is None), None)
                if c is None:
                    log.orphans.append((i, t, body))
                else:
                    c.evt, c.evt_t = m, t
            elif m["type"] == "ST":
                c = next((c for c in reversed(log.cmds)
                          if c.verb == "STATUS" and c.reply and c.reply["type"] == "ACK" and c.st is None), None)
                if c is None:
                    log.orphans.append((i, t, body))
                else:
                    c.st = m
    return log


# ---------------- Criteria ----------------

class Report:
    def __init__(self):
        self.rows = []

    def add(self, name, ok, detail):
        self.rows.append((name, bool(ok), detail))

    def missing(self, name, what):
        self.rows.append((name, False, f"not run ({what} missing from the log)"))

    @property
    def passed(self):
        return bool(self.rows) and all(ok for _, ok, _ in self.rows)

    def text(self):
        return "\n".join(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}" for name, ok, detail in self.rows)


def in_win(i, win):
    return win[0] <= i <= win[1]


def check_soak(log, cr, rep, start="soak_start", end="soak_end", label="soak", minutes=None):
    """Link health between two notes. Also used by check_s07 (robotd_start / robotd_stop, label "link")."""
    win = log.window(start, end)
    if not win:
        for name in (f"{label} duration", f"{label}: no lost or unanswered lines", f"{label}: ACK latency",
                     f"{label}: Pi never silent"):
            rep.missing(name, f"{start} / {end}")
        return
    dur = log.note(end)[1] - log.note(start)[1]
    need = (cr["soak_minutes"] if minutes is None else minutes) * 60000
    rep.add(f"{label} duration", dur >= need - 1000, f"{dur / 1000:.1f} s (need {need / 1000:.0f} s)")

    cmds = [c for c in log.cmds if in_win(c.i, win)]
    unanswered = [c for c in cmds if c.reply is None or c.reply_t - c.t > cr["reply_timeout_ms"]]
    rejected = [c for c in cmds if c.reply and c.reply["type"] == "REJ"]
    vels = [c for c in cmds if c.verb == "VEL" and c.reply and c.reply["type"] == "ACK"]
    no_evt = [c for c in vels if c.evt is None]
    tier0 = [c for c in vels if c.evt and c.evt["kind"] == "TIER0"]
    bad_evt = [c for c in vels if c.evt and c.evt["kind"] not in ("CANCELLED", "DONE", "TIER0")]
    statuses = [c for c in cmds if c.verb == "STATUS" and c.reply and c.reply["type"] == "ACK"]
    no_st = [c for c in statuses if c.st is None]
    not_remote = [c for c in statuses if c.st and c.st["mode"] != "REMOTE"]
    orphans = [o for o in log.orphans if in_win(o[0], win)]
    garbled = [g for g in log.garbled if in_win(g[0], win)]
    rx = log.rx(win)
    watchdogs = [i for i, _, m in rx if m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG"]
    tof_ms = [m["ms"] for _, _, m in rx if m["type"] == "TOF"]
    tof_gaps = [b - a for a, b in zip(tof_ms, tof_ms[1:]) if b - a > cr["tof_gap_max_ms"]]
    expected_tof = dur / cr["tof_period_ms"]

    problems = {
        "unanswered commands": len(unanswered), "REJ": len(rejected), "VEL without EVT": len(no_evt),
        "unexpected EVT kind": len(bad_evt), "STATUS without ST": len(no_st), "ST not REMOTE": len(not_remote),
        "replies matching no command": len(orphans), "garbled RX lines": len(garbled),
        "TOF gaps": len(tof_gaps), "watchdog trips": len(watchdogs),
    }
    bad = {k: v for k, v in problems.items() if v}
    detail = (f"{len(cmds)} commands ({len(vels)} VEL, {len(statuses)} STATUS), {len(tof_ms)} TOF lines "
              f"(about {expected_tof:.0f} expected), {len(rx)} RX lines parsed")
    if tier0:
        detail += f"; note {len(tier0)} VEL ended by Tier 0 (something in front of the ToF?)"
    if bad:
        detail += "; " + ", ".join(f"{k}: {v}" for k, v in bad.items())
        first = (unanswered[:1] and f"first unanswered seq {unanswered[0].seq} at t={unanswered[0].t}") or \
                (garbled[:1] and f"first garbled at t={garbled[0][1]}: {garbled[0][2]!r}") or \
                (orphans[:1] and f"first orphan at t={orphans[0][1]}: {orphans[0][2]!r}") or ""
        if first:
            detail += f" ({first})"
    rep.add(f"{label}: no lost or unanswered lines", not bad and cmds, detail)

    lat = sorted(c.reply_t - c.t for c in cmds if c.reply)
    if lat:
        p99 = lat[min(len(lat) - 1, int(len(lat) * 0.99))]
        late = sum(1 for x in lat if x > cr["ack_max_ms"])
        rep.add(f"{label}: ACK latency", late == 0,
                f"max {lat[-1]} ms, p99 {p99} ms, {late} over {cr['ack_max_ms']} ms")
    else:
        rep.add(f"{label}: ACK latency", False, "no replies")

    tx_t = [t for i, t, k, _, _ in log.entries if k == "TX" and in_win(i, win)]
    gaps = [b - a for a, b in zip(tx_t, tx_t[1:])]
    worst = max(gaps, default=0)
    rep.add(f"{label}: Pi never silent", tx_t and worst <= cr["tx_gap_max_ms"],
            f"longest gap between Pi lines {worst} ms (max {cr['tx_gap_max_ms']} ms)")


def answer(log, step):
    n = log.note("answer", step=step)
    return n[2].get("wheels_ok") if n else None


def step_cmds(log, step):
    win = log.window("check_start", "check_end", step=step)
    if not win:
        return None
    return [c for c in log.cmds if in_win(c.i, win)]


def acked(c):
    return c.reply is not None and c.reply["type"] == "ACK"


def evt_str(c):
    if c.evt is None:
        return "no EVT"
    e = c.evt
    return f"EVT {e['kind']} dist={e.get('dist')} deg={e.get('deg')}"


def check_a(log, cr, rep):
    name = "check (a) VEL then STOP"
    cmds = step_cmds(log, "a")
    if cmds is None:
        rep.missing(name, "check a")
        return
    pre = cr["preempt_evt_max_ms"]
    vel = next((c for c in cmds if c.verb == "VEL"), None)
    stop = next((c for c in cmds if c.verb == "STOP"), None)
    st = next((c for c in cmds if c.verb == "STATUS"), None)
    ok = vel and stop and acked(vel) and acked(stop) and vel.evt and vel.evt["kind"] == "CANCELLED"
    lag = vel.evt_t - stop.reply_t if ok else None
    ok = ok and lag <= pre
    idle = st is not None and st.st is not None and st.st["cmd"] == 0
    rep.add(name, ok and idle,
            (f"VEL {evt_str(vel)}" if vel else "no VEL") +
            (f", {lag} ms after the STOP ACK (max {pre})" if lag is not None else "") +
            (f", STATUS after: cmd={st.st['cmd']}" if st and st.st else ", no ST after"))


def check_b(log, cr, rep):
    name = "check (b) VEL replaced by VEL"
    cmds = step_cmds(log, "b")
    if cmds is None:
        rep.missing(name, "check b")
        return
    vels = [c for c in cmds if c.verb == "VEL"]
    ok, detail = False, f"{len(vels)} VEL sent"
    if len(vels) == 2:
        v1, v2 = vels
        detail = f"first {evt_str(v1)}, second {evt_str(v2)}"
        ok = (acked(v1) and acked(v2) and v1.evt and v2.evt and v1.evt["kind"] == "CANCELLED"
              and v2.evt["kind"] == "DONE" and v1.evt_t - v2.reply_t <= cr["preempt_evt_max_ms"])
        if v1.evt and v2.evt:
            ran = v2.evt["ms"] - v1.evt["ms"]
            want = int(v2.args[2])
            detail += f", second ran {ran} ms (want {want} +/- {cr['vel_duration_tol_ms']})"
            ok = ok and abs(ran - want) <= cr["vel_duration_tol_ms"]
    rep.add(name, ok, detail)


def check_moved(log, cr, rep, step, label, key, limit):
    """(c) and (d): EVT DONE with the measured key at most -limit, and your y answer."""
    cmds = step_cmds(log, step)
    if cmds is None:
        rep.missing(label, f"check {step}")
        return
    vel = next((c for c in cmds if c.verb == "VEL"), None)
    ans = answer(log, step)
    auto = log.note("answer", step=step) and log.note("answer", step=step)[2].get("auto") == 1
    fake = any(m and m["type"] == "HELLO" and "fake" in str(m["fw"]) for _, _, k, _, m in log.entries if k == "RX")
    ok = (vel and acked(vel) and vel.evt and vel.evt["kind"] == "DONE"
          and isinstance(vel.evt.get(key), int) and vel.evt[key] <= -limit and ans == "y" and (fake or not auto))
    who = "automatic answer" + ("" if fake else ", not accepted from a real ESP32") if auto else "your answer"
    rep.add(label, ok, (evt_str(vel) if vel else "no VEL") + f" (need {key} <= -{limit}), "
            f"{who}: {ans or 'none'}")


def check_c(log, cr, rep):
    check_moved(log, cr, rep, "c", "check (c) backward, all wheels", "dist", cr["min_dist_mm"])


def check_d(log, cr, rep):
    check_moved(log, cr, rep, "d", "check (d) pivot clockwise", "deg", cr["min_deg"])


def check_watchdog(log, cr, rep):
    names = ("watchdog trip time", "watchdog: car stopped, stays IDLE")
    win = log.window("watchdog_start", "watchdog_end")
    if not win:
        for n in names:
            rep.missing(n, "watchdog_start / watchdog_end")
        return
    rx = log.rx(win)
    trip = next(((i, m) for i, _, m in rx if m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG"), None)
    if trip is None:
        rep.add(names[0], False, "no EVT 0 WATCHDOG")
        rep.add(names[1], False, "no EVT 0 WATCHDOG")
        return
    i_trip, m_trip = trip
    method = log.note("watchdog_start")[2].get("method", "wire")
    last_st = next((m for i, _, m in reversed(rx) if m["type"] == "ST" and i < i_trip), None)
    if last_st is None:
        rep.add(names[0], False, f"{method}: no ST line before the trip")
    else:
        gap = m_trip["ms"] - last_st["ms"]
        ok = cr["watchdog_min_ms"] <= gap <= cr["watchdog_max_ms"]
        detail = f"{method}: {gap} ms after the last answered line (allowed {cr['watchdog_min_ms']} to " \
                 f"{cr['watchdog_max_ms']})"
        if method == "silence":
            # The trip must come from the silence: no Pi line between the last one before it and the trip.
            tx = [(i, t) for i, t, k, _, _ in log.entries if k == "TX" and in_win(i, win)]
            before = [t for i, t in tx if i < i_trip]
            after = [t for i, t in tx if i > i_trip]
            quiet = (after[0] - before[-1]) if before and after else 0
            ok = ok and quiet >= cr["watchdog_silence_ms"] - 20
            detail += f", Pi silent {quiet} ms (need {cr['watchdog_silence_ms']})"
        rep.add(names[0], ok, detail)

    vel = next((c for c in reversed(log.cmds) if c.verb == "VEL" and in_win(c.i, win) and c.i < i_trip
                and acked(c)), None)
    stopped = (vel is not None and vel.evt is not None and vel.evt["kind"] == "CANCELLED"
               and 0 <= m_trip["ms"] - vel.evt["ms"] <= 20)
    detail = f"VEL in flight {evt_str(vel)}" if vel else "no VEL was in flight"
    back_event = "resumed" if method == "silence" else "wire_reconnected"
    back = log.note(back_event)
    if back is None:
        rep.add(names[1], False, detail + f"; {back_event} missing from the log")
        return
    after = [c for c in log.cmds if back[0] <= c.i <= win[1]]
    st = next((c for c in after if c.verb == "STATUS" and c.st), None)
    rej = next((c for c in after if c.verb == "VEL"), None)
    idle = st is not None and st.st["mode"] == "IDLE"
    refused = rej is not None and rej.reply is not None and rej.reply["type"] == "REJ" and rej.reply["reason"] == "mode"
    detail += (f"; afterwards ST mode={st.st['mode']}" if st else "; no ST afterwards")
    detail += (f", VEL got {rej.reply['type']} {rej.reply['reason'] or ''}".rstrip() if rej and rej.reply
               else ", VEL afterwards unanswered")
    rep.add(names[1], stopped and idle and refused, detail)


# Each phase: (has it run in this log?, its check). With several runs, each phase is judged
# from the newest run that has it, so a rerun of the checks combines with an earlier soak.
PHASES = [
    ("soak", lambda log: log.window("soak_start", "soak_end"), check_soak),
    ("a", lambda log: log.window("check_start", "check_end", step="a"), check_a),
    ("b", lambda log: log.window("check_start", "check_end", step="b"), check_b),
    ("c", lambda log: log.window("check_start", "check_end", step="c"), check_c),
    ("d", lambda log: log.window("check_start", "check_end", step="d"), check_d),
    ("watchdog", lambda log: log.window("watchdog_start", "watchdog_end"), check_watchdog),
]


def analyze_runs(runs, cr):
    """runs: [(name, bridge.log text)], oldest first. Rows are tagged with their run when there are several."""
    logs = [(name, parse_log(text)) for name, text in runs]
    rep = Report()
    for _, present, check in PHASES:
        name, log = next(((n, l) for n, l in reversed(logs) if present(l)), logs[-1])
        first = len(rep.rows)
        check(log, cr, rep)
        if len(logs) > 1:
            rep.rows[first:] = [(n, ok, f"{d} [{name}]") for n, ok, d in rep.rows[first:]]
    return rep


def analyze(text, cr):
    return analyze_runs([("run", text)], cr)


def find_log(arg):
    if arg:
        p = Path(arg)
        if not p.exists():
            p = RUNS_DIR / arg
        return p / "bridge.log" if p.is_dir() else p
    runs = sorted(d for d in RUNS_DIR.glob("*-s05") if (d / "bridge.log").exists())
    if not runs:
        raise SystemExit(f"no *-s05 run with a bridge.log in {RUNS_DIR}")
    return runs[-1] / "bridge.log"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="*", help="run IDs, run folders or bridge.log files (default: newest *-s05 run). "
                    "With several, each phase comes from the newest run that has it")
    args = ap.parse_args()
    paths = [find_log(a) for a in args.runs] or [find_log(None)]
    paths.sort(key=lambda p: p.parent.name)          # run IDs start with the date and time
    rep = analyze_runs([(p.parent.name, p.read_text(errors="replace")) for p in paths], load_criteria())
    print("Stage 05 check: " + ", ".join(str(p) for p in paths))
    print(rep.text())
    print("ALL PASS" if rep.passed else "NOT PASSED")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
