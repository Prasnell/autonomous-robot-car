#!/usr/bin/env python3
"""Replay a run's ESP32 lines through the lift watch (robot/liftwatch.py, the class robotd runs) and list the
picked_up / set_down it gives, with the thresholds in pi/config/pose_filter.yaml (or --config).

What drives the car comes from the logs, on robotd's clock: a motion command (VEL, DRIVE, TURN, ARC, UNTIL) from its
TX in bridge.log until its EVT, or a behaviour between its behavior_start and behavior_end in robotd.log (robotd live
also counts the motion lock, held a little longer around each op: the replay is the stricter of the two).

Usage:
  python3 pi/tools/replay_lift.py ~/runs/20261206-090300-demo --from 395 --to 415    # the demo's lift: 1 and 1
  python3 pi/tools/replay_lift.py ~/runs/20261206-090100-demo                        # a whole mission run
Exit 0; the counts are on the last line ("picked_up=N set_down=M").
"""

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import posefilter  # noqa: E402
from robot.liftwatch import LiftWatch  # noqa: E402
from robot.protocol import parse_rx  # noqa: E402

MOTION_VERBS = ("VEL", "DRIVE", "TURN", "ARC", "UNTIL")
CMD_MAX_MS = 30000              # a motion command whose EVT never came counts as running this long at most
BEH_RE = re.compile(r"^(\d+) (behavior_start|behavior_end) name=(\S+)")


def behaviours(run):
    """[(t_pi, +1 | -1)] from robotd.log."""
    path = Path(run) / "robotd.log"
    out = []
    if path.exists():
        for line in path.read_text(errors="replace").splitlines():
            m = BEH_RE.match(line)
            if m:
                out.append((int(m.group(1)), 1 if m.group(2) == "behavior_start" else -1))
    return out


def replay(run, cfg=None, t_from=None, t_to=None):
    """The lift watch's events over a run (t_from / t_to in seconds of robotd's clock): [(t_pi, event dict)]."""
    cfg = cfg or posefilter.load_config()
    watch = LiftWatch(cfg)
    beh = sorted(behaviours(run))
    bi, depth = 0, 0
    inflight = {}                       # seq -> t_pi sent
    out = []
    lo = None if t_from is None else t_from * 1000
    hi = None if t_to is None else t_to * 1000
    for line in (Path(run) / "bridge.log").read_text(errors="replace").splitlines():
        p = line.split(" ", 2)
        if len(p) < 3 or not p[0].isdigit():
            continue
        t, d, body = int(p[0]), p[1], p[2]
        if hi is not None and t > hi:
            break
        while bi < len(beh) and beh[bi][0] <= t:
            depth = max(0, depth + beh[bi][1])
            bi += 1
        if d == "TX":
            head, _, rest = body.partition(" ")
            if head.isdigit() and rest.split(" ", 1)[0] in MOTION_VERBS:
                inflight[int(head)] = t
            continue
        if d != "RX":
            continue
        m = parse_rx(body)
        if m is None:
            continue
        if m["type"] == "EVT" and m["seq"]:
            inflight.pop(m["seq"], None)
        for s in [s for s, t0 in inflight.items() if t - t0 > CMD_MAX_MS]:
            del inflight[s]
        busy = depth > 0 or bool(inflight)
        if lo is not None and t < lo:
            if m["type"] in ("ST", "TOF"):      # before the window: only what drove the car, so quiet is right
                if busy:
                    watch.last_busy_t = t
                watch.start_t = watch.start_t if watch.start_t is not None else t
            continue
        if m["type"] == "HELLO":
            watch.reset(t)
            continue
        if m["type"] == "ST":
            evs = watch.st(t, m, busy)
        elif m["type"] == "TOF":
            evs = watch.tof(t, m, busy)
        else:
            continue
        out += [(t, e) for e in evs]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", help="a run folder with bridge.log (and robotd.log)")
    ap.add_argument("--from", dest="t_from", type=float, help="start, seconds of robotd's clock")
    ap.add_argument("--to", dest="t_to", type=float, help="end, seconds of robotd's clock")
    ap.add_argument("--config", help="a pose_filter.yaml other than pi/config's")
    args = ap.parse_args()
    cfg = posefilter.load_config(args.config)
    evs = replay(args.run, cfg, args.t_from, args.t_to)
    for t, e in evs:
        print(f"{t / 1000:9.1f}s {e['event']} " + " ".join(f"{k}={v}" for k, v in e.items() if k != "event"))
    n = {k: sum(1 for _, e in evs if e["event"] == k) for k in ("picked_up", "set_down")}
    print(f"picked_up={n['picked_up']} set_down={n['set_down']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
