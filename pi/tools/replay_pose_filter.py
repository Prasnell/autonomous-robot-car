#!/usr/bin/env python3
"""Replay a run's follow_path attempts with recorded tag noise, under the old and the new pose corrections (2026-10-27).

The 2026-10-27 floor session (run 20261027-090000-demo) had two follow_path runs around boxes fail: one off_path
after a single tag sighting moved the pose 313 mm sideways, one stopped by the watch after three sightings moved it
100 to 160 mm each way. This tool asks what the same paths would have done with the tag pose filter
(robot/posefilter.py).

From the run folder:
  - the encoders' own track: ST lines from bridge.log, integrated step by step in the car's frame (forward travel and
    heading change), so the POSE SET jumps drop out. That is taken as the truth (the encoder EVTs showed the car
    driving straight while the pose jumped).
  - each tag sighting (detections.jsonl) as noise against that truth: distance, bearing and tag heading minus what a
    perfect camera at the encoder pose would read, plus the solver's leftover position error.
  - the ToF hit points (GRID lines placed at the encoder pose): the boxes, fixed in the truth frame.
  - the path (controller.log start: pose and home-frame waypoints).

Then a kinematic car follows the path (robot/pathfollow.py FollowPath at 10 Hz, wheels doing what VEL says). Its
encoder pose drifts DRIFT_DEG_PER_M of heading per metre (worse than the few cm per 2 m of stage 6). Each recorded
sighting, in time order from the path start, is replayed as the camera's view from the kinematic car's TRUE pose
plus that sighting's noise. The ToF watch sees the boxes from the true pose and places them with the believed pose,
as robotd does. Policies:
  old      every sighting at least 1000 ms after the last applied in full (robotd before 2026-10-27)
  blended  the filter's moving mode throughout (no hold)
  held     the filter as robotd runs it now: held during follow_path, released at the end

Reported per path and policy: how it ended, the largest cross-track the follower saw (believed) and the true one
(the true front from the curve), steering reversals (curvature sign changes over STEER_FLIP), the true outline's
closest pass to a ToF point, and for held the release correction.

Usage:
  python3 pi/tools/replay_pose_filter.py ~/runs/20261027-090000-demo
  python3 pi/tools/replay_pose_filter.py ~/runs/20261027-090000-demo --extract pi/sim/recorded/pose_filter_20261027.json
  python3 pi/tools/replay_pose_filter.py --fixture pi/sim/recorded/pose_filter_20261027.json
"""

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import obstacles, pathfollow, posefilter  # noqa: E402
from robot.wheels import half_track_mm  # noqa: E402
from robot.tags import CAMERA_AHEAD_MM  # noqa: E402

TAG_HOME = (0.0, 0.0)           # the home tag is the map origin
OLD_RESET_MS = 1000             # robotd's TAG_RESET_MS before 2026-10-27
DRIFT_DEG_PER_M = 1.0           # encoder heading error per metre in the replay (35 mm sideways over 2 m)
STEER_FLIP = 0.5                # curvature (1/m) both sides of a reversal must exceed to count
NOISE_AFTER_MS = 15000          # sightings kept from the path start
TOF_HALF_DEG = 30.0             # the ToF's columns cover +/- 30 degrees (8 x 7.5)


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def view(car, tag_xy=TAG_HOME):
    """(distance, bearing) a perfect camera on the car would read for a tag on the floor at tag_xy."""
    x, y, h = car
    H = math.radians(h)
    cx, cy = x + CAMERA_AHEAD_MM * math.cos(H), y + CAMERA_AHEAD_MM * math.sin(H)
    return math.hypot(tag_xy[0] - cx, tag_xy[1] - cy), wrap(math.degrees(math.atan2(tag_xy[1] - cy, tag_xy[0] - cx)) - h)


# ---------------- reading the run ----------------
def encoder_track(bridge_log):
    """[(t_pi, (x, y, h))] from ST lines, with POSE SET jumps taken out: each step is the forward travel and heading
    change in the car's own frame. Across a POSE SET the step comes from the ST's measured wheel speeds instead."""
    out, prev, pending, E = [], None, False, None
    for line in open(bridge_log):
        p = line.split()
        if len(p) > 3 and p[1] == "TX" and p[3] == "POSE":
            pending = True
            continue
        if len(p) < 4 or p[1] != "RX" or p[2] != "ST":
            continue
        d = dict(kv.split("=", 1) for kv in p[3:] if "=" in kv)
        t, cur = int(p[0]), (int(d["x"]), int(d["y"]), int(d["h"]), int(d["vl"]), int(d["vr"]))
        if prev is None:
            E = cur[:3]
        else:
            dt = (t - prev[0]) / 1000
            if pending:
                vl, vr = (prev[1][3] + cur[3]) / 2, (prev[1][4] + cur[4]) / 2
                ds, dh = (vl + vr) / 2 * dt, math.degrees((vr - vl) / (2 * half_track_mm()) * dt)
            else:
                a = prev[1]
                H = math.radians(a[2])
                ds = (cur[0] - a[0]) * math.cos(H) + (cur[1] - a[1]) * math.sin(H)
                dh = wrap(cur[2] - a[2])
            mid = math.radians(E[2] + dh / 2)
            E = (E[0] + ds * math.cos(mid), E[1] + ds * math.sin(mid), wrap(E[2] + dh))
        pending = False
        prev = (t, cur)
        out.append((t, E))
    return out


def at(track, t):
    """The track's pose at t (linear between ST lines)."""
    lo, hi = 0, len(track) - 1
    if t <= track[0][0]:
        return track[0][1]
    if t >= track[-1][0]:
        return track[-1][1]
    while hi - lo > 1:
        m = (lo + hi) // 2
        lo, hi = (m, hi) if track[m][0] <= t else (lo, m)
    (t0, a), (t1, b) = track[lo], track[hi]
    f = (t - t0) / max(1, t1 - t0)
    return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, wrap(a[2] + wrap(b[2] - a[2]) * f)


def rebase(p, a, b):
    """Pose p of track a's frame in track b's frame, where a and b are the same instant (a rigid move)."""
    dh = wrap(b[2] - a[2])
    D = math.radians(dh)
    dx, dy = p[0] - a[0], p[1] - a[1]
    return (b[0] + dx * math.cos(D) - dy * math.sin(D), b[1] + dx * math.sin(D) + dy * math.cos(D), wrap(p[2] + dh))


def paths(controller_log):
    """[{t0, t_end, why, pose, waypoints}] for each follow_path in controller.log."""
    out, cur = [], None
    for line in open(controller_log):
        p = line.split()
        if len(p) < 3 or p[1] != "follow_path":
            continue
        kv = dict(x.split("=", 1) for x in p[2:] if "=" in x)
        if kv.get("event") == "start":
            cur = {"t0": int(p[0]), "pose": [float(v) for v in kv["pose"].split(",")],
                   "waypoints": [[float(v) for v in w.split(",")] for w in kv["waypoints"].split(";")]}
        elif kv.get("event") == "end" and cur:
            cur.update(t_end=int(p[0]), why=kv["why"], max_xt=int(kv["max_xt"]))
            out.append(cur)
            cur = None
    return out


def extract(run, printed_tag=None):
    """The replay's inputs from a run folder: per path the start, the waypoints, the recorded outcome, the noise of
    each sighting and the boxes' ToF points, all in that path's frame (the controller's start pose)."""
    run = Path(run)
    meta = json.loads((run / "meta.json").read_text())
    if printed_tag is None:
        printed_tag = 10 if meta.get("args", {}).get("tags") == "test" else 0
    track = encoder_track(run / "bridge.log")
    dets = []
    for line in open(run / "detections.jsonl"):
        d = json.loads(line)
        for tg in d["tags"]:
            if tg["id"] == printed_tag:
                dets.append((d["t_pi"], tg))
    grids = []
    for line in open(run / "bridge.log"):
        p = line.split(maxsplit=3)
        if len(p) == 4 and p[1] == "RX" and p[2] == "GRID":
            vals = p[3].split()
            grids.append((int(p[0]), [int(v) for v in vals[1].split(",")]))
    out = []
    for fp in paths(run / "controller.log"):
        t0 = fp["t0"]
        e0 = at(track, t0)
        p0 = tuple(fp["pose"])
        noise = []
        for t, tg in dets:
            if not t0 <= t <= t0 + NOISE_AFTER_MS:
                continue
            truth = rebase(at(track, t), e0, p0)
            dist, brg = view(truth)
            raw = tuple(tg["pose"])             # tag 0 is the origin, heading 0: the tag frame is the home frame
            ex, ey = posefilter.estimate(TAG_HOME, tg["dist_mm"], tg["bearing_deg"], raw[2])
            noise.append({"dt": t - t0, "dd": round(tg["dist_mm"] - dist, 1), "db": round(tg["bearing_deg"] - brg, 2),
                          "dth": round(wrap(raw[2] - truth[2]), 2), "rx": round(raw[0] - ex, 1),
                          "ry": round(raw[1] - ey, 1)})
        pts = []
        for t, g in grids:
            if t0 <= t <= fp["t_end"]:
                car = rebase(at(track, t), e0, p0)
                pts += [[round(v) for v in q] for q in obstacles.points(obstacles.columns(g), car)]
        out.append({"t0": t0, "pose": list(p0), "waypoints": fp["waypoints"], "recorded_why": fp["why"],
                    "recorded_max_xt": fp["max_xt"], "noise": noise, "tof_points": pts})
    return {"run": run.name, "printed_tag": printed_tag, "paths": out}


# ---------------- the replay ----------------
def tof_columns(truth, cloud):
    """The 8 ToF column readings the car at truth would get from the fixed cloud of hit points."""
    x, y, h = truth
    H = math.radians(h)
    sx, sy = x + obstacles.TOF_AHEAD_MM * math.cos(H), y + obstacles.TOF_AHEAD_MM * math.sin(H)
    cols = [obstacles.FAR_MM] * 8
    for px, py in cloud:
        b = wrap(math.degrees(math.atan2(py - sy, px - sx)) - h)
        if abs(b) >= TOF_HALF_DEG:
            continue
        c = min(7, max(0, int((TOF_HALF_DEG - b) / obstacles.ZONE_DEG)))
        cols[c] = min(cols[c], math.hypot(px - sx, py - sy))
    return cols


def replay(path, policy, drift=DRIFT_DEG_PER_M):
    p0 = tuple(path["pose"])
    ctl = pathfollow.FollowPath(path["waypoints"], p0, 0, vmax=275)
    truth, belief = list(p0), list(p0)
    filt = posefilter.TagPoseFilter()
    if policy == "held":
        filt.hold()
    noise = sorted(path["noise"], key=lambda n: n["dt"])
    cloud = [tuple(q) for q in path["tof_points"]]
    ni, last_old, last_filt = 0, -OLD_RESET_MS, -posefilter.FILTER_PERIOD_MS
    max_true_xt, curvs, hits, tick, why, min_clear = 0.0, [], 0, 0, None, math.inf
    applied = []
    t = 0
    while True:
        while ni < len(noise) and noise[ni]["dt"] <= t:
            n = noise[ni]
            ni += 1
            dist, brg = view(truth)
            dist, brg, rh = dist + n["dd"], brg + n["db"], wrap(truth[2] + n["dth"])
            ex, ey = posefilter.estimate(TAG_HOME, dist, brg, rh)
            raw = (ex + n["rx"], ey + n["ry"], rh)
            if policy == "old":
                if n["dt"] - last_old >= OLD_RESET_MS:
                    last_old = n["dt"]
                    applied.append((n["dt"], math.hypot(raw[0] - belief[0], raw[1] - belief[1])))
                    belief = list(raw)
            elif n["dt"] - last_filt >= posefilter.FILTER_PERIOD_MS:
                last_filt = n["dt"]
                dec = filt.sighting(posefilter.Sighting(n["dt"], 0, TAG_HOME, dist, brg, raw), tuple(belief), False)
                if dec.applied:
                    applied.append((n["dt"], math.hypot(dec.delta[0], dec.delta[1])))
                    belief = [belief[0] + dec.delta[0], belief[1] + dec.delta[1], wrap(belief[2] + dec.delta[2])]
        if tick % 3 == 0 and ctl.phase == "follow":
            # the watch: the ToF sees the boxes from the truth, robotd places the hits with the belief
            cols = tof_columns(truth, cloud)
            d, _ = pathfollow.ahead(ctl, obstacles.points(cols, tuple(belief), pathfollow.WATCH_RANGE_MM))
            hits = hits + 1 if d < pathfollow.WATCH_MM else 0
            if hits >= pathfollow.WATCH_HITS:
                why = "obstacle"
                break
        dec = ctl.step(t, tuple(belief))
        if dec.action != "vel":
            why = dec.why
            break
        if dec.curv is not None:
            curvs.append(dec.curv * 1000)
        fx, fy = pathfollow.front_of(truth)
        max_true_xt = max(max_true_xt, min(math.dist((fx, fy), q) for q in ctl.pts))
        if cloud:
            min_clear = min(min_clear, min(pathfollow.outline_dist(tuple(truth), q) for q in cloud))
        dt = pathfollow.PERIOD_S
        ds, dh = (dec.vl + dec.vr) / 2 * dt, math.degrees((dec.vr - dec.vl) / (2 * half_track_mm()) * dt)
        for p, extra in ((truth, 0.0), (belief, drift * ds / 1000)):
            mid = math.radians(p[2] + dh / 2)
            p[0], p[1], p[2] = p[0] + ds * math.cos(mid), p[1] + ds * math.sin(mid), wrap(p[2] + dh + extra)
        t += 100
        tick += 1
    flips, sign = 0, 0
    for k in curvs:
        if abs(k) >= STEER_FLIP:
            s = 1 if k > 0 else -1
            flips += sign != 0 and s != sign
            sign = s
    res = {"policy": policy, "why": why, "max_xt": round(ctl.max_xt), "max_true_xt": round(max_true_xt),
           "steer_reversals": flips, "max_k": round(max(map(abs, curvs), default=0), 2),
           "min_clearance_mm": None if min_clear == math.inf else round(min_clear), "elapsed_ms": t,
           "corrections": len(applied), "max_correction_mm": round(max((a for _, a in applied), default=0))}
    if policy == "held":
        r = filt.release()
        res["release"] = {"why": r.why, "n": r.n,
                          "delta": [round(v, 1) for v in r.delta] if r.applied else None}
    return res


def run_all(data, drift=DRIFT_DEG_PER_M):
    out = []
    for p in data["paths"]:
        out.append({"t0": p["t0"], "recorded_why": p["recorded_why"], "recorded_max_xt": p["recorded_max_xt"],
                    "results": [replay(p, pol, drift) for pol in ("old", "blended", "held")]})
    return out


def report(rows):
    lines = []
    for r in rows:
        lines.append(f"path at t_pi {r['t0']}: recorded {r['recorded_why']}, max_xt {r['recorded_max_xt']}")
        for x in r["results"]:
            rel = f"  release {x['release']['why']} {x['release']['delta']}" if "release" in x else ""
            lines.append(f"  {x['policy']:8s} {x['why']:9s} max_xt {x['max_xt']:4d} true {x['max_true_xt']:4d}  "
                         f"reversals {x['steer_reversals']}  max_k {x['max_k']:+.2f}  clearance "
                         f"{x['min_clearance_mm']}  corrections {x['corrections']} (max {x['max_correction_mm']} mm)"
                         f"{rel}")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", nargs="?", help="run folder")
    ap.add_argument("--fixture", help="a JSON file written by --extract, instead of a run folder")
    ap.add_argument("--extract", metavar="OUT", help="write the replay's inputs to OUT (JSON) and replay them")
    ap.add_argument("--drift", type=float, default=DRIFT_DEG_PER_M, help="encoder heading drift, deg per metre")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    if bool(a.run) == bool(a.fixture):
        ap.error("give a run folder or --fixture")
    data = json.loads(Path(a.fixture).read_text()) if a.fixture else extract(Path(a.run).expanduser())
    if a.extract:
        Path(a.extract).parent.mkdir(parents=True, exist_ok=True)
        Path(a.extract).write_text(json.dumps(data, separators=(",", ":")) + "\n")
    rows = run_all(data, a.drift)
    print(json.dumps(rows, indent=1) if a.json else report(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
