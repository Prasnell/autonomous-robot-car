#!/usr/bin/env python3
"""Replay a run's tag corrections offline under the old and the fixed pose correction (stage 5 diagnosis, 2026-11-13).

The 2026-11-13 Check drive (session 20261113-090500, run 20261113-090300-demo) came back 2503 mm and 109 deg off: the
heading drifted because each POSE SET wrote a stale heading into the ESP32 (robot/posefilter.py, the diagnosis at the
top). The car was driven by hand from the joystick page, so where it went did not depend on the pose: the same
sightings come in whatever the pose filter believes. This tool asks what robotd's pose would have been.

From the run folder:
  - the ESP32's own motion, POSE SET jumps taken out: per ST step the distance from the rear encoder ticks (el, er,
    ticks/mm from the HELLO's wheel set) and the heading change from the gyro's float heading (hg). Across a step with
    a POSE SET in it, the heading change is the gyro's after the set (hg minus the heading set) plus the rate (gz) times
    the time from the ST's sample to the set's landing.
  - robotd's commands (TX VEL: the commanded wheels robotd's _pose_now extrapolates with) and every tag_seen line with
    a raw pose (what reached the pose filter, with robotd's still flag as its mode).
Then a simulated ESP32 integrates that motion, and every tag_seen goes through a pose filter at the logged time:
  old      the code before the fix (git 1539f6a: robot/posefilter.py, and POSE SET from robotd's _pose_now: the
           integer ST h advanced by the commanded wheels): a set throws away the turn since the ST was sampled
  fixed    robot/posefilter.py now: PoseSetter, no correction in a turn, the moving deadband, the still re-anchor, the
           anchor guard; anchors live
  home     the same with live_anchors off (only the home tag corrects)
A set lands SET_LAND_MS after it is sent, ST_SAMPLE_LAG_MS after its sample (posefilter.py); the turn between the
sample and the landing is lost under old, and estimated from gz under fixed (as on the car). The replay of old is
checked against what robotd really logged (its trail, its heading against tag 10).

Reported per policy, on the Check drive's own sightings (sightings.jsonl) placed on the replayed poses: the heading
against tag 10 at each visit, the loop closure (housegraph.loop_closure), the anchor estimates (estimate_anchors, as
the Finish report) and check_s5_validation's criteria.

Usage:
  python3 pi/tools/replay_check_drive.py ~/runs/20261113-090300-demo ~/maps/20261113-090500
  python3 pi/tools/replay_check_drive.py RUN SESSION --json out.json
"""

import argparse
import bisect
import importlib.util
import json
import math
import statistics
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
from robot import housegraph, mapcorrect, mapping, posefilter, wheels  # noqa: E402

OLD_COMMIT = "1539f6a"          # robot/posefilter.py before the fix
ST_LAG = posefilter.ST_SAMPLE_LAG_MS
SET_LAND = posefilter.SET_LAND_MS
STOPS_CMD_V = ("STOP", "BRAKE", "TURN", "DRIVE", "ARC", "UNTIL", "DOCK")
SEND_MS = 20                    # tag_seen to POSE SET in robotd.log (the pose_reset lines follow by 13 to 45 ms)


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def kv(tokens):
    out = {}
    for x in tokens:
        if "=" in x:
            k, v = x.split("=", 1)
            out[k] = v
    return out


# ---------------------------------------------------------------- reading the run
def read_run(run_dir):
    run_dir = Path(run_dir)
    sts, sets, vels, tpm = [], [], [], None
    for line in open(run_dir / "bridge.log", errors="replace"):
        p = line.split()
        if len(p) < 3:
            continue
        if p[1] == "RX" and p[2] == "ST":
            d = kv(p[3:])
            if "hg" not in d or "el" not in d:
                continue
            sts.append({"t": int(p[0]), "x": float(d["x"]), "y": float(d["y"]), "h": float(d["h"]),
                        "hg": float(d["hg"]), "gz": float(d.get("gz", 0)), "vl": float(d.get("vl", 0)),
                        "vr": float(d.get("vr", 0)), "el": int(d["el"]), "er": int(d["er"]), "hs": d.get("hs"),
                        "cmd": int(d.get("cmd", 0)),
                        "tpm": float(d["tpm"]) if "tpm" in d else None})
            tpm = tpm or (float(d["tpm"]) if "tpm" in d else None)
        elif p[1] == "TX" and len(p) >= 8 and p[3] == "POSE" and p[4] == "SET":
            sets.append((int(p[0]), float(p[5]), float(p[6]), float(p[7])))
        elif p[1] == "TX" and len(p) >= 6 and p[3] == "VEL":
            vels.append((int(p[0]), float(p[4]), float(p[5])))
        elif p[1] == "TX" and len(p) >= 4 and p[3] in STOPS_CMD_V:     # robotd sets _cmd_v to 0, 0 with these
            vels.append((int(p[0]), 0.0, 0.0))
    seen, ends, map_changes = [], [], []
    for line in open(run_dir / "robotd.log", errors="replace"):
        p = line.split()
        if len(p) < 2:
            continue
        if p[1] == "tag_seen":
            d = kv(p[2:])
            if "raw" not in d or d.get("pose") in (None, "none") or d.get("mode") in (None, "anchor"):
                continue
            seen.append({"t": int(p[0]), "tag": int(d["tag"]), "dist": float(d["dist"]), "brg": float(d["brg"]),
                         "raw": tuple(float(v) for v in d["raw"].split(",")), "mode": d["mode"]})
        elif p[1] == "behavior_end":
            ends.append(int(p[0]))
        elif p[1] == "map_change":
            d = kv(p[2:])
            map_changes.append((int(p[0]), int(d["tag"]), float(d["x"]), float(d["y"]), float(d["h"])))
    return {"sts": sts, "sets": sets, "vels": vels, "seen": seen, "ends": ends, "map_changes": map_changes,
            "tpm": tpm or 2.062}


def odometry(run):
    """[(t_pi, sample_t, ds_mm, dh_deg)] per ST after the first: the ESP32's motion with the POSE SET jumps taken out."""
    sts, sets = run["sts"], run["sets"]
    set_t = [s[0] for s in sets]
    out = []
    for b, a in zip(sts, sts[1:]):
        ds = ((a["el"] - b["el"]) + (a["er"] - b["er"])) / 2 / run["tpm"]
        i = bisect.bisect_right(set_t, a["t"] - ST_LAG - SET_LAND) - 1     # the last set landed before a's sample
        if i >= 0 and set_t[i] + SET_LAND > b["t"] - ST_LAG:
            land = set_t[i] + SET_LAND
            dh = wrap(a["hg"] - sets[i][3]) + b["gz"] * (land - (b["t"] - ST_LAG)) / 1000.0
        else:
            dh = wrap(a["hg"] - b["hg"])
        out.append((a["t"], a["t"] - ST_LAG, ds, dh, a))
    return out


def load_old_filter():
    src = subprocess.run(["git", "-C", str(HERE.parent.parent), "show", f"{OLD_COMMIT}:pi/robot/posefilter.py"],
                         capture_output=True, text=True, check=True).stdout
    spec = importlib.util.spec_from_loader("posefilter_old", loader=None)
    mod = importlib.util.module_from_spec(spec)
    exec(compile(src, f"{OLD_COMMIT}:posefilter.py", "exec"), mod.__dict__)
    return mod


# ---------------------------------------------------------------- the simulation
class Esp32:
    """The simulated ESP32's pose: (x, y, h) floats at time tau (the newest sample or landed set)."""

    def __init__(self, x, y, h, t):
        self.x, self.y, self.h, self.tau = x, y, h, t
        self.prev_sample = t

    def step(self, sample_t, ds, dh):
        span = max(sample_t - self.prev_sample, 1)
        f = min(max((sample_t - self.tau) / span, 0.0), 1.0)    # a set landed inside the step: only the rest counts
        d, a = ds * f, dh * f
        mid = math.radians(self.h + a / 2)
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.h = wrap(self.h + a)
        self.tau = self.prev_sample = sample_t

    def set(self, x, y, h, land_t):
        self.x, self.y, self.h, self.tau = x, y, wrap(h), max(land_t, self.tau)


def simulate(run, policy, old_mod=None, live_anchors=True, anchor_ids=(11, 12, 13), t_end=None):
    """Returns {trail: [(t, x, y, h)], fixes: [...], counts: {why: n}, sets: n}."""
    odo = odometry(run)
    s0 = run["sts"][0]
    esp = Esp32(s0["x"], s0["y"], s0["hg"], s0["t"] - ST_LAG)
    mod = old_mod if policy == "old" else posefilter
    filt = mod.TagPoseFilter("gyro") if policy == "old" else posefilter.TagPoseFilter(
        "gyro", guard=dict(posefilter.DEFAULTS, live_anchors=live_anchors))
    setter = posefilter.PoseSetter(wheels.half_track_mm())
    tags = {0: (0.0, 0.0, 0.0)}
    changes = sorted(run["map_changes"])
    vels, ends = run["vels"], run["ends"]
    vel_t = [v[0] for v in vels]
    last = None                 # (t_pi, st dict as robotd would read it)
    last_set_t = -1
    trail, fixes, counts = [], [], {}
    seen = run["seen"]
    k = 0
    for t_pi, sample_t, ds, dh, raw_st in odo + [(None, None, None, None, None)]:
        # every sighting before this ST
        while k < len(seen) and (t_pi is None or seen[k]["t"] < t_pi):
            s = seen[k]
            k += 1
            if t_end is not None and s["t"] > t_end:
                break
            while changes and changes[0][0] <= s["t"]:
                c = changes.pop(0)
                tags[c[1]] = c[2:]
            if last is None or s["tag"] not in tags:
                continue
            is_anchor = s["tag"] in anchor_ids
            if is_anchor and policy != "old" and not live_anchors:
                counts["anchors_off"] = counts.get("anchors_off", 0) + 1
                continue
            if policy != "old" and last[0] <= last_set_t and t_pi is not None:   # robotd: a fresh ST first
                last = (s["t"], fresh_st(esp, (t_pi, sample_t, ds, dh, raw_st), last[1], s["t"] - ST_LAG))
            pose = pose_now(last, s["t"], vels, vel_t, ends)
            tag_xy = tags[s["tag"]][:2]
            if policy == "old":
                sg = mod.Sighting(s["t"], s["tag"], tag_xy, s["dist"], s["brg"], s["raw"], 162.6)
                dec = filt.sighting(sg, pose, s["mode"] == "stationary")
            else:
                sg = posefilter.Sighting(s["t"], s["tag"], tag_xy, s["dist"], s["brg"], s["raw"], 162.6,
                                         anchor=is_anchor)
                rate = last[1]["gz"] if last[1].get("hs") == "gyro" else None
                still = still_now(last, s["t"], vels, vel_t)
                dec = filt.sighting(sg, pose, still, turn_rate=rate)
            counts[dec.why] = counts.get(dec.why, 0) + 1
            if not dec.applied:
                continue
            send_t = s["t"] + SEND_MS
            if policy == "old":
                now = pose_now(last, send_t, vels, vel_t, ends)
                tgt = (round(now[0] + dec.delta[0]), round(now[1] + dec.delta[1]),
                       round(wrap(now[2] + dec.delta[2])))
                before = now
            else:                       # robotd's _apply_delta: a fresh ST when the newest is old, none in a turn
                st_use, age = last[1], send_t - last[0]
                if age > posefilter.ST_FRESH_MS and t_pi is not None:
                    st_use, age = fresh_st(esp, (t_pi, sample_t, ds, dh, raw_st), last[1], send_t - ST_LAG), 0
                limit = posefilter.STILL_GZ_DEG_S if dec.mode == "stationary" else posefilter.TURN_RATE_MAX_DEG_S
                if abs(st_use["gz"]) > limit:
                    counts["set_skipped_turning"] = counts.get("set_skipped_turning", 0) + 1
                    continue
                tgt, before = setter.target(st_use, age, dec.delta)
            esp.set(*tgt, send_t + SET_LAND)
            last_set_t = send_t
            fixes.append({"k": "fix", "t": send_t, "src": f"tag{s['tag']}", "why": dec.why,
                          "home": int(s["tag"] == 0), "before": [round(before[0]), round(before[1]),
                                                                 round(before[2], 1)], "after": list(tgt)})
        if t_pi is None or (t_end is not None and t_pi > t_end):
            break
        esp.step(sample_t, ds, dh)
        st = {"x": round(esp.x), "y": round(esp.y), "h": round(esp.h), "hg": round(esp.h, 1), "gz": raw_st["gz"],
              "vl": raw_st["vl"], "vr": raw_st["vr"], "hs": raw_st["hs"], "cmd": raw_st["cmd"]}
        last = (t_pi, st)
        trail.append((t_pi, esp.x, esp.y, esp.h))
    return {"trail": trail, "fixes": fixes, "counts": counts, "sets": len(fixes)}


def still_now(last, t, vels, vel_t):
    """robotd's _still() now (teleop standing counts; this run had no other behaviour): the newest ST at most
    STILL_ST_AGE_MS old, after the last stop, cmd 0, wheels 0, gyro still, STILL_MS since the last stop."""
    t_st, st = last
    i = bisect.bisect_right(vel_t, t) - 1
    end = vels[i][0] if i >= 0 and vels[i][1] == 0 and vels[i][2] == 0 else (vels[i][0] + 10 ** 9 if i >= 0 else 0)
    return (t - t_st <= posefilter.STILL_ST_AGE_MS and t_st >= end and st.get("cmd", 0) == 0 and st["vl"] == 0
            and st["vr"] == 0 and abs(st["gz"]) < posefilter.STILL_GZ_DEG_S and t - end >= posefilter.STILL_MS)


def fresh_st(esp, step, prev, ts):
    """The ST a STATUS sent now would bring: the simulated ESP32 at sample time ts, partway through the pending step
    (not applied), its rates interpolated between the last ST and the next."""
    _, sample_t, ds, dh, a = step
    span = max(sample_t - esp.prev_sample, 1)
    f = min(max((ts - esp.tau) / span, 0.0), 1.0)
    w = min(max((ts - esp.prev_sample) / span, 0.0), 1.0)
    d, ang = ds * f, dh * f
    mid = math.radians(esp.h + ang / 2)
    h = wrap(esp.h + ang)
    lerp = lambda k: prev[k] * (1 - w) + a[k] * w     # noqa: E731
    return {"x": esp.x + d * math.cos(mid), "y": esp.y + d * math.sin(mid), "h": round(h), "hg": round(h, 1),
            "gz": lerp("gz"), "vl": lerp("vl"), "vr": lerp("vr"), "hs": a["hs"]}


def pose_now(last, t, vels, vel_t, ends):
    """robotd's _pose_now: the newest ST (integer h) advanced by the commanded VEL since robotd read it."""
    t_st, st = last
    age = (t - t_st) / 1000
    i = bisect.bisect_right(vel_t, t) - 1
    vl = vr = 0.0
    if i >= 0:
        e = bisect.bisect_right(ends, t) - 1
        if e < 0 or ends[e] < vels[i][0]:
            vl, vr = vels[i][1], vels[i][2]
    x, y, h = st["x"], st["y"], st["h"]
    ds, dh = (vl + vr) / 2 * age, math.degrees((vr - vl) / (2 * wheels.half_track_mm()) * age)
    mid = math.radians(h + dh / 2)
    return x + ds * math.cos(mid), y + ds * math.sin(mid), wrap(h + dh)


# ---------------------------------------------------------------- evaluation
def recorded_sim(run):
    """robotd's own pose on the car in the simulate() shape: the ST trail and its POSE SETs."""
    sts = run["sts"]
    tt = [s["t"] for s in sts]
    trail = [(s["t"], s["x"], s["y"], s["hg"]) for s in sts]
    fixes = []
    for t, x, y, h in run["sets"]:
        i = bisect.bisect_right(tt, t) - 1
        if i >= 0:
            b = sts[i]
            fixes.append({"t": t, "before": [b["x"], b["y"], b["hg"]], "after": [x, y, h]})
    return {"trail": trail, "fixes": fixes, "counts": {}, "sets": len(fixes)}


def returns(run, sim, gap_s=10, n=10, max_mm=2500):
    """Every return to the home tag (map tag 0) after a gap: tag minus pose over the first n sightings within max_mm,
    the corrections applied meanwhile added back (as housegraph.loop_closure). [(t_s, dx, dy, dh, d_mm)]"""
    rows = [s for s in run["seen"] if s["tag"] == 0]
    tr = sim["trail"]
    tt = [r[0] for r in tr]
    visits, out = [], []
    for s in rows:
        if not visits or s["t"] - visits[-1][-1]["t"] > gap_s * 1000:
            visits.append([])
        visits[-1].append(s)
    for v in visits[1:]:
        use = [s for s in v if s["dist"] <= max_mm][:n]
        if not use:
            continue
        fx = [f for f in sim["fixes"] if f["t"] >= use[0]["t"] - 50]
        ex, ey, eh = [], [], []
        for s in use:
            i = bisect.bisect_right(tt, s["t"]) - 1
            if i < 0:
                continue
            _, x, y, h = tr[i]
            cx = sum(f["after"][0] - f["before"][0] for f in fx if f["t"] <= s["t"])
            cy = sum(f["after"][1] - f["before"][1] for f in fx if f["t"] <= s["t"])
            ch = sum(wrap(f["after"][2] - f["before"][2]) for f in fx if f["t"] <= s["t"])
            ex.append(s["raw"][0] - x + cx)
            ey.append(s["raw"][1] - y + cy)
            eh.append(wrap(s["raw"][2] - h + ch))
        if ex:
            dx, dy = statistics.median(ex), statistics.median(ey)
            out.append((round(use[0]["t"] / 1000), round(dx), round(dy), round(statistics.median(eh), 1),
                        round(math.hypot(dx, dy))))
    return out



def replayed_session(sess, sim):
    """The Check drive's session with robotd's poses replaced by the replay's (trail rows, fixes, sighting poses)."""
    tr = sim["trail"]
    tt = [r[0] for r in tr]
    t0, t1 = sess["info"].get("t_start"), sess["info"].get("t_end")

    def at(t):
        i = bisect.bisect_right(tt, t) - 1
        if i < 0:
            return None
        return tr[i][1:]
    trail = [{"k": "pose", "t": t, "x": round(x), "y": round(y), "h": round(h, 1)} for t, x, y, h in tr
             if t0 <= t <= t1]
    fixes = [f for f in sim["fixes"] if t0 <= f["t"] <= t1]
    rows = []
    for r in sess["sightings"]:
        p = at(r["t"])
        rows.append(dict(r, pose=None if p is None else [round(p[0]), round(p[1]), round(p[2], 1)]))
    return dict(sess, trail=trail, fixes=fixes, sightings=rows)


def heading_vs_home(sess, home_id=10, max_mm=2000):
    """Per visit to the home tag: the median of tag heading minus pose heading (within max_mm)."""
    rows = [r for r in sess["sightings"] if r["id"] == home_id and r.get("pose") and r["dist"] <= max_mm]
    out = []
    for v in mapcorrect.visits(rows, 10):
        out.append((round(v[0]["t"] / 1000), round(statistics.median(wrap(r["tpose"][2] - r["pose"][2]) for r in v),
                                                   1)))
    return out


def evaluate(sess, home_id):
    import check_s5_validation as chk
    info = sess["info"]
    cfg = dict(mapping.DEFAULTS, **{k: v for k, v in (info.get("config") or {}).items() if k in mapping.DEFAULTS})
    lc = housegraph.loop_closure(sess, cfg, home_id)
    est = housegraph.estimate_anchors(sess, cfg, housegraph.load_criteria(), [11, 12, 13], home_id)
    rep = chk.analyze_session(sess, home_id=home_id)
    return {"loop_closure": lc, "anchors": est, "check": rep.rows, "passed": rep.passed,
            "heading_vs_home": heading_vs_home(sess, home_id)}


def summary(name, ev, sim=None):
    lc = ev["loop_closure"]
    lines = [f"== {name}" + (f": {sim['sets']} POSE SETs, decisions {dict(sorted(sim['counts'].items()))}" if sim else "")]
    lines.append("  heading against tag 10 per visit (t s, tag minus pose deg): " + ", ".join(
        f"{t}: {h:+.1f}" for t, h in ev["heading_vs_home"]))
    lines.append("  loop closure: " + (f"{lc['dist_mm']} mm (dx {lc['dx_mm']}, dy {lc['dy_mm']}), {lc['dh_deg']} deg"
                                       if lc.get("reported") else f"not reported: {lc.get('why')}"))
    for i, a in ev["anchors"].items():
        if not a.get("n"):
            lines.append(f"  tag {i}: {a.get('why')}")
            continue
        lines.append(f"  tag {i}: x {a['x_mm']} y {a['y_mm']} facing {a['heading_deg']} (spread {a['spread_mm']} mm, "
                     f"{a['n']} sightings, {a['n_heading']} for the heading)")
    for n, ok, d in ev["check"]:
        lines.append(f"  {'PASS' if ok else 'FAIL'}  {n}: {d}")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("run", help="the run folder (~/runs/<run id>)")
    ap.add_argument("session", help="the Check drive's session folder or id")
    ap.add_argument("--json", help="write the numbers here")
    a = ap.parse_args(argv)
    run = read_run(a.run)
    d = mapping.find_session(a.session) if not Path(a.session).is_dir() else Path(a.session)
    sess = mapping.load_session(d)
    home_id = sess["info"].get("home_tag", 10)
    t_end = sess["info"].get("t_end")
    out = {}
    print(summary("recorded (robotd on the car)", evaluate(sess, home_id)))
    rec = recorded_sim(run)
    out["recorded_returns"] = returns(run, rec)
    print("  returns to tag 10 over the whole run (t s: tag minus pose dx, dy mm, dh deg): " + fmt_returns(
        out["recorded_returns"]))
    old = load_old_filter()
    for name, kw in (("old", {"policy": "old", "old_mod": old}), ("fixed", {"policy": "fixed"}),
                     ("home", {"policy": "fixed", "live_anchors": False})):
        sim = simulate(run, t_end=t_end, **kw)
        ev = evaluate(replayed_session(sess, sim), home_id)
        print(summary(f"replay {name}", ev, sim))
        rs = returns(run, sim)
        print("  returns to tag 10 over the whole run: " + fmt_returns(rs))
        out[name] = {"loop_closure": ev["loop_closure"], "anchors": ev["anchors"], "passed": ev["passed"],
                     "check": ev["check"], "heading_vs_home": ev["heading_vs_home"], "counts": sim["counts"],
                     "returns": rs}
        if name == "old":
            out["old_vs_recorded"] = old_vs_recorded(run, sim)
            print("  old replay against robotd's own trail: " + ", ".join(f"{k} {v}" for k, v in
                                                                          out["old_vs_recorded"].items()))
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1, default=str) + "\n")
    return 0


def fmt_returns(rs):
    return "; ".join(f"{t}: {dx:+d},{dy:+d} ({d} mm) {dh:+.1f} deg" for t, dx, dy, dh, d in rs)


def old_vs_recorded(run, sim):
    """How closely the old replay follows what robotd really had (ST x, y, h): heading and position differences."""
    rec = {s["t"]: s for s in run["sts"]}
    dh, dp = [], []
    for t, x, y, h in sim["trail"]:
        s = rec.get(t)
        if s:
            dh.append(abs(wrap(h - s["hg"])))
            dp.append(math.hypot(x - s["x"], y - s["y"]))
    if not dh:
        return {}
    return {"heading_median_deg": round(statistics.median(dh), 1), "heading_p90_deg": round(sorted(dh)[len(dh) * 9 // 10], 1),
            "heading_end_deg": round(dh[-1], 1), "position_median_mm": round(statistics.median(dp)),
            "position_end_mm": round(dp[-1])}


if __name__ == "__main__":
    sys.exit(main())
