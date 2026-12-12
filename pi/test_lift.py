#!/usr/bin/env python3
"""Lift watch and look round (2026-12-06, run 20261206-090300-demo): robot/liftwatch.py, robotd's set_down unanchor
and _look_round_first, the pose_filter.yaml settings, pi/tools/replay_lift.py. No hardware.

  unit      LiftWatch on made-up lines: each trigger, each guard (busy, the quiet time after a command, a ToF jump
            without the gyro, one gyro sample), set_down still and on a command, reset
  config    pose_filter.yaml: the shipped file loads, bad lift / look values are refused
  replay    the demo's lift (Pi 395 to 415 s): exactly one picked_up and one set_down; two mission runs with docks and
            turns (20261205-090200-demo, 20261206-090100-demo): none. Skipped when ~/runs lacks them
  sim       the fake car standing anchored 1.4 m from tag 10, lifted (a 150 deg hand turn) and set down facing away:
            one picked_up, one set_down, pose_unanchored why=picked_up, the spoken line; turn works without a look;
            go_home looks round in 45 deg pivots, anchors on tag 10 and arrives
  notag     the same, set down 4.8 m away (too far to anchor): go_home looks round 8 stops and ends no_tag_found

Run: python3 pi/test_lift.py [--only unit,config,replay,sim,notag]   (about 2 minutes; timing-sensitive: alone)
"""

import argparse
import math
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "tools"))
import replay_lift  # noqa: E402
from robot import posefilter  # noqa: E402
from robot.liftwatch import LiftWatch  # noqa: E402

failures = []
RUNS = Path.home() / "runs"
DEMO = RUNS / "20261206-090300-demo"
MISSIONS = [RUNS / "20261205-090200-demo", RUNS / "20261206-090100-demo"]


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def st(gz=0.0, el=0, er=0, cmd=0, vl=0, vr=0):
    return {"type": "ST", "gz": gz, "el": el, "er": er, "cmd": cmd, "vl": vl, "vr": vr}


def tof(c):
    return {"type": "TOF", "l": c, "c": c, "r": c}


def names(evs):
    return [e["event"] for e in evs]


def feed(w, seq):
    """seq: (t, kind, msg, busy). All events, in order."""
    out = []
    for t, kind, m, busy in seq:
        out += (w.st if kind == "st" else w.tof)(t, m, busy)
    return out


def test_unit():
    cfg = posefilter.load_config()
    q = cfg["lift_quiet_ms"]
    # gyro: one sample above is not enough, two spanning lift_gyro_ms are
    w = LiftWatch(cfg)
    evs = feed(w, [(0, "st", st(), False), (q + 100, "st", st(gz=20), False)])
    check("unit gyro: one sample above threshold, nothing yet (but fast polling)", evs == [] and w.fast())
    evs = feed(w, [(q + 100 + cfg["lift_gyro_ms"], "st", st(gz=-30), False)])
    check("unit gyro: a second spanning lift_gyro_ms: picked_up why=gyro", names(evs) == ["picked_up"]
          and evs[0]["why"] == "gyro", str(evs))
    # a below-threshold sample in between restarts the run
    w = LiftWatch(cfg)
    evs = feed(w, [(0, "st", st(), False), (q + 100, "st", st(gz=20), False), (q + 400, "st", st(gz=1), False),
                   (q + 700, "st", st(gz=20), False)])
    check("unit gyro: a still sample in between restarts it", evs == [], str(evs))
    # busy: nothing while a command runs, nor within lift_quiet_ms after it
    w = LiftWatch(cfg)
    evs = feed(w, [(0, "st", st(gz=50, el=0), True), (500, "st", st(gz=50, el=300), True),
                   (1000, "st", st(gz=50, el=600), False), (1000 + q - 100, "st", st(gz=50, el=650), False)])
    check("unit busy: a command running, then its coast within lift_quiet_ms: nothing", evs == [], str(evs))
    w = LiftWatch(cfg)
    evs = feed(w, [(0, "st", st(cmd=5, gz=60), False), (600, "st", st(cmd=5, gz=60), False)])
    check("unit busy: ST cmd not 0 counts as driving", evs == [], str(evs))
    # encoders
    w = LiftWatch(cfg)
    e = cfg["lift_enc_ticks"]
    evs = feed(w, [(0, "st", st(el=100, er=100), False), (q, "st", st(el=100, er=100), False),
                   (q + 1000, "st", st(el=100 + e, er=100), False)])
    check("unit encoders: exactly lift_enc_ticks: nothing", evs == [], str(evs))
    evs = feed(w, [(q + 2000, "st", st(el=100 + e + 1, er=100), False)])
    check("unit encoders: one more: picked_up why=encoders", names(evs) == ["picked_up"]
          and evs[0]["why"] == "encoders" and evs[0]["el_d"] == e + 1, str(evs))
    # ToF: a jump alone (someone walking past) is nothing; with the gyro moving it is a lift
    j = cfg["lift_tof_jump_mm"]
    w = LiftWatch(cfg)
    seq = [(0, "st", st(), False), (q, "st", st(), False)] + [(q + 100 * i, "tof", tof(130), False)
                                                              for i in range(1, 8)]
    evs = feed(w, seq + [(q + 900, "tof", tof(130 + j + 50), False)])
    check("unit tof: a jump with the gyro still: nothing", evs == [], str(evs))
    w = LiftWatch(cfg)
    seq = [(0, "st", st(), False), (q, "st", st(gz=25), False)] + [(q + 100 * i, "tof", tof(130), False)
                                                                   for i in range(1, 6)]
    evs = feed(w, seq + [(q + 600, "tof", tof(130 + j + 50), False)])
    check("unit tof: a jump with the gyro moving: picked_up why=tof_gyro", names(evs) == ["picked_up"]
          and evs[0]["why"] == "tof_gyro", str(evs))
    # set_down: still ST spanning set_down_ms
    sd = cfg["set_down_ms"]
    t0 = q + 1000
    evs = feed(w, [(t0, "st", st(gz=40, el=0), False), (t0 + 300, "st", st(gz=0, el=50), False),
                   (t0 + 600, "st", st(gz=0, el=50), False), (t0 + 600 + sd - 50, "st", st(gz=0, el=51), False)])
    check("unit set_down: still, but not yet set_down_ms: nothing", evs == [], str(evs))
    evs = feed(w, [(t0 + 600 + sd, "st", st(gz=0, el=51), False)])
    check("unit set_down: still for set_down_ms: set_down why=still", names(evs) == ["set_down"]
          and evs[0]["why"] == "still" and not w.lifted and not w.fast(), str(evs))
    # set_down on a command while lifted
    w = LiftWatch(cfg)
    lifted = feed(w, [(0, "st", st(), False), (q, "st", st(gz=20), False), (q + 600, "st", st(gz=20), False)])
    check("unit command: lifted first", names(lifted) == ["picked_up"], str(lifted))
    evs = feed(w, [(q + 900, "tof", tof(200), True)])
    check("unit set_down: something drives the car while lifted: set_down why=command",
          names(evs) == ["set_down"] and evs[0]["why"] == "command", str(evs))
    # reset: the ESP32's counts start again
    w = LiftWatch(cfg)
    feed(w, [(q, "st", st(el=5000, er=5000), False)])
    w.reset(q + 100)
    evs = feed(w, [(q + 100 + q, "st", st(el=0, er=0), False), (q + 100 + q + 1000, "st", st(el=2, er=1), False)])
    check("unit reset: counts from 0 after a reboot are not a lift", evs == [], str(evs))
    # off at start until lift_quiet_ms has passed
    w = LiftWatch(cfg)
    evs = feed(w, [(0, "st", st(gz=50), False), (600, "st", st(gz=50), False)])
    check("unit start: not armed in the first lift_quiet_ms", evs == [], str(evs))


def test_config():
    cfg = posefilter.load_config()
    check("config: the shipped pose_filter.yaml loads with the lift watch on", cfg["lift_watch"] is True
          and cfg["look_round_steps"] == 8 and cfg["look_round_step_deg"] == 45)
    with tempfile.TemporaryDirectory() as tmp:
        for bad in ("lift_enc_ticks: 0", "look_round_preset: med", "lift_watch: 1", "look_round_steps: 40",
                    "lift_quiet_ms: abc"):
            p = Path(tmp) / "pf.yaml"
            p.write_text(bad + "\n")
            try:
                posefilter.load_config(p)
                check(f"config: {bad!r} refused", False)
            except ValueError:
                check(f"config: {bad!r} refused", True)


def test_replay():
    if not (DEMO / "bridge.log").exists():
        print(f"[skip] replay: {DEMO} not here")
        return
    evs = replay_lift.replay(DEMO, t_from=395, t_to=415)
    n = names(e for _, e in evs)
    check("replay demo 395 to 415 s: exactly one picked_up and one set_down", n == ["picked_up", "set_down"],
          str(evs))
    if len(evs) == 2:
        check("replay demo: picked_up near the lift's start (401 to 403 s), set_down by 415 s",
              401000 <= evs[0][0] <= 403000 and evs[1][0] <= 415000, f"{evs[0][0]} {evs[1][0]}")
    for run in MISSIONS:
        if not (run / "bridge.log").exists():
            print(f"[skip] replay: {run} not here")
            continue
        evs = replay_lift.replay(run)
        check(f"replay {run.name} (docks and turns): no picked_up", not any(e["event"] == "picked_up"
                                                                             for _, e in evs), str(evs[:4]))


def sim_rig(tmp, start):
    import robotd
    from sim.sim_car import home_scene
    from sim.sim_world import WorldScene
    from test_go_to_tag import Rig
    hb, home_pose = home_scene(tag_height=280.0)
    yaml_path = Path(tmp) / "tags.yaml"
    yaml_path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    rig = Rig(tmp, start, tags={10: home_pose}, tags_yaml=yaml_path, scene=WorldScene(), boxes=hb)
    assert robotd                           # the module Rig drives
    return rig


def wait_for(fn, timeout_s, step=0.1):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        v = fn()
        if v:
            return v
        time.sleep(step)
    return fn()


def lift(rig, deg, to):
    """A hand lift: the gyro turns deg over 2 s (the fake's scripted hand turn), and the true pose is carried to `to`
    (x, y, heading) at the same moment."""
    t_s = time.monotonic() - rig.fake.t0
    rig.fake.scene.hand_turns.append((t_s + 0.3, t_s + 2.3, float(deg)))
    time.sleep(1.3)
    rig.world.truth.carry(to)


def src(rig):
    r = rig.call("status")
    return r["result"]["pose"]["src"] if r.get("ok") and r["result"]["pose"] else None


def test_sim(tmp):
    rig = sim_rig(tmp, (1700, 0, 180))         # rear axle 1.7 m out, facing tag 10
    try:
        if wait_for(lambda: src(rig) not in (None, "none"), 8) in (None, "none"):
            rig.anchor()
        check("sim: anchored on tag 10 before the lift", src(rig) not in (None, "none"), str(src(rig)))
        time.sleep(2.0)
        lift(rig, 150, (1300, 600, -30))        # set down facing away: tag 10 about 125 deg to the right
        got = wait_for(lambda: "pose_unanchored why=picked_up" in rig.log("robotd.log"), 12)
        rlog = rig.log("robotd.log")
        check("sim lift: picked_up, set_down why=still, pose_unanchored why=picked_up",
              bool(got) and rlog.count(" picked_up ") == 1 and rlog.count(" set_down why=still") == 1, "\n".join(
                  l for l in rlog.splitlines() if "picked_up" in l or "set_down" in l))
        said = wait_for(lambda: " moved say=1" in rig.log("robotd.log"), 5)
        check("sim lift: the spoken line once (event moved), tag 10 out of view", bool(said)
              and rig.log("robotd.log").count(" moved say=1") == 1)
        st = rig.call("status")["result"]["pose"]
        check("sim lift: status heading unknown, moved, with the note", st["src"] == "none"
              and st.get("heading") == "unknown" and st.get("moved") is True and "picked up" in st.get(
                  "heading_note", ""), str(st))
        r = rig.call("turn", deg=20, preset="slow")
        check("sim turn: works with no look round", r.get("ok") and "name=look_round" not in rig.log("robotd.log"),
              str(r)[:200])
        time.sleep(2.5)
        rig.c.timeout_s = 300
        r = rig.call("go_home")
        rlog, clog = rig.log("robotd.log"), rig.log("controller.log")
        look = [l for l in clog.splitlines() if l.split(" ", 1)[1].startswith("look_round event=end")]
        res = r.get("result", {})
        check("sim go_home: looked round first, anchored", len(look) == 1 and "anchored=True" in look[0],
              look[0] if look else clog[-1500:])
        turns = [l for l in rig.log("bridge.log").splitlines() if " TX " in l and " TURN 45 " in l]
        check("sim go_home: the look's pivots are 45 deg TURNs, 1 to 7 of them", 1 <= len(turns) <= 7, str(len(turns)))
        check("sim go_home: arrived home after the look", r.get("ok") and res.get("arrived") is True,
              str(r)[:400])
        check("sim go_home: result carries the look", isinstance(res.get("look_round"), dict)
              and res["look_round"].get("anchored") is True, str(res.get("look_round")))
        check("sim: one picked_up in the whole run (the turn and go_home are not lifts)",
              rlog.count(" picked_up ") == 1, str(rlog.count(" picked_up ")))
    finally:
        rig.close()


def test_notag(tmp):
    rig = sim_rig(tmp, (1700, 0, 180))
    try:
        if wait_for(lambda: src(rig) not in (None, "none"), 8) in (None, "none"):
            rig.anchor()
        time.sleep(2.0)
        lift(rig, 180, (4800, 0, 0))            # 4.8 m out, facing away: past TAG_MAX_MM, nothing anchors
        wait_for(lambda: "pose_unanchored why=picked_up" in rig.log("robotd.log"), 12)
        rig.c.timeout_s = 300
        t = time.monotonic()
        r = rig.call("go_home")
        took = time.monotonic() - t
        clog = rig.log("controller.log")
        stops = [l for l in clog.splitlines() if "look_round event=stop" in l]
        turns = [l for l in rig.log("bridge.log").splitlines() if " TX " in l and " TURN 45 " in l]
        check("notag: go_home ends no_tag_found", not r.get("ok") and r.get("error") == "no_tag_found", str(r)[:300])
        check("notag: 8 stops, 7 pivots of 45 deg", len(stops) == 8 and len(turns) == 7,
              f"{len(stops)} stops, {len(turns)} turns")
        check("notag: no go_home drive after the failed look", "go_home event=vel" not in clog)
        print(f"    notag: the look took {took:.1f} s")
    finally:
        rig.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="unit,config,replay,sim,notag")
    only = set(ap.parse_args().only.split(","))
    if "unit" in only:
        test_unit()
    if "config" in only:
        test_config()
    if "replay" in only:
        test_replay()
    for name, fn in (("sim", test_sim), ("notag", test_notag)):
        if name in only:
            with tempfile.TemporaryDirectory() as tmp:
                fn(tmp)
    print("\nPASS" if not failures else f"\nFAIL ({len(failures)}): {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
