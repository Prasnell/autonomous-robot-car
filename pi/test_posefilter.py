#!/usr/bin/env python3
"""Tests for the tag pose filter (robot/posefilter.py, 2026-10-27). No hardware, no camera, never /dev/ttyAMA0.

unit (the filter alone, synthetic sightings of the home tag at the origin)
  geometry     estimate() from a perfect view (gototag.sim_view) gives the true rear-axle point, at 1 and 3 m, any side
  stationary   still: nothing before STILL_MIN sightings; then the median, not the newest: one 20 degree outlier among
               nine changes nothing; applied in full; at most every STILL_APPLY_MS; inside the deadband nothing sent;
               carried while still: the median restarts
  blend        moving, 80 mm off: a fraction BLEND_K_MM / distance of it, more for a near tag than a far one
  cap          moving, 140 mm off at 1 m: cut to CAP_MM; heading cut to CAP_DEG
  theta        moving: the tag's theta 10 degrees off moves the position not at all (distance and bearing only)
  reject       moving, 313 mm off once (the 2026-10-27 jump): rejected; three in a row that agree: taken, capped;
               three that disagree: all rejected
  hold         during follow_path: nothing applied; release() gives the median of the last held ones, capped;
               too few held: nothing
  gyro         heading_source gyro, anchored: still, the heading moves only a little, the position in full
  anchor       gyro, not anchored (the ESP32 booted with h = 0, the car facing the tag at 180 from 1.7 m): nothing under
               ANCHOR_N; the first trusted window sets the heading in full (why stationary_anchor), the next ones only
               nudge; unanchor() starts again. At 3 m, or with readings flipping +/-6 deg: never (anchor_wait,
               too_far / yaw_spread). Anchored, an untrusted window: position only (stationary_position). Moving
               past anchor_max_mm: no heading nudge. release() before any anchor: nothing
anchor (tonight's still sightings, pi/sim/recorded/anchor_20261031.json, 2026-10-31 evening, the car facing tag 10
        at h 180, through a gyro filter booted at 0, 0, 0)
  3 m          the old filter anchored h 166.6 (run 20261031-090800) / 176.1; the new one never anchors (too_far), and
               with no distance limit the spread gate alone still refuses the squared-box run
  1.6 m        squared box: anchors within 10 s, h within 2 deg of 180, y within 80 mm
replay (recorded tag noise from the 2026-10-27 session, pi/sim/recorded/pose_filter_20261027.json, through
        pi/tools/replay_pose_filter.py on a kinematic car)
  old          the old full POSE SET per sighting ends both paths off_path (the session's failure)
  held         the filter with the hold arrives on both, within 60 mm true cross-track, no correction during the path
robotd (the fake ESP32 and simulated tags through robotd's vision loop, tags with noise)
  still        the car standing: tag_seen lines with mode=stationary, a pose_reset why=stationary; the pose ends within
               60 mm of the truth
  path         follow_path: every sighting during it is held_path (no pose_reset between behavior_start and
               behavior_end), tag_hold_end after it
  boot         the fake booted at pose (0, 0, 0) with its IMU ok, the car really at (1700, 0, 180) facing the home tag
               (run 20261031-090300-demo, which placed itself at x=-3709): a tag_seen why=stationary_anchor, then the
               pose within 80 mm and 3 deg of the truth, not mirrored
  bearing box  the far boot with box A near the line to the tag: the world state's anchor spot swings past it; a
               box well off the line: the spot straight on
  far boot     the same at 3.2 m with test tag 10: no pose_reset, anchor_wait heading=too_far, status and the world
               state say the heading is unknown and to drive closer
  replay       tonight's recorded sightings as the camera (sim_tags.ReplayTagSource) with the fake ESP32: 3 m no
               pose_reset; 1.6 m a stationary_anchor within 2 deg of 180
  go_to_tag    go_home from 2.5 m with the heading unknown docks as before: it steers on the bearing (arrived, src=dr
               ticks in controller.log, heading_unknown sightings while it drives, no pose_reset)

stage5 (2026-11-13, the Check drive diagnosis, robot/posefilter.py)
  turning      moving, the gyro over TURN_RATE_MAX_DEG_S: nothing applied; a VEL curve's rate: applied
  deadband     moving, a few mm: nothing sent (each POSE SET rewrites the heading)
  guard        an anchor sighting past anchor_max_disagree_mm: refused even after AGREE_N agree; the home tag the same
               way: taken; before any anchor: an anchor may set the heading; pose_filter.yaml loads, bad values refused
  synthetic    the car anchors on tag 10, drives to anchor 12 and stands at 1.5 m; anchor 12 stored with a wrong
               facing (sign flipped, or 180 off): without the guard the trusted window rotates the pose; with it every
               such correction is refused and the pose stays within 1 deg and 60 mm; a right facing: nothing refused
  PoseSetter   20 s of pivoting with a POSE SET every 200 ms: the old way loses the turn, PoseSetter keeps it within 1
               deg; 200 sets at a fractional heading: the rounding never adds up

Run: ~/venvs/robot/bin/python pi/test_posefilter.py [--only unit|stage5|replay|anchor|robotd]
"""

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
from robot import gototag as g  # noqa: E402
from robot import posefilter as pf  # noqa: E402
from robot.posefilter import Sighting, TagPoseFilter, estimate  # noqa: E402

FIXTURE = HERE / "sim" / "recorded" / "pose_filter_20261027.json"
ANCHOR_FIXTURE = HERE / "sim" / "recorded" / "anchor_20261031.json"
failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def see(car, t=0, dth=0.0, dd=0.0, db=0.0):
    """A sighting of the home tag (origin, facing +x) from a true car pose, with optional errors."""
    v = g.sim_view(car, (0, 0, 0), near_mm=0)
    raw_h = pf.wrap(car[2] + dth)
    ex, ey = estimate((0, 0), v["dist_mm"] + dd, v["bearing_deg"] + db, raw_h)
    return Sighting(t, 0, (0.0, 0.0), v["dist_mm"] + dd, v["bearing_deg"] + db, (ex, ey, raw_h))


def test_unit():
    for car in ((1000, 0, 180), (3000, 400, 175), (2500, -700, -170)):
        v = g.sim_view(car, (0, 0, 0), near_mm=0)
        ex, ey = estimate((0, 0), v["dist_mm"], v["bearing_deg"], car[2])
        check(f"unit geometry: estimate from a perfect view at {car} gives the car's point",
              math.dist((ex, ey), car[:2]) < 0.5, f"{ex:.1f},{ey:.1f}")

    # stationary (anchored, the encoder heading; within anchor_max_mm so a trusted window may set the heading)
    truth = (1500, 100, 178)
    belief = (1400, 300, 170)
    f = TagPoseFilter()
    f.anchored()
    decs = [f.sighting(see(truth, t=200 * i, dth=20 if i == 2 else 0), belief, True) for i in range(4)]
    check("unit stationary: fewer than STILL_MIN sightings: nothing applied",
          all(d.why == "stationary_wait" and not d.applied for d in decs), str([d.why for d in decs]))
    d = f.sighting(see(truth, t=800), belief, True)
    ex, ey = estimate((0, 0), g.sim_view(truth, (0, 0, 0))["dist_mm"], g.sim_view(truth, (0, 0, 0))["bearing_deg"],
                      belief[2])
    check("unit stationary: the fifth (fewer than ANCHOR_N): the position from distance and bearing at the current "
          "heading, the heading untouched (why stationary_position)",
          d.applied and d.why == "stationary_position" and d.delta[2] == 0 and d.untrusted == "too_few"
          and math.dist((belief[0] + d.delta[0], belief[1] + d.delta[1]), (ex, ey)) < 1, f"{d.why} {d.delta}")
    ds = [f.sighting(see(truth, t=200 * i), belief, True) for i in range(5, 9)]
    check("unit stationary: the next ones under STILL_APPLY_MS wait", all(x.why == "stationary_wait" for x in ds),
          str([x.why for x in ds]))
    d = f.sighting(see(truth, t=1800), belief, True)
    new = (belief[0] + d.delta[0], belief[1] + d.delta[1], belief[2] + d.delta[2])
    check("unit stationary: nine, the yaw readings agree (the 20 degree outlier trimmed): applied in full from the "
          "median, heading included", d.applied and d.why == "stationary" and math.dist(new[:2], truth[:2]) < 2
          and abs(pf.wrap(new[2] - truth[2])) < 0.1 and d.spread < 0.1, f"{d.why} {new} spread {d.spread}")
    d3 = f.sighting(see(truth, t=2800), truth, True)
    check("unit stationary: the pose already agrees: nothing sent", d3.why == "stationary_agrees" and not d3.applied,
          d3.why)
    f = TagPoseFilter()
    f.anchored()
    for i in range(9):
        f.sighting(see(truth, t=200 * i, dth=(-1) ** i * 12), belief, True)
    d = f.sighting(see(truth, t=2000, dth=12), belief, True)
    check("unit stationary: theta flipping +/-12 degrees (the IPPE pair, as at 3 m): not trusted (yaw_spread), the "
          "heading untouched, the position at the current heading",
          d.applied and d.why == "stationary_position" and d.untrusted == "yaw_spread" and d.delta[2] == 0,
          f"{d.why} {d.untrusted} {d.delta}")
    f = TagPoseFilter()
    f.anchored()
    for i in range(6):
        f.sighting(see(truth, t=200 * i), belief, True)
    moved = (1500, -300, 170)
    d = f.sighting(see(moved, t=1200), belief, True)
    ds = [f.sighting(see(moved, t=1400 + 200 * i), belief, True) for i in range(4)]
    new = (belief[0] + ds[-1].delta[0], belief[1] + ds[-1].delta[1])
    check("unit stationary: carried 1 m while still: the median restarts, and after STILL_MIN new sightings the pose is "
          "the new place", d.why == "stationary_restart" and ds[-1].applied and math.dist(new, moved[:2]) < 2,
          f"{d.why} {[x.why for x in ds]} {new}")
    f = TagPoseFilter()
    f.sighting(see(truth, t=0), belief, True)
    d = f.sighting(see(truth, t=200), belief, False)
    check("unit stationary: moving clears the still sightings", len(f.tags[0].still) == 0 and d.mode == "moving")

    # blend: 80 mm sideways, the pose's heading right
    for car, want in (((1200, 0, 180), pf.BLEND_K_MM / 1030), ((2700, 0, 180), pf.BLEND_K_MM / 2530)):
        f = TagPoseFilter()
        belief = (car[0], car[1] + 80, car[2])
        d = f.sighting(see(car), belief, False)
        check(f"unit blend: moving, 80 mm off at {car[0] / 1000:.1f} m: alpha {want:.2f} of it, heading untouched",
              d.why == "blended" and abs(d.delta[1] + 80 * d.alpha) < 1 and abs(d.alpha - want) < 0.02
              and abs(d.delta[2]) < 0.01, f"{d.why} alpha {d.alpha} delta {d.delta}")
    # cap
    f = TagPoseFilter()
    car = (1200, 0, 180)
    d = f.sighting(see(car, dth=14), (1200, 140, 180), False)
    check("unit cap: moving, 140 mm off at 1 m and the tag's heading 14 deg off: position cut to CAP_MM, heading to "
          "CAP_DEG",
          d.why == "capped" and abs(math.hypot(d.delta[0], d.delta[1]) - pf.CAP_MM) < 0.01
          and abs(d.delta[2]) <= pf.CAP_DEG + 1e-9, f"{d.delta}")
    # theta does not move the position
    f = TagPoseFilter()
    d = f.sighting(see((1500, 0, 180), dth=10), (1500, 0, 180), False)
    check("unit theta: moving, the tag's theta 10 degrees off: the position stays (distance and bearing), heading "
          "nudged at most CAP_DEG", math.hypot(d.delta[0], d.delta[1]) < 1 and 0 < d.delta[2] <= pf.CAP_DEG,
          f"{d.delta}")
    f = TagPoseFilter()
    d = f.sighting(see((3200, 0, 180), dth=10), (3200, 0, 180), False)
    check("unit theta: moving, the tag past anchor_max_mm (3 m): no heading nudge at all (nothing left to send: "
          "moving_agrees)", d.why == "moving_agrees" and not d.applied, f"{d.why} {d.delta}")
    # the 2026-10-27 jump: the encoders right, the tag's theta 8 degrees off moved the raw pose 313 mm sideways
    f = TagPoseFilter()
    car = (2655, -266, 175)
    s = see(car, dth=8)
    d = f.sighting(s, car, False)
    check("unit reject: the 2026-10-27 jump (encoders right, theta 8 deg off, raw pose 300+ mm sideways): the position "
          "moves under 1 mm, the heading at most CAP_DEG", math.dist(s.raw[:2], car[:2]) > 300
          and math.hypot(*d.delta[:2]) < 1 and abs(d.delta[2]) <= pf.CAP_DEG,
          f"raw {math.dist(s.raw[:2], car[:2]):.0f} mm off, delta {d.delta}")
    # reject: a sighting whose distance and bearing really disagree with the pose by 313 mm
    f = TagPoseFilter()
    d = f.sighting(see(car, dd=313), car, False)
    check("unit reject: moving, a sighting 313 mm off in distance: rejected", d.why == "rejected" and not d.applied,
          f"{d.why} off {d.innov}")
    d = f.sighting(see(car, t=200, dd=313), car, False)
    d3 = f.sighting(see(car, t=400, dd=313), car, False)
    check("unit reject: three in a row that agree: taken in, capped at CAP_MM",
          d.why == "rejected" and d3.applied and d3.why == "capped" and math.hypot(*d3.delta[:2]) <= pf.CAP_MM + 1e-9,
          f"{d.why} {d3.why} {d3.delta}")
    f = TagPoseFilter()
    ds = [f.sighting(see((2500, 0, 180), t=200 * i, dd=(-1) ** i * 250), (2500, 0, 180), False) for i in range(5)]
    check("unit reject: five 250 mm off that disagree with each other: all rejected",
          all(d.why == "rejected" for d in ds), str([d.why for d in ds]))

    # hold
    f = TagPoseFilter()
    f.anchored()
    f.hold()
    truth = (2000, 0, 180)
    ds = [f.sighting(see(truth, t=200 * i, dth=(-1) ** i * 2), (2000, 60, 180), False) for i in range(10)]
    check("unit hold: during follow_path nothing is applied", all(d.why == "held_path" and not d.applied for d in ds))
    r = f.release()
    check("unit hold: release: the median of the held ones (60 mm), applied once",
          r.applied and r.why == "after_path" and abs(r.delta[1] + 60) < 3 and not f.holding, f"{r.why} {r.delta}")
    f.hold()
    for i in range(12):
        f.sighting(see(truth, t=200 * i), (2000, 300, 170), False)
    r = f.release()
    check("unit hold: release 300 mm and 10 deg off: capped at RELEASE_CAP_MM and RELEASE_CAP_DEG",
          r.why == "after_path_capped" and abs(math.hypot(*r.delta[:2]) - pf.RELEASE_CAP_MM) < 0.01
          and abs(r.delta[2]) == pf.RELEASE_CAP_DEG, f"{r.delta}")
    f.hold()
    f.sighting(see(truth), (2000, 60, 179), False)
    r = f.release()
    check("unit hold: one held sighting only: nothing applied", r.why == "after_path_too_few" and not r.applied, r.why)

    f = TagPoseFilter()
    f.hold()
    for i in range(10):
        f.sighting(see(truth, t=200 * i), (2000, 60, 180), False)
    r = f.release()
    check("unit hold: a car-frame path before any anchor: release applies nothing (after_path_unanchored)",
          r.why == "after_path_unanchored" and not r.applied, r.why)

    # gyro
    f = TagPoseFilter("gyro")
    f.anchored()
    truth, belief = (1500, 0, 180), (1400, 100, 178)
    for i in range(9):
        f.sighting(see(truth, t=200 * i), belief, True)
    d = f.sighting(see(truth, t=1800), belief, True)
    hd = belief[2] + d.delta[2]
    ex, ey = estimate((0, 0), g.sim_view(truth, (0, 0, 0))["dist_mm"], g.sim_view(truth, (0, 0, 0))["bearing_deg"], hd)
    check("unit gyro: still, 2 deg off (within REANCHOR_DEG): the heading moves only HEADING_ALPHA[gyro] of the way; "
          "the position follows distance and bearing from that heading", d.applied and d.why == "stationary"
          and 0 < d.delta[2] <= pf.CAP_DEG
          and math.dist((belief[0] + d.delta[0], belief[1] + d.delta[1]), (ex, ey)) < 1, f"{d.why} {d.delta}")
    f = TagPoseFilter("gyro")
    f.anchored()
    belief = (1400, 100, 132)           # 48 deg off: the 2026-11-13 Check drive's start, 1.2 m from tag 10
    for i in range(9):
        f.sighting(see(truth, t=200 * i), belief, True)
    d = f.sighting(see(truth, t=1800), belief, True)
    new = (belief[0] + d.delta[0], belief[1] + d.delta[1], pf.wrap(belief[2] + d.delta[2]))
    check("unit gyro: still, anchored, 48 deg off (2026-11-13: stationary_agrees for 7 minutes): the trusted window "
          "sets the heading in full (why stationary_reanchor) and the position from it",
          d.applied and d.why == "stationary_reanchor" and abs(pf.wrap(new[2] - 180)) < 0.5
          and math.dist(new[:2], truth[:2]) < 5, f"{d.why} {new}")
    # anchor: the ESP32 booted with h = 0, the car facing the home tag from +1.7 m (h 180)
    f = TagPoseFilter("gyro")
    truth, belief = (1700, 0, 180), (0.0, 0.0, 0.0)
    ds = [f.sighting(see(truth, t=200 * i), belief, True) for i in range(8)]
    check("unit anchor: not anchored, fewer than ANCHOR_N still sightings: nothing applied (anchor_wait too_few)",
          not any(x.applied for x in ds) and ds[-1].why == "anchor_wait" and ds[-1].untrusted == "too_few"
          and f.anchor_status["why"] == "too_few", f"{[x.why for x in ds]}")
    d = f.sighting(see(truth, t=1600), belief, True)
    after = (belief[0] + d.delta[0], belief[1] + d.delta[1], pf.wrap(belief[2] + d.delta[2]))
    check("unit anchor: gyro, not anchored, booted at h 0 facing the tag at 180: the first stationary fix sets the "
          "heading in full (why stationary_anchor) and the position from it, not the mirror image",
          d.applied and d.why == "stationary_anchor" and abs(pf.wrap(after[2] - 180)) < 0.5
          and math.dist(after[:2], truth[:2]) < 5 and f.heading_anchored, f"{d.why} {after}")
    ds = [f.sighting(see(truth, t=2000 + 200 * i, dth=10.0), after, True) for i in range(9)]
    d = [x for x in ds if x.why != "stationary_wait"][-1]
    check("unit anchor: anchored now, a trusted window reading 10 deg off (over REANCHOR_DEG): the heading follows "
          "it in full (stationary_reanchor)", d.why == "stationary_reanchor" and abs(d.delta[2] - 10) < 0.5,
          f"{d.why} {d.delta}")
    ds = [f.sighting(see(truth, t=4000 + 200 * i, dth=1.5), (truth[0], truth[1], 180.0), True) for i in range(9)]
    d = [x for x in ds if x.why != "stationary_wait"][-1]
    check("unit anchor: a window 1.5 deg off (within REANCHOR_DEG): only nudged, under the deadband (agrees)",
          d.why == "stationary_agrees" and not d.applied, f"{d.why} {d.delta}")
    f.unanchor()
    for i in range(9):
        d = f.sighting(see(truth, t=4000 + 200 * i), (1600.0, 50.0, 90.0), True)
    check("unit anchor: after unanchor() (ESP32 reset) the next stationary fix sets the heading in full again",
          d.why == "stationary_anchor" and abs(pf.wrap(90 + d.delta[2] - 180)) < 0.5, f"{d.why} {d.delta}")
    # untrusted anchors: the heading stays unknown
    f = TagPoseFilter("gyro")
    ds = [f.sighting(see((3200, 0, 180), t=200 * i), (0.0, 0.0, 0.0), True) for i in range(20)]
    check("unit anchor: the tag at 3 m (past anchor_max_mm, 2000 mm for 162.6 mm): never anchors, even with perfect "
          "readings; anchor_status says too_far", not any(x.applied for x in ds) and not f.heading_anchored
          and f.anchor_status["why"] == "too_far" and ds[-1].why == "anchor_wait", f"{ds[-1].why} {f.anchor_status}")
    f = TagPoseFilter("gyro")
    ds = [f.sighting(see((1700, 0, 180), t=200 * i, dth=(-1) ** i * 6), (0.0, 0.0, 0.0), True) for i in range(20)]
    check("unit anchor: at 1.7 m with yaw readings flipping +/-6 deg: never anchors (yaw_spread)",
          not any(x.applied for x in ds) and f.anchor_status["why"] == "yaw_spread", f"{f.anchor_status}")
    check("unit anchor: anchor_max_mm scales with the tag: 2000 mm at 162.6, about 3100 at 325.1",
          abs(pf.anchor_max_mm(162.6) - 2000) < 1 and 3000 < pf.anchor_max_mm(325.1) < 3200,
          f"{pf.anchor_max_mm(325.1):.0f}")
    try:
        TagPoseFilter("compass")
        check("unit gyro: an unknown heading source is refused", False)
    except ValueError:
        check("unit gyro: an unknown heading source is refused", True)


def test_replay():
    sys.path.insert(0, str(HERE / "tools"))
    import replay_pose_filter as rp
    rows = rp.run_all(json.loads(FIXTURE.read_text()))
    print(rp.report(rows))
    for r in rows:
        res = {x["policy"]: x for x in r["results"]}
        old, held = res["old"], res["held"]
        check(f"replay {r['t0']}: the old full POSE SET per sighting ends off_path (as on the floor: "
              f"{r['recorded_why']})", old["why"] == "off_path", f"{old['why']} max_xt {old['max_xt']}")
        check(f"replay {r['t0']}: held during the path: arrives, true cross-track under 60 mm, at most one steering "
              "reversal, nothing applied during the path", held["why"] == "arrived" and held["max_true_xt"] < 60
              and held["steer_reversals"] <= 1 and held["corrections"] == 0,
              f"{held['why']} max_xt {held['max_xt']} true {held['max_true_xt']} rev {held['steer_reversals']}")
        print(f"  max cross-track before {old['max_xt']} mm (recorded on the floor {r['recorded_max_xt']}), "
              f"after {held['max_xt']} mm (true {held['max_true_xt']})")


def replay_anchor(rows, old=False):
    """Tonight's still sightings through a fresh gyro filter, the ESP32 booted at (0, 0, 0); each applied decision
    moves the pose. old: the filter before the trusted-heading gate (any 5-sighting median anchors).
    (first applied: (seconds, why, pose after) or None, end pose, anchored, anchor_status)"""
    saved = (pf.ANCHOR_N, pf.ANCHOR_MAX_MM, pf.ANCHOR_SPREAD_DEG)
    if old:
        pf.ANCHOR_N, pf.ANCHOR_MAX_MM, pf.ANCHOR_SPREAD_DEG = pf.STILL_MIN, 1e9, 1e9
    try:
        f = TagPoseFilter("gyro")
        pose, last, first, t0 = (0.0, 0.0, 0.0), None, None, rows[0][0]
        for t, d, b, x, y, th in rows:
            if last is not None and t - last < pf.FILTER_PERIOD_MS:      # robotd hands one per FILTER_PERIOD_MS
                continue
            last = t
            dec = f.sighting(Sighting(t, 0, (0.0, 0.0), d, b, (x, y, th), 162.6), pose, True)
            if dec.applied:
                pose = (pose[0] + dec.delta[0], pose[1] + dec.delta[1], pf.wrap(pose[2] + dec.delta[2]))
                if first is None:
                    first = ((t - t0) / 1000, dec.why, pose)
        return first, pose, f.heading_anchored, f.anchor_status
    finally:
        pf.ANCHOR_N, pf.ANCHOR_MAX_MM, pf.ANCHOR_SPREAD_DEG = saved


def test_anchor():
    """Tonight's pose check (2026-10-31 evening): the car still, facing tag 10 squarely (truth y 0, h 180)."""
    fx = json.loads(ANCHOR_FIXTURE.read_text())
    for rid, run in fx["runs"].items():
        rows = run["sightings"]
        old, new = replay_anchor(rows, old=True), replay_anchor(rows)
        o = old[0][2] if old[0] else None
        n = new[0][2] if new[0] else None
        print(f"  {rid} tape {run['tape_mm']} box {run['box']}: old anchor "
              + (f"x {o[0]:.0f} y {o[1]:.0f} h {o[2]:.1f} at {old[0][0]:.1f} s" if o else "none")
              + "; new " + (f"x {n[0]:.0f} y {n[1]:.0f} h {n[2]:.1f} at {new[0][0]:.1f} s" if n else
                            f"none ({new[3]['why']}, spread {new[3]['spread']:.1f})"))
        if run["tape_mm"] >= 3000:
            if run["squared"]:
                check(f"anchor {rid} (3 m, box squared): the old filter anchored 4 deg or more off (as recorded, h 166.6)",
                      o is not None and abs(pf.wrap(o[2] - 180)) >= 4, f"{o}")
            check(f"anchor {rid} (3 m): the new filter never anchors, the heading stays unknown (too_far)",
                  new[0] is None and not new[2] and new[3]["why"] == "too_far", f"{new[0]} {new[3]}")
        elif run["squared"]:
            check(f"anchor {rid} (1.6 m, box squared): anchors within 10 s, h within 2 deg of 180, y within 80 mm",
                  n is not None and new[0][1] == "stationary_anchor" and new[0][0] < 10
                  and abs(pf.wrap(n[2] - 180)) <= 2 and abs(n[1]) <= 80, f"{new[0]}")
            check(f"anchor {rid}: and stays there (end h within 2 deg)", abs(pf.wrap(new[1][2] - 180)) <= 2,
                  f"{new[1]}")
    # the 3 m squared run with the distance limit off: the spread gate alone still never trusts it
    saved = pf.ANCHOR_MAX_MM
    pf.ANCHOR_MAX_MM = 1e9
    try:
        r = replay_anchor(fx["runs"]["20261031-090800-demo"]["sightings"])
    finally:
        pf.ANCHOR_MAX_MM = saved
    check("anchor 20261031-090800 with no distance limit: the yaw spread alone never trusts the 3 m readings",
          r[0] is None and r[3]["why"] == "yaw_spread", f"{r[0]} {r[3]}")


def test_robotd():
    import tempfile
    import time
    from test_go_to_tag import Rig

    from sim.fake_esp32 import Scene

    def rig_at(tmp, start, theta=6.0, **kw):
        r = Rig(tmp, start, **kw)
        r.sim.dist_noise, r.sim.bearing_noise, r.sim.theta_noise = 0.01, 0.3, theta  # 2026-10-27 orders of size
        r.run_dir = r.d.run_dir
        return r

    def events(rig, name):
        return [ln for ln in (rig.run_dir / "robotd.log").read_text().splitlines() if f" {name} " in ln + " "]

    # standing still with the pose off: the stationary median anchors it (1.7 m: within anchor_max_mm; the tag's
    # theta noise 1 deg, about the core of tonight's 1.6 m readings)
    tmp = tempfile.TemporaryDirectory()
    rig = rig_at(tmp.name, (1700, 0, 180), theta=1.0)
    try:
        rig.fake.pose[:] = [1600.0, 150.0, 172.0]      # the encoder pose off, the truth not (as a POSE SET would)
        time.sleep(3.5)
        seen = events(rig, "tag_seen")
        resets = [ln for ln in events(rig, "pose_reset") if "why=stationary" in ln]
        st = rig.c.call("status")["result"]["pose"]
        check("robotd still: tag_seen lines say mode=stationary; a pose_reset why=stationary; the pose within 60 mm of "
              "the truth", any("mode=stationary" in ln for ln in seen) and resets
              and math.dist((st["x"], st["y"]), (1700, 0)) < 60, f"{len(seen)} tag_seen, {len(resets)} resets, {st}")
        check("robotd still: every tag_seen carries raw, why and applied",
              seen and all("raw=" in ln and "why=" in ln and "applied=" in ln for ln in seen), seen[-1] if seen else "")
        r = rig.c.call("follow_path", waypoints=[[500, 0], [1000, 150]], frame="car")
        lines = (rig.run_dir / "robotd.log").read_text().splitlines()
        a = next(i for i, ln in enumerate(lines) if "behavior_start name=follow_path" in ln)
        b = next(i for i, ln in enumerate(lines) if "behavior_end name=follow_path" in ln)
        during = lines[a:b]
        held = [ln for ln in during if " tag_seen " in ln]
        check("robotd path: follow_path arrives; every sighting during it is held_path, no pose_reset during it",
              r["ok"] and r["result"]["why"] == "arrived" and held and all("why=held_path" in ln for ln in held)
              and not any(" pose_reset " in ln for ln in during), f"{r.get('result', {}).get('why')} {len(held)} held")
        check("robotd path: a tag_hold_end line after it", any(" tag_hold_end " in ln for ln in lines[b - 2:]))
    finally:
        rig.close()

    # boot: the ESP32 booted at (0, 0, 0) with its IMU ok; the car really stands at +2.7 m facing the home tag
    # The tag is hidden for the first 1.5 s, so the first sighting comes with the pose known and the car still, as on
    # the car (else robotd's first_fix path, for a pose not known yet, takes the first sighting whole). With the
    # filter anchored from the start (the old behaviour) this placed the car at x=-2715 h=0.
    rig = rig_at(tmp.name, (1700, 0, 180), theta=1.0, boot_pose=(0, 0, 0), hide=[(0, 1.5)])
    try:
        time.sleep(5.0)
        seen = events(rig, "tag_seen")
        st = rig.c.call("status")["result"]["pose"]
        src = [ln for ln in events(rig, "heading_source")]
        check("robotd boot: hs=gyro from the start (heading_source src=gyro), a tag_seen why=stationary_anchor, the pose "
              "within 80 mm and 3 deg of (1700, 0, 180), not mirrored; status heading anchored",
              any("src=gyro" in ln for ln in src) and any("why=stationary_anchor" in ln for ln in seen)
              and math.dist((st["x"], st["y"]), (1700, 0)) < 80 and abs(pf.wrap(st["h"] - 180)) < 3
              and st.get("heading") == "anchored",
              f"{st}; {sum('why=stationary_anchor' in ln for ln in seen)} anchor lines; {src[-1:] }")
    finally:
        rig.close()

    # boot facing the tag from 3 m: the heading stays unknown, and status and the world state say why. Test tag 10
    # (162.6 mm, anchor_max_mm 2000) as on the car: printed tag 0 (325.1 mm) would anchor out to about 3100 mm
    yaml_path = Path(tmp.name) / "tags.yaml"
    yaml_path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    rig = rig_at(tmp.name, (3200, 0, 180), theta=1.0, boot_pose=(0, 0, 0), tags={10: (0, 0, 0)}, tags_yaml=yaml_path)
    try:
        time.sleep(4.0)
        st = rig.c.call("status")["result"]["pose"]
        ws = rig.c.call("world_state")["result"]["text"]
        lines = (rig.run_dir / "robotd.log").read_text().splitlines()
        check("robotd far boot: at 3 m no pose_reset, an anchor_wait heading=too_far line, status heading unknown "
              "with a note that points to the anchor spot, the world state's heading line says unknown",
              not any(" pose_reset " in ln for ln in lines)
              and any(" anchor_wait " in ln and "heading=too_far" in ln for ln in lines)
              and st.get("heading") == "unknown" and st["src"] == "none" and "spot" in st.get("heading_note", "")
              and "heading: unknown" in ws, f"{st}; {[ln for ln in ws.splitlines() if 'heading' in ln]}")
    finally:
        rig.close()

    # the same far boot with Part A's box A (centre 2.30 m, 9 cm left of the line) between the car and the tag: the
    # world state gives an anchor spot whose path passes box A (robot/approach.py; the full drive is
    # test_approach_anchor.py), not stop and ask
    from sim.sim_world import Box
    rig = rig_at(tmp.name, (3205, 0, 180), theta=1.0, boot_pose=(0, 0, 0), tags={10: (0, 0, 0)}, tags_yaml=yaml_path,
                 boxes=[Box(2300, -90, name="A")])
    try:
        time.sleep(4.0)
        r = rig.c.call("world_state")["result"]
        line = next((ln for ln in r["text"].splitlines() if ln.startswith("heading:")), "")
        wps = (r.get("anchor_spot") or {}).get("waypoints_car", [])
        check("robotd far boot, box A near the bearing line: an anchor spot whose frame=car path swings out past box "
              "A (a waypoint 200 mm or more to the side), no ask", "Anchor spot" in line and "ask" not in line
              and len(wps) >= 2 and max(abs(w[1]) for w in wps) >= 200, f"{line[:300]} {wps}")
    finally:
        rig.close()
    rig = rig_at(tmp.name, (3205, 0, 180), theta=1.0, boot_pose=(0, 0, 0), tags={10: (0, 0, 0)}, tags_yaml=yaml_path,
                 boxes=[Box(2300, -380, name="aside")])
    try:
        time.sleep(4.0)
        r = rig.c.call("world_state")["result"]
        line = next((ln for ln in r["text"].splitlines() if ln.startswith("heading:")), "")
        wps = (r.get("anchor_spot") or {}).get("waypoints_car", [])
        check("robotd far boot, a box the ToF sees 380 mm off the line: the anchor spot is straight on (no swing)",
              bool(r.get("obstacles")) and "Anchor spot" in line and wps and all(abs(w[1]) < 30 for w in wps), f"{line}; obstacles {[(o['id'], o['ahead_mm'], o['left_mm']) for o in r.get('obstacles') or []]}")
    finally:
        rig.close()

    # tonight's recorded sightings through robotd and the fake ESP32 (booted at 0, 0, 0)
    from sim.sim_tags import ReplayTagSource
    fx = json.loads(ANCHOR_FIXTURE.read_text())
    for rid, far in (("20261031-090800-demo", True), ("20261031-090700-demo", False)):
        rows = fx["runs"][rid]["sightings"]
        rig = Rig(tmp.name, (0, 0, 0), boot_pose=(0, 0, 0), tags_yaml=yaml_path,
                  source=lambda clock, rows=rows: ReplayTagSource(clock, rows))
        try:
            time.sleep(9.0)
            st = rig.c.call("status")["result"]["pose"]
            lines = (rig.d.run_dir / "robotd.log").read_text().splitlines()
            resets = [ln for ln in lines if " pose_reset " in ln]
            if far:
                check(f"robotd replay {rid} (3 m, recorded): no pose_reset, heading unknown (too far); recorded on the "
                      "car: an anchor at h 166.6, y -774", not resets and st.get("heading") == "unknown"
                      and any("heading=too_far" in ln for ln in lines if " anchor_wait " in ln), f"{st} {resets[:1]}")
            else:
                check(f"robotd replay {rid} (1.6 m, recorded): a stationary_anchor, h within 2 deg of 180, y within "
                      "80 mm (recorded on the car: h 178.4, y -93)",
                      any("why=stationary_anchor" in ln for ln in resets) and st.get("heading") == "anchored"
                      and abs(pf.wrap(st["h"] - 180)) <= 2 and abs(st["y"]) <= 80, f"{st} {resets[:1]}")
        finally:
            rig.close()

    # the tag hidden for 250 ms during the drive (under LOST_SLOW_MS): the controller runs on dead reckoning
    rig = rig_at(tmp.name, (2500, 150, 175), scene=Scene(), hide=[(2.4, 2.65)])
    try:
        time.sleep(1.0)
        r = rig.c.call("go_home")
        clog = (rig.run_dir / "controller.log").read_text()
        seen = events(rig, "tag_seen")
        moving = [ln for ln in seen if "why=heading_unknown" in ln]
        res = r.get("result", {})
        lines = (rig.run_dir / "robotd.log").read_text().splitlines()
        # since 2026-11-01 evening go_home drives this stretch itself (the tag carried on odometry while hidden) and
        # hands over to go_to_tag at 800 mm, so the 250 ms gap may fall before go_to_tag's dead-reckoning ticks
        check("robotd go_to_tag: go_home from 2.5 m with the heading unknown (too far to anchor) docks as before: it "
              "steers on the bearing; arrived, src=dr ticks or go_home's hand-over, front within 25 mm of 75, no "
              "pose_reset on the way, only the dock's own at the end (why=dock, from 2026-11-21)",
              r["ok"] and res.get("arrived") and ("src=dr" in clog or "event=handoff" in clog) and moving
              and [ln.split()[1:3] for ln in lines if " pose_reset " in ln] == [["pose_reset", "src=home_spot"]]
              and "why=dock" in next(ln for ln in lines if " pose_reset " in ln)
              and abs((res.get("gap_mm") or 0) - 75) <= 25,
              f"{res.get('why')} gap {res.get('gap_mm')} {len(moving)} heading_unknown sightings")
    finally:
        rig.close()
        tmp.cleanup()



def see_tag(car, true_tag, stored_tag, t=0, tag=12, anchor=True):
    """A sighting of a tag at true_tag (x, y, facing) as robotd builds it from the map's stored_tag: the raw pose is
    robot/worldmap.py car_pose_from_tag with the stored facing (a wrong convention makes it wrong), the distance and
    bearing are the camera's own. None when out of view."""
    v = g.sim_view(car, true_tag, near_mm=0)
    if v is None:
        return None
    x, y, th = v["pose"]
    H = math.radians(stored_tag[2])
    raw = (stored_tag[0] + x * math.cos(H) - y * math.sin(H), stored_tag[1] + x * math.sin(H) + y * math.cos(H),
           pf.wrap(stored_tag[2] + th))
    return Sighting(t, tag, stored_tag[:2], v["dist_mm"], v["bearing_deg"], raw, 162.6, anchor=anchor)


def synthetic_drive(stored_facing, guard):
    """Semantic stage 5 (2026-11-13): the car anchors on the home tag, drives to anchor 12 (true face toward -y) and
    stands in front of it at 1.5 m. The map holds anchor 12 with stored_facing. Dead reckoning perfect, so the belief
    is the truth plus whatever the filter applied. Returns (final heading error deg, final position error mm, whys)."""
    true12 = (4000.0, 3000.0, -90.0)
    stored12 = (4000.0, 3000.0, stored_facing)
    f = TagPoseFilter("gyro", guard=guard)
    off = [0.0, 0.0, 0.0]                       # belief minus truth
    whys = []
    t = 0

    def step(car, still, s):
        nonlocal t
        if s is None:
            return
        belief = (car[0] + off[0], car[1] + off[1], pf.wrap(car[2] + off[2]))
        d = f.sighting(s, belief, still, turn_rate=0.0)
        whys.append(d.why)
        if d.applied:
            off[0] += d.delta[0]
            off[1] += d.delta[1]
            off[2] = pf.wrap(off[2] + d.delta[2])
    car = (1500.0, 0.0, 180.0)
    for _ in range(12):                         # still at home: anchors (stationary_anchor)
        t += 200
        step(car, True, see(car, t=t))
    off[2] = 0.0 if abs(off[2]) < 0.6 else off[2]
    for k in range(40):                         # drives to the anchor: x 1500 -> 4000, y 0 -> 1500, facing +y
        t += 200
        car = (1500.0 + 2500 * k / 39, 1500 * k / 39, 90.0)
        step(car, False, see_tag(car, true12, stored12, t=t))
    for _ in range(25):                         # stands 1.5 m in front of it: a trusted still window
        t += 200
        step(car, True, see_tag(car, true12, stored12, t=t))
    return off[2], math.hypot(off[0], off[1]), whys


def test_stage5():
    # turning and the moving deadband
    f = TagPoseFilter("gyro")
    f.anchored()
    d = f.sighting(see((1500, 0, 180), dd=60), (1500, 0, 180), False, turn_rate=60.0)
    check("stage5 turning: moving, the gyro at 60 deg/s (a teleop pivot): not applied (why turning)",
          d.why == "turning" and not d.applied, d.why)
    d = f.sighting(see((1500, 0, 180), t=200, dd=60), (1500, 0, 180), False, turn_rate=5.0)
    check("stage5 turning: the same at 5 deg/s (a VEL curve): applied", d.applied, d.why)
    f = TagPoseFilter("gyro")
    d = f.sighting(see((1500, 0, 180), dd=3), (1500, 0, 180), False)
    check("stage5 deadband: moving, 3 mm off: nothing sent (moving_agrees); every POSE SET rewrites the heading",
          d.why == "moving_agrees" and not d.applied, f"{d.why} {d.delta}")

    # the anchor guard (pose_filter.yaml limits)
    car, tag12 = (2500.0, 0.0, 0.0), (4000.0, 0.0, 180.0)
    f = TagPoseFilter("gyro")
    f.anchored()
    ds = [f.sighting(see_tag(car, tag12, tag12, t=200 * i), (car[0] - 800, car[1], car[2]), False) for i in range(4)]
    check("stage5 guard: an anchor sighting 800 mm from the pose (over anchor_max_disagree_mm): refused, never applied, "
          "even after AGREE_N agreeing ones (the 2026-11-13 tag 11 drag)",
          all(not d.applied for d in ds) and ds[-1].why == "anchor_guard" and ds[-1].refused is not None,
          str([d.why for d in ds]))
    f = TagPoseFilter("gyro")
    f.anchored()
    ds = [f.sighting(see_tag(car, tag12, tag12, t=200 * i, anchor=False), (car[0] - 800, car[1], car[2]), False)
          for i in range(4)]
    check("stage5 guard: the same from a tag that is not an anchor (the home tag): taken in as before",
          ds[-1].applied and ds[-1].why == "capped", str([d.why for d in ds]))
    f = TagPoseFilter("gyro")
    ds = [f.sighting(see_tag(car, tag12, tag12, t=200 * i), (0.0, 0.0, 90.0), True) for i in range(9)]
    check("stage5 guard: not anchored yet (boot): an anchor may set the heading in full (the guard needs a pose)",
          ds[-1].why == "stationary_anchor" and ds[-1].applied, ds[-1].why)
    guard = pf.load_config(HERE / "config" / "pose_filter.yaml")
    check("stage5 config: pi/config/pose_filter.yaml loads; live anchors off until the floor shows the fix",
          guard["live_anchors"] is False and guard["anchor_max_turn_deg"] == 10, str(guard))
    try:
        bad = HERE / "sim" / "recorded" / "_bad_pose_filter.yaml"
        bad.write_text("live_anchors: yes please\n")
        pf.load_config(bad)
        check("stage5 config: a bad value is refused", False)
    except ValueError:
        check("stage5 config: a bad value is refused", True)
    finally:
        bad.unlink(missing_ok=True)

    # the synthetic drive: an anchor whose stored facing has the wrong convention (sign flipped, or 180 off)
    off_guard = {"anchor_max_turn_deg": 1e9, "anchor_max_jump_mm": 1e9, "anchor_max_disagree_mm": 1e9}
    for name, facing in (("sign flipped (+90 for -90, the same as 180 off)", 90.0),
                         ("90 deg off (along the wall, not its normal)", 0.0)):
        dh0, dp0, w0 = synthetic_drive(facing, off_guard)
        dh1, dp1, w1 = synthetic_drive(facing, None)
        check(f"stage5 synthetic drive, anchor facing {name}: without the guard the trusted window rotates the pose "
              f"(by {dh0:+.0f} deg)", abs(dh0) > 20, f"heading {dh0:+.1f} deg, position {dp0:.0f} mm")
        check(f"stage5 synthetic drive, anchor facing {name}: with the guard every such correction is refused "
              f"(anchor_guard) and the pose stays right", abs(dh1) < 1 and dp1 < 60 and "anchor_guard" in w1,
              f"heading {dh1:+.2f} deg, position {dp1:.0f} mm, {w1.count('anchor_guard')} refused")
    dh2, dp2, w2 = synthetic_drive(-90.0, None)
    check("stage5 synthetic drive, anchor facing right: corrections go through, nothing refused, the pose right",
          abs(dh2) < 1 and dp2 < 60 and "anchor_guard" not in w2, f"heading {dh2:+.2f}, {dp2:.0f} mm")

    # PoseSetter: an ESP32 pivoting at 60 deg/s, a correction (dh 0) every 200 ms from STs 100 ms apart
    for name, use_setter in (("old: integer ST h, no rate", False), ("PoseSetter", True)):
        h_esp = 0.0                             # the ESP32's heading (wrapped)
        err = 0.0                               # what the sets added to it beyond the real turn
        setter = pf.PoseSetter()
        st, st_t = None, 0
        rate = 60.0
        for ms in range(0, 20000, 10):
            h_esp = pf.wrap(h_esp + rate * 0.01)
            if ms % 100 == 0:                   # an ST sampled now, read ST_SAMPLE_LAG_MS later
                st = {"x": 0, "y": 0, "h": round(h_esp), "hg": round(h_esp, 1), "gz": rate, "vl": -200, "vr": 200,
                      "hs": "gyro"}
                st_t = ms + pf.ST_SAMPLE_LAG_MS
            if ms % 200 == 150 and st is not None and ms > st_t:    # a correction sent now (dh 0)
                if use_setter:
                    (_, _, h_set), _ = setter.target(st, ms - st_t, (0.0, 0.0, 0.0))
                else:
                    h_set = st["h"]
                at_land = pf.wrap(h_esp + rate * pf.SET_LAND_MS / 1000)   # the ESP32 when the set lands
                jump = pf.wrap(h_set - at_land)
                err += jump
                h_esp = pf.wrap(h_esp + jump)
        if use_setter:
            check("stage5 PoseSetter: 20 s of pivoting at 60 deg/s with a POSE SET every 200 ms: the heading keeps "
                  "the turn (within 1 deg)", abs(err) < 1.0, f"{err:+.2f} deg")
        else:
            check("stage5 PoseSetter: the old way (the ST's integer h) loses the turn on every set (the 2026-11-13 "
                  "drift)", err < -50, f"{err:+.1f} deg")
    s = pf.PoseSetter()
    hs = []
    for i in range(200):                        # standing at h 30.4: every set rounds; the carry keeps it bounded
        st = {"x": 0, "y": 0, "h": 30, "hg": 30.4 + sum(hs), "gz": 0.0, "vl": 0, "vr": 0, "hs": "gyro"}
        (_, _, h), before = s.target(st, 0, (0.0, 0.0, 0.0))
        hs.append(h - (30.4 + sum(hs)))
    check("stage5 PoseSetter: 200 sets at a fractional heading: the rounding never adds up (within 0.5 deg)",
          abs(sum(hs)) <= 0.5 + 1e-9, f"{sum(hs):+.2f} deg")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=("unit", "stage5", "replay", "anchor", "robotd"))
    a = ap.parse_args(argv)
    if a.only in (None, "unit"):
        test_unit()
    if a.only in (None, "stage5"):
        test_stage5()
    if a.only in (None, "replay"):
        test_replay()
    if a.only in (None, "anchor"):
        test_anchor()
    if a.only in (None, "robotd"):
        test_robotd()
    print()
    print("ALL OK" if not failures else f"{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
