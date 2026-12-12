#!/usr/bin/env python3
"""Wheel set geometry on the Pi (2026-12-04, set C fitted): every gap to the front tyres, dock threshold,
approach_object, find_ball and follow_path take the setback, the front-tyre point and the half-track of the set the
ESP32 reports (robot/wheels.py), at use time. Pure logic, no fake ESP32, a few seconds.

  geometry     robot/wheels.py: set B 50 / 205 / 35 / 175 (unchanged), set C 59 / 212 / 42 / 100; the ToF face (155)
               and the lens (170) stay on the chassis
  gaps         go_to_tag (camera gap, ToF gap, the DOCK final's UNTIL), objects (camera and ToF gaps), obstacles
               (distance, home-frame point), go_home (goal gap, outline), world state front line, the home spot
  approach     approach_object's front point and candidate stand-off; find_ball's ToF stop (15 mm lens to ToF face
               on both sets)
  follow_path  wheel speeds from the curve with each set's half-track while moving (B 175, C 100 / 0.40 = 250); a
               kinematic set C car that turns 0.40 of its pivot half-track's rate while moving follows the S path on
               set C's value as set B does on set B
  switch       a HELLO / ST wheels=C through wheels.note() changes every number at once, wheels=B brings set B's back
  outline      robot/car.py per set (2026-12-05): set B 238 x 220, rear-most 33, pivot about the axle midpoint (86),
               clearance 159, path rule 210 / 190 / 160, unchanged; set C 260 x 215, 48, the rear axle, 117,
               207.5 / 187.5 / 157.5; go_home's half-width, pivot point and after_pivot, the simulated car
  backup       a pivot back-up clears the ToF in one go: set B as before (threshold - ToF + 30), set C + its slide at
               creep (8); from the dock at home on C (ToF 125) within the 150 cap; robotd's dead reckoning on set C
               turns at the moving half-track while driving along
  face_topup   robotd's facing pivot and find_ball's pivot on a stub: a back-up that came up short gets one more, then
               the pivot; still short after two, pivot_blocked; set B's single back-up unchanged

The fake ESP32 end to end on set C (go_home's DOCK final at UNTIL 134, front tyres 75 mm from the tag on the camera
and the ToF paths): pi/test_go_to_tag.py --only standoff_c. The floor session on set C: pi/tools/test_s06_floor.py.

Run: python3 pi/test_wheel_sets.py
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot import approach, car, findball, gohome, gototag, obstacles, objects, pathfollow  # noqa: E402
from robot import posefilter, tofcal, wheels, worldmap  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def on(ws):
    wheels.set_active(ws)
    return ws


def geometry():
    got = {ws: (wheels.tof_setback_mm(ws), wheels.front_mm(ws), wheels.camera_to_front_mm(ws), wheels.half_track_mm(ws))
           for ws in ("A", "B", "C")}
    check("set B: setback 50, front tyres 205, lens 35 behind them, half-track 175 (the numbers before)",
          got["B"] == (50, 205, 35, 175), str(got["B"]))
    check("set A: the same as B (both measured on the 2026-10-24 car)", got["A"] == got["B"], str(got["A"]))
    check("set C: setback 59 (wheels.yaml), front tyres 212, lens 42 behind them, half-track 100 (rear track / 2)",
          got["C"] == (59, 212, 42, 100), str(got["C"]))
    check("the ToF face stays 155 ahead of the rear axle (front - setback on B; set C's own tape front 212 is 2 off)",
          wheels.TOF_AHEAD_MM == 155 and wheels.front_mm("B") - wheels.tof_setback_mm("B") == 155
          and wheels.front_mm("C") == 212)
    check("the rear-most point: 33 behind the rear axle on sets A and B (car.yaml), 48 on set C (260 - 212)",
          car.REAR_FROM_AXLE_MM == 33 and car.rear_mm("B") == 33 and car.rear_mm("C") == 48,
          f"{car.rear_mm('B')}, {car.rear_mm('C')}")
    check("no process-wide set by default: the base set (A), set B's numbers",
          wheels.active() == "A" and wheels.front_mm() == 205)


def dock_center(ws):
    """The go_to_tag DOCK final's UNTIL threshold for a 75 mm stand-off, from a car 1.5 m out on set ws."""
    on(ws)
    ctl = gototag.GoToTag(0, 75, 0)
    x, h, t = 1500.0, 180.0, 0
    while t < 60000:
        v = gototag.sim_view((x, 0, h), (0, 0, 0))
        s = gototag.Sighting(t, 0, v["dist_mm"], v["bearing_deg"], v["perp_mm"]) if v else None
        d = ctl.step(t, s, None)
        if d.action != "vel":
            return d
        x -= (d.vl + d.vr) / 2 * 0.1
        t += 100
    return None


def gaps():
    for ws, sb, lens in (("B", 50, 35), ("C", 59, 42)):
        on(ws)
        s = gototag.Sighting(0, 0, 1000.0, 0.0, 1000.0)
        check(f"set {ws}: go_to_tag camera gap = camera range - {lens}", s.gap_mm == 1000 - lens, str(s.gap_mm))
        o = objects.gap_from(500, "tof", "sports ball"), objects.gap_from(500, "ground", "sports ball")
        check(f"set {ws}: object gaps: ToF 500 -> {500 - sb}, ground plane 500 -> 500 - 35 radius - {lens}",
              o == (500 - sb, 500 - 35 - lens), str(o))
        cl = obstacles.place({"tof_mm": 400, "bearing_deg": 0.0, "cols": (3, 4), "edge_readings": (400, 400)},
                             (0, 0, 0))
        check(f"set {ws}: an obstacle at ToF 400 straight ahead: dist {400 - sb}, home x 555 (the ToF face 155 + 400)",
              cl["dist_mm"] == 400 - sb and cl["ahead_mm"] == 400 - sb and cl["x_mm"] == 555, str(cl))
        b, gap = gohome.goal_of((0, 0, 0), (1170, 0))
        check(f"set {ws}: go_home goal gap to a tag 1000 from the lens: {1000 - lens}", round(gap) == 1000 - lens,
              f"{gap:.1f}")
        front = wheels.front_mm()
        check(f"set {ws}: go_home outline ends at the front tyres ({front:g})",
              gohome.body_dist(front + 10, 0) == 10 and gohome.body_dist(front - 10, 0) < 0)
        check(f"set {ws}: the home spot (docked, front tyres 75 from tag 10) is the rear axle at {75 + front:g}",
              worldmap.home_spot() == (75 + front, 0, 180), str(worldmap.home_spot()))
        pose = {"x": 0, "y": 0, "h": 0, "age_ms": 0, "src": "enc"}
        stub = type("Stub", (), {"lines": lambda self: [], "summary_lines": lambda self: []})()
        text = worldmap.world_state_text("r", 0, pose, {}, None, stub, [], stub)
        line = next(x for x in text.splitlines() if x.startswith("front"))
        check(f"set {ws}: world state's front line: the front tyres {front:g} ahead of the pose point",
              f"x={front:g} " in line and f"{front:g} mm ahead" in line, line)
    for ws, want in (("B", 125), ("C", 134)):
        d = dock_center(ws)
        check(f"set {ws}: go_to_tag's DOCK final for a 75 mm stand-off is UNTIL {want} (75 + the setback)",
              d is not None and d.action == "dock" and d.center_mm == want, str(d))
    on("A")


def approach_find():
    for ws, lens in (("B", 35), ("C", 42)):
        on(ws)
        front = wheels.front_mm()
        pt = approach.to_car((0, 0, 0), [(front + 300, 0)])[0]
        check(f"set {ws}: approach_object's car frame starts at the front tyres ({front:g} ahead of the axle)",
              pt == (300, 0), str(pt))
        check(f"set {ws}: approach_object's lens behind the tyres {lens}", approach.lens_behind_front_mm() == lens)
        cands = list(approach.candidates((0, 0, 0), (2000, 0), 1))
        r, sp, c, u, fr = cands[0]
        check(f"set {ws}: a stand-off candidate puts the front tyres {lens} mm ahead of the lens, toward the tag",
              abs(math.dist(c, fr) - lens) < 1e-6, f"{math.dist(c, fr):.1f}")
        raw, cap = findball.creep_targets((0, 0, 0), (1170, 0), 400)
        want = round(tofcal.raw_for(400 + 15))
        check(f"set {ws}: find_ball's ToF stop for a 400 mm detect range: raw for 415 (the lens 15 behind the ToF "
              "face, the chassis)", raw == min(findball.UNTIL_CENTER_MAX_MM, want) and cap == 600, f"{raw} {cap}")
    on("A")


def kin(wps, pose, true_ht, ctl_ws):
    """A kinematic car that really turns on true_ht, driven by follow_path with set ctl_ws's half-track."""
    on(ctl_ws)
    ctl = pathfollow.FollowPath(wps, pose, 0, vmax=275, swept=False)
    x, y, h = pose
    t, d = 0, None
    while t < 60000:
        d = ctl.step(t, (x, y, h))
        if d.action != "vel":
            break
        ds, dh = (d.vl + d.vr) / 2 * 0.1, math.degrees((d.vr - d.vl) / (2 * true_ht) * 0.1)
        mid = math.radians(h + dh / 2)
        x, y, h = x + ds * math.cos(mid), y + ds * math.sin(mid), (h + dh + 180) % 360 - 180
        t += 100
    end = math.dist(pathfollow.front_of((x, y, h)), wps[-1])
    on("A")
    return d, ctl, end


def follow():
    wps, pose = [[2750, 150], [2200, 250], [1400, -200], [850, -120]], (3205, 0, 180)    # test_demo2's S path
    ratio = {}
    for ws in ("B", "C"):
        on(ws)
        ctl = pathfollow.FollowPath(wps, pose, 0, vmax=275, swept=False)
        d = None
        for t in range(0, 3000, 100):           # a few ticks in: on the first bend
            d = ctl.step(t, pose)
        ratio[ws] = (d.vr - d.vl) / (d.vr + d.vl) / d.curv if d.curv else None
    check("follow_path wheel speeds: (vr - vl) / (vr + vl) = curvature x half-track while moving, 175 on set B, "
          "250 on set C (100 / its moving-turn factor 0.40)",
          ratio["B"] is not None and abs(ratio["B"] - 175) < 3 and abs(ratio["C"] - 250) < 5,
          f"B {ratio['B']}, C {ratio['C']}")
    dB, cB, eB = kin(wps, pose, 175, "B")
    check("set B unchanged: the S path on a car that turns at 175 arrives within 80 mm of the curve, front within "
          "50 mm of the end", dB.why == "arrived" and cB.max_xt <= 80 and eB <= 50,
          f"{dB.why}, max xtrack {cB.max_xt:.0f}, end {eB:.0f}")
    dC, cC, eC = kin(wps, pose, 250, "C")
    dW, cW, eW = kin(wps, pose, 250, "B")
    check("set C: the S path on a car that turns 0.40 of its pivot rate while moving (250), steered with set C's 250: "
          "arrives within 80 mm of the curve, front within 50 mm of the end",
          dC.why == "arrived" and cC.max_xt <= 80 and eC <= 50, f"{dC.why}, max xtrack {cC.max_xt:.0f}, end {eC:.0f}")
    check("set C on its own half-track tracks the curve as set B does on set B (max off the curve within 10 mm): "
          "the arc commanded is the arc driven", abs(cC.max_xt - cB.max_xt) <= 10,
          f"C {cC.max_xt:.0f}, B {cB.max_xt:.0f} mm")
    print(f"     (for information: set C steered with set B's 175 acts as 0.7 x the steering gain: max "
          f"{cW.max_xt:.0f} mm off the curve here, {dW.why}; the ideal model has no lag, the floor decides)")
    on("C")
    fx, fy = pathfollow.front_of((3000, 0, 180))
    check("set C: follow_path's waypoints are the front tyres, 212 ahead of the rear axle",
          abs(fx - 2788) < 1e-6 and abs(fy) < 1e-6, f"{fx:.1f} {fy:.1f}")
    on("A")


def switch():
    on("A")
    st = {"type": "ST", "wheels": "C"}
    check("wheels.note(ST wheels=C) switches the set", wheels.note(st) and wheels.active() == "C")
    nums = (wheels.tof_setback_mm(), wheels.front_mm(), wheels.half_track_mm(), worldmap.home_spot()[0],
            objects.gap_from(500, "tof", "cup"))
    check("...and every number with it, with no restart (59, 212, 100, home spot 287, ToF gap 441)",
          nums == (59, 212, 100, 287, 441), str(nums))
    ps = posefilter.PoseSetter()
    st = {"x": 0, "y": 0, "h": 0, "he": 0.0, "vl": -100, "vr": 100}
    rate_c = ps.now(st, 0)[2]
    wheels.note({"type": "HELLO", "wheels": "B"})
    rate_b = ps.now(st, 0)[2]
    check("robotd's pose setter extrapolates the encoder heading on the set's half-track (C turns 1.75 x B)",
          rate_b > 0 and abs(rate_c / rate_b - 1.75) < 0.01, f"C {rate_c:.3f}, B {rate_b:.3f} deg")
    check("wheels.note(HELLO wheels=B): set B's numbers back (50, 205, 175)",
          (wheels.tof_setback_mm(), wheels.front_mm(), wheels.half_track_mm()) == (50, 205, 175))
    on("A")


def outline():
    import robotd
    from sim import sim_world
    want = {"B": (238, 220, 33, 86.25, 159), "C": (260, 215, 48, 0, 117)}
    for ws, w in want.items():
        on(ws)
        got = (car.length_mm(), car.width_mm(), car.rear_mm(), car.pivot_ahead_mm(), robotd.turn_clear_mm())
        check(f"set {ws}: length, width, rear-most point, pivot centre, pivot clearance {w}", got == w, str(got))
    check("robotd.TURN_CLEAR_MM is the base set's 159 (docs and tests quote it)", robotd.TURN_CLEAR_MM == 159)
    for ws, w in {"B": (210, 190, 160, 110), "C": (207.5, 187.5, 157.5, 107.5)}.items():
        on(ws)
        got = (pathfollow.path_rule_mm(), pathfollow.clear_min_mm(), pathfollow.guard_mm(),
               gohome.load()["half_width_mm"])
        check(f"set {ws}: path rule (half width + 100), refusal (+ 80), guard (+ 50), go_home half-width {w}",
              got == w, str(got))
    check("pathfollow's constants stay set B's (210 rule, 190, 160)",
          (pathfollow.CAR_HALF_WIDTH_MM + 100, pathfollow.CLEAR_MIN_MM, pathfollow.GUARD_MM) == (210, 190, 160))
    on("B")
    pb = gohome.after_pivot((0, 0, 0), 90)
    on("C")
    pc = gohome.after_pivot((0, 0, 0), 90)
    check("after_pivot: set B's rear axle swings round (43 ahead), set C's stays put (it pivots about it)",
          math.hypot(pb[0], pb[1]) > 50 and math.hypot(pc[0], pc[1]) < 1e-9, f"B {pb}, C {pc}")
    check("go_home's lanes start 106 ahead of the rear axle on B, 20 on C",
          (on("B") and round(gohome.pivot_ahead_mm(), 2)) == 106.25 and (on("C") and gohome.pivot_ahead_mm()) == 20)
    on("C")
    xs = sorted(round(p[0]) for p in sim_world.car_corners((0, 0, 0)))
    ys = sorted(round(p[1], 1) for p in sim_world.car_corners((0, 0, 0)))
    check("the simulated car on set C: rear -48, front 212, 215 wide", xs == [-48, -48, 212, 212]
          and ys == [-107.5, -107.5, 107.5, 107.5], f"{xs} {ys}")
    on("A")


def backup():
    wheels.note_fw("C", t0x=9, slide=5.0, fw="2.4.6-cstop")   # HELLO on set C (run 20261205-090200-demo)
    ctl = gohome.GoHome(t0_latency_ms=150)
    on("B")
    thr_b = ctl.pivot_t0("creep")
    same = all(int(gohome.pivot_back_mm(thr_b, n)) == int(max(50, min(150, thr_b - n + 30))) for n in range(80, 260, 3))
    check(f"set B: a pivot back-up is the same as before (Tier 0 at creep {thr_b:.1f} - ToF + 30)", same)
    on("C")
    thr_c = max(ctl.pivot_t0("creep"), robotd_turn_clear())
    check("set C: a creep pivot needs the ToF at 222 (Tier 0 + 9 extra + slide), more than the 117 clearance",
          round(thr_c) == 222, f"{thr_c:.1f}")
    got = [int(gohome.pivot_back_mm(thr_c, n)) for n in (121, 148, 188)]
    check("set C: tonight's ToF 121 / 148 / 188 back up 139 / 112 / 72 (the old 130 / 103 / 63 + its 8 slide)",
          got == [139, 112, 72], str(got))
    wheels.note_fw("C", fw="2.4.7-cstart")
    got = [int(gohome.pivot_back_mm(thr_c, n)) for n in (121, 148, 188)]
    check("set C on fw 2.4.7 (the slide in forward stops only): back-ups 130 / 103 / 63, no slide term",
          got == [130, 103, 63] and wheels.back_slide_mm(130) == 0 and wheels.slide_mm(130) > 8, str(got))
    wheels.note({"type": "HELLO", "fw": "2.4.6-cstop", "wheels": "C", "t0x": 9, "slide": 5.0})
    check("a HELLO fw=2.4.6 brings the slide term back (8 at creep)", abs(wheels.back_slide_mm(130) - 8.45) < 0.01)
    mm = gohome.pivot_back_mm(thr_c, 125)
    check("set C from the dock at home (ToF 125): one back-up within the 150 cap clears the pivot with 30 to spare",
          mm <= gohome.BACK_CAP_MM and 125 + mm - wheels.slide_mm(130) >= thr_c + 30, f"{mm:.0f}")
    ps = posefilter.PoseSetter()
    st = {"x": 0, "y": 0, "h": 0, "he": 0.0, "vl": 100, "vr": 120}
    on("C")
    h_c = ps.now(st, 0)[2]
    on("B")
    h_b = ps.now(st, 0)[2]
    check("dead reckoning driving along (vl 100, vr 120): set C turns at its moving half-track 250, B at 175 as before",
          abs(h_b / h_c - 250 / 175) < 0.01, f"C {h_c:.4f}, B {h_b:.4f} deg")
    on("A")


class _StubD:
    """Just what robotd's _semantic_face and _find_turn use: a ToF that a back-up moves by `got` of what was commanded
    (2026-12-05 on set C: 99 of 130, 50 of 103, 34 of 63) and a pivot that always succeeds."""

    def __init__(self, tof, got):
        import threading
        self.tof, self.got, self.cmds, self.lines = tof, got, [], []
        self.stop = threading.Event()
        self.br = type("B", (), {"hello": (0, {"t0lat": 150})})()
        self.max_speed = 420

    def _beh_why(self, beh): return None
    def _pose_now(self): return (0.0, 0.0, 0.0)
    def _can_move(self, *a, **k): return None
    def _gh_look(self, ctl): return True
    def _tof(self): return {"l": self.tof, "c": self.tof, "r": self.tof, "age_ms": 0}
    def clog_line(self, name, event, **kw): self.lines.append((event, kw))
    def _gh_odo(self, fresh=True): return (0.0, 0.0, 0.0)
    def _gh_turn(self, beh, deg, preset): self.cmds.append(f"TURN {round(deg)}"); return 0, False, None

    def _beh_move(self, beh, body, timeout_s):
        self.cmds.append(body)
        if body.startswith("DRIVE -"):
            self.tof += int(body.split()[1][1:]) * self.got
        return None, None


def face_topup():
    import robotd
    from robot import navigation
    cfg = navigation.load()
    lm = {"x_mm": -2000.0, "y_mm": 0.0}         # behind the car: a 180 deg facing pivot
    for ws, tof, got, want in (("C", 148, 0.5, "two back-ups, then the pivot"),
                               ("C", 121, 0.76, "one back-up, then the pivot"),
                               ("C", 148, 0.1, "two back-ups, then pivot_blocked"),
                               ("B", 121, 1.0, "one back-up as before, then the pivot")):
        on(ws)
        d = _StubD(tof, got)
        beh = {"name": "go_to_landmark"}
        why = robotd.Robotd._semantic_face(d, beh, lm, cfg)
        backs = [c for c in d.cmds if c.startswith("DRIVE")]
        turned = any(c.startswith("TURN") for c in d.cmds)
        ok = {"two back-ups, then the pivot": len(backs) == 2 and turned and why is None,
              "one back-up, then the pivot": len(backs) == 1 and turned and why is None,
              "two back-ups, then pivot_blocked": len(backs) == 2 and not turned and why == "pivot_blocked",
              "one back-up as before, then the pivot": backs == ["DRIVE -113 creep"] and turned and why is None}[want]
        check(f"facing pivot on set {ws}, ToF {tof}, back-ups moving {got:.0%} of the command: {want}", ok,
              f"{d.cmds} why={why}")
    on("C")
    d = _StubD(148, 0.5)
    import unittest.mock as um
    with um.patch.object(robotd.navigation, "load", return_value={**cfg, "pivot_preset": "creep"}):
        why = robotd.Robotd._find_turn(d, {"name": "find_ball"}, 90)
    check("find_ball's pivot on set C: a short back-up gets one more, then the turn",
          why is None and sum(c.startswith("DRIVE") for c in d.cmds) == 2 and d.cmds[-1].startswith("TURN"),
          str(d.cmds))
    on("A")


def robotd_turn_clear():
    import robotd
    return robotd.turn_clear_mm()


def main():
    geometry()
    gaps()
    approach_find()
    follow()
    switch()
    outline()
    backup()
    face_topup()
    print("\nALL TESTS PASSED" if not failures else f"\n{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
