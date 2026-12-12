#!/usr/bin/env python3
"""Continuous go_home (2026-11-01 evening rework, robot/gohome.py, robotd _run_go_home): streamed VEL with the heading
held on the gyro, one pivot per change of direction, the side kept round each obstacle. Light: enough to catch code
errors and the behaviour the floor showed; the floor is the real test.

  unit         config (defaults, unknown key, open_preset med allowed, a bad preset refused); the speed profile
               (braking zone about 1 m at 420); memory (two boxes 0.55 m apart stay two obstacles; a zone that reads
               past a remembered point erases it); a clear corridor gives VEL straight on; the side kept refuses a
               lane round the other side; a pivot whose swept outline reaches a point is refused; no pivot straight
               back without driving; Tier 0's threshold at med
  pivot_exit   run 20261207-090000-demo (the dock exit pivot hit Tier 0): the Pi's pivot threshold against config.h's
               formula, the back-ups from 119 with a side column at 232 end at 267 or more, the far side's direction
  fake         the fake ESP32 with set B's turn factors (1.0 pivoting, 0.15 driving forward), robotd at --max-speed
               420, simulated tags, the simulated ToF with wide zones (zone_blur 0.7, as the floor saw) reading short
               as the real one does. Car 3.0 m out (front tyres), the home tag 280 mm up on the home box:
    open       nothing in the way: arrives, one continuous run (at most one pivot), no Tier 0
    one        a tissue box (230 x 120 x 100) 40 mm off the line at 1.3 m: arrives, at most 3 pivots, no back-up
    edge       run 20261102-090000-demo (325 to 330 s): the tissue box with its near edge 80 mm left of the car's line (30 mm inside its width;
               the floor run drifted that far toward it), a ToF whose zones read the background unless the box fills
               60% of them (zone_fill), as the floor
               showed: before the 2026-11-02 fix it counted the box at 0.4 m, braked from 420 and pivoted into
               Tier 0. Now: slowed to slow and the side chosen before 500 mm from the box, arrives, no Tier 0,
               never within 20 mm of it (it came within 9)
    two        tonight's two-box layout (run 20261101-090100-demo, 845 to 869 s: box L 240 mm left of the car's line
               at 0.55 m, box R about on the line 0.55 m further): the old code took 39 to 40 s with 4 back-ups
               (the same choice each time) and 10 to 11 pivots; now: arrives, no back-up, no side flipped
    gap        a low wall across the way at 1.4 m with a 300 mm gap on the line: arrives through the gap (never
               round the wall's ends), no Tier 0
    behind     the car facing away from home: pivots in steps until it sees the tag, then arrives
    dead       a ring of low boxes round the car: stops, why dead_end, no Tier 0, never touched a box
    couch      run 20261122-090000-demo: home behind, a couch face 0.6 m ahead of the front tyres: looks round (at
               least 120 deg), sees home, arrives
    couch_close  as the floor had it: the couch 0.2 m ahead and an armchair 150 mm off the right side. The old code
               ended dead_end in 1 s with no pivot and no back-up; now it looks round and arrives (in place from 2026-12-07:
               the couch at 250 clears a creep pivot's 209; the old back-up came from the fake's upper rows)
    dockfix    2026-11-21: the open case with nothing anchored (3.0 m out, past the still anchor's 2000 mm): the dock
               anchors the pose at the docked spot (src home_spot, why dock) within 60 mm and 5 deg of the truth, so
               semantic navigation (which needs src other than none) can start from it
    watchdog   EVT 0 WATCHDOG then the ESP32's own HELLO mode=IDLE keeps the anchor (pose_kept why=watchdog_idle,
               not pose_unanchored why=esp32_reset); an unasked HELLO alone (a reset) still unanchors

Run: ROBOT_SPEAKER_VOLUME=20 python3 pi/test_go_home.py [unit|pivot_exit|open|one|edge|two|gap|behind|dead|couch|couch_close|dockfix|watchdog]
     GO_HOME_LOGS=<folder> keeps each case's controller.log and bridge.log there.
"""

import json
import math
import os
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
from robot import gohome  # noqa: E402
from robot import wheels  # noqa: E402
from sim.sim_car import home_scene  # noqa: E402
from sim.sim_world import Box, WorldScene, min_gap  # noqa: E402
from test_go_to_tag import Rig, front_gap  # noqa: E402

failures = []
START = (3205, 0, 180)                      # front tyres at the 3.0 m mark, facing the tag (home frame, rear axle)
TURN_B = (1.0, 0.15)
TISSUE = {"width": 230, "depth": 120, "height": 100}
ZONE_BLUR = 0.7
ZONE_FILL = {"edge": 0.6}                   # cases whose ToF zones miss a box that fills only a sliver of them
TIMES = {}


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def grid_with(cols_mm, rows=range(3, 7)):
    """An 8x8 grid: the rows read cols_mm[c] (None: far), the rest far."""
    g = [4000] * 64
    for r in rows:
        for c, v in enumerate(cols_mm):
            if v is not None:
                g[r * 8 + c] = v
    return g


def test_unit(tmp):
    cfg = gohome.load(Path(tmp) / "none.yaml")
    check("unit config: a missing file gives the defaults", cfg == gohome.DEFAULTS)
    bad = Path(tmp) / "bad.yaml"
    bad.write_text("lookahed_mm: 500\n")
    try:
        gohome.load(bad)
        check("unit config: an unknown key is refused", False)
    except ValueError:
        check("unit config: an unknown key is refused", True)
    bad.write_text("open_preset: warp\n")
    try:
        gohome.load(bad)
        check("unit config: open_preset warp is refused", False)
    except ValueError:
        check("unit config: open_preset warp is refused", True)
    bad.write_text("open_preset: fast\n")
    check("unit config: open_preset fast is allowed", gohome.load(bad)["open_preset"] == "fast")
    check("unit config: the shipped go_home.yaml loads", isinstance(gohome.load(), dict))

    g = gohome.GoHome(dict(cfg), vmax=420)
    bz = g.brake_zone(420)
    check("unit profile: braking zone at 420 mm/s about 1 m (900 to 1000)", 900 <= bz <= 1000, f"{bz:.0f}")
    check("unit profile: full speed with 2 m clear, slow at the slow zone, creep at the creep zone",
          g.profile(2000) == 420 and abs(g.profile(500) - 275) < 1 and g.profile(250) == 130,
          f"{g.profile(2000):.0f} {g.profile(500):.0f} {g.profile(250):.0f}")
    g5 = gohome.GoHome(dict(cfg), vmax=275)
    check("unit profile: --max-speed 275 caps med at 275", g5.vopen == 275)
    check("unit tier0: med threshold 231 (docs/protocol.md)", round(gohome.tier0_mm(420)) == 231)
    check("unit tier0: fw 2.4.2 (HELLO t0lat=340): creep 199, slow 256, med 311",
          [round(gohome.tier0_mm(v, 340)) for v in (130, 275, 420)] == [199, 256, 311],
          str([round(gohome.tier0_mm(v, 340)) for v in (130, 275, 420)]))

    # memory: two boxes 0.55 m apart stay two obstacles
    m = gohome.Memory(dict(cfg))
    for x, y in ((1000.0, 200.0), (1550.0, -150.0)):
        for i in range(5):
            m.cells[(int((x + 25 * i) // 30), int(y // 30))] = [x + 25 * i, y, 100.0, 0.0, False]
    m._group()
    check("unit memory: two boxes 0.55 m apart are two obstacles", m.obstacles() == 2, str(m.obstacles()))
    # carving: a remembered point straight ahead, then a grid that reads well past it
    pose = (0.0, 0.0, 0.0)
    m = gohome.Memory(dict(cfg))
    ox = gohome.TOF_AHEAD_MM
    m.cells[(1, 0)] = [ox + 700.0, 10.0, 100.0, 0.0, False]
    m.observe(grid_with([None] * 2 + [2000] * 4 + [None] * 2, rows=range(0, 7)), pose, 0.0, pair=False)
    check("unit memory: a zone that reads 1.3 m past a remembered point erases it", (1, 0) not in m.cells)

    # open corridor: VEL straight on, speeding up
    tag = (3000.0, 0.0)
    g = gohome.GoHome(dict(cfg), vmax=420)
    d = g.step(0.0, pose, grid_with([None] * 8), None, tag, True, 2800.0, standing=True)
    check("unit open: VEL straight on, both wheels the same", d.kind == "vel" and d.vl == d.vr and d.vl > 0, str(d))
    # the side kept: committed to the left of obstacle 7, a lane passing it on its left side (it on our left) refused
    g = gohome.GoHome(dict(cfg), vmax=420)
    g.commit = {"id": 7, "side": "left"}
    pts = [(900.0, 60.0, 7, False)]                 # ahead and a little left
    check("unit commit: going round on the left, a lane to its right (it on the car's left) is refused",
          g.wrong_side(pose, -15, pts) and not g.wrong_side(pose, 15, pts))
    pts2 = pts + [(900.0, -200.0, 7, False)]        # the same obstacle on both sides: a gap in it
    check("unit commit: a lane through a gap in the obstacle (points on both sides) is allowed",
          not g.wrong_side(pose, 0, pts2))
    # sweep: a point beside the front corner blocks a pivot toward it, not one far away
    near = [(180.0, -150.0, 1, False)]
    check("unit sweep: a point 40 mm beside the right front corner blocks a right pivot",
          g.sweep_block(pose, -30, near, "creep") is not None)
    check("unit sweep: a point 1.5 m away does not", g.sweep_block(pose, -30, [(1500.0, -150.0, 1, False)],
                                                                  "creep") is None)
    # turning while moving: off by default; on, a 15 deg change while driving is steered, not pivoted
    check("unit moving turns: off by default (go_home.yaml)", gohome.load()["moving_turns"] is False)
    gm = gohome.GoHome(dict(cfg, moving_turns=True, moving_turn_factor=1.0), vmax=420)
    d = gm._vel(300.0, 15.0, {})
    check("unit moving turns: on, a 15 deg change while moving is a steered VEL (right wheel faster)",
          d.kind == "vel" and d.vr > d.vl and d.log.get("moving_turn") == 1, str(d))
    bad.write_text("moving_turns: 1\n")
    try:
        gohome.load(bad)
        check("unit config: moving_turns must be true or false", False)
    except ValueError:
        check("unit config: moving_turns must be true or false", True)
    g.last_pivot, g.odo = (12.0, 0.0), 50.0
    check("unit flip: no pivot straight back (-12) with 50 mm driven since a +12 pivot", g._flip(-12))
    g.odo = 400.0
    check("unit flip: allowed again after 400 mm", not g._flip(-12))

def _fw_config():
    """The firmware's Tier 0 constants from config.h, read here so the Pi's mirror is checked against the source."""
    import re
    src = (HERE.parent / "firmware" / "robot_v21" / "config.h").read_text()

    def num(name):
        return float(re.search(rf"#define {name}\s+([0-9.]+)f?", src).group(1))

    def arr(name):
        return [float(x) for x in re.search(rf"{name}\[\]\s*=\s*{{([^}}]*)}}", src).group(1).split(",")]
    return {"hard": num("HARD_STOP_MM"), "extra_c": num("WHEEL_T0_EXTRA_C_MM"), "slide_c": num("WHEEL_SLIDE_C_MM"),
            "lat": num("TIER0_LATENCY_MS"), "fast": num("SPEED_FAST_MM_S"), "corr": num("DRIVE_TRACK_MAX_FRAC"),
            "creep": num("SPEED_CREEP_MM_S"), "cv": arr("COAST_MM_S"), "cm": arr("COAST_MM")}


def _fw_tier0_c(fw, v):
    """motors.cpp tier0ScaledMm on set C, written out from config.h: hard + extra + coast(v) + slide(v) + v x latency."""
    v = min(v, fw["fast"])
    xs, ys = fw["cv"], fw["cm"]
    if v <= xs[0]:
        coast = ys[0]
    else:
        coast = ys[-1]
        for i in range(1, len(xs)):
            if v <= xs[i]:
                coast = ys[i - 1] + (v - xs[i - 1]) / (xs[i] - xs[i - 1]) * (ys[i] - ys[i - 1])
                break
    return round(fw["hard"] + fw["extra_c"] + coast + fw["slide_c"] * (v / 100) ** 2 + v * fw["lat"] / 1000)


def test_pivot_exit(tmp):
    """Run 20261207-090000-demo: go_to_landmark from the dock (ToF 119) backed up 132 for a creep pivot threshold of
    222 (tier0_mm at the commanded 130 + 30), and the TURN fired Tier 0 at t0=237 (the measured forward wheel near
    248 mm/s) on a side column at 232. The Pi's pivot threshold now mirrors the firmware's for a TURN (the measured
    wheel's start overshoot, wheels.yaml pivot_overshoot_mm_s) + 30, judged on all 8 columns."""
    fw = _fw_config()
    try:
        wheels.set_active("C")
        wheels.note_fw("C", t0x=9, slide=5.0, fw="2.4.8-pinfix")
        cfg = gohome.load(Path(tmp) / "none.yaml")
        # the firmware formula, both sides
        for v in (130, 156, 248, 250, 420, 600):
            check(f"pivot_exit mirror: tier0_mm({v}) on set C = config.h's formula", round(gohome.tier0_mm(v, fw["lat"]))
                  == _fw_tier0_c(fw, v), f"{gohome.tier0_mm(v, fw['lat']):.1f} vs {_fw_tier0_c(fw, v)}")
        check("pivot_exit mirror: the run's t0=237 is the firmware's formula at the measured 248 mm/s",
              _fw_tier0_c(fw, 248) == 237, str(_fw_tier0_c(fw, 248)))
        t0 = gohome.pivot_tier0_mm("creep", fw["lat"])
        want = _fw_tier0_c(fw, max(fw["creep"] * (1 + fw["corr"]), fw["creep"] + wheels.pivot_overshoot_mm_s()))
        check("pivot_exit mirror: a creep TURN's threshold is the firmware's at creep + the set's overshoot",
              round(t0) == want and t0 >= 237, f"{t0:.1f} (firmware {want})")
        g = gohome.GoHome(dict(cfg), vmax=420, t0_latency_ms=int(fw["lat"]))
        thr = g.pivot_t0("creep")
        check("pivot_exit: the pivot back-up target is t0 + 30 = at least 267", thr >= 267 and
              thr == t0 + cfg["spin_tof_margin_mm"], f"{thr:.1f}")
        # the run: docked at 119, then a side column 19 under the centre once backed up (251 -> 232 in the run)
        center, backs, mins = 119, 0, []
        side = lambda c: c if c < 200 else c - 19                     # noqa: E731  docked, the face fills every column
        while min(center, side(center)) < thr and backs < gohome.PRE_BACKS_MAX:
            mm = gohome.pivot_back_mm(thr, min(center, side(center)))
            check(f"pivot_exit: back-up {backs + 1} within the ESP32's cap", gohome.BACK_MIN_MM <= mm
                  <= gohome.BACK_CAP_MM, str(mm))
            center += mm
            backs += 1
            mins.append(min(center, side(center)))
        check("pivot_exit: from 119 with the side column, the back-ups end with all 8 columns at least 267",
              mins and mins[-1] >= 267 and mins[-1] >= thr, f"{backs} back-ups, mins {mins}")
        check("pivot_exit: the old threshold (222) would have pivoted at 251 with the side column at 232 under t0 237",
              round(gohome.tier0_mm(130, fw["lat"]) + cfg["spin_tof_margin_mm"]) == 222 and 232 < 237)
        # go_home's own pivot: the ToF's nearest zone over all 8 columns (232) under the threshold: back up first
        g.tof_min, g.standing = 232, True
        d = g._pivot(-129, "test", (0.0, 0.0, 0.0), [], {})
        check("pivot_exit go_home: a pivot with a side column at 232 backs up first, enough for 267",
              d is not None and d.kind == "back" and 232 + d.mm >= 267, str(d))
        # the side: leaving a dock, toward the side whose columns read farther, when the long way is within the plan
        near = {"l": 119, "c": 119, "r": 119}
        after = {"l": 269, "c": 269, "r": 232}
        check("pivot_exit side: right reads 232, left 269, docked at 119: TURN -129 becomes +231",
              gohome.near_pivot_deg(-129, after, cfg, near_tof=near) == 231)
        check("pivot_exit side: a left pivot stays left", gohome.near_pivot_deg(129, after, cfg, near_tof=near) == 129)
        check("pivot_exit side: away from the dock (ToF 600) the plan's direction stays",
              gohome.near_pivot_deg(-129, {"l": 700, "c": 650, "r": 600}, cfg) == -129)
        check("pivot_exit side: sides within near_pivot_side_mm: no preference",
              gohome.near_pivot_deg(-129, {"l": 255, "c": 257, "r": 247}, cfg, near_tof=near) == -129)
        check("pivot_exit side: -90 stays (the long way, 270, costs 180 more)",
              gohome.near_pivot_deg(-90, after, cfg, near_tof=near) == -90)
        check("pivot_exit side: far_side left +1, right -1, none 0",
              (gohome.far_side(after, cfg, near), gohome.far_side({"l": 232, "c": 269, "r": 269}, cfg, near),
               gohome.far_side({"l": 900, "c": 900, "r": 800}, cfg)) == (1, -1, 0))
    finally:
        wheels.set_active(wheels.BASE_SET)


def scene(case):
    """(start pose, boxes) for a fake case."""
    start = list(START)
    if case == "one":
        return start, [Box(1900, 40, name="box1", **TISSUE)]
    if case == "edge":                      # the car faces -x: its left is -y; near edge 80 mm left of the line
        return start, [Box(1500, -110 - TISSUE["width"] / 2, name="box1", **TISSUE)]
    if case == "two":
        start[1:] = [-60.0, 174.0]
        return start, [Box(2600, -300, name="boxL", **TISSUE), Box(2050, -40, name="boxR", **TISSUE)]
    if case == "gap":
        boxes = []
        for k in range(8):
            y = 150 + 60 + 120 * k
            boxes += [Box(1800, y, width=120, depth=90, height=150, name=f"wl{k}"),
                      Box(1800, -y, width=120, depth=90, height=150, name=f"wr{k}")]
        return start, boxes
    if case == "behind":
        start[2] = 0.0
        return start, []
    if case in ("couch", "couch_close"):
        # run 20261122-090000-demo: go_home from the couch viewpoint facing away from home. couch: the couch face
        # 0.6 m ahead of the front tyres; couch_close: as the floor had it, 0.2 m ahead (ToF raw 198 to 285), with
        # an armchair 150 mm off the car's right side
        start[2] = 0.0
        face = START[0] + wheels.front_mm() + (600 if case == "couch" else 200)
        boxes = [Box(face + 450, 0, width=2000, depth=900, height=420, name="couch")]
        if case == "couch_close":
            boxes.append(Box(START[0] + 100, -110 - 150 - 400, width=800, depth=800, height=420, name="armchair"))
        return start, boxes
    if case == "dead":
        cx, cy = START[0] - gohome.PIVOT_AHEAD_MM, START[1]
        return start, [Box(cx + 520 * math.cos(math.radians(a)), cy + 520 * math.sin(math.radians(a)), width=200,
                           depth=60, height=110, heading=a, name=f"ring{a}") for a in range(0, 360, 20)]
    return start, []


def run_case(tmp, case, after=None):
    """after(rig, out): more checks before the rig closes."""
    start, boxes = scene(case)
    hb, home_pose = home_scene(tag_height=280.0)
    yaml_path = Path(tmp) / "tags.yaml"
    yaml_path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    rig = Rig(tmp, start, tags={10: home_pose}, tags_yaml=yaml_path, scene=WorldScene(turn=TURN_B),
              boxes=hb + boxes, args=("--max-speed", "420"))
    rig.world.zone_blur, rig.world.reads_short = ZONE_BLUR, True
    rig.world.zone_fill = ZONE_FILL.get(case, 0.0)
    closest, path, stop = [math.inf, None], [], [False]

    def watch():
        while not stop[0]:
            pose = tuple(rig.world.truth.follow())
            path.append(pose)
            if boxes:
                g, name = min_gap(pose, boxes)
                if g < closest[0]:
                    closest[0], closest[1] = g, name
            time.sleep(0.04)
    th = threading.Thread(target=watch, daemon=True)
    try:
        time.sleep(2.0)
        th.start()
        rig.c.timeout_s = 400
        t = time.monotonic()
        r = rig.call("go_home")
        wall = time.monotonic() - t
        stop[0] = True
        truth = rig.world.truth.follow()
        bridge = (rig.d.run_dir / "bridge.log").read_text()
        clog = (rig.d.run_dir / "controller.log").read_text()
        res = r.get("result", {})
        out = {"r": r, "res": res, "s": round(wall, 1), "end_gap": front_gap(truth), "closest": closest[0],
               "closest_box": closest[1], "tier0": bridge.count(" TIER0 "), "turns": bridge.count(" TURN "),
               "backs": bridge.count(" DRIVE -"), "route": res.get("route", {}), "path": path, "clog": clog,
               "bridge": bridge}
        print(f"--- {case}: {json.dumps({k: out[k] for k in ('s', 'turns', 'backs', 'tier0', 'route')})} "
              f"why {res.get('why') or r.get('error')} end gap {out['end_gap']:.0f} closest "
              f"{closest[0]:.0f} ({closest[1]})")
        if res.get("why") not in ("arrived", "dead_end"):
            print("\n".join(ln for ln in clog.splitlines() if "event=config" not in ln)[-6000:])
        TIMES[case] = out["s"]
        if os.environ.get("GO_HOME_LOGS"):           # keep the logs: GO_HOME_LOGS=<folder>
            d = Path(os.environ["GO_HOME_LOGS"])
            d.mkdir(parents=True, exist_ok=True)
            (d / f"{case}_controller.log").write_text(clog)
            (d / f"{case}_bridge.log").write_text(bridge)
        if after is not None:
            after(rig, out)
        return out
    finally:
        stop[0] = True
        rig.close()


def arrived(o, lo=40, hi=100):
    return o["r"].get("ok") and o["res"].get("arrived") and lo <= o["end_gap"] <= hi


def test_open(tmp):
    o = run_case(tmp, "open")
    check("open: arrives, one continuous run (at most one pivot), no Tier 0, no back-up",
          arrived(o) and o["turns"] <= 1 and o["tier0"] == 0 and o["backs"] == 0,
          f"{o['res'].get('why')} {o['s']} s, end gap {o['end_gap']:.0f}, turns {o['turns']}")
    check("open: reaches the open speed (med 420 at --max-speed 420)", o["route"].get("max_v", 0) >= 400,
          str(o["route"].get("max_v")))


def test_one(tmp):
    o = run_case(tmp, "one")
    check("one box: arrives, at most 3 pivots, no back-up, no Tier 0",
          arrived(o) and o["turns"] <= 3 and o["backs"] == 0 and o["tier0"] == 0,
          f"{o['res'].get('why')} {o['s']} s, turns {o['turns']}, closest {o['closest']:.0f}")


def early(o, boxes, within=500):
    """(the lowest speed measured after the car reached 400 mm/s and before it first came within `within` mm of a
    box, whether the side was chosen before then, the gap when it was chosen). From the bridge log's ST lines and the
    controller log (the same clock). Passing a box at speed on a clear lane is fine: the point is that the car
    slowed and decided before it got near."""
    t_in, v_low, fast = None, None, False
    for ln in o["bridge"].splitlines():
        p = ln.split()
        if len(p) > 3 and p[1] == "RX" and p[2] == "ST" and " x=" in ln:
            kv = dict(x.split("=", 1) for x in p[3:] if "=" in x)
            pose = (float(kv["x"]), float(kv["y"]), float(kv["h"]))
            v = (float(kv["vl"]) + float(kv["vr"])) / 2
            if min_gap(pose, boxes)[0] <= within:
                t_in = int(p[0])
                break
            fast = fast or v >= 400
            if fast:
                v_low = v if v_low is None else min(v_low, v)
    t_side, gap_side = None, None
    for ln in o["clog"].splitlines():
        if "commit=" in ln and "pose=" in ln:
            t_side = int(ln.split()[0])
            m = [x for x in ln.split() if x.startswith("pose=")][0]
            gap_side = min_gap(tuple(float(v) for v in m[5:].split(",")), boxes)[0]
            break
    return v_low, t_side is not None and (t_in is None or t_side <= t_in), gap_side


def test_edge(tmp):
    o = run_case(tmp, "edge")
    v_in, side_ok, gap_side = early(o, scene("edge")[1])
    check("box at the corridor edge at 420: arrives, no Tier 0, never within 20 mm of the box",
          arrived(o) and o["tier0"] == 0 and o["closest"] >= 20,
          f"{o['res'].get('why') or o['r'].get('error')} {o['s']} s, Tier 0 {o['tier0']}, turns {o['turns']}, "
          f"backs {o['backs']}, closest {o['closest']:.0f}")
    check("box at the corridor edge: slowed from med to slow (275) or under and chose its side before 500 mm",
          v_in is not None and v_in <= 300 and side_ok,
          f"lowest speed before 500 mm {v_in}, side chosen at {gap_side if gap_side is None else round(gap_side)} mm")


def sides_said(clog):
    """{obstacle: set of sides spoken} from the avoid events."""
    out = {}
    for ln in clog.splitlines():
        if "event=say key=avoid_" in ln:
            oid = ln.split("key=avoid_")[1].split()[0]
            out.setdefault(oid, set()).add("left" if "my_left" in ln else "right")
    return out


def test_two(tmp):
    o = run_case(tmp, "two")
    flips = [k for k, v in sides_said(o["clog"]).items() if len(v) > 1]
    check("two boxes (tonight's layout): arrives, no back-up, no side flipped, no Tier 0",
          arrived(o) and o["backs"] == 0 and not flips and o["tier0"] == 0,
          f"{o['res'].get('why')} {o['s']} s, turns {o['turns']}, backs {o['backs']}, flips {flips}, "
          f"closest {o['closest']:.0f}")


def test_gap(tmp):
    o = run_case(tmp, "gap")
    through = any(abs(p[1]) < 150 and 1750 < p[0] < 1850 for p in o["path"])
    ends = [p for p in o["path"] if abs(p[1]) > 1000]
    check("300 mm gap: arrives through the gap, never round the wall's ends, no Tier 0",
          arrived(o) and through and not ends and o["tier0"] == 0,
          f"{o['res'].get('why')} {o['s']} s, through {through}, turns {o['turns']}, closest {o['closest']:.0f} "
          f"({o['closest_box']})")


def test_behind(tmp):
    o = run_case(tmp, "behind")
    check("home out of view: pivots in steps until it sees the tag, then arrives",
          arrived(o) and o["route"].get("find_deg", 0) >= 90 and "event=found" in o["clog"],
          f"{o['res'].get('why') or o['r'].get('error')} {o['s']} s, found after {o['route'].get('find_deg')} deg")


def test_dead(tmp):
    o = run_case(tmp, "dead")
    check("dead end: stops, why dead_end, no Tier 0, never touched a box",
          o["r"].get("ok") and o["res"].get("why") == "dead_end" and o["tier0"] == 0 and o["closest"] > 0,
          f"{o['res'].get('why')} {o['s']} s, closest {o['closest']:.0f}, route {o['route']}")


def test_couch(tmp, case="couch"):
    o = run_case(tmp, case)
    check(f"{case}: from the couch viewpoint it backs up if it must, looks round, sees home and arrives (no dead_end)",
          arrived(o) and o["tier0"] == 0 and o["closest"] > 0 and o["route"].get("find_deg", 0) >= 120,
          f"{o['res'].get('why') or o['r'].get('error')} {o['s']} s, backs {o['backs']}, find_deg "
          f"{o['route'].get('find_deg')}, closest {o['closest']:.0f} ({o['closest_box']})")
    return o


def test_couch_close(tmp):
    o = test_couch(tmp, "couch_close")
    # the floor's dead_end had no move at all. Until 2026-12-07 this asked for a back-up first; that back-up came only
    # from the fake's upper ToF rows reading the horizontal range (remembered couch points about 60 mm too near). With
    # the fake fixed it looks round in place: the couch at 250 against a creep pivot's 209 on set A
    check("couch_close: looks round, no Tier 0, nothing closer than spin_margin_mm (20)",
          o["tier0"] == 0 and o["closest"] >= gohome.DEFAULTS["spin_margin_mm"],
          f"backs {o['backs']}, closest {o['closest']:.0f} ({o['closest_box']})")


def test_dockfix(tmp):
    seen = {}

    def after(rig, out):
        seen["before"] = out["clog"]
        seen["status"] = rig.call("status").get("result", {})
        seen["truth"] = tuple(rig.world.truth.follow())
        seen["log"] = (rig.d.run_dir / "robotd.log").read_text()
    o = run_case(tmp, "dockfix", after)
    pose, truth = seen["status"].get("pose") or {}, seen["truth"]
    err = math.hypot(pose.get("x", 1e9) - truth[0], pose.get("y", 1e9) - truth[1])
    dh = abs((pose.get("h", 1e9) - truth[2] + 180) % 360 - 180)
    check("dockfix: docked from 3.0 m with nothing anchored", arrived(o) and "why=stationary_anchor" not in seen["log"],
          f"{o['res'].get('why')} end gap {o['end_gap']:.0f}")
    check("dockfix: the dock anchors the pose (src home_spot, pose_reset why=dock, the result's pose_fix)",
          pose.get("src") == "home_spot" and "why=dock" in seen["log"] and o["res"].get("pose_fix"),
          f"status pose {pose}, pose_fix {o['res'].get('pose_fix')}")
    check("dockfix: the dock fix within 60 mm and 5 deg of the truth", err <= 60 and dh <= 5,
          f"pose {pose.get('x')},{pose.get('y')},{pose.get('h')} truth {truth[0]:.0f},{truth[1]:.0f},{truth[2]:.1f}: "
          f"{err:.0f} mm, {dh:.1f} deg")


def test_watchdog(tmp):
    hb, home_pose = home_scene(tag_height=280.0)
    yaml_path = Path(tmp) / "tags.yaml"
    yaml_path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
    rig = Rig(tmp, START, tags={10: home_pose}, tags_yaml=yaml_path, boxes=hb)
    try:
        rig.anchor()
        d = rig.d
        t = d.clock.ms()
        d.on_line(t, "EVT 0 WATCHDOG ms=5000", {"type": "EVT", "seq": 0, "kind": "WATCHDOG", "ms": 5000})
        d.on_line(t + 2, "HELLO proto=1 mode=IDLE", {"type": "HELLO", "mode": "IDLE"})
        log = (d.run_dir / "robotd.log").read_text()
        check("watchdog: its own IDLE keeps the anchor (pose_kept why=watchdog_idle, no pose_unanchored)",
              d.pose_src == "tag0" and d.posefilter.heading_anchored and "pose_kept why=watchdog_idle" in log
              and "pose_unanchored" not in log and "latched why=watchdog" in log, f"src {d.pose_src}")
        d.on_line(t + 5000, "HELLO proto=1 mode=IDLE", {"type": "HELLO", "mode": "IDLE"})
        log = (d.run_dir / "robotd.log").read_text()
        check("watchdog: an unasked HELLO later (a reset) unanchors, why esp32_reset",
              d.pose_src == "none" and not d.posefilter.heading_anchored
              and "pose_unanchored why=esp32_reset" in log, f"src {d.pose_src}")
    finally:
        rig.close()


def main(argv=None):
    tests = (("unit", test_unit), ("pivot_exit", test_pivot_exit), ("open", test_open), ("one", test_one), ("edge", test_edge),
             ("two", test_two), ("gap", test_gap),
             ("behind", test_behind), ("dead", test_dead),
             ("couch", test_couch), ("couch_close", test_couch_close), ("dockfix", test_dockfix), ("watchdog", test_watchdog))
    which = (argv if argv is not None else sys.argv[1:]) or [n for n, _ in tests]
    for name, fn in tests:
        if name in which:
            with tempfile.TemporaryDirectory() as tmp:
                fn(tmp)
    if TIMES:
        print("times (s): " + ", ".join(f"{k} {v}" for k, v in TIMES.items()))
    print("\nALL TESTS PASSED" if not failures else f"\n{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
