#!/usr/bin/env python3
"""Tests for the go_to_tag behavior (demo slice of stage 09): robot/gototag.py, robotd's vision loop and behavior
runner, and the MCP goal tools. No hardware, no camera.

unit (synthetic sightings, a kinematic car, no I/O)
  straight      tag ahead, stand-off 400: VEL only, fast on open floor, creep at the end, stops within 30 mm
  pivot         tag 35 degrees off: pivots first, then drives, arrives
  dock          stand-off 75: VEL to the 300 mm handoff at creep, then one DOCK final with the right UNTIL numbers
  tof           a box face the ToF sees: the cross-check takes the shorter agreeing reading
  lost          tag hidden far away: creep, then STOP tag_lost after 1 s; hidden near the end, aligned: blind finish
  edges         already there, too close, overall timeout, stand-in tags from tags.yaml in_use (test: 10, no doorway)
fake (robotd against the fake ESP32, tags simulated from the fake's pose, control socket)
  home          go_to_tag tag 0 at 75 (go_home before 2026-11-01): VEL stream (no DRIVE or TURN, never stop and go), DOCK ON + UNTIL, front 75 mm from the tag
  box           test tags in use (id 10 plays home), tag on a box face, the camera 10% long: the ToF puts it right
  vel           go_to_tag 400 mm from 35 degrees off: pivot, drive, VEL only
  tier0         something appears ahead: Tier 0, why tier0, no VEL after the TIER0 EVT
  stop          a stop op from another client: why stopped, no VEL after the STOP
  lost          the tag disappears far away: why tag_lost about 1 s later
  refused       no tag in view, vision off, unknown or non-tag landmark, bad stand-off: clear errors, no motion
standoff (the fake, as above)
  a 75 mm stand-off ends 75 mm from the front-most point, on the camera-then-encoders path and on the ToF path
mcp (needs the robot venv: the MCP server over stdio, as Claude Code starts it)
  go_to_landmark L1, go_home with a stop arriving while it runs, go_home to the end
replay
  pi/tools/replay_go_to_tag.py on a record.py-style folder of rendered frames (test tag 10 coming from 2 m to
  0.4 m through the real lens model): reads the tag, slows with the gap, hands over to the DOCK final

Run: ~/venvs/robot/bin/python pi/test_go_to_tag.py   (about 2.5 minutes; python3 skips the mcp part)
     --only unit|fake|standoff|mcp|replay
"""

import argparse
import asyncio
import json
import math
import re
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import robotd  # noqa: E402
from robot import gototag as g  # noqa: E402
from robot import wheels  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.tags import stand_ins  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402
from sim.fake_esp32 import FakeEsp32, Scene  # noqa: E402
from sim.sim_tags import SimTagSource  # noqa: E402
from sim.sim_world import Truth, World, WorldScene  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


# ---------------- unit ----------------
def drive_sim(start, standoff, tag=(0, 0, 0), hide=None, tof_surface=False, t_limit=70000, near=g.NEAR_MM,
              vmax=g.VMAX_MM_S):
    """A kinematic car following the controller at 10 Hz. Returns (decisions, final pose, controller)."""
    x, y, h = start
    ctl = g.GoToTag(0, standoff, 0, vmax=vmax)
    last, out, t = None, [], 0
    while t < t_limit:
        v = g.sim_view((x, y, h), tag, near_mm=near)
        if v is not None and not (hide and hide(t, (x, y, h))):
            last = g.Sighting(t, 0, v["dist_mm"], v["bearing_deg"], v["perp_mm"])
        tof = None
        if tof_surface:                         # a box face in the tag's plane, x = 0
            fx = x + (wheels.front_mm() - wheels.tof_setback_mm()) * math.cos(math.radians(h))
            tof = {"c": int(fx / max(0.2, -math.cos(math.radians(h)))), "age_ms": 30}
        d = ctl.step(t, last, tof)
        out.append((t, d))
        if d.action != "vel":
            return out, (x, y, h), ctl
        dt = 0.1
        ds, dh = (d.vl + d.vr) / 2 * dt, math.degrees((d.vr - d.vl) / (2 * wheels.half_track_mm()) * dt)
        mid = math.radians(h + dh / 2)
        x, y, h = x + ds * math.cos(mid), y + ds * math.sin(mid), (h + dh + 180) % 360 - 180
        t += 100
    return out, (x, y, h), ctl


def front_gap(pose, tag_x=0):
    return pose[0] + wheels.front_mm() * math.cos(math.radians(pose[2])) - tag_x


def test_unit():
    out, pose, ctl = drive_sim((2500, 0, 180), 400)
    last = out[-1][1]
    speeds = [(d.vl + d.vr) / 2 for _, d in out if d.action == "vel"]
    gaps = [d.gap_mm for _, d in out if d.action == "vel"]
    tail = [s for s, gp in zip(speeds, gaps) if gp - 400 <= 400]
    check("unit straight: arrives, VEL only, within 30 mm of 400", last.action == "stop" and last.why == "arrived"
          and all(d.action == "vel" for _, d in out[:-1]) and abs(front_gap(pose) - 400) <= 30,
          f"{last.why}, front gap {front_gap(pose):.0f}")
    check("unit straight: fast on open floor (over 450 mm/s), creep at the end, never under creep while moving",
          max(speeds) > 450 and speeds[-1] == g.CREEP_MM_S and min(speeds) >= g.CREEP_MM_S,
          f"max {max(speeds):.0f}, last {speeds[-1]:.0f}, min {min(speeds):.0f}")
    check("unit straight: over the last 40 cm the speed only comes down",
          all(b <= a + 1 for a, b in zip(tail, tail[1:])) and len(tail) > 3, f"{[round(s) for s in tail]}")

    out, pose, ctl = drive_sim((2000, 1200, 180), 400)
    phases = [d.phase for _, d in out]
    check("unit pivot: tag 31 degrees off, turns first, then drives, arrives",
          phases[0] == "turn" and "drive" in phases and out[-1][1].why == "arrived"
          and abs(front_gap(pose) - 400) <= 40, f"first {phases[:3]}, gap {front_gap(pose):.0f}")

    out, pose, ctl = drive_sim((1500, 100, 178), 75)
    last = out[-1][1]
    check("unit dock: VEL to the handoff, then one DOCK final at creep",
          last.action == "dock" and last.center_mm == 75 + wheels.tof_setback_mm()
          and abs(front_gap(pose) - g.HANDOFF_GAP_MM) <= 30 and abs(last.max_mm - (front_gap(pose) - 75)) <= 30
          and out[-2][1].vl in range(g.CREEP_MM_S - 60, g.CREEP_MM_S + 60),
          f"{last.action} center {last.center_mm} max {last.max_mm}, handoff gap {front_gap(pose):.0f}")

    out, pose, ctl = drive_sim((1500, 0, 180), 400, tof_surface=True)
    srcs = [d.src for _, d in out]
    check("unit tof: a box face the ToF agrees with is used near the end", "tof" in srcs
          and abs(front_gap(pose) - 400) <= 30, f"sources {sorted(set(s for s in srcs if s))}")
    ctl = g.GoToTag(0, 400, 0)
    ctl.step(0, g.Sighting(0, 0, 700, 0.0, 700), {"c": 250, "age_ms": 20})
    check("unit tof: a ToF reading far shorter than the camera (something else) is not taken as the tag",
          ctl.src == "cam" and abs(ctl.gap - (700 - wheels.camera_to_front_mm())) < 1, f"{ctl.src} {ctl.gap}")

    out, pose, ctl = drive_sim((3000, 0, 180), 400, hide=lambda t, p: t >= 1500)
    last = out[-1][1]
    lost = [(d.vl + d.vr) / 2 for _, d in out if d.phase == "lost" and d.action == "vel"]
    check("unit lost: hidden far away: straight on easing down to creep, then STOP tag_lost 1 s after the last frame",
          last.why == "tag_lost" and 900 <= out[-1][0] - 1400 <= 1200 and lost[-1] == g.CREEP_MM_S
          and all(b <= a for a, b in zip(lost, lost[1:])) and lost[0] < 555,
          f"{last.why} at {out[-1][0]} ms, speeds {[round(v) for v in lost]}")
    out, pose, ctl = drive_sim((1500, 0, 180), 400, near=700)
    check("unit lost: the camera loses the tag near the end, aligned: finishes blind",
          out[-1][1].why == "arrived" and "blind" in [d.phase for _, d in out] and abs(front_gap(pose) - 400) <= 40,
          f"{out[-1][1].why}, gap {front_gap(pose):.0f}")
    def lost_run(gap, brg, v0):
        """One frame at t=0, then no newer one (robotd keeps handing over the newest): the phases and the end."""
        ctl = g.GoToTag(0, 400, 0)
        s = g.Sighting(0, 0, gap + wheels.camera_to_front_mm(), brg, gap + wheels.camera_to_front_mm())
        ctl.step(0, s)
        ctl.v = v0
        out = [ctl.step(t, s) for t in range(100, 8000, 100)]
        out = out[:next(i for i, d in enumerate(out) if d.action != "vel") + 1]
        return [d.phase for d in out], out[-1]
    ph, last = lost_run(700, 7.0, g.CREEP_MM_S)
    check("unit lost: lost close but 7 degrees off (over 5): tag_lost, never blind",
          last.why == "tag_lost" and "blind" not in ph, f"{last.why} {ph}")
    ph, last = lost_run(1200, 0.0, g.CREEP_MM_S)
    check("unit lost: lost lined up, 800 mm left (over 400): tag_lost, never blind",
          last.why == "tag_lost" and "blind" not in ph, f"{last.why} {ph}")
    ph, last = lost_run(780, 3.0, 300)
    check("unit lost: lost lined up, 380 mm left, above creep: eases down (lost), blind only once at creep",
          last.why == "arrived" and ph.index("blind") > ph.index("lost") > ph.index("drive"), f"{last.why} {ph}")
    out, pose, ctl = drive_sim((1500, 0, 180), 75, near=500)
    check("unit lost: tag lost close with a DOCK stand-off: the DOCK final starts at once",
          out[-1][1].action == "dock" and "tag out of view" in out[-1][1].note, out[-1][1].note)

    d = g.GoToTag(0, 400, 0).step(0, g.Sighting(0, 0, 420, 0.0, 420))
    check("unit edges: already at the stand-off: arrived, no motion", d.action == "stop" and d.why == "arrived")
    d = g.GoToTag(0, 400, 0).step(0, g.Sighting(0, 0, 300, 0.0, 300))
    check("unit edges: closer than the stand-off: too_close, no motion", d.why == "too_close")
    ctl = g.GoToTag(0, 400, 0)
    d = None
    for t in range(0, 61000, 100):
        d = ctl.step(t, g.Sighting(t, 0, 3000, 0.0, 3000))     # the tag never gets closer (car held)
        if d.action != "vel":
            break
    check("unit edges: 60 s overall timeout", d.why == "timeout" and t == 60000, f"{d.why} at {t}")
    out, pose, ctl = drive_sim((2500, 0, 180), 400, vmax=275)
    check("unit edges: robotd --max-speed 275 caps the speed, still arrives", ctl.max_v == 275
          and out[-1][1].why == "arrived" and abs(front_gap(pose) - 400) <= 30, f"max {ctl.max_v}")
    d = g.GoToTag(0, 400, 0).step(0, None)
    check("unit edges: no sighting at all: tag_lost at once", d.why == "tag_lost")
    with tempfile.TemporaryDirectory() as tmp:
        y = Path(tmp, "tags.yaml")
        text = (HERE / "config" / "tags.yaml").read_text()
        y.write_text(text.replace("in_use: full", "in_use: test"))
        test = stand_ins(y)
        y.write_text(text.replace("in_use: full", "in_use: maybe"))
        try:
            stand_ins(y)
            bad = None
        except ValueError as e:
            bad = str(e)
    check("unit edges: tags.yaml in_use: full uses 0 and 1, test uses 10 and no doorway (11 is an anchor since "
          "2026-11-08), anything else is refused", stand_ins() == {0: 0, 1: 1} and test == {0: 10} and bad,
          f"{test} {bad}")


# ---------------- fake ----------------
class Rig:
    """The fake ESP32 at a home-frame pose, robotd in a thread with simulated tags, a control client."""

    def __init__(self, tmp, start, tags=None, scene=None, hide=(), vision=True, tags_yaml=None, dist_scale=1.0,
                 boxes=(), args=(), boot_pose=None, source=None, fake_kw=None):
        """boxes: sim_world.Box list. They stand in the fake ToF's view (a WorldScene, unless a scene is given)
        and in the simulated camera's line of sight. args: more robotd arguments. boot_pose: the fake's own pose
        (encoders and gyro) when it differs from the truth `start`, as after an ESP32 boot (0, 0, 0): robotd then
        starts only once the fake's IMU is ok, so the pose heading comes from the gyro from the first sighting.
        source: (clock) -> a tag source used instead of the simulated tags (sim_tags.ReplayTagSource).
        fake_kw: more FakeEsp32 arguments (flash, mounted: another wheel set, test_standoff_c)."""
        if scene is None and boxes:
            scene = WorldScene()
        self.fake = FakeEsp32(scene, **(fake_kw or {}))
        self.fake.pose = list(map(float, start))
        self.world = World(Truth(self.fake, self.fake.pose), boxes)
        if boot_pose is not None:
            self.fake.pose = list(map(float, boot_pose))
            end = time.monotonic() + 8
            while self.fake.imu_state != "ok" and time.monotonic() < end:
                time.sleep(0.05)
        if isinstance(scene, WorldScene):
            scene.world = self.world
        self.state = Path(tmp) / "state"
        self.stop = threading.Event()
        self.d = None
        old_yaml = robotd.TAGS_YAML

        self.sim = None

        def setup(d):
            self.d = d
            if vision and source is not None:
                from robot.tagloop import TagLoop
                d.vision = TagLoop(source(d.clock), d.on_tags, d.run_dir, period_s=0.02)
            elif vision:
                from robot.tagloop import TagLoop
                self.sim = SimTagSource(self.fake, d.clock, tags or {0: (0, 0, 0)}, hide=hide, dist_scale=dist_scale,
                                        world=self.world)
                d.vision = TagLoop(self.sim, d.on_tags, d.run_dir, period_s=0.02)
        if tags_yaml:
            robotd.TAGS_YAML = tags_yaml
        self.th = threading.Thread(target=robotd.main, args=(["--port", self.fake.port, "--voice", "off",
                                                              "--state-dir", str(self.state), "--tag", "gototag",
                                                              *args],),
                                   kwargs={"runs_dir": tmp, "stop_event": self.stop, "setup": setup}, daemon=True)
        self.th.start()
        end = time.monotonic() + 10
        while not (self.state / SOCKET_NAME).exists() and time.monotonic() < end:
            time.sleep(0.05)
        robotd.TAGS_YAML = old_yaml
        self.c = Client(self.state / SOCKET_NAME, timeout_s=90)
        time.sleep(0.6)                         # a few frames through the vision loop, a TOF line

    def call(self, op, **kw):
        return self.c.call(op, **kw)

    def anchor(self):
        """Anchor robotd's pose at the truth through the client tag_seen op (the home tag at the origin facing +x, so
        its floor frame is the home frame): stands for a heading anchored earlier (2026-10-31: the vision loop no
        longer anchors from past 2000 mm, and these tests start at 2.5 to 3.2 m)."""
        x, y, h = self.world.truth.pose
        r = self.c.call("tag_seen", tag_id=0, x_mm=x, y_mm=y, theta_deg=h, distance_mm=math.hypot(x, y))
        assert r.get("ok") and r["result"]["applied"], r
        return r

    def close(self):
        self.stop.set()
        self.th.join(timeout=10)
        self.fake.close()
        wheels.set_active(wheels.BASE_SET)      # robotd's bridge set it from HELLO; the next rig starts clean
        return self.d.run_dir

    def log(self, name):
        return (self.d.run_dir / name).read_text()


def tx_lines(bridge, verb):
    return [l for l in bridge.splitlines() if " TX " in l and f" {verb} " in l + " "]


def vel_speeds(bridge):
    return [tuple(int(v) for v in l.split(" VEL ")[1].split()[:2]) for l in tx_lines(bridge, "VEL")]


def test_fake():
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 150, 174))
        st = rig.call("status")
        # the VEL behaviour that go_home was until 2026-11-01 (go_home is now reactive, test_go_home.py)
        r = rig.call("go_to_tag", tag_id=0, standoff_mm=75)
        pose = rig.sim.truth[:]
        rig.close()
        res = r.get("result", {})
        bridge, clog, rlog = rig.log("bridge.log"), rig.log("controller.log"), rig.log("robotd.log")
    vels = vel_speeds(bridge)
    fwd = [(a + b) / 2 for a, b in vels if a > 0 and b > 0]
    check("fake home: go_to_tag at 75 (the old go_home) arrives, front about 75 mm from the tag", r.get("ok") and res.get("arrived")
          and abs(front_gap(pose) - 75) <= 25, f"{r}, true gap {front_gap(pose):.0f}")
    check("fake home: VEL streamed, no DRIVE or TURN, one DOCK ON and one UNTIL at creep",
          len(vels) > 15 and not tx_lines(bridge, "DRIVE") and not tx_lines(bridge, "TURN")
          and len(tx_lines(bridge, "DOCK")) == 1 and len(tx_lines(bridge, "UNTIL")) == 1
          and " creep " in tx_lines(bridge, "UNTIL")[0], f"{len(vels)} VEL, {tx_lines(bridge, 'UNTIL')}")
    stops_mid = [l for l in bridge.split(" VEL ", 1)[1].rsplit(" VEL ", 1)[0].splitlines()
                 if " TX " in l and (" STOP" in l or " BRAKE" in l)]
    check("fake home: never stop and go (no STOP or BRAKE between VELs, forward speed never under creep), up to "
          "this week's cap and not over it", not stops_mid and min(fwd) >= g.CREEP_MM_S - 1
          and robotd.SPEED_CAP_MM_S - 30 <= max(fwd) <= robotd.SPEED_CAP_MM_S + 1,
          f"{len(stops_mid)} stops, min {min(fwd):.0f}, max {max(fwd):.0f}")
    check("fake home: controller.log has start, a tick per decision, the DOCK command and the end",
          "go_to_tag event=start" in clog and clog.count("event=tick") >= len(vels) and "event=cmd cmd=DOCK_ON+UNTIL"
          in clog and "event=end why=arrived" in clog, clog.splitlines()[-1])
    check("fake home: robotd.log behavior_start, sightings while it drives (heading_unknown: from 2.5 m the heading is "
          "never anchored, it steers on the bearing), dock_done, behavior_end done",
          "behavior_start name=go_to_tag" in rlog and "tag_seen tag=0" in rlog and "why=heading_unknown" in rlog
          and "dock_done" in rlog and "behavior_end name=go_to_tag result=done" in rlog)
    ho = re.search(r"event=handoff seq=\d+ vel_to_ack_ms=(\d+) acked=1", clog)
    check("fake home: controller.log times the handoff, last VEL to the UNTIL ACK, under one VEL's duration",
          ho and int(ho.group(1)) < g.VEL_MS and res.get("dock", {}).get("vel_to_ack_ms") == int(ho.group(1)),
          ho and ho.group(0))
    check("fake home: the world state's visible line lists the tag in view", st.get("ok") and
          any(v["id"] == 0 for v in st["result"]["tags_visible"]), str(st.get("result", {}).get("tags_visible")))

    with tempfile.TemporaryDirectory() as tmp:
        yaml_path = Path(tmp) / "tags.yaml"
        yaml_path.write_text((HERE / "config" / "tags.yaml").read_text().replace("in_use: full", "in_use: test"))
        tof_start = 1500 - (wheels.front_mm() - wheels.tof_setback_mm())
        rig = Rig(tmp, (1500, 0, 180), tags={10: (0, 0, 0), 0: (0, -3000, 90)}, tags_yaml=yaml_path,
                  scene=Scene(obstacles=[(0, 999, tof_start, 2, 5)], wheels_up=False), dist_scale=1.10)
        r = rig.call("go_home")
        pose = rig.sim.truth[:]
        rig.close()
        res = r.get("result", {})
        rlog, clog = rig.log("robotd.log"), rig.log("controller.log")
    check("fake box: test tags in use, go_home drives to tag 10; camera 10% long, the ToF cross-check lands it "
          "within 20 mm of 75", res.get("arrived") and res.get("tag_id") == 10 and "src=tof" in clog
          and res.get("gap_src") == "tof" and abs(front_gap(pose) - 75) <= 20,
          f"{res.get('why')} dock {res.get('dock')} gap {res.get('gap_mm')} ({res.get('gap_src')}), true "
          f"{front_gap(pose):.0f}")
    check("fake box: tag 10 resets the pose as the home tag", "tag_seen tag=0" in rlog and "home_tag=10" in rlog)

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2000, 1300, 180))
        r = rig.call("go_to_tag", tag_id=0, standoff_mm=400)
        pose = rig.sim.truth[:]
        rig.close()
        res = r.get("result", {})
        bridge, clog = rig.log("bridge.log"), rig.log("controller.log")
    vels = vel_speeds(bridge)
    check("fake vel: go_to_tag 400 from 33 degrees off: pivots first, arrives within 40 mm, VEL only",
          res.get("arrived") and vels[0][0] < 0 < vels[0][1] and abs(front_gap(pose) - 400) <= 40
          and not tx_lines(bridge, "DOCK") and not tx_lines(bridge, "UNTIL") and "phase=turn" in clog,
          f"{res.get('why')}, first VEL {vels[:1]}, true gap {front_gap(pose):.0f}, reported {res.get('gap_mm')}")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2500, 0, 180), scene=Scene(obstacles=[(3.5, 99, 100, 2, 5)]))
        r = rig.call("go_to_tag", tag_id=0, standoff_mm=400)
        rig.close()
        bridge = rig.log("bridge.log")
    after = bridge.split(" TIER0 ", 1)[-1]
    check("fake tier0: something appears ahead: why tier0, STOP sent, no VEL after the TIER0 EVT",
          r.get("result", {}).get("why") == "tier0" and " TIER0 " in bridge and not tx_lines(after, "VEL")
          and tx_lines(after, "STOP"), str(r)[:200])

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2500, 0, 180))
        other = Client(rig.state / SOCKET_NAME)
        threading.Timer(2.0, lambda: other.call("stop", why="test")).start()
        t0 = time.monotonic()
        r = rig.call("go_to_tag", tag_id=0, standoff_mm=400)
        took = time.monotonic() - t0
        rig.close()
        bridge = rig.log("bridge.log")
    res = r.get("result", {})
    first_stop = next(i for i, l in enumerate(bridge.splitlines()) if " TX " in l and l.endswith(" STOP"))
    later = bridge.splitlines()[first_stop:]
    check("fake stop: a stop op from another client ends it: why stopped, no VEL after the STOP",
          res.get("why") == "stopped" and res.get("stopped_by") == "test" and took < 3.5
          and not [l for l in later if " TX " in l and " VEL " in l], f"{res.get('why')} after {took:.1f} s")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (3500, 0, 180), hide=[(2.5, 99)])
        r = rig.call("go_to_tag", tag_id=0, standoff_mm=400)
        rig.close()
        clog = rig.log("controller.log")
    res = r.get("result", {})
    check("fake lost: the tag disappears far away: why tag_lost, car stopped", res.get("why") == "tag_lost"
          and "phase=lost" in clog and not res.get("arrived"), f"{res.get('why')} {res.get('gap_mm')}")

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 0))            # facing away from the tag
        pose0 = rig.call("status")["result"]["pose"]
        # go_home no longer refuses with the tag out of view (2026-11-01 evening): it looks round for it (test_go_home)
        cases = [("unknown landmark", "go_to_landmark", {"landmark_id": "L99"}, "unknown_landmark"),
                 ("stand-off too small", "go_to_tag", {"tag_id": 0, "standoff_mm": 20}, "bad_args"),
                 ("stand-off as text", "go_to_tag", {"tag_id": 0, "standoff_mm": "near"}, "bad_args"),
                 ("tag id as text", "go_to_tag", {"tag_id": "home"}, "bad_args")]
        lm = rig.call("landmark_add", label="chair", x_mm=1000, y_mm=500)
        cases.append(("landmark that is not a tag", "go_to_landmark", {"landmark_id": lm["result"]["landmark"]["id"]},
                      "not_available"))
        wrong = []
        for label, op, args, want in cases:
            r = rig.call(op, **args)
            if r.get("ok") or r.get("error") != want:
                wrong.append(f"{label}: {r}")
            else:
                print(f"    {label}: {r['error']}: {r['detail'][:100]}")
        time.sleep(0.3)
        pose1 = rig.call("status")["result"]["pose"]
        rig.close()
        bridge = rig.log("bridge.log")
    check("fake refused: clear errors, no VEL sent, the car did not move", not wrong and not tx_lines(bridge, "VEL")
          and (pose0["x"], pose0["y"], pose0["h"]) == (pose1["x"], pose1["y"], pose1["h"]), "; ".join(wrong)[:400])

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), vision=False)
        r = rig.call("go_home")
        rig.close()
    check("fake refused: without --camera go_home is not_available", r.get("error") == "not_available"
          and "--camera" in r.get("detail", ""), str(r))


# ---------------- mcp ----------------
def test_mcp():
    try:
        from mcp import ClientSession, StdioServerParameters
        from mcp.client.stdio import stdio_client
    except ImportError:
        print("[skip] mcp: the MCP SDK is not installed here (run with ~/venvs/robot/bin/python)")
        return

    def result(r):
        text = r.content[0].text if r.content else ""
        return {"ok": False, "error": "validation", "detail": text[:200]} if r.isError else json.loads(text)

    async def session(state):
        params = StdioServerParameters(command=sys.executable, args=[str(HERE / "mcp_server.py"), "--state-dir",
                                                                      str(state), "--adapter", "http://127.0.0.1:9"])
        async with stdio_client(params) as (r, w):
            async with ClientSession(r, w) as s:
                await s.initialize()

                async def call(name, **args):
                    return result(await s.call_tool(name, args))
                lm = await call("go_to_landmark", landmark_id="L1", standoff_mm=500)
                bad = await call("go_to_landmark", landmark_id="L1", standoff_mm=5)
                await asyncio.sleep(0.5)

                async def stop_later():
                    await asyncio.sleep(1.2)
                    return await call("stop")
                t0 = time.monotonic()
                gh, st = await asyncio.gather(call("go_home"), stop_later())
                took = time.monotonic() - t0
                await asyncio.sleep(0.5)
                gh2 = await call("go_home")
                return lm, bad, gh, st, took, gh2

    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (2200, -200, 176))
        lm, bad, gh, st, took, gh2 = asyncio.run(session(rig.state))
        pose = rig.sim.truth[:]
        run_dir = rig.close()
        recs = [json.loads(line) for line in (run_dir / "planner.jsonl").read_text().splitlines()]
    check("mcp: go_to_landmark L1 at 500 mm arrives", lm.get("ok") and lm["result"]["arrived"]
          and lm["result"]["target"] == "home", str(lm)[:300])
    check("mcp: a bad stand-off is refused with bad_args", bad.get("error") == "bad_args", str(bad))
    check("mcp: stop goes through while go_home runs, go_home answers why stopped",
          st.get("ok") and gh.get("ok") and gh["result"]["why"] == "stopped" and took < 4, f"{gh} {st}"[:300])
    check("mcp: go_home again docks at the home tag, front about 75 mm away",
          gh2.get("ok") and gh2["result"]["arrived"] and abs(front_gap(pose) - 75) <= 25,
          f"{str(gh2)[:300]} true gap {front_gap(pose):.0f}")
    names = [r["response"]["tool_call"]["name"] for r in recs if r.get("schema") == "planner/1"]
    check("mcp: every goal call is a planner/1 record", names.count("go_home") == 2
          and names.count("go_to_landmark") == 2, str(names))


# ---------------- replay ----------------
def test_replay():
    import contextlib
    import io

    import cv2
    import numpy as np
    sys.path.insert(0, str(HERE / "tools"))
    import replay_go_to_tag
    from robot.lens import Lens
    from test_vision import FRAMES, R_FACING, render_tag

    lens = Lens()
    bg = cv2.imread(FRAMES[0]) if FRAMES else np.full((360, 640, 3), 128, np.uint8)
    with tempfile.TemporaryDirectory() as tmp:
        run = Path(tmp)
        (run / "frames").mkdir()
        recs = []
        for i, cam_mm in enumerate(list(range(2000, 300, -150)) + [320, 290, 270]):    # camera to the tag face
            t_pi = 1000 + 100 * i
            t = np.array([40.0, lens.height_mm - 150, float(cam_mm)])    # tag center 150 mm up, slightly right
            img = render_tag(lens, 10, 162.6, R_FACING, t, bg)
            name = f"frames/{t_pi:08d}.jpg"
            cv2.imwrite(str(run / name), img)
            recs.append({"schema": "frames/1", "t_pi": t_pi, "frame": name, "pose": None,
                         "tof": {"t_pi": t_pi - 30, "age_ms": 30, "l": 2000, "c": 2000, "r": 2000}})
        (run / "frames.jsonl").write_text("".join(json.dumps(r) + "\n" for r in recs))
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = replay_go_to_tag.main([str(run), "--tag", "10", "--standoff", "75"])
    out = buf.getvalue()
    print("    " + "\n    ".join(out.splitlines()))
    rows = [l for l in out.splitlines() if "| " in l and "VEL" in l]
    speeds = [(int(l.split("VEL")[1].split()[0]) + int(l.split("VEL")[1].split()[1])) / 2 for l in rows]
    check("replay: reads tag 10 on every frame, slows down as the gap shrinks, ends with the DOCK final",
          code == 0 and "not seen" not in out and len(rows) >= 10 and bool(speeds)
          and speeds[-1] < max(speeds) and f"DOCK ON + UNTIL {75 + wheels.tof_setback_mm():g} creep" in out,
          f"{len(rows)} VEL rows, speeds {[round(v) for v in speeds]}")


def test_standoff():
    """A 75 mm stand-off ends with the front-most point (the front tyres) 75 mm from the tag face, on both paths of
    the DOCK final: the camera then the encoders (no surface for the ToF), and the ToF (tag on a box face, the
    camera 10% long so the encoders would overshoot and only the ToF can end it). The fake ESP32's ToF face sits
    wheels.tof_setback_mm() behind the front, so the UNTIL threshold must be 75 + the setback."""
    check("standoff: measured geometry in use: camera 170 and front 205 ahead of the rear axle, ToF 50 behind the "
          "front", (g.CAMERA_AHEAD_MM, wheels.front_mm(), wheels.tof_setback_mm(), wheels.camera_to_front_mm())
          == (170, 205, 50, 35))
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180))
        r = rig.call("go_home")
        pose = rig.sim.truth[:]
        rig.close()
    res = r.get("result", {})
    dock = res.get("dock", {})
    check("standoff: camera path: UNTIL 125, ends on the encoders, front 75 mm from the tag (within 15)",
          res.get("arrived") and dock.get("center_mm") == 125 and dock.get("until_why") == "max"
          and abs(front_gap(pose) - 75) <= 15, f"{res.get('why')} dock {dock}, true front gap {front_gap(pose):.0f}")

    with tempfile.TemporaryDirectory() as tmp:
        tof_start = 1500 - (wheels.front_mm() - wheels.tof_setback_mm())        # the box face, from the ToF face
        rig = Rig(tmp, (1500, 0, 180), scene=Scene(obstacles=[(0, 999, tof_start, 2, 5)], wheels_up=False),
                  dist_scale=1.10)
        r = rig.call("go_home")
        pose = rig.sim.truth[:]
        rig.close()
    res = r.get("result", {})
    dock = res.get("dock", {})
    check("standoff: ToF path: UNTIL 125, ends on the ToF, front 75 mm from the box face (within 15), reported gap "
          "is the ToF reading minus 50", res.get("arrived") and dock.get("center_mm") == 125
          and dock.get("until_why") != "max" and res.get("gap_src") == "tof" and abs(front_gap(pose) - 75) <= 15
          and abs(res.get("gap_mm", 0) - front_gap(pose)) <= 15,
          f"{res.get('why')} dock {dock}, gap {res.get('gap_mm')} ({res.get('gap_src')}), true front gap "
          f"{front_gap(pose):.0f}")


# Set C saved and calibrated in the fake's flash, as after wheel_trial.py --set C (the fake's true ticks/mm, and the
# ticks/deg of its true 104 mm half-track): DRIVE, TURN, ARC and UNTIL are accepted, as on the car tomorrow.
SET_C = dict(flash={"set": "C", "tC": fe.TRUE_TPM["C"],
                    "dC": fe.TRUE_TPM["C"] * fe.TRUE_HALF_TRACK_MM["C"] * math.pi / 180}, mounted="C")


def test_standoff_c():
    """Set C (front tyres 212 ahead of the rear axle, ToF face 59 behind them, from HELLO wheels=C): go_home's DOCK
    final aims the ToF at 75 + 59 = 134, and the front tyres still end 75 mm from the tag face, on the camera path and
    on the ToF path. Set B's 125 would leave them at 66."""
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500, 0, 180), fake_kw=SET_C)
        geo = (wheels.active(), wheels.front_mm(), wheels.tof_setback_mm(), wheels.camera_to_front_mm())
        r = rig.call("go_home")
        pose = rig.sim.truth[:]
        rig.close()
    res = r.get("result", {})
    dock = res.get("dock", {})
    gap = pose[0] + 212 * math.cos(math.radians(pose[2]))
    check("set C: HELLO wheels=C gives the set's geometry in robotd (front 212, setback 59, lens 42 behind)",
          geo == ("C", 212, 59, 42), str(geo))
    check("set C camera path: UNTIL 134, ends on the encoders, front tyres 75 mm from the tag (within 15)",
          res.get("arrived") and dock.get("center_mm") == 134 and dock.get("until_why") == "max"
          and abs(gap - 75) <= 15, f"{res.get('why')} dock {dock}, true front gap {gap:.0f}")

    with tempfile.TemporaryDirectory() as tmp:
        tof_start = 1500 - wheels.TOF_AHEAD_MM            # the box face in the tag's plane, from the ToF face (155)
        rig = Rig(tmp, (1500, 0, 180), scene=Scene(obstacles=[(0, 999, tof_start, 2, 5)], wheels_up=False),
                  dist_scale=1.10, fake_kw=SET_C)
        r = rig.call("go_home")
        pose = rig.sim.truth[:]
        bridge = rig.log("bridge.log")
        rig.close()
    res = r.get("result", {})
    dock = res.get("dock", {})
    gap = pose[0] + 212 * math.cos(math.radians(pose[2]))
    # Which of the ToF (134) and the encoder limit ends the UNTIL is a race on both sets in the fake: they come within a
    # few mm of each other (set B's run of 2026-12-04: dist 243 of max 243, why=tof). The gap is what matters here.
    check("set C ToF path: UNTIL 134, front tyres 75 mm from the box face (within 15), reported gap the ToF reading "
          "minus 59", res.get("arrived") and dock.get("center_mm") == 134
          and res.get("gap_src") == "tof" and abs(gap - 75) <= 15
          and abs(res.get("gap_mm", 0) - gap) <= 15 and " UNTIL 134 creep " in bridge,
          f"{res.get('why')} dock {dock}, gap {res.get('gap_mm')} ({res.get('gap_src')}), true front gap {gap:.0f}")
    check("set C: back on the base set after the rig (set A / B numbers)",
          (wheels.active(), wheels.front_mm(), wheels.tof_setback_mm()) == ("A", 205, 50))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=("unit", "fake", "standoff", "standoff_c", "mcp", "replay"))
    a = ap.parse_args(argv)
    if a.only in (None, "unit"):
        test_unit()
    if a.only in (None, "fake"):
        test_fake()
    if a.only in (None, "fake", "standoff"):
        test_standoff()
    if a.only in (None, "fake", "standoff_c"):
        test_standoff_c()
    if a.only in (None, "mcp"):
        test_mcp()
    if a.only in (None, "replay"):
        test_replay()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
