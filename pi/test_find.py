#!/usr/bin/env python3
"""Tests for scan_360 and approach_object ("find the orange", Demo 3) on the fake ESP32 with simulated detections
from its true pose (pi/sim/sim_objects.py). No hardware, no camera, no YOLO.

  scan          the car pivots 360 by the gyro (VEL only), finds the orange with a home-frame bearing within 5 deg and
                a distance within 15%, a contact sheet, a false positive seen once is dropped
  approach      from view (1 m, 15 deg off) and after a scan (the orange behind the car: one gyro TURN first): ends
                arrived with the front tyres 50 to 100 mm from the orange's near side by the truth, centred within
                30 mm, Tier 0 never off (no DOCK on anything but the creep final)
  balls         yolo26s's rate and hit rate (8 Hz, 74% and 50% of frames, confidence under the one-frame mark): three
                balls at 1.5 m found once each; approach_object "my pickleball" arrives 50 to 100 mm from one
  limits        the nearest start (gap about 0.25 m: no drive, straight to the measure) and the furthest (1.9 m)
  ends          not_found (nothing in view, no scan; a scan without it), lost (the orange hidden mid-drive),
                blocked (something steps into the path mid-drive), bad_args for a label YOLO does not know,
                not_available without --yolo
Run: python3 pi/test_find.py   (about 4 minutes)
"""

import math
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import robotd  # noqa: E402
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.objects import radius_mm  # noqa: E402
from robot.tagloop import TagLoop  # noqa: E402
from robot.wheels import front_mm  # noqa: E402
from sim.fake_esp32 import FakeEsp32  # noqa: E402
from sim.sim_objects import SimObjects  # noqa: E402
from sim.sim_tags import SimTagSource  # noqa: E402
from sim.sim_world import Truth, World, WorldScene  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class Rig:
    """The fake ESP32 at a home-frame pose, robotd in a thread with simulated tags and objects."""

    def __init__(self, tmp, start, objs, boxes=(), yolo=True, hide=(), extra=(), max_mm=2000.0, tags=None,
                 period_s=0.05, p_detect=0.95, conf=0.8):
        scene = WorldScene(wheels_up=False)             # scripted ToF obstacles get nearer as the car drives
        self.fake = FakeEsp32(scene)
        self.fake.pose = list(map(float, start))
        self.world = World(Truth(self.fake, self.fake.pose), list(boxes))
        scene.world = self.world
        self.state = Path(tmp) / "state"
        self.stop = threading.Event()
        self.d = None

        def setup(d):
            self.d = d
            self.sim = SimTagSource(self.fake, d.clock, tags or {}, world=self.world)
            self.objs = SimObjects(self.sim, objs, hide=hide, extra=extra, max_mm=max_mm, p_detect=p_detect,
                                   conf=conf) if yolo else None
            d.vision = TagLoop(self.sim, d.on_tags, d.run_dir, period_s=period_s, objects=self.objs,
                               on_objects=d.on_objects if yolo else None)
        self.th = threading.Thread(target=robotd.main, args=(["--port", self.fake.port, "--voice", "off",
                                                              "--state-dir", str(self.state), "--tag", "find"],),
                                   kwargs={"runs_dir": tmp, "stop_event": self.stop, "setup": setup}, daemon=True)
        self.th.start()
        end = time.monotonic() + 10
        while not (self.state / SOCKET_NAME).exists() and time.monotonic() < end:
            time.sleep(0.05)
        self.c = Client(self.state / SOCKET_NAME, timeout_s=120)
        end = time.monotonic() + 8                  # the gyro's boot bias: the car still for 2.5 s
        while self.fake.imu_state != "ok" and time.monotonic() < end:
            time.sleep(0.1)
        time.sleep(0.3)

    def call(self, op, **kw):
        return self.c.call(op, **kw)

    def truth(self):
        return tuple(self.world.truth.pose)

    def gap_offset(self, ox, oy, cls="orange"):
        """By the truth: front tyres (centre) to the object's near side, and its centre's offset from the car's axis."""
        x, y, h = self.truth()
        H = math.radians(h)
        fx, fy = x + front_mm() * math.cos(H), y + front_mm() * math.sin(H)
        dx, dy = ox - fx, oy - fy
        ahead = dx * math.cos(H) + dy * math.sin(H)
        side = -dx * math.sin(H) + dy * math.cos(H)
        return ahead - radius_mm(cls), side

    def close(self):
        self.stop.set()
        self.th.join(timeout=10)
        self.fake.close()
        return self.d.run_dir


def at(start, fwd, left):
    """A floor point fwd ahead of the camera and left of the axis, from a start pose."""
    x, y, h = start
    H = math.radians(h)
    cx, cy = x + 170 * math.cos(H), y + 170 * math.sin(H)
    return cx + fwd * math.cos(H) - left * math.sin(H), cy + fwd * math.sin(H) + left * math.cos(H)


def test_scan_and_approach_after():
    start = (2000.0, 0.0, 180.0)
    ox, oy = at(start, -900, 300)                # behind the car, a little to its left
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, start, {"orange": ("orange", ox, oy)}, extra=[("couch", 0.4)], tags={0: (0, 0, 0)})
        time.sleep(1.0)                          # the home tag ahead anchors the pose before the scan
        try:
            r = rig.call("scan_360")
            res = r.get("result") or {}
            print(res)
            obs = res.get("objects", [])
            o = next((o for o in obs if o["label"] == "orange"), None)
            check("scan_360: complete, 360 by the gyro, the car turned about once", r.get("ok") and res.get("complete")
                  and res.get("heading_src") == "gyro" and 355 <= res.get("turned_deg", 0) <= 375, str(res)[:300])
            x, y, h = rig.truth()
            want_b = math.degrees(math.atan2(oy - y, ox - x))
            want_d = math.hypot(ox - x, oy - y)
            check("scan_360: one orange, its bearing from the car (home frame) within 5 deg, distance within 15%, "
                  "its floor position within 15% of the distance",
                  o is not None and sum(x["label"] == "orange" for x in obs) == 1
                  and abs((o["bearing_deg"] - want_b + 180) % 360 - 180) <= 5
                  and abs(o["dist_from_car_mm"] / want_d - 1) <= 0.15
                  and math.hypot(o["x_mm"] - ox, o["y_mm"] - oy) <= 0.15 * want_d,
                  f"{o} want bearing {want_b:.1f} dist {want_d:.0f} at {ox:.0f},{oy:.0f}")
            check("scan_360: the couch seen on single low-confidence frames is dropped",
                  not any(x["label"] == "couch" for x in obs), str([x["label"] for x in obs]))
            sheet = res.get("contact_sheet")
            check("scan_360: contact sheet saved", sheet and Path(sheet).exists() and Path(sheet).stat().st_size > 5000,
                  str(sheet))
            bl = (rig.d.run_dir / "bridge.log").read_text()
            check("scan_360: VEL pivots at creep, STOP at the end", " TX " in bl and " VEL -130 130 400" in bl
                  and " TURN " not in bl, "")
            r = rig.call("approach_object", label="oranges")
            res = r.get("result") or {}
            print(res)
            g, side = rig.gap_offset(ox, oy)
            check("approach after the scan: found in the scan, one gyro TURN first, then arrived",
                  r.get("ok") and res.get("found_in") == "scan" and res.get("phases", [None])[0] == "turn"
                  and res.get("arrived"), str(res)[:400])
            check("approach after the scan: by the truth the front 50 to 100 mm from the orange, centred within 30 mm",
                  50 <= g <= 100 and abs(side) <= 30, f"gap {g:.0f} side {side:+.0f}, reported {res.get('gap_mm')}")
            bl = (rig.d.run_dir / "bridge.log").read_text()
            lines = bl.splitlines()
            first = next(i for i, ln in enumerate(lines) if " VEL -130 130 400" in ln)
            last = max(i for i, ln in enumerate(lines) if " UNTIL 125 creep " in ln)
            sets = [ln for ln in lines[first:last] if " TX " in ln and " POSE SET " in ln]
            rl = (rig.d.run_dir / "robotd.log").read_text()
            check("the home tag in view: no POSE SET from the scan's start to the final (held), released after",
                  " POSE SET " in "\n".join(lines[:first]) and not sets and "tag_hold_release" in rl
                  and "why=approach_end" in rl, f"{len(sets)} POSE SET while held")
            docks = [ln for ln in lines if " TX " in ln and " DOCK ON" in ln]
            check("approach: DOCK only for the creep final (one), the rest VEL and TURN", len(docks) == 1
                  and " UNTIL 125 creep " in bl, f"{len(docks)} DOCK")
        finally:
            rig.close()


def test_approach_from_view():
    start = (2000.0, 0.0, 180.0)
    for name, fwd, left, phases_ok in (("1 m, 15 deg left", 1000, 268, lambda p: "drive" in p),
                                       ("nearest start, 0.25 m ahead", 250 + 38 + 35, 0, lambda p: "drive" not in p),
                                       ("furthest start, 1.9 m ahead", 1900, -150, lambda p: "drive" in p)):
        ox, oy = at(start, fwd, left)
        with tempfile.TemporaryDirectory() as tmp:
            rig = Rig(tmp, start, {"orange": ("orange", ox, oy)})
            try:
                r = rig.call("approach_object", label="orange")
                res = r.get("result") or {}
                g, side = rig.gap_offset(ox, oy)
                check(f"approach from view, {name}: arrived, 50 to 100 mm by the truth, centred within 30 mm",
                      r.get("ok") and res.get("arrived") and res.get("found_in") == "view" and 50 <= g <= 100
                      and abs(side) <= 30 and phases_ok(res.get("phases", [])),
                      f"gap {g:.0f} side {side:+.0f}; {str(res)[:300]}")
            finally:
                rig.close()


def test_ends():
    start = (2000.0, 0.0, 180.0)
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, start, {})
        try:
            r = rig.call("approach_object", label="orange")
            check("nothing in view, no scan: not_found, nothing moved", r.get("ok") and r["result"]["why"] == "not_found"
                  and " VEL " not in (rig.d.run_dir / "bridge.log").read_text(), str(r)[:200])
            r = rig.call("scan_360")
            check("scan with no orange: complete, no objects", r.get("ok") and r["result"]["complete"]
                  and r["result"]["objects"] == [], str(r)[:200])
            r = rig.call("approach_object", label="orange")
            check("then approach: not_found (says the last scan)", r["result"]["why"] == "not_found"
                  and "last scan" in r["result"].get("detail", ""), str(r)[:200])
            r = rig.call("approach_object", label="pineapple")
            check("a label YOLO does not know: bad_args naming COCO", not r.get("ok") and r["error"] == "bad_args"
                  and "COCO" in r["detail"], str(r))
        finally:
            rig.close()
    ox, oy = at(start, 1300, 0)
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, start, {"orange": ("orange", ox, oy)}, hide=[(3.0, 30.0)])
        try:
            time.sleep(max(0.0, 2.0 - (time.monotonic() - rig.objs.t0)))
            r = rig.call("approach_object", label="orange")
            check("the orange hidden from 3 s on: lost, stopped", r.get("ok") and r["result"]["why"] == "lost"
                  and not r["result"]["arrived"], str(r)[:300])
        finally:
            rig.close()
    ox, oy = at(start, 1300, 0)
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, start, {"orange": ("orange", ox, oy)})
        try:
            # something steps into the path 1 s into the drive, 500 mm ahead of the ToF (a foot, a box pushed in)
            rig.fake.scene.obstacles.append((time.monotonic() - rig.fake.t0 + 1.0, 1e9, 500, 2, 5))
            r = rig.call("approach_object", label="orange")
            res = r.get("result") or {}
            g, _ = rig.gap_offset(ox, oy)
            check("something steps into the path mid-drive: Tier 0 stops it, why blocked, well short of the orange",
                  r.get("ok") and res.get("why") == "blocked" and g > 300, f"{res.get('why')} gap {g:.0f}")
        finally:
            rig.close()
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, start, {}, yolo=False)
        try:
            r = rig.call("scan_360")
            check("without --yolo: scan_360 not_available", not r.get("ok") and r["error"] == "not_available", str(r))
            r = rig.call("approach_object", label="orange")
            check("without --yolo: approach_object not_available", not r.get("ok") and r["error"] == "not_available")
        finally:
            rig.close()


def test_scan_balls_yolo26s():
    """yolo26s on the Pi (2026-11-02): the vision loop at about 8 Hz, a ball found as sports ball on about 74% of
    still frames out to 1.5 m with confidence about 0.5 (under SOLO_CONF, so the two-frame rule decides). Three balls
    1.5 m from the camera round the car, scanned at that rate with 74% and, for motion blur in the pivot, 50%."""
    start = (2000.0, 0.0, 180.0)
    balls = {f"ball{k}": ("sports ball", *at(start, 1500 * math.cos(math.radians(b)), 1500 * math.sin(math.radians(b))),
                          37) for k, b in enumerate((60, 180, -100))}
    for p in (0.74, 0.5):
        with tempfile.TemporaryDirectory() as tmp:
            rig = Rig(tmp, start, balls, tags={0: (0, 0, 0)}, period_s=0.122, p_detect=p, conf=0.5, max_mm=1700.0)
            time.sleep(1.0)
            try:
                r = rig.call("scan_360")
                res = r.get("result") or {}
                obs = [o for o in res.get("objects", []) if o["label"] == "sports ball"]
                x, y, h = rig.truth()
                hit = 0
                for name, (_, bx, by, _r) in balls.items():
                    want = math.degrees(math.atan2(by - y, bx - x))
                    hit += sum(abs((o["bearing_deg"] - want + 180) % 360 - 180) <= 10 for o in obs) == 1
                frames = [o["frames"] for o in obs]
                check(f"scan_360 at 8 Hz, ball seen on {p:.0%} of frames: all 3 balls at 1.5 m found, once each",
                      r.get("ok") and res.get("complete") and hit == 3 and len(obs) == 3,
                      f"{len(obs)} sports balls, frames {frames}, {res.get('frames')} scan frames")
                if p == 0.74:
                    r = rig.call("approach_object", label="my pickleball")
                    res = r.get("result") or {}
                    tx, ty, _ = rig.truth()
                    near = min(balls.values(), key=lambda b: math.hypot(b[1] - tx, b[2] - ty))   # the one it went to
                    g, side = rig.gap_offset(near[1], near[2], "sports ball")
                    check("approach_object 'my pickleball' after the scan at 8 Hz: arrived, by the truth 50 to 100 mm "
                          "from the ball, centred within 30 mm", r.get("ok") and res.get("arrived") and res.get("label")
                          == "sports ball" and 50 <= g <= 100 and abs(side) <= 30,
                          f"gap {g:.0f} side {side:+.0f}; {str(res)[:300]}")
            finally:
                rig.close()


def main():
    test_scan_balls_yolo26s()
    test_scan_and_approach_after()
    test_approach_from_view()
    test_ends()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
