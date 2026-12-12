#!/usr/bin/env python3
"""A whole simulated car in one process: the fake ESP32, robotd on it, and AprilTag sightings simulated from the
fake's pose (sim_tags.py) in robotd's vision loop. For end-to-end tests from the voice adapter's side
(pi/tools/test_strategist_e2e.sh); no hardware, no camera, never /dev/ttyAMA0.

    python3 pi/sim/sim_car.py --state-dir /tmp/x/state --runs-dir /tmp/x/runs [--start 1500,150,174] [--test-tags]

demo2 (2026-10-25): the home tag is raised (its centre --tag-height mm up, default 300) on the face of a home box the
fake ToF sees (400 mm wide, 450 mm tall, its face in the tag's plane), as on the floor tomorrow; --floor-tag puts it
back on the floor with no box. --boxes "x,y[,width,depth,height];..." stands more boxes in the room (home frame,
mm): they appear in the fake ToF grid and hide the tag when they are in the camera's line of sight.

--state-dir is required, so robotd's control socket (<state-dir>/robotd.sock) can never be the real robotd's
(~/robot_state/robotd.sock). --test-tags plays tags.yaml with in_use: test (tag 10 is home), the demo setup.

Every 0.2 s the car's true pose and its front-most point's gap to the home tag's face go to <state-dir>/truth.json,
with min_box_gap_mm: the smallest gap between the car's outline and any --boxes box since the start or the last carry
(and min_box_name), so a test can see that a planned path really cleared them.
To carry the car somewhere else between tests, write "x,y,heading" (home frame, rear axle) to
<state-dir>/carry: the car is put there (fake encoders and truth) and the file is removed. robotd's pose follows
at the next tag sighting.
"""

import argparse
import json
import math
import os
import sys
import threading
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "sim"))

import robotd  # noqa: E402
from robot import wheels  # noqa: E402
from robot.tagloop import TagLoop  # noqa: E402
from sim.fake_esp32 import TRUE_HALF_TRACK_MM, TRUE_TPM, FakeEsp32, mm_per_deg  # noqa: E402
from sim.sim_tags import SimTagSource  # noqa: E402
from sim.sim_world import Box, Truth, World, WorldScene, min_gap  # noqa: E402

HOME_BOX = dict(width=400, depth=300, height=450)


def pose_arg(s):
    x, y, h = (float(v) for v in s.split(","))
    return [x, y, h]


def boxes_arg(s):
    """ "x,y[,width,depth,height];..." -> [Box]"""
    out = []
    for i, part in enumerate(p for p in s.split(";") if p.strip()):
        v = [float(x) for x in part.split(",")]
        if len(v) not in (2, 5):
            raise argparse.ArgumentTypeError(f"box {part!r}: x,y or x,y,width,depth,height")
        kw = dict(zip(("width", "depth", "height"), v[2:]))
        out.append(Box(v[0], v[1], name=f"box{i + 1}", **kw))
    return out


# Tag 10 has been taped flat on the living room wall since 2026-11-08 (no box). home_scene(wall=True) stands a wall
# there: its face is the home frame's x = 0 (the tag's plane), running along y past the living room's end of the
# trail but short of the hallway's (which passes about 400 mm from that line beyond y = 1500).
HOME_WALL = dict(y_min=-3500, y_max=1500, depth=100, height=2400)
# The baseboard along the wall's foot: in front of the face, this tall and sticking out this far. Not measured yet
# (2026-11-19): 0 leaves a flat wall. Measure it, set both, rerun the stage 7 fakes (pi/test_navigation.py fake).
BASEBOARD_HEIGHT_MM = 0
BASEBOARD_DEPTH_MM = 0


def home_scene(boxes=(), floor_tag=False, tag_height=300.0, wall=False):
    """The room: the boxes, plus the home box under a raised home tag (wall: the living room wall with tag 10 taped
    flat on it, and its baseboard). Returns (boxes, home tag pose tuple)."""
    if floor_tag:
        return list(boxes), (0, 0, 0)
    if wall:
        w = HOME_WALL
        mid, span = (w["y_min"] + w["y_max"]) / 2, w["y_max"] - w["y_min"]
        out = [Box(-w["depth"] / 2, mid, width=span, depth=w["depth"], height=w["height"], name="home wall",
                   color=(200, 200, 190))]
        if BASEBOARD_HEIGHT_MM > 0 and BASEBOARD_DEPTH_MM > 0:
            out.append(Box(BASEBOARD_DEPTH_MM / 2, mid, width=span, depth=BASEBOARD_DEPTH_MM,
                           height=BASEBOARD_HEIGHT_MM, name="baseboard", color=(240, 240, 235)))
        return [*out, *boxes], (0, 0, 0, tag_height)
    home = Box(-HOME_BOX["depth"] / 2, 0, name="home box", color=(150, 150, 150), **HOME_BOX)
    return [home, *boxes], (0, 0, 0, tag_height)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--state-dir", required=True, help="robotd's state folder (map, mission, robotd.sock)")
    ap.add_argument("--runs-dir", required=True, help="where robotd's run folder goes")
    ap.add_argument("--start", type=pose_arg, default=[1500.0, 150.0, 174.0], help="x,y,heading in the home frame")
    ap.add_argument("--test-tags", action="store_true", help="tags.yaml in_use: test (tag 10 plays home)")
    ap.add_argument("--tag", default="e2e", help="robotd run tag")
    ap.add_argument("--voice", default="off", help="robotd --voice: off, or wav to save the clips (voice.log)")
    ap.add_argument("--boxes", type=boxes_arg, default=[], help='"x,y[,width,depth,height];..." boxes in the room')
    ap.add_argument("--floor-tag", action="store_true", help="the home tag on the floor, no home box (before demo2)")
    ap.add_argument("--tag-height", type=float, default=300.0, help="the raised home tag's centre height, mm")
    ap.add_argument("--turn", default="1.0,0.15", metavar="PIVOT,MOVING",
                    help="share of the wheels' turn the body makes pivoting / driving forward (default: set B on the "
                         "floor, 2026-11-01; 1,1 = the old ideal car)")
    ap.add_argument("--wheels", choices=("A", "B", "C"), default="A",
                    help="the wheel set on the simulated car, saved and calibrated in the fake's flash as after the "
                         "wheel trial (default A, the fake's own). C: front tyres 212 ahead of the rear axle, "
                         "pivoting about the rear axle")
    args = ap.parse_args()

    state = Path(args.state_dir)
    if state.resolve() == robotd.worldmap.STATE_DIR.resolve():
        ap.error("--state-dir must not be the real robotd's state folder")
    state.mkdir(parents=True, exist_ok=True)
    home_id = 10 if args.test_tags else 0

    scene = WorldScene(turn=tuple(map(float, args.turn.split(","))))
    flash = None
    if args.wheels != "A":              # saved and calibrated, as after wheel_trial.py --set <set>
        tpm = TRUE_TPM[args.wheels]
        hw = TRUE_HALF_TRACK_MM.get(args.wheels, mm_per_deg() * 180 / math.pi)
        flash = {"set": args.wheels, "t" + args.wheels: tpm, "d" + args.wheels: tpm * hw * math.pi / 180}
    fake = FakeEsp32(scene, flash=flash, mounted=args.wheels)
    wheels.set_active(args.wheels)      # this process's outline and truth gap: the set really on the car
    fake.pose = list(args.start)
    boxes, home_pose = home_scene(args.boxes, args.floor_tag, args.tag_height)
    world = World(Truth(fake, fake.pose), boxes)
    scene.world = world
    stop = threading.Event()
    sim = {}

    def setup(d):
        sim["src"] = SimTagSource(fake, d.clock, {home_id: home_pose}, world=world)
        d.vision = TagLoop(sim["src"], d.on_tags, d.run_dir)

    closest = {"gap": None, "name": None}

    def clearance():                    # every 50 ms: the smallest true gap to the obstacle boxes (not the home box)
        others = [b for b in boxes if b.name != "home box"]
        while not stop.wait(0.05):
            if sim.get("src") is None or not others:
                continue
            g, name = min_gap(tuple(sim["src"].truth), others)
            if closest["gap"] is None or g < closest["gap"]:
                closest.update(gap=g, name=name)

    def watch():
        carry, truth = state / "carry", state / "truth.json"
        while not stop.wait(0.2):
            src = sim.get("src")
            if src is None:
                continue
            if carry.exists():
                try:
                    p = pose_arg(carry.read_text().strip())
                    fake.pose = list(p)
                    src.truth = list(p)
                    src.wheels = (fake.wl.pos, fake.wr.pos)
                    closest.update(gap=None, name=None)
                    print(f"sim_car: carried to {p}", flush=True)
                except ValueError as e:
                    print(f"sim_car: bad carry file: {e}", flush=True)
                carry.unlink()
            x, y, h = src.truth
            gap = x + wheels.front_mm() * math.cos(math.radians(h))
            tmpf = truth.with_suffix(".tmp")
            tmpf.write_text(json.dumps({"x": round(x, 1), "y": round(y, 1), "h": round(h, 1),
                                        "front_gap_mm": round(gap, 1), "home_tag": home_id,
                                        "min_box_gap_mm": None if closest["gap"] is None else round(closest["gap"]),
                                        "min_box_name": closest["name"]}))
            os.replace(tmpf, truth)

    threading.Thread(target=watch, daemon=True).start()
    threading.Thread(target=clearance, daemon=True).start()
    import signal
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    try:
        rc = robotd.main(["--port", fake.port, "--voice", args.voice, "--state-dir", str(state), "--tag", args.tag,
                          "--tags", "test" if args.test_tags else "full"],
                         runs_dir=args.runs_dir, stop_event=stop, setup=setup)
    finally:
        stop.set()
        fake.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
