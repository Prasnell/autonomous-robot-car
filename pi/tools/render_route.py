#!/usr/bin/env python3
"""One go_to_landmark (or go_home) trip from a run folder, drawn on the house graph map. Reads files only: no car, no
serial port, nothing written to ~/robot_state.

Input: a robotd run folder. A trip starts at a plan line in controller.log (go_to_landmark, or go_home_trail: a go_home
from another zone) and ends at the next `control op=` line in robotd.log, the op's reply, so a go_home trip includes
the reactive go_home that finishes it.
  map        render_map_video.py's 04_zones frame of the graph (default ~/robot_state/house_graph.json, read only;
             reviewed: the kept landmarks only), same transform, fonts and zone colours (pi/config/map_video.yaml).
  plan       the plan line's stages, direct drives and trail stages in two colours, numbered. A trail stage's points
             come from the trip's route/1 record in planner.jsonl (simplified at 80 mm, as robotd writes them); without
             one, a dashed chord from the stage's start to its end.
  viewpoint  the circle round the landmark (home: tag 10) where the rear axle ends: the requested lens range plus
             CAMERA_AHEAD_MM, and the planned end point on it.
  driven     bridge.log's ST poses (the home frame after robotd's POSE SET). A step over JUMP_MM between two STs is a
             pose correction, drawn as a thin dotted line, not a drive.

Output (default <run>/renders/route_<t0>-<t1>.png and .mp4, --out STEM for elsewhere):
  .png  the whole trip, or the --from/--to window.
  .mp4  1920x1080 at --fps (default 10, render_take.py's rate without YOLO), the driven path growing in step with the
        Pi clock: video time = t_pi - start. The tool prints the t_pi of video 0:00. render_take.py with the same
        --from and --to prints its own 0:00 t_pi (its first camera frame); line them up on that. render_take.py cuts
        camera gaps over 2 s and prints them; this video does not cut, so a cut there shifts the rest by its length.

Run:
  python3 pi/tools/render_route.py 20261206-090100-demo                 # lists the trips when there are several
  python3 pi/tools/render_route.py 20261206-090100-demo --trip 1
  python3 pi/tools/render_route.py 20261206-090100-demo --from 19.0 --to 80.2
  options: --graph FILE, --no-video, --fps N, --out STEM
"""

import argparse
import bisect
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import navigation  # noqa: E402
from robot.tags import CAMERA_AHEAD_MM  # noqa: E402
from tools import render_map_video as rmv  # noqa: E402
from tools.render_take import load_events, resolve_run  # noqa: E402

GRAPH = Path.home() / "robot_state" / "house_graph.json"
TRIP_BEHAVIOURS = ("go_to_landmark", "go_home_trail")
JUMP_MM = 300                   # a step between two ST poses longer than this is a POSE SET, not a drive
DIRECT_RGB = (255, 120, 96)     # planned direct drive
TRAIL_RGB = (77, 214, 255)      # planned trail stage
DRIVEN_RGB = (255, 255, 255)
PLAN_ALPHA = 150
EVENT_HOLD_MS = 3000            # the video's event line holds an event this long

PLAN_RE = re.compile(r"^(\d+) (\S+) event=plan (.*)$")
STAGE_RE = re.compile(r"^(direct):(-?\d+),(-?\d+)>(-?\d+),(-?\d+)(:final)?$|^(trail):(\d+)pts>(-?\d+),(-?\d+)(:final)?$")
ST_RE = re.compile(r"^(\d+) RX ST .*? x=(-?\d+) y=(-?\d+) h=(-?\d+)")


# ---------------- reading a run ----------------
def kv(text):
    return dict(x.split("=", 1) for x in text.split() if "=" in x)


def parse_stages(text):
    """The plan line's stages=: [{'kind', 'from' (direct only), 'goal', 'n' (trail only), 'final'}]."""
    out = []
    for part in text.split(";"):
        m = STAGE_RE.match(part)
        if m is None:
            raise ValueError(f"bad stage {part!r}")
        if m.group(1):
            out.append({"kind": "direct", "from": (int(m.group(2)), int(m.group(3))),
                        "goal": (int(m.group(4)), int(m.group(5))), "final": bool(m.group(6))})
        else:
            out.append({"kind": "trail", "n": int(m.group(8)), "goal": (int(m.group(9)), int(m.group(10))),
                        "final": bool(m.group(11))})
    return out


def load_trips(run):
    """Every trip in the run: {'behaviour', 'landmark', 't0', 't1', 'stages', 'route' (route/1 record or None),
    'ends' (event=end lines)}."""
    clog = (run / "controller.log").read_text(errors="replace").splitlines()
    rlog = (run / "robotd.log").read_text(errors="replace").splitlines() if (run / "robotd.log").exists() else []
    replies = sorted(int(line.split()[0]) for line in rlog
                     if " control op=" in line and line.split()[0].isdigit())
    routes = []
    if (run / "planner.jsonl").exists():
        for line in (run / "planner.jsonl").read_text().splitlines():
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if rec.get("schema") == "route/1":
                routes.append(rec)
    last = max([int(x.split()[0]) for x in clog if x.split() and x.split()[0].isdigit()] or [0])
    trips = []
    for line in clog:
        m = PLAN_RE.match(line)
        if not m or m.group(2) not in TRIP_BEHAVIOURS:
            continue
        t0, f = int(m.group(1)), kv(m.group(3))
        t1 = next((t for t in replies if t > t0), last)
        route = next((r for r in routes if r["behavior"] == m.group(2) and r["landmark"] == f["landmark"]
                      and t0 <= r["t_pi"] <= t1 + 1000), None)
        trips.append({"behaviour": m.group(2), "landmark": f["landmark"], "t0": t0, "t1": t1,
                      "stages": parse_stages(f["stages"]), "route": route, "plan": f})
    for trip in trips:
        trip["ends"] = []
        for line in clog:
            p = line.split()
            if (len(p) > 2 and p[0].isdigit() and trip["t0"] <= int(p[0]) <= trip["t1"] and "event=end" in line
                    and p[1] in TRIP_BEHAVIOURS + ("go_home",)):     # not the legs (follow_path) inside
                e = kv(line)
                trip["ends"].append(f"{p[1]} {e.get('why', '?')}" + (f" gap {e['gap']}" if "gap" in e else ""))
    return trips


def load_poses(run, t0, t1):
    """[(t_pi, x, y, h)] from bridge.log's ST lines between t0 and t1 (ms)."""
    out = []
    with open(run / "bridge.log", errors="replace") as f:
        for line in f:
            m = ST_RE.match(line)
            if m:
                t = int(m.group(1))
                if t0 <= t <= t1:
                    out.append((t, int(m.group(2)), int(m.group(3)), int(m.group(4))))
    return out


def trip_geometry(trip, graph, poses):
    """Planned stages as point lists, the target, the viewpoint circle and its planned end point."""
    start = tuple(trip["route"]["start_pose"][:2]) if trip["route"] else (
        trip["stages"][0]["from"] if trip["stages"][0]["kind"] == "direct" else (poses[0][1:3] if poses else None))
    rstages = trip["route"]["stages"] if trip["route"] else []
    stages, at = [], start
    for i, st in enumerate(trip["stages"]):
        if st["kind"] == "direct":
            pts, exact = [st["from"], st["goal"]], True
        else:
            rs = rstages[i] if i < len(rstages) and rstages[i]["kind"] == "trail" else None
            if rs and rs.get("points"):
                pts, exact = [tuple(p) for p in rs["points"]], True
            else:
                pts, exact = [at, st["goal"]], False
        stages.append({"kind": st["kind"], "points": [p for p in pts if p is not None], "exact": exact,
                       "final": st["final"]})
        at = st["goal"]
    cfg = navigation.load()
    home = trip["landmark"] == "home"
    if home:
        target = navigation.home_target(graph)
        requested = cfg["home_viewpoint_mm"]
    else:
        target = next((lm for lm in graph["landmarks"] if lm["id"] == trip["landmark"]), None)
        requested = cfg["viewpoint_mm"]
    if trip["route"]:
        requested = trip["route"]["viewpoint"].get("requested_distance_mm") or requested
    return {"start": start, "stages": stages, "target": target, "requested_mm": requested,
            "radius_mm": requested + CAMERA_AHEAD_MM, "end": trip["stages"][-1]["goal"]}


# ---------------- drawing ----------------
def dashed(draw, pts, fill, width, dash=14, gap=10):
    for a, b in zip(pts, pts[1:]):
        d = math.dist(a, b)
        n = max(1, int(d // (dash + gap)))
        for k in range(n + 1):
            s, e = k * (dash + gap), min(d, k * (dash + gap) + dash)
            if s >= d:
                break
            draw.line([(a[0] + (b[0]-a[0]) * s/d, a[1] + (b[1]-a[1]) * s/d),
                       (a[0] + (b[0]-a[0]) * e/d, a[1] + (b[1]-a[1]) * e/d)], fill=fill, width=width)


def path_segments(poses):
    """The driven path as runs of points, split at pose corrections: (drives, jumps)."""
    drives, jumps, cur = [], [], []
    for p in poses:
        if cur and math.dist(cur[-1][1:3], p[1:3]) > JUMP_MM:
            drives.append(cur)
            jumps.append((cur[-1][1:3], p[1:3]))
            cur = []
        cur.append(p)
    if cur:
        drives.append(cur)
    return drives, jumps


def static_layer(base, view, geo, trip, title_lines):
    """The map plus the plan, viewpoint, target, start and legend: RGBA."""
    xy, scale = view["xy"], view["scale"]
    img = base.copy()
    ink = Image.new("RGBA", img.size)
    d = ImageDraw.Draw(ink)
    tgt = geo["target"]
    if tgt is not None:
        c = xy((tgt["x_mm"], tgt["y_mm"]))
        r = geo["radius_mm"] * scale
        circle = [(c[0] + r*math.cos(a/90*math.pi), c[1] + r*math.sin(a/90*math.pi)) for a in range(181)]
        dashed(d, circle, (255, 230, 140, 220), 2, 8, 6)
        d.ellipse((c[0]-9, c[1]-9, c[0]+9, c[1]+9), outline=(255, 230, 140, 255), width=3)
    for k, st in enumerate(geo["stages"], 1):
        rgb = DIRECT_RGB if st["kind"] == "direct" else TRAIL_RGB
        pts = [xy(p) for p in st["points"]]
        if len(pts) < 2:
            continue
        if st["exact"]:
            d.line(pts, fill=(*rgb, PLAN_ALPHA), width=7, joint="curve")
        else:
            dashed(d, pts, (*rgb, PLAN_ALPHA), 5)
        mx, my = pts[len(pts)//2] if len(pts) > 2 else ((pts[0][0]+pts[1][0])/2, (pts[0][1]+pts[1][1])/2)
        d.ellipse((mx-13, my-13, mx+13, my+13), fill=(*rgb, 235))
        f = rmv.font(17)
        box = d.textbbox((0, 0), str(k), font=f)
        d.text((mx-(box[2]+box[0])/2, my-(box[3]+box[1])/2), str(k), font=f, fill=(17, 20, 24, 255))
    end = xy(geo["end"])
    d.rectangle((end[0]-6, end[1]-6, end[0]+6, end[1]+6), outline=(255, 230, 140, 255), width=3)
    if geo["start"] is not None:
        s = xy(geo["start"])
        d.ellipse((s[0]-8, s[1]-8, s[0]+8, s[1]+8), fill=(120, 230, 120, 255))
    img = Image.alpha_composite(img, ink)
    # legend, top left (render_map_video leaves the top left corner clear: the scale bar is bottom left)
    panel = Image.new("RGBA", img.size)
    d = ImageDraw.Draw(panel)
    x, y = 32, 28
    d.rounded_rectangle((x-14, y-12, x+560, y+60+28*len(title_lines)+5*30), 10, fill=(17, 20, 24, 215))
    d.text((x, y), title_lines[0], font=rmv.font(30), fill="#ffffff")
    y += 44
    for line in title_lines[1:]:
        d.text((x, y), line, font=rmv.font(20), fill="#c9d4df")
        y += 28
    y += 8
    for rgb, text, kind in ((DIRECT_RGB, "planned direct drive", "line"), (TRAIL_RGB, "planned trail stage", "line"),
                            (DRIVEN_RGB, "driven (ST pose)", "line"),
                            ((255, 230, 140), f"viewpoint: {geo['requested_mm']/1000:.1f} m lens range", "dash"),
                            ((120, 230, 120), "start", "dot")):
        if kind == "line":
            d.line((x, y+12, x+44, y+12), fill=(*rgb, 255), width=6 if rgb != DRIVEN_RGB else 3)
        elif kind == "dash":
            dashed(d, [(x, y+12), (x+44, y+12)], (*rgb, 255), 2, 8, 6)
        else:
            d.ellipse((x+16, y+4, x+32, y+20), fill=(*rgb, 255))
        d.text((x+58, y), text, font=rmv.font(20), fill="#e2e8f0")
        y += 30
    return Image.alpha_composite(img, panel)


def draw_path(draw, xy, poses, width=3):
    drives, jumps = path_segments(poses)
    for a, b in jumps:
        dashed(draw, [xy(a), xy(b)], (255, 255, 255, 110), 1, 3, 5)
    for run in drives:
        pts = [xy(p[1:3]) for p in run]
        if len(pts) > 1:
            draw.line(pts, fill=(*DRIVEN_RGB, 255), width=width, joint="curve")


def car_marker(draw, xy, pose, scale, wheel_set):
    """The car's outline at a pose: rear axle at the pose, the set's length and width."""
    from robot import car
    x, y, h = pose[1], pose[2], math.radians(pose[3])
    rear, length, half = car.rear_mm(wheel_set), car.length_mm(wheel_set), car.half_width_mm(wheel_set)
    c, s = math.cos(h), math.sin(h)
    corners = [(-rear, -half), (length-rear, -half), (length-rear, half), (-rear, half)]
    pts = [xy((x + a*c - b*s, y + a*s + b*c)) for a, b in corners]
    draw.polygon(pts, fill=(255, 255, 255, 90), outline=(255, 255, 255, 255))
    nose = xy((x + (length-rear)*c, y + (length-rear)*s))
    draw.line([xy((x, y)), nose], fill=(255, 80, 80, 255), width=2)


# ---------------- main ----------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run folder or run id under ~/runs")
    ap.add_argument("--trip", type=int, help="trip number from the list (1 = first)")
    ap.add_argument("--from", dest="t_from", type=float, help="start, t_pi seconds")
    ap.add_argument("--to", dest="t_to", type=float, help="end, t_pi seconds")
    ap.add_argument("--graph", type=Path, default=GRAPH, help="house graph (read only), default the published one")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--out", type=Path, help="output stem: STEM.png and STEM.mp4")
    ap.add_argument("--config", type=Path, default=rmv.CONFIG)
    a = ap.parse_args(argv)
    run = resolve_run(a.run)
    if not (run / "controller.log").exists() or not (run / "bridge.log").exists():
        sys.exit(f"{run}: no controller.log and bridge.log")
    trips = load_trips(run)
    if not trips:
        sys.exit("no go_to_landmark or go_home_trail plan line in controller.log")
    for i, t in enumerate(trips, 1):
        print(f"trip {i}: {t['behaviour']} {t['landmark']}  --from {t['t0']/1000:.1f} --to {t['t1']/1000:.1f}  "
              f"{', '.join(t['ends']) or 'no end line'}{'' if t['route'] else '  (no route/1 record)'}")
    lo = None if a.t_from is None else a.t_from * 1000
    hi = None if a.t_to is None else a.t_to * 1000
    if lo is not None and hi is not None and lo >= hi:
        sys.exit("--from must be before --to")
    if a.trip is not None:
        if not 1 <= a.trip <= len(trips):
            sys.exit(f"--trip must be 1 to {len(trips)}")
        trip = trips[a.trip - 1]
    elif lo is not None or hi is not None:
        inside = [t for t in trips if (lo is None or t["t1"] > lo) and (hi is None or t["t0"] < hi)]
        if not inside:
            sys.exit("no trip between --from and --to")
        trip = inside[0]
    elif len(trips) == 1:
        trip = trips[0]
    else:
        sys.exit("several trips: pick one with --trip N or --from/--to")
    # An explicit window is used as given, not cut to the trip, so video 0:00 is --from, as in render_take.py.
    t0 = int(trip["t0"] if lo is None else lo)
    t1 = int(trip["t1"] if hi is None else hi)
    poses = load_poses(run, t0, t1)
    if not poses:
        sys.exit("no ST pose in that window")

    raw = json.loads(a.graph.expanduser().read_text())
    graph, review = rmv.reviewed(raw)
    cfg = yaml.safe_load(a.config.read_text())
    geo = trip_geometry(trip, raw, poses)
    if geo["target"] is None:
        print(f"warning: landmark {trip['landmark']} is not in {a.graph}: no viewpoint circle")
    meta = json.loads((run / "meta.json").read_text()) if (run / "meta.json").exists() else {}
    with tempfile.TemporaryDirectory() as tmp:
        rmv.render(graph, Path(tmp) / "map", cfg)
        base = Image.open(Path(tmp) / "map" / "04_zones.png").convert("RGBA")
    view = rmv.layout(graph, cfg)
    xy = view["xy"]
    label = "home" if trip["landmark"] == "home" else (geo["target"] or {}).get("label", trip["landmark"])
    title = [f"{trip['behaviour']} to {label}" + ("" if trip["landmark"] == "home" else f" ({trip['landmark']})"),
             f"{run.name}   t_pi {t0/1000:.1f} to {t1/1000:.1f} s",
             f"{trip['plan'].get('start_zone', '?').replace('_', ' ')} to "
             f"{trip['plan'].get('target_zone', '?').replace('_', ' ')}, planned {int(trip['plan']['route_mm'])/1000:.1f} m, "
             f"{len(trip['stages'])} stages",
             "result: " + (", ".join(trip["ends"]) or "?").replace("_", " "),
             f"graph v{raw.get('version')}" + (f", {review['kept']} kept landmarks" if review else "")]
    static = static_layer(base, view, geo, trip, title)

    stem = a.out.expanduser() if a.out else run / "renders" / f"route_{t0/1000:.1f}-{t1/1000:.1f}"
    stem.parent.mkdir(parents=True, exist_ok=True)
    png_path, mp4 = Path(f"{stem}.png"), Path(f"{stem}.mp4")     # not with_suffix: the stem has decimal points
    png = static.copy()
    d = ImageDraw.Draw(png)
    draw_path(d, xy, poses)
    car_marker(d, xy, poses[-1], view["scale"], meta.get("wheels"))
    png.convert("RGB").save(png_path)
    driven = sum(math.dist(p[1:3], q[1:3]) for p, q in zip(poses, poses[1:]) if math.dist(p[1:3], q[1:3]) <= JUMP_MM)
    print(f"trip: {trip['behaviour']} {trip['landmark']}, {len(poses)} ST poses, about {driven/1000:.1f} m driven")
    print(f"png: {png_path}")
    if a.no_video:
        return
    if shutil.which("ffmpeg") is None:
        sys.exit("ffmpeg is not installed (the png is written)")
    ev_t, ev_text = load_events(run)
    w, h = static.size
    enc = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                            "-s", f"{w}x{h}", "-r", f"{a.fps:g}", "-i", "-", "-an", "-c:v", "libx264",
                            "-preset", "veryfast", "-crf", "18", "-pix_fmt", "yuv420p", str(mp4)],
                           stdin=subprocess.PIPE)
    trail = static.copy()             # the driven path so far, drawn once per new ST
    td = ImageDraw.Draw(trail)
    n = int(math.floor((t1 - t0) / 1000 * a.fps)) + 1
    k, shown = 0, []
    f_clock, f_ev = rmv.font(26), rmv.font(22)
    for i in range(n):
        t = t0 + i * 1000 / a.fps
        new = []
        while k < len(poses) and poses[k][0] <= t:
            new.append(poses[k])
            k += 1
        if new:
            draw_path(td, xy, (shown[-1:] + new))
            shown += new
        frame = trail.copy()
        fd = ImageDraw.Draw(frame)
        if shown:
            car_marker(fd, xy, shown[-1], view["scale"], meta.get("wheels"))
        j = max(0, min(len(ev_t), bisect.bisect_right(ev_t, t)) - 1)
        ev = ev_text[j] if ev_t and ev_t[j] <= t and t - ev_t[j] <= EVENT_HOLD_MS else ""
        # under the legend: the map leaves that corner clear
        fd.rounded_rectangle((18, 352, 680, 436), 10, fill=(17, 20, 24, 255), outline=(60, 68, 80, 255))
        fd.text((32, 362), f"t_pi {t/1000:.1f} s    +{(t-t0)/1000:.1f} s", font=f_clock, fill="#ffffff")
        fd.text((32, 400), ev.replace("_", " ")[:56], font=f_ev, fill="#c9d4df")
        enc.stdin.write(frame.convert("RGB").tobytes())
    enc.stdin.close()
    if enc.wait() != 0:
        sys.exit(f"ffmpeg failed writing {mp4}")
    print(f"video: {mp4}  ({w}x{h}, {a.fps:g} fps, {n} frames, {n / a.fps:.1f} s; video 0:00 is t_pi {t0/1000:.3f} s)")


if __name__ == "__main__":
    main()
