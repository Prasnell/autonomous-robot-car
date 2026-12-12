"""Stage 8 tuning and geometry for a landmark search."""
import math
from pathlib import Path

import yaml

from robot import approach, tofcal, wheels

CONFIG = Path(__file__).resolve().parents[1] / "config" / "vision.yaml"
LABEL = "sports ball"
UNTIL_CENTER_MAX_MM = 2000      # docs/protocol.md: UNTIL's ToF threshold, 20 to 2000 (the ESP32 refuses more)


def load():
    cfg = yaml.safe_load(CONFIG.read_text())["find_ball"]
    for key, lo, hi in (("look_deg", 1, 90), ("detect_range_mm", 300, 3000),
                        ("look_s", 0.1, 10), ("wiggle_deg", 1, 45), ("dock_tol_mm", 5, 75),
                        ("ball_diameter_mm", 30, 300), ("level_ratio", 1.05, 2.0), ("level_creep_mm", 50, 400),
                        ("wiggle_min_deg", 1, 45), ("wiggle_landmark_mm", 0, 2000), ("wiggle_margin_mm", 0, 300), ("watch_radius_mm", 0, 10000),
                        ("watch_frames", 1, 30), ("watch_window_s", 0.1, 5), ("watch_conf", 0.0, 1.0),
                        ("line_block_tol_mm", 0, 1000), ("reposition_gap_mm", 300, 1500), ("reposition_max", 0, 5)):
        value = cfg[key]
        if type(value) not in (float, int) or not lo <= value <= hi:
            raise ValueError(f"find_ball.{key} must be between {lo} and {hi}")
    if "celebrate_spin" in cfg:
        raise ValueError("find_ball.celebrate_spin was removed (2026-11-17): the wiggle is the only celebration")
    return cfg


def level_check(cfg=None):
    """({class: diameter mm}, ratio) for robot.vision.fuse's level check: the ball's camera range is trusted only
    when its ground-plane and size ranges agree within the ratio (the car level on one surface)."""
    try:
        cfg = cfg or load()
    except (OSError, KeyError, ValueError):
        return None, None
    return {LABEL: cfg["ball_diameter_mm"]}, cfg["level_ratio"]


def creep_targets(pose, landmark, detect_range_mm):
    """Raw ToF stop distance and odometry cap, both relative to the current heading."""
    excess = math.dist(approach.camera_of(pose), landmark) - detect_range_mm
    tof_to_lens = approach.CAMERA_AHEAD_MM - wheels.TOF_AHEAD_MM     # 15 mm, the chassis (both sensors are on it)
    # The wire protocol caps UNTIL's ToF threshold. Odometry still caps travel at the mapped range.
    raw_stop = min(UNTIL_CENTER_MAX_MM, round(tofcal.raw_for(detect_range_mm + tof_to_lens)))
    return raw_stop, max(0, math.ceil(excess))


# ---------------- the ball's track and the search's choice (2026-11-22, run 20261122-090000-demo) ----------------
CLUSTER_DEG = 6.0               # without a range, sightings this close in odometry-frame bearing are one ball
CLUSTER_MM = 200                # with one, this close on the floor (or CLUSTER_FRAC of the range)
CLUSTER_FRAC = 0.25


def wrap(a):
    return (a + 180) % 360 - 180


def range_mm(obj):
    """Lens to the ball's middle for a range-based decision, or None. The ground plane (or the fused ToF) while the
    level check passes; with the bottom out of view (the ball under 25 cm, the check not made) the size range, which
    the pitch does not enter, before a ToF-only one (run 20261122-090000-demo piano try 3: the ToF read the chair
    behind, 593 to 616, for a ball 227 away by its size). Not level: none (robot/vision.py fuse already dropped the
    ground plane)."""
    if obj.level is False:
        return None
    if obj.ground_mm is not None:
        return obj.ground_mm
    if obj.level is None and obj.size_mm:
        return obj.size_mm
    return obj.dist_mm


class BallTrack:
    """The ball's floor position in the odometry frame (rear axle x, y, gyro heading) from its last sighting with a
    range, so a frame without the ball, or without a range, still has a gap and a bearing from the encoders."""

    def __init__(self):
        self.xy, self.t = None, None

    def see(self, pose, obj, t):
        d = range_mm(obj)
        if pose is None or d is None:
            return False
        self.xy, self.t = approach.tag_xy(pose, d, obj.bearing_deg), t
        return True

    def predict(self, pose, radius_mm, camera_to_front_mm):
        """(gap: front tyres to the ball's near side, bearing from the car's axis) from pose, or None."""
        if self.xy is None or pose is None:
            return None
        cx, cy = approach.camera_of(pose)
        brg = wrap(math.degrees(math.atan2(self.xy[1] - cy, self.xy[0] - cx)) - pose[2])
        return math.dist((cx, cy), self.xy) - radius_mm - camera_to_front_mm, brg


def axle_turn_deg(bearing_deg, cam_range_mm):
    """The pivot (about the rear axle) that puts a floor point on the car's axis, from its camera bearing and range.
    The camera is CAMERA_AHEAD_MM ahead of the axle: for a ball 0.25 m out, 12 deg in the picture is a 7 deg pivot
    (the 2026-11-22 sim overshot by that). No range: the bearing."""
    if cam_range_mm is None:
        return bearing_deg
    b = math.radians(bearing_deg)
    return math.degrees(math.atan2(cam_range_mm * math.sin(b), approach.CAMERA_AHEAD_MM + cam_range_mm * math.cos(b)))


def look_best(hits, pose):
    """One still look's frames with a ball, [(t, obj)], from pose (odometry, still): the ball seen in the most frames
    (then the most confident), as {"t", "obj", "world", "xy", "frames", "conf"}. xy: its floor position when a
    frame had a range (grouping by position: the camera swings 170 mm ahead of the axle in a pivot, so a near ball's
    bearing plus the heading is not one direction); world: the bearing plus the heading."""
    groups = []
    for t, o in hits:
        w = wrap(pose[2] + o.bearing_deg)
        d = range_mm(o)
        xy = None if d is None else approach.tag_xy(pose, d, o.bearing_deg)
        for g in groups:
            if xy is not None and g["xy"] is not None:
                same = math.dist(xy, g["xy"]) <= max(CLUSTER_MM, CLUSTER_FRAC * d)
            else:
                same = abs(wrap(w - g["world"])) <= CLUSTER_DEG
            if same:
                g["ts"].add(t)
                if o.conf > g["conf"] or (g["xy"] is None and xy is not None):
                    g.update(t=t, obj=o, conf=max(o.conf, g["conf"]), world=w, xy=xy or g["xy"])
                break
        else:
            groups.append({"t": t, "obj": o, "conf": o.conf, "world": w, "xy": xy, "ts": {t}})
    if not groups:
        return None
    g = max(groups, key=lambda g: (len(g["ts"]), g["conf"]))
    return {"t": g["t"], "obj": g["obj"], "world": g["world"], "xy": g["xy"], "frames": len(g["ts"]),
            "conf": g["conf"]}


def face_deg(best, pose):
    """The pivot from pose that faces the chosen ball: at its floor position when known (the axis through the rear
    axle and the camera), else its bearing in the odometry frame."""
    if best.get("xy") is not None:
        return wrap(math.degrees(math.atan2(best["xy"][1] - pose[1], best["xy"][0] - pose[0])) - pose[2])
    return wrap(best["world"] - pose[2])


def best_sighting(cands):
    """The search's choice among the looks' bests: most frames, then most confident."""
    return max(cands, key=lambda c: (c["frames"], c["conf"])) if cands else None


# ---------------- 2026-11-23 (run 20261123-090000-demo): the line to the ball, the watch on the way ----------------
def line_blocker(cols, ball_ahead_mm, ball_left_mm, half_width_mm, tol_mm):
    """A ToF hit in the car's corridor to the ball and nearer than it: (ahead, left) of the front centre, else None.
    cols: robot/obstacles.py columns (raw, nearest per column); the ball: its centre from the front centre. Each
    column's hit is taken at the edge of its 7.5 deg zone nearest the line (a zone only says the nearest thing is
    somewhere in it). Run 20261123-090000-demo fireplace: the ToF read 731 ahead and 673 right of a ball 1712 mm out,
    the stone pillar's corner; the straight approach met Tier 0 twice."""
    from robot import obstacles
    reach = math.hypot(ball_ahead_mm, ball_left_mm)
    if reach < 1:
        return None
    ux, uy = ball_ahead_mm / reach, ball_left_mm / reach
    best = None
    for c, d in enumerate(cols):
        if d >= obstacles.FAR_MM:
            continue
        b0 = obstacles.col_bearing(c)
        for b in (b0 - obstacles.ZONE_DEG / 2, b0, b0 + obstacles.ZONE_DEG / 2):
            ax, ay = obstacles._tof_point(d, b)
            along = ax * ux + ay * uy
            across = abs(-ax * uy + ay * ux)
            if 0 < along < reach - tol_mm and across < half_width_mm and (best is None or along < best[0]):
                best = (along, (round(ax), round(ay)))
    return None if best is None else best[1]


class Watch:
    """find_ball's eye on the way (robotd on_objects): a steady ball (frames within window_s, each conf at least
    conf and, with a range, within range_mm) seen with the car where near(pose) says (the landmark's zone, or within
    watch_radius_mm of it). fire(t, obj, pose) once, then it is spent."""

    def __init__(self, cfg, near, fire):
        self.frames, self.window_ms = int(cfg["watch_frames"]), cfg["watch_window_s"] * 1000
        self.conf, self.range_mm = cfg["watch_conf"], cfg["detect_range_mm"]
        self.near, self.fire, self.hits, self.spent = near, fire, [], False

    def frame(self, t, objs, pose):
        if self.spent or pose is None:
            return False
        balls = [o for o in objs if o.cls == LABEL and o.conf >= self.conf
                 and (range_mm(o) is None or range_mm(o) <= self.range_mm)]
        if not balls or not self.near(pose):
            return False
        self.hits = [h for h in self.hits if t - h <= self.window_ms] + [t]
        if len(self.hits) < self.frames:
            return False
        self.spent = True
        self.fire(t, max(balls, key=lambda o: o.conf), pose)
        return True
