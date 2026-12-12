"""follow_path: drive one smooth curve through a few waypoints (demo2, approach C, 2026-10-25).

Claude gives up to WAYPOINTS_MAX waypoints; the Pi blends them into one curve and drives it with streamed VEL and the
usual speed profile (robot/gototag.py): no DRIVE or TURN chained, no stop and go. Tier 0 stays on the ESP32; robotd
ends the path on TIER0, STALL or TIMEOUT for a command it sent, and on the stop op, with a why.

This module is pure logic, like gototag.py: no serial port, no clock of its own. robotd calls FollowPath.step() at
10 Hz with the newest pose; the tests call it on a kinematic car.

Conventions:
  - A waypoint is where the car's FRONT CENTRE (the front tyres, wheels.front_mm() ahead of the rear axle, the pose
    origin: 205 on set B, 212 on set C) should pass: the same reference as every gap and the obstacle distances in
    get_world_state.
  - Frames: "home" (the home-tag frame, x out of its wall) needs a trusted pose; "car" is relative to the car at the
    start: x ahead of the front, y to the left.
  - The curve: a cubic Hermite spline from the front point now through the waypoints, Catmull-Rom tangents, starting
    along the car's heading and ending along the last segment. It must nowhere be tighter than BEND_MIN_RADIUS_MM
    (the ARC limit is 300: under that the inner wheel is too slow to control; a path may bend a little tighter for a
    short stretch, the steering is clamped to MIN_RADIUS_MM and the follower catches up). If the first waypoint is more than PIVOT_ENTER_DEG off
    the heading, the car first pivots toward it with VEL (as go_to_tag does), then the curve starts along that heading.
  - Steering: pure pursuit. The front point is projected on the curve; the target is LOOKAHEAD ahead of that; the rear
    axle steers on the arc through the target (curvature 2 sin(a) / distance). Wheel speeds v (1 -/+ k * half-track),
    the wheel set's half-track while moving read at every step (wheels.moving_half_track_mm(): 175 on set B; on set C
    its pivot half-track 100 over its moving-turn factor 0.40, 250: the omni fronts slide sideways, so with 100 it
    turned about 0.4 of the curve's bend, 2026-12-05). The steering is closed loop on the pose (the gyro heading and
    the encoders), re-aimed every tick; the factor sets its gain right, so the clamp below is a real radius.
  - Speed: the go_to_tag profile on the length left (fast on open floor, creep over the last stretch), capped so the
    outer wheel stays under vmax, never under creep while moving, speed up at most ACCEL_MM_S2.
  - Watch (robotd, about 3 Hz): the ToF grid's column hit points nearer than WATCH_RANGE_MM against the car's outline
    along the next WATCH_AHEAD_MM of the curve; one within WATCH_MM on WATCH_HITS grids in a row stops the car, why
    obstacle. It catches what the plan could not see
    (a box hidden behind another, something put down after the start) when it would brush the car's side, which
    the forward-only Tier 0 does not. A stop, not a swerve (steering around is approach A, designed separately).
  - Ends: arrived (the front within ARRIVE_MM of the last waypoint, or past it), off_path (the front more than
    OFF_PATH_MM from the curve), timeout. robotd adds obstacle, tier0, stall, esp32_timeout, stopped.
"""

import math
from dataclasses import dataclass, field

from robot.gototag import (ACCEL_MM_S2, CREEP_MM_S, LEAD_S, PIVOT_MM_S, VMAX_MM_S, coast_mm,
                           profile_mm_s)
from robot import car, wheels

PERIOD_S = 0.1                          # controller tick, as go_to_tag
WAYPOINTS_MAX = 5
SAMPLE_MM = 10                          # curve sample spacing
MIN_RADIUS_MM = 250                     # the follower's steering clamp; ARC's own limit is 300
BEND_MIN_RADIUS_MM = 350                # plan() refuses a sustained bend (over 200 mm of path) tighter than this
                                        # (decided 2026-10-26: on tighter bends the body cuts well inside the curve)
FIRST_MIN_MM = 150                      # first waypoint at least this far from the front
GAP_MIN_MM = 150                        # waypoints at least this far apart
REACH_MAX_MM = 5000                     # every waypoint within this of the car
PATH_MAX_MM = 6000
LOOKAHEAD_MIN_MM, LOOKAHEAD_MAX_MM, LOOKAHEAD_S = 200, 400, 0.8
ARRIVE_MM = 10                           # plus the coast and one tick of travel
OFF_PATH_MM = 300
PIVOT_ENTER_DEG = 45.0
PIVOT_EXIT_DEG = 6.0
TIMEOUT_EXTRA_MS = 10000
# The outline follows the wheel set on the car (robot/car.py, read at use time): half_width_mm() (B 110, C 107.5),
# rear_x_mm() (B -33, C -48), the front wheels.front_mm() (B 205, C 212). The centre-line distances are half the
# width + a fixed margin, so they follow it: path_rule_mm() (+ 100, the model's rule), clear_min_mm() (+ 80),
# guard_mm() (+ 50). The constants are set B's (210, 190, 160), for the tests and docs that quote them.
CAR_HALF_WIDTH_MM = car.HALF_WIDTH_MM   # set B: pi/config/car.yaml
CAR_REAR_MM = -car.REAR_FROM_AXLE_MM    # set B: the outline, rear axle frame, x -33 to the front, y +/- half width
PATH_RULE_EXTRA_MM = 100                # the model's rule: the centre line half the width + this from every obstacle's
                                        # edges (decided 2026-10-26; never loosened without Prasad)
CLEAR_MIN_EXTRA_MM = 80                 # robotd refuses a path whose centre line comes within half the width + this
                                        # of a listed obstacle's face point or edges: the same numbers the model plans
                                        # from, 20 under its rule for rounding (190 on set B, 187.5 on C)
GUARD_EXTRA_MM = 50                     # robotd refuses a path whose centre line passes within half the width + this
                                        # of an obstacle seen (a backup to the model's rule: ToF points are only good
                                        # to about one zone sideways, 85 mm at 1.3 m, so a stricter guard refuses
                                        # safe paths)
GUARD_MM = CAR_HALF_WIDTH_MM + GUARD_EXTRA_MM
CLEAR_MIN_MM = CAR_HALF_WIDTH_MM + CLEAR_MIN_EXTRA_MM


def half_width_mm():
    return car.half_width_mm()


def rear_x_mm():
    return -car.rear_mm()


def path_rule_mm():
    return half_width_mm() + PATH_RULE_EXTRA_MM


def clear_min_mm():
    return half_width_mm() + CLEAR_MIN_EXTRA_MM


def guard_mm():
    return half_width_mm() + GUARD_EXTRA_MM


OUTLINE_CLEAR_MM = 80                   # robotd refuses a path whose swept outline (the set's body, B 220 x 238,
                                        # along the curve, cutting inside on bends) comes this close to a listed
                                        # obstacle's face point or edges (the model's rule from the centre line is
                                        # 100 from the side on a straight; this leaves a little for rounding)
OUTLINE_GUARD_MM = 50                   # the same for any ToF hit point (a backup, see GUARD_MM)
WATCH_MM = 30                           # while driving: a hit point this close to the outline over the next
WATCH_AHEAD_MM = 700                    # WATCH_AHEAD_MM of the curve (on two GRIDs in a row) stops it, why obstacle
WATCH_RANGE_MM = 600                    # only ToF readings nearer than this: a zone's sideways error is distance x
                                        # tan 3.75 deg, about 40 mm here (85 at 1.3 m would stop planned passes)
WATCH_HITS = 2
SWEEP_DT = 0.1


class PathError(ValueError):
    """The waypoints cannot make a path the car can drive; the message says why and what to change."""


def wrap(a):
    return (a + 180) % 360 - 180


def front_of(pose):
    x, y, h = pose
    H = math.radians(h)
    front = wheels.front_mm()
    return x + front * math.cos(H), y + front * math.sin(H)


def to_home(pose, pts):
    """Car-frame points (x ahead of the front, y left) to the home frame, from pose (the rear axle)."""
    fx, fy = front_of(pose)
    H = math.radians(pose[2])
    c, s = math.cos(H), math.sin(H)
    return [(fx + x * c - y * s, fy + x * s + y * c) for x, y in pts]


def spline(points, heading_deg):
    """Samples [(x, y)] every ~SAMPLE_MM along a Hermite spline through points, leaving points[0] along heading.
    Tangent directions: the heading at the start, the last segment at the end, the direction from the point before to
    the point after in between; on each segment they are scaled by that segment's own length (no overshoot when the
    segments differ a lot in length)."""
    n = len(points)
    dirs = []
    for i in range(n):
        if i == 0:
            H = math.radians(heading_deg)
            d = (math.cos(H), math.sin(H))
        elif i == n - 1:
            d = (points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        else:
            d = (points[i + 1][0] - points[i - 1][0], points[i + 1][1] - points[i - 1][1])
        m = math.hypot(*d) or 1.0
        dirs.append((d[0] / m, d[1] / m))
    out = [points[0]]
    for i in range(n - 1):
        (x0, y0), (x1, y1) = points[i], points[i + 1]
        L = math.dist(points[i], points[i + 1])
        mx0, my0 = dirs[i][0] * L, dirs[i][1] * L
        mx1, my1 = dirs[i + 1][0] * L, dirs[i + 1][1] * L
        k = max(4, int(L / SAMPLE_MM * 1.5))
        for j in range(1, k + 1):
            t = j / k
            h00, h10, h01, h11 = 2 * t ** 3 - 3 * t ** 2 + 1, t ** 3 - 2 * t ** 2 + t, -2 * t ** 3 + 3 * t ** 2, t ** 3 - t ** 2
            out.append((h00 * x0 + h10 * mx0 + h01 * x1 + h11 * mx1, h00 * y0 + h10 * my0 + h01 * y1 + h11 * my1))
    # resample to even spacing
    pts, acc = [out[0]], 0.0
    for a, b in zip(out, out[1:]):
        d = math.dist(a, b)
        acc += d
        if acc >= SAMPLE_MM:
            pts.append(b)
            acc = 0.0
    if pts[-1] != out[-1]:
        pts.append(out[-1])
    return pts


def tightest(pts):
    """(smallest turning radius along the samples, index there), from the heading change over 200 mm (100 mm either
    side), so a short kink in the cubic does not count, a sustained bend does."""
    w = max(1, int(100 / SAMPLE_MM))
    best, at = math.inf, 0
    for i in range(w, len(pts) - w):
        a = math.atan2(pts[i][1] - pts[i - w][1], pts[i][0] - pts[i - w][0])
        b = math.atan2(pts[i + w][1] - pts[i][1], pts[i + w][0] - pts[i][0])
        d = abs(wrap(math.degrees(b - a)))
        if d > 1e-6:
            L = (math.dist(pts[i - w], pts[i]) + math.dist(pts[i], pts[i + w])) / 2
            r = L / math.radians(d)
            if r < best:
                best, at = r, i
    return best, at


def plan(pose, waypoints):
    """Check the waypoints (home frame, front centre) from pose and return (samples, pivot_deg, notes). pivot_deg is
    the turn in place the car makes first (0 when none). Raises PathError."""
    if not 1 <= len(waypoints) <= WAYPOINTS_MAX:
        raise PathError(f"give 1 to {WAYPOINTS_MAX} waypoints")
    x, y, h = pose
    for i, w in enumerate(waypoints):
        if math.dist((x, y), w) > REACH_MAX_MM:
            raise PathError(f"waypoint {i + 1} is over {REACH_MAX_MM / 1000:.0f} m from the car")
    for i, (a, b) in enumerate(zip(waypoints, waypoints[1:])):
        if math.dist(a, b) < GAP_MIN_MM:
            raise PathError(f"waypoints {i + 1} and {i + 2} are under {GAP_MIN_MM} mm apart")
    brg = wrap(math.degrees(math.atan2(waypoints[0][1] - y, waypoints[0][0] - x)) - h)
    pivot = brg if abs(brg) > PIVOT_ENTER_DEG else 0.0
    h1 = h + pivot
    start = front_of((x, y, h1))         # roughly: the pivot is about the rear axle in this estimate
    if math.dist(start, waypoints[0]) < FIRST_MIN_MM:
        raise PathError(f"waypoint 1 is under {FIRST_MIN_MM} mm from the car's front")
    pts = spline([start, *waypoints], h1)
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    if length > PATH_MAX_MM:
        raise PathError(f"the path is {length / 1000:.1f} m long, over {PATH_MAX_MM / 1000:.0f} m")
    r, at = tightest(pts)
    if r < BEND_MIN_RADIUS_MM:
        near = min(range(len(waypoints)), key=lambda i: math.dist(pts[at], waypoints[i]))
        raise PathError(f"the curve near waypoint {near + 1} turns on a radius of {r:.0f} mm, tighter than "
                        f"{BEND_MIN_RADIUS_MM}: spread the waypoints out or add one to ease the bend")
    return pts, pivot, {"length_mm": round(length), "min_radius_mm": None if r == math.inf else round(r)}


def outline_dist(pose, p):
    """Distance from point p to the car's outline at a rear-axle pose (0 inside)."""
    x, y, h = pose
    H = math.radians(h)
    dx, dy = p[0] - x, p[1] - y
    ax, ay = dx * math.cos(H) + dy * math.sin(H), -dx * math.sin(H) + dy * math.cos(H)
    ex = max(rear_x_mm() - ax, 0.0, ax - wheels.front_mm())
    ey = max(abs(ay) - half_width_mm(), 0.0)
    return math.hypot(ex, ey)


def centre_clearance(pts, obstacle_points):
    """(smallest distance from the curve's centre line to any obstacle point, that point), or (inf, None)."""
    best, which = math.inf, None
    for p in obstacle_points:
        for q in pts[::2]:
            d = math.dist(p, q)
            if d < best:
                best, which = d, p
    return best, which


def obstacle_clearances(pts, clusters):
    """{cluster id: (smallest distance from the curve's centre line to its face point or edges, the point)}, for the
    clusters that have home-frame positions (robot/obstacles.py place())."""
    out = {}
    for c in clusters:
        if "x_mm" not in c:
            continue
        names = ("its face", "its left edge", "its right edge")
        cand = list(zip(names, [(c["x_mm"], c["y_mm"]), *map(tuple, c["edges_home"])]))
        d, (name, pt) = min((math.dist(p, q), (n, p)) for n, p in cand for q in pts[::2])
        out[c["id"]] = (round(d), name, pt)
    return out


def outline_clearances(poses, clusters):
    """{cluster id: (smallest distance from the car's outline at any of the poses to its face point or edges, which,
    the point)}, for the clusters that have home-frame positions."""
    out = {}
    for c in clusters:
        if "x_mm" not in c:
            continue
        names = ("its face", "its left edge", "its right edge")
        cand = list(zip(names, [(c["x_mm"], c["y_mm"]), *map(tuple, c["edges_home"])]))
        d, (name, pt) = min((outline_dist(q, p), (n, p)) for n, p in cand for q in poses)
        out[c["id"]] = (round(d), name, pt)
    return out


def planned_sweep(ctl, pose):
    """The rear-axle poses the car's outline passes through on ctl's path from pose, including after its first
    pivot (the pivot is in place, so its sweep starts at the turned heading)."""
    if ctl.swept is not None:
        return [p for _, p in ctl.swept]
    x, y, h = pose
    return [p for _, p in sweep(ctl.waypoints, (x, y, wrap(h + ctl.pivot)), ctl.vmax)]


def clearance(poses, obstacle_points):
    """(smallest distance from the car's outline at any of the poses to any point, that point), or (inf, None)."""
    best, which = math.inf, None
    for p in obstacle_points:
        for q in poses:
            d = outline_dist(q, p)
            if d < best:
                best, which = d, p
    return best, which


def sweep(waypoints, pose, vmax):
    """[(front sample index, rear-axle pose)] the car passes through following the curve from pose, from the same
    controller on a kinematic car: the outline the watch checks, cutting inside on the bends (about 80 mm at a 300 mm
    radius for the rear axle)."""
    f = FollowPath(waypoints, pose, 0, vmax=vmax, swept=False)
    x, y, h = pose
    out, t = [(0, pose)], 0
    ht = wheels.moving_half_track_mm()
    while t < f.timeout_ms:
        d = f.step(t, (x, y, h))
        if d.action != "vel":
            break
        ds = (d.vl + d.vr) / 2 * SWEEP_DT
        dh = math.degrees((d.vr - d.vl) / (2 * ht) * SWEEP_DT)
        mid = math.radians(h + dh / 2)
        x, y, h = x + ds * math.cos(mid), y + ds * math.sin(mid), wrap(h + dh)
        t += int(SWEEP_DT * 1000)
        out.append((f.i, (x, y, h)))
    return out


def ahead(follower, obstacle_points, reach_mm=WATCH_AHEAD_MM):
    """(smallest distance from the outline over the next reach_mm of the follower's curve to any point, that
    point)."""
    if not getattr(follower, "swept", None):
        return math.inf, None
    j = follower.i
    poses = [p for k, p in follower.swept if k >= j and follower.s[k] - follower.s[j] <= reach_mm]
    return clearance(poses, obstacle_points)


@dataclass
class Step:
    action: str                         # vel, stop
    phase: str                          # turn, follow, done
    vl: int = 0
    vr: int = 0
    why: str = None
    rem_mm: float = None
    xtrack_mm: float = None
    curv: float = None
    note: str = ""
    extra: dict = field(default_factory=dict)

    def log_fields(self):
        f = {"action": self.action, "phase": self.phase}
        if self.action == "vel":
            f.update(vl=self.vl, vr=self.vr)
        if self.why:
            f["why"] = self.why
        if self.rem_mm is not None:
            f["rem"] = round(self.rem_mm)
        if self.xtrack_mm is not None:
            f["xt"] = round(self.xtrack_mm)
        if self.curv is not None:
            f["k"] = f"{self.curv * 1000:+.2f}"
        if self.note:
            f["note"] = self.note
        f.update(self.extra)
        return f


class FollowPath:
    def __init__(self, waypoints, pose, t_start, vmax=VMAX_MM_S, swept=True):
        """waypoints: home frame, front centre. pose: (x, y, h) of the rear axle now. Raises PathError. swept: also
        work out the outline's sweep (sweep()), for the watch."""
        self.waypoints = [tuple(map(float, w)) for w in waypoints]
        self.vmax = max(CREEP_MM_S, min(VMAX_MM_S, vmax))
        self.want_sweep = swept
        self.swept = None
        self.pts, self.pivot, self.info = plan(pose, self.waypoints)
        self.phase = "turn" if self.pivot else "follow"
        if not self.pivot:
            self._start()
            if swept:
                self.swept = sweep(self.waypoints, pose, self.vmax)
        # after a pivot the sweep is worked out when the curve starts
        self.t_start = self.t_last = t_start
        self.v = 0.0
        self.vl = self.vr = 0
        self.max_v = self.max_xt = 0.0
        self.end_err = None
        self.timeout_ms = int(self.info["length_mm"] / CREEP_MM_S * 1000 + TIMEOUT_EXTRA_MS)

    def _start(self, pose=None):
        """Index the curve. After a pivot (pose given), plan it again from where the car now stands."""
        if pose is not None:
            self.pts, _, self.info = plan(pose, self.waypoints)
        self.s = [0.0]
        for a, b in zip(self.pts, self.pts[1:]):
            self.s.append(self.s[-1] + math.dist(a, b))
        self.total = self.s[-1]
        self.i = 0

    def _ended(self, why, **kw):
        self.phase = "done"
        self.v, self.vl, self.vr = 0.0, 0, 0
        return Step("stop", "done", why=why, **kw)

    def step(self, now, pose):
        """now: Pi ms. pose: (x, y, h) of the rear axle, as fresh as robotd has it."""
        dt = max(PERIOD_S, (now - self.t_last) / 1000)
        self.t_last = now
        x, y, h = pose
        if now - self.t_start > self.timeout_ms:
            return self._ended("timeout")
        if self.phase == "turn":
            brg = wrap(math.degrees(math.atan2(self.waypoints[0][1] - y, self.waypoints[0][0] - x)) - h)
            if abs(brg) > PIVOT_EXIT_DEG:
                d = 1 if brg > 0 else -1
                self.vl, self.vr = -d * PIVOT_MM_S, d * PIVOT_MM_S
                return Step("vel", "turn", self.vl, self.vr, note=f"pivot, {brg:+.0f} deg to go")
            try:
                self._start(pose)
                if self.want_sweep:
                    self.swept = sweep(self.waypoints, pose, self.vmax)
            except PathError as e:
                return self._ended("bad_path", note=str(e))
            self.phase = "follow"
        fx, fy = front_of(pose)
        # nearest sample at or after the last one (a window, so a crossing path does not jump ahead)
        lo, hi = self.i, min(len(self.pts), self.i + int(600 / SAMPLE_MM))
        j = min(range(lo, hi), key=lambda k: math.dist((fx, fy), self.pts[k]))
        self.i = j
        xt = math.dist((fx, fy), self.pts[j])
        self.max_xt = max(self.max_xt, xt)
        rem = self.total - self.s[j]
        end = self.pts[-1]
        self.end_err = math.dist((fx, fy), end)
        # past the end along the last tangent counts as there
        ex, ey = end[0] - self.pts[-2][0], end[1] - self.pts[-2][1]
        past = (fx - end[0]) * ex + (fy - end[1]) * ey > 0
        v_now = max(self.v, CREEP_MM_S)
        lead = coast_mm(v_now) + v_now * LEAD_S
        if rem <= ARRIVE_MM + lead or (past and j >= len(self.pts) - 3):
            return self._ended("arrived", rem_mm=rem, xtrack_mm=xt)
        if xt > OFF_PATH_MM:
            return self._ended("off_path", rem_mm=rem, xtrack_mm=xt,
                               note=f"the front is {xt:.0f} mm off the path (limit {OFF_PATH_MM})")
        L = max(LOOKAHEAD_MIN_MM, min(LOOKAHEAD_MAX_MM, LOOKAHEAD_S * v_now))
        target_s = self.s[j] + L
        if target_s <= self.total:
            k = next(k for k in range(j, len(self.pts)) if self.s[k] >= target_s)
            tx, ty = self.pts[k]
        else:                           # beyond the end: on along the last tangent
            n = math.hypot(ex, ey) or 1.0
            over = target_s - self.total
            tx, ty = end[0] + ex / n * over, end[1] + ey / n * over
        dx, dy = tx - x, ty - y
        a = math.atan2(dy, dx) - math.radians(h)
        dist = math.hypot(dx, dy)
        curv = 2 * math.sin(a) / max(dist, 1.0)
        curv = max(-1 / MIN_RADIUS_MM, min(1 / MIN_RADIUS_MM, curv))
        ht = wheels.moving_half_track_mm()
        target = min(self.vmax / (1 + abs(curv) * ht), profile_mm_s(rem))
        v = min(target, v_now + ACCEL_MM_S2 * dt)
        v = max(CREEP_MM_S, v)
        self.v = v
        self.max_v = max(self.max_v, v)
        self.vl = int(round(v * (1 - curv * ht)))
        self.vr = int(round(v * (1 + curv * ht)))
        return Step("vel", "follow", self.vl, self.vr, rem_mm=rem, xtrack_mm=xt, curv=curv)

