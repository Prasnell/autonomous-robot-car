"""Reactive go-home, continuous (2026-11-01 evening rework): drive home fast on a streamed VEL with the heading held on
the gyro, go round things decisively and close, pivot only to change direction.

Why: the first version (little spins and short DRIVE legs, same day) stopped between every leg, never went above
slow, and between two tissue boxes 0.55 m apart it went back and forth (backups of 120 mm with the same choice each
time, 300 to 900 remembered points for two boxes, gaps it fits through counted as closed). On wheel set B the body
turns only 12% to 19% of a commanded turn while driving forward and about 100% pivoting (runs 20261101-090000-demo and
-090200-demo), so direction changes are still pivots (TURN, ended on the gyro); small heading errors (under hold_deg)
are steered out while driving.

This module is pure logic: no serial port, no clock of its own, nothing that depends on Claude. robotd's go_home
runner (robotd.py _run_go_home) calls GoHome.step() at 10 Hz with the odometry pose (ST x, y, h: gyro heading,
encoder distance), the newest ToF grid when there is one (5 Hz, grid_hz), the ToF centre reading, the home tag's
position in the odometry frame (from the newest sighting, carried on the odometry while hidden) and executes what it
returns: VEL, TURN, a short back-up, the hand-over to go_to_tag's DOCK final, or a stop with a reason.

How it drives:
  - Memory: ToF zones (rows 0 to 6, two frames agreeing once the car's own travel between them is allowed for)
    become points in the odometry frame, one per cell_mm cell, grouped into obstacles (cells within merge_mm of each
    other: two boxes 0.55 m apart stay two). A zone whose two frames disagree says nothing: it neither adds nor
    erases. A zone that later reads well past a remembered point it covers (two frames agreeing) erases it (that is
    what reopens a gap the first, blurred look closed). Points beyond memory_range_mm, more than memory_behind_mm
    behind the rear axle or seen memory_travel_mm of driving ago are dropped.
  - Corridor: a lane (a heading) is clear for as far as no point lies within half_width_mm + side_margin_mm of its
    centre line. Within the braking zone at the open speed a zone only says an obstacle is somewhere in its 7.5
    degrees, so there a point also counts when it is within zone_blur_deg (seen from the ToF) of that edge, and an
    obstacle counted straight ahead stays counted until near_hold_grids grids in a row see it clear (run
    20261102-090000-demo: a tissue box at the corridor's edge was seen on and off from 1 m and counted only at
    0.4 m, at 420 mm/s). A gap is passable when the car fits through it with side_margin_mm each side.
  - Choice: the clear lane (clear at least decide_mm, less near home) nearest the goal bearing. Under hold_deg off the
    current heading: steer it out while driving, unless straight on is blocked (set B barely turns while moving, so
    steering round an obstacle only crawls into it): then pivot. More: ramp down, one pivot (TURN), drive on. When the goal's lane is
    blocked, the side chosen is kept for that obstacle until it is beside or behind the car (no lane that passes it on
    the other side is taken), so there is no flip-flopping. A pivot whose swept outline (or the ToF under Tier 0's
    threshold mid-spin) would reach a remembered point is not made: the car drives on along the obstacle's edge and
    pivots once it is clear. Nothing clear anywhere in view: pivot search_step_deg toward the side kept (else the
    goal's side) and look; boxed in so it cannot pivot: back up back_mm, once per obstacle (again after back_again_mm
    driven); then a dead end.
  - Never pivot into Tier 0: a pivot waits while the ToF (its nearest zone over all 8 columns, what Tier 0 compares)
    reads under Tier 0's threshold at the pivot's preset + spin_tof_margin_mm; the car backs up first, just enough
    (within the ESP32's 150 mm cap). After a Tier 0 during a pivot it backs up before anything else, and never
    repeats a pivot the same way from the same spot.
  - Speed: by distance, not by a fraction of the trip. Full speed (open_preset, at most robotd's --max-speed) while the
    corridor is clear beyond the braking zone for that speed (decel_mm_s2 down to slow at slow_zone_mm; anything near
    the corridor's edge counts, gaps included, so the car is at slow by slow_zone_mm whatever it decides), then slow,
    creep within creep_zone_mm and while squeezing past something within squeeze_mm of the car's side. Speed up at
    accel_mm_s2. Never stop and go: the only stops are for a pivot, a back-up or the end.
  - Finish: the home tag seen, its gap under handoff_gap_mm, lined up within handoff_bearing_deg and the ToF seeing
    the box face where the camera says: hand over to go_to_tag, still moving, which ends on the DOCK final.

Every tunable number is in pi/config/go_home.yaml (load()); DEFAULTS below are what a missing line means.
"""

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from robot import car, tofcal, wheels
from robot.gototag import CREEP_MM_S, coast_mm
from robot.tags import CAMERA_AHEAD_MM

CONFIG = Path(__file__).resolve().parents[1] / "config" / "go_home.yaml"

PRESET_MM_S = {"creep": 130, "slow": 275, "med": 420, "fast": 555}     # docs/protocol.md, speed presets
CHOICES = {"open_preset": tuple(PRESET_MM_S), "spin_preset": ("creep", "slow"), "spin_near_preset": ("creep", "slow")}

DEFAULTS = {
    # corridor
    "half_width_mm": car.HALF_WIDTH_MM,     # set B's; load() takes the active set's (car.half_width_mm())
    "side_margin_mm": 30, "decide_mm": 900, "view_half_deg": 20,
    "lane_step_deg": 2, "target_mm": 350, "zone_spread_deg": 2.0, "edge_slack_deg": 3.0, "gap_slack_deg": 8.0,
    "zone_blur_deg": 3.75, "near_hold_grids": 3,
    # speed
    "open_preset": "med", "accel_mm_s2": 400, "decel_mm_s2": 120, "slow_zone_mm": 500, "creep_zone_mm": 250,
    "stop_gap_mm": 150, "squeeze_mm": 60, "ramp_down_mm_s2": 1000,
    # heading
    "hold_deg": 8, "steer_mm_s_per_deg": 6, "steer_max_frac": 0.3,
    # turning while moving (off until the wheel inserts: docs/wheel_inserts_check.md)
    "moving_turn_factor": 0.15, "moving_turns": False, "moving_turn_max_deg": 30, "moving_turn_rate_dps": 30,
    # pivots
    "spin_preset": "creep", "spin_near_preset": "creep", "spin_near_mm": 400, "spin_margin_mm": 20,
    "spin_tof_margin_mm": 30, "near_pivot_tof_mm": 300, "near_pivot_side_mm": 15, "near_pivot_extra_deg": 120,
    "pivot_extra_deg": 4, "search_step_deg": 40, "search_max_deg": 360, "back_mm": 120,
    "back_again_mm": 300,
    # memory
    "cell_mm": 30, "merge_mm": 150, "memory_travel_mm": 2000, "memory_range_mm": 1500, "memory_behind_mm": 400,
    "floor_cut_mm": 25, "grid_hz": 5,
    # finish
    "handoff_gap_mm": 800, "handoff_bearing_deg": 6, "face_tol_mm": 150, "blind_stop_mm": 450, "tag_wait_s": 1.5,
    # home not in view at the start
    "find_step_deg": 45, "find_wait_s": 0.8, "find_max_deg": 360, "find_min_step_deg": 15,
    "find_backs_max": 2,
    # give up
    "no_progress_s": 45, "no_progress_mm": 2500, "progress_step_mm": 150, "timeout_s": 180, "tier0_max": 2,
    "say_min_s": 6,
}

# geometry (rear axle frame, mm). The front tyres follow the wheel set (wheels.front_mm(), read at use time: 205 on
# set B, 212 on C); the ToF face is on the chassis.
# The pivot point, the rear-most point and the half-width follow the wheel set too (robot/car.py, at use time):
# pivot_centre_mm(), pivot_ahead_mm(), pivot_est_mm(), car.rear_mm(), car.half_width_mm(). The constants are set B's.
AXLE_MID_MM = car.WHEELBASE_MM / 2                  # the axle midpoint, where a skid-steer pivot ideally turns
PIVOT_AHEAD_MM = AXLE_MID_MM + 20                   # lanes start here: the midpoint + 20 for skid-steer wander
TOF_AHEAD_MM = wheels.TOF_AHEAD_MM                  # 155
REAR_FROM_AXLE_MM = car.REAR_FROM_AXLE_MM           # 33 (set B; car.rear_mm() at use time, C 48)
ZONE_DEG = 7.5
TOF_TILT_DEG = 17.5                                 # docs/measurements.md: tilted up 17 to 18 degrees
TOF_VIEW_DEG = 30.0                                 # the 8 columns' outer edges
ROWS = 7                                            # rows 0 to 6: row 7 sees the floor (IGNORE_BOTTOM_ROWS = 1)
FAR_MM = 4000
CONFIRM_MM, CONFIRM_FRAC = 100, 0.20                # two frames agree on a zone within this
CARVE_MM, CARVE_FRAC, CARVE_EDGE_DEG = 80, 0.15, 0.75
CARVE_Z_MM = 15             # a row's height at the point may be this much over the height it was seen at (row heights
                            # shift with distance: the bottom row saw a gap's inner face at 97 mm from 1.05 m, 99 from 0.98)
EDGE_MM = 150                       # a zone whose neighbour reads this much further sees an obstacle's edge
TOF_C_MAX_MM = 450          # the TOF line's centre (columns 2 to 5, +/-15 deg) stays inside the corridor under this
T0_HARD_MM = 150                                    # docs/protocol.md: Tier 0 = 150 + coast(v) + v x latency
T0_LATENCY_MS_OLD = 150                             # the latency of fw before 2.4.2, whose HELLO has no t0lat=
BACK_CAP_MM = 150                                   # docs/protocol.md: the ESP32 caps a backward DRIVE at this
BACK_MIN_MM = 50                                    # a back-up shorter than this is not worth a command
SAME_SPOT_MM = 40                                   # a pivot that hit Tier 0 is not tried the same way within this
PRE_BACKS_MAX = 2                                   # back-ups for a pivot in a row without driving forward in between
TURN_CORR_FRAC = 0.20                               # config.h DRIVE_TRACK_MAX_FRAC: TURN's drift correction cap
PIVOT_BACK_MARGIN_MM = 30                           # a back-up for a pivot clears the ToF to the threshold + this


def load(path=CONFIG):
    """The tuning: DEFAULTS overridden by the yaml. Raises ValueError on an unknown key or a bad value."""
    cfg = dict(DEFAULTS)
    cfg["half_width_mm"] = car.half_width_mm()      # the wheel set on the car now (B 110, C 107.5) unless the yaml says
    try:
        got = yaml.safe_load(Path(path).read_text()) or {}
    except OSError:
        got = {}
    for k, v in got.items():
        if k not in DEFAULTS:
            raise ValueError(f"go_home.yaml: unknown setting {k!r}")
        if k in CHOICES:
            if v not in CHOICES[k]:
                raise ValueError(f"go_home.yaml: {k} must be one of {CHOICES[k]}")
        elif isinstance(DEFAULTS[k], bool):
            if not isinstance(v, bool):
                raise ValueError(f"go_home.yaml: {k} must be true or false")
        elif isinstance(v, bool) or not isinstance(v, (int, float)) or v < 0:
            raise ValueError(f"go_home.yaml: {k} must be a number >= 0")
        cfg[k] = v
    if cfg["creep_zone_mm"] > cfg["slow_zone_mm"]:
        raise ValueError("go_home.yaml: creep_zone_mm must not be more than slow_zone_mm")
    return cfg


def wrap(a):
    return (a + 180) % 360 - 180


def col_bearing(c):
    return (3.5 - c) * ZONE_DEG


def row_elev(r):
    return TOF_TILT_DEG + 30.0 - (r + 0.5) * ZONE_DEG


def tier0_mm(v, latency_ms=T0_LATENCY_MS_OLD):
    """The ESP32's speed-scaled Tier 0 threshold (raw ToF mm) for a wheel speed v (docs/protocol.md). latency_ms:
    the firmware's TIER0_LATENCY_MS, from HELLO t0lat= (fw 2.4.2 on). fw 2.4.6: plus the wheel set's extra (HELLO
    t0x=), and coast_mm() carries its slide (HELLO slide=); both 0 on sets A and B. v is clamped to fast, as motors.cpp
    tier0ScaledMm does."""
    v = min(v, PRESET_MM_S["fast"])
    return T0_HARD_MM + wheels.tier0_extra_mm() + coast_mm(v) + v * latency_ms / 1000


def pivot_tier0_mm(preset, latency_ms=T0_LATENCY_MS_OLD):
    """The ESP32's Tier 0 threshold (raw ToF mm) during a TURN at preset, mirrored from the firmware. motion.cpp
    motionTier0 gives tier0ScaledMm (motors.cpp) v = the faster of the measured forward wheel (rlSpeed / rrSpeed) and
    the commanded one (tgtL / tgtR), clamped to fast; the threshold is HARD_STOP_MM + the set's extra (HELLO t0x=) +
    wheelStopMm(v) (the coast table + the set's slide, HELLO slide=) + v x TIER0_LATENCY_MS (HELLO t0lat=): tier0_mm().
    In a pivot one rear wheel always goes forward, so Tier 0 is live for the whole TURN. The commanded wheel is the
    preset plus TURN's drift correction (at most DRIVE_TRACK_MAX_FRAC, 20%); the measured one overshoots the preset at
    the start, by the set's pivot_overshoot_mm_s (wheels.yaml; set C 120: creep pivots peak near 250 mm/s, run
    20261207-090000-demo fired at t0=237). v is the larger of the two. Uncalibrated sets are not covered: the ESP32
    refuses TURN on them (REJ uncalibrated)."""
    p = PRESET_MM_S[preset]
    v = min(max(p * (1 + TURN_CORR_FRAC), p + wheels.pivot_overshoot_mm_s()), PRESET_MM_S["fast"])
    return tier0_mm(v, latency_ms)


def pivot_back_mm(thr, near):
    """A back-up (mm, within BACK_MIN_MM to the ESP32's BACK_CAP_MM) that clears a ToF reading near to thr (raw mm)
    in one go: what is missing + PIVOT_BACK_MARGIN_MM + the slide fw 2.4.6 brakes early for (wheels.back_slide_mm: set
    C 8 at creep on 2.4.6; 0 on sets A and B, and on 2.4.7, whose backward DRIVE stops on the coast alone). robotd and
    go_home size every pivot back-up here."""
    need = thr - near + PIVOT_BACK_MARGIN_MM + wheels.back_slide_mm(PRESET_MM_S["creep"])
    return max(BACK_MIN_MM, min(BACK_CAP_MM, need))


def far_side(tof, cfg, near_tof=None):
    """+1 (left) or -1 (right): the side whose ToF columns read farther (TOF l against r, the latest reading tof), when
    the pivot starts near something (the nearest zone under near_pivot_tof_mm in near_tof, default tof; pass the reading
    from before a back-up: leaving a dock) and l and r differ by near_pivot_side_mm or more. Else 0: no preference."""
    near_tof = near_tof or tof
    if not tof or not near_tof or min(near_tof["l"], near_tof["r"]) >= cfg["near_pivot_tof_mm"]:
        return 0
    d = tof["l"] - tof["r"]
    return 0 if abs(d) < cfg["near_pivot_side_mm"] else (1 if d > 0 else -1)


def near_pivot_deg(deg, tof, cfg, near_tof=None, long_max_deg=270):
    """A pivot of deg (positive left) where the plan allows either direction: the long way round (deg -/+ 360) when
    far_side() points the other way, the long way is at most long_max_deg and costs at most near_pivot_extra_deg more
    than deg. deg as given otherwise."""
    side = far_side(tof, cfg, near_tof)
    if not deg or side == 0 or (side > 0) == (deg > 0):
        return deg
    alt = deg - math.copysign(360, deg)
    if abs(alt) > long_max_deg or abs(alt) - abs(deg) > cfg["near_pivot_extra_deg"]:
        return deg
    return alt


def pivot_of(pose):
    x, y, h = pose
    H = math.radians(h)
    p = pivot_ahead_mm()
    return x + p * math.cos(H), y + p * math.sin(H)


def camera_of(pose):
    x, y, h = pose
    H = math.radians(h)
    return x + CAMERA_AHEAD_MM * math.cos(H), y + CAMERA_AHEAD_MM * math.sin(H)


def tag_xy(pose, dist_mm, bearing_deg):
    """The tag in the odometry frame from a sighting taken at pose."""
    cx, cy = camera_of(pose)
    a = math.radians(pose[2] + bearing_deg)
    return cx + dist_mm * math.cos(a), cy + dist_mm * math.sin(a)


def goal_of(pose, tag):
    """(bearing from the turning point, degrees CCW relative to the heading; front gap to the tag, mm)."""
    px, py = pivot_of(pose)
    b = wrap(math.degrees(math.atan2(tag[1] - py, tag[0] - px)) - pose[2])
    cx, cy = camera_of(pose)
    return b, math.dist((cx, cy), tag) - wheels.camera_to_front_mm()


def confirm(prev, grid, shift=None, carve=None):
    """The zones two frames agree on (the further reading); a zone they disagree on is None (unknown: it neither adds
    a point nor erases one). A single-frame dip is ignored. shift[i]: how much nearer the car's own travel between
    the frames brings a still thing in zone i (mm); it comes off the earlier reading first. Without it, at 420 mm/s
    two grids 0.3 s apart differ by about 126 mm and every zone under about 0.5 m failed (run 20261102-090000-demo:
    the failed zones read far and erased the box the car was driving at). carve: a list filled per zone with the
    reading that may erase remembered points: the agreed one, or for a zone the frames disagree on the further of
    the two (that is what reopens a gap the first, blurred look closed)."""
    if prev is None:
        return list(grid)
    out = []
    for i, (a, b) in enumerate(zip(prev, grid)):
        a, b = a or FAR_MM, b or FAR_MM
        if a < FAR_MM and shift is not None:
            a = max(0.0, a - shift[i])
        ok = abs(a - b) <= max(CONFIRM_MM, CONFIRM_FRAC * min(a, b))
        out.append(max(a, b) if ok else None)
        if carve is not None:
            carve.append(max(a, b))
    return out


def local(pose, q, ahead=0.0):
    """q in the car frame: (along the heading from a point `ahead` mm ahead of the rear axle, to the left)."""
    x, y, h = pose
    H = math.radians(h)
    c, s = math.cos(H), math.sin(H)
    dx, dy = q[0] - x - ahead * c, q[1] - y - ahead * s
    return dx * c + dy * s, -dx * s + dy * c


PIVOT_EST_MM = AXLE_MID_MM / 2      # where a pivot is taken to turn for the lanes (between the rear axle and the midpoint)


def pivot_centre_mm():
    """Where the wheel set on the car pivots, ahead of the rear axle: set B the axle midpoint (86), C the rear axle."""
    return car.pivot_ahead_mm()


def pivot_ahead_mm():
    """Lanes start here: the set's pivot centre + 20 for wander (B 106, C 20)."""
    return pivot_centre_mm() + 20


def pivot_est_mm():
    """Where a pivot is taken to turn for the lanes: halfway to the set's pivot centre (B 43; C 0, the rear axle)."""
    return pivot_centre_mm() / 2


def after_pivot(pose, rel):
    """The rear-axle pose after a pivot of rel degrees about pivot_est_mm() ahead of the rear axle."""
    if not rel:
        return pose
    x, y, h = pose
    H, H2 = math.radians(h), math.radians(h + rel)
    e = pivot_est_mm()
    cx, cy = x + e * math.cos(H), y + e * math.sin(H)
    return cx - e * math.cos(H2), cy - e * math.sin(H2), h + rel


def body_dist(a, l):
    """Distance from a car-frame point (a along from the rear axle, l left) to the car's outline, negative inside."""
    dx = max(-car.rear_mm() - a, a - wheels.front_mm())
    dy = abs(l) - car.half_width_mm()
    if dx <= 0 and dy <= 0:
        return max(dx, dy)
    return math.hypot(max(dx, 0.0), max(dy, 0.0))


@dataclass
class Decision:
    kind: str                       # vel, turn, back, handoff, wait, stop
    vl: int = 0
    vr: int = 0
    deg: float = 0.0                # turn: relative, CCW positive
    preset: str = "creep"
    mm: int = 0                     # back
    why: str = None                 # stop: the reason; turn: look, lane, search, align, find
    oid: int = None                 # back: the obstacle backed away from
    say: tuple = None               # (key, text): a short spoken event
    log: dict = field(default_factory=dict)


class Memory:
    """What the ToF has seen, in the odometry frame: one point per cell, grouped into obstacles."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.cells = {}             # (ix, iy) -> [x, y, z_seen, odo when last seen, edge, range seen from (ToF, mm)]
        self.label = {}             # (ix, iy) -> obstacle id
        self.next_id = 1
        self.prev_grid = None
        self.prev_tof = None        # (x, y) of the ToF when prev_grid was taken

    def observe(self, grid, pose, odo, pair=True):
        """A ToF grid taken at pose; pair: confirm it against the previous grid. Returns zones added."""
        x, y, h = pose
        H = math.radians(h)
        ox, oy = x + TOF_AHEAD_MM * math.cos(H), y + TOF_AHEAD_MM * math.sin(H)
        shift = None
        if pair and self.prev_grid is not None and self.prev_tof is not None:
            dx, dy = ox - self.prev_tof[0], oy - self.prev_tof[1]
            shift = []
            for r in range(8):
                ce = math.cos(math.radians(row_elev(r))) if r < ROWS else 1.0
                for c in range(8):
                    a = H + math.radians(col_bearing(c))
                    shift.append((dx * math.cos(a) + dy * math.sin(a)) * ce)
        cv = []
        g = confirm(self.prev_grid, grid, shift, cv) if pair else list(grid)
        if not pair or len(cv) != len(g):
            cv = list(g)
        self.prev_grid, self.prev_tof = list(grid), (ox, oy)
        cfg = self.cfg
        tof_h = wheels.tof_height_mm()
        horiz = [[None] * 8 for _ in range(ROWS)]       # what adds points: None where the frames disagree
        far = [[FAR_MM] * 8 for _ in range(ROWS)]       # what erases them
        for r in range(ROWS):
            e = math.radians(row_elev(r))
            for c in range(8):
                d = cv[r * 8 + c] or FAR_MM
                far[r][c] = FAR_MM if d >= FAR_MM else tofcal.correct(d) * math.cos(e)
                d = g[r * 8 + c]
                if d is None:
                    continue                    # the two frames disagree: adds nothing
                d = d or FAR_MM
                horiz[r][c] = FAR_MM if d >= FAR_MM else tofcal.correct(d) * math.cos(e)
        self._carve(ox, oy, h, far, tof_h)
        n, cell, s = 0, cfg["cell_mm"], cfg["zone_spread_deg"]
        for r in range(ROWS):
            t = math.tan(math.radians(row_elev(r)))
            for c in range(8):
                d = horiz[r][c]
                if d is None or d >= FAR_MM or d > cfg["memory_range_mm"]:
                    continue
                z = tof_h + d * t
                if z < cfg["floor_cut_mm"]:
                    continue
                n += 1
                # an edge zone (a neighbour reads well past it): the edge is somewhere in its 7.5 deg, so its points
                # go only from the centre toward the obstacle's side, and they are marked edge (edge_slack_deg)
                left_far = c > 0 and (horiz[r][c - 1] or 0) > d + EDGE_MM
                right_far = c < 7 and (horiz[r][c + 1] or 0) > d + EDGE_MM
                if left_far and right_far:
                    subs = (0.0,)
                elif left_far:
                    subs = (0.0, -s / 2, -s)
                elif right_far:
                    subs = (0.0, s / 2, s)
                else:
                    subs = (-s, -s / 2, 0.0, s / 2, s)
                edge = left_far or right_far
                for sub in subs:
                    a = H + math.radians(col_bearing(c) + sub)
                    px, py = ox + d * math.cos(a), oy + d * math.sin(a)
                    k = (int(px // cell), int(py // cell))
                    old = self.cells.get(k)
                    self.cells[k] = [px, py, max(z, old[2]) if old else z, odo, edge and (old is None or old[4]), d]
        self._prune(pose, odo)
        self._group()
        return n

    def _carve(self, ox, oy, h, horiz, tof_h):
        """Points a zone now sees well past are not there (a blurred first look, or a thing moved): the point lies
        inside the zone's cone, the zone's row would see it at a height it was seen at, and the zone reads more than
        CARVE_MM (or CARVE_FRAC) beyond it."""
        cfg = self.cfg
        gone = []
        for k, p in self.cells.items():
            d = math.dist((ox, oy), p[:2])
            if d < 150:
                continue
            b = wrap(math.degrees(math.atan2(p[1] - oy, p[0] - ox)) - h)
            c = int(math.floor(3.5 - b / ZONE_DEG + 0.5))
            if not 0 <= c <= 7 or abs(b - col_bearing(c)) > ZONE_DEG / 2 - CARVE_EDGE_DEG:
                continue
            for r in range(ROWS):
                z = tof_h + d * math.tan(math.radians(row_elev(r)))
                if cfg["floor_cut_mm"] <= z <= p[2] + CARVE_Z_MM and horiz[r][c] > d + max(CARVE_MM, CARVE_FRAC * d):
                    gone.append(k)
                    break
        for k in gone:
            del self.cells[k]

    def _prune(self, pose, odo):
        cfg = self.cfg
        px, py = pivot_of(pose)
        drop = [k for k, p in self.cells.items()
                if odo - p[3] > cfg["memory_travel_mm"] or math.dist((px, py), p[:2]) > cfg["memory_range_mm"]
                or local(pose, p)[0] < -cfg["memory_behind_mm"]]
        for k in drop:
            del self.cells[k]

    def _group(self):
        """Obstacles: cells within merge_mm of each other (union-find over a merge_mm bucket grid). Each keeps the
        id of the old obstacle it shares most cells with."""
        m = self.cfg["merge_mm"]
        keys = list(self.cells)
        parent = {k: k for k in keys}

        def find(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k

        buckets = {}
        for k in keys:
            p = self.cells[k]
            buckets.setdefault((int(p[0] // m), int(p[1] // m)), []).append(k)
        for (bx, by), ks in buckets.items():
            near = [q for dx in (-1, 0, 1) for dy in (-1, 0, 1) for q in buckets.get((bx + dx, by + dy), ())]
            for a in ks:
                pa = self.cells[a]
                for b in near:
                    if a < b and math.dist(pa[:2], self.cells[b][:2]) <= m:
                        ra, rb = find(a), find(b)
                        if ra != rb:
                            parent[ra] = rb
        groups = {}
        for k in keys:
            groups.setdefault(find(k), []).append(k)
        label, used = {}, set()
        for ks in sorted(groups.values(), key=len, reverse=True):
            votes = {}
            for k in ks:
                if k in self.label:
                    votes[self.label[k]] = votes.get(self.label[k], 0) + 1
            cand = [i for i in sorted(votes, key=lambda i: -votes[i]) if i not in used]
            oid = cand[0] if cand else self.next_id
            if not cand:
                self.next_id += 1
            used.add(oid)
            for k in ks:
                label[k] = oid
        self.label = label

    def points(self, tag=None, target_mm=0):
        """[(x, y, obstacle id, edge, range seen from)], without the home box itself (within target_mm of the
        tag). The range is how far the ToF was when it last saw the cell: its smear in mm stays that of then."""
        return [(p[0], p[1], self.label.get(k, 0), p[4], p[5] if len(p) > 5 else None) for k, p in self.cells.items()
                if tag is None or math.dist(p[:2], tag) >= target_mm]

    def obstacles(self):
        return len(set(self.label.values()))


class GoHome:
    def __init__(self, cfg=None, vmax=PRESET_MM_S["slow"], t0_latency_ms=T0_LATENCY_MS_OLD, point_goal=False):
        self.cfg = cfg or load()
        self.point_goal = point_goal  # navigation owns arrival; retain obstacle avoidance without tag finish
        # point_goal only: the gap is the rear axle's distance to the goal (navigation's one reference for every
        # check); goal_slow: slow down to stop on it (a final viewpoint); corridor: (a, b, half_mm), a direct drive's
        # straight line, left only going round something on the side kept, inside the ToF's view (off_corridor)
        self.goal_slow = False
        self.corridor = None
        self.t0_latency_ms = t0_latency_ms
        self.vopen = max(CREEP_MM_S, min(PRESET_MM_S[self.cfg["open_preset"]], vmax))
        self.mem = Memory(self.cfg)
        self.odo = 0.0              # distance driven (mm)
        self.last_pose = None
        self.t = None
        self.v = 0.0                # commanded forward speed
        self.max_v = 0.0
        self.commit = None          # {"id": obstacle, "side": left|right}: the side kept round that obstacle
        self.commit_next = None     # the side chosen this tick, kept once a pivot (or steering) starts it
        self.backed = {}            # obstacle id -> odometry at its back-up (once each, again after back_again_mm)
        self.pending = None         # a pivot waiting for the car to slow down: (deg, why, say)
        self.search_dir, self.searched = 0, 0.0
        self.search_odo = None      # odo at the first search pivot: the search ends only after 150 mm of driving
        self.aligns = 0
        self.caps = 0               # TURNs in a row that ended on the ESP32's wheel travel cap
        self.last_pivot = None      # (degrees, odo at the end): no pivot straight back without driving in between
        self.goal_free = None
        self.reach = self.brake_zone(self.vopen)    # the braking zone at the open speed: where zone_blur_deg counts
        self.held = {}              # obstacle id -> {"pts": its points counted straight ahead, "clear": grids since}
        self.tof_min = None         # the ToF's nearest zone over all 8 columns (raw mm, fresh), what Tier 0 compares
        self.standing = True
        self.must_back = False      # a Tier 0 during a pivot: back up before anything else
        self.failed = []            # [(turning point x, y, sign)]: pivots that hit Tier 0
        self.pre_backs = 0          # back-ups for a pivot since the car last drove forward
        self.back_why = None
        self.back_odo = 0.0         # odo at the last back-up for a pivot
        self.n = {"pivots": 0, "searches": 0, "backups": 0, "edge_follows": 0, "tier0": 0, "turn_caps": 0,
                  "pivot_backs": 0}

    # ---------------- inputs ----------------
    def _odo(self, pose):
        if self.last_pose is not None:
            self.odo += math.dist(pose[:2], self.last_pose[:2])
        self.last_pose = pose

    def look(self, g1, g2, pose):
        """Standing still: two grids, the second confirmed against the first."""
        self._odo(pose)
        self.mem.prev_grid = g1
        self.mem.observe(g2, pose, self.odo)

    def turned(self, deg, capped=False):
        """A TURN ended (deg: the gyro's measured angle). capped: EVT TIMEOUT on the wheel travel cap."""
        self.v = 0.0
        self.n["pivots"] += 1
        self.last_pivot = (deg, self.odo)
        if self.search_dir:
            self.searched += abs(deg)
        if capped:
            self.n["turn_caps"] += 1
            self.caps += 1
        else:
            self.caps = 0

    def may_back(self, oid):
        """Not yet backed from this obstacle, or driven back_again_mm since that back-up."""
        return oid not in self.backed or self.odo - self.backed[oid] >= self.cfg["back_again_mm"]

    def backed_up(self, oid):
        self.v = 0.0
        if self.back_why in ("pivot_clear", "after_tier0"):
            self.pre_backs += 1
            self.back_odo = self.odo
            self.n["pivot_backs"] += 1
            self.must_back = False
        elif oid is not None:
            self.backed[oid] = self.odo
        self.back_why = None
        self.n["backups"] += 1

    def tier0(self, turn_deg=None):
        """Tier 0 stopped the car; turn_deg: the pivot it stopped (its commanded degrees), None for a VEL."""
        self.v = 0.0
        self.pending = None
        self.n["tier0"] += 1
        if turn_deg and self.last_pose is not None:
            self.must_back = True
            self.failed.append((*pivot_of(self.last_pose), 1 if turn_deg > 0 else -1))

    # ---------------- geometry ----------------
    def lane_gap(self, pose, rel, half_w, pts, gaps_too=False):
        return self.lane(pose, rel, half_w, pts, gaps_too)[0]

    def blur_mm(self, a):
        """How far outside a lane's edge a point a mm ahead of the rear axle still counts (zone_blur_deg seen from the
        ToF), within the braking zone at the open speed; 0 beyond it."""
        if a - wheels.front_mm() > self.reach:
            return 0.0
        return math.tan(math.radians(self.cfg["zone_blur_deg"])) * max(0.0, a - TOF_AHEAD_MM)

    def lane(self, pose, rel, half_w, pts, gaps_too=False, hits=None):
        """Free gap (front tyres to the nearest point) along a lane turned rel degrees, seen from where the car will
        be after that pivot (after_pivot), so a lane looks the same before and after the turn. Ahead of the front
        tyres a point blocks within half_w of the centre line, plus blur_mm within the braking zone; beside the body
        only within the car's own width (+5): the margin is for what is ahead, a box already alongside is being
        passed. gaps_too: blur points in a gap as well (for the speed; the lane choice judges a gap up close).
        hits: a dict filled with obstacle id -> [points] that block, not counting points in a gap."""
        p = after_pivot(pose, rel)
        hard = min(half_w, self.cfg["half_width_mm"] + 5)
        slack = math.tan(math.radians(self.cfg["edge_slack_deg"]))
        gslack = math.tan(math.radians(self.cfg["gap_slack_deg"]))
        ahead, body, side = [], [], []
        cell = self.cfg["cell_mm"]
        front, rear = wheels.front_mm(), car.rear_mm()
        for q in pts:
            a, l = local(p, q)
            if a >= front - 30:
                if abs(l) < half_w + 60 + self.blur_mm(a):
                    ahead.append((a, l, q[3], q))
            elif a >= -rear:
                if abs(l) < half_w + 60:
                    side.append((a, l, q[2]))
                if abs(l) < hard:
                    body.append((a, l, q))
        for a, l, q in body:
            # in a gap (something on the other side at about the same place) a point keeps the doubt of the look
            # that placed it, as ahead; anything else beside the body is there
            seen = q[4] if len(q) > 4 and q[4] is not None else 0.0
            near = side + [(x[0], x[1], x[3][2]) for x in ahead]
            hole = not any(abs(a3 - a) < 200 and abs(l3) < cell for a3, l3, _ in near)
            if any(l * l2 < 0 and abs(a2 - a) < 200 and (o2 != q[2] or hole) for a2, l2, o2 in near):
                if abs(l) >= hard - gslack * seen:
                    continue
            return 0.0, (q[0], q[1], "body")
        best, bq = math.inf, None
        for a, l, edge, q in ahead:
            blur = self.blur_mm(a)
            if abs(l) >= half_w + blur:
                continue
            # a gap (another obstacle on the other side of the lane at about the same range): a point's true place may be up to
            # gap_slack_deg further out, judged up close. Within the braking zone anything else near the edge counts
            # (blur); beyond it an obstacle's edge gets edge_slack_deg the other way.
            # something on the other side, and either a different obstacle or nothing within cell_mm of the centre
            # line at that range (a blurred look can merge a gap's sides into one obstacle; one box straddling the
            # lane leaves cells all across it, so it is not a gap)
            hole = not any(abs(a3 - a) < 200 and abs(l3) < cell for a3, l3, *_ in ahead)
            gap = any(l * l2 < 0 and abs(a2 - a) < 200 and (q2[2] != q[2] or hole) for a2, l2, _, q2 in ahead)
            if gap and not gaps_too:
                # the smear of the look that placed it: a point seen from 1 m keeps that doubt up close, where no
                # zone can read past it any more (each one's smear touches the gap's sides)
                seen = q[4] if len(q) > 4 and q[4] is not None else 0.0
                w_eff = half_w - gslack * max(0.0, a - TOF_AHEAD_MM, seen)
            elif blur > 0:
                w_eff = half_w + blur
            else:
                w_eff = half_w - (slack if edge else 0.0) * max(0.0, a - TOF_AHEAD_MM)
            if abs(l) < w_eff:
                g = max(0.0, a - front)
                if hits is not None and not gap:     # a gap is judged up close: never held
                    hits.setdefault(q[2], []).append(q)
                if g < best:
                    best, bq = g, (q[0], q[1], f"l{l:+.0f}{'e' if edge else ''}{'g' if gap else ''}"
                                               f"{'b' if abs(l) >= half_w else ''}")
        return best, bq

    def side_near(self, pose, rel, length, pts):
        """(left, right): the nearest point's distance from a lane's centre line on each side, beside the car and
        over its first length mm."""
        px, py = pivot_of(pose)
        a = math.radians(pose[2] + rel)
        ux, uy = math.cos(a), math.sin(a)
        best = [math.inf, math.inf]
        pa = pivot_ahead_mm()
        for qx, qy, *_ in pts:
            dx, dy = qx - px, qy - py
            along = dx * ux + dy * uy
            if -pa <= along <= wheels.front_mm() - pa + length:
                lat = -dx * uy + dy * ux
                i = 0 if lat > 0 else 1
                best[i] = min(best[i], abs(lat))
        return tuple(best)

    def wrong_side(self, pose, rel, pts):
        """Committed round an obstacle: a lane that would pass it on the other side (a point of it ahead of the
        turning point on the lane's committed side)."""
        if self.commit is None:
            return False
        px, py = pivot_of(pose)
        a = math.radians(pose[2] + rel)
        ux, uy = math.cos(a), math.sin(a)
        sgn = 1 if self.commit["side"] == "left" else -1     # going round on the left keeps it on the right
        wrong = right = False
        for qx, qy, oid, *_ in pts:
            if oid != self.commit["id"]:
                continue
            dx, dy = qx - px, qy - py
            if dx * ux + dy * uy > 0:
                if sgn * (-dx * uy + dy * ux) > 0:
                    wrong = True
                else:
                    right = True
        return wrong and not right          # some on both sides: through a gap in it, not round the other side

    def off_corridor(self, pose, rel, length):
        """A direct drive (self.corridor set): True when a lane turned rel degrees would take the turning point,
        length mm on, outside the corridor and further from the line than now. Allowed out only going round
        something on the side kept (the side committed; before a commitment the lane's side becomes it) and only
        within view_half_deg, where the ToF has just seen the lane clear."""
        if self.corridor is None:
            return False
        (ax, ay), (bx, by), half = self.corridor
        d = math.hypot(bx - ax, by - ay)
        if d < 1:
            return False

        def lat(x, y):
            return ((bx - ax) * (y - ay) - (by - ay) * (x - ax)) / d
        px, py = pivot_of(pose)
        a = math.radians(pose[2] + rel)
        end = lat(px + length * math.cos(a), py + length * math.sin(a))
        if abs(end) <= half or abs(end) < abs(lat(px, py)):
            return False
        if abs(rel) > self.cfg["view_half_deg"]:
            return True
        return self.commit is not None and self.commit["side"] != ("left" if end > 0 else "right")

    def sweep_block(self, pose, deg, pts, preset):
        """The first remembered point a pivot of deg would bring within spin_margin_mm of the car's outline (about
        the rear axle or the set's pivot centre: a skid-steer set B turns somewhere between the rear axle and the axle
        midpoint, set C about the rear axle; the outline is the set's, car.rear_mm() and half_width_mm()), or that
        the ToF would see under Tier 0's threshold mid-spin. A point already that close blocks only if the pivot brings
        it closer. None if clear."""
        cfg = self.cfg
        m = cfg["spin_margin_mm"]
        t0 = self.pivot_t0(preset)
        steps = max(1, int(math.ceil(abs(deg) / 5)))
        x, y, h = pose
        near = [q for q in pts if math.dist((x, y), q[:2]) < 600]
        for q in near:
            for centre in sorted({0.0, pivot_centre_mm()}):     # set C turns about the rear axle only
                a0, l0 = local(pose, q, centre)
                d0 = body_dist(a0 + centre, l0)
                for i in range(1, steps + 1):
                    r = math.radians(-deg * i / steps)         # the car turns deg: the point turns -deg about the centre
                    a = a0 * math.cos(r) - l0 * math.sin(r)
                    l = a0 * math.sin(r) + l0 * math.cos(r)
                    d = body_dist(a + centre, l)
                    if d < m and d < d0 - 1:
                        return q
                    ta, tl = a + centre - TOF_AHEAD_MM, l
                    # the ESP32 compares the raw reading, which is short: the true distance as the ToF would read it
                    if ta > 0 and abs(math.degrees(math.atan2(tl, ta))) <= TOF_VIEW_DEG \
                            and tofcal.raw_for(math.hypot(ta, tl)) < t0:
                        return q
        return None

    # ---------------- the profile ----------------
    def profile(self, free):
        """The speed for a free distance ahead (front tyres): creep within creep_zone, rising to slow at slow_zone,
        then what decel_mm_s2 can bring down to slow by slow_zone, capped at the open speed."""
        cfg = self.cfg
        slow = min(PRESET_MM_S["slow"], self.vopen)
        cz, sz = cfg["creep_zone_mm"], cfg["slow_zone_mm"]
        if free <= cz:
            v = CREEP_MM_S
        elif free <= sz:
            v = CREEP_MM_S + (slow - CREEP_MM_S) * (free - cz) / max(1.0, sz - cz)
        else:
            v = math.sqrt(slow ** 2 + 2 * cfg["decel_mm_s2"] * (free - sz))
        return max(CREEP_MM_S, min(self.vopen, v))

    def brake_zone(self, v):
        """How far ahead the profile starts slowing from v (for the report and the log)."""
        cfg = self.cfg
        slow = min(PRESET_MM_S["slow"], self.vopen)
        return cfg["slow_zone_mm"] + max(0.0, v ** 2 - slow ** 2) / (2 * cfg["decel_mm_s2"])

    # ---------------- decide ----------------
    def _vel(self, v, err, log):
        cfg = self.cfg
        if cfg["moving_turns"] and abs(err) >= cfg["hold_deg"]:
            # a gentle turn while moving: the wheel difference that turns the body at moving_turn_rate_dps, given
            # that it turns only moving_turn_factor of what the wheels command while driving forward
            want = (math.radians(cfg["moving_turn_rate_dps"]) * wheels.half_track_mm()
                    / max(0.05, cfg["moving_turn_factor"]))
            steer = math.copysign(want, err)
            log["moving_turn"] = 1
        else:
            steer = cfg["steer_mm_s_per_deg"] * err
        steer = max(-cfg["steer_max_frac"] * v, min(cfg["steer_max_frac"] * v, steer))
        self.v = v
        self.max_v = max(self.max_v, v)
        if self.pre_backs and self.odo - self.back_odo >= 100:
            self.pre_backs = 0          # driven on 100 mm since the last back-up for a pivot
        log.update(v=round(v), steer=round(steer))
        return Decision("vel", int(round(v - steer)), int(round(v + steer)), log=log)

    def pivot_t0(self, preset):
        """The raw ToF reading under which a pivot at preset would meet Tier 0 (pivot_tier0_mm: the firmware's threshold
        for that TURN), + spin_tof_margin_mm. Every pivot back-up on the Pi aims at this, judged on the ToF's nearest
        zone over all 8 columns (TOF min(l, r), what Tier 0 compares)."""
        return pivot_tier0_mm(preset, self.t0_latency_ms) + self.cfg["spin_tof_margin_mm"]

    def _back(self, why, thr, log):
        """A back-up that clears the ToF to thr (raw mm): just enough, within the ESP32's cap. None after
        PRE_BACKS_MAX of them in a row without driving on (the caller then treats the pivot as blocked)."""
        if self.pre_backs >= PRE_BACKS_MAX:
            log.update(note=f"{why}_backs_used")
            return None
        if not self.standing:           # stop first: a look standing still, then the back-up
            self.v = 0.0
            return Decision("vel", 0, 0, log=dict(log, note=f"stop_for_{why}"))
        need = self.cfg["back_mm"] if self.tof_min is None else pivot_back_mm(thr, self.tof_min)
        mm = int(round(max(BACK_MIN_MM, min(BACK_CAP_MM, need))))
        self.back_why = why
        self.pending = None
        return Decision("back", mm=mm, why=why, log=dict(log, back=mm, back_why=why, tof_min=self.tof_min,
                                                         t0_pivot=round(thr)),
                        say=("back", "Backing up a little."))

    def _pivot(self, deg, why, pose, pts, log, say=None):
        """Ramp down, then one TURN. None when the sweep is blocked. A back-up first when the ToF reads under
        Tier 0's threshold for the pivot (+ spin_tof_margin_mm), or this pivot hit Tier 0 from this spot."""
        cfg = self.cfg
        x, y, _ = pose
        near = any(math.dist((x, y), q[:2]) < cfg["spin_near_mm"] for q in pts)
        preset = cfg["spin_near_preset"] if near else cfg["spin_preset"]
        thr = self.pivot_t0(preset)
        sgn = 1 if deg > 0 else -1
        px, py = pivot_of(pose)
        if any(s == sgn and math.dist((px, py), (fx, fy)) < SAME_SPOT_MM for fx, fy, s in self.failed):
            log.update(note="same_pivot_hit_tier0_here", pivot=f"{deg:+.0f}")
            return self._back("after_tier0", thr, log)
        blk = self.sweep_block(pose, deg, pts, preset)
        if blk is not None:
            log.update(sweep_block=f"{blk[0]:.0f},{blk[1]:.0f}")
            return None
        if self.v > CREEP_MM_S + 5:
            self.pending = (deg, why, say)
            log.update(note="ramp_down_for_pivot", pivot=f"{deg:+.0f}")
            return self._vel(max(CREEP_MM_S, self.v - cfg["ramp_down_mm_s2"] / 10), 0.0, log)
        if near and not self.standing:
            # close to something: a still look first, so the ToF check below is not taken mid-coast (the floor run
            # sent TURN at l 228 while coasting and started it at 199)
            self.v = 0.0
            return Decision("vel", 0, 0, log=dict(log, note="stop_before_pivot", pivot=f"{deg:+.0f}"))
        if self.tof_min is not None and self.tof_min < thr:
            log.update(pivot=f"{deg:+.0f}", preset=preset)
            return self._back("pivot_clear", thr, log)
        self.pending = None
        self._commit_now(log)
        log.update(pivot=f"{deg:+.0f}", why=why, preset=preset)
        return Decision("turn", deg=deg, preset=preset, why=why, say=say, log=log)

    def _commit_now(self, log):
        if self.commit is None and self.commit_next is not None:
            self.commit = self.commit_next
            log["commit"] = f"{self.commit['id']}{self.commit['side'][0]}"
        self.commit_next = None

    def step(self, now_s, pose, grid=None, tof_c=None, tag=None, seen=False, cam_gap=None, standing=False,
             tof_min=None):
        """One tick. pose: odometry (x, y, h). grid: a new ToF grid or None. tof_c: the TOF line's centre (raw mm,
        fresh) or None. tag: the home tag (x, y) in the odometry frame. seen: a fresh sighting; cam_gap its gap.
        standing: the car is stopped (after a pivot, a back-up, at the start). tof_min: the TOF line's nearest zone
        over all 8 columns (the smaller of l and r: what Tier 0 compares, raw mm, fresh) or None."""
        cfg = self.cfg
        self.t = now_s
        self.standing = standing
        self.tof_min = tof_min
        if standing:
            self.v = 0.0
        self._odo(pose)
        if grid is not None:
            self.mem.observe(grid, pose, self.odo)
        beta, gap = goal_of(pose, tag)
        if self.point_goal:
            gap = math.dist(pose[:2], tag)
        pts = self.mem.points(tag, cfg["target_mm"])
        w = cfg["half_width_mm"] + cfg["side_margin_mm"]
        # straight ahead within the braking zone: an obstacle counted stays counted (its points kept) until
        # near_hold_grids grids in a row see none of it there, or it is beside the car
        hits = {}
        self.lane(pose, 0.0, w, pts, hits=hits)     # a gap is judged up close: never held
        if grid is not None:
            for oid, qs in hits.items():
                self.held[oid] = {"pts": list(qs), "clear": 0}
            for oid in [o for o in self.held if o not in hits]:
                self.held[oid]["clear"] += 1
                if self.held[oid]["clear"] >= cfg["near_hold_grids"]:
                    del self.held[oid]
        for oid in [o for o, hd in self.held.items()
                    if all(local(pose, q)[0] < wheels.front_mm() - 30 for q in hd["pts"])]:
            del self.held[oid]
        if self.held:
            pts = pts + [q for hd in self.held.values() for q in hd["pts"]]
        log = {"pose": f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}", "gap": round(gap), "goal": f"{beta:+.0f}",
               "seen": int(bool(seen)), "cells": len(pts), "obst": self.mem.obstacles()}
        if self.commit is not None:
            log["commit"] = f"{self.commit['id']}{self.commit['side'][0]}"
            ahead = [q for q in pts if q[2] == self.commit["id"] and local(pose, q, pivot_ahead_mm())[0] > 0]
            if not ahead:
                log["released"] = self.commit["id"]
                self.commit = None
        # straight ahead: the corridor from memory and the ToF centre (inside the corridor under TOF_C_MAX_MM)
        # F: with the side margin (where to go); Fh: the car's own width (what it would really hit)
        F, fq = self.lane(pose, 0.0, w, pts)
        Fh = self.lane_gap(pose, 0.0, cfg["half_width_mm"] + 5, pts)
        self.near_free = self.lane_gap(pose, 0.0, w, pts, gaps_too=True)      # for the speed: gaps count too
        if fq is not None and F < cfg["decide_mm"]:
            log["blk"] = f"{fq[0]:.0f},{fq[1]:.0f},{fq[2]}"
        if self.held:
            log["held"] = ",".join(str(o) for o in sorted(self.held))
        if self.near_free < F:
            log["near"] = round(min(self.near_free, FAR_MM))
        if tof_min is not None and tof_min < 1000:
            log["tof_min"] = tof_min
        tof_gap = None
        if tof_c is not None and tof_c < TOF_C_MAX_MM:
            tof_gap = tofcal.correct(tof_c) - wheels.tof_setback_mm()
            if abs(tof_gap - gap) >= cfg["target_mm"]:          # not the home box face
                F, Fh = min(F, tof_gap), min(Fh, tof_gap)
        log["free"] = round(min(F, FAR_MM))
        if tof_gap is not None:
            log["tof_gap"] = round(tof_gap)

        # ---- finish
        face_ok = None
        if not self.point_goal and seen and cam_gap is not None and gap <= cfg["handoff_gap_mm"]:
            face_ok = tof_c is not None and (tofcal.correct(tof_c) - wheels.tof_setback_mm()
                                             >= cam_gap - max(cfg["face_tol_mm"], 0.25 * cam_gap))
            log["face_ok"] = int(face_ok)
            if face_ok and abs(beta) <= cfg["handoff_bearing_deg"]:
                log.update(v=round(self.v))
                return Decision("handoff", log=log)
        if not self.point_goal and (gap <= cfg["blind_stop_mm"] or (self.v == 0 and gap <= cfg["handoff_gap_mm"])):
            # near home without a hand-over: stop, line up (at most twice), wait for a sighting
            if self.v > 0:
                self.v = 0.0
                return Decision("vel", 0, 0, log=dict(log, note="near_home_stop"))
            if abs(beta) > cfg["handoff_bearing_deg"] and self.aligns < 2:
                self.aligns += 1
                d = self._pivot(beta, "align", pose, pts, log)
                if d is not None:
                    return d
            if not seen:
                return Decision("wait", why="tag_wait", log=log)
            if face_ok is False:
                return Decision("stop", why="blocked", log=dict(log, note="something_between_the_car_and_the_box_face"))
            if face_ok:
                return Decision("handoff", log=log)

        # a pivot decided while moving ramps the speed down first; every tick decides again, so a lane that opens
        # meanwhile (a gap the ToF resolves only from closer) cancels it
        self.pending = None
        self.commit_next = None

        # a Tier 0 during a pivot: back up before anything else
        if self.must_back:
            d = self._back("after_tier0", self.pivot_t0(cfg["spin_preset"]), log)
            if d is not None:
                return d
            self.must_back = False

        # ---- lanes: the clear one nearest the goal
        # not ready to hand over: the speed comes down to stop at blind_stop_mm (lane choice is unaffected)
        self.goal_free = None
        if not self.point_goal and not (seen and abs(beta) <= cfg["handoff_bearing_deg"]):
            self.goal_free = gap - cfg["blind_stop_mm"] + cfg["stop_gap_mm"]
        elif self.point_goal and self.goal_slow:
            self.goal_free = gap
        need = max(cfg["stop_gap_mm"] + 50, min(cfg["decide_mm"], gap - cfg["target_mm"]))
        step = cfg["lane_step_deg"]
        view = cfg["view_half_deg"]
        cands = {k * step for k in range(-int(view // step), int(view // step) + 1)}
        if abs(beta) <= view:
            cands.add(beta)
        gaps = {psi: self.lane_gap(pose, psi, w, pts) for psi in cands}
        gaps[0.0] = min(gaps.get(0.0, math.inf), F)
        ok = [p for p in cands if gaps[p] >= need and not self.wrong_side(pose, p, pts) and not self._flip(p)
              and not self._back_to_goal(p) and not self.off_corridor(pose, p, need)]
        if abs(beta) > view:            # unseen: worth a look when the memory has nothing in the way
            gb = self.lane_gap(pose, beta, w, pts)
            if gb >= need and not self.wrong_side(pose, beta, pts) and not self._flip(beta) \
                    and not self._back_to_goal(beta) and not self.off_corridor(pose, beta, need):
                ok.append(beta)
                gaps[beta] = gb
        goal_blocked = beta not in ok
        ok.sort(key=lambda p: (abs(wrap(p - beta)), abs(p)))
        log["need"] = round(need)

        if ok:
            psi = ok[0]
            log.update(lane=f"{psi:+.0f}", lane_free=round(min(gaps[psi], FAR_MM)))
            say = None
            self.commit_next = None
            if goal_blocked and abs(wrap(psi - beta)) >= 4 and self.commit is None:
                side = "left" if wrap(psi - beta) > 0 else "right"
                blk = self._blocker(pose, beta, w, pts)
                if blk is not None:     # kept from the pivot (or the first steer) that starts going round it
                    self.commit_next = {"id": blk, "side": side}
                    say = (f"avoid_{blk}", f"Something ahead, going round on my {side}.")
            # under hold_deg: steer it out while driving; standing with straight on not clear: pivot even a little
            # straight on blocked for the decision: steering (on set B, about 15% of it while moving) only crawls
            # toward the obstacle, so pivot, unless turning while moving is on
            limit = cfg["moving_turn_max_deg"] if cfg["moving_turns"] and not standing else cfg["hold_deg"]
            if abs(psi) < limit and (F >= need or (not standing and Fh >= cfg["stop_gap_mm"]
                                                   and (cfg["moving_turns"] or abs(psi) < 1.0))):
                self._search_reset()
                return self._drive(pose, psi, F, Fh, pts, log, say)
            # just pivoted from here and the lane is a few degrees either way: no nibbling (run
            # 20261102-090000-demo, two boxes: two or three 3 to 4 deg pivots from one spot). Drive on it, steering,
            # while straight on is open for the car itself; the next look comes from further on.
            if self._just_pivoted(psi) and abs(psi) < cfg["hold_deg"] + cfg["pivot_extra_deg"] \
                    and Fh >= cfg["stop_gap_mm"] + 50:
                self._search_reset()
                log["note"] = "no_nibble"
                return self._drive(pose, psi, F, Fh, pts, log, say)
            # a pivot: in the preferred order, the first whose sweep is clear. Going round something, turn once to
            # the lane plus pivot_extra_deg (when that lane is clear too), then drive
            for p in ok:
                if abs(p) < 1.0:
                    self._search_reset()
                    log["note"] = "pivot_blocked_straight_lane"
                    return self._drive(pose, p, F, Fh, pts, log, say)
                deg = p if abs(p) >= 3 else math.copysign(3, p)
                if self._flip(deg):
                    continue
                if goal_blocked and abs(p) <= view and cfg["pivot_extra_deg"] > 0:
                    more = deg + math.copysign(cfg["pivot_extra_deg"], deg)
                    if self.lane_gap(pose, more, w, pts) >= need and not self.wrong_side(pose, more, pts):
                        deg = more
                d = self._pivot(deg, "lane" if abs(p) <= view else "look", pose, pts, log, say)
                if d is not None:
                    self._search_reset()
                    return d
            # no pivot possible: follow the edge while straight on is open for the car itself
            if Fh >= cfg["stop_gap_mm"] + 50 and not self.off_corridor(pose, 0.0, need):
                self.n["edge_follows"] += 1
                log["note"] = "edge_follow"
                return self._drive(pose, 0.0, F, Fh, pts, log, say)

        # ---- squeezing through (something close on both sides): finish at creep on the car's own width
        left, right = self.side_near(pose, 0.0, 300, pts)
        close = cfg["half_width_mm"] + cfg["squeeze_mm"]
        if left < close and right < close and Fh >= cfg["stop_gap_mm"] + 50:
            log["note"] = "squeeze_through"
            return self._drive(pose, 0.0, F, Fh, pts, log)

        # ---- nothing clear in view: search toward the side kept, else the goal's side
        if self.v > CREEP_MM_S + 5 and F >= cfg["stop_gap_mm"]:
            return self._vel(max(CREEP_MM_S, self.v - cfg["ramp_down_mm_s2"] / 10), 0.0,
                             dict(log, note="ramp_down_blocked"))
        if not standing:            # stop and take a still look before searching (a gap opens only from closer)
            self.v = 0.0
            return Decision("vel", 0, 0, log=dict(log, note="stop_and_look"))
        if self.search_dir == 0:
            self.search_dir = (1 if self.commit["side"] == "left" else -1) if self.commit else (1 if beta >= 0 else -1)
        if self.searched + cfg["search_step_deg"] > cfg["search_max_deg"]:
            return Decision("stop", why="dead_end", log=dict(log, note=f"searched_{self.searched:.0f}_deg"))
        for sd in (self.search_dir, -self.search_dir):
            deg = sd * cfg["search_step_deg"]
            d = self._pivot(deg, "search", pose, pts, log,
                            (f"search_{'left' if sd > 0 else 'right'}",
                             f"Blocked ahead, looking to my {'left' if sd > 0 else 'right'}."))
            if d is not None:
                self.search_dir = sd
                if self.search_odo is None:
                    self.search_odo = self.odo
                self.n["searches"] += 1
                return d
        # boxed in: back up once per obstacle, again once the car has driven back_again_mm since (going round it,
        # not rocking in place: 2026-11-23, the fireplace pillar sim backed from it at the start and met its corner
        # going round)
        oid = self._nearest_front(pose, pts)
        if oid is not None and self.may_back(oid) and self.caps < 3:
            self.pending = None
            return Decision("back", mm=int(cfg["back_mm"]), oid=oid, log=dict(log, back_from=oid),
                            say=("back", "Backing up a little."))
        return Decision("stop", why="dead_end", log=dict(log, note="cannot_pivot_and_backed_once"))

    def _drive(self, pose, err, F, Fh, pts, log, say=None):
        """VEL on the current heading, steering err degrees. F: free with the side margin, Fh: for the car itself.
        Creep where only the margin is in the way, or with something close on both sides (a gap); at most slow with
        something close on one side (passing a box)."""
        cfg = self.cfg
        if Fh < cfg["stop_gap_mm"]:
            self.v = 0.0
            return Decision("vel", 0, 0, log=dict(log, note="stop_gap"), say=say)
        Fv = min(F, getattr(self, "near_free", F))       # anything near the corridor's edge slows the car too
        v = self.profile(Fv if self.goal_free is None else min(Fv, self.goal_free))
        if F < cfg["stop_gap_mm"]:
            v = CREEP_MM_S
            log["edge"] = 1
        left, right = self.side_near(pose, 0.0, 500, pts)
        close = cfg["half_width_mm"] + cfg["squeeze_mm"]
        if left < close and right < close:
            v = CREEP_MM_S
            log["squeeze"] = 1
        elif min(left, right) < close:
            v = min(v, PRESET_MM_S["slow"])
            log["close"] = "l" if left < close else "r"
        v = min(v, max(self.v, CREEP_MM_S) + cfg["accel_mm_s2"] * 0.1)
        if say is not None:
            self._commit_now(log)
        d = self._vel(v, err, log)
        d.say = say
        return d

    def _search_reset(self):
        """A lane found: the search counts restart only once the car has driven 150 mm since searching began."""
        if self.search_odo is None or self.odo - self.search_odo >= 150:
            self.search_dir, self.searched, self.search_odo = 0, 0.0, None

    def _back_to_goal(self, rel):
        """Committed round an obstacle that is still ahead: no pivot back toward the other side (only steering under
        hold_deg); the turn toward home waits until it is beside or behind the car."""
        if self.commit is None or abs(rel) < self.cfg["hold_deg"]:
            return False
        return (rel > 0) != (self.commit["side"] == "left")

    def _just_pivoted(self, rel):
        """The car pivoted and has driven under 50 mm since (rel: unused, kept for the log's sake)."""
        if self.last_pivot is None:
            return False
        return self.odo - self.last_pivot[1] < 50

    def _flip(self, rel):
        """A pivot back the other way (3 deg or more) with less than 150 mm driven since the last pivot."""
        if self.last_pivot is None or abs(rel) < 3:
            return False
        deg, odo = self.last_pivot
        return deg * rel < 0 and self.odo - odo < 150

    def _blocker(self, pose, beta, w, pts):
        """The obstacle nearest along the goal's lane."""
        px, py = pivot_of(pose)
        a = math.radians(pose[2] + beta)
        ux, uy = math.cos(a), math.sin(a)
        best, oid = math.inf, None
        for qx, qy, o, *_ in pts:
            dx, dy = qx - px, qy - py
            along = dx * ux + dy * uy
            if along >= 0 and abs(-dx * uy + dy * ux) < w and along < best:
                best, oid = along, o
        return oid

    def _nearest_front(self, pose, pts):
        best, oid = math.inf, None
        for q in pts:
            a, l = local(pose, q)
            if a > 0:
                d = body_dist(a, l)
                if d < best:
                    best, oid = d, q[2]
        return oid
