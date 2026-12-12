"""Tag pose corrections: how much of each AprilTag sighting robotd lets into the pose (2026-10-27).

Why: until 2026-10-27 every sighting of a tag in use was applied as a full POSE SET. The car's position from a
sighting depends on the tag's own tilt (theta), and that wobbles: on the 2026-10-27 floor session (run
20261027-090000-demo, test tag 10, 162.6 mm) the car standing still read theta with a standard deviation of 4 to 12
degrees at 2.2 to 2.8 m (the solver flips between two tilts), against 0.03 to 1 degree for the bearing and about
15 mm for the distance. One degree is about 45 mm sideways at 2.5 m. go_to_tag never noticed (it steers on the
bearing); follow_path steers on the pose and veered off its path after single sightings moved the pose 100 to 313 mm.

This module is pure logic like gototag.py: no serial port, no clock. robotd hands it one sighting per tag at most
every FILTER_PERIOD_MS with the pose it believes now, and applies the delta it returns on top of the newest pose
(POSE SET). Three modes:

  stationary  no motion command running and the encoders still: full corrections, but from the median of the last
              STILL_N sightings (at least STILL_MIN), at most every STILL_APPLY_MS. Heading = the median tag heading;
              position = the median distance and bearing seen from that heading (see estimate()). A sighting far from
              the median's distance or bearing (STILL_JUMP_MM / STILL_JUMP_DEG: the car was carried) restarts it.
  moving      never in full. Position comes from the distance, the bearing and the CURRENT heading (the encoders'),
              not from the tag's theta. A sighting that disagrees with the pose by more than REJECT_MM is rejected,
              unless AGREE_N in a row agree with each other within AGREE_MM (then the pose really is off). Accepted:
              a fraction alpha = BLEND_K_MM / distance (BLEND_MIN to BLEND_MAX) of the disagreement, at most CAP_MM
              per sighting. Heading: the median of the last HEADING_MEDIAN_N tag-minus-pose headings, times
              HEADING_ALPHA, at most CAP_DEG per sighting, ignored past HEADING_REJECT_DEG.
  held        during follow_path (hold()): nothing applied, every sighting logged and kept. release() at the end of
              the path applies the median of the last HELD_LAST_N held disagreements, capped at RELEASE_CAP_MM and
              RELEASE_CAP_DEG; the stationary mode takes over once the car is still.

Heading source: the ESP32's ST h comes from the gyro (LSM6DSOX, stage 04, fw 2.2.0) while its IMU is healthy and
IMU ON, from the encoders otherwise, and ST hs says which. robotd sets heading_source to follow hs ("gyro" or
"encoder", a heading_source line in robotd.log on each change). With "gyro" the tag corrects heading only slowly,
also when still (HEADING_ALPHA["gyro"], no full heading at rest), and mainly corrects position. Nothing else
changes: the filter only ever reads the heading from the pose it is given.

Anchoring (2026-10-31): the gyro heading is 0 wherever the ESP32 booted (or was zeroed, or its pose reset), so until
the heading has been set once from a tag (or a POSE SET that names it, pose_home) the slow gyro nudge would place the
car from a heading that can be anything: run 20261031-090300-demo, the car facing tag 10 from +2.5 m (h about 180)
read x=-3709 h=-2, the mirror image. So while heading_anchored is False the stationary median sets the heading in full,
in any heading mode (logged why=stationary_anchor on the gyro; the encoder mode always takes the full heading), and
the filter is anchored from then on. robotd calls unanchor() when
the ESP32's pose stops meaning anything (robotd start, an ESP32 reset) and anchored() after a POSE SET that names the
heading itself.

Trusted heading (2026-10-31, evening): the tag's own angle (raw h, from the solver's yaw) is only good close in. With
the 162.6 mm tag 10 squared on the home box and the car still facing it at h 180 (placement good to 1.5 deg):
  1.63 m (runs 20261031-090600, -090700): yaw sd 2.3 to 2.6 deg per sighting, every 9-sighting median within 1.8 deg
  3.10 m (run 20261031-090800): yaw sd 13 deg, two clusters near -17 and +17 (the solver's two mirror solutions,
         IPPE, have nearly the same reprojection error at that size, about 17 px, so the pick is a coin toss), and
         even a 15-sighting median is 6 deg off on average (12 at worst): the median of two clusters lands wherever
         their mix tips. The anchor took 5 sightings and baked in 10 deg (y -774 for y 0)
  3.18 m (run 20261031-090500, box slightly angled): sd 6.9, 9-medians 5 deg off on average
So the heading comes from a tag only when the window is trusted (trusted()): ANCHOR_N sightings, the tag within
anchor_max_mm() (2000 mm for the 162.6 mm tag), and the middle ANCHOR_N - 2 yaw readings (dropping the highest and the
lowest) within ANCHOR_SPREAD_DEG. On tonight's runs that anchors 1.7 to 4.9 s after the tag comes into view at 1.6 m,
within 1.8 deg, and never at 3.1 m. Not trusted:
  heading not anchored  nothing applied (why anchor_wait): the heading stays unknown, robotd's status and world state
                        say so and why (anchor_status), the strategist drives closer on the tag's bearing (go_home,
                        go_to_landmark steer on the bearing, not the pose) and the car anchors once it stands still
  anchored              the position from the median distance and bearing and the CURRENT heading, the heading
                        untouched (why stationary_position); the gyro (or encoder) heading carries on
Moving, the heading nudge is dropped for a tag past anchor_max_mm() (its median of 5 is biased the same way).
"""

import math
import statistics
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from robot import wheels
from robot.tags import CAMERA_AHEAD_MM

# Stage 5 diagnosis (2026-11-13, run 20261113-090300-demo, Check drive 20261113-090500: loop closure 2503 mm and
# 109 deg). The heading in the home frame drifted 120 deg over the run while every tag correction carried dh = 0.0:
#   1. Each applied correction is a POSE SET, which writes the ESP32's heading in full. robotd took that heading from
#      the newest ST (an integer, about 70 ms old at the set, up to 290) advanced by the COMMANDED wheel difference,
#      so the turn made since the ST was lost on every set during a pivot (and a VEL curve was over-counted: set B
#      turns 12 to 19% of it). 1231 sets that could be paired lost 64 deg; with the anchors live the corrections
#      happen all round the house, during the turns, not only in front of the home tag.
#   2. Nothing took the error back out: on the gyro a still, trusted window only nudged the heading (at most CAP_DEG,
#      under STILL_DEADBAND_DEG, so never sent: the car stood 7 minutes 1.2 m from tag 10 with the heading 48 deg
#      off, why=stationary_agrees), and moving, a heading error past HEADING_REJECT_DEG is ignored.
#   3. With the heading wrong, each anchor's distance-and-bearing position swings round the tag; tag 11 asked for
#      2000 mm and three agreeing sightings in a row let it in at CAP_MM a time.
# The anchors' facings were not the cause: at the same moments tags 12 and 13 disagreed with the pose by the same
# angle as tag 10. The fix: PoseSetter (the set's heading from the gyro's own float heading and rate, the integer's
# rounding carried to the next set), no correction while the car turns (TURN_RATE_MAX_DEG_S), no set for a correction
# too small to matter (MOVE_DEADBAND_*), the still trusted window re-sets a heading off by REANCHOR_DEG on the gyro,
# and the anchor guard (pi/config/pose_filter.yaml). Replay: pi/tools/replay_check_drive.py.
CONFIG = Path(__file__).resolve().parents[1] / "config" / "pose_filter.yaml"

FILTER_PERIOD_MS = 200          # one sighting per tag per this reaches the filter (5 Hz; the vision loop runs at 10 Hz
                                # and every frame stays in detections.jsonl). Each one is a tag_seen line in robotd.log
# stationary
STILL_MS = 300                  # encoders still (ST cmd 0, vl = vr = 0) this long after the last move ended
STILL_ST_AGE_MS = 1500          # the ST that says so is at most this old (robotd polls STATUS every second when idle)
STILL_N = 9                     # median of the last this many still sightings (1.8 s at 5 Hz). 2026-10-27 run, car
STILL_MIN = 5                   # still: the median of 15 theta readings had sd 0.5 to 3.9 deg, single ones 4 to 12
STILL_APPLY_MS = 1000           # a stationary correction at most this often per tag (the old TAG_RESET_MS)
STILL_DEADBAND_MM = 15          # a stationary correction smaller than this and STILL_DEADBAND_DEG is not sent
STILL_DEADBAND_DEG = 1.0        # (the median moves a little every second; no point resending the same pose)
STILL_JUMP_MM = 150             # still, a sighting this far in distance from the median, or STILL_JUMP_DEG in bearing,
STILL_JUMP_DEG = 5.0            # means the view changed (the car was carried): start the median again. 2026-10-27, car
                                # still: distance sd 9 to 24 mm, bearing sd 0.03 to 1 deg
# moving
REJECT_MM = 150                 # moving: distance-and-bearing position this far from the pose is rejected. Expected
                                # disagreement: distance sd 9 to 24 mm (2026-10-27, still), 1 deg of heading error =
                                # 44 mm at 2.5 m, ~100 ms frame latency at 275 mm/s = 28 mm. Tonight's jumps: 98 to 313
AGREE_N = 3                     # unless this many rejected ones in a row agree with each other
AGREE_MM = 60                   # within this of their median (then the pose is off, not the tag)
BLEND_K_MM = 250                # alpha = BLEND_K_MM / distance: 0.25 at 1 m, 0.10 at 2.5 m, 0.0625 at 4 m. At 5 Hz half a
BLEND_MIN, BLEND_MAX = 0.05, 0.3   # disagreement is gone in 0.5 s at 1 m, 1.3 s at 2.5 m
CAP_MM = 25                     # at most this much position per sighting (125 mm/s at 5 Hz; 2026-10-27's 313 mm jump
                                # would take 2.5 s and the follower would never see it as a step)
CAP_DEG = 0.5                   # at most this much heading per sighting
HEADING_MEDIAN_N = 5            # heading correction from the median of the last this many tag-minus-pose headings
HEADING_REJECT_DEG = 15         # a median further off than this is ignored (the theta flips span about +/-20 deg)
HEADING_ALPHA = {"encoder": 0.05, "gyro": 0.01}   # fraction of that median per sighting; a gyro drifts far less
# held (follow_path)
HELD_MIN = 3                    # release() needs at least this many held sightings
HELD_LAST_N = 7                 # and uses the median of the last this many (the car's end of the path)
RELEASE_CAP_MM = 100            # at most this much position at the end of a path (the stationary median does the rest)
RELEASE_CAP_DEG = 3.0           # and this much heading
HELD_KEEP = 100                 # held sightings kept (20 s at 5 Hz)

# trusted heading (see Trusted heading above)
ANCHOR_N = STILL_N              # a window of this many still sightings (1.8 s at 5 Hz)
ANCHOR_SPREAD_DEG = 3.0         # the middle ANCHOR_N - 2 yaw readings within this (max - min). 1.63 m: 27 of 84 and 33
                                # of 156 windows pass, medians within 1.4 deg; 3.1 m: none (the tightest spread 12 deg).
                                # A plain max - min within 2 deg passed 1 window in 240 at 1.63 m: it would never anchor
ANCHOR_MAX_MM = 2000            # camera to tag, for a tag of ANCHOR_REF_SIZE_MM. The yaw error grows with distance
ANCHOR_REF_SIZE_MM = 162.6      # (simulated corner noise matched to the 1.63 m runs: sd 2.8 deg at 1.63 m, 3.8 at 2.0,
ANCHOR_SIZE_EXP = 0.63          # 4.9 at 2.5, 5.9 at 3.1); at 2 m a 9-median stays within about 2.5 deg. A bigger tag
                                # reads its angle as well further out: the 325.1 mm tag at 3.1 m as the 162.6 mm one at
                                # 2.0 m in the same simulation, so the limit scales as size ** 0.63 (3100 mm for 325.1)

# heading recovery and turning (2026-11-13, see the stage 5 diagnosis above)
REANCHOR_DEG = 3.0              # still, anchored, on the gyro, the window trusted: a median tag heading this far from
                                # the pose's sets the heading in full (why stationary_reanchor). A trusted window's
                                # median is within 1.8 deg at 1.6 m, 2.5 at 2 m (Trusted heading), so this does not flap
TURN_RATE_MAX_DEG_S = 15.0      # moving: no correction while the gyro (ST gz) turns faster than this (why turning).
                                # A teleop pivot runs 40 to 100 deg/s, a VEL curve on set B 4 to 10
STILL_GZ_DEG_S = 3.0           # still also needs the gyro still: a car turned by hand keeps its encoders still (run
                                # 20261113-090300-demo, 1358.6 to 1362.3 s: 95 deg at up to 73 deg/s, cmd 0, vl vr 0)
ST_FRESH_MS = 120               # robotd asks for a fresh ST before a POSE SET when its newest is older than this (idle,
                                # it polls once a second: the corrections at 1361730 and 1362030 used an ST taken
                                # before the hand turn ended and wiped it)
MOVE_DEADBAND_MM = 5            # moving: a correction under this and MOVE_DEADBAND_DEG is not sent (why moving_agrees):
MOVE_DEADBAND_DEG = 0.3         # each POSE SET rewrites the ESP32's heading, so a 0 mm set is not free
# PoseSetter: when the ST's numbers were true, and when the POSE SET lands, on the ESP32's clock
ST_SAMPLE_LAG_MS = 30           # an ST line (about 330 characters at 115200 baud, 29 ms) is sampled this long before
                                # robotd reads it
SET_LAND_MS = 10                # a POSE SET is applied this long after robotd sends it (25 characters, the loop)

HEADING_SOURCES = tuple(HEADING_ALPHA)

# pi/config/pose_filter.yaml (read by robotd at start; delete a line to get its default)
DEFAULTS = {
    "live_anchors": False,          # anchor tags (role anchor) correct the pose; off: logged, recorded, not applied
    "anchor_max_turn_deg": 10.0,    # an anchor correction that would turn the heading more than this at once: refused
    "anchor_max_jump_mm": 300.0,    # ...or move the position more than this at once
    "anchor_max_disagree_mm": 500.0,  # ...or whose sighting disagrees with the pose by more than this (the slow drag
                                    # of three agreeing sightings at CAP_MM a time)
    # lift watch (2026-12-06, robot/liftwatch.py): picked up and set down while nothing drives the car
    "lift_watch": True,             # off: no picked_up / set_down, the pose is never unanchored for a lift
    "lift_quiet_ms": 1500,          # armed only this long after the last command or behaviour ended
    "lift_gyro_ms": 500,            # gyro above STILL_GZ_DEG_S in ST lines spanning this long: picked_up
    "lift_enc_ticks": 20,           # a rear count this far from where the car stood: picked_up
    "lift_tof_jump_mm": 300,        # the ToF centre this far from its median of the second before, gyro moving
    "lift_status_ms": 250,          # robotd asks for an ST this often while a lift is suspected or the car is up
    "set_down_ms": 1500,            # still ST lines spanning this long: set_down (robotd unanchors the pose)
    "set_down_enc_ticks": 3,        # still: each rear count within this of the ST before
    # look round after a set_down (robotd _look_round): before the next request that needs the pose
    "look_round_steps": 8,          # stops with a still window, the first where the car stands
    "look_round_step_deg": 45,      # the pivot between stops
    "look_round_wait_s": 3.0,       # the longest wait for a still-window anchor at each stop
    "look_round_preset": "creep",   # the pivots' preset (creep or slow)
    "look_round_backs_max": 2,      # back-ups (each at most 150 mm) to clear a pivot, in the whole look
}
GUARD_KEYS = ("anchor_max_turn_deg", "anchor_max_jump_mm", "anchor_max_disagree_mm")  # TagPoseFilter's guard
LIMITS = {"anchor_max_turn_deg": (1, 45), "anchor_max_jump_mm": (20, 2000), "anchor_max_disagree_mm": (100, 4000),
          "lift_quiet_ms": (500, 10000), "lift_gyro_ms": (100, 3000), "lift_enc_ticks": (3, 1000),
          "lift_tof_jump_mm": (100, 3000), "lift_status_ms": (100, 1000), "set_down_ms": (300, 10000),
          "set_down_enc_ticks": (0, 100), "look_round_steps": (1, 16), "look_round_step_deg": (10, 90),
          "look_round_wait_s": (1, 15), "look_round_backs_max": (0, 4)}
BOOLS = ("live_anchors", "lift_watch")
CHOICES = {"look_round_preset": ("creep", "slow")}


def load_config(path=None):
    """DEFAULTS overridden by pi/config/pose_filter.yaml (or path). Raises ValueError on an unknown key or a bad
    value."""
    cfg = dict(DEFAULTS)
    try:
        got = yaml.safe_load(Path(path or CONFIG).read_text()) or {}
    except OSError:
        got = {}
    for k, v in got.items():
        if k not in DEFAULTS:
            raise ValueError(f"pose_filter.yaml: unknown setting {k!r}")
        if k in BOOLS:
            if not isinstance(v, bool):
                raise ValueError(f"pose_filter.yaml: {k} must be true or false")
        elif k in CHOICES:
            if v not in CHOICES[k]:
                raise ValueError(f"pose_filter.yaml: {k} must be one of {', '.join(CHOICES[k])}")
        elif isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError(f"pose_filter.yaml: {k} must be a number")
        elif not LIMITS[k][0] <= v <= LIMITS[k][1]:
            raise ValueError(f"pose_filter.yaml: {k} must be {LIMITS[k][0]} to {LIMITS[k][1]}")
        cfg[k] = v
    return cfg


def anchor_max_mm(size_mm=None):
    """The furthest a tag of this size sets the heading from (camera to tag, horizontal)."""
    size = size_mm or ANCHOR_REF_SIZE_MM
    return ANCHOR_MAX_MM * (size / ANCHOR_REF_SIZE_MM) ** ANCHOR_SIZE_EXP


def yaw_spread(headings):
    """max - min of the readings after dropping the highest and the lowest (all of them under 5), unwrapped around
    their median."""
    m = circ_median(list(headings))
    a = sorted(wrap(h - m) for h in headings)
    if len(a) >= 5:
        a = a[1:-1]
    return a[-1] - a[0] if a else 0.0


def trusted(ss):
    """(ok, why, spread, dist): whether these still sightings (oldest first) may set the heading. why is None when ok,
    else too_few, too_far or yaw_spread."""
    if not ss:
        return False, "too_few", None, None
    dist = statistics.median(q.dist_mm for q in ss)
    spread = yaw_spread([q.raw[2] for q in ss])
    if len(ss) < ANCHOR_N:
        return False, "too_few", spread, dist
    if dist > anchor_max_mm(ss[-1].size_mm):
        return False, "too_far", spread, dist
    if spread > ANCHOR_SPREAD_DEG:
        return False, "yaw_spread", spread, dist
    return True, None, spread, dist


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def circ_median(angles):
    """Median of angles in degrees, unwrapped around the first (they are within a few tens of degrees)."""
    a0 = angles[0]
    return wrap(statistics.median(a0 + wrap(a - a0) for a in angles))


def estimate(tag_xy, dist_mm, bearing_deg, heading_deg, camera_ahead_mm=CAMERA_AHEAD_MM):
    """The rear-axle point from a tag's floor position, the camera's horizontal distance and bearing to it, and a
    heading for the car: the camera sits dist back along heading + bearing from the tag, the rear axle
    camera_ahead_mm behind the camera. Errors: the heading's error swings the point around the tag (dist x radians
    sideways), the distance's moves it along the line of sight. The tag's theta is not used."""
    a = math.radians(heading_deg + bearing_deg)
    h = math.radians(heading_deg)
    cx, cy = tag_xy[0] - dist_mm * math.cos(a), tag_xy[1] - dist_mm * math.sin(a)
    return cx - camera_ahead_mm * math.cos(h), cy - camera_ahead_mm * math.sin(h)


@dataclass
class Sighting:
    t_pi: int
    tag: int                    # the map's tag id (0 home, 1 doorway)
    tag_xy: tuple               # the tag's floor position, home frame
    dist_mm: float
    bearing_deg: float
    raw: tuple                  # (x, y, h): the full pose from this sighting alone (tag theta included), home frame
    size_mm: float = None       # the printed tag's black square (anchor_max_mm); None: ANCHOR_REF_SIZE_MM
    anchor: bool = False        # an anchor tag (tags.yaml role anchor): the guard applies (TagPoseFilter guard)


@dataclass
class Decision:
    mode: str                   # stationary, moving, held, release
    why: str                    # see WHYS
    applied: bool = False
    delta: tuple = (0.0, 0.0, 0.0)      # what to add to the pose now (x mm, y mm, h deg)
    innov: tuple = None                 # (dx, dy, dh): the sighting's estimate minus the pose
    est: tuple = None                   # (x, y, h) the estimate the decision used
    n: int = 0                          # sightings behind it (median size, streak length)
    alpha: float = None
    tag: int = None                     # release(): the tag of the newest held sighting
    spread: float = None                # stationary: yaw_spread() of the window
    untrusted: str = None               # stationary: why the window may not set the heading (trusted()), or None
    refused: tuple = None               # anchor_guard: the delta that was refused

    def log_fields(self):
        f = {"mode": self.mode, "why": self.why, "applied": int(self.applied)}
        if self.spread is not None:
            f["spread"] = round(self.spread, 1)
        if self.untrusted:
            f["heading"] = self.untrusted
        if self.est is not None:
            f["est"] = f"{self.est[0]:.0f},{self.est[1]:.0f},{self.est[2]:.1f}"
        if self.innov is not None:
            f["off"] = f"{self.innov[0]:.0f},{self.innov[1]:.0f},{self.innov[2]:.1f}"
        if self.applied:
            f["dx"], f["dy"], f["dh"] = round(self.delta[0]), round(self.delta[1]), round(self.delta[2], 1)
        if self.refused is not None:
            f["refused"] = f"{self.refused[0]:.0f},{self.refused[1]:.0f},{self.refused[2]:.1f}"
        if self.n:
            f["n"] = self.n
        if self.alpha is not None:
            f["alpha"] = round(self.alpha, 3)
        return f


# Every why a Decision can carry (docs/logging.md, robotd.log tag_seen):
WHYS = {
    "stationary": "still: the median of the last sightings applied in full",
    "stationary_anchor": "still, heading not anchored yet (boot, IMU ZERO, pose reset): the median applied in full, "
                         "heading included, also on the gyro; anchored from then on",
    "stationary_wait": "still: collecting sightings (fewer than STILL_MIN, or applied under STILL_APPLY_MS ago)",
    "stationary_restart": "still: the view changed (STILL_JUMP_MM / STILL_JUMP_DEG, the car was carried): median restarted",
    "stationary_agrees": "still: the median agrees with the pose within the deadband, nothing sent",
    "stationary_position": "still, anchored, the window not trusted for heading (too far, the yaw readings disagree, "
                           "fewer than ANCHOR_N): the position from distance and bearing at the current heading, "
                           "the heading untouched",
    "anchor_wait": "still, heading not anchored, the window not trusted for heading: nothing applied, the heading "
                   "stays unknown",
    "stationary_reanchor": "still, anchored, on the gyro, the window trusted: the median tag heading more than "
                           "REANCHOR_DEG off the pose's, so the heading set in full",
    "blended": "moving: a fraction of the disagreement applied",
    "capped": "moving: the fraction was over CAP_MM or CAP_DEG and was cut to it",
    "rejected": "moving: disagrees with the encoders by more than REJECT_MM, not applied",
    "moving_agrees": "moving: the correction is under MOVE_DEADBAND_MM and MOVE_DEADBAND_DEG, nothing sent",
    "turning": "moving: the gyro turns faster than TURN_RATE_MAX_DEG_S, not applied (a POSE SET in a turn loses it)",
    "anchor_guard": "an anchor tag asked for more than pose_filter.yaml allows (anchor_max_turn_deg, "
                    "anchor_max_jump_mm, anchor_max_disagree_mm): refused, logged, never applied",
    "held_path": "during follow_path: logged and kept, not applied",
    "held_turning": "held, but the gyro turns faster than TURN_RATE_MAX_DEG_S: logged, not kept for the release",
    "after_path": "follow_path ended: the median of the held sightings applied",
    "after_path_capped": "the same, cut to RELEASE_CAP_MM / RELEASE_CAP_DEG",
    "after_path_too_few": "follow_path ended with fewer than HELD_MIN held sightings: nothing applied",
    "after_path_unanchored": "follow_path ended with the heading not anchored yet: nothing applied",
}


def _cap(dx, dy, cap):
    d = math.hypot(dx, dy)
    if d <= cap:
        return dx, dy, False
    return dx * cap / d, dy * cap / d, True


def _clamp(v, lim):
    return max(-lim, min(lim, v)), abs(v) > lim


@dataclass
class _TagState:
    still: deque = field(default_factory=lambda: deque(maxlen=STILL_N))
    head: deque = field(default_factory=lambda: deque(maxlen=HEADING_MEDIAN_N))
    streak: list = field(default_factory=list)
    last_still_apply: int = None


class TagPoseFilter:
    def __init__(self, heading_source="encoder", guard=None):
        """guard: the anchor limits (load_config(): anchor_max_turn_deg, anchor_max_jump_mm, anchor_max_disagree_mm);
        None: DEFAULTS."""
        if heading_source not in HEADING_SOURCES:
            raise ValueError(f"heading_source must be one of {HEADING_SOURCES}")
        self.heading_source = heading_source
        self.guard = {k: (guard or DEFAULTS)[k] for k in GUARD_KEYS}
        self.tags = {}
        self.holding = False
        self.held = []                  # (Sighting, innov)
        self.heading_anchored = False   # the pose's heading has been set from a tag or a POSE SET that names it
        self.anchor_status = None       # while not anchored: the newest anchor_wait {tag, why, dist, spread, n}

    def unanchor(self):
        """The ESP32's heading means nothing in the home frame any more (robotd start, ESP32 reset, IMU ZERO, pose
        reset): the next stationary fix sets the heading in full. Clears the still medians."""
        self.heading_anchored = False
        self.anchor_status = None
        for s in self.tags.values():
            s.still.clear()
            s.last_still_apply = None

    def anchored(self):
        """The heading was just set in full by someone else (pose_home, a client's tag_seen)."""
        self.heading_anchored = True
        self.anchor_status = None

    def _st(self, tag):
        return self.tags.setdefault(tag, _TagState())

    # ---------------- follow_path ----------------
    def hold(self):
        """follow_path starts: dead reckoning only until release()."""
        self.holding = True
        self.held = []

    def release(self):
        """follow_path ended: (Decision) from the held sightings. Clears the hold."""
        held, self.holding, self.held = self.held, False, []
        for s in self.tags.values():
            s.streak.clear()
            s.still.clear()
        if not self.heading_anchored:           # a car-frame path before any anchor: nothing to correct from
            return Decision("release", "after_path_unanchored", n=len(held))
        if len(held) < HELD_MIN:
            return Decision("release", "after_path_too_few", n=len(held))
        last = [i for _, i in held[-HELD_LAST_N:]]
        dx = statistics.median(i[0] for i in last)
        dy = statistics.median(i[1] for i in last)
        dh = circ_median([i[2] for i in last])
        cx, cy, c1 = _cap(dx, dy, RELEASE_CAP_MM)
        ch, c2 = _clamp(dh, RELEASE_CAP_DEG)
        return Decision("release", "after_path_capped" if c1 or c2 else "after_path", True, (cx, cy, ch),
                        innov=(dx, dy, dh), n=len(last), tag=held[-1][0].tag)

    # ---------------- one sighting ----------------
    def sighting(self, s, pose, still, turn_rate=None):
        """s: Sighting; pose: (x, y, h) the pose believed at the sighting; still: no motion command and the encoders
        still; turn_rate: the gyro's rate now (deg/s, ST gz), None if unknown. Returns a Decision; when applied,
        robotd adds delta to the newest pose (PoseSetter)."""
        was_anchored = self.heading_anchored
        dec = self._sighting(s, pose, still, turn_rate)
        if dec.applied and s.anchor and was_anchored:
            g = self.guard
            dx, dy, dh = dec.delta
            off = math.hypot(dec.innov[0], dec.innov[1]) if dec.innov else 0.0
            if (abs(dh) > g["anchor_max_turn_deg"] or math.hypot(dx, dy) > g["anchor_max_jump_mm"]
                    or off > g["anchor_max_disagree_mm"]):
                return Decision(dec.mode, "anchor_guard", False, innov=dec.innov, est=dec.est, n=dec.n,
                                alpha=dec.alpha, spread=dec.spread, untrusted=dec.untrusted, refused=dec.delta)
        return dec

    def _sighting(self, s, pose, still, turn_rate):
        st = self._st(s.tag)
        x, y, h = pose
        ex, ey = estimate(s.tag_xy, s.dist_mm, s.bearing_deg, h)
        innov = (ex - x, ey - y, wrap(s.raw[2] - h))
        if self.holding:
            if turn_rate is not None and abs(turn_rate) > TURN_RATE_MAX_DEG_S:
                # a pivot inside a held behaviour (navigation's face turns, go_home's look round): not kept, so the
                # release's median of the last held sightings is never a turn's (2026-11-17: a sim release after a
                # final face asked for 306 mm and 14 deg)
                return Decision("held", "held_turning", innov=innov, est=(ex, ey, s.raw[2]), n=len(self.held))
            self.held.append((s, innov))
            del self.held[:-HELD_KEEP]
            return Decision("held", "held_path", innov=innov, est=(ex, ey, s.raw[2]), n=len(self.held))
        if still:
            return self._still(st, s, pose)
        st.still.clear()
        dec = self._moving(st, s, pose, innov, (ex, ey))
        if dec.applied and turn_rate is not None and abs(turn_rate) > TURN_RATE_MAX_DEG_S:
            return Decision("moving", "turning", innov=innov, est=dec.est, n=dec.n, alpha=dec.alpha)
        if (dec.applied and math.hypot(dec.delta[0], dec.delta[1]) < MOVE_DEADBAND_MM
                and abs(dec.delta[2]) < MOVE_DEADBAND_DEG):
            return Decision("moving", "moving_agrees", innov=innov, est=dec.est, n=dec.n, alpha=dec.alpha)
        return dec

    def _still(self, st, s, pose):
        st.streak.clear()
        if st.still and (abs(s.dist_mm - statistics.median(q.dist_mm for q in st.still)) > STILL_JUMP_MM
                         or abs(wrap(s.bearing_deg - circ_median([q.bearing_deg for q in st.still]))) > STILL_JUMP_DEG):
            st.still.clear()
            st.still.append(s)
            st.last_still_apply = None
            return Decision("stationary", "stationary_restart", n=1)
        st.still.append(s)
        n = len(st.still)
        if n < STILL_MIN or (st.last_still_apply is not None and s.t_pi - st.last_still_apply < STILL_APPLY_MS):
            return Decision("stationary", "stationary_wait", n=n)
        ss = list(st.still)
        ok, untrusted, spread, _ = trusted(ss)
        mh = circ_median([q.raw[2] for q in ss])
        x, y, h = pose
        alpha = None
        reanchor = False
        anchor = not self.heading_anchored      # boot / zero / reset: the heading in full, whatever the source
        if anchor and not ok:                   # no heading to place the car from: nothing, the heading stays unknown
                                                # (tried again on every sighting: the window slides by one)
            self.anchor_status = {"tag": s.tag, "why": untrusted, "dist": statistics.median(q.dist_mm for q in ss),
                                  "spread": spread, "n": n}
            return Decision("stationary", "anchor_wait", n=n, spread=spread,
                            untrusted=untrusted)
        if not ok:                              # anchored: keep the heading, the position from it
            mh = h
        elif self.heading_source == "gyro" and not anchor and abs(wrap(mh - h)) > REANCHOR_DEG:
            reanchor = True                     # the gyro's heading is off by more than a trusted window's error: in
                                                # full (the nudge below never reached the deadband, 2026-11-13)
        elif self.heading_source == "gyro" and not anchor:   # the gyro holds heading; the tag only nudges it
            alpha = HEADING_ALPHA["gyro"]
            dh, _ = _clamp(alpha * wrap(mh - h), CAP_DEG)
            mh = wrap(h + dh)
        ex, ey = estimate(s.tag_xy, statistics.median(q.dist_mm for q in ss),
                          statistics.median(q.bearing_deg for q in ss), mh)
        d = (ex - x, ey - y, wrap(mh - h))
        st.last_still_apply = s.t_pi
        self.heading_anchored = True            # robotd applies this decision (or the pose already agrees with it)
        self.anchor_status = None
        why = ("stationary_anchor" if anchor else "stationary_reanchor" if reanchor else "stationary" if ok
               else "stationary_position")
        if not anchor and math.hypot(d[0], d[1]) < STILL_DEADBAND_MM and abs(d[2]) < STILL_DEADBAND_DEG:
            return Decision("stationary", "stationary_agrees", innov=d, est=(ex, ey, mh), n=n, alpha=alpha,
                            spread=spread, untrusted=untrusted)
        return Decision("stationary", why, True, d, innov=d, est=(ex, ey, mh), n=n, alpha=alpha, spread=spread,
                        untrusted=untrusted)

    def _moving(self, st, s, pose, innov, est):
        dx, dy, dh_raw = innov
        st.head.append(dh_raw)
        n = 1
        if math.hypot(dx, dy) > REJECT_MM:
            st.streak.append((dx, dy))
            if len(st.streak) < AGREE_N:
                return Decision("moving", "rejected", innov=innov, est=(*est, s.raw[2]), n=len(st.streak))
            mx = statistics.median(p[0] for p in st.streak[-AGREE_N:])
            my = statistics.median(p[1] for p in st.streak[-AGREE_N:])
            if any(math.hypot(p[0] - mx, p[1] - my) > AGREE_MM for p in st.streak[-AGREE_N:]):
                return Decision("moving", "rejected", innov=innov, est=(*est, s.raw[2]), n=len(st.streak))
            n = len(st.streak)                  # they agree: the pose is off, take it in (blended and capped)
        else:
            st.streak.clear()
        alpha = min(BLEND_MAX, max(BLEND_MIN, BLEND_K_MM / max(s.dist_mm, 1.0)))
        cx, cy, c1 = _cap(alpha * dx, alpha * dy, CAP_MM)
        mdh = circ_median(list(st.head))
        far = s.dist_mm > anchor_max_mm(s.size_mm)     # the tag's angle too poor out there (Trusted heading)
        ch, c2 = (0.0, False) if far or abs(mdh) > HEADING_REJECT_DEG else _clamp(
            HEADING_ALPHA[self.heading_source] * mdh, CAP_DEG)
        return Decision("moving", "capped" if c1 or c2 else "blended", True, (cx, cy, ch), innov=innov,
                        est=(*est, s.raw[2]), n=n, alpha=alpha)


class PoseSetter:
    """The POSE SET for a correction (x, y, h deltas from a Decision) on top of the pose the ESP32 holds when the set
    lands. POSE SET writes the heading in full, in whole degrees (docs/protocol.md), so the heading it carries must be
    the ESP32's own at that moment plus the correction, or the turn made meanwhile is lost (the 2026-11-13 diagnosis
    at the top). From the newest ST: the float heading of the source in use (hg on the gyro, he on the encoders; the
    integer h on firmware without them), advanced over the ST's age by the measured rate (gz on the gyro, the measured
    wheel speeds vl, vr otherwise; never the commanded ones), and the integer's rounding carried to the next set so it
    never adds up. Pure logic: robotd and pi/tools/replay_check_drive.py both use it."""

    def __init__(self, half_track_mm=None):
        self.half_track_mm = half_track_mm  # None: the wheel set's for the speeds, read at each use
                                            # (robot/wheels.py turn_half_track_mm; 175 on set B)
        self.carry = 0.0                # the ESP32's heading minus the one wanted, left by the last set's rounding

    def reset(self):
        """A set that names the heading itself (pose_home, a client's fix, an anchor) or an ESP32 reset."""
        self.carry = 0.0

    def now(self, st, age_ms):
        """(x, y, h) the ESP32 holds age_ms after robotd read st (an ST dict), floats. h unwrapped from the ST's."""
        age = (age_ms + ST_SAMPLE_LAG_MS + SET_LAND_MS) / 1000.0
        hs = st.get("hs")
        h_int = float(st.get("h", 0))
        if hs == "gyro" and "hg" in st:
            h, rate = float(st["hg"]), float(st.get("gz", 0.0))
        else:
            h = float(st["he"]) if "he" in st else h_int
            vl, vr = float(st.get("vl", 0)), float(st.get("vr", 0))
            # the set's turn for these wheel speeds: the pivot's half-track, on set C wider while driving along (its
            # omni fronts slide: moving_turn_factor); sets A and B 175 either way
            ht = self.half_track_mm or wheels.turn_half_track_mm(vl, vr)
            rate = math.degrees((vr - vl) / (2 * ht))
        if abs(wrap(h - h_int)) > 1.0:          # the float is not the source h comes from (old firmware, the fake
            h = h_int                           # placed by a test): the integer, which always is
        v =(float(st.get("vl", 0)) + float(st.get("vr", 0))) / 2
        dh = rate * age
        mid = math.radians(h + dh / 2)
        return (float(st.get("x", 0)) + v * age * math.cos(mid), float(st.get("y", 0)) + v * age * math.sin(mid),
                h + dh)

    def target(self, st, age_ms, delta):
        """(x, y, h) integers for POSE SET, and the (x, y, h) floats it was computed from (the pose before)."""
        bx, by, bh = self.now(st, age_ms)
        want = bh + delta[2] - self.carry       # the ESP32 holds the last rounding on top of the truth: take it out
        h = round(want)
        self.carry = h - want
        return (round(bx + delta[0]), round(by + delta[1]), int(wrap(h))), (bx, by, wrap(bh))
