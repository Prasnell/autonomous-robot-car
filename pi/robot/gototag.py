"""go_to_tag: drive to an AprilTag and stop with the front-most point standoff_mm from the tag face (demo slice of
stage 09, approved 2026-10-24).

This module is the controller only: pure logic, no serial port, no camera, no clock of its own. robotd's behavior
runner calls GoToTag.step() at 10 Hz with the newest sighting of the tag and the newest ToF line, and sends what
it returns (VEL, the final DOCK + UNTIL, or STOP). The replay tool (pi/tools/replay_go_to_tag.py) and the tests
call the same step() on recorded or synthetic sightings. Nothing here depends on Claude.

How it drives:
  - turn: tag more than PIVOT_ENTER_DEG off the axis: pivot toward it with VEL (+/- PIVOT_MM_S), until it is within
    PIVOT_EXIT_DEG (the bearing is advanced by the commanded turn rate since the frame, so it does not overshoot).
  - drive: VEL with both wheels forward, steering on the tag bearing (STEER_MM_S_PER_DEG, at most STEER_MAX_FRAC of
    the speed). Speed profile by the distance left to the stopping point: the speed a constant deceleration
    (DECEL_MM_S2) can still bring down to creep by CREEP_TAIL_MM before it, capped at VMAX_MM_S. That is fast on
    open floor and creep over the last ~40 cm. Speed up is limited to ACCEL_MM_S2. While moving the speed never
    goes under creep, so there is no stop and go, and DRIVE or TURN are never chained.
  - stop point: standoff_mm when standoff_mm >= HANDOFF_GAP_MM, the VEL stream itself stops there. Closer stand-offs
    cannot be reached on VEL: at creep the speed-scaled Tier 0 fires at a ToF reading of about 175 mm (150 mm on one
    frame), a front gap of about 125 mm, on a box face or wall. So the VEL stream stops at HANDOFF_GAP_MM, at creep,
    and hands over to one DOCK ON + UNTIL <standoff + setback> creep <remaining mm>. The ToF face is the wheel set's
    setback behind the tyres (wheels.tof_setback_mm(): 50 on set B, 59 on C), so the ToF threshold is the stand-off
    plus the setback for the tyres to end at the stand-off. That is
    the ESP32's docking mode (its own Tier 0 threshold for that one command, creep only), which ends on the ToF when
    the tag sits on a box face and on the encoders otherwise (the blind final approach of CLAUDE.md). Whichever
    comes first, so it never goes closer than either estimate says.
  - gap: front-most point to the tag face = the camera's distance to the tag (the smaller of: to the tag center, to
    the tag's plane) minus the lens's distance behind the tyres (wheels.camera_to_front_mm()). Between frames it is
    advanced by the commanded speed. Within
    TOF_CHECK_MM, with the tag inside the ToF's center cone, a ToF center reading that agrees with the camera
    (within TOF_AGREE_MM or TOF_AGREE_FRAC) gives min(camera, ToF): the cross-check for a tag on a box face.
  - tag lost: no new sighting for LOST_SLOW_MS: straight on, easing down to creep. For LOST_MS: STOP, why tag_lost. Except near
    the end (decided 2026-10-24): lined up (last bearing within BLIND_BEARING_DEG), at most BLIND_MAX_MM before the
    stand-off and already at creep. The camera loses close tags by design (it sees no floor nearer than about 290 mm), so
    the last stretch runs blind at creep (VEL) or goes straight to the DOCK final. Anything else is tag_lost.
  - a tag on a box face or a wall (tags.yaml mount: box or wall; demo2 2026-10-25, the wall from 2026-11-08), such as the home tag at 280 mm: the camera
    loses it at a gap of about 37 cm (VFOV_UP_DEG with the camera pitch; 70 cm was the 2026-10-25 estimate). So once it is out of view, lined up (last bearing
    within BLIND_BEARING_DEG) and at most FACE_MAX_MM before the stand-off, the car goes straight to the DOCK final
    at whatever speed it has (UNTIL ramps it to creep): the ToF ends it on the box face. Every DOCK final on such a
    tag first checks that the ToF sees a face where the camera's gap said (within FACE_TOL_MM / FACE_TOL_FRAC): further
    (or no fresh ToF) is STOP with why no_face, much nearer is why blocked (something in the way), before moving on.
    With the face confirmed, the UNTIL's encoder limit gets FACE_EXTRA_MM of headroom so the ToF ends it. Not lined up or further away: tag_lost as before.
  - overall TIMEOUT_MS.

Geometry, measured 2026-10-24 (docs/measurements.md, car dimensions): rear axle to the camera lens
tags.CAMERA_AHEAD_MM (170). The front tyres move with the wheel set (robot/wheels.py, read at use time): rear axle to
the front-most point wheels.front_mm() (205 on set B, 212 on C), the ToF face wheels.tof_setback_mm() behind it (50,
59). Every gap here is to the front-most point; a ToF reading becomes a gap by taking off the setback, and the DOCK
final's UNTIL threshold adds it back.
"""

import math
from dataclasses import dataclass, field

from robot import wheels
from robot.tags import CAMERA_AHEAD_MM

PERIOD_MS = 100                         # controller tick, 10 Hz
VEL_MS = 400                            # each VEL's duration: a missed tick keeps moving, a dead Pi stops the car
CREEP_MM_S = 130
VMAX_MM_S = 555                         # the fast preset, the ESP32's clamp
ACCEL_MM_S2 = 400
DECEL_MM_S2 = 400
CREEP_TAIL_MM = 60                      # creep for at least this before the stopping point
LEAD_S = 0.10                           # stop this much travel early (one tick of latency), plus the coast
STEER_MM_S_PER_DEG = 3.0
STEER_MAX_FRAC = 0.4
SLOW_BEARING_DEG = 25.0                 # forward speed scales down with the bearing, to 35% at this
PIVOT_ENTER_DEG = 20.0
PIVOT_EXIT_DEG = 8.0
PIVOT_MM_S = 130
HANDOFF_GAP_MM = 300                    # the VEL stream ends here when the stand-off is closer (DOCK final)
ARRIVE_TOL_MM = 20
DOCK_MIN_MM = 10                        # less than this left at the handoff: arrived without the DOCK final
TOF_CHECK_MM = 800
TOF_CONE_DEG = 12.0
TOF_FRESH_MS = 300
TOF_AGREE_MM = 100
TOF_AGREE_FRAC = 0.30
LOST_SLOW_MS = 300
LOST_DECEL_MM_S2 = 1000             # easing down to creep once the tag is missing
LOST_MS = 1000
BLIND_MAX_MM = 400
BLIND_BEARING_DEG = 5.0
FACE_MAX_MM = 800                       # mount box: DOCK final from up to this far before the stand-off
FACE_TOL_MM = 150                       # the ToF face may read this much (or FACE_TOL_FRAC) beyond the camera's gap
FACE_TOL_FRAC = 0.25
FACE_EXTRA_MM = 150                     # a box face the ToF has confirmed: the UNTIL's encoder limit gets this much
                                        # headroom, so the ToF ends it (an angled approach reads the face long along
                                        # the axis and would stop short on the encoders); DOCK's 80 mm Tier 0 backs it
TIMEOUT_MS = 60000
COAST_MM_S = [132, 162, 190, 219, 246, 275, 418, 556]   # stage 02 coast after brake
COAST_MM = [5, 6, 8, 9, 10, 12, 18, 25]


def coast_mm(v):
    """Stop distance after a brake at v mm/s: the stage 02 coast table plus the wheel set's slide after the wheels lock
    (fw 2.4.6 wheelStopMm, HELLO slide=; set C only, 0 on A and B)."""
    return _coast_table_mm(v) + wheels.slide_mm(v)


def _coast_table_mm(v):
    v = abs(v)
    if v <= COAST_MM_S[0]:
        return COAST_MM[0]
    for i in range(1, len(COAST_MM_S)):
        if v <= COAST_MM_S[i]:
            f = (v - COAST_MM_S[i - 1]) / (COAST_MM_S[i] - COAST_MM_S[i - 1])
            return COAST_MM[i - 1] + f * (COAST_MM[i] - COAST_MM[i - 1])
    return COAST_MM[-1]


def profile_mm_s(rem_mm):
    """Highest speed that still comes down to creep CREEP_TAIL_MM before the stopping point."""
    d = max(0.0, rem_mm - CREEP_TAIL_MM)
    return min(VMAX_MM_S, math.sqrt(CREEP_MM_S ** 2 + 2 * DECEL_MM_S2 * d))


@dataclass
class Sighting:
    """One frame's view of one tag, as the controller needs it."""
    t_pi: int                           # when the frame was taken (Pi clock, ms)
    tag_id: int
    dist_mm: float                      # camera to the tag center, on the floor
    bearing_deg: float                  # CCW positive
    perp_mm: float                      # camera to the tag's plane, along the tag's normal
    heading_deg: float = 0.0            # where the camera sits around the tag (robot/tags.py)

    @property
    def gap_mm(self):
        """Front-most point to the tag face."""
        return min(self.dist_mm, self.perp_mm) - wheels.camera_to_front_mm()

    @classmethod
    def from_tag(cls, tag, t_pi, camera_ahead_mm=CAMERA_AHEAD_MM):
        x, _, th = tag.pose
        perp = x + camera_ahead_mm * math.cos(math.radians(th))     # tags.py: x = cam_z - ahead * cos(theta)
        return cls(t_pi, tag.id, tag.distance_mm, tag.bearing_deg, perp, tag.heading_deg)


@dataclass
class Decision:
    action: str                         # vel, dock, stop
    phase: str                          # turn, drive, blind, lost, dock, done
    vl: int = 0
    vr: int = 0
    why: str = None                     # with stop: arrived, tag_lost, timeout, too_close
    gap_mm: float = None
    rem_mm: float = None
    src: str = None                     # cam, tof, dr (dead reckoning since the last frame)
    age_ms: int = None
    bearing_deg: float = None
    center_mm: int = None               # with dock: UNTIL threshold
    max_mm: int = None                  # with dock: UNTIL max distance
    note: str = ""
    extra: dict = field(default_factory=dict)

    def log_fields(self):
        f = {"action": self.action, "phase": self.phase}
        if self.action == "vel":
            f.update(vl=self.vl, vr=self.vr)
        for k in ("why", "center_mm", "max_mm"):
            if getattr(self, k) is not None:
                f[k] = getattr(self, k)
        if self.gap_mm is not None:
            f["gap"] = round(self.gap_mm)
        if self.rem_mm is not None:
            f["rem"] = round(self.rem_mm)
        if self.bearing_deg is not None:
            f["brg"] = f"{self.bearing_deg:+.1f}"
        for k in ("src", "age_ms"):
            if getattr(self, k) is not None:
                f[k if k != "age_ms" else "age"] = getattr(self, k)
        if self.note:
            f["note"] = self.note
        f.update(self.extra)
        return f


class GoToTag:
    def __init__(self, tag_id, standoff_mm, t_start, vmax=VMAX_MM_S, face=False, lost_ms=LOST_MS, v0=0.0):
        """face: the tag is on a flat face the ToF can see (tags.yaml mount: box or wall). lost_ms: how long without a
        sighting ends it (approach_object follows a YOLO box, which misses more frames than a tag). v0: the forward
        speed the car already has (go_home hands over while moving), so the ramp starts there."""
        self.tag_id, self.standoff = tag_id, float(standoff_mm)
        self.lost_ms = lost_ms
        self.face = face
        self.tof = None
        self.vmax = max(CREEP_MM_S, min(VMAX_MM_S, vmax))
        self.dock_final = self.standoff < HANDOFF_GAP_MM
        self.stop_gap = self.standoff if not self.dock_final else float(HANDOFF_GAP_MM)
        self.t_start = self.t_last = t_start
        self.phase = None
        self.v = float(max(0.0, min(self.vmax, v0)))   # commanded forward speed now
        self.vl = self.vr = 0
        self.seen_t = None              # t_pi of the sighting the gap is based on
        self.gap = None                 # gap at the last step, advanced by dead reckoning
        self.bearing = None
        self.src = None
        self.max_v = 0.0

    def _ended(self, phase, why, **kw):
        self.phase = "done"
        self.v, self.vl, self.vr = 0.0, 0, 0
        return Decision("stop", phase, why=why, gap_mm=self.gap, bearing_deg=self.bearing, src=self.src, **kw)

    def step(self, now, s, tof=None):
        """now: Pi ms. s: the newest Sighting of this tag (or None). tof: {"c": mm, "age_ms": ms} or None."""
        dt = max(0.0, (now - self.t_last) / 1000)
        self.t_last = now
        self.tof = tof
        first = self.phase is None
        # dead reckoning since the last step on the commanded motion
        if self.gap is not None:
            self.gap -= self.v * dt
        if self.bearing is not None and self.phase == "turn":
            self.bearing -= math.degrees((self.vr - self.vl) / (2 * wheels.turn_half_track_mm(self.vl, self.vr)) * dt)
        age = None
        if s is not None:
            age = now - s.t_pi
            if self.seen_t is None or s.t_pi > self.seen_t:
                self.seen_t = s.t_pi
                lag = max(0.0, (now - s.t_pi) / 1000)
                self.gap = s.gap_mm - self.v * lag
                yaw = math.degrees((self.vr - self.vl) / (2 * wheels.turn_half_track_mm(self.vl, self.vr)) * lag)
                self.bearing = s.bearing_deg - yaw
                self.src = "cam"
                if (tof and tof.get("age_ms", 1e9) <= TOF_FRESH_MS and abs(self.bearing) <= TOF_CONE_DEG
                        and self.gap <= TOF_CHECK_MM):
                    g = tof["c"] - wheels.tof_setback_mm()
                    if abs(g - self.gap) <= max(TOF_AGREE_MM, TOF_AGREE_FRAC * self.gap) and g < self.gap:
                        self.gap, self.src = g, "tof"
            elif self.src is not None:
                self.src = "dr"
        if now - self.t_start >= TIMEOUT_MS:
            return self._ended(self.phase or "drive", "timeout", age_ms=age)
        if self.gap is None:
            return self._ended("lost", "tag_lost", age_ms=age, note="no sighting")
        rem_final = self.gap - self.standoff
        if first:
            if rem_final < -ARRIVE_TOL_MM:
                return self._ended("done", "too_close", rem_mm=rem_final, age_ms=age)
            if rem_final <= ARRIVE_TOL_MM:
                return self._ended("done", "arrived", rem_mm=rem_final, age_ms=age)
        lost = age is None or age > LOST_SLOW_MS
        blind_ok = (lost and self.phase in ("drive", "lost", "blind") and abs(self.bearing) <= BLIND_BEARING_DEG
                    and rem_final <= BLIND_MAX_MM and self.v <= CREEP_MM_S)
        if (self.face and lost and self.phase in ("drive", "lost", "blind") and abs(self.bearing) <= BLIND_BEARING_DEG
                and rem_final <= FACE_MAX_MM):
            return self._dock(age, note="tag out of view, finishing on the box face")
        if lost and not blind_ok and (age is None or age > self.lost_ms):
            return self._ended("lost", "tag_lost", age_ms=age)
        if blind_ok and self.dock_final:
            return self._dock(age, note="tag out of view near the end")

        # turn toward the tag first when it is far off the axis
        if not lost and (abs(self.bearing) > PIVOT_ENTER_DEG or (self.phase == "turn" and
                                                                 abs(self.bearing) > PIVOT_EXIT_DEG)):
            self.phase = "turn"
            d = 1 if self.bearing > 0 else -1
            self.v, self.vl, self.vr = 0.0, -d * PIVOT_MM_S, d * PIVOT_MM_S
            return Decision("vel", "turn", self.vl, self.vr, gap_mm=self.gap, rem_mm=rem_final, src=self.src,
                            age_ms=age, bearing_deg=self.bearing)

        rem = self.gap - self.stop_gap
        lead = coast_mm(max(self.v, CREEP_MM_S)) + max(self.v, CREEP_MM_S) * LEAD_S
        if rem <= lead:
            if self.dock_final:
                return self._dock(age)
            return self._ended(self.phase or "drive", "arrived", rem_mm=rem_final, age_ms=age)

        self.phase = "blind" if blind_ok else ("lost" if lost else "drive")
        target = min(self.vmax, profile_mm_s(rem))
        brg = 0.0 if lost else self.bearing
        if not lost:
            target *= max(0.35, 1 - abs(brg) / SLOW_BEARING_DEG)
        else:
            target = max(CREEP_MM_S, self.v - LOST_DECEL_MM_S2 * max(dt, PERIOD_MS / 1000))
        v = min(target, max(self.v, CREEP_MM_S) + ACCEL_MM_S2 * max(dt, PERIOD_MS / 1000))
        v = max(CREEP_MM_S, v)
        delta = max(-STEER_MAX_FRAC * v, min(STEER_MAX_FRAC * v, STEER_MM_S_PER_DEG * brg))
        self.v = v
        self.max_v = max(self.max_v, v)
        self.vl, self.vr = int(round(v - delta)), int(round(v + delta))
        return Decision("vel", self.phase, self.vl, self.vr, gap_mm=self.gap, rem_mm=rem_final, src=self.src,
                        age_ms=age, bearing_deg=self.bearing)

    def _dock(self, age, note=""):
        if self.face:
            tof = self.tof
            if tof is None or tof.get("age_ms", 1e9) > TOF_FRESH_MS:
                return self._ended("dock", "no_face", age_ms=age, note="no fresh ToF reading to find the box face")
            g = tof["c"] - wheels.tof_setback_mm()
            if g > self.gap + max(FACE_TOL_MM, FACE_TOL_FRAC * self.gap):
                return self._ended("dock", "no_face", age_ms=age, note=f"ToF centre reads {tof['c']} mm, the box face "
                                   f"should be about {round(self.gap + wheels.tof_setback_mm())} mm away")
            if g < self.gap - max(FACE_TOL_MM, FACE_TOL_FRAC * self.gap):
                return self._ended("dock", "blocked", age_ms=age, note=f"ToF centre reads {tof['c']} mm, nearer than "
                                   f"the box face should be ({round(self.gap + wheels.tof_setback_mm())} mm): "
                                   "something is in "
                                   "the way")
            if g < self.gap:
                self.gap, self.src = g, "tof"
        rem = self.gap - self.standoff
        if rem < DOCK_MIN_MM:
            return self._ended("dock", "arrived", rem_mm=rem, age_ms=age, note=note)
        self.phase = "dock"
        self.v, self.vl, self.vr = float(CREEP_MM_S), 0, 0
        return Decision("dock", "dock", gap_mm=self.gap, rem_mm=rem, src=self.src, age_ms=age,
                        bearing_deg=self.bearing, center_mm=int(round(self.standoff + wheels.tof_setback_mm())),
                        max_mm=int(round(rem + (FACE_EXTRA_MM if self.face else 0))), note=note)


# ---------------- simulation: what the camera would see from a pose (tests, the fake ESP32 test) ----------------
FOV_HALF_DEG = 45.0                     # usable half-width (the lens sees 47 to 51 degrees each side)
NEAR_MM = 290.0                         # the camera sees no floor nearer than this (lens.MIN_GROUND_MM, with the pitch)
# A raised tag leaves the top of the picture when its top edge is more than this above the camera AXIS (which points
# wheels.camera_pitch_deg() above level). From the lens model: the whole of tag 10 (centre 280 mm up, top edge 361)
# stays in view down to 404 mm from the lens with the camera 87 mm up and pitched 2.85 deg up: atan(274 / 404) - 2.85
# = 31.3 degrees. The floor on 2026-10-26 saw it in view down to a gap of about 36 cm (lens about 395 mm), where
# 22.8 (Prasad's 2026-10-25 estimate of about 70 cm, which assumed a level camera) had predicted 55 to 80 cm.
VFOV_UP_DEG = 31.3


def tag_top_above_axis_deg(height_mm, size_mm, dist_mm):
    """How far a raised tag's top edge is above the camera's axis, degrees, the camera dist_mm away (horizontal)."""
    return math.degrees(math.atan2(height_mm + size_mm / 2 - wheels.camera_height_mm(), dist_mm)) \
        - wheels.camera_pitch_deg()


def tag_lost_dist_mm(height_mm, size_mm):
    """The camera distance (horizontal) inside which a raised tag's top edge leaves the picture."""
    up = height_mm + size_mm / 2 - wheels.camera_height_mm()
    return up / math.tan(math.radians(VFOV_UP_DEG + wheels.camera_pitch_deg()))


def sim_view(car, tag_pose, camera_ahead_mm=CAMERA_AHEAD_MM, near_mm=NEAR_MM, far_mm=5000.0, height_mm=None,
             size_mm=162.6):
    """The camera's view of a tag from a car pose, both in the same floor frame.

    car: (x, y, h) of the rear axle midpoint, heading CCW from x. tag_pose: (x, y, heading) of the tag center on the
    floor and the way its face points. Returns a dict with dist_mm, bearing_deg, heading_deg, perp_mm and pose (the
    car in the tag's floor frame, robot/tags.py), or None when the tag is out of view."""
    x, y, h = car
    tx, ty, th = tag_pose
    H, T = math.radians(h), math.radians(th)
    cx, cy = x + camera_ahead_mm * math.cos(H), y + camera_ahead_mm * math.sin(H)

    def in_tag(px, py):                 # into the tag floor frame: x out of the face, y to the right facing it
        dx, dy = px - tx, py - ty
        return dx * math.cos(T) + dy * math.sin(T), -dx * math.sin(T) + dy * math.cos(T)

    cam_x, cam_y = in_tag(cx, cy)
    car_x, car_y = in_tag(x, y)
    dist = math.hypot(cx - tx, cy - ty)
    bearing = (math.degrees(math.atan2(ty - cy, tx - cx)) - h + 180) % 360 - 180
    heading = math.degrees(math.atan2(cam_y, cam_x))
    if cam_x <= 0 or abs(bearing) > FOV_HALF_DEG or abs(heading) > 70 or dist > far_mm:
        return None
    if height_mm is None and dist < near_mm:
        return None
    if height_mm is not None and tag_top_above_axis_deg(height_mm, size_mm, dist) > VFOV_UP_DEG:
        return None
    return {"dist_mm": dist, "bearing_deg": bearing, "heading_deg": heading, "perp_mm": cam_x,
            "pose": (car_x, car_y, (h - th + 180) % 360 - 180)}
