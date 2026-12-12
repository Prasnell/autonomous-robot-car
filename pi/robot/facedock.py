"""The face final of go_to_landmark (2026-12-07): from the planner's viewpoint V onto the line through a face's point F
along the face's normal, steered on the face's tag, then the blind ToF finish. Geometry only, like robot/gototag.py:
no serial port, no camera, no clock. robotd (_face_final) moves the car.

Why: a landmark's centre is not a place to stand. The island's viewpoint was 1 m from Gemini's centre along the
recorded trail, beside the side panel; runs 20261205-090200-demo and 20261206-090100-demo both ended why=tier0 when
the pivot toward the centre swung the front into the panel. navigation.yaml landmark_faces names the face instead: a
tag on it (tag 13, an anchor) and the face point F along the face from the tag (the door midline).

Frames. The face frame is the tag's floor frame (robot/tags.py): x out of the face along the tag's normal, y to the
right of someone facing the tag, the car's heading theta CCW from x (square to the face = 180). F is (0, offset_mm).

Locating the car. One sighting gives the floor distance and the bearing from the lens to the tag. The tag's own tilt
(the solver's theta) wobbles a few degrees on a small tag, so the car's heading in the face frame comes from the gyro:
theta = h - k, h the pose heading at the frame's time and k the face frame's heading in the pose frame. k comes from a
still window (the median of h - theta_solver over at least FACE_K_MIN sightings), else from the map's tag heading.
The lens is then at -dist * (cos(theta + bearing), sin(theta + bearing)) from the tag and the rear axle
CAMERA_AHEAD_MM behind it. A still window's median fixes the shift between the pose frame and the face frame; the pose
(encoders and gyro) carries it from there, so the tag may leave the picture.

Driving (robotd): the line is settled with pivots and straight DRIVEs, not steered VEL. Driving forward the body turns
only part of a commanded turn (set B 12 to 19%, set C 0.40: CLAUDE.md), so a streamed line from V corrected a sideways
error too slowly (2026-12-07: the fake, turning 15% while moving, ended 70 mm off the door midline; a kinematic sim
turning fully still left 48 of 120 at the settle range). leg() gives the pivot and the
distance onto the line; one to the settle range, a still re-measure there, at most one sidestep when still off.
"""

import math
import statistics

from robot import wheels
from robot.tags import CAMERA_AHEAD_MM

FACE_K_MIN = 3                  # sightings in a still window that fix k from the tag (fewer: the map's tag heading)


def wrap(deg):
    return (deg + 180) % 360 - 180


def solver_theta(s):
    """The car's heading in the tag frame from one gototag.Sighting: heading_deg is where the camera sits round the
    tag (atan2 of its y and x in the tag frame), so the direction from the lens to the tag is heading_deg + 180, and
    bearing_deg is that direction less the car's heading."""
    return wrap(s.heading_deg + 180 - s.bearing_deg)


def locate(s, theta_deg):
    """(x, y) of the rear axle in the face (tag) frame from one sighting, with the car's heading theta_deg there."""
    a = math.radians(theta_deg + s.bearing_deg)
    t = math.radians(theta_deg)
    cx, cy = -s.dist_mm * math.cos(a), -s.dist_mm * math.sin(a)
    return cx - CAMERA_AHEAD_MM * math.cos(t), cy - CAMERA_AHEAD_MM * math.sin(t)


def frame_k(window, tag_heading_deg):
    """k, the face frame's heading in the pose frame, and where it came from: window is [(sighting, pose heading at
    the frame's time)] taken still. The median over the window, else the map's tag heading."""
    ks = [wrap(h - solver_theta(s)) for s, h in window if h is not None]
    if len(ks) >= FACE_K_MIN:
        ref = ks[0]
        return wrap(ref + statistics.median(wrap(k - ref) for k in ks)), 'tag'
    return float(tag_heading_deg), 'map'


def face_pose(s, h_frame, k):
    """(x, y, theta) of the rear axle in the face frame from a sighting and the pose heading at its frame's time."""
    th = wrap(h_frame - k)
    x, y = locate(s, th)
    return x, y, th


def lens_range(fp):
    """The lens's distance to the face's plane from a face-frame pose."""
    return fp[0] + CAMERA_AHEAD_MM * math.cos(math.radians(fp[2]))


def front_gap(fp):
    """The front tyres' distance to the face's plane from a face-frame pose (the set's front point, at use time)."""
    return fp[0] + wheels.front_mm() * math.cos(math.radians(fp[2]))


def axle_at_lens(lens_mm):
    """The rear axle's x in the face frame with the lens lens_mm from the face, square to it."""
    return lens_mm + CAMERA_AHEAD_MM


def leg(fp, x_axle, offset_mm):
    """(pivot degrees, CCW positive; drive mm) that put the rear axle on the line y = offset_mm at x = x_axle: one
    pivot about the rear axle, then a straight DRIVE (gyro heading hold). A point behind the car (x_axle at or beyond
    the car's x) is no leg: (0, 0)."""
    dx, dy = x_axle - fp[0], offset_mm - fp[1]
    if dx >= 0:
        return 0.0, 0.0
    return wrap(math.degrees(math.atan2(dy, dx)) - fp[2]), math.hypot(dx, dy)


class FaceFrame:
    """The face frame against the pose frame: k (heading) and a shift fixed from the tag's sightings."""

    def __init__(self, k_deg):
        self.k = float(k_deg)
        self.shift = None           # (dx, dy): face frame = R(-k) * pose + shift
        self.last_seen = None       # (t_pi, face pose, lens range) of the newest sighting used

    def _rot(self, x, y):
        k = math.radians(-self.k)
        return x * math.cos(k) - y * math.sin(k), x * math.sin(k) + y * math.cos(k)

    def to_face(self, pose):
        """A pose-frame (x, y, h) into the face frame (needs a fix first)."""
        x, y = self._rot(pose[0], pose[1])
        return x + self.shift[0], y + self.shift[1], wrap(pose[2] - self.k)

    def fix(self, s, pose_at_frame):
        """One sighting with the pose at its frame's time: the shift from it. Returns the face pose then."""
        fp = face_pose(s, pose_at_frame[2], self.k)
        px, py = self._rot(pose_at_frame[0], pose_at_frame[1])
        self.shift = (fp[0] - px, fp[1] - py)
        if self.last_seen is None or s.t_pi >= self.last_seen[0]:
            self.last_seen = (s.t_pi, fp, lens_range(fp))
        return fp

    def fix_window(self, window):
        """A still window [(sighting, pose at its frame's time)]: the shift from the median of each one's shift.
        Returns how many it used."""
        shifts = []
        for s, p in window:
            self.fix(s, p)
            shifts.append(self.shift)
        if shifts:
            self.shift = (statistics.median(a for a, _ in shifts), statistics.median(b for _, b in shifts))
        return len(shifts)
