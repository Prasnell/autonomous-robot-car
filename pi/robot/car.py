"""The car's size on the Pi: length, width, track and wheelbase, from pi/config/car.yaml (set B's, the base outline),
and the outline and pivot of the wheel set on the car now: length_mm(), width_mm(), half_width_mm(), wheelbase_mm(),
rear_mm() and pivot_ahead_mm() read pi/config/wheels.yaml's own values for the active set (set C: 260 x 215, rear-most
point 48 behind the rear axle, pivoting about the rear axle) and fall back to car.yaml's (sets A and B: 238 x 220,
33, the axle midpoint 86 ahead of the rear axle). Every path check, corridor, pivot sweep and clearance reads them at
use time, as robot/wheels.py front_mm() is read, so a WHEELS C in HELLO or ST takes effect at once. The module
constants below (LENGTH_MM, WIDTH_MM, HALF_WIDTH_MM, REAR_FROM_AXLE_MM, WHEELBASE_MM) stay the base outline's.

The effective half-track that turns wheel speeds into a turn rate (175 mm on sets A and B, from the yaw calibration)
is a different number from the track: skid-steer wheels slip sideways in a turn, so it is wider.

Pure Python: no Claude.
"""

import math
from pathlib import Path

import yaml

from robot import wheels

CONFIG = Path(__file__).resolve().parents[1] / "config" / "car.yaml"
_cfg = yaml.safe_load(CONFIG.read_text())

LENGTH_MM = float(_cfg["length_mm"])
WIDTH_MM = float(_cfg["width_mm"])
HALF_WIDTH_MM = WIDTH_MM / 2
TRACK_MM = float(_cfg["track_mm"]) if _cfg.get("track_mm") is not None else None   # None until measured
WHEELBASE_MM = float(_cfg["wheelbase_mm"])
REAR_FROM_AXLE_MM = LENGTH_MM - wheels.front_mm(wheels.BASE_SET)    # 33: rear axle to the rear-most point
PIVOT_SHIFT_MM = 20         # skid-steer wander: the pivot point taken this far ahead of the set's pivot centre
PIVOT_MARGIN_MM = 30        # pivot_clear_mm()'s margin on top of the reach and the ToF setback


def length_mm(ws=None):
    """Front-most to rear-most point including the wheels: the set's own (wheels.yaml, C 260), else car.yaml's 238."""
    v = wheels.own(ws, "length_mm")
    return LENGTH_MM if v is None else v


def width_mm(ws=None):
    """The widest point including the wheels: the set's own (C 215), else car.yaml's 220."""
    v = wheels.own(ws, "width_mm")
    return WIDTH_MM if v is None else v


def half_width_mm(ws=None):
    return width_mm(ws) / 2


def wheelbase_mm(ws=None):
    """Front axle to rear axle: the set's own (C 170), else car.yaml's 172.5."""
    v = wheels.own(ws, "wheelbase_mm")
    return WHEELBASE_MM if v is None else v


def rear_mm(ws=None):
    """Rear axle (the pose point) to the rear-most point: the set's length less its front point (C 260 - 212 = 48),
    else REAR_FROM_AXLE_MM (33 on sets A and B)."""
    if wheels.own(ws, "length_mm") is None:
        return REAR_FROM_AXLE_MM
    return length_mm(ws) - wheels.front_mm(ws)


def pivot_ahead_mm(ws=None):
    """Where a pivot in place turns, ahead of the rear axle: the set's own pivot_ahead_mm (C 0: the omni fronts let
    it turn about the rear axle), else half the wheelbase (86.25 on sets A and B, the skid-steer ideal)."""
    v = wheels.own(ws, "pivot_ahead_mm")
    return wheelbase_mm(ws) / 2 if v is None else v


def pivot_reach_mm(theta_deg, a, rear, half_w):
    """Furthest-forward point of the car's bounding box past the front-most point at rest, after a pivot of theta
    about a point a mm behind the front-most point (rear: that point to the rear-most point). pivot_clearance.py."""
    t = math.radians(abs(theta_deg))
    xs = [a * math.cos(t) + half_w * math.sin(t), -rear * math.cos(t) + half_w * math.sin(t)]
    return max(xs) - a


def pivot_clear_mm(ws=None, shift_mm=PIVOT_SHIFT_MM, margin_mm=PIVOT_MARGIN_MM, max_deg=180):
    """ToF reading needed ahead for the set's outline to pivot up to max_deg clear of a wall: the worst reach, about
    the set's pivot point shifted shift_mm forward (wander), plus its ToF setback and a margin. 159 on set B (the 220 x
    238 car about the axle midpoint), 117 on set C (215 x 260 about the rear axle)."""
    front = wheels.front_mm(ws)
    a = front - pivot_ahead_mm(ws) - shift_mm
    rear = front + rear_mm(ws) - a
    reach = max(pivot_reach_mm(k / 2, a, rear, half_width_mm(ws)) for k in range(0, 2 * max_deg + 1))
    return reach + wheels.tof_setback_mm(ws) + margin_mm
