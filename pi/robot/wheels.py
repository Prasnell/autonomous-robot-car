"""Wheel sets on the Pi side (fw 2.3.0): which set is on the car, and the heights and geometry that follow from it.

The ESP32 owns the active set and its ticks/mm (WHEELS A|B, WHEELS CAL, docs/protocol.md). The bridge passes every
HELLO and ST `wheels=` here (note()), so any process with a bridge (robotd, the bench tools) knows the set, and
camera_height_mm() / tof_height_mm() follow it: the set's own measured height if wheels.yaml gives one (set C), else
the base set's measured heights plus the difference in wheel radius.
The front tyres move with the set, the sensors do not (ToF face TOF_AHEAD_MM, lens tags.CAMERA_AHEAD_MM ahead of the
rear axle): tof_setback_mm(), front_mm(), camera_to_front_mm() and half_track_mm() follow the set too. Every gap to
the front tyres, dock threshold and wheel-speed turn rate on the Pi reads them here at use time, never at import, so
a WHEELS C reported by the ESP32 takes effect at once (sets A and B: 50, 205, 35, 175 as before; set C: 59, 212, 42,
100).
A process without a bridge (replays, unit tests) stays on the base set unless it calls set_active().
fw 2.4.6: the ESP32's HELLO gives the active set's Tier 0 extra (t0x=) and its slide after the wheels lock (slide=, mm at
100 mm/s): note() keeps them per set, and tier0_extra_mm() / slide_mm() mirror the firmware the Pi talks to (0 for a set
no HELLO has reported, and for firmware before 2.4.6, which has neither). moving_turn_factor() is the Pi's own number
from wheels.yaml (set C 0.40, others 1): the share of a wheel-speed turn the body makes while moving.
fw 2.4.7 puts the slide in forward stops only: back_slide_mm() is the slide a backward DRIVE's early stop allows for,
slide_mm() on fw 2.4.6 and 0 on any other firmware (from HELLO fw=).
Diameters and base heights: pi/config/wheels.yaml.

Pure Python: no Claude.
"""

import re
import threading
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config" / "wheels.yaml"
_cfg = yaml.safe_load(CONFIG.read_text())
SETS = tuple(_cfg["sets"])
BASE_SET = _cfg["base_set"]

_lock = threading.Lock()
_active = BASE_SET
_fw = {}                                            # set -> {"t0x": mm, "slide": mm at 100 mm/s}, from HELLO (fw 2.4.6)
_fw_version = None                                  # (major, minor, patch) from the last HELLO fw=, None before one


def diameter_mm(ws=None):
    return float(_cfg["sets"][ws or active()]["diameter_mm"])


def raise_mm(ws=None):
    """How much higher the chassis sits on this set than on the base set (radius difference)."""
    return (diameter_mm(ws) - diameter_mm(BASE_SET)) / 2


def own(ws, key):
    """A set's own measured value from wheels.yaml, or None."""
    v = _cfg["sets"][ws or active()].get(key)
    return None if v is None else float(v)


def camera_height_mm(ws=None):
    v = own(ws, "camera_height_mm")
    return v if v is not None else float(_cfg["camera_height_mm"]) + raise_mm(ws)


def camera_pitch_deg():
    """How far the camera's view axis points above level, degrees (wheels.yaml camera_pitch_deg; 0 if absent)."""
    return float(_cfg.get("camera_pitch_deg", 0.0))


def tof_height_mm(ws=None):
    v = own(ws, "tof_height_mm")
    return v if v is not None else float(_cfg["tof_height_mm"]) + raise_mm(ws)


def _num(v):
    """A whole number as an int (50, not 50.0), so gaps, log lines and replies read as they did with the old integer
    constants; anything else as a float."""
    v = float(v)
    return int(v) if v.is_integer() else v


TOF_AHEAD_MM = _num(_cfg["tof_ahead_mm"])           # ToF face ahead of the rear axle: the chassis, every set


def tof_setback_mm(ws=None):
    """Front tyres (the front-most point) ahead of the ToF face on this set: its own tof_setback_mm (set C 59), else
    wheels.yaml's (50, sets A and B). A ToF reading less this is a gap to the tyres."""
    v = own(ws, "tof_setback_mm")
    return _num(v if v is not None else _cfg["tof_setback_mm"])


def front_mm(ws=None):
    """Rear axle (the pose point) to the front-most point, the front tyres: its own front_mm (set C 212, by tape
    2026-12-05), else the ToF face plus the setback (205 on sets A and B)."""
    v = own(ws, "front_mm")
    return _num(v if v is not None else TOF_AHEAD_MM + tof_setback_mm(ws))


def camera_to_front_mm(ws=None):
    """The camera lens behind the front-most point: 35 on sets A and B, 42 on set C."""
    from robot.tags import CAMERA_AHEAD_MM     # robot.tags pulls in OpenCV: only when asked
    return _num(front_mm(ws) - CAMERA_AHEAD_MM)


def half_track_mm(ws=None):
    """Effective half-track that turns a wheel speed difference into a body turn rate (rad/s = (vr - vl) / (2 x
    this)): its own half_track_mm (set C 100, pivoting about the rear axle), else wheels.yaml's (175, sets A and B)."""
    v = own(ws, "half_track_mm")
    return _num(v if v is not None else _cfg["half_track_mm"])


def moving_turn_factor(ws=None):
    """Share of the wheel-speed turn (at half_track_mm) the body makes with both wheels going forward: its own
    moving_turn_factor (set C 0.40: the omni fronts slide sideways), else 1."""
    v = own(ws, "moving_turn_factor")
    return 1.0 if v is None else v


def turn_half_track_mm(vl, vr, ws=None):
    """The half-track that turns these wheel speeds into the body's turn rate (rad/s = (vr - vl) / (2 x this)): the
    pivot's half_track_mm() for a pivot (vl = -vr), half_track_mm() / moving_turn_factor() with both wheels going the
    same way, in between by how much the car moves along. Sets A and B: half_track_mm() always."""
    f = moving_turn_factor(ws)
    span = abs(vl) + abs(vr)
    m = abs(vl + vr) / span if span else 0.0
    return half_track_mm(ws) / (1.0 - m * (1.0 - f))


def moving_half_track_mm(ws=None):
    """turn_half_track_mm() with both wheels going forward: the steering of follow_path and ARC's outer path."""
    return half_track_mm(ws) / moving_turn_factor(ws)


def pivot_overshoot_mm_s(ws=None):
    """How far the measured forward wheel runs over the preset at a pivot's start (wheels.yaml pivot_overshoot_mm_s,
    per set, else the top-level value): the ESP32's Tier 0 takes the measured speed when it is the larger, so the Pi's
    pivot threshold does too (gohome.pivot_tier0_mm)."""
    v = own(ws, "pivot_overshoot_mm_s")
    return float(_cfg.get("pivot_overshoot_mm_s", 0)) if v is None else v


def tier0_extra_mm(ws=None):
    """Mm the ESP32 adds to every REMOTE Tier 0 threshold on this set (HELLO t0x=, fw 2.4.6; 0 if not reported)."""
    return _num(_fw.get(ws or active(), {}).get("t0x", 0))


def slide_mm(v, ws=None):
    """The set's slide after the wheels lock at v mm/s, in the ESP32's stop distance (HELLO slide= x (v / 100)^2,
    fw 2.4.6; 0 if not reported)."""
    return float(_fw.get(ws or active(), {}).get("slide", 0.0)) * (abs(v) / 100) ** 2


def fw_version():
    return _fw_version


def back_slide_mm(v, ws=None):
    """The slide the ESP32 allows for when it ends a backward DRIVE early: slide_mm() on fw 2.4.6 only (2.4.7 puts the
    slide in forward stops only, and earlier firmware has none). A pivot back-up adds it (gohome.pivot_back_mm)."""
    return slide_mm(v, ws) if _fw_version == (2, 4, 6) else 0.0


def note_fw(ws, t0x=None, slide=None, fw=None):
    """What a HELLO reported for set ws (tests and replays call it directly)."""
    with _lock:
        d = _fw.setdefault(ws, {})
        if t0x is not None:
            d["t0x"] = float(t0x)
        if slide is not None:
            d["slide"] = float(slide)
        if fw is not None:
            _set_version(fw)


def _set_version(fw):
    global _fw_version
    m = re.match(r"(\d+)\.(\d+)\.(\d+)", str(fw))
    _fw_version = tuple(map(int, m.groups())) if m else None


def active():
    return _active


def set_active(ws):
    """Returns True if the set changed. Unknown names are ignored (returns False)."""
    global _active
    if ws not in SETS:
        return False
    with _lock:
        changed, _active = ws != _active, ws
    return changed


def note(msg):
    """A parsed HELLO or ST (robot/protocol.py). Firmware before 2.3.0 sends no wheels=: the base set."""
    if msg.get("type") in ("HELLO", "ST"):
        ws = str(msg.get("wheels", BASE_SET))
        if msg.get("type") == "HELLO" and ws in SETS:
            with _lock:                       # a HELLO without them (before fw 2.4.6): that firmware has neither
                _fw[ws] = {"t0x": float(msg.get("t0x", 0)), "slide": float(msg.get("slide", 0.0))}
                _set_version(msg.get("fw"))
        return set_active(ws)
    return False
