"""ToF range correction on the Pi side (docs/tof_far_range.md; pi/config/tof_correction.yaml, measured on calibration
day by pi/tools/tof_scale.py).

The ToF reads 5% to 8% short at 0.6 to 1.6 m (2026-10-30). The correction is a straight line, true = k x reading + b,
fitted to the TOF centre reading (c) against tape on a flat wall. It is applied to distance estimates only:
object distances (robot/vision.py fuse, scan_360, approach_object) and the UNTIL threshold the Pi works out for a
stand-off (raw_for). Never to Tier 0, which runs on the ESP32 on its own raw readings, and never to the Pi's
clearance checks (robotd _can_move, the path guards, obstacles): those keep the raw reading, which errs short, the
safe side. Outside valid_mm, and before it is measured, readings pass through unchanged.

Pure Python: no Claude.
"""

from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config" / "tof_correction.yaml"


def load(path=CONFIG):
    try:
        c = yaml.safe_load(Path(path).read_text()) or {}
    except OSError:
        c = {}
    return {"measured": bool(c.get("measured")), "k": float(c.get("k", 1.0)), "b": float(c.get("b", 0.0)),
            "valid_mm": tuple(c.get("valid_mm", (250, 2100))), "run": c.get("run")}


_cfg = load()


def reload(path=CONFIG):
    global _cfg
    _cfg = load(path)
    return _cfg


def measured():
    return _cfg["measured"]


def correct(mm):
    """True distance (mm) for a raw ToF reading; unchanged when not measured, None, or outside the fitted range."""
    if mm is None or not _cfg["measured"]:
        return mm
    lo, hi = _cfg["valid_mm"]
    if not lo <= mm <= hi:
        return mm
    return _cfg["k"] * mm + _cfg["b"]


def raw_for(true_mm):
    """The raw reading the ToF gives at a true distance (the inverse), for a threshold the ESP32 compares raw."""
    if not _cfg["measured"] or _cfg["k"] <= 0:
        return true_mm
    raw = (true_mm - _cfg["b"]) / _cfg["k"]
    lo, hi = _cfg["valid_mm"]
    return raw if lo <= raw <= hi else true_mm
