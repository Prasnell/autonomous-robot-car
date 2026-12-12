"""Vision module (stage 08): YOLO detections with bearing and distance, AprilTags, annotated frames.

Per frame:
  - YOLO (an NCNN export, the model and its input size in pi/config/vision.yaml) gives class, confidence and box.
  - Bearing of each box from the lens calibration (robot.lens), CCW positive.
  - Distance: inside the ToF's center cone (columns 2 to 5, about +/- 15 degrees) the ToF center reading is used
    when it agrees with the ground-plane estimate, or when there is no ground-plane estimate (the box's bottom is
    not on visible floor). Elsewhere, and for small floor objects the ToF looks over, the ground-plane estimate
    from the box's bottom edge (camera 87 mm up on wheel set A, level; robot/wheels.py). dist_src is "tof" or "ground", or None with no estimate.
    The ToF reading goes through the Pi-side range correction first (robot/tofcal.py, measured on calibration day).
  - AprilTags (robot.tags) with distance, bearing, tag heading and the car's pose in the tag frame.
  - An annotated copy of the frame.
Records follow docs/logging.md detections/1 (plus "tags").

The detector needs ultralytics and ncnn (~/venvs/yolo/bin/python). Everything else runs on the system Python, so
the robot stack can use the geometry and the fusion without the venv. Nothing here depends on Claude.
"""

import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import yaml

from robot import tofcal
from robot.lens import Lens

CONFIG = Path(__file__).resolve().parents[1] / "config" / "vision.yaml"
MODELS_DIR = Path.home() / "models" / "yolo"
TOF_CONE_DEG = 15.0             # ToF columns 2 to 5 of 8 over its 60 degree view
TOF_FAR_MM = 2000               # at or beyond this the ToF center is background, not an object
TOF_MAX_AGE_MS = 300            # an older ToF reading is not fused
AGREE_FRAC = 0.30               # ToF and ground plane agree within 30% (or AGREE_MM)
AGREE_MM = 150
EDGE_PX = 2                     # a box touching the bottom edge: its true bottom is out of view


@dataclass
class Obj:
    cls: str
    conf: float
    box: tuple                  # x1, y1, x2, y2 pixels
    bearing_deg: float
    dist_mm: float = None
    dist_src: str = None
    ground_mm: float = None
    tof_mm: int = None
    note: str = ""
    size_mm: float = None       # lens to its middle from its angular width (a class with a known size), else None
    level: bool = None          # ground plane and size agree (the car level on one surface); None: not checked

    def record(self):
        r = {"class": self.cls, "conf": round(self.conf, 3), "bearing_deg": round(self.bearing_deg, 1),
             "dist_mm": None if self.dist_mm is None else int(round(self.dist_mm)), "dist_src": self.dist_src,
             "box": [int(round(v)) for v in self.box]}
        if self.ground_mm is not None:
            r["ground_mm"] = int(round(self.ground_mm))
        if self.size_mm is not None:
            r["size_mm"] = int(round(self.size_mm))
        if self.level is not None:
            r["level"] = self.level
        if self.note:
            r["note"] = self.note
        return r


@dataclass
class Result:
    t_pi: int
    objects: list = field(default_factory=list)
    tags: list = field(default_factory=list)
    tof: dict = None
    ms: dict = field(default_factory=dict)       # time per stage


def settings(path=CONFIG):
    """pi/config/vision.yaml as {"model": absolute model path, "name": its folder name, "imgsz": (h, w), "conf_min"}."""
    cfg = yaml.safe_load(Path(path).read_text())
    m = Path(str(cfg["model"])).expanduser()
    m = m if m.is_absolute() else MODELS_DIR / m
    return {"model": m, "name": m.name, "imgsz": tuple(int(v) for v in cfg["imgsz"]),
            "conf_min": float(cfg["conf_min"])}


class Detector:
    """YOLO on NCNN through ultralytics, set by pi/config/vision.yaml (any argument given overrides it). Imported
    lazily: only this class needs the venv. .name is the model's folder name, for the logs."""

    def __init__(self, model=None, imgsz=None, conf=None, warmup=True, config=CONFIG):
        from ultralytics import YOLO
        s = settings(config)
        model = Path(model) if model is not None else s["model"]
        if not model.exists():
            raise FileNotFoundError(f"YOLO model {model} not found (pi/config/vision.yaml model)")
        self.name = model.name
        t0 = time.monotonic()
        self.model = YOLO(str(model), task="detect")
        self.imgsz, self.conf = imgsz or s["imgsz"], conf if conf is not None else s["conf_min"]
        self.load_ms = round((time.monotonic() - t0) * 1000)
        self.warmup_ms = None
        if warmup:
            # The first predict builds the predictor and loads the NCNN net: seconds of work that holds the GIL. Done
            # here, before robotd opens the serial link, so it cannot starve the bridge's HB thread (run
            # 20261031-090300-demo: a 1268 ms HB gap during the first frame's predict tripped the ESP32 watchdog).
            import numpy as np
            t0 = time.monotonic()
            self.model.predict(np.zeros((360, 640, 3), np.uint8), imgsz=self.imgsz, conf=self.conf, verbose=False)
            self.warmup_ms = round((time.monotonic() - t0) * 1000)

    def __call__(self, frame):
        r = self.model.predict(frame, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
        names = r.names
        return [(names[int(c)], float(p), tuple(float(v) for v in b))
                for b, p, c in zip(r.boxes.xyxy.tolist(), r.boxes.conf.tolist(), r.boxes.cls.tolist())]


def fuse(obj, lens, tof, t_pi, sizes=None, level_ratio=None):
    """Fill dist_mm / dist_src from the ToF (center cone) or the ground plane.

    sizes: {class: diameter mm} (find_ball: the ball) and level_ratio: for those classes the ground-plane range is
    trusted only when it agrees with the size range within that factor, which says the car sits level on one surface.
    The ground plane assumes the camera's pitch; a car straddling tile and hardwood read 60 to 370% long (2026-11-19).
    Not level: no range at all (neither the ground plane nor the ToF, whose beam tilts the same way), note says why."""
    x1, y1, x2, y2 = obj.box
    u, v = (x1 + x2) / 2, y2
    if y2 < lens.size[1] - EDGE_PX:
        obj.ground_mm = lens.ground_distance(u, v)
    else:
        obj.note = "bottom out of view"
    if sizes and obj.cls in sizes and level_ratio and x1 > EDGE_PX and x2 < lens.size[0] - EDGE_PX \
            and y1 > EDGE_PX:
        obj.size_mm = lens.size_distance(obj.box, sizes[obj.cls])
        if obj.ground_mm is not None and obj.size_mm:
            ratio = obj.ground_mm / obj.size_mm
            obj.level = 1 / level_ratio <= ratio <= level_ratio
            if not obj.level:
                obj.note = (obj.note + "; " if obj.note else "") + (
                    f"not level: ground {obj.ground_mm:.0f} vs size {obj.size_mm:.0f}")
                obj.ground_mm = None
                return obj
    c = None
    if tof is not None and t_pi - tof.get("t_pi", t_pi) <= TOF_MAX_AGE_MS and abs(obj.bearing_deg) <= TOF_CONE_DEG:
        c = tof.get("c")
        obj.tof_mm = c
        c = tofcal.correct(c)           # Pi-side range correction (docs/tof_far_range.md); identity until measured
    if c is not None and c < TOF_FAR_MM:
        g = obj.ground_mm
        if g is None or abs(c - g) <= max(AGREE_MM, AGREE_FRAC * g):
            obj.dist_mm, obj.dist_src = float(c), "tof"
            return obj
        obj.note = (obj.note + "; " if obj.note else "") + f"ToF {c} disagrees, something else in the cone"
    if obj.ground_mm is not None:
        obj.dist_mm, obj.dist_src = obj.ground_mm, "ground"
    return obj


class Vision:
    def __init__(self, lens=None, detector=None, tags=None):
        self.lens = lens or Lens()
        self.detector = detector                 # None: no YOLO (tags only), or any callable frame -> [(cls, conf, box)]
        self.tags = tags

    def process(self, frame, t_pi, tof=None):
        if (frame.shape[1], frame.shape[0]) != tuple(self.lens.size):
            raise ValueError(f"frame is {frame.shape[1]}x{frame.shape[0]}, the lens calibration is for "
                             f"{self.lens.size[0]}x{self.lens.size[1]}")
        res = Result(t_pi, tof=tof)
        if self.detector is not None:
            t0 = time.monotonic()
            dets = self.detector(frame)
            res.ms["yolo"] = round((time.monotonic() - t0) * 1000, 1)
            for cls, conf, box in dets:
                b = self.lens.bearing_deg((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
                res.objects.append(fuse(Obj(cls, conf, box, b), self.lens, tof, t_pi))
        if self.tags is not None:
            t0 = time.monotonic()
            res.tags = self.tags.detect(frame)
            res.ms["tags"] = round((time.monotonic() - t0) * 1000, 1)
        return res

    @staticmethod
    def record(res, frame_name, heading_deg=None):
        tof = None if res.tof is None else {k: res.tof[k] for k in ("l", "c", "r") if k in res.tof}
        return {"schema": "detections/1", "t_pi": res.t_pi, "frame": frame_name, "heading_deg": heading_deg,
                "tof": tof, "objects": [o.record() for o in res.objects],
                "tags": [{"id": t.id, "role": t.role, "dist_mm": int(round(t.distance_mm)),
                          "bearing_deg": round(t.bearing_deg, 1), "heading_deg": round(t.heading_deg, 1),
                          "pose": [int(round(t.pose[0])), int(round(t.pose[1])), round(t.pose[2], 1)],
                          "reproj_px": round(t.reproj_px, 2)} for t in res.tags],
                "ms": res.ms}

    def annotate(self, frame, res):
        out = frame.copy()
        h, w = out.shape[:2]
        cv2.line(out, (w // 2, 0), (w // 2, 8), (255, 255, 255), 1)
        for deg in (-TOF_CONE_DEG, TOF_CONE_DEG):              # the ToF center cone at the horizon
            u = self.lens.project([[math.tan(math.radians(-deg)), 0, 1]])[0][0]
            cv2.line(out, (int(u), int(self.lens.K[1, 2]) - 6), (int(u), int(self.lens.K[1, 2]) + 6), (0, 255, 0), 1)
        for o in res.objects:
            x1, y1, x2, y2 = (int(v) for v in o.box)
            col = (0, 255, 0) if o.dist_src == "tof" else (255, 160, 0) if o.dist_src == "ground" else (0, 0, 255)
            cv2.rectangle(out, (x1, y1), (x2, y2), col, 2)
            d = "?" if o.dist_mm is None else f"{o.dist_mm / 1000:.2f}m {o.dist_src}"
            cv2.putText(out, f"{o.cls} {o.conf:.2f} {o.bearing_deg:+.0f}d {d}", (x1, max(12, y1 - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)
        if res.tags:
            from robot.tags import draw
            draw(out, res.tags)
        if res.tof:
            cv2.putText(out, f"ToF l {res.tof.get('l')} c {res.tof.get('c')} r {res.tof.get('r')}", (6, h - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        return out
