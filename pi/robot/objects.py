"""Objects from YOLO for robotd's behaviours (stage 09: Spin scan and Approach, pulled ahead for Demo 3, 2026-10-30):
labels, object sightings, the scan_360 clustering and its contact sheet, and the live YOLO stage of the vision loop.

  canonical(label)   what the person said ("oranges", "a ball") to the COCO class the detector reports, or None
  YoloObjects        the vision loop's object stage: YOLO on the frame, bearing and distance (robot/vision.py fuse:
                     the ToF inside its centre cone, the ground plane outside it, the camera height of the wheel set
                     on the car), as robot.vision.Obj
  sighting(obj, t)   an Obj as the go_to_tag controller's Sighting: the gap from the front tyres to the object's
                     near side
  Scan               one scan_360: every frame's detections tagged with the pose at that frame (the gyro heading),
                     clustered into objects with a home-frame bearing and position
  contact_sheet()    the frames with detections, annotated, as one JPEG-ready image

Distances: the ground plane gives the camera's distance to where the object's box meets the floor, about under its
middle for a round thing (docs/measurements.md). The gap to its near side takes off RADIUS_MM for the class and the
35 mm from the lens to the front tyres. Pure Python and OpenCV; only YoloObjects' detector needs the YOLO venv.
Nothing here depends on Claude.
"""

import math
import statistics
import time
from dataclasses import dataclass

import cv2
import numpy as np

from robot import gototag, wheels
from robot.tags import CAMERA_AHEAD_MM

COCO = ("person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
        "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
        "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
        "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
        "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
        "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone",
        "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
        "hair drier", "toothbrush")
SYNONYMS = {"ball": "sports ball", "football": "sports ball", "tennis ball": "sports ball", "phone": "cell phone",
            "mobile": "cell phone", "mug": "cup", "glass": "cup", "sofa": "couch", "television": "tv",
            "plant": "potted plant", "teddy": "teddy bear", "doughnut": "donut", "table": "dining table",
            "mandarin": "orange", "tangerine": "orange", "clementine": "orange", "pickleball": "sports ball",
            "pickle ball": "sports ball"}
BALL_WORDS = ("ball", "balls")  # any other "<something> ball" (a white ball, my neon yellow ball) is sports ball
# Half the object's depth on the floor: the ground plane measures to about its middle, the gap is to its near side.
RADIUS_MM = {"orange": 38, "apple": 40, "banana": 20, "sports ball": 35, "donut": 45, "cup": 40, "bottle": 35,
             "teddy bear": 80, "book": 15, "cell phone": 10, "remote": 15, "mouse": 30}
RADIUS_DEFAULT_MM = 30

# scan clustering
CLUSTER_MM = 200                # detections of one class whose floor positions are this close (or CLUSTER_FRAC of
CLUSTER_FRAC = 0.25             # their distance) are one object; without a distance, within CLUSTER_DEG of bearing
CLUSTER_DEG = 15.0
MIN_FRAMES = 2                  # an object seen on one frame only counts when its confidence is at least...
SOLO_CONF = 0.60
SHEET_COLS, SHEET_ROWS = 4, 3
THUMB = (320, 180)


def canonical(label):
    """'Oranges', 'an orange', 'the ball' -> the COCO class name, or None if the detector has no such class."""
    s = " ".join(str(label).lower().replace("_", " ").split())
    for art in ("the ", "an ", "a ", "my ", "some "):
        if s.startswith(art):
            s = s[len(art):]
    for cand in (s, s[:-1] if s.endswith("s") else None, s[:-2] if s.endswith("es") else None):
        if cand in COCO:
            return cand
        if cand in SYNONYMS:
            return SYNONYMS[cand]
    if s.split() and s.split()[-1] in BALL_WORDS:
        return "sports ball"
    return None


def radius_mm(cls):
    return RADIUS_MM.get(cls, RADIUS_DEFAULT_MM)


def floor_mm(obj):
    """Camera to the object's middle on the floor: the ground plane, else the fused distance (ToF), else None."""
    return obj.ground_mm if obj.ground_mm is not None else obj.dist_mm


def gap_mm(obj):
    """Front tyres to the object's near side, or None."""
    d = floor_mm(obj)
    return None if d is None else d - radius_mm(obj.cls) - wheels.camera_to_front_mm()


def gap_from(dist_mm, src, cls):
    """Front tyres to the object's near side from a fused distance: a ToF reading is to the near side from the ToF
    face (the wheel set's setback behind the tyres, 50 mm on set B); a ground-plane one is the camera to the object's
    middle."""
    if dist_mm is None:
        return None
    if src == "tof":
        return dist_mm - wheels.tof_setback_mm()
    return dist_mm - radius_mm(cls) - wheels.camera_to_front_mm()


def sighting(obj, t_pi):
    """An Obj as the go_to_tag controller's Sighting (tag_id -1): its gap_mm is the object's gap_mm above."""
    d = floor_mm(obj)
    if d is None:
        return None
    near = d - radius_mm(obj.cls)
    return gototag.Sighting(t_pi, -1, near, obj.bearing_deg, near)


def pick(objs, cls, near_bearing=None):
    """The object of class cls to follow in one frame: nearest in bearing to near_bearing, else the most confident."""
    c = [o for o in objs if o.cls == cls]
    if not c:
        return None
    if near_bearing is not None:
        return min(c, key=lambda o: abs(o.bearing_deg - near_bearing))
    return max(c, key=lambda o: o.conf)


class YoloObjects:
    """The vision loop's object stage: frame -> [robot.vision.Obj] with bearing and distance."""

    def __init__(self, tof_fn, lens=None, detector=None):
        from robot import findball
        from robot.lens import Lens
        from robot.vision import Detector
        self.lens = lens or Lens()
        self.detector = detector or Detector()
        self.tof_fn = tof_fn                    # () -> {"c": mm, "t_pi": ms} or None (the newest TOF line)
        self.sizes, self.level_ratio = findball.level_check()   # the ball's range only when the car is level

    def __call__(self, t_pi, frame):
        from robot.vision import Obj, fuse
        if frame is None:
            return [], {}
        t0 = time.monotonic()
        dets = self.detector(frame)
        ms = {"yolo": round((time.monotonic() - t0) * 1000, 1)}
        tof = self.tof_fn()
        out = []
        for cls, conf, box in dets:
            b = self.lens.bearing_deg((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
            out.append(fuse(Obj(cls, conf, box, b), self.lens, tof, t_pi, self.sizes, self.level_ratio))
        return out, ms


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


@dataclass
class Det:
    t: int
    cls: str
    conf: float
    bearing_cam: float          # in the picture, CCW positive
    heading: float              # the car's heading at the frame (home frame when anchored)
    home_bearing: float
    dist_mm: float              # camera to the object (fused), or None
    dist_src: str
    x_mm: float = None          # the object's middle on the floor, in the pose's frame
    y_mm: float = None


class Scan:
    """Detections during one scan_360, each tagged with the pose at its frame, and the frames to show."""

    def __init__(self):
        self.dets = []
        self.frames = []        # (t, heading, small annotated BGR image, [(cls, conf)])
        self.n_frames = 0

    def add(self, t, pose, objs, frame=None, annotate=None):
        """pose: (x, y, h) at the frame's time. annotate(frame, objs) -> image, when frame is given."""
        self.n_frames += 1
        x, y, h = pose
        H = math.radians(h)
        cx, cy = x + CAMERA_AHEAD_MM * math.cos(H), y + CAMERA_AHEAD_MM * math.sin(H)
        for o in objs:
            hb = wrap(h + o.bearing_deg)
            d = o.dist_mm               # fused (robot/vision.py): the ToF inside its cone, the ground plane outside
            ox = oy = None
            if d is not None:
                mid = d + radius_mm(o.cls) if o.dist_src == "tof" else d
                ox, oy = cx + mid * math.cos(math.radians(hb)), cy + mid * math.sin(math.radians(hb))
            self.dets.append(Det(t, o.cls, o.conf, o.bearing_deg, h, hb, d, o.dist_src, ox, oy))
        if objs and frame is not None:
            img = annotate(frame, objs) if annotate else frame
            self.frames.append((t, h, cv2.resize(img, THUMB, interpolation=cv2.INTER_AREA),
                                [(o.cls, o.conf) for o in objs]))

    def objects(self, pose_now=None):
        """The objects found: one per cluster, best first (confidence x frames). pose_now (x, y, h at the end of the
        scan) gives each a bearing and distance from where the car is now: a TURN by rel_bearing_deg (it pivots
        about the car, not the camera, which swings round on a 170 mm arm during the scan) puts it ahead."""
        out = []
        for cls in sorted({d.cls for d in self.dets}):
            clusters = []
            for d in sorted((d for d in self.dets if d.cls == cls), key=lambda d: -d.conf):
                for c in clusters:
                    ref = c[0]
                    if d.x_mm is not None and ref.x_mm is not None:
                        same = math.hypot(d.x_mm - ref.x_mm, d.y_mm - ref.y_mm) <= max(
                            CLUSTER_MM, CLUSTER_FRAC * max(d.dist_mm, ref.dist_mm))
                    else:
                        same = abs(wrap(d.home_bearing - ref.home_bearing)) <= CLUSTER_DEG
                    if same:
                        c.append(d)
                        break
                else:
                    clusters.append([d])
            for c in clusters:
                best = max(x.conf for x in c)
                if len(c) < MIN_FRAMES and best < SOLO_CONF:
                    continue
                w = [x.conf for x in c]
                sx = sum(wi * math.cos(math.radians(x.home_bearing)) for wi, x in zip(w, c))
                sy = sum(wi * math.sin(math.radians(x.home_bearing)) for wi, x in zip(w, c))
                hb = math.degrees(math.atan2(sy, sx))
                ds = [x for x in c if x.dist_mm is not None]
                tof = [x.dist_mm for x in ds if x.dist_src == "tof"]
                dist = statistics.median(tof) if len(tof) >= 2 else (statistics.median(x.dist_mm for x in ds)
                                                                     if ds else None)
                src = "tof" if len(tof) >= 2 else ("ground" if ds else None)
                if src == "ground":
                    dist = statistics.median(x.dist_mm for x in ds if x.dist_src != "tof") if any(
                        x.dist_src != "tof" for x in ds) else dist
                xs = [x for x in ds if x.x_mm is not None]
                o = {"label": cls, "conf": round(best, 2), "frames": len(c), "bearing_deg": round(hb, 1),
                     "dist_mm": None if dist is None else int(round(dist)), "dist_src": src,
                     "gap_mm": None if dist is None else int(round(gap_from(dist, src, cls))),
                     "x_mm": int(round(statistics.median(x.x_mm for x in xs))) if xs else None,
                     "y_mm": int(round(statistics.median(x.y_mm for x in xs))) if xs else None,
                     "t_first": min(x.t for x in c), "t_best": max(c, key=lambda x: x.conf).t}
                if pose_now is not None:
                    px, py, ph = pose_now
                    if o["x_mm"] is not None:           # from the car's pose point now to the object's middle
                        o["bearing_deg"] = round(math.degrees(math.atan2(o["y_mm"] - py, o["x_mm"] - px)), 1)
                        o["dist_from_car_mm"] = int(round(math.hypot(o["x_mm"] - px, o["y_mm"] - py)))
                    o["rel_bearing_deg"] = round(wrap(o["bearing_deg"] - ph), 1)
                out.append(o)
        out.sort(key=lambda o: -o["conf"] * min(o["frames"], 10))
        return out

    def contact_sheet(self, found=()):
        """Up to 12 frames with detections: each found object's best frame first, then evenly through the scan."""
        if not self.frames:
            return None
        n = SHEET_COLS * SHEET_ROWS
        chosen = []
        for o in found:
            f = min(self.frames, key=lambda f: abs(f[0] - o["t_best"]))
            if f not in chosen:
                chosen.append(f)
        rest = [f for f in self.frames if f not in chosen]
        step = max(1, len(rest) // max(1, n - len(chosen)))
        chosen += rest[::step][:max(0, n - len(chosen))]
        chosen = sorted(chosen[:n], key=lambda f: f[0])
        t0 = self.frames[0][0]
        w, h = THUMB
        sheet = np.zeros((h * SHEET_ROWS, w * SHEET_COLS, 3), np.uint8)
        for k, (t, hd, img, _) in enumerate(chosen):
            r, c = divmod(k, SHEET_COLS)
            tile = img.copy()
            cv2.putText(tile, f"{(t - t0) / 1000:.1f}s  heading {hd:+.0f}", (6, h - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 255, 255), 1, cv2.LINE_AA)
            sheet[r * h:(r + 1) * h, c * w:(c + 1) * w] = tile
        return sheet
