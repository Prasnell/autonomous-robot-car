"""Simulated YOLO detections from the fake car's true pose (pi/sim/fake_esp32.py, sim_world.Truth), for robotd's
vision loop in tests (scan_360, approach_object). No camera, no YOLO.

Each object is a class name and a floor position (home frame, its middle) with a radius. A frame sees it when it is
inside the camera's view (|bearing| up to 45 degrees), not nearer than the closest floor the camera sees (its bottom
must be in the picture: about 290 mm from the lens, robot/lens.py MIN_GROUND_MM), not further than max_mm (the detector's range
for a small object, measured tomorrow by pi/tools/yolo_check.py), and not hidden behind a box of the world
(its top showing over a low box is enough). Seen ones
are detected with probability p_detect, with a confidence, a bearing error and a distance error, and come out as
robot.vision.Obj with a pixel box from the real lens model (so the ground plane and the contact sheet work as for
the camera) and the same ToF fusion (robot/vision.py fuse, the fake's TOF centre reading).

    SimObjects(src, {"orange": ("orange", 1200, 300)}, ...)    # src: a sim_tags.SimTagSource (its world and truth)
"""

import math
import random
import time

from robot import wheels
from robot.lens import MIN_GROUND_MM, Lens
from robot.objects import radius_mm
from robot.tags import CAMERA_AHEAD_MM
from robot.vision import EDGE_PX, Obj, fuse

FOV_HALF_DEG = 45.0


class SimObjects:
    def __init__(self, src, objects, max_mm=2000.0, p_detect=0.95, conf=0.8, bearing_noise=0.8, dist_noise=0.03,
                 hide=(), seed=2, lens=None, extra=(), tilt=None, near_mm=None, edge=None):
        """objects: {name: (cls, x_mm, y_mm[, radius_mm])}. hide: (start_s, end_s[, name]) windows with no detection.
        extra: (cls, conf) false positives seen at a random bearing on every 20th frame (the clips' couch).
        tilt: (car pose) -> degrees the camera sits pitched up beyond its calibration (the car straddling two
        surfaces), or None: the box is drawn through that pitch while fuse assumes the calibrated one.
        near_mm: seen down to this camera range, the box's bottom cut at the picture's edge as the camera gives it (no
        ground range, "bottom out of view"; the size range stays): run 20261122-090000-demo saw the yellow ball 227 mm
        out. None: nothing nearer than the camera's floor (MIN_GROUND_MM), as before.
        edge: {"y2_px", "p", "conf", "tilt_deg"}: a box whose bottom reaches y2_px is detected with probability p at
        about conf, drawn tilt_deg further pitched (the ground range against the size range: not level). The floor
        on 2026-11-22: the ball near the bottom edge in 1 frame of 3 at conf 0.36 to 0.47."""
        from robot import findball
        self.src, self.objects = src, dict(objects)
        self.max_mm, self.p, self.conf = max_mm, p_detect, conf
        self.bearing_noise, self.dist_noise = bearing_noise, dist_noise
        self.hide = list(hide)
        self.rng = random.Random(seed)
        self.lens = lens or Lens()
        self.t0 = time.monotonic()
        self.extra = list(extra)
        self.n = 0
        self.tilt = tilt
        self.sizes, self.level_ratio = findball.level_check()
        self._tilted = {}
        self.near_mm, self.edge = near_mm, edge

    def hidden(self, name):
        t = time.monotonic() - self.t0
        return any(a <= t < b and (not rest or rest[0] == name) for a, b, *rest in self.hide)

    def view(self, car, ox, oy):
        """(bearing deg, camera-to-middle distance mm, camera position) from a true car pose."""
        x, y, h = car
        H = math.radians(h)
        cx, cy = x + CAMERA_AHEAD_MM * math.cos(H), y + CAMERA_AHEAD_MM * math.sin(H)
        b = (math.degrees(math.atan2(oy - cy, ox - cx)) - h + 180) % 360 - 180
        return b, math.hypot(ox - cx, oy - cy), (cx, cy)

    def box(self, bearing, dist, r, tilt_deg=0.0):
        """The object's pixel box: a sphere-ish thing of radius r whose middle is dist away on the floor."""
        lens = self.lens
        if tilt_deg:
            key = round(tilt_deg, 2)
            if key not in self._tilted:
                self._tilted[key] = Lens(height_mm=self.lens.height_mm, pitch_deg=self.lens.pitch_deg + key)
            lens = self._tilted[key]
        hc = wheels.camera_height_mm()
        z = dist * math.cos(math.radians(bearing))
        xr = -dist * math.sin(math.radians(bearing))            # camera x is to the right
        pts = [(xr, hc, z), (xr - r, hc - r, z), (xr + r, hc - r, z), (xr, hc - 2 * r, z)]
        px = lens.project_level(pts)           # level-frame points through the pitched camera
        us, vs = px[:, 0], px[:, 1]
        return float(min(us)), float(min(vs)), float(max(us)), float(px[0][1])

    def __call__(self, t_pi, frame):
        self.n += 1
        car = self.src.follow()
        tof = None
        fake = self.src.fake
        if fake is not None and fake.frame_count:
            tof = {"c": fake.center, "t_pi": t_pi}
        out = []
        for name, spec in self.objects.items():
            cls, ox, oy = spec[:3]
            r = spec[3] if len(spec) > 3 else radius_mm(cls)
            b, d, (cx, cy) = self.view(car, ox, oy)
            if abs(b) > FOV_HALF_DEG or d > self.max_mm or self.hidden(name) \
                    or d < (MIN_GROUND_MM + 5 if self.near_mm is None else self.near_mm):
                continue
            if self.src.world.blocked((cx, cy, wheels.camera_height_mm()), (ox, oy, 1.8 * r)):   # its top shows
                continue
            if self.rng.random() > self.p:
                continue
            bn = b + self.rng.gauss(0, self.bearing_noise)
            dn = d * (1 + self.rng.gauss(0, self.dist_noise))
            tilt = self.tilt(car) if self.tilt else 0.0
            box = self.box(bn, dn, r, tilt)
            conf = self.conf
            if self.edge is not None and box[3] >= self.edge["y2_px"]:
                if self.rng.random() > self.edge["p"]:
                    continue
                conf = self.edge["conf"]
                if self.edge.get("tilt_deg"):
                    box = self.box(bn, dn, r, tilt + self.edge["tilt_deg"])
            if box[3] >= self.lens.size[1] - EDGE_PX:
                if self.near_mm is None:
                    continue
                if box[1] >= self.lens.size[1] - EDGE_PX:
                    continue
                box = (box[0], box[1], box[2], float(self.lens.size[1] - 1))
            o = Obj(cls, min(0.99, max(0.36, conf + self.rng.gauss(0, 0.05))), box,
                    self.lens.bearing_deg((box[0] + box[2]) / 2, (box[1] + box[3]) / 2))
            out.append(fuse(o, self.lens, tof, t_pi, self.sizes, self.level_ratio))
        if self.extra and self.n % 20 == 0:
            for cls, conf in self.extra:
                b = self.rng.uniform(-40, 40)
                box = self.box(b, 1500, 200)
                out.append(fuse(Obj(cls, conf, box, b), self.lens, None, t_pi))
        return out, {"yolo": 0.0}
