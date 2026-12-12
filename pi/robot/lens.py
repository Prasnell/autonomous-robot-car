"""Camera geometry from the lens calibration (pi/config/camera_calibration.yaml, fisheye model, stage 03).

Camera frame: x right, y down, z forward along the optical axis, mm. Level frame: the same, turned about x so that z is
horizontal along the car and y points straight down. The camera's axis points camera_pitch_deg above level
(pi/config/wheels.yaml, 2.85 deg, measured 2026-10-31 from tag heights; by eye the mount looks level, so it may be the
mount or the calibration's optical centre: the two are the same correction near the middle rows). Every use of the
vertical geometry goes through the level frame here: ground_point, bearing_deg, project_level, and robot/tags.py.
The lens centre is 87 mm above the floor on wheel set A (docs/measurements.md), more on bigger wheels
(robot/wheels.py).
Angles follow the robot convention: bearing is counter-clockwise positive, so an object to the LEFT has a positive bearing.

Pure numpy and OpenCV: no Claude, no ultralytics.
"""

import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from . import wheels

CALIBRATION = Path(__file__).resolve().parents[1] / "config" / "camera_calibration.yaml"
MIN_GROUND_MM = 290.0           # the closest floor the camera sees: 246 mm level (stage 03), 289 with the pitch
MAX_GROUND_MM = 2500.0          # beyond this a pixel row spans more than about 15 cm: not used


class Lens:
    def __init__(self, path=CALIBRATION, height_mm=None, pitch_deg=None):
        """height_mm: fixed camera height, or None to follow the wheel set on the car (robot/wheels.py).
        pitch_deg: fixed pitch (positive = the axis points up), or None for wheels.camera_pitch_deg()."""
        cal = yaml.safe_load(Path(path).read_text())
        m = cal["models"][cal["model"]]
        if cal["model"] != "fisheye":
            raise ValueError("lens.py implements the fisheye model only (the stage 03 choice)")
        self.K = np.array(m["camera_matrix"], dtype=np.float64)
        self.D = np.array(m["dist_coeffs"], dtype=np.float64).reshape(4, 1)
        self.size = (cal["image_width"], cal["image_height"])
        self._height_mm = height_mm
        self._pitch_deg = pitch_deg

    @property
    def height_mm(self):
        return wheels.camera_height_mm() if self._height_mm is None else self._height_mm

    @property
    def pitch_deg(self):
        return wheels.camera_pitch_deg() if self._pitch_deg is None else float(self._pitch_deg)

    @property
    def R_level(self):
        """Camera frame -> level frame (3 x 3). The camera's axis (0, 0, 1) maps to (0, -sin p, cos p): up."""
        a = math.radians(self.pitch_deg)
        c, s = math.cos(a), math.sin(a)
        return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])

    def to_level(self, xyz):
        """Camera-frame vectors (N x 3 or 3) -> level frame."""
        v = np.asarray(xyz, dtype=np.float64)
        return v @ self.R_level.T

    def from_level(self, xyz):
        v = np.asarray(xyz, dtype=np.float64)
        return v @ self.R_level

    def ray_level(self, u, v):
        """The level-frame direction (x right, y down, z ahead) of pixel (u, v), z component 1 in the camera frame."""
        x, y = self.normalize([[u, v]])[0]
        return self.to_level([x, y, 1.0])

    # ---------------- pixels and rays ----------------
    def normalize(self, pts):
        """Pixels (N x 2) -> undistorted normalized coordinates (x/z, y/z), N x 2."""
        p = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.fisheye.undistortPoints(p, self.K, self.D).reshape(-1, 2)

    def project(self, xyz):
        """Camera-frame points (N x 3, z > 0) -> pixels (N x 2)."""
        p = np.asarray(xyz, dtype=np.float64).reshape(-1, 1, 3)
        img, _ = cv2.fisheye.projectPoints(p, np.zeros(3), np.zeros(3), self.K, self.D)
        return img.reshape(-1, 2)

    def project_level(self, xyz):
        """Level-frame points (N x 3, ahead of the camera) -> pixels (N x 2): what the pitched camera sees."""
        return self.project(self.from_level(np.asarray(xyz, dtype=np.float64).reshape(-1, 3)))

    def bearing_deg(self, u, v=None):
        """Horizontal angle of a pixel from the car's axis (level frame), CCW positive (left positive)."""
        v = self.size[1] / 2 if v is None else v
        xl, _, zl = self.ray_level(u, v)
        return -math.degrees(math.atan2(xl, zl))

    def ground_point(self, u, v):
        """Floor point under pixel (u, v), e.g. the bottom center of a box around an object on the floor.
        Returns (forward_mm, left_mm) from the camera, or None above the horizon or out of the usable range.
        The ray is turned into the level frame first (pitch_deg), so the floor is where it falls height_mm."""
        xl, yl, zl = self.ray_level(u, v)
        if yl <= 1e-6:
            return None
        k = self.height_mm / yl                     # scale where the ray has dropped the camera's height
        fwd, left = zl * k, -xl * k
        d = math.hypot(fwd, left)
        if d < MIN_GROUND_MM * 0.9 or d > MAX_GROUND_MM:
            return None
        return fwd, left

    def ground_distance(self, u, v):
        g = self.ground_point(u, v)
        return None if g is None else math.hypot(*g)

    def size_distance(self, box, diameter_mm):
        """Lens to a round object's middle from its angular width across the box's middle row: the pitch does not
        enter, so it stays right when the car sits tilted (2026-11-19 tile ladder: the ground plane read 1670 for 1035,
        this 1070). None for a box under 2 px wide."""
        x1, y1, x2, y2 = box
        if x2 - x1 < 2:
            return None
        v = (y1 + y2) / 2
        a, b = (np.asarray(self.ray_level(u, v), dtype=np.float64) for u in (x1, x2))
        ang = math.acos(max(-1.0, min(1.0, float(a @ b / np.linalg.norm(a) / np.linalg.norm(b)))))
        return None if ang <= 0 else diameter_mm / 2 / math.tan(ang / 2)
