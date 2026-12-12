"""AprilTag detection (tag36h11, OpenCV's aruco module) with distance, bearing and tag heading (stage 08).

Printed tags mark home and the doorway (decided 2026-10-22); anchor tags only correct the pose (2026-11-08). Sizes and roles are in pi/config/tags.yaml; the size
is the edge of the black square, which is what the detector's corners outline.

Per tag:
  distance_mm   floor distance from the camera to the tag center: horizontal (in the level frame, robot/lens.py: the
                camera's pitch taken out), so a raised tag reads the same as one on the floor at the same spot, not
                the longer slant range
  slant_mm      straight-line camera to tag center (logs only)
  height_mm     the tag center's height above the floor, measured (camera wheels.camera_height_mm() up, pitch
                wheels.camera_pitch_deg() taken out; logs only, and the check on that pitch: tag 10 reads 280)
  bearing_deg   direction of the tag center from the camera axis, CCW positive (left positive)
  heading_deg   tag heading: where the camera sits around the tag, measured from the tag's normal, CCW positive
                seen from above. 0 = squarely in front of the tag; positive = the camera is to the right of the
                normal for someone facing the tag
  pose          the car in the tag's floor frame: x out of the wall along the tag's normal, y to the right of
                someone facing the tag (x, y, z up is right-handed), theta the car's heading CCW from x
                (facing the tag squarely = 180). The car's point is the encoder pose origin, CAMERA_AHEAD_MM
                behind the camera along the car's axis.

Pose solving: the corners are undistorted through the fisheye model to normalized coordinates, then solvePnP
with SOLVEPNP_IPPE_SQUARE on an identity camera. The solution is turned into the level frame (Lens.to_level) before
any distance, bearing, height or pose is taken from it.
"""

import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

from robot.lens import Lens

CONFIG = Path(__file__).resolve().parents[1] / "config" / "tags.yaml"
# Rear axle midpoint (the encoder pose origin) to the camera lens, along the car. Measured 2026-10-24: the lens is
# 35 mm behind the front-most point (the front tyres), which is 205 mm ahead of the rear axle.
CAMERA_AHEAD_MM = 170.0


@dataclass
class Tag:
    id: int
    role: str
    size_mm: float
    corners: np.ndarray            # 4 x 2 pixels: top-left, top-right, bottom-right, bottom-left
    distance_mm: float
    bearing_deg: float
    heading_deg: float
    pose: tuple                    # (x_mm, y_mm, theta_deg) of the car in the tag's floor frame
    reproj_px: float
    slant_mm: float = None
    height_mm: float = None

    def summary(self):
        x, y, th = self.pose
        return (f"tag {self.id} ({self.role}): {self.distance_mm:.0f} mm, bearing {self.bearing_deg:+.1f}, "
                f"heading {self.heading_deg:+.1f}; car at x {x:.0f} y {y:.0f} theta {th:.1f} in the tag frame")


def load_config(path=CONFIG):
    cfg = yaml.safe_load(Path(path).read_text())
    return {int(t["id"]): t for t in cfg["tags"]}, cfg


MAP_ROLES = {0: "home", 1: "doorway"}          # map tag id -> role (robot/worldmap.py)
ANCHOR_ROLE = "anchor"                          # pose correction only, never a target (2026-11-08)
FACE_MOUNTS = ("box", "wall")                   # a flat face the ToF can see: go_to_tag ends on it with the ToF


def stand_ins(path=CONFIG, use=None):
    """{map tag id: printed tag id} from tags.yaml's in_use, or from use when given (robotd --tags): full uses the
    tags whose role is home and doorway, test the ones whose role is test_home and test_doorway. Home must be there;
    the doorway may be missing (test has none since tag 11 became an anchor, 2026-11-08), and is then left out."""
    tags, cfg = load_config(path)
    use = use or cfg.get("in_use", "full")
    if use not in ("full", "test"):
        raise ValueError(f"tags.yaml in_use must be full or test, not {use!r}")
    out = {}
    for map_id, role in MAP_ROLES.items():
        want = role if use == "full" else f"test_{role}"
        ids = [i for i, t in tags.items() if t["role"] == want]
        if len(ids) > 1 or (not ids and role == "home"):
            raise ValueError(f"tags.yaml needs exactly one tag with role {want} (in_use: {use}), found {ids}")
        if ids:
            out[map_id] = ids[0]
    return out


def anchors(path=CONFIG):
    """{printed id: tag entry} of the tags with role anchor. An anchor's map id is its printed id; it must not be
    0 or 1 (the map's home and doorway ids)."""
    tags, _ = load_config(path)
    out = {i: t for i, t in tags.items() if t["role"] == ANCHOR_ROLE}
    bad = sorted(set(out) & set(MAP_ROLES))
    if bad:
        raise ValueError(f"tags.yaml: anchor ids {bad} clash with the map's home and doorway ids (0, 1)")
    return out


def is_target(info):
    """A tag robotd may drive to (go_to_tag, go_home, docking): anything but an anchor."""
    return (info or {}).get("role") != ANCHOR_ROLE


class TagDetector:
    def __init__(self, lens=None, config=CONFIG, camera_ahead_mm=CAMERA_AHEAD_MM):
        self.lens = lens or Lens()
        self.tags, cfg = load_config(config)
        self.default_size = float(cfg.get("default_size_mm", 0)) or None
        self.camera_ahead_mm = camera_ahead_mm
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p.perspectiveRemovePixelPerCell = int(cfg.get("decode_px_per_cell", 4))     # tags.yaml
        self.detector = cv2.aruco.ArucoDetector(d, p)

    def detect(self, frame):
        """All known tags in a BGR or gray frame, nearest first."""
        gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        out = []
        for c, i in zip(corners or [], [] if ids is None else ids.ravel()):
            info = self.tags.get(int(i))
            size = float(info["size_mm"]) if info else self.default_size
            if size is None:
                continue
            t = self.solve(c.reshape(4, 2), int(i), info["role"] if info else "unknown", size)
            if t is not None:
                out.append(t)
        return sorted(out, key=lambda t: t.distance_mm)

    def solve(self, corners, tag_id, role, size):
        s = size / 2
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
        norm = self.lens.normalize(corners)
        ok, rvec, tvec = cv2.solvePnP(obj, norm.reshape(-1, 1, 2), np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            return None
        R, _ = cv2.Rodrigues(rvec)
        t = tvec.ravel()
        img = self.lens.project((R @ obj.T).T + t)
        reproj = float(np.sqrt(np.mean(np.sum((img - corners) ** 2, axis=1))))
        Rl = self.lens.R_level                          # into the level frame: the camera's pitch taken out
        R, t = Rl @ R, Rl @ t
        dist = math.hypot(t[0], t[2])                   # horizontal: x right, y down, z ahead, level
        bearing = -math.degrees(math.atan2(t[0], t[2]))
        cam = -R.T @ t                                  # camera in tag coordinates: x right, y up, z out
        fwd = R.T @ np.array([0.0, 0.0, 1.0])           # the car's level forward axis in tag coordinates
        # tag floor frame: x = tag z (out of the wall), y = tag x (right of someone facing the tag)
        theta = math.degrees(math.atan2(fwd[0], fwd[2]))
        heading = math.degrees(math.atan2(cam[0], cam[2]))
        th = math.radians(theta)
        x = cam[2] - self.camera_ahead_mm * math.cos(th)
        y = cam[0] - self.camera_ahead_mm * math.sin(th)
        return Tag(tag_id, role, size, corners, dist, bearing, heading, (x, y, theta), reproj,
                   float(np.linalg.norm(t)), self.lens.height_mm - float(t[1]))


def draw(frame, tags):
    for t in tags:
        pts = t.corners.astype(int)
        cv2.polylines(frame, [pts], True, (0, 200, 255), 2)
        x, y = pts[0]
        cv2.putText(frame, f"{t.role} {t.distance_mm / 1000:.2f}m {t.bearing_deg:+.0f}d h{t.heading_deg:+.0f}",
                    (int(x), max(12, int(y) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1, cv2.LINE_AA)
    return frame
