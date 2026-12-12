#!/usr/bin/env python3
"""Laptop-level test for calibrate_lens.py, no camera needed.

Renders checkerboard photos through a known fisheye lens, runs the calibration, and checks
that the known lens comes back. Run: python3 pi/tools/test_calibrate_lens.py
"""

import sys
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import calibrate_lens as cl  # noqa: E402

SIZE = (640, 480)
K_TRUE = np.array([[330.0, 0, 322.0], [0, 330.0, 238.0], [0, 0, 1]])
D_TRUE = np.array([0.06, -0.03, 0.012, -0.004])
SQUARE = 25.0


def render(rvec, tvec, ss=2):
    """Render the board seen through the fisheye lens. Supersampled ss times, then shrunk."""
    w, h = SIZE[0] * ss, SIZE[1] * ss
    K = K_TRUE.copy()
    K[:2] *= ss
    u, v = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
    pix = np.stack([u, v], -1).reshape(-1, 1, 2).astype(np.float64)
    ray = cv2.fisheye.undistortPoints(pix, K, D_TRUE).reshape(-1, 2)
    ray = np.hstack([ray, np.ones((len(ray), 1))])
    R, _ = cv2.Rodrigues(rvec)
    rb, tb = ray @ R, R.T @ tvec.ravel()  # ray and camera origin in board coordinates
    s = tb[2] / rb[:, 2]
    X = s[:, None] * rb - tb
    i, j = np.floor(X[:, 0] / SQUARE), np.floor(X[:, 1] / SQUARE)
    on_board = (i >= -1) & (i <= 8) & (j >= -1) & (j <= 5)  # 10 x 7 squares
    margin = (X[:, 0] > -35) & (X[:, 0] < 235) & (X[:, 1] > -35) & (X[:, 1] < 160)
    img = np.full(len(X), 90.0)
    img[margin] = 235
    img[on_board & ((i + j) % 2 == 0)] = 20
    img[s <= 0] = 90
    img = cv2.resize(img.reshape(h, w).astype(np.float32), SIZE, interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_GRAY2BGR)


def poses(n=20, seed=1):
    rng = np.random.default_rng(seed)
    objp = cl.board_points(cl.BOARD, SQUARE)
    centre = np.array([4 * SQUARE, 2.5 * SQUARE, 0])
    out = []
    while len(out) < n:
        rvec = rng.uniform(-0.5, 0.5, 3)
        rvec[2] = rng.uniform(-0.3, 0.3)
        R, _ = cv2.Rodrigues(rvec)
        ax, ay = np.radians(rng.uniform(-42, 42)), np.radians(rng.uniform(-32, 32))
        dist = rng.uniform(380, 650)
        direction = np.array([np.tan(ax), np.tan(ay), 1.0])
        tvec = (direction / np.linalg.norm(direction) * dist - R @ centre).reshape(3, 1)
        img, _ = cv2.fisheye.projectPoints(objp, rvec.reshape(1, 1, 3), tvec.reshape(1, 1, 3), K_TRUE, D_TRUE)
        xy = img.reshape(-1, 2)
        if xy[:, 0].min() > 15 and xy[:, 0].max() < SIZE[0] - 15 and xy[:, 1].min() > 15 and xy[:, 1].max() < SIZE[1] - 15:
            out.append((rvec.reshape(3, 1), tvec))
    return out


def test_helpers():
    pts = cl.board_points((9, 6), 25.0)
    assert pts.shape == (54, 1, 3) and pts[1, 0, 0] == 25.0 and pts[9, 0, 1] == 25.0
    corners = np.array([[[5, 5]], [[635, 475]]], np.float32)
    assert cl.coverage_cells([corners], SIZE) == {(0, 0), (2, 2)}


def test_recovers_fisheye_lens():
    images = []
    for k, (r, t) in enumerate(poses()):
        img = render(r, t)
        assert cl.find_corners(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)) is not None, f"pose {k} not detected"
        images.append((f"synthetic_{k:02d}.jpg", img))
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        cfg = tmp / "camera_calibration.yaml"
        lines = []
        out = cl.run_calibration(images, SQUARE, cl.BOARD, tmp, "test-run", lines.append, cfg)
        print("\n".join(lines))
        loaded = yaml.safe_load(cfg.read_text())
        assert (tmp / "undistorted.jpg").exists() and (tmp / "compare.jpg").exists()
    assert loaded == out
    assert loaded["model"] == "fisheye", loaded["model"]
    fe = loaded["models"]["fisheye"]
    K = np.array(fe["camera_matrix"])
    assert fe["rms_px"] < 0.3, fe["rms_px"]
    assert abs(K[0, 0] - K_TRUE[0, 0]) / K_TRUE[0, 0] < 0.01, K
    assert abs(K[0, 2] - K_TRUE[0, 2]) < 2 and abs(K[1, 2] - K_TRUE[1, 2]) < 2, K
    # Field of view of the true lens, for comparison with what the tool reports.
    true = {"model": "fisheye", "K": K_TRUE, "D": D_TRUE}
    fov_true, fov = cl.field_of_view(true, SIZE), fe["fov"]
    assert all(abs(fov[k] - fov_true[k]) < 1.0 for k in fov), (fov, fov_true)


class FakeGrabber:
    def __init__(self, img):
        self.img = img

    def latest(self):
        return self.img.copy()


def test_live_auto_capture():
    """Held still: one photo. Same place: no second photo. Moved: another photo."""
    p = poses(2, seed=3)
    a, b = render(*p[0]), render(*p[1])
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp / "frames").mkdir()
        lines = []
        session = cl.Session(2, SIZE, tmp, lines.append, cl.PiClock())
        grab = FakeGrabber(a)
        t = threading.Thread(target=cl.live_loop, args=(session, grab, True), daemon=True)
        t.start()
        time.sleep(2.5)
        assert len(session.snapshot()) == 1, lines
        grab.img = b
        assert session.done.wait(5), lines
        session.stopped.set()
        t.join(2)
        assert len(session.snapshot()) == 2 and session.preview is not None
        assert all("(auto): GOOD" in line for line in lines), lines


if __name__ == "__main__":
    test_helpers()
    test_recovers_fisheye_lens()
    test_live_auto_capture()
    print("all tests passed")
