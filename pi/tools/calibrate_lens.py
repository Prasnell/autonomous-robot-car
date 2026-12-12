#!/usr/bin/env python3
"""Stage 03 lens calibration for the 120 degree USB camera.

Pattern: docs/checkerboard_9x6_25mm.svg. 10 x 7 squares of 25 mm, so 9 x 6 inner corners.
Print it at 100% ("actual size", not "fit to page"), tape it flat on stiff card, and measure
the real square size: measure across 9 squares with a ruler and divide by 9.

Capture (over SSH):
  python3 pi/tools/calibrate_lens.py --square-mm 25.0
Open the live view it prints (http://<pi>.local:8080) in a browser on the same network. It
shows the camera with the corners drawn when the board is found, which photos are taken, and
which parts of the image are covered. Hold the board still for about half a second in a new
position and a photo is taken by itself (--manual turns that off). Enter takes a photo now,
u + Enter drops the last good photo, q + Enter finishes early. It stops at 20 good photos and
computes the calibration. The live view is open to anyone on the network while the tool runs.

Recompute from photos already taken (no camera):
  python3 pi/tools/calibrate_lens.py --square-mm 25.0 --from-dir ~/runs/<run_id>/frames

Three lens models are fitted and compared by reprojection error (pixels, lower is better):
  standard   OpenCV pinhole, 5 distortion terms (k1 k2 p1 p2 k3)
  rational   OpenCV pinhole, 8 terms (adds k4 k5 k6), often better on wide lenses
  fisheye    OpenCV fisheye, 4 terms (k1 to k4)
The fisheye model is chosen unless another model's error is more than 10% lower (see
choose_model). The choice is written as `model:` in pi/config/camera_calibration.yaml, and
all three results are stored there, each with the field of view it implies.

Output in ~/runs/<run_id>/ (docs/logging.md): meta.json, calibrate.log, frames/<t_pi>.jpg
(good photos), frames/<t_pi>_corners.jpg (corners drawn), frames/<t_pi>_miss.jpg (board not
found, kept for checking why), undistorted_<model>.jpg and
compare.jpg (original and each undistorted version stacked).
"""

import argparse
import re
import select
import socket
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
import yaml

from camera_common import DEVICE, FPS, HEIGHT, REPO, WIDTH, PiClock, git_commit, new_run, open_camera

BOARD = (9, 6)  # inner corners (columns, rows)
CONFIG_PATH = REPO / "pi" / "config" / "camera_calibration.yaml"
TERM = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)


# ---------- corner detection ----------

def find_corners(gray, board=BOARD):
    """Return an (N, 1, 2) float32 array of inner corners, or None if the board is not found."""
    ok, corners = cv2.findChessboardCornersSB(
        gray, board, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        return corners.astype(np.float32).reshape(-1, 1, 2)
    ok, corners = cv2.findChessboardCorners(
        gray, board, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if ok:
        corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), TERM)
        return corners.astype(np.float32).reshape(-1, 1, 2)
    return None


def board_points(board, square_mm):
    """Corner positions on the flat board in mm, z = 0, shape (N, 1, 3)."""
    cols, rows = board
    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_mm
    pts = np.zeros((cols * rows, 1, 3), np.float64)
    pts[:, 0, :2] = grid
    return pts


def coverage_cells(corner_sets, size, n=3):
    """Set of (row, col) cells of an n x n grid that contain at least one corner."""
    w, h = size
    cells = set()
    for c in corner_sets:
        for x, y in c.reshape(-1, 2):
            cells.add((min(int(y * n / h), n - 1), min(int(x * n / w), n - 1)))
    return cells


def coverage_map(cells, n=3):
    return "\n".join("  " + "".join("[x]" if (r, c) in cells else "[ ]" for c in range(n)) for r in range(n))


# ---------- calibration ----------

def _per_image_errors(objp, imgpts, project):
    errs, sq, count = [], 0.0, 0
    for i, img in enumerate(imgpts):
        proj = project(i).reshape(-1, 2)
        d = np.linalg.norm(proj - img.reshape(-1, 2), axis=1)
        errs.append(float(np.sqrt(np.mean(d ** 2))))
        sq += float(np.sum(d ** 2))
        count += len(d)
    return float(np.sqrt(sq / count)), errs


def calibrate_standard(objp, imgpts, size, rational=False):
    flags = cv2.CALIB_RATIONAL_MODEL if rational else 0
    objs = [objp.astype(np.float32)] * len(imgpts)
    _, K, D, rvecs, tvecs = cv2.calibrateCamera(objs, imgpts, size, None, None, flags=flags, criteria=TERM)
    D = D.ravel()[:8 if rational else 5]  # OpenCV pads the rational result to 14 terms with zeros
    rms, errs = _per_image_errors(objp, imgpts, lambda i: cv2.projectPoints(objs[i], rvecs[i], tvecs[i], K, D)[0])
    return {"model": "rational" if rational else "standard", "K": K, "D": D,
            "rms_px": rms, "per_image_px": errs, "used": list(range(len(imgpts)))}


def calibrate_fisheye(objp, imgpts, size, log=print):
    """Fisheye fit. Photos that make the fit ill-conditioned are dropped and named in the log."""
    used = list(range(len(imgpts)))
    flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW
    while True:
        objs = [objp] * len(used)
        imgs = [imgpts[i].astype(np.float64) for i in used]
        try:
            _, K, D, rvecs, tvecs = cv2.fisheye.calibrate(objs, imgs, size, None, None, flags=flags, criteria=TERM)
            break
        except cv2.error as e:
            m = re.search(r"input array (\d+)", str(e))
            if m and len(used) > 6:
                bad = used.pop(int(m.group(1)))
                log(f"fisheye: photo {bad} is ill-conditioned, dropped")
            elif flags & cv2.fisheye.CALIB_CHECK_COND:
                log("fisheye: condition check failed, retrying without it")
                flags &= ~cv2.fisheye.CALIB_CHECK_COND
            else:
                raise
    rms, errs = _per_image_errors(
        objp, imgs, lambda i: cv2.fisheye.projectPoints(objp, rvecs[i], tvecs[i], K, D)[0])
    return {"model": "fisheye", "K": K, "D": D.ravel(), "rms_px": rms, "per_image_px": errs, "used": used}


def choose_model(results, margin=0.10):
    """Fisheye, unless another model's error is more than `margin` lower.

    Inside the area the board covered, all three models usually fit about equally well, so
    the lowest error alone picks on noise. Outside that area (the image corners) the pinhole
    models can bend the wrong way, and the fisheye model is built for wide lenses.
    """
    fisheye = next(r for r in results if r["model"] == "fisheye")
    better = [r for r in results if r["rms_px"] < (1 - margin) * fisheye["rms_px"]]
    return min(better, key=lambda r: r["rms_px"]) if better else fisheye


def undistort_points(result, pts):
    pts = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    if result["model"] == "fisheye":
        return cv2.fisheye.undistortPoints(pts, result["K"], result["D"]).reshape(-1, 2)
    return cv2.undistortPointsIter(pts, result["K"], result["D"], None, None, TERM).reshape(-1, 2)


def field_of_view(result, size):
    """Horizontal, vertical and diagonal field of view in degrees, from the image edges."""
    w, h = size
    cx, cy = result["K"][0, 2], result["K"][1, 2]

    def span(a, b):
        u = undistort_points(result, [a, b])
        ang = np.degrees(np.arctan(np.linalg.norm(u, axis=1)))
        return float(ang.sum())

    return {"h_deg": round(span((0, cy), (w - 1, cy)), 1),
            "v_deg": round(span((cx, 0), (cx, h - 1)), 1),
            "d_deg": round(span((0, 0), (w - 1, h - 1)), 1)}


def undistort_image(img, result, keep=0.0):
    """Undistort one image. keep = 0 crops to valid pixels only, 1 keeps the whole original view."""
    h, w = img.shape[:2]
    K, D = result["K"], result["D"]
    if result["model"] == "fisheye":
        newK = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(K, D, (w, h), np.eye(3), balance=keep)
        m1, m2 = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), newK, (w, h), cv2.CV_16SC2)
    else:
        newK, _ = cv2.getOptimalNewCameraMatrix(K, D, (w, h), keep, (w, h))
        m1, m2 = cv2.initUndistortRectifyMap(K, D, None, newK, (w, h), cv2.CV_16SC2)
    return cv2.remap(img, m1, m2, cv2.INTER_LINEAR)


def label(img, text):
    out = img.copy()
    cv2.putText(out, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(out, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    return out


def result_yaml(r, size):
    return {
        "rms_px": round(r["rms_px"], 4),
        "camera_matrix": [[round(float(v), 4) for v in row] for row in r["K"]],
        "dist_coeffs": [float(f"{v:.8g}") for v in r["D"]],
        "photos_used": len(r["used"]),
        "worst_photo_px": round(max(r["per_image_px"]), 3),
        "fov": field_of_view(r, size),
    }


def run_calibration(images, square_mm, board, run_dir, run_id, emit, config_path=CONFIG_PATH):
    """images: list of (name, BGR image). Returns the dict written to the YAML file."""
    size = (images[0][1].shape[1], images[0][1].shape[0])
    names, imgpts = [], []
    for name, img in images:
        c = find_corners(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), board)
        if c is None:
            emit(f"skip {name}: board not found")
            continue
        names.append(name)
        imgpts.append(c)
    if len(imgpts) < 8:
        raise SystemExit(f"only {len(imgpts)} usable photos, need at least 8 (20 is better)")
    emit(f"calibrating with {len(imgpts)} photos, image {size[0]}x{size[1]}, "
         f"board {board[0]}x{board[1]} inner corners, square {square_mm} mm")
    cells = coverage_cells(imgpts, size)
    emit(f"coverage {len(cells)}/9 zones\n{coverage_map(cells)}")

    objp = board_points(board, square_mm)
    results = [calibrate_standard(objp, imgpts, size),
               calibrate_standard(objp, imgpts, size, rational=True),
               calibrate_fisheye(objp, imgpts, size, log=emit)]
    for r in results:
        fov = field_of_view(r, size)
        worst = int(np.argmax(r["per_image_px"]))
        emit(f"{r['model']:9s} rms={r['rms_px']:.3f} px  photos={len(r['used'])}  "
             f"worst={names[r['used'][worst]]} ({r['per_image_px'][worst]:.3f} px)  "
             f"fov h={fov['h_deg']} v={fov['v_deg']} d={fov['d_deg']} deg")
        emit(f"          fx={r['K'][0, 0]:.1f} fy={r['K'][1, 1]:.1f} cx={r['K'][0, 2]:.1f} cy={r['K'][1, 2]:.1f} "
             f"D={np.array2string(r['D'], precision=4, separator=' ', max_line_width=200)}")
    best = choose_model(results)
    emit(f"chosen model: {best['model']}")

    # Undistorted views of one photo, for checking by eye.
    sample = images[0][1]
    rows = [label(sample, "original")]
    for r in results:
        und = undistort_image(sample, r, keep=0.0)
        cv2.imwrite(str(run_dir / f"undistorted_{r['model']}.jpg"), und)
        rows.append(label(und, f"{r['model']} rms {r['rms_px']:.3f}px"))
    cv2.imwrite(str(run_dir / "compare.jpg"), np.vstack(rows))
    cv2.imwrite(str(run_dir / "undistorted.jpg"), undistort_image(sample, best, keep=0.0))
    emit(f"saved undistorted.jpg ({best['model']}), undistorted_<model>.jpg, compare.jpg")

    out = {
        "schema": "camera_calibration/1",
        "date": datetime.now().astimezone().isoformat(timespec="seconds"),
        "run_id": run_id,
        "git_pi": git_commit(),
        "camera": "Innomaker U20CAM-1080p-S1, 120 degree lens, USB 0c45:6366",
        "image_width": size[0],
        "image_height": size[1],
        "board_inner_corners": list(board),
        "square_mm": square_mm,
        "photos": len(imgpts),
        "model": best["model"],
        "models": {r["model"]: result_yaml(r, size) for r in results},
    }
    config_path.parent.mkdir(parents=True, exist_ok=True)
    header = ("# Lens calibration from pi/tools/calibrate_lens.py. Do not edit by hand, re-run the tool.\n"
              "# camera_matrix and dist_coeffs are for the image size above. `model` names the one to use.\n"
              "# standard/rational: use cv2.undistort and friends. fisheye: use cv2.fisheye.*.\n")
    config_path.write_text(header + yaml.safe_dump(out, sort_keys=False, default_flow_style=None, width=120))
    emit(f"saved {config_path}")
    return out


# ---------- capture ----------

STILL_PX = 2.0  # mean corner movement between live frames that still counts as "held still"
STILL_S = 0.6  # how long the board must be held still before an auto photo
NEW_FRAC = 0.08  # a new photo needs the corners to sit this fraction of the width away from every earlier one
OUTLINE = [0, BOARD[0] - 1, BOARD[0] * BOARD[1] - 1, BOARD[0] * (BOARD[1] - 1)]  # outer inner corners

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Lens calibration</title>
<style>body{margin:0;background:#111;color:#ddd;font:16px sans-serif;text-align:center}
img{width:100%;max-width:960px}p{margin:8px 16px}</style></head>
<body><img src="/stream" alt="camera">
<p>Green border: board found, hold still and a photo is taken. Amber: already have a photo there, move on.
Red: board not found, some squares are out of view or covered. Blue outlines: photos taken so far.
Tinted zones: parts of the image already covered.</p></body></html>
"""


def find_corners_fast(gray, board=BOARD):
    """Quick detector for the live view (about 30 ms). Photos are checked again with find_corners."""
    ok, corners = cv2.findChessboardCornersSB(gray, board, flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
    return corners.astype(np.float32).reshape(-1, 1, 2) if ok else None


class Grabber(threading.Thread):
    """Reads the camera continuously so a photo is always a fresh frame, not a buffered one."""

    def __init__(self, cap):
        super().__init__(daemon=True)
        self.cap, self.frame, self.running = cap, None, True
        self.lock = threading.Lock()

    def run(self):
        while self.running:
            ok, f = self.cap.read()
            if ok:
                with self.lock:
                    self.frame = f

    def latest(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()


class Session:
    """Photos taken so far, shared by the terminal, the auto-capture loop and the live view."""

    def __init__(self, target, size, run_dir, emit, clock):
        self.target, self.size, self.run_dir, self.emit, self.clock = target, size, run_dir, emit, clock
        self.good = []  # (name, image, corners)
        self.tries = 0
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.stopped = threading.Event()
        self.preview, self.preview_seq = None, 0
        self.preview_cond = threading.Condition()

    def take(self, frame, how):
        """Check a frame with the accurate detector and keep it if the board is found."""
        corners = find_corners(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        frames = self.run_dir / "frames"
        with self.lock:
            self.tries += 1
            name = f"{self.clock.ms()}"
            if corners is None:
                cv2.imwrite(str(frames / f"{name}_miss.jpg"), frame)
                self.emit(f"try {self.tries} ({how}): board NOT found. Every square in view, none covered?")
                return False
            cv2.imwrite(str(frames / f"{name}.jpg"), frame)
            drawn = frame.copy()
            cv2.drawChessboardCorners(drawn, BOARD, corners, True)
            cv2.imwrite(str(frames / f"{name}_corners.jpg"), drawn)
            xy = corners.reshape(-1, 2)
            width_pct = 100 * (xy[:, 0].max() - xy[:, 0].min()) / self.size[0]
            centre = xy.mean(axis=0)
            self.good.append((name, frame, corners))
            cells = coverage_cells([g[2] for g in self.good], self.size)
            self.emit(f"try {self.tries} ({how}): GOOD frames/{name}.jpg, board {width_pct:.0f}% of width, "
                      f"centre ({centre[0]:.0f},{centre[1]:.0f}). good {len(self.good)}/{self.target}, "
                      f"zones {len(cells)}/9")
            print(coverage_map(cells), flush=True)
            if len(self.good) >= self.target:
                self.done.set()
        return True

    def drop_last(self):
        with self.lock:
            if self.good:
                self.emit(f"dropped {self.good.pop()[0]}")

    def snapshot(self):
        with self.lock:
            return list(self.good)

    def is_new(self, xy):
        far = NEW_FRAC * self.size[0]
        return all(np.linalg.norm(g[2].reshape(-1, 2) - xy, axis=1).mean() > far for g in self.snapshot())

    def publish(self, img):
        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.preview_cond:
                self.preview, self.preview_seq = jpg.tobytes(), self.preview_seq + 1
                self.preview_cond.notify_all()

    def wait_preview(self, seq, timeout=1.0):
        with self.preview_cond:
            self.preview_cond.wait_for(lambda: self.preview_seq != seq or self.stopped.is_set(), timeout)
            return self.preview, self.preview_seq


def draw_preview(frame, corners, msg, colour, good, size, target):
    img = frame.copy()
    w, h = size
    cells = coverage_cells([g[2] for g in good], size)
    tint = img.copy()
    for r, c in cells:
        cv2.rectangle(tint, (c * w // 3, r * h // 3), ((c + 1) * w // 3, (r + 1) * h // 3), (0, 160, 0), -1)
    img = cv2.addWeighted(tint, 0.18, img, 0.82, 0)
    for i in (1, 2):
        cv2.line(img, (i * w // 3, 0), (i * w // 3, h), (128, 128, 128), 1)
        cv2.line(img, (0, i * h // 3), (w, i * h // 3), (128, 128, 128), 1)
    for g in good:
        pts = g[2].reshape(-1, 2)[OUTLINE].astype(np.int32)
        cv2.polylines(img, [pts], True, (255, 160, 0), 1, cv2.LINE_AA)
    if corners is not None:
        cv2.drawChessboardCorners(img, BOARD, corners, True)
    cv2.rectangle(img, (0, 0), (w - 1, h - 1), colour, 6)
    for text, y in ((f"good {len(good)}/{target}   zones {len(cells)}/9", 26), (msg, h - 14)):
        cv2.putText(img, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, text, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def live_loop(session, grab, auto):
    """Detect the board on every frame, draw the live view, and take auto photos."""
    red, amber, green = (0, 0, 255), (0, 170, 255), (0, 200, 0)
    prev, still_since = None, None
    while not session.stopped.is_set():
        frame = grab.latest()
        if frame is None:
            time.sleep(0.05)
            continue
        now = time.monotonic()
        corners = find_corners_fast(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if corners is None:
            prev, still_since = None, None
            msg, colour = "board not found: every square in view, none covered", red
        else:
            xy = corners.reshape(-1, 2)
            if prev is None or np.abs(xy - prev).mean() > STILL_PX:
                still_since = now
            prev = xy
            if not session.is_new(xy):
                msg, colour = "already have this position: move the board", amber
            elif not auto:
                msg, colour = "found: press Enter for a photo", green
            elif now - still_since >= STILL_S and not session.done.is_set():
                session.take(frame, "auto")
                msg, colour, still_since = "photo taken", green, now
            else:
                msg, colour = f"found: hold still {now - still_since:.1f} / {STILL_S} s", green
        session.publish(draw_preview(frame, corners, msg, colour, session.snapshot(), session.size, session.target))


def serve_live(session, host, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/":
                body = PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                seq = -1
                try:
                    while not session.stopped.is_set():
                        jpg, new_seq = session.wait_preview(seq)
                        if jpg is None or new_seq == seq:
                            continue
                        seq = new_seq
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def lan_urls(port):
    urls = [f"http://{socket.gethostname()}.local:{port}"]
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))  # picks the LAN interface, sends nothing
            urls.append(f"http://{s.getsockname()[0]}:{port}")
    except OSError:
        pass
    return urls


TIPS = """\
Hold the board upright facing the camera, 0.4 to 0.8 m away, by its white margin. Every
square must be in view, so keep the bottom edge clearly above the table edge in the image.
Over the 20 photos: put it in every part of the image, especially the corners and edges
(the edges are where a wide lens bends most), tilt it up to 30 to 45 degrees in different
directions, and vary the distance.
Enter = photo now, u + Enter = drop last good photo, q + Enter = finish early.
"""


def capture(args, run_dir, emit, clock):
    cap, cam = open_camera(args.device, args.width, args.height, FPS)
    size = (cam["width"], cam["height"])
    emit(f"camera {cam['fourcc']} {cam['width']}x{cam['height']}")
    grab = Grabber(cap)
    grab.start()
    t_end = time.monotonic() + 5
    while grab.latest() is None and time.monotonic() < t_end:
        time.sleep(0.05)
    session = Session(args.target, size, run_dir, emit, clock)
    auto = not args.manual
    live = threading.Thread(target=live_loop, args=(session, grab, auto), daemon=True)
    live.start()
    server = serve_live(session, args.host, args.port) if args.port else None
    print(TIPS)
    if server:
        print("Live view: " + "  or  ".join(lan_urls(args.port)))
    print("Auto photos: " + ("on, hold the board still for about half a second" if auto else "off"))
    print()
    try:
        while not session.done.is_set():
            ready, _, _ = select.select([sys.stdin], [], [], 0.2)
            if not ready:
                continue
            line = sys.stdin.readline()
            cmd = line.strip().lower()
            if line == "" or cmd == "q":
                break
            if cmd == "u":
                session.drop_last()
                continue
            for s in range(int(args.delay), 0, -1):
                print(f"  {s}...", flush=True)
                time.sleep(1)
            frame = grab.latest()
            if frame is None:
                emit("no frame from camera yet")
                continue
            session.take(frame, "enter")
    except KeyboardInterrupt:
        print()
        emit("capture stopped")
    finally:
        session.stopped.set()
        with session.preview_cond:
            session.preview_cond.notify_all()
        live.join(timeout=2)
        if server:
            server.shutdown()
            server.server_close()
        grab.running = False
        grab.join(timeout=1)
        cap.release()
    return [(name, img) for name, img, _ in session.snapshot()]


def load_dir(folder):
    files = sorted(p for p in Path(folder).expanduser().glob("*.jpg") if not p.stem.endswith(("_corners", "_miss")))
    return [(p.name, cv2.imread(str(p))) for p in files]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--square-mm", type=float, required=True, help="measured square size in mm")
    ap.add_argument("--target", type=int, default=20, help="good photos to collect")
    ap.add_argument("--delay", type=float, default=0, help="seconds to wait after Enter before the photo")
    ap.add_argument("--manual", action="store_true", help="no auto photos, Enter only")
    ap.add_argument("--port", type=int, default=8080, help="live view web port, 0 = off")
    ap.add_argument("--host", default="0.0.0.0", help="live view address to listen on")
    ap.add_argument("--from-dir", help="calibrate from saved photos instead of the camera")
    ap.add_argument("--device", default=DEVICE)
    ap.add_argument("--width", type=int, default=WIDTH)
    ap.add_argument("--height", type=int, default=HEIGHT)
    ap.add_argument("--config", default=str(CONFIG_PATH))
    ap.add_argument("--tag", default="s03")
    args = ap.parse_args()

    run_id, run_dir = new_run(args.tag, {"tool": "calibrate_lens", "square_mm": args.square_mm,
                                         "board_inner_corners": list(BOARD), "from_dir": args.from_dir,
                                         "size": [args.width, args.height]})
    clock = PiClock()
    log = open(run_dir / "calibrate.log", "w", buffering=1)

    def emit(text):
        log.write(f"{clock.ms()} {text}\n")
        print(text, flush=True)

    emit(f"run_id={run_id}")
    images = load_dir(args.from_dir) if args.from_dir else capture(args, run_dir, emit, clock)
    if not images:
        emit("no photos, nothing to calibrate")
        return 1
    run_calibration(images, args.square_mm, BOARD, run_dir, run_id, emit, Path(args.config))
    print(f"\nrun folder: {run_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
