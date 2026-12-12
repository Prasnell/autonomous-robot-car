#!/usr/bin/env python3
"""Stage 08 tests on saved frames, no car: lens geometry, AprilTags, ToF fusion, the vision module, the recorder.

  lens        floor points and bearings projected through the fisheye calibration and back: within 1% / 0.2 deg
  pitch       the camera pitch (wheels.yaml camera_pitch_deg, 2.85 up): the ground plane with and without it on the
              same pixel (an orange's bottom at 0.5 to 2 m), the horizon row, a level lens equals the old maths,
              tonight's tag height (280 mm reads about 199 with no pitch, 280 with it), where tag 10 leaves the top
  tags        a tag rendered into a saved stage 03 frame through the real lens model at known poses (ray traced
              at 4x and averaged down): id, distance within 2% and heading within 3 deg to 3 m (3% and 15 deg at
              4 to 5 m, where the tag is about 30 px and IPPE's mirror solution may win), bearing within 1 deg, and the sign conventions (left =
              positive bearing; right of the normal = positive heading)
  printed     the printed home tag PDF, assembled from its 4 tiles: decodes as id 0 at 325.1 mm
  fusion      ToF in the center cone agreeing / far / disagreeing, outside the cone, box cut by the image edge
  frames      the vision module over the 32 saved 640x360 frames: records valid detections/1, annotated frames;
              with ~/venvs/yolo/bin/python also YOLO (the model in pi/config/vision.yaml) and its time per frame
  tag drop    tag 10 at 2.65 m in run 20261102-090100-s08rec (OpenCV 4.10 misread its bits at the default)
  recorder    record.py against the fake ESP32, replaying the saved frames: 10 fps, every frame with a fresh ToF
              and pose

Run: python3 pi/tools/test_vision.py            (about 1 minute; YOLO part skipped)
     ~/venvs/yolo/bin/python pi/tools/test_vision.py   (adds YOLO)
"""

import glob
import json
import math
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import record  # noqa: E402
import sim.fake_esp32 as fe  # noqa: E402
from robot.lens import Lens  # noqa: E402
from robot.tags import TagDetector  # noqa: E402
from robot.vision import Obj, Vision, fuse  # noqa: E402

failures = []
FRAMES = [f for f in sorted(glob.glob(str(Path.home() / "runs" / "*-s03" / "frames" / "*.jpg")))
          if cv2.imread(f).shape[:2] == (360, 640)]          # the calibrated size; stage 03 also saved 640x480
REPO = Path(__file__).resolve().parents[2]


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


FRAME_MS_MAX = 140   # YOLO and tags per frame: yolo26s runs the loop at about 8 Hz (2026-11-02), 7 Hz is the floor
TAG_UP_MM = 220                                               # tag center above the floor (make_tags.py)
R_FACING = np.array([[1.0, 0, 0], [0, -1, 0], [0, 0, -1]])   # tag x = camera right, tag y = up, tag z toward camera


class _Scaled:
    """The lens at SS times the resolution (K scaled; fisheye distortion is in normalized units, unchanged)."""

    def __init__(self, lens, ss):
        self.K, self.D = lens.K.copy(), lens.D
        self.K[:2] *= ss
        self.K[0, 2] += (ss - 1) / 2                  # pixel centers: (u + 0.5) * ss - 0.5
        self.K[1, 2] += (ss - 1) / 2

    def normalize(self, pts):
        p = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.fisheye.undistortPoints(p, self.K, self.D).reshape(-1, 2)


SS = 4                                               # render at 4x and downsample: edges blur as on a real camera


def render_tag(lens, tag_id, size_mm, R, t, background):
    """Ray-trace the tag (with its white border) into a frame: every pixel's ray through the fisheye model,
    rendered at SS x the resolution and averaged down. R and t place the tag in the LEVEL frame (robot/lens.py:
    y straight down, z ahead along the car); the picture is what the camera, pitched lens.pitch_deg up, sees."""
    Rc = lens.R_level.T                                           # level frame -> camera frame
    R, t = Rc @ R, Rc @ np.asarray(t, dtype=np.float64)
    h0, w0 = background.shape[:2]
    h, w = h0 * SS, w0 * SS
    background = cv2.resize(background, (w, h), interpolation=cv2.INTER_LINEAR)
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    n = _Scaled(lens, SS).normalize(np.stack([uu.ravel(), vv.ravel()], 1))
    rays = np.concatenate([n, np.ones((len(n), 1))], 1)          # camera frame directions
    normal, origin = R[:, 2], t
    denom = rays @ normal
    s = (origin @ normal) / np.where(np.abs(denom) < 1e-9, 1e-9, denom)
    pts = rays * s[:, None] - origin                              # relative to the tag center, camera frame
    tx, ty = pts @ R[:, 0], pts @ R[:, 1]                         # tag-plane coordinates, mm
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    tex = cv2.aruco.generateImageMarker(d, tag_id, 800, borderBits=1)
    tex = cv2.copyMakeBorder(tex, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=255)   # 10 cells, 100 px each
    full = size_mm * 10 / 8
    col = (tx / full + 0.5) * tex.shape[1]
    row = (0.5 - ty / full) * tex.shape[0]
    inside = (s > 0) & (col >= 0) & (col < tex.shape[1] - 1) & (row >= 0) & (row < tex.shape[0] - 1)
    out = cv2.cvtColor(background, cv2.COLOR_BGR2GRAY).ravel().astype(np.float32)
    samp = cv2.remap(tex.astype(np.float32), col.reshape(h, w).astype(np.float32), row.reshape(h, w).astype(np.float32),
                     cv2.INTER_LINEAR).ravel()
    out[inside] = samp[inside]
    return cv2.resize(out.reshape(h, w), (w0, h0), interpolation=cv2.INTER_AREA).astype(np.uint8)


def expected(R, t, ahead):
    cam = -R.T @ t
    fwd = R.T @ np.array([0, 0, 1.0])
    th = math.degrees(math.atan2(fwd[0], fwd[2]))
    return (math.hypot(t[0], t[2]), -math.degrees(math.atan2(t[0], t[2])), math.degrees(math.atan2(cam[0], cam[2])),
            (cam[2] - ahead * math.cos(math.radians(th)), cam[0] - ahead * math.sin(math.radians(th)), th))


def test_lens(lens):
    worst = 0
    for fwd, left in ((300, 0), (500, 200), (800, -300), (1000, 400), (1500, 0), (2000, -500)):
        u, v = lens.project_level([[-left, lens.height_mm, fwd]])[0]
        g = lens.ground_point(u, v)
        err = 0 if g is None else math.hypot(g[0] - fwd, g[1] - left) / math.hypot(fwd, left)
        worst = max(worst, err if g else 1)
    check("lens: floor points back from their pixels within 1%", worst < 0.01, f"worst {worst * 100:.2f}%")
    worst = 0
    for b in (-45, -30, -10, 0, 10, 30, 45):
        u, v = lens.project_level([[-math.tan(math.radians(b)) * 1000, 0, 1000]])[0]
        worst = max(worst, abs(lens.bearing_deg(u, v) - b))
    check("lens: bearings back from their pixels within 0.2 deg", worst < 0.2, f"worst {worst:.3f} deg")
    u, v = lens.project_level([[0, lens.height_mm, 200]])[0]
    check("lens: floor 200 mm ahead is out of view or rejected", v > lens.size[1] or lens.ground_point(u, v) is None,
          f"pixel row {v:.0f}")


def test_pitch(bg):
    from robot import gototag, wheels
    check("pitch: wheels.camera_pitch_deg() reads the config (2.85 up), the default Lens uses it",
          wheels.camera_pitch_deg() == 2.85 and Lens().pitch_deg == 2.85, f"{wheels.camera_pitch_deg()}")
    flat, up = Lens(height_mm=90.0, pitch_deg=0.0), Lens(height_mm=90.0, pitch_deg=2.85)
    # a level lens is exactly the old maths: z = h / y, left = -x z, bearing = -atan(x)
    worst = 0.0
    for u, v in ((331, 300), (200, 260), (500, 330), (100, 240)):
        x, y = flat.normalize([[u, v]])[0]
        g = flat.ground_point(u, v)
        worst = max(worst, abs(g[0] - 90 / y), abs(g[1] + x * 90 / y), abs(flat.bearing_deg(u, v) + math.degrees(math.atan(x))))
    check("pitch 0: ground_point and bearing_deg equal the level formulas", worst < 1e-6, f"worst {worst:.2e}")
    # the same floor point through the pitched camera: the pitched lens reads it back, the level one reads it short
    rows = []
    ok = True
    for d in (535, 1035, 1535, 2035):                   # an orange's middle 0.5 to 2.0 m from the front tyres
        u, v = up.project_level([[0.0, 90.0, float(d)]])[0]
        g_up, g_flat = up.ground_distance(u, v), flat.ground_distance(u, v)
        rows.append(f"{d}: row {v:.1f}, pitched {g_up:.0f}, level {g_flat:.0f}")
        ok &= abs(g_up - d) < 0.005 * d and g_flat < 0.8 * d
    check("pitch 2.85: the pitched lens reads the floor back within 0.5%, a level lens reads it 20% or more short",
          ok, "; ".join(rows))
    hz = up.project_level([[0.0, 0.0, 10000.0]])[0][1]
    check("pitch 2.85 up: the horizon sits about 20 px below the optical centre (cy 216.5)",
          18 < hz - up.K[1, 2] < 23, f"horizon row {hz:.1f}")
    for lens in (flat, up):
        u, v = lens.project_level([[0.0, 90.0, 1000.0]])[0]
        x, y = lens.normalize([[u, v]])[0]
        check(f"pitch {lens.pitch_deg:g}: project_level and ray_level are inverses",
              np.allclose(lens.ray_level(u, v) / lens.ray_level(u, v)[2], np.array([0, 90 / 1000, 1]), atol=1e-6))
    # tonight's tag heights: tag 10 (162.6 mm), centre 280 mm up, about 1.63 m and 3.1 m, seen by the pitched camera
    for dist, want_flat in ((1630, 199), (3110, 121)):
        t = np.array([0.0, 90.0 - 280.0, float(dist)])
        img = render_tag(up, 10, 162.6, R_FACING, t, bg)
        a, b = TagDetector(up).detect(img), TagDetector(flat).detect(img)
        check(f"pitch: tag 10 at 280 mm, {dist} mm: the pitched lens reads 280 (within 8), a level lens about "
              f"{want_flat} (as on 2026-10-31)", bool(a) and bool(b) and abs(a[0].height_mm - 280) < 8
              and abs(b[0].height_mm - want_flat) < 10 and abs(a[0].distance_mm - dist) < 0.035 * dist,
              f"pitched {a[0].height_mm:.0f} / {a[0].distance_mm:.0f} mm, level {b[0].height_mm:.0f}" if a and b else "not seen")
    wheels.set_active("A")
    lost = gototag.tag_lost_dist_mm(280.0, 162.6) - wheels.camera_to_front_mm()
    check("pitch: tag 10 at 280 mm on set A leaves the top of the picture at a gap of about 36 cm (the 2026-10-26 floor)",
          340 < lost < 400, f"gap {lost:.0f} mm")


def test_tags(lens, bg):
    det = TagDetector(lens)
    ahead = det.camera_ahead_mm
    cases = [("square on, 1 m", 1000, 0, 0), ("1.5 m, 15 deg left, turned 30", 1500, 15, 30),
             ("2.5 m, 20 deg right, turned -40", 2500, -20, -40), ("4 m, centered", 4000, 0, 0),
             ("5 m, 10 deg left, turned 20", 5000, 10, 20), ("0.8 m, 25 deg left", 800, 25, 0)]
    for label, dist, bearing, yaw in cases:
        b = math.radians(bearing)
        t = np.array([-dist * math.sin(b), lens.height_mm - TAG_UP_MM, dist * math.cos(b)])
        R = ry(math.radians(yaw)) @ R_FACING
        img = render_tag(lens, 0, 325.1, R, t, bg)
        tags = det.detect(img)
        e = expected(R, t, ahead)
        if not tags:
            check(f"tags {label}: detected", False, "no tag found")
            continue
        g = tags[0]
        far = dist > 3000                       # a 325 mm tag is 27 to 33 px across at 4 to 5 m
        ok = (g.id == 0 and abs(g.distance_mm - e[0]) / e[0] < (0.03 if far else 0.02)
              and abs(g.bearing_deg - e[1]) < 1 and abs(g.heading_deg - e[2]) < (15 if far else 3))
        # 15 at 4 to 5 m: IPPE's two mirror solutions fit about equally there and either may win (robot/posefilter.py,
        # Trusted heading; the anchor takes no heading beyond anchor_max_mm). The pitched camera tipped 4 m to +12.8.
        check(f"tags {label}", ok, f"got {g.distance_mm:.0f} mm, bearing {g.bearing_deg:+.1f}, heading "
              f"{g.heading_deg:+.1f}, reproj {g.reproj_px:.2f} px; expected {e[0]:.0f}, {e[1]:+.1f}, {e[2]:+.1f}")
    # sign conventions: tag 1 m ahead, 300 mm to the camera's LEFT, facing straight back along the camera axis
    t = np.array([-300.0, lens.height_mm - TAG_UP_MM, 1000])
    g = det.detect(render_tag(lens, 0, 325.1, R_FACING, t, bg))
    ok = bool(g) and g[0].bearing_deg > 0 and g[0].heading_deg > 0 and abs(abs(g[0].pose[2]) - 180) < 3 \
        and g[0].pose[1] > 0
    check("tags: tag to the left = positive bearing; camera right of the tag's normal (as seen facing the tag) = "
          "positive heading and y; facing the tag = theta 180", ok,
          g[0].summary() if g else "no tag")
    img = render_tag(lens, 10, 325.1, R_FACING, np.array([0, lens.height_mm - TAG_UP_MM, 1000.0]), bg)
    g = det.detect(img)
    check("tags: test tag 10 is read at its own size (162.6 mm): a 325 mm tag 1 m away reads about 0.5 m",
          bool(g) and g[0].id == 10 and abs(g[0].distance_mm - 500) < 15, g[0].summary() if g else "no tag")


def test_printed():
    pdf = REPO / "docs" / "tags" / "home_tag36h11_id0_325mm_4pages.pdf"
    with tempfile.TemporaryDirectory() as d:
        subprocess.run(["pdftoppm", "-r", "100", "-gray", str(pdf), f"{d}/p"], check=True)
        pages = [cv2.imread(p, 0) for p in sorted(glob.glob(f"{d}/p-*.pgm"))]
    tiles = [p[150:950, 25:825] for p in pages]
    img = cv2.copyMakeBorder(np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]), 50, 50, 50, 50,
                             cv2.BORDER_CONSTANT, value=255)
    c, ids, _ = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)) \
        .detectMarkers(img)
    side = np.linalg.norm(c[0][0][0] - c[0][0][1]) / 100 * 25.4 if ids is not None else None
    check("printed home tag: 4 tiles assemble to id 0, black square 325.1 mm", ids is not None and ids.ravel()[0] == 0
          and abs(side - 325.1) < 1, f"id {None if ids is None else ids.ravel()}, {side} mm")


def test_fusion(lens):
    u, v = lens.project_level([[0, lens.height_mm, 800]])[0]            # an object whose bottom is on the floor 800 ahead
    box = (u - 30, v - 80, u + 30, v)
    tof = {"t_pi": 1000, "l": 2000, "c": 790, "r": 2000}
    o = fuse(Obj("box", 0.9, box, 0.0), lens, tof, 1050)
    from robot import tofcal
    check("fusion: in the cone, ToF agrees: the ToF distance after its range correction (tofcal)",
          o.dist_src == "tof" and abs(o.dist_mm - tofcal.correct(790)) < 1e-6, o.record())
    o = fuse(Obj("shoe", 0.9, box, 0.0), lens, dict(tof, c=2500), 1050)
    check("fusion: in the cone, ToF sees background: ground plane", o.dist_src == "ground"
          and abs(o.dist_mm - 800) < 10, o.record())
    o = fuse(Obj("shoe", 0.9, box, 0.0), lens, dict(tof, c=300), 1050)
    check("fusion: in the cone, ToF sees something else: ground plane, noted", o.dist_src == "ground"
          and "disagrees" in o.note, o.record())
    o = fuse(Obj("shoe", 0.9, box, 0.0), lens, tof, 1500)
    check("fusion: stale ToF (500 ms): ground plane", o.dist_src == "ground", o.record())
    u2, v2 = lens.project_level([[-600, lens.height_mm, 800]])[0]        # 37 degrees left
    o = fuse(Obj("chair", 0.8, (u2 - 30, v2 - 80, u2 + 30, v2), lens.bearing_deg(u2, v2)), lens, tof, 1050)
    check("fusion: outside the cone: ground plane", o.dist_src == "ground" and abs(o.dist_mm - 1000) < 15, o.record())
    o = fuse(Obj("box", 0.9, (290, 100, 350, lens.size[1]), 0.0), lens, tof, 1050)
    check("fusion: bottom cut by the image edge, in the cone: ToF", o.dist_src == "tof", o.record())
    o = fuse(Obj("box", 0.9, (10, 100, 60, lens.size[1]), 40.0), lens, tof, 1050)
    check("fusion: bottom cut, outside the cone: no distance", o.dist_mm is None, o.record())


def test_frames(lens):
    if not FRAMES:
        print("[skip] frames: no stage 03 run in ~/runs/*-s03/frames on this machine")
        return
    yolo = None
    try:
        from robot.vision import Detector
        yolo = Detector()
    except ImportError:
        print("  (no ultralytics in this Python: YOLO part skipped; run with ~/venvs/yolo/bin/python)")
    v = Vision(lens, yolo, TagDetector(lens))
    out = Path(tempfile.mkdtemp())
    n_obj, times, bad = 0, [], []
    for k, f in enumerate(FRAMES):
        img = cv2.imread(f)
        res = v.process(img, k * 100, {"t_pi": k * 100, "l": 2000, "c": 1500, "r": 2000})
        rec = v.record(res, f"frames/{k}.jpg", 0.0)
        json.dumps(rec)
        n_obj += len(rec["objects"])
        times.append(res.ms.get("yolo", 0) + res.ms.get("tags", 0))
        if rec["schema"] != "detections/1" or any(o["dist_src"] not in ("tof", "ground", None) for o in rec["objects"]):
            bad.append(f)
        if k < 3:
            cv2.imwrite(str(out / f"annotated_{k}.jpg"), v.annotate(img, res))
    try:
        v.process(np.zeros((480, 640, 3), np.uint8), 0)
        refused = False
    except ValueError:
        refused = True
    check("frames: a 640x480 frame is refused (calibrated for 640x360)", refused)
    check(f"frames: {len(FRAMES)} saved 640x360 frames, valid detections/1 records", len(FRAMES) >= 20 and not bad,
          f"{n_obj} objects, median {sorted(times)[len(times) // 2]:.0f} ms a frame, annotated samples in {out}")
    if yolo is not None:
        check(f"frames: YOLO and tags under {FRAME_MS_MAX} ms a frame ({yolo.name}; the loop at 7 Hz or more)",
              sorted(times)[len(times) // 2] < FRAME_MS_MAX, f"median {sorted(times)[len(times) // 2]:.0f} ms")


def test_tag_drop():
    """Run 20261102-090100-s08rec, 32.7 to 54 s: tag 10 (163 mm) at 2.65 m, in full view. OpenCV 4.10 found its square
    but misread the bits on 2 frames in 3 at the default bit sampling (tags.yaml decode_px_per_cell)."""
    d = Path.home() / "runs" / "20261102-090100-s08rec" / "frames"
    fs = [f for f in sorted(d.glob("*.jpg")) if 32700 <= int(f.stem) <= 54000][::3]
    if not fs:
        print("[skip] tag drop: run 20261102-090100-s08rec not on this machine")
        return
    det = TagDetector()
    found = [[t.id for t in det.detect(cv2.imread(str(f)))] for f in fs]
    hit = sum(10 in ids for ids in found)
    check(f"tag drop: tag 10 at 2.65 m on at least 90% of {len(fs)} recorded frames (OpenCV {cv2.__version__}), no "
          "other id", hit >= 0.9 * len(fs) and all(set(ids) <= {10} for ids in found), f"{hit} of {len(fs)}")


def recorder_frames(fr):
    """Copy the stage 03 frames, or with none on this machine write 40 plain 640x360 ones (the recorder only needs
    JPEGs of the calibrated size)."""
    for f in FRAMES:
        shutil.copy(f, fr)
    if not FRAMES:
        for k in range(40):
            cv2.imwrite(str(Path(fr) / f"{k:03d}.jpg"), np.full((360, 640, 3), 60 + 3 * k, np.uint8))


def test_recorder():
    fake = fe.FakeEsp32()
    with tempfile.TemporaryDirectory() as runs, tempfile.TemporaryDirectory() as fr:
        recorder_frames(fr)
        try:
            rc = record.main(["--port", fake.port, "--frames", fr, "--seconds", "3", "--fps", "10",
                              "--vision", "--no-yolo", "--runs-dir", runs])
        finally:
            fake.close()
        d = next(Path(runs).glob("*-s08rec"))
        rows = [json.loads(x) for x in (d / "frames.jsonl").read_text().splitlines()]
        fresh = [r for r in rows if r["tof"] and r["pose"] and r["tof"]["age_ms"] < 300 and r["pose"]["age_ms"] < 300]
        files = list((d / "frames").glob("*.jpg"))
        dets = (d / "detections.jsonl").read_text().splitlines()
        check("recorder: about 30 frames in 3 s, each saved with a fresh ToF and pose", rc == 0 and 25 <= len(rows) <= 32
              and len(files) == len(rows) and len(fresh) >= len(rows) - 2 and len(dets) == len(rows),
              f"{len(rows)} frames, {len(fresh)} with ToF and pose under 300 ms old, {len(dets)} detection records")
        text = (d / "bridge.log").read_text()
        check("recorder: bridge.log has TOF and ST, no motion command sent",
              " RX TOF " in text and " RX ST " in text and not any(f" {v} " in text for v in
                                                                   ("VEL", "DRIVE", "TURN", "ARC", "UNTIL")),
              f"{text.count(' RX TOF ')} TOF, {text.count(' RX ST ')} ST")
    with tempfile.TemporaryDirectory() as runs, tempfile.TemporaryDirectory() as fr:
        recorder_frames(fr)
        rc = record.main(["--no-esp32", "--frames", fr, "--seconds", "2", "--vision", "--no-yolo", "--tag-check",
                          "--runs-dir", runs])
        d = next(Path(runs).glob("*-s08rec"))
        dets = [json.loads(x) for x in (d / "detections.jsonl").read_text().splitlines()]
        check("recorder --tag-check: every record has tags_jpeg and the frame untouched by vision", rc == 0 and dets
              and all("tags_jpeg" in r and r["raw_unchanged"] for r in dets) and (d / "raw").is_dir(),
              f"{len(dets)} records, {len(list((d / 'raw').glob('*.png')))} raw frames kept")


def main():
    lens = Lens()
    bg = cv2.imread(FRAMES[0]) if FRAMES else np.full((360, 640, 3), 128, np.uint8)
    test_lens(lens)
    test_pitch(bg)
    test_tags(lens, bg)
    test_printed()
    test_fusion(lens)
    test_frames(lens)
    test_tag_drop()
    test_recorder()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
