"""The mapping drive (semantic stage 4, 2026-11-12): the recorder's session folder, the panorama's heading plan and the
Wi-Fi reading. Pure logic and file writing, no serial and no camera: robotd (op_mapping_*, the panorama in the
teleop loop) feeds it. The house graph built from a session is robot/housegraph.py; the contract is
docs/house-graph.md.

A session folder, ~/maps/<YYYYMMDD-HHMMSS>/:
  session.json      the session: id, run, start and finish, counts, the Finish report (anchors, loop closure)
  trail.jsonl       {"k": "pose", t, x, y, h, src (gyro | encoder), anchor (robotd pose_src), vl, vr, fixed (a tag
                    correction since the previous row)} at mapping.yaml trail_hz; {"k": "fix", t, src, why, before,
                    after} for every POSE SET (tag corrections, pose_home)
  sightings.jsonl   every tag sighting: t, id (printed), map_id, role, dist, brg, tag_h (robot/tags.py heading), tpose
                    (the car in the tag's floor frame), pose (the car at the frame's time, null when unknown), anchor,
                    home_fix_ms and home_fix_mm (time and trail distance since the last home-tag fix, null before one)
  wifi.jsonl        t, dbm, quality (/proc/net/wireless), pose, rtt_ms (the page's newest round trip), stick_age_ms
  frames.jsonl      driving frames at frame_hz: t, file (frames/<t>.jpg), pose, moving
  places.jsonl      one line per complete panorama (the place record of docs/house-graph.md)
  panoramas/<id>/   the six frames of each kept panorama (h0.jpg ... h5.jpg) and thumbnails (t0.jpg ...)
  detections.jsonl  YOLO detections of the session, copied from the run's detections.jsonl at Finish
  house_graph.json  the graph built at Finish (also written to the state folder), map.png the map image
"""

import json
import math
import queue
import threading
from datetime import datetime
from pathlib import Path

import yaml

CONFIG = Path(__file__).resolve().parents[1] / "config" / "mapping.yaml"
MAPS_DIR = Path.home() / "maps"
# Where sessions were also written before 2026-11-13 (robotd under demo_up put them in --runs-dir/maps): looked in second
OLD_MAPS_DIRS = (Path.home() / "runs" / "maps",)
WIRELESS = Path("/proc/net/wireless")
SESSION_SCHEMA = "mapping-session/1"
KINDS = ("map", "anchors", "check")     # a full mapping drive; extra anchor passes; a validation drive (stage 5)
CHOICES = {"pivot_preset": ("creep", "slow"), "need_anchored": (True, False), "pg_cam_yaw": (True, False)}
LIMITS = {
    "trail_hz": (5, 20), "frame_hz": (0, 5), "frame_quality": (50, 95), "wifi_hz": (0.2, 5),
    "pano_step_deg": (30, 120), "retry_deg": (1, 10), "max_retries": (0, 3), "settle_ms": (300, 3000),
    "frame_wait_ms": (500, 5000), "link_lost_ms": (300, 3000), "thumb_width": (80, 320),
    "sigma0_mm": (1, 500), "tag_err_frac": (0, 0.5), "drift_frac": (0, 0.5), "drift_mm_s": (0, 100),
    "max_dist_mm": (500, 8000), "heading_max_dist_mm": (500, 5000), "outlier_k": (1.5, 10), "outlier_min_mm": (0, 1000),
    "visit_gap_s": (1, 120), "loop_min_mm": (0, 100000), "loop_n": (1, 100), "loop_max_dist_mm": (500, 5000),
    "edge_step_mm": (10, 1000), "image_px_per_m": (20, 300), "wifi_weak_dbm": (-100, -20),
    "wifi_strong_dbm": (-100, -20),
    "pg_kf_step_mm": (100, 2000), "pg_kf_turn_deg": (5, 180), "pg_along_frac": (0, 0.2), "pg_lat_frac": (0, 0.2),
    "pg_deg_per_m": (0, 10), "pg_turn_frac": (0, 0.1), "pg_deg_per_min": (0, 10), "pg_dist_frac": (0, 0.2),
    "pg_dist_mm": (1, 200), "pg_brg_deg": (0.1, 10), "pg_theta_deg_per_m": (0.1, 20), "pg_group_cap": (1, 100),
    "pg_cauchy": (0.5, 10), "pg_face_prior_deg": (5, 180), "pg_cam_yaw_prior_deg": (0.1, 20),
    "overlap_mm": (100, 2000), "overlap_gap_s": (5, 600),
}
DEFAULTS = {
    "trail_hz": 10, "frame_hz": 2, "frame_quality": 85, "wifi_hz": 1,
    "pano_step_deg": 60, "pivot_preset": "slow", "retry_deg": 3, "max_retries": 1, "settle_ms": 300,
    "frame_wait_ms": 1500, "link_lost_ms": 1500, "thumb_width": 160,
    "sigma0_mm": 20, "tag_err_frac": 0.04, "drift_frac": 0.02, "drift_mm_s": 2, "max_dist_mm": 3500,
    "heading_max_dist_mm": 2000, "outlier_k": 3.0, "outlier_min_mm": 150, "need_anchored": True,
    "visit_gap_s": 10, "loop_min_mm": 3000, "loop_n": 10, "loop_max_dist_mm": 2500,
    "edge_step_mm": 100, "image_px_per_m": 80, "wifi_weak_dbm": -75, "wifi_strong_dbm": -45,
    "pg_kf_step_mm": 500, "pg_kf_turn_deg": 45, "pg_along_frac": 0.02, "pg_lat_frac": 0.03, "pg_deg_per_m": 0.5,
    "pg_turn_frac": 0.01, "pg_deg_per_min": 0.3, "pg_dist_frac": 0.03, "pg_dist_mm": 20, "pg_brg_deg": 1.0,
    "pg_theta_deg_per_m": 1.5, "pg_group_cap": 5, "pg_cauchy": 2.5, "pg_face_prior_deg": 90, "pg_cam_yaw": False,
    "pg_cam_yaw_prior_deg": 3, "overlap_mm": 600, "overlap_gap_s": 60,
}


def load(path=None):
    """The tuning (pi/config/mapping.yaml unless path): DEFAULTS overridden by the yaml. ValueError on an unknown key
    or a bad value."""
    cfg = dict(DEFAULTS)
    try:
        got = yaml.safe_load(Path(path or CONFIG).read_text()) or {}
    except OSError:
        got = {}
    for k, v in got.items():
        if k not in DEFAULTS:
            raise ValueError(f"mapping.yaml: unknown setting {k!r}")
        if k in CHOICES:
            if v not in CHOICES[k]:
                raise ValueError(f"mapping.yaml: {k} must be one of {CHOICES[k]}")
        elif isinstance(v, bool) or not isinstance(v, (int, float)):
            raise ValueError(f"mapping.yaml: {k} must be a number")
        elif not LIMITS[k][0] <= v <= LIMITS[k][1]:
            raise ValueError(f"mapping.yaml: {k} must be {LIMITS[k][0]} to {LIMITS[k][1]}")
        cfg[k] = v
    if 360 % cfg["pano_step_deg"]:
        raise ValueError("mapping.yaml: pano_step_deg must divide 360")
    if cfg["wifi_weak_dbm"] >= cfg["wifi_strong_dbm"]:
        raise ValueError("mapping.yaml: wifi_weak_dbm must be below wifi_strong_dbm")
    return cfg


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def pano_plan(h_now, step=60, base=0.0):
    """The panorama's target headings (degrees, wrapped): base + k x step for every k, the nearest to h_now first, then
    round in the direction of that first pivot (left when it is straight ahead), so every pivot after the first is
    one step the same way. base is 0 in the home frame (anchored), or the start heading (relative)."""
    n = round(360 / step)
    targets = [wrap(base + k * step) for k in range(n)]
    first = min(range(n), key=lambda k: (abs(wrap(targets[k] - h_now)), k))
    d = 1 if wrap(targets[first] - h_now) >= 0 else -1
    return [targets[(first + d * i) % n] for i in range(n)]


def read_wifi(path=WIRELESS, iface=None):
    """{iface, dbm, quality} of the first (or the named) wireless interface in /proc/net/wireless, or None."""
    try:
        lines = Path(path).read_text().splitlines()[2:]
    except OSError:
        return None
    for ln in lines:
        name, _, rest = ln.partition(":")
        p = rest.split()
        if len(p) < 3 or (iface and name.strip() != iface):
            continue
        try:
            return {"iface": name.strip(), "quality": float(p[1].rstrip(".")), "dbm": float(p[2].rstrip("."))}
        except ValueError:
            return None
    return None


def session_id(now=None):
    return (now or datetime.now()).strftime("%Y%m%d-%H%M%S")


def r1(v):
    return None if v is None else round(float(v), 1)


def pose_list(p):
    return None if p is None else [round(p[0]), round(p[1]), round(p[2], 1)]


class Recorder:
    """One mapping session's files. Each write is one JSON line, flushed; frames go through a writer thread so the
    caller never waits on the disk (a full queue drops the frame and counts it)."""

    def __init__(self, maps_dir, cfg, run_id=None, run_dir=None, t_start=None, sid=None):
        self.cfg = cfg
        self.id = sid or session_id()
        self.dir = Path(maps_dir) / self.id
        n = 1
        while self.dir.exists():                    # two Starts in one second
            n += 1
            self.dir = Path(maps_dir) / f"{self.id}-{n}"
        self.id = self.dir.name
        (self.dir / "frames").mkdir(parents=True)
        (self.dir / "panoramas").mkdir()
        self.lock = threading.Lock()
        self.files = {k: open(self.dir / f"{k}.jsonl", "a", buffering=1) for k in
                      ("trail", "sightings", "wifi", "frames", "places")}
        self.counts = {k: 0 for k in ("pose", "fix", "sightings", "wifi", "frames", "places", "frames_dropped",
                                      "panoramas_cancelled")}
        self.info = {"schema": SESSION_SCHEMA, "id": self.id, "run_id": run_id, "run_dir": str(run_dir or ""),
                     "started": datetime.now().astimezone().isoformat(timespec="seconds"), "t_start": t_start,
                     "finished": None, "t_end": None, "config": dict(cfg)}
        self.trail_mm = 0.0                         # trail length so far
        self.last_xy = None
        self.home_fix = None                        # (t, trail_mm) of the newest home-tag fix
        self.fixed_since = False
        self.places = []
        self.pano_n = 0
        self.wq = queue.Queue(maxsize=8)
        self.writer = threading.Thread(target=self._write, daemon=True, name="mapframes")
        self.writer.start()
        self.closed = False
        self.save_info()

    def save_info(self):
        self.info["counts"] = dict(self.counts)
        tmp = self.dir / "session.json.tmp"
        tmp.write_text(json.dumps(self.info, indent=2) + "\n")
        tmp.replace(self.dir / "session.json")

    def _line(self, k, row, count=None):
        with self.lock:
            if self.closed:
                return
            self.files[k].write(json.dumps(row, separators=(",", ":")) + "\n")
            self.counts[count or k] += 1

    def pose(self, t, x, y, h, src, anchor, vl=None, vr=None):
        if self.last_xy is not None:
            self.trail_mm += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        row = {"k": "pose", "t": t, "x": round(x), "y": round(y), "h": round(h, 1), "src": src, "anchor": anchor,
               "vl": vl, "vr": vr}
        if self.fixed_since:
            row["fixed"] = 1
            self.fixed_since = False
        self._line("trail", row, "pose")

    def fix(self, t, src, why, before, after, home):
        """A POSE SET. home: it came from the home tag (or pose_home): the dead reckoning starts again from here."""
        if before is not None and self.last_xy is not None:     # the jump is not driven distance
            self.last_xy = (after[0], after[1])
        if home:
            self.home_fix = (t, self.trail_mm)
        self.fixed_since = True
        self._line("trail", {"k": "fix", "t": t, "src": src, "why": why, "home": int(home),
                             "before": pose_list(before), "after": pose_list(after)}, "fix")

    def since_home_fix(self, t):
        """(ms, mm) since the newest home-tag fix, or (None, None) before the first."""
        if self.home_fix is None:
            return None, None
        return t - self.home_fix[0], round(self.trail_mm - self.home_fix[1])

    def sighting(self, t, tag, map_id, pose, anchor):
        ms, mm = self.since_home_fix(t)
        x, y, th = tag.pose
        self._line("sightings", {"t": t, "id": tag.id, "map_id": map_id, "role": tag.role,
                                 "dist": round(tag.distance_mm), "brg": round(tag.bearing_deg, 2),
                                 "tag_h": round(tag.heading_deg, 2), "tpose": [round(x), round(y), round(th, 2)],
                                 "pose": None if pose is None else [round(pose[0]), round(pose[1]), round(pose[2], 2)],
                                 "anchor": anchor, "home_fix_ms": ms, "home_fix_mm": mm})

    def wifi(self, t, w, pose, rtt_ms, stick_age_ms):
        self._line("wifi", {"t": t, "dbm": w and w["dbm"], "quality": w and w["quality"], "pose": pose_list(pose),
                            "rtt_ms": rtt_ms, "stick_age_ms": stick_age_ms})

    def frame(self, t, img, pose, moving):
        name = f"frames/{t:09d}.jpg"
        try:
            self.wq.put_nowait((self.dir / name, img, None))
        except queue.Full:
            self.counts["frames_dropped"] += 1
            return
        self._line("frames", {"t": t, "file": name, "pose": pose_list(pose), "moving": int(moving)})

    def write_image(self, path, img, thumb_width=None):
        """Write a JPEG now (the panorama's frames: the caller needs them on disk before the place is kept)."""
        import cv2
        q = int(self.cfg["frame_quality"])
        if not cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, q]):
            raise OSError(f"could not write {path}")
        if thumb_width:
            h = max(1, round(img.shape[0] * thumb_width / img.shape[1]))
            small = cv2.resize(img, (int(thumb_width), h), interpolation=cv2.INTER_AREA)
            cv2.imwrite(str(Path(path).with_name("t" + Path(path).name[1:])), small, [cv2.IMWRITE_JPEG_QUALITY, 75])

    def new_place_dir(self):
        """A folder for a panorama in progress: (place id, path). Kept only if the panorama completes."""
        self.pano_n += 1
        pid = f"p{self.pano_n:02d}"
        d = self.dir / "panoramas" / f".{pid}.partial"
        d.mkdir(parents=True, exist_ok=True)
        return pid, d

    def keep_place(self, pid, partial, place):
        final = self.dir / "panoramas" / pid
        partial.rename(final)
        for f in place["frames"]:
            f["file"] = f"panoramas/{pid}/{Path(f['file']).name}"
        self.places.append(place)
        self._line("places", place)
        self.save_info()

    def drop_place(self, partial, why):
        import shutil
        shutil.rmtree(partial, ignore_errors=True)
        self.counts["panoramas_cancelled"] += 1
        self.pano_n -= 1                            # the id is reused by the next panorama
        self.save_info()

    def _write(self):
        import cv2
        while True:
            item = self.wq.get()
            if item is None:
                return
            path, img, _ = item
            try:
                cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, int(self.cfg["frame_quality"])])
            except Exception:                       # noqa: BLE001 - a full disk must not end the session
                self.counts["frames_dropped"] += 1

    def close(self, t_end=None, report=None):
        try:
            self.wq.put(None, timeout=5)
        except queue.Full:
            pass
        self.writer.join(timeout=10)
        with self.lock:
            self.closed = True
            for f in self.files.values():
                f.close()
        self.info.update(finished=datetime.now().astimezone().isoformat(timespec="seconds"), t_end=t_end)
        if report is not None:
            self.info["report"] = report
        self.save_info()


def read_jsonl(path):
    out = []
    try:
        with open(path) as f:
            for ln in f:
                ln = ln.strip()
                if ln:
                    try:
                        out.append(json.loads(ln))
                    except ValueError:
                        pass                        # a line cut by a crash
    except OSError:
        pass
    return out


def load_session(d):
    """Everything in a session folder, for the graph builder and the checker: {dir, info, trail (pose rows), fixes,
    sightings, wifi, frames, places}."""
    d = Path(d)
    try:
        info = json.loads((d / "session.json").read_text())
    except (OSError, ValueError):
        info = {"id": d.name}
    trail = read_jsonl(d / "trail.jsonl")
    return {"dir": d, "info": info, "trail": [r for r in trail if r.get("k") == "pose"],
            "fixes": [r for r in trail if r.get("k") == "fix"], "sightings": read_jsonl(d / "sightings.jsonl"),
            "wifi": read_jsonl(d / "wifi.jsonl"), "frames": read_jsonl(d / "frames.jsonl"),
            "places": read_jsonl(d / "places.jsonl")}


def session_kind(d):
    """map (a full mapping drive; sessions before 2026-11-13 have no kind), anchors or check."""
    try:
        return json.loads((Path(d) / "session.json").read_text()).get("kind") or "map"
    except (OSError, ValueError):
        return "map"


def session_dirs(dirs=None, kinds=None):
    """Every session folder (one with a session.json) in the maps folder and the old one, oldest id first; kinds:
    only these session kinds."""
    out = {}
    for base in dirs or (MAPS_DIR, *OLD_MAPS_DIRS):
        for p in Path(base).glob("*"):
            if (p / "session.json").is_file() and p.name not in out and (not kinds or session_kind(p) in kinds):
                out[p.name] = p
    return [out[k] for k in sorted(out)]


def find_session(arg=None, dirs=None, kinds=None):
    """A session folder from a path, an id (looked for in the maps folder, then the old one), or None for the newest
    (of kinds, when given). Returns None when there is none."""
    if arg:
        p = Path(arg).expanduser()
        if (p / "session.json").is_file():
            return p
        for base in dirs or (MAPS_DIR, *OLD_MAPS_DIRS):
            if (Path(base) / str(arg) / "session.json").is_file():
                return Path(base) / str(arg)
        return None
    ds = session_dirs(dirs, kinds)
    return ds[-1] if ds else None
