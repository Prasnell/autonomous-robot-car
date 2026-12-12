"""robotd's vision loop (demo slice of stage 09): AprilTags at about 10 Hz, and from 2026-10-30 (robotd --yolo) the
objects on the same frame: YOLO with bearing and distance (robot/objects.py YoloObjects), handed to robotd
(on_objects) for scan_360 and approach_object.

A source gives the newest frame's tags; the loop hands them to robotd (on_tags), which keeps the newest sighting per
tag for behaviors and sends the tags in use through tag_seen (pose reset). Every processed frame is one
detections/1 record in the run's detections.jsonl (docs/logging.md; frame is null: robotd does not save frames,
pi/tools/record.py does).

Sources:
  CameraTagSource  the camera (640x360 MJPG) and robot.tags.TagDetector
  FolderTagSource  saved JPEGs in name order, looping, as if they were the camera (bench checks without the camera)
  pi/sim/sim_tags.py SimTagSource: tags computed from the fake ESP32's pose (tests)
A source's read() returns (t_pi, tags, ms) for a new frame, or None when there is none yet, and keeps that frame
as .frame (None for the simulated source, whose objects come from pi/sim/sim_objects.py instead). Its snapshot() returns
(t_pi, BGR image) of the newest frame, or None: robotd's capture op (MCP capture_image, docs/control.md) asks for it
only when a model wants a picture, so the simulated camera renders one only then.
"""

import json
import queue
import threading
import time
from pathlib import Path

PERIOD_S = 0.1
FRAME_QUEUE = 20                # frames waiting for the writer thread (2 s at 10 Hz); a full queue drops the frame
JPEG_QUALITY = 85


class CameraTagSource:
    def __init__(self, clock, device=None):
        from robot.camera import DEVICE, Camera
        from robot.tags import TagDetector
        self.camera = Camera(clock, device or DEVICE)
        self.detector = TagDetector()
        self.last_n = 0
        self.info = self.camera.info

    def read(self):
        frame, n, t = self.camera.get()
        if frame is None or n == self.last_n:
            return None
        self.last_n = n
        self.frame = frame
        t0 = time.monotonic()
        tags = self.detector.detect(frame)
        return t, tags, {"tags": round((time.monotonic() - t0) * 1000, 1)}

    def snapshot(self):
        frame, n, t = self.camera.get()
        return None if frame is None else (t, frame.copy())

    def stall(self):
        """The camera's stall state (robot/camera.py Camera.stall)."""
        return self.camera.stall()

    def request_reopen(self):
        self.camera.request_reopen()

    def close(self):
        self.camera.close()


class FolderTagSource:
    def __init__(self, clock, folder):
        import cv2
        from robot.tags import TagDetector
        self.cv2, self.clock = cv2, clock
        self.files = sorted(Path(folder).glob("*.jpg"))
        if not self.files:
            raise RuntimeError(f"no .jpg in {folder}")
        self.k = 0
        self.detector = TagDetector()
        self.info = {"device": str(folder), "frames": len(self.files)}
        self.last = None

    def read(self):
        path = self.files[self.k % len(self.files)]
        f = self.cv2.imread(str(path))
        self.name = path.name                   # which saved frame this is (replayed detections look it up)
        self.k += 1
        t = self.clock.ms()
        self.last = (t, f)
        self.frame = f
        t0 = time.monotonic()
        tags = self.detector.detect(f)
        return t, tags, {"tags": round((time.monotonic() - t0) * 1000, 1)}

    def snapshot(self):
        return None if self.last is None else (self.last[0], self.last[1].copy())

    def close(self):
        pass


def tag_record(t_pi, tags, ms, objects=(), frame=None):
    return {"schema": "detections/1", "t_pi": t_pi, "frame": frame, "heading_deg": None, "tof": None,
            "objects": [o.record() for o in objects],
            "tags": [{"id": t.id, "role": t.role, "dist_mm": int(round(t.distance_mm)),
                      "bearing_deg": round(t.bearing_deg, 1), "heading_deg": round(t.heading_deg, 1),
                      "pose": [int(round(t.pose[0])), int(round(t.pose[1])), round(t.pose[2], 1)],
                      "reproj_px": round(t.reproj_px, 2),
                      **({"height_mm": int(round(t.height_mm))} if t.height_mm is not None else {})} for t in tags],
            "ms": ms}


class TagLoop:
    def __init__(self, source, on_tags, run_dir=None, period_s=PERIOD_S, objects=None, on_objects=None):
        """objects: (t_pi, frame) -> ([robot.vision.Obj], ms), run on every frame (YoloObjects, or the simulated
        SimObjects); on_objects(t_pi, objs, frame) gets the result. While .saving is true (robotd sets it during
        scan_360 and approach_object with --save-frames, and for a whole voice run with --film) each frame is written
        to the run's frames/ by a writer thread: the loop only queues it (FRAME_QUEUE). A full queue drops the frame
        (counted in .dropped, its detections/1 record says frame null) rather than ever holding up the loop."""
        self.source, self.on_tags, self.period_s = source, on_tags, period_s
        self.objects, self.on_objects = objects, on_objects
        self.run_dir = Path(run_dir) if run_dir else None
        self.saving = False
        self.saved = 0                          # frames written to frames/
        self.dropped = 0                        # frames not saved: the writer's queue was full
        self.write_ms_max = 0.0
        self.wq = queue.Queue(maxsize=FRAME_QUEUE)
        self.writer = None
        self.with_objects = 0
        self.obj_ms_total = 0.0
        self.log = open(Path(run_dir) / "detections.jsonl", "a", buffering=1) if run_dir else None
        self.frames = self.with_tags = 0
        self.ms_total = 0.0
        self.error = None
        self.running = False
        self.thread = None

    @property
    def info(self):
        return getattr(self.source, "info", {"device": type(self.source).__name__})

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True, name="tagloop")
        self.thread.start()

    def _run(self):
        nxt = time.monotonic()
        while self.running:
            try:
                got = self.source.read()
                if got is not None:
                    t, tags, ms = got
                    self.frames += 1
                    self.ms_total += ms.get("tags", 0)
                    if tags:
                        self.with_tags += 1
                    frame = getattr(self.source, "frame", None)
                    objs = []
                    if self.objects is not None:
                        objs, oms = self.objects(t, frame)
                        ms = {**ms, **oms}
                        self.obj_ms_total += oms.get("yolo", 0)
                        self.with_objects += bool(objs)
                    name = self._save(t, frame)
                    if self.log:
                        self.log.write(json.dumps(tag_record(t, tags, ms, objs, name)) + "\n")
                    self.on_tags(t, tags)
                    if self.on_objects is not None:
                        self.on_objects(t, objs, frame)
            except Exception as e:              # noqa: BLE001 - a bad frame must not end the loop
                self.error = f"{type(e).__name__}: {e}"[:200]
            nxt += self.period_s
            time.sleep(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 1.0:    # fell far behind (slow disk, CPU): start again from now
                nxt = time.monotonic()

    def _save(self, t, frame):
        """Queue the frame for the writer thread; its file name, or None (not saving, no image, or dropped)."""
        if not self.saving or frame is None or self.run_dir is None:
            return None
        if self.writer is None:
            (self.run_dir / "frames").mkdir(exist_ok=True)
            self.writer = threading.Thread(target=self._write, daemon=True, name="framewriter")
            self.writer.start()
        name = f"{t:08d}.jpg"
        try:
            self.wq.put_nowait((name, frame.copy()))
        except queue.Full:
            self.dropped += 1
            return None
        return name

    def _write(self):
        import cv2
        d = self.run_dir / "frames"
        while True:
            item = self.wq.get()
            if item is None:
                return
            name, frame = item
            t0 = time.monotonic()
            try:
                cv2.imwrite(str(d / name), frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                self.saved += 1
            except Exception as e:              # noqa: BLE001 - a full disk must not end the loop
                self.error = f"frame write: {type(e).__name__}: {e}"[:200]
            self.write_ms_max = max(self.write_ms_max, (time.monotonic() - t0) * 1000)

    def snapshot(self):
        """(t_pi, BGR image) of the newest frame, or None (no frame yet, or a source without images)."""
        snap = getattr(self.source, "snapshot", None)
        return snap() if snap else None

    def stats(self):
        out = {"frames": self.frames, "with_tags": self.with_tags,
               "tag_ms": round(self.ms_total / self.frames, 1) if self.frames else 0, "error": self.error or "none"}
        if hasattr(self.source, "stall"):
            st = self.source.stall()
            out.update(stalled=int(st["stalled"]), frame_age_ms=st["age_ms"], reopens=st["reopens"])
        out.update(saved=self.saved, dropped=self.dropped, queued=self.wq.qsize(),
                   write_ms_max=round(self.write_ms_max, 1))
        if self.objects is not None:
            out.update(objects=1, model=getattr(getattr(self.objects, "detector", None), "name", None),
                       with_objects=self.with_objects,
                       yolo_ms=round(self.obj_ms_total / self.frames, 1) if self.frames else 0)
        return out

    def close(self):
        self.running = False
        if self.thread:
            self.thread.join(timeout=2)
        if self.writer is not None:             # the frames still queued are written before the run closes
            try:
                self.wq.put(None, timeout=5)
            except queue.Full:
                pass
            self.writer.join(timeout=10)
        try:
            self.source.close()
        finally:
            if self.log:
                self.log.close()
