#!/usr/bin/env python3
"""Stage 08 recording tool: camera frames, ToF and pose with Pi timestamps, one run folder per recording.

It never moves the car. With a port it opens the bridge, puts the ESP32 in REMOTE (so TOF lines stream) and polls
STATUS at 10 Hz for the pose; bridge.log keeps every serial line. Frames come from the camera, or from a folder
of saved JPEGs (--frames) for replays and tests. Each saved frame is frames/<t_pi>.jpg plus one line in
frames.jsonl with the latest ToF and pose and their ages (docs/logging.md). With --vision it also runs the vision
module on each saved frame: detections.jsonl and annotated/<t_pi>.jpg (YOLO needs ~/venvs/yolo/bin/python;
--no-yolo keeps tags only).

The camera is read on its own thread and only the newest frame is kept, so a slow disk write never makes the
saved frames lag behind the ToF and pose (stage 03 lesson).

Usage:
  python3 pi/tools/record.py --seconds 60                          # camera + ESP32, 10 fps
  ~/venvs/yolo/bin/python pi/tools/record.py --seconds 60 --vision # plus YOLO, tags, annotated frames
  python3 pi/tools/record.py --frames ~/runs/20261018-090300-s03/frames --no-esp32 --vision --no-yolo
  python3 pi/tools/record.py --port /tmp/fake_esp32 --frames <dir> --seconds 5           # against the fake
  python3 pi/tools/record.py --seconds 120 --grid-hz 5             # "how it sees": the 8x8 ToF grid too (bridge.log)

--grid-hz N (default off): also send GRID N times a second; every reply is an RX GRID line in bridge.log, for the
filming session's ToF heatmap (2026-11-01; robotd stopped, the car standing still).
"""

import argparse
import json
import sys
import threading
import time
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.protocol import DEFAULT_PORT  # noqa: E402
from robot.runs import PiClock, new_run  # noqa: E402

STATUS_S = 0.1
JPEG_QUALITY = 90                # saved frames
RAW_KEEP = 100                  # --tag-check: frames saved losslessly where live and JPEG tags differ


class CameraSource:
    """Newest frame from the camera, read on a thread."""

    def __init__(self):
        from camera_common import open_camera
        self.cap, self.info = open_camera()
        self.frame, self.n = None, 0
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        while self.running:
            ok, f = self.cap.read()
            if ok:
                with self.lock:
                    self.frame, self.n = f, self.n + 1

    def get(self):
        with self.lock:
            return self.frame, self.n

    def close(self):
        self.running = False
        time.sleep(0.05)
        self.cap.release()


class FolderSource:
    """Saved JPEGs in name order, looping, as if they were the camera."""

    def __init__(self, folder):
        self.files = sorted(Path(folder).glob("*.jpg"))
        if not self.files:
            raise SystemExit(f"no .jpg in {folder}")
        self.k = 0
        self.info = {"device": str(folder), "frames": len(self.files)}

    def get(self):
        f = cv2.imread(str(self.files[self.k % len(self.files)]))
        self.k += 1
        return f, self.k

    def close(self):
        pass


def tag_check(detector, raw, live_tags):
    """The tags found on raw after the same JPEG round trip as the saved frame: ([ids], same ids as live)."""
    j = cv2.imdecode(cv2.imencode(".jpg", raw, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])[1], cv2.IMREAD_COLOR)
    ids = sorted(t.id for t in detector.detect(j))
    return ids, ids == sorted(t.id for t in live_tags)


def latest(br, attr, clock):
    if br is None or getattr(br, attr) is None:
        return None
    t, m = getattr(br, attr)
    keys = ("l", "c", "r") if attr == "last_tof" else ("x", "y", "h", "vl", "vr", "cmd")
    return {"t_pi": t, "age_ms": clock.ms() - t, **{k: m[k] for k in keys if k in m}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--no-esp32", action="store_true", help="frames only, no bridge")
    ap.add_argument("--frames", help="replay JPEGs from this folder instead of the camera")
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--fps", type=float, default=10)
    ap.add_argument("--vision", action="store_true", help="run the vision module on each saved frame")
    ap.add_argument("--no-yolo", action="store_true", help="with --vision: AprilTags only, no YOLO")
    ap.add_argument("--grid-hz", type=float, default=0.0, metavar="N",
                    help="also poll the ToF GRID N times a second (bridge.log RX GRID lines); default off")
    ap.add_argument("--tag-check", action="store_true",
                    help="with --vision: also look for tags on the frame after a JPEG round trip (what --frames replays "
                    "see) and log both (tags_jpeg); a frame where they differ is saved losslessly to raw/ (live tag "
                    "drop, run 20261102-090100-s08rec)")
    ap.add_argument("--tag", default="s08rec")
    ap.add_argument("--runs-dir", help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if not 0 <= args.grid_hz <= 10:
        ap.error("--grid-hz must be 0 (off) to 10")

    if args.tag_check and not args.vision:
        ap.error("--tag-check needs --vision")
    vision = None
    extra = {"tool": "record", "args": vars(args)}
    if args.vision:
        from robot.tags import TagDetector
        from robot.vision import Detector, Vision
        det = None if args.no_yolo else Detector()
        vision = Vision(detector=det, tags=TagDetector())
        if det is not None:                     # pi/config/vision.yaml, as robotd's yolo_ready event logs it
            extra["yolo"] = {"model": det.name, "imgsz": list(det.imgsz), "conf_min": det.conf}
            print(f"YOLO: {det.name} {det.imgsz[0]}x{det.imgsz[1]}, conf_min {det.conf}")
    run_id, run_dir = new_run(args.tag, extra, frames=True, **({"runs_dir": args.runs_dir} if args.runs_dir else {}))
    print(f"run_id={run_id}  folder={run_dir}")
    clock = PiClock()
    src = FolderSource(args.frames) if args.frames else CameraSource()
    print(f"source: {src.info}")
    if vision is not None:
        (run_dir / "annotated").mkdir()
    if args.tag_check:
        (run_dir / "raw").mkdir()
    differ = 0
    br = None if args.no_esp32 else Bridge(args.port, run_dir / "bridge.log", clock)
    frames_log = open(run_dir / "frames.jsonl", "w", buffering=1)
    det_log = open(run_dir / "detections.jsonl", "w", buffering=1) if vision else None
    saved = last_n = grids = 0
    try:
        if br is not None:
            hello = br.go_remote()
            print(f"ESP32: {hello[1]}")
            br.note(event="record_start", fps=args.fps)
        t_end = time.monotonic() + args.seconds
        nxt_frame = nxt_status = nxt_grid = time.monotonic()
        while time.monotonic() < t_end:
            now = time.monotonic()
            if br is not None and now >= nxt_status:
                br.send("STATUS")
                nxt_status += STATUS_S
            if br is not None and args.grid_hz and now >= nxt_grid:
                br.send("GRID")
                grids += 1
                nxt_grid += 1 / args.grid_hz
            if now >= nxt_frame:
                nxt_frame += 1 / args.fps
                frame, n = src.get()
                if frame is None or n == last_n:
                    continue
                last_n = n
                raw = frame.copy() if args.tag_check else None      # before anything touches the frame
                t = clock.ms()
                name = f"frames/{t:08d}.jpg"
                cv2.imwrite(str(run_dir / name), frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                tof, pose = latest(br, "last_tof", clock), latest(br, "last_st", clock)
                frames_log.write(json.dumps({"schema": "frames/1", "t_pi": t, "frame": name, "tof": tof,
                                             "pose": pose}) + "\n")
                if vision is not None:
                    res = vision.process(frame, t, tof)
                    rec = vision.record(res, name, pose["h"] if pose else None)
                    if args.tag_check:
                        rec["tags_jpeg"], same = tag_check(vision.tags, raw, res.tags)
                        rec["raw_unchanged"] = bool((raw == frame).all())
                        if not same:
                            differ += 1
                            if differ <= RAW_KEEP:
                                cv2.imwrite(str(run_dir / "raw" / f"{t:08d}.png"), raw)
                    det_log.write(json.dumps(rec) + "\n")
                    cv2.imwrite(str(run_dir / "annotated" / f"{t:08d}.jpg"), vision.annotate(frame, res))
                saved += 1
            time.sleep(0.005)
        if br is not None:
            br.note(event="record_end", frames=saved, grids=grids)
    except BridgeError as e:
        print(f"FAILED: {e}")
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        if br is not None:
            br.close(stop=True)
        src.close()
        frames_log.close()
        if det_log:
            det_log.close()
    tofs = sts = grid_rx = 0
    if br is not None:
        text = (run_dir / "bridge.log").read_text(errors="replace")
        tofs, sts, grid_rx = text.count(" RX TOF "), text.count(" RX ST "), text.count(" RX GRID ")
    print(f"{saved} frames in {args.seconds:g} s ({saved / args.seconds:.1f} fps), {tofs} TOF lines, {sts} ST lines"
          + (f", {grid_rx} GRID lines ({grids} asked)" if args.grid_hz else ""))
    if args.tag_check:
        print(f"tag check: live and JPEG round trip differ on {differ} of {saved} frames"
              + (f" (first {min(differ, RAW_KEEP)} saved to raw/)" if differ else ""))
    return 0 if saved else 1


if __name__ == "__main__":
    sys.exit(main())
