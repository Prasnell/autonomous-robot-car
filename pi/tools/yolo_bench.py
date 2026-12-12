#!/usr/bin/env python3
"""Stage 08 risk check: YOLO frame rate on the Pi 5 at 640x360, with CPU temperature and throttling.

Not the vision module: a timing loop only. Each frame is either read from the camera (640x360 MJPG,
as camera_common.py opens it) or decoded from a saved 640x360 JPEG (cv2.imdecode, about the same work
as decoding one MJPG frame), then run through one model with ultralytics. Every 10 s it logs fps,
the per-stage times ultralytics reports, CPU temperature, ARM clock and `vcgencmd get_throttled`
(read from a side thread, so a slow vcgencmd never stalls the loop: stage 03 lesson).

Formats: pt (PyTorch), onnx (ONNX Runtime), ncnn. onnx and ncnn are exported once next to the .pt
file, at a fixed 384x640 input (640x360 letterboxed to a multiple of 32), or at --imgsz.

Output: ~/runs/<run_id>/ with meta.json, yolo_bench.log (`<t_pi> key=value ...` every 10 s) and
summary.json. Needs the venv: ~/venvs/yolo/bin/python (ultralytics, onnxruntime, ncnn).

Usage:
  ~/venvs/yolo/bin/python pi/tools/yolo_bench.py --model yolo11n --format ncnn --seconds 60
  ~/venvs/yolo/bin/python pi/tools/yolo_bench.py --model yolo11n --format ncnn --seconds 300 --camera
  ~/venvs/yolo/bin/python pi/tools/yolo_bench.py --model yolo26n --format ncnn --seconds 60 --max-fps 10
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_common import PiClock, new_run, open_camera  # noqa: E402

MODELS_DIR = Path.home() / "models" / "yolo"
FRAMES_GLOB = str(Path.home() / "runs" / "*-s03" / "frames" / "*.jpg")
LOG_S = 10


def read_int(path):
    try:
        return int(Path(path).read_text().strip())
    except (OSError, ValueError):
        return None


class Health:
    """CPU temperature and clock from /sys each call; get_throttled from a side thread every 2 s."""

    def __init__(self):
        self.throttled = None
        self.worst = 0
        self.running = True
        threading.Thread(target=self._poll, daemon=True).start()

    def _poll(self):
        while self.running:
            try:
                out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=5).stdout
                self.throttled = int(out.strip().split("=")[1], 16)
                self.worst |= self.throttled
            except (OSError, subprocess.SubprocessError, ValueError, IndexError):
                pass
            time.sleep(2)

    def sample(self):
        t = read_int("/sys/class/thermal/thermal_zone0/temp")
        f = read_int("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")
        return (t / 1000 if t else None), (f // 1000 if f else None), self.throttled


def load_model(name, fmt, imgsz):
    from ultralytics import YOLO
    MODELS_DIR.mkdir(parents=True, exist_ok=True)
    os.chdir(MODELS_DIR)                     # ultralytics downloads and exports next to the working directory
    pt = YOLO(f"{name}.pt")
    if fmt == "pt":
        return pt, f"{name}.pt"
    tag = f"{imgsz[0]}x{imgsz[1]}"
    target = MODELS_DIR / (f"{name}_{tag}.onnx" if fmt == "onnx" else f"{name}_{tag}_ncnn_model")
    if not target.exists():
        out = Path(pt.export(format=fmt, imgsz=list(imgsz)))
        out.rename(target)
    return YOLO(str(target), task="detect"), target.name


def frames_source(camera):
    if camera:
        cap, info = open_camera()
        return (lambda: cap.read()[1]), info
    files = sorted(f for f in glob.glob(FRAMES_GLOB) if "corners" not in f)
    blobs = []
    for f in files:
        im = cv2.imread(f)
        if im is not None and im.shape[:2] == (360, 640):
            blobs.append(Path(f).read_bytes())
    if not blobs:
        raise SystemExit(f"no 640x360 frames in {FRAMES_GLOB}")
    state = {"i": 0}

    def get():
        b = blobs[state["i"] % len(blobs)]
        state["i"] += 1
        return cv2.imdecode(np.frombuffer(b, dtype=np.uint8), cv2.IMREAD_COLOR)
    return get, {"source": "saved JPEG frames", "count": len(blobs), "glob": FRAMES_GLOB}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", default="yolo11n", help="ultralytics model name without .pt (default yolo11n)")
    ap.add_argument("--format", choices=("pt", "onnx", "ncnn"), default="ncnn")
    ap.add_argument("--imgsz", type=int, nargs=2, default=(384, 640), metavar=("H", "W"),
                    help="network input (default 384 640: 640x360 letterboxed)")
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--camera", action="store_true", help="read the U20CAM instead of saved frames")
    ap.add_argument("--threads", type=int, help="torch threads (pt only; default: torch's choice)")
    ap.add_argument("--max-fps", type=float, help="cap the loop at this rate (the 10 Hz controller needs about 10)")
    ap.add_argument("--tag", default="s08yolo")
    args = ap.parse_args()

    if args.threads:
        import torch
        torch.set_num_threads(args.threads)
    get, src = frames_source(args.camera)
    model, model_file = load_model(args.model, args.format, args.imgsz)
    extra = {"tool": "yolo_bench", "model": args.model, "format": args.format, "model_file": model_file,
             "imgsz": list(args.imgsz), "source": src, "seconds": args.seconds, "max_fps": args.max_fps}
    run_id, run_dir = new_run(args.tag, extra, frames=False)
    log = open(run_dir / "yolo_bench.log", "a", buffering=1)
    clock = PiClock()
    health = Health()
    print(f"run_id={run_id} {args.model} {args.format} {args.imgsz[0]}x{args.imgsz[1]} from {src.get('source', 'camera')}")

    for _ in range(5):                          # warm-up: first inferences allocate and compile
        model.predict(get(), imgsz=list(args.imgsz), verbose=False)

    t_start = time.monotonic()
    win_t, win_n = t_start, 0
    win_pre = win_inf = win_post = 0.0
    n = 0
    temps, fps_list = [], []
    cpu0 = os.times()
    dets = 0
    period = 1 / args.max_fps if args.max_fps else 0
    nxt = time.monotonic()
    while time.monotonic() - t_start < args.seconds:
        if period:
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
        frame = get()
        if frame is None:
            continue
        r = model.predict(frame, imgsz=list(args.imgsz), verbose=False)[0]
        dets += len(r.boxes)
        sp = r.speed
        win_pre += sp["preprocess"]
        win_inf += sp["inference"]
        win_post += sp["postprocess"]
        n += 1
        win_n += 1
        now = time.monotonic()
        if now - win_t >= LOG_S:
            fps = win_n / (now - win_t)
            temp, mhz, thr = health.sample()
            temps.append(temp)
            fps_list.append(fps)
            line = (f"fps={fps:.1f} pre_ms={win_pre / win_n:.1f} inf_ms={win_inf / win_n:.1f} "
                    f"post_ms={win_post / win_n:.1f} temp_c={temp} arm_mhz={mhz} throttled={thr if thr is None else hex(thr)}")
            log.write(f"{clock.ms()} {line}\n")
            print(f"  {now - t_start:5.0f} s  {line}")
            win_t, win_n = now, 0
            win_pre = win_inf = win_post = 0.0
    wall = time.monotonic() - t_start
    cpu1 = os.times()
    cpu_pct = ((cpu1.user - cpu0.user) + (cpu1.system - cpu0.system)) / wall * 100
    health.running = False
    summary = {"model": args.model, "format": args.format, "imgsz": list(args.imgsz), "max_fps": args.max_fps, "frames": n,
               "seconds": round(wall, 1), "fps": round(n / wall, 2),
               "fps_min_window": round(min(fps_list), 2) if fps_list else None,
               "temp_max_c": max(t for t in temps if t is not None) if any(temps) else None,
               "throttled_worst": hex(health.worst), "cpu_pct_of_one_core": round(cpu_pct),
               "detections_per_frame": round(dets / n, 2) if n else None}
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
