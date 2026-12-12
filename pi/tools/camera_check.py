#!/usr/bin/env python3
"""Stage 03 camera soak test.

Captures from the USB camera for a set time (default 10 minutes). Every 10 s it logs the
frame rate, failed reads, dropped frames, CPU temperature, and the Pi's undervoltage and
throttling flags from `vcgencmd get_throttled`. Saves one frame at the start.

Output goes to ~/runs/<run_id>/ (docs/logging.md):
  meta.json          run ID, start time, git commit, camera settings
  camera_check.log   one line per 10 s interval, as `<t_pi> <key=value ...>`
  summary.json       totals for the whole run
  frames/<t_pi>.jpg  the first good frame

Dropped frames are estimated from gaps between frames: a gap of about 2 frame periods
counts as 1 dropped frame, 3 periods as 2, and so on. A failed read is cap.read() returning
no image.

Does not touch the serial port. Usage:
  python3 pi/tools/camera_check.py              # 10 minutes
  python3 pi/tools/camera_check.py --minutes 1
"""

import argparse
import json
import subprocess
import sys
import time

import cv2

from camera_common import DEVICE, FPS, HEIGHT, WIDTH, PiClock, new_run, open_camera

# get_throttled bits. Bits 0 to 3 are "now", bits 16 to 19 are "since boot".
THROTTLE_BITS = {
    0: "undervoltage",
    1: "arm_freq_capped",
    2: "throttled",
    3: "soft_temp_limit",
    16: "undervoltage_since_boot",
    17: "arm_freq_capped_since_boot",
    18: "throttled_since_boot",
    19: "soft_temp_limit_since_boot",
}
REOPEN_AFTER_FAILS = 30  # consecutive failed reads before reopening the camera


def vcgencmd(*args):
    try:
        out = subprocess.run(["vcgencmd", *args], capture_output=True, text=True, timeout=2)
        return out.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def read_throttled():
    """Return (raw int or None, list of active flag names)."""
    text = vcgencmd("get_throttled")  # "throttled=0x50000"
    try:
        raw = int(text.split("=")[1], 16)
    except (IndexError, ValueError):
        return None, ["unreadable"]
    return raw, [name for bit, name in THROTTLE_BITS.items() if raw & (1 << bit)]


def read_temp_c():
    text = vcgencmd("measure_temp")  # "temp=52.1'C"
    try:
        return float(text.split("=")[1].split("'")[0])
    except (IndexError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--interval", type=float, default=10.0, help="seconds between log lines")
    ap.add_argument("--device", default=DEVICE)
    ap.add_argument("--width", type=int, default=WIDTH)
    ap.add_argument("--height", type=int, default=HEIGHT)
    ap.add_argument("--fps", type=int, default=FPS)
    ap.add_argument("--fourcc", default="MJPG")
    ap.add_argument("--tag", default="s03")
    args = ap.parse_args()

    cap, cam = open_camera(args.device, args.width, args.height, args.fps, args.fourcc)
    if (cam["width"], cam["height"]) != (args.width, args.height):
        print(f"warning: asked for {args.width}x{args.height}, camera gave {cam['width']}x{cam['height']}")
    run_id, run_dir = new_run(args.tag, {"tool": "camera_check", "camera": cam,
                                         "minutes": args.minutes, "interval_s": args.interval})
    clock = PiClock()
    log = open(run_dir / "camera_check.log", "w", buffering=1)

    def emit(line):
        line = f"{clock.ms()} {line}"
        log.write(line + "\n")
        print(line, flush=True)

    raw0, flags0 = read_throttled()
    emit(f"start run_id={run_id} device={cam['device']} fourcc={cam['fourcc']} "
         f"size={cam['width']}x{cam['height']} fps_set={cam['fps']:g} "
         f"throttled=0x{raw0 or 0:x} flags={','.join(flags0) or 'none'} temp_c={read_temp_c()}")

    period = 1.0 / args.fps
    duration = args.minutes * 60.0
    tot = {"frames": 0, "failed": 0, "dropped": 0, "reopens": 0}
    win = {"frames": 0, "failed": 0, "dropped": 0}
    fps_list, temps, flags_seen, throttled_max = [], [], set(flags0), raw0 or 0
    max_gap = 0.0
    first_frame = None
    consecutive_fails = 0
    last_t = None
    t_start = time.monotonic()
    t_win = t_start

    try:
        while True:
            now = time.monotonic()
            if now - t_start >= duration:
                break
            ok, frame = cap.read()
            t = time.monotonic()
            if not ok or frame is None:
                win["failed"] += 1
                consecutive_fails += 1
                if consecutive_fails >= REOPEN_AFTER_FAILS:
                    emit(f"reopen after {consecutive_fails} failed reads")
                    cap.release()
                    time.sleep(0.5)
                    cap, _ = open_camera(args.device, args.width, args.height, args.fps, args.fourcc)
                    tot["reopens"] += 1
                    consecutive_fails = 0
                    last_t = None
            else:
                consecutive_fails = 0
                win["frames"] += 1
                if last_t is not None:
                    gap = t - last_t
                    max_gap = max(max_gap, gap)
                    win["dropped"] += max(0, round(gap / period) - 1)
                last_t = t
                if first_frame is None:
                    first_frame = f"frames/{clock.ms()}.jpg"
                    cv2.imwrite(str(run_dir / first_frame), frame)
                    emit(f"saved {first_frame}")

            if t - t_win >= args.interval:
                fps = win["frames"] / (t - t_win)
                raw, flags = read_throttled()
                temp = read_temp_c()
                fps_list.append(fps)
                if temp is not None:
                    temps.append(temp)
                flags_seen.update(flags)
                throttled_max |= raw or 0
                emit(f"fps={fps:.1f} frames={win['frames']} failed={win['failed']} dropped={win['dropped']} "
                     f"throttled=0x{raw or 0:x} flags={','.join(flags) or 'none'} temp_c={temp}")
                for k in win:
                    tot[k] += win[k]
                    win[k] = 0
                t_win = t
    except KeyboardInterrupt:
        emit("stopped by user")
    finally:
        cap.release()

    for k in win:
        tot[k] += win[k]
    elapsed = time.monotonic() - t_start
    summary = {
        "schema": "camera_check/1",
        "run_id": run_id,
        "elapsed_s": round(elapsed, 1),
        "frames": tot["frames"],
        "failed_reads": tot["failed"],
        "dropped_est": tot["dropped"],
        "reopens": tot["reopens"],
        "fps_mean": round(tot["frames"] / elapsed, 2) if elapsed else None,
        "fps_min_interval": round(min(fps_list), 2) if fps_list else None,
        "fps_max_interval": round(max(fps_list), 2) if fps_list else None,
        "max_gap_ms": round(max_gap * 1000, 1),
        "temp_c_min": min(temps) if temps else None,
        "temp_c_max": max(temps) if temps else None,
        "throttled_or": f"0x{throttled_max:x}",
        "flags_seen": sorted(flags_seen),
        "first_frame": first_frame,
    }
    (run_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    emit("end " + " ".join(f"{k}={v}" for k, v in summary.items() if k != "schema"))
    log.close()
    print(f"\nrun folder: {run_dir}")
    return 0 if tot["frames"] and not tot["reopens"] else 1


if __name__ == "__main__":
    sys.exit(main())
