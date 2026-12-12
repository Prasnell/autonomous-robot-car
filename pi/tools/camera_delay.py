#!/usr/bin/env python3
"""The joystick page's camera delay (2026-11-13): from the frame's capture time on the Pi to the page showing it.

robotd runs on the fake ESP32 (nothing can move: no serial port is opened), with the real camera (--camera) or the
simulated one (--sim, a test of the measurement itself); the joystick page runs in headless Chromium on this Pi and
reports, for every frame, the delay it computes (robot camera_frame age when the server sent it, plus half the round
trip less the server's time, plus the download, decode and paint: pi/tools/joystick.py camNext). The same number
shows in the camera's corner on the phone, where Wi-Fi adds its share.

What it cannot see: the camera's own delay before the frame reaches the Pi (exposure, the USB MJPG transfer; tens of
ms on a UVC camera) and the phone's screen. A true glass-to-glass number needs the camera filming a clock on the
phone's screen.

Usage:
  python3 pi/tools/camera_delay.py              # the real camera, 20 s, prints median, p90, max and the parts
  python3 pi/tools/camera_delay.py --sim        # no camera (a test of the measurement)
  python3 pi/tools/camera_delay.py --seconds 60 --width 480 --fps 8
"""

import argparse
import json
import shutil
import statistics
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "sim"))
import joystick  # noqa: E402
from test_go_to_tag import Rig  # noqa: E402
from test_joystick_page import Chrome  # noqa: E402

LIMIT_MS = 300                  # the delay asked for (2026-11-13): over it, lower the size or the rate


def pct(v, q):
    s = sorted(v)
    return s[min(len(s) - 1, int(q * len(s)))]


def measure(seconds=20.0, sim=False, width=None, fps=None):
    """{n, median, p90, max, age_median (capture to the server's reply), fps_shown, width} from the page."""
    if width:
        joystick.CAMERA_WIDTH = width
    if fps:
        joystick.CAMERA_FPS = fps
    source = None
    if not sim:
        from robot.tagloop import CameraTagSource
        source = CameraTagSource
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (3000.0, 0.0, 180.0), source=source)
        srv = joystick.make_server(rig.state, port=0, host="127.0.0.1")
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        ch = Chrome(Path(tmp) / "chrome")
        try:
            ch.open(f"http://127.0.0.1:{srv.server_address[1]}/")
            time.sleep(3.0)                          # the first frames (camera start, page load) are not counted
            ch.js("window.camStats.lags.length = 0; window.camStats.frames = 0")
            ages = []
            t_end = time.monotonic() + seconds
            while time.monotonic() < t_end:          # robotd's own age of the newest frame, sampled beside the page
                r = rig.call("camera_frame", width=joystick.CAMERA_WIDTH, quality=joystick.CAMERA_QUALITY)
                if r.get("ok"):
                    ages.append(r["result"]["age_ms"])
                time.sleep(0.25)
            st = json.loads(ch.js("JSON.stringify({frames: window.camStats.frames, lags: window.camStats.lags})"))
        finally:
            ch.close()
            srv.shutdown()
            srv.server_close()
            rig.close()
    lags = st["lags"]                               # the newest 30
    if not lags:
        return {"n": 0, "frames": st["frames"]}
    return {"n": len(lags), "frames": st["frames"], "fps_shown": round(st["frames"] / seconds, 1),
            "median": statistics.median(lags), "p90": pct(lags, 0.9), "max": max(lags),
            "age_median": statistics.median(ages) if ages else None, "width": joystick.CAMERA_WIDTH,
            "fps_set": joystick.CAMERA_FPS, "camera": "simulated" if sim else "real"}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sim", action="store_true", help="the simulated camera (no hardware)")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--width", type=int, default=None, help=f"frame width (default joystick.py {joystick.CAMERA_WIDTH})")
    ap.add_argument("--fps", type=int, default=None, help=f"frames a second (default joystick.py {joystick.CAMERA_FPS})")
    a = ap.parse_args(argv)
    if not shutil.which("chromium"):
        print("no chromium")
        return 1
    r = measure(a.seconds, a.sim, a.width, a.fps)
    if not r["n"]:
        print(f"no frames shown ({r})")
        return 1
    print(f"{r['camera']} camera, {r['width']} wide at most {r['fps_set']} a second: shown {r['fps_shown']} a second")
    print(f"delay, capture on the Pi to shown on the page (newest {r['n']}): median {r['median']} ms, p90 {r['p90']}, "
          f"max {r['max']}; robotd's frame age alone, median {r['age_median']} ms")
    ok = r["median"] <= LIMIT_MS
    print(("OK" if ok else "OVER") + f": the limit is about {LIMIT_MS} ms (here on the Pi itself: Wi-Fi to the phone adds "
          "its round trip, the page's corner shows it)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
