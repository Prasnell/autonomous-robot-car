"""The camera, read on its own thread so only the newest frame is kept (stage 03 lesson: no slow blocking calls in
the capture loop). Used by robotd's vision loop; pi/tools/camera_common.py opens the camera the same way.
"""

import threading
import time

import cv2

# Stable path for the Innomaker U20CAM (USB 0c45:6366). /dev/video0 can change between boots.
DEVICE = "/dev/v4l/by-id/usb-Innomaker_Innomaker-U20CAM-1080p-S1_SN0001-video-index0"
# 16:9 modes show the full sensor width. The 4:3 modes (640x480, 800x600, 1280x960) crop about
# 25% off the sides, so 640x360 is the widest small mode (stage 03).
WIDTH, HEIGHT, FPS = 640, 360, 30
# Stall (2026-11-13, run 20261113-090200-demo: frames stuck at 666 from 68 s, error=none, nothing else holding the
# camera; demo_down / demo_up fixed it). robotd's camera watch (Camera.stall) calls a stall after STALL_MS without a
# new frame and asks for a reopen at most every REOPEN_EVERY_S while it lasts. The reader thread owns the capture and
# does the reopen itself (a release from another thread while read() blocks can crash OpenCV). READ_TIMEOUT_MS bounds
# a blocked read() where the backend takes it (OpenCV 4.10 V4L2 does; the default select() timeout is 10 s).
# 2026-11-19 (run 20261119-090000-demo, 24 stalls at motor starts): 2000 / 5.0 / 1500 cost about 3 s of frames per
# stall; at 25 fps a 1 s gap is already 25 frames lost, so the stall is called and the reopen asked for sooner.
STALL_MS = 1000                 # no new frame for this long is a stall (robotd logs camera_stall, status says so)
REOPEN_EVERY_S = 3.0            # while it lasts, robotd asks for a reopen at most this often
READ_TIMEOUT_MS = 700           # CAP_PROP_READ_TIMEOUT_MSEC: a blocked read() gives up after this
REOPEN_PAUSE_S = 0.5            # between the release and the new open (the driver lets the device go)


def open_camera(device=DEVICE, width=WIDTH, height=HEIGHT, fps=FPS, fourcc="MJPG"):
    """Open the camera through V4L2 and return (cap, info). Raises RuntimeError if it fails."""
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open camera {device}")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    if hasattr(cv2, "CAP_PROP_READ_TIMEOUT_MSEC"):
        cap.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, READ_TIMEOUT_MS)
    code = int(cap.get(cv2.CAP_PROP_FOURCC))
    info = {
        "device": device,
        "fourcc": "".join(chr((code >> 8 * i) & 0xFF) for i in range(4)),
        "width": int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
        "height": int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
        "fps": cap.get(cv2.CAP_PROP_FPS),
    }
    return cap, info


class Camera:
    """Newest frame and the clock time it arrived. clock: anything with ms() (robot.runs.PiClock)."""

    def __init__(self, clock, device=DEVICE, opener=open_camera):
        self.clock = clock
        self.device, self.opener = device, opener
        self.cap, self.info = opener(device)
        self.frame, self.n, self.t = None, 0, None
        self.t_open = clock.ms()
        self.lock = threading.Lock()
        self.running = True
        self.want_reopen = False
        self.reopens = 0                # reopens done (each a release and a new open)
        self.reopen_error = None        # the last failed open, or None
        self.read_fails = 0             # read() returning no frame, since start
        self.thread = threading.Thread(target=self._read, daemon=True, name="camera")
        self.thread.start()

    def _read(self):
        while self.running:
            if self.want_reopen:
                self._reopen()
                continue
            ok, f = (False, None) if self.cap is None else self.cap.read()
            if ok:
                t = self.clock.ms()
                with self.lock:
                    self.frame, self.n, self.t = f, self.n + 1, t
            else:
                self.read_fails += 1
                time.sleep(0.01)

    def _reopen(self):
        """On the reader thread only: release the capture and open it again."""
        self.want_reopen = False
        try:
            if self.cap is not None:
                self.cap.release()
        except Exception:               # noqa: BLE001 - a dead device may fail its release too
            pass
        self.cap = None
        time.sleep(REOPEN_PAUSE_S)
        try:
            self.cap, self.info = self.opener(self.device)
            self.reopen_error = None
            self.t_open = self.clock.ms()   # a fresh STALL_MS for the new capture; a failed open stays stalled
        except Exception as e:          # noqa: BLE001 - unplugged, busy: tried again on the next request
            self.reopen_error = f"{type(e).__name__}: {e}"[:160]
            time.sleep(REOPEN_PAUSE_S)
        self.reopens += 1

    def request_reopen(self):
        """Ask the reader thread to reopen the camera (it does so once its current read() returns)."""
        self.want_reopen = True

    def stall(self):
        """{stalled, age_ms (since the newest frame, or since the open with none yet), frames, reopens, error}."""
        with self.lock:
            t, n = self.t, self.n
        now = self.clock.ms()
        age = now - (self.t_open if t is None else max(t, self.t_open))    # a reopen gets a fresh STALL_MS
        return {"stalled": age > STALL_MS, "age_ms": age, "frames": n, "reopens": self.reopens,
                "error": self.reopen_error}

    def get(self):
        """(frame, frame number, t_pi) of the newest frame."""
        with self.lock:
            return self.frame, self.n, self.t

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        if self.cap is not None:
            self.cap.release()
