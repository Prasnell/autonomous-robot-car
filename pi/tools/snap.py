#!/usr/bin/env python3
"""Still frames from the driving camera, for the VLM feasibility test (docs/vlm_feasibility_test_sheet.md).

The car is carried by hand with the motors off. This tool opens the camera only: it never opens the serial port and
imports nothing that can reach the ESP32, so it cannot send a motion command. Frames are raw: no annotations, no
undistortion. The camera is opened by robot.camera, the same code and settings as robotd.

Usage:
  python3 pi/tools/snap.py --serve            # phone page on port 8090, a new session folder, the example frame list
  python3 pi/tools/snap.py --serve --resume   # the same, carrying on in the newest session on the first frame missing
  python3 pi/tools/snap.py --serve --list my_frames.txt   # another frame list, one name per line
  python3 pi/tools/snap.py L-piano-15         # one frame, a new session folder
  python3 pi/tools/snap.py --resume L-piano-15  # one frame into the newest session
  python3 pi/tools/snap.py --finish           # the newest session as a .tar.gz, and the scp command

Output: ~/snaps/<YYYYMMDD-HHMMSS>/<name>.jpg and <name>.json. The archive is ~/snaps/<YYYYMMDD-HHMMSS>.tar.gz, written
by Finish on the page and when --serve stops (Ctrl+C). A skipped frame is simply a frame with no .jpg, so --resume
starts on the first one missing.

For other tools (the mapping drive):
  from snap import open_snap_camera, capture
  camera = open_snap_camera()                       # raises CameraUnavailable with what to run first
  jpg = capture(camera, Path("~/somewhere").expanduser(), "name")
"""

import argparse
import getpass
import json
import os
import re
import signal
import socket
import sys
import tarfile
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")  # a busy camera gets our message, not OpenCV's warning
import cv2  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.camera import DEVICE, Camera  # noqa: E402
from robot.runs import PiClock  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
FRAMES_FILE = REPO / "docs" / "snap_frames_example.txt"   # the default list (an example: write your own); --list picks another
SNAPS_DIR = Path.home() / "snaps"

JPEG_QUALITY = 95               # high: the 640x360 frame should reach the VLM with no visible JPEG loss
HTTP_PORT = 8090                # 8080 belongs to the voice adapter and calibrate_lens.py
WARMUP_S = 1.0                  # after opening, so auto exposure settles before the first frame is kept
FRAME_TIMEOUT_S = 3.0           # no new camera frame for this long: the capture fails and the list does not move
FRESH_FRAMES = 2                # a kept frame is at least this many frames newer than the button press

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]*$")
LIST_NAME_RE = re.compile(r"^(L|H)-([a-z]+)-(05|15|30|room)(-evening)?$")
SESSION_RE = re.compile(r"^\d{8}-\d{6}$")
DISTANCES = {"05": "about 0.5 m from", "15": "about 1.5 m from", "30": "3 m or more from"}
_WORDS = {"livingroom": "living room", "familyarea": "family area", "coffeetable": "coffee table",
          "diningtable": "dining table"}
_CONTROLS = {"auto_exposure": cv2.CAP_PROP_AUTO_EXPOSURE, "exposure": cv2.CAP_PROP_EXPOSURE, "gain": cv2.CAP_PROP_GAIN,
             "brightness": cv2.CAP_PROP_BRIGHTNESS, "contrast": cv2.CAP_PROP_CONTRAST,
             "saturation": cv2.CAP_PROP_SATURATION, "auto_wb": cv2.CAP_PROP_AUTO_WB}


class SnapError(Exception):
    """Something the person at the phone or terminal can act on."""


class CameraUnavailable(SnapError):
    """The camera cannot be opened; the message says what to do."""


# --- the camera ---

def camera_holders(device=DEVICE, proc=Path("/proc")):
    """[(pid, command line)] of the processes with the camera's device node open."""
    node = os.path.realpath(device)
    found = []
    for p in proc.iterdir():
        if not p.name.isdigit() or int(p.name) == os.getpid():
            continue
        try:
            if any(os.path.realpath(fd) == node for fd in (p / "fd").iterdir()):
                cmd = (p / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
                found.append((int(p.name), cmd))
        except OSError:                         # gone already, or another user's process
            continue
    return found


def unavailable_message(device, holders, tool="snap.py"):
    """What went wrong and what to run first. Nothing here stops anything. tool: who is asking (tagcheck.py too)."""
    if not os.path.exists(device):
        return f"Camera not found: {device}\nCheck its USB cable, then: v4l2-ctl --list-devices"
    lines = [f"The camera is busy: {device}"]
    lines += [f"  held by pid {pid}: {cmd}" for pid, cmd in holders]
    if not holders:
        lines.append("  by a process this user cannot see. Look with: sudo fuser -v /dev/video0")
    if not holders or any("robotd" in cmd for _, cmd in holders):
        lines.append("Run this first: pi/tools/demo_down.sh")
        lines.append("(If you started robotd by hand, press Ctrl+C in its terminal instead.)")
    others = [pid for pid, cmd in holders if "robotd" not in cmd]
    if others:
        lines.append(f"Stop this first (Ctrl+C in its terminal, or kill {' '.join(map(str, others))}).")
    lines.append(f"{tool} stopped nothing. Run it again after that.")
    return "\n".join(lines)


def open_snap_camera(device=DEVICE, warmup_s=WARMUP_S, tool="snap.py"):
    """The camera as robotd opens it, frames flowing and exposure settled. Raises CameraUnavailable."""
    try:
        camera = Camera(PiClock(), device)
    except RuntimeError:
        raise CameraUnavailable(unavailable_message(device, camera_holders(device), tool)) from None
    deadline = time.monotonic() + FRAME_TIMEOUT_S
    while camera.get()[0] is None:
        if time.monotonic() > deadline:
            camera.close()
            raise CameraUnavailable(unavailable_message(device, camera_holders(device), tool))
        time.sleep(0.01)
    time.sleep(warmup_s)
    return camera


def fresh_frame(camera):
    """A frame that started after this call, so the view at the button press and not one from before it."""
    want = camera.get()[1] + FRESH_FRAMES
    deadline = time.monotonic() + FRAME_TIMEOUT_S
    while True:
        frame, n, _ = camera.get()
        if frame is not None and n >= want:
            return frame
        if time.monotonic() > deadline:
            raise SnapError(f"no new camera frame for {FRAME_TIMEOUT_S:g} s: is the camera still plugged in?")
        time.sleep(0.005)


def camera_settings(camera):
    """open_camera's info plus the controls as they are now (auto exposure moves them between frames)."""
    settings = dict(camera.info)
    cap = getattr(camera, "cap", None)
    if cap is not None:
        settings["controls"] = {k: cap.get(prop) for k, prop in _CONTROLS.items()}
    return settings


# --- saving ---

def height_tag(name):
    """L or H from the name's first part, None for a name without one."""
    return name[0] if re.match(r"^[LH]-", name) else None


def _write_atomic(path, data):
    """A power bank pulled mid-write leaves the old file, not half of a new one. Retake overwrites this way too."""
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def capture(camera, out_dir, name):
    """Save a fresh raw frame as out_dir/<name>.jpg with its sidecar <name>.json; returns the .jpg path.

    camera: anything with get() -> (frame, n, t) and .info, normally open_snap_camera()'s."""
    if not NAME_RE.match(name):
        raise SnapError(f"bad frame name {name!r}: letters, digits, dot, dash and underscore only")
    frame = fresh_frame(camera)
    ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise SnapError("JPEG encoding failed")
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    side = {"name": name, "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "resolution": [frame.shape[1], frame.shape[0]], "height_tag": height_tag(name),
            "jpeg_quality": JPEG_QUALITY, "camera": camera_settings(camera)}
    _write_atomic(out_dir / f"{name}.jpg", jpg.tobytes())
    _write_atomic(out_dir / f"{name}.json", (json.dumps(side, indent=2) + "\n").encode())
    return out_dir / f"{name}.jpg"


def new_session_dir(snaps_dir=SNAPS_DIR):
    """The folder's path only: it is made by the first capture, so a session with no frames leaves nothing behind."""
    return Path(snaps_dir) / datetime.now().strftime("%Y%m%d-%H%M%S")


def newest_session(snaps_dir=SNAPS_DIR):
    snaps_dir = Path(snaps_dir)
    found = sorted(p for p in snaps_dir.glob("*") if p.is_dir() and SESSION_RE.match(p.name))
    if not found:
        raise SnapError(f"no session folder in {snaps_dir}")
    return found[-1]


def write_archive(session_dir):
    """<session>.tar.gz next to the session folder, replacing an earlier one; returns its path."""
    session_dir = Path(session_dir)
    if not any(session_dir.glob("*.jpg")):
        raise SnapError("no frames captured yet")
    out = session_dir.with_name(session_dir.name + ".tar.gz")
    tmp = out.with_name(out.name + ".tmp")
    with tarfile.open(tmp, "w:gz") as tar:
        tar.add(session_dir, arcname=session_dir.name)
    os.replace(tmp, out)
    return out


def scp_command(archive):
    return f"scp {getpass.getuser()}@{socket.gethostname()}.local:{archive} ."


# --- the frame list ---

def find_list(path):
    """A frame list as given, else relative to the repo (so docs/... works from any folder). Raises SnapError."""
    p = Path(path).expanduser()
    for cand in (p, REPO / p):
        if cand.is_file():
            return cand
    raise SnapError(f"frame list not found: {path}")


def load_frames(path=FRAMES_FILE):
    names = [line.strip() for line in Path(path).read_text().splitlines() if line.strip()]
    if not names:
        raise SnapError(f"{path}: no frame names")
    bad = [n for n in names if not NAME_RE.match(n)]
    if bad or len(set(names)) != len(names):
        raise SnapError(f"{path}: bad or repeated names: {bad or 'repeats'}")
    return names


def _conditions(name):
    m = LIST_NAME_RE.match(name)
    if not m:
        return ""
    return ("car on the floor" if m[1] == "L" else "car on the box") + (", evening light" if m[4] else "")


def setup_line(name):
    """Where the car goes for this frame, in words, from the name."""
    m = LIST_NAME_RE.match(name)
    if not m:
        return ""
    what = _WORDS.get(m[2], m[2])
    where = (f"from a corner or doorway of the {what}, facing into it, as much of the {what} in view as possible"
             if m[3] == "room" else f"{DISTANCES[m[3]]} the {what}, camera pointed straight at it")
    return f"{_conditions(name).capitalize()}. {where[0].upper()}{where[1:]}."


class Session:
    """The walk through the frame list: which frame is next, what is saved. The files are the record of what was
    captured, so the phone can reload and --resume can carry on. Every action is safe from several threads."""

    def __init__(self, frames, out_dir, camera, list_file=None):
        self.frames, self.dir, self.camera, self.list_file = list(frames), Path(out_dir), camera, list_file
        self.last = None                        # the frame Retake overwrites and the page shows
        self.archive = None
        self.lock = threading.RLock()
        self.i = self._next_missing(0)

    def has(self, name):
        return (self.dir / f"{name}.jpg").exists()

    def _next_missing(self, start):
        return next((k for k in range(start, len(self.frames)) if not self.has(self.frames[k])), len(self.frames))

    def capture(self):
        with self.lock:
            if self.i >= len(self.frames):
                raise SnapError("the list is finished: Back to redo a frame, or Finish")
            name = self.frames[self.i]
            capture(self.camera, self.dir, name)
            self.last, self.archive = name, None
            self.i = self._next_missing(self.i + 1)

    def retake(self):
        with self.lock:
            if self.last is None:
                raise SnapError("nothing to retake yet")
            capture(self.camera, self.dir, self.last)
            self.archive = None

    def skip(self):
        with self.lock:
            self.i = min(self.i + 1, len(self.frames))

    def back(self):
        with self.lock:
            self.i = max(self.i - 1, 0)
            if self.has(self.frames[self.i]):
                self.last = self.frames[self.i]

    def finish(self):
        with self.lock:
            self.archive = write_archive(self.dir)
            print(f"\nArchive: {self.archive}\nCopy it to the Mac:\n  {scp_command(self.archive)}\n", flush=True)

    def state(self):
        with self.lock:
            n = len(self.frames)
            name = self.frames[self.i] if self.i < n else None
            prev = self.frames[self.i - 1] if 0 < self.i < n else None
            change = bool(prev) and _conditions(prev) != _conditions(name)
            missing = [f for f in self.frames if not self.has(f)]
            last_jpg = self.dir / f"{self.last}.jpg"
            return {"index": self.i, "total": n, "name": name, "captured": n - len(missing),
                    "skipped": sum(1 for f in self.frames[:self.i] if not self.has(f)),
                    "setup": setup_line(name) if name else "", "already": bool(name) and self.has(name),
                    "change": f"CHANGE: {_conditions(name)}" if change else "", "missing": missing,
                    "last": self.last, "last_version": last_jpg.stat().st_mtime_ns if self.last else 0,
                    "folder": str(self.dir), "archive": str(self.archive) if self.archive else None,
                    "scp": scp_command(self.archive) if self.archive else None}


# --- the phone page ---

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Snap</title>
<style>
:root { color-scheme: dark; }
* { box-sizing: border-box; }
body { margin: 0 auto; max-width: 560px; padding: 12px 16px 32px; background: #15181c; color: #eef1f4;
       font: 17px/1.35 system-ui, sans-serif; }
#progress { display: flex; justify-content: space-between; color: #a9b3bd; }
#bar { height: 8px; background: #2c323a; border-radius: 4px; margin: 6px 0 14px; overflow: hidden; }
#fill { height: 100%; width: 0; background: #4fb477; }
#name { font-size: 34px; font-weight: 700; line-height: 1.15; overflow-wrap: anywhere; }
#setup { color: #c6ced6; margin: 6px 0 12px; min-height: 2.7em; }
.note { padding: 8px 12px; border-radius: 8px; margin: 0 0 10px; font-weight: 600; }
#change { background: #f2c14e; color: #15181c; }
#already { background: #2c323a; }
#error { background: #b3362f; color: #fff; }
button { width: 100%; min-height: 68px; border: 0; border-radius: 12px; font: 600 20px system-ui, sans-serif;
         color: #eef1f4; background: #39424c; touch-action: manipulation; }
button:disabled { opacity: .4; }
#capture { min-height: 104px; font-size: 30px; background: #2f8f57; margin-bottom: 10px; }
#row { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 10px; margin-bottom: 14px; }
#shot { width: 100%; display: block; border-radius: 8px; background: #000; }
#caption { color: #a9b3bd; margin: 6px 0 16px; }
#finish { background: #2a5d8f; }
#result { margin-top: 12px; white-space: pre-wrap; overflow-wrap: anywhere; font-family: ui-monospace, monospace; font-size: 14px;
          user-select: all; }
[hidden] { display: none !important; }
</style></head><body>
<div id="progress"><b id="count"></b><span id="pos"></span></div>
<div id="bar"><div id="fill"></div></div>
<div id="name"></div>
<div id="setup"></div>
<div class="note" id="change" hidden></div>
<div class="note" id="already" hidden>Already captured. Capture overwrites it.</div>
<div class="note" id="error" hidden></div>
<button id="capture">Capture</button>
<div id="row"><button id="back">Back</button><button id="skip">Skip</button><button id="retake">Retake</button></div>
<img id="shot" alt="last captured frame" hidden>
<div id="caption"></div>
<button id="finish">Finish</button>
<div id="result" hidden></div>
<script>
const $ = id => document.getElementById(id);
const actions = ["capture", "back", "skip", "retake", "finish"];
let s = null, busy = false;

function show(el, text) { el.textContent = text || ""; el.hidden = !text; }

function render() {
  const end = s.name === null;
  $("count").textContent = s.captured + " / " + s.total;
  $("pos").textContent = (end ? "end of list" : "frame " + (s.index + 1)) + (s.skipped ? ", " + s.skipped + " skipped" : "");
  $("fill").style.width = (100 * s.captured / s.total) + "%";
  $("name").textContent = end ? "End of list" : s.name;
  $("setup").textContent = end ? (s.missing.length ? "Missing: " + s.missing.join(", ") : "All frames captured. Tap Finish.") : s.setup;
  show($("change"), s.change);
  $("already").hidden = !s.already;
  $("capture").disabled = busy || end;
  $("back").disabled = busy || s.index === 0;
  $("skip").disabled = busy || end;
  $("retake").disabled = busy || !s.last;
  $("finish").disabled = busy || s.captured === 0;
  if (s.last) {
    $("shot").src = "/frame/" + encodeURIComponent(s.last) + ".jpg?v=" + s.last_version;
    $("shot").hidden = false;
    $("caption").textContent = "Last frame: " + s.last;
  }
  show($("result"), s.scp ? s.archive + "\\n" + s.scp : "");
}

async function call(path, options) {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), 10000);
  try {
    const r = await fetch(path, {...options, signal: ctl.signal});
    const body = await r.json();
    s = body.state;
    show($("error"), body.error);
  } catch (e) {
    show($("error"), "No answer from the Pi. Check the Wi-Fi, then look at the frame name before tapping again.");
  } finally {
    clearTimeout(timer);
  }
}

async function act(name) {
  if (busy || !s) return;
  busy = true;
  render();
  if (name === "capture") $("capture").textContent = "Capturing...";
  await call("/action/" + name, {method: "POST", headers: {"Content-Type": "application/json"},
                                 body: JSON.stringify({expect: s.index})});
  busy = false;
  $("capture").textContent = "Capture";
  render();
}

async function refresh() {
  if (busy) return;
  await call("/state");
  if (s) render();
}

actions.forEach(a => $(a).addEventListener("click", () => act(a)));
document.addEventListener("visibilitychange", () => { if (!document.hidden) refresh(); });
refresh();
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    session = None

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, error=None):
        body = json.dumps({"state": self.session.state(), "error": error}).encode()
        self._send(code, body, "application/json")

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/":
            return self._send(200, PAGE.encode(), "text/html; charset=utf-8")
        if path == "/state":
            return self._json(200)
        m = re.match(r"^/frame/(.+)\.jpg$", path)
        if m and m[1] in self.session.frames and self.session.has(m[1]):
            return self._send(200, (self.session.dir / f"{m[1]}.jpg").read_bytes(), "image/jpeg")
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        action = self.path.removeprefix("/action/")
        if action not in ("capture", "retake", "skip", "back", "finish"):
            return self._send(404, b"not found", "text/plain")
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
        except ValueError:
            return self._json(400, "bad request")
        with self.session.lock:
            # A second tap, or a page left open on an old frame, must not land on the wrong name.
            if "expect" in body and body["expect"] != self.session.i:
                return self._json(409, "The list had moved on. Check the frame name, then tap again.")
            try:
                getattr(self.session, action)()
            except SnapError as e:
                return self._json(409, str(e))
        self._json(200)


def make_server(session, port=HTTP_PORT, host="0.0.0.0"):
    handler = type("SessionHandler", (Handler,), {"session": session})
    return ThreadingHTTPServer((host, port), handler)


def lan_ip():
    """This Pi's address on the network with the default route; no packet is sent."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return None


def serve(session, port):
    try:
        server = make_server(session, port)
    except OSError as e:
        raise SnapError(f"port {port} is not free ({e.strerror}): stop what uses it, or use --http-port") from None
    signal.signal(signal.SIGTERM, signal.default_int_handler)   # kill stops it like Ctrl+C: the archive still gets written
    st = session.state()
    print("SETUP: motors off, Pi on the power bank, car carried by hand. docs/vlm_feasibility_test_sheet.md")
    print(f"Session folder: {session.dir}  ({st['captured']} / {st['total']} captured)")
    print(f"Frame list: {session.list_file}")
    print("Open on the phone (same Wi-Fi):")
    print(f"  http://{socket.gethostname()}.local:{port}")
    ip = lan_ip()
    if ip:
        print(f"  http://{ip}:{port}")
    print("Ctrl+C here to stop. That also writes the archive.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        try:
            session.finish()
        except SnapError as e:
            print(f"No archive: {e}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("name", nargs="?", help="capture one frame with this name")
    ap.add_argument("--serve", action="store_true", help="start the phone page")
    ap.add_argument("--resume", action="store_true", help="carry on in the newest session instead of a new one")
    ap.add_argument("--finish", action="store_true", help="archive the newest session and print the scp command")
    ap.add_argument("--list", metavar="FILE", help="frame list for --serve (default: docs/snap_frames_example.txt)")
    ap.add_argument("--http-port", type=int, default=HTTP_PORT)
    ap.add_argument("--snaps-dir", default=str(SNAPS_DIR), help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if sum([bool(args.name), args.serve, args.finish]) != 1:
        ap.error("give a frame name, --serve or --finish")
    if args.list and not args.serve:
        ap.error("--list goes with --serve")

    try:
        if args.finish:
            archive = write_archive(newest_session(args.snaps_dir))
            print(f"Archive: {archive}\nCopy it to the Mac:\n  {scp_command(archive)}")
            return 0
        if args.name and not NAME_RE.match(args.name):
            raise SnapError(f"bad frame name {args.name!r}: letters, digits, dot, dash and underscore only")
        out_dir = newest_session(args.snaps_dir) if args.resume else new_session_dir(args.snaps_dir)
        list_file = find_list(args.list) if args.list else FRAMES_FILE
        frames = load_frames(list_file)
        camera = open_snap_camera()
        try:
            if args.serve:
                serve(Session(frames, out_dir, camera, list_file), args.http_port)
            else:
                jpg = capture(camera, out_dir, args.name)
                print(f"Saved {jpg}\nAdd more with --resume <name>; archive with --finish.")
        finally:
            camera.close()
    except SnapError as e:
        print(e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
