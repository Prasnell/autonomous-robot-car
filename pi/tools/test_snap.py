#!/usr/bin/env python3
"""Tests for pi/tools/snap.py with a fake camera, no hardware. Run: python3 pi/tools/test_snap.py"""

import ast
import json
import sys
import tarfile
import tempfile
import threading
import urllib.error
import urllib.request
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import snap  # noqa: E402

failures = []
LANDMARKS = "piano sofa coffeetable couch diningtable island fridge".split()
ROOMS = "livingroom hallway bedroom kitchen".split()
MIN_LIST = ["L-livingroom-room", "L-piano-15", "L-coffeetable-15", "H-livingroom-room", "H-piano-15", "H-coffeetable-15",
            "L-hallway-room", "H-hallway-room", "L-bedroom-room", "H-bedroom-room",
            "L-kitchen-room", "L-island-15", "H-kitchen-room", "H-island-15"]
# a 46-name list (every landmark at three distances, every room, three evening frames), written for these tests
FULL_NAMES = [f"L-{m}-{d}" for m in LANDMARKS for d in ("05", "15", "30")]
FULL_NAMES += [f"L-{r}-room" for r in ROOMS]
FULL_NAMES += ["L-piano-15-evening", "L-island-15-evening", "L-livingroom-room-evening"]
FULL_NAMES += [f"H-{m}-{d}" for m in LANDMARKS for d in ("15", "30")]
FULL_NAMES += [f"H-{r}-room" for r in ROOMS]
FULL_LIST = Path(tempfile.mkdtemp(prefix="snap_list_")) / "frames_46.txt"
FULL_LIST.write_text("\n".join(FULL_NAMES) + "\n")


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class FakeCamera:
    """Each new frame is a flat grey one step brighter, so an overwritten file can be told from the old one."""

    def __init__(self):
        self.n = 0
        self.info = {"device": "fake", "fourcc": "MJPG", "width": 640, "height": 360, "fps": 30.0}

    def get(self):
        self.n += 1
        return np.full((360, 640, 3), self.n % 250, np.uint8), self.n, self.n * 33

    def close(self):
        pass


class DeadCamera(FakeCamera):
    def get(self):
        return None, 0, None


def grey(path):
    return int(cv2.imread(str(path))[0, 0, 0])


def test_frame_list():
    want = FULL_NAMES
    got = snap.load_frames(FULL_LIST)
    check("46-frame list: unchanged, in its order", got == want and len(got) == 46, f"{len(got)} names")
    check("every name gets a setup line", all(snap.setup_line(n) for n in got))
    short = snap.load_frames()
    check("the default list is the 14-frame example, in the asked order",
          snap.FRAMES_FILE.name == "snap_frames_example.txt" and short == MIN_LIST, str(short))
    check("every short-list name gets a setup line", all(snap.setup_line(n) for n in short))
    check("setup line, a -15 frame", snap.setup_line("H-coffeetable-15") ==
          "Car on the box. About 1.5 m from the coffee table, camera pointed straight at it.",
          snap.setup_line("H-coffeetable-15"))
    check("setup line, a room frame", snap.setup_line("L-livingroom-room") ==
          "Car on the floor. From a corner or doorway of the living room, facing into it, as much of the living room "
          "in view as possible.", snap.setup_line("L-livingroom-room"))
    check("setup line, an -evening frame", snap.setup_line("L-piano-15-evening").startswith(
          "Car on the floor, evening light. About 1.5 m"), snap.setup_line("L-piano-15-evening"))


def test_walk(root):
    frames = snap.load_frames(FULL_LIST)
    d = root / "20261107-090000"
    s = snap.Session(frames, d, FakeCamera())
    check("a new session starts on the first name", s.state()["name"] == "L-piano-05")
    check("no folder before the first capture", not d.exists())
    try:
        s.retake()
        check("retake with nothing captured refused", False)
    except snap.SnapError:
        check("retake with nothing captured refused", True)

    s.capture()
    st = s.state()
    check("capture moves to the next name", st["name"] == "L-piano-15" and st["captured"] == 1 and st["total"] == 46)
    check("capture names the files", sorted(p.name for p in d.iterdir()) == ["L-piano-05.jpg", "L-piano-05.json"])
    side = json.loads((d / "L-piano-05.json").read_text())
    check("sidecar has the fields", side["resolution"] == [640, 360] and side["height_tag"] == "L" and
          side["camera"]["fourcc"] == "MJPG" and side["timestamp"][:2] == "20" and side["name"] == "L-piano-05", str(side))
    check("JPEG is the raw frame at full size", cv2.imread(str(d / "L-piano-05.jpg")).shape == (360, 640, 3))

    before = grey(d / "L-piano-05.jpg")
    s.retake()
    st = s.state()
    check("retake overwrites the last frame", grey(d / "L-piano-05.jpg") != before)
    check("retake keeps the position and the count", st["name"] == "L-piano-15" and st["captured"] == 1)
    check("retake leaves no second file", len(list(d.iterdir())) == 2)

    s.skip()
    st = s.state()
    check("skip moves on without a file", st["name"] == "L-piano-30" and st["captured"] == 1 and st["skipped"] == 1 and
          not s.has("L-piano-15"))
    s.capture()
    check("capture after skip names the right frame", s.has("L-piano-30") and s.state()["name"] == "L-sofa-05")

    s.back()
    st = s.state()
    check("back returns to the frame before", st["name"] == "L-piano-30" and st["already"] and st["last"] == "L-piano-30")
    s.back()
    st = s.state()
    check("back reaches the skipped frame", st["name"] == "L-piano-15" and not st["already"])
    s.capture()
    st = s.state()
    check("capturing it moves to the first frame still missing", st["name"] == "L-sofa-05" and st["skipped"] == 0)
    s.back()
    old = grey(d / "L-piano-30.jpg")
    s.capture()
    check("capture on a captured frame overwrites it", grey(d / "L-piano-30.jpg") != old and s.state()["captured"] == 3)
    for _ in range(10):
        s.back()
    check("back stops at the first frame", s.state()["index"] == 0)

    s2 = snap.Session(frames, d, FakeCamera())
    check("a resumed session starts on the first frame missing", s2.state()["name"] == "L-sofa-05")
    for _ in range(60):
        s2.skip()
    st = s2.state()
    check("the end of the list", st["name"] is None and st["index"] == 46 and len(st["missing"]) == 43)
    try:
        s2.capture()
        check("capture past the end refused", False)
    except snap.SnapError:
        check("capture past the end refused", True)
    s2.back()
    check("back from the end", s2.state()["name"] == "H-kitchen-room")
    s2.capture()
    side = json.loads((d / "H-kitchen-room.json").read_text())
    check("height tag H", side["height_tag"] == "H")
    check("first name in a new condition gets a CHANGE banner, others none",
          snap.Session(frames[24:26], root / "x", FakeCamera()).state()["change"] == "" and
          "evening" in _state_at(frames, 25, root)["change"] and "box" in _state_at(frames, 28, root)["change"] and
          _state_at(frames, 29, root)["change"] == "")


def test_short_walk(root):
    """The 14-frame list: a CHANGE banner at every height switch, and --resume carrying on in it."""
    frames = snap.load_frames()
    banners = [_state_at(frames, i, root)["change"] for i in range(len(frames))]
    switch = [i for i in range(1, len(frames)) if frames[i][0] != frames[i - 1][0]]
    check("CHANGE banner exactly where the height switches", [i for i, b in enumerate(banners) if b] == switch and
          switch == [3, 6, 7, 8, 9, 10, 12], str(switch))
    check("the banner names the new height", banners[3] == "CHANGE: car on the box" and
          banners[6] == "CHANGE: car on the floor", f"{banners[3]!r} {banners[6]!r}")
    d = root / "20261107-090200"
    s = snap.Session(frames, d, FakeCamera())
    for _ in range(3):
        s.capture()
    s.skip()
    s.capture()
    st = s.state()
    check("short walk: 4 captured, 1 skipped, on frame 6", st["captured"] == 4 and st["skipped"] == 1 and
          st["name"] == "H-coffeetable-15" and st["total"] == 14, str((st["captured"], st["skipped"], st["name"])))
    s2 = snap.Session(frames, d, FakeCamera())
    check("resumed on the short list: first frame missing", s2.state()["name"] == "H-livingroom-room")


def _state_at(frames, i, root):
    s = snap.Session(frames, root / "x", FakeCamera())
    s.i = i
    return s.state()


def test_capture_errors(root):
    for bad in ("../evil", "a/b", "", ".hidden"):
        try:
            snap.capture(FakeCamera(), root / "bad", bad)
            check(f"name {bad!r} refused", False)
        except snap.SnapError:
            check(f"name {bad!r} refused", True)
    check("height tag from the name", (snap.height_tag("L-x"), snap.height_tag("H-x"), snap.height_tag("test")) ==
          ("L", "H", None))
    real, snap.FRAME_TIMEOUT_S = snap.FRAME_TIMEOUT_S, 0.05
    s = snap.Session(["L-a-05", "L-b-05"], root / "dead", DeadCamera())
    try:
        s.capture()
        check("a dead camera raises", False)
    except snap.SnapError:
        check("a dead camera raises and the list stays put", s.state()["index"] == 0 and not s.has("L-a-05"))
    finally:
        snap.FRAME_TIMEOUT_S = real


def test_archive(root):
    d = root / "20261107-090100"
    try:
        snap.write_archive(d)
        check("no archive with no frames", False)
    except snap.SnapError:
        check("no archive with no frames", True)
    snap.capture(FakeCamera(), d, "L-piano-05")
    a = snap.write_archive(d)
    with tarfile.open(a) as t:
        names = sorted(t.getnames())
    check("archive sits beside the folder and holds it", a == root / "20261107-090100.tar.gz" and
          names == ["20261107-090100", "20261107-090100/L-piano-05.jpg", "20261107-090100/L-piano-05.json"], str(names))
    cmd = snap.scp_command(a)
    check("scp command", cmd.startswith("scp ") and f".local:{a} ." in cmd, cmd)
    check("newest session ignores the archive and other folders", snap.newest_session(root) == d)


def test_busy_message():
    dev = __file__                              # any path that exists
    m = snap.unavailable_message(dev, [(123, "python3 pi/robotd.py --tag demo --camera camera")])
    check("robotd holds it: says demo_down, names the pid", "demo_down.sh" in m and "pid 123" in m, m.splitlines()[-1])
    m = snap.unavailable_message(dev, [(55, "python3 pi/tools/record.py")])
    check("something else holds it: says what to stop", "kill 55" in m and "demo_down" not in m)
    check("no camera: says so", "not found" in snap.unavailable_message("/dev/nope", []))

    class NoOpen:
        def __init__(self, *a):
            raise RuntimeError("cannot open camera")
    real, snap.Camera = snap.Camera, NoOpen
    try:
        snap.open_snap_camera(dev)
        check("open failure becomes CameraUnavailable", False)
    except snap.CameraUnavailable as e:
        check("open failure becomes CameraUnavailable", "busy" in str(e))
    finally:
        snap.Camera = real
    code = snap.main(["--snaps-dir", "/nonexistent-snaps", "--finish"])
    check("--finish with no session: a message, exit 1", code == 1)


def test_main_list(root):
    """--list, the default list and --resume through main(), with the camera and the server replaced."""
    got = {}

    def fake_serve(session, port):
        got.update(frames=session.frames, dir=session.dir, list_file=session.list_file)
        session.capture()

    real = snap.open_snap_camera, snap.serve
    snap.open_snap_camera, snap.serve = FakeCamera, fake_serve
    try:
        snaps = root / "snaps"
        code = snap.main(["--snaps-dir", str(snaps), "--serve"])
        check("--serve with no --list uses the 14-frame list", code == 0 and got["frames"] == MIN_LIST and
              got["list_file"] == snap.FRAMES_FILE)
        first = got["dir"]
        code = snap.main(["--snaps-dir", str(snaps), "--serve", "--resume"])
        check("--resume carries on in the same folder", code == 0 and got["dir"] == first and
              sorted(p.name for p in first.glob("*.jpg")) == ["L-livingroom-room.jpg", "L-piano-15.jpg"])
        code = snap.main(["--snaps-dir", str(snaps), "--serve", "--resume", "--list", "docs/snap_frames_example.txt"])
        check("--list with a repo-relative path picks that list, --resume with it",
              code == 0 and len(got["frames"]) == 14 and got["dir"] == first and (first / "L-coffeetable-15.jpg").exists())
        own = root / "mine.txt"
        own.write_text("L-piano-15\n\nH-island-15\n")
        code = snap.main(["--snaps-dir", str(snaps), "--serve", "--resume", "--list", str(own)])
        check("--list with any file, --resume skips what is there", code == 0 and got["frames"] == ["L-piano-15",
              "H-island-15"] and (first / "H-island-15.jpg").exists())
        check("--list with a missing file: exit 1", snap.main(["--snaps-dir", str(snaps), "--serve", "--list",
                                                               str(root / "none.txt")]) == 1)
        own.write_text("\n")
        check("--list with an empty file: exit 1", snap.main(["--snaps-dir", str(snaps), "--serve", "--list",
                                                              str(own)]) == 1)
        try:
            snap.main(["--snaps-dir", str(snaps), "--list", str(own), "L-x-15"])
            check("--list without --serve refused", False)
        except SystemExit as e:
            check("--list without --serve refused", e.code == 2)
    finally:
        snap.open_snap_camera, snap.serve = real


def http(url, data=None):
    req = urllib.request.Request(url, data=None if data is None else json.dumps(data).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST" if data is not None else "GET")
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_http(root):
    s = snap.Session(snap.load_frames(FULL_LIST), root / "web", FakeCamera())
    srv = snap.make_server(s, 0, "127.0.0.1")
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    u = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        code, body = http(u + "/")
        page = body.decode()
        check("page served with the four buttons and Finish", code == 200 and
              all(f'id="{b}"' in page for b in ("capture", "retake", "skip", "back", "finish")))
        check("page text has no em dash", "—" not in page)
        code, body = http(u + "/action/capture", {"expect": 0})
        st = json.loads(body)["state"]
        check("POST capture", code == 200 and st["name"] == "L-piano-15" and st["last"] == "L-piano-05")
        code, body = http(u + "/action/capture", {"expect": 0})
        r = json.loads(body)
        check("a repeat tap on the old frame is refused", code == 409 and r["state"]["captured"] == 1 and r["error"])
        code, body = http(u + "/frame/L-piano-05.jpg")
        check("the image is served", code == 200 and body[:2] == b"\xff\xd8")
        check("a path outside the list gets 404", http(u + "/frame/..%2f..%2fetc%2fpasswd.jpg")[0] == 404 and
              http(u + "/frame/L-sofa-05.jpg")[0] == 404)
        check("an unknown action gets 404", http(u + "/action/drive", {})[0] == 404)
        code, body = http(u + "/action/finish", {"expect": 1})
        st = json.loads(body)["state"]
        check("POST finish gives the scp command", code == 200 and st["scp"].startswith("scp ") and
              Path(st["archive"]).exists())
        code, body = http(u + "/action/retake", {"expect": 1})
        check("a new capture clears the old archive line", json.loads(body)["state"]["scp"] is None)
    finally:
        srv.shutdown()
        srv.server_close()


def test_no_motion():
    src = Path(snap.__file__).read_text()
    mods = set()
    for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.Import):
            mods |= {a.name for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            mods.add(node.module)
    banned = {m for m in mods if m.split(".")[0] == "serial" or m in ("robot.bridge", "robot.protocol", "socket_client")}
    check("snap.py imports nothing that reaches the ESP32", not banned, str(sorted(mods)))
    check("robot.bridge and pyserial are not loaded at all", not {"robot.bridge", "robot.protocol", "serial"} & set(sys.modules))
    check("no serial port, no control socket in the source", "ttyAMA" not in src and "robotd.sock" not in src)


def main():
    test_frame_list()
    with tempfile.TemporaryDirectory() as t:
        root = Path(t)
        test_walk(root)
        test_capture_errors(root)
        test_short_walk(root)
        test_main_list(root)
    with tempfile.TemporaryDirectory() as t:
        test_archive(Path(t))
    test_busy_message()
    with tempfile.TemporaryDirectory() as t:
        test_http(Path(t))
    test_no_motion()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
