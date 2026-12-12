#!/usr/bin/env python3
"""Stage 5 diagnosis fixes (2026-11-13): the camera stall watch, map_session.py report on an anchor pass, and the
Check drive replay (pi/tools/replay_check_drive.py). No hardware: a fake capture, the fake ESP32, recorded data when
it is on this Pi. The pose filter's own fixes are in pi/test_posefilter.py (--only stage5), the live-anchor switch
and the guard through robotd in pi/test_anchor_tags.py.

camera     robot/camera.py Camera on a fake capture: frames counted; the capture stops giving frames: stall() says
           so after STALL_MS; request_reopen(): the reader thread releases it and opens a new one (opener called again),
           frames come back and the stall clears. An open that fails is kept as the error and tried again
robotd     the same capture under robotd (a tag source on it, the fake ESP32): camera_stall, camera_reopen and
           camera_recovered in robotd.log; status vision.stalled 1 during the stall, 0 after; camera_frame says
           stalled; the frames go on after the reopen
report     map_session.py print_report on an anchor pass's report (sd_mm, no spread_mm: the 2026-11-13 KeyError) and
           on a Full map's (spread_mm): both print
replay     odometry(): a car pivoting at 60 deg/s, STs every 100 ms, a POSE SET between two of them that wrote a stale
           heading: the rebuilt turn matches the real one within 1 deg. On this Pi's recorded run (skipped when absent):
           the old replay reproduces the drive (over 90 deg against tag 10 at the end), the fixed one is within 300 mm
           and 15 deg at the loop closure and within 5 deg against tag 10 at the end of the visit

Run: ~/venvs/robot/bin/python pi/test_stage5_fixes.py [--only camera|robotd|report|replay]   (about 30 s)
"""

import argparse
import contextlib
import io
import math
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "sim"))
sys.path.insert(0, str(HERE / "tools"))

import numpy as np  # noqa: E402

from robot import camera  # noqa: E402

failures = []
RUN = Path.home() / "runs" / "20261113-090300-demo"
SESSION = Path.home() / "maps" / "20261113-090500"


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class Clock:
    def __init__(self):
        self.t0 = time.monotonic()

    def ms(self):
        return int((time.monotonic() - self.t0) * 1000)


class FakeCap:
    """A capture at about 30 fps until frozen; frozen, read() waits 50 ms and gives no frame (a select timeout)."""

    def __init__(self):
        self.frozen = False
        self.released = False

    def read(self):
        if self.frozen or self.released:
            time.sleep(0.05)
            return False, None
        time.sleep(0.033)
        return True, np.zeros((36, 64, 3), np.uint8)

    def release(self):
        self.released = True


class Opener:
    def __init__(self, fail_next=0):
        self.caps, self.fail_next = [], fail_next

    def __call__(self, device):
        if self.fail_next:
            self.fail_next -= 1
            raise RuntimeError(f"cannot open camera {device}")
        c = FakeCap()
        self.caps.append(c)
        return c, {"device": device, "fourcc": "MJPG", "width": 64, "height": 36, "fps": 30}


def wait(pred, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.05)
    return pred()


def test_camera():
    op = Opener()
    cam = camera.Camera(Clock(), "fake0", opener=op)
    try:
        time.sleep(0.5)
        st = cam.stall()
        check("camera: frames come in, no stall", st["frames"] >= 5 and not st["stalled"], str(st))
        op.caps[0].frozen = True
        time.sleep(0.1)                     # the read in flight
        n0 = cam.stall()["frames"]
        time.sleep(camera.STALL_MS / 1000 + 0.4)
        st = cam.stall()
        check("camera: the capture stops: stalled after STALL_MS, no new frame", st["stalled"] and st["frames"] == n0,
              str(st))
        op.fail_next = 1
        cam.request_reopen()
        ok = wait(lambda: cam.reopens >= 1, 3)
        check("camera: a reopen whose open fails keeps the error and stays stalled",
              ok and cam.reopen_error is not None and cam.stall()["stalled"], f"{cam.reopen_error} {cam.stall()}")
        cam.request_reopen()
        ok = wait(lambda: cam.reopens >= 2 and cam.stall()["frames"] > n0 + 3, 4)
        st = cam.stall()
        check("camera: reopened on the reader thread (the old capture released, a new one opened): frames again, "
              "no stall, the error cleared", ok and op.caps[0].released and len(op.caps) == 2 and not st["stalled"]
              and st["error"] is None, str(st))
    finally:
        cam.close()


class StallTagSource:
    """robotd's camera source (tagloop.CameraTagSource) on a fake capture, no detector: no tags."""

    def __init__(self, clock, opener):
        self.camera = camera.Camera(clock, "fake0", opener=opener)
        self.info = self.camera.info
        self.last_n = 0
        self.frame = None

    def read(self):
        frame, n, t = self.camera.get()
        if frame is None or n == self.last_n:
            return None
        self.last_n, self.frame = n, frame
        return t, [], {"tags": 0.1}

    def snapshot(self):
        frame, n, t = self.camera.get()
        return None if frame is None else (t, frame.copy())

    def stall(self):
        return self.camera.stall()

    def request_reopen(self):
        self.camera.request_reopen()

    def close(self):
        self.camera.close()


def test_robotd():
    from test_go_to_tag import Rig
    op = Opener()
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (1500.0, 0.0, 180.0), source=lambda clock: StallTagSource(clock, op))
        try:
            time.sleep(1.5)
            v = rig.call("status")["result"]["vision"]
            check("robotd: frames counted, not stalled", v["frames"] > 5 and v["stalled"] == 0, str(v))
            op.caps[0].frozen = True
            ok = wait(lambda: "camera_stall" in rig.log("robotd.log"), camera.STALL_MS / 1000 + 3)
            v = rig.call("status")["result"]["vision"]
            fr = rig.call("camera_frame", width=320, quality=60)
            check("robotd: the frames stop: camera_stall in robotd.log, status vision.stalled 1, camera_frame says "
                  "stalled", ok and v["stalled"] == 1 and fr.get("ok") and fr["result"]["stalled"] is True,
                  f"{v} {fr.get('result', {}).get('stalled')}")
            ok = wait(lambda: "camera_recovered" in rig.log("robotd.log"), 6)
            rlog = rig.log("robotd.log")
            v = rig.call("status")["result"]["vision"]
            check("robotd: it asks for a reopen (camera_reopen), the frames come back (camera_recovered), "
                  "status not stalled", ok and "camera_reopen" in rlog and v["stalled"] == 0 and v["reopens"] >= 1,
                  str(v))
        finally:
            rig.close()


def test_report():
    import map_session
    ap = {"places": 0, "trail_mm": 7907, "max_gap_ms": 820, "written": [11], "image": None,
          "loop_closure": {"reported": False, "why": "an anchor pass"},
          "anchors": {"11": {"x_mm": 1029, "y_mm": -4844, "heading_deg": 89.2, "sd_mm": 25.1, "sd_heading_deg": 1.03,
                             "n": 1464, "n_heading": 152, "ok": True, "why": "within the limits", "role": "anchor"}}}
    full = {"places": 3, "trail_mm": 20000, "max_gap_ms": 200, "written": [], "image": "map.png",
            "loop_closure": {"reported": True, "dist_mm": 704, "dx_mm": 700, "dy_mm": 70, "dh_deg": 7.1,
                             "loop_mm": 30000, "loop_s": 200, "n": 10},
            "anchors": {"12": {"x_mm": 1, "y_mm": 2, "heading_deg": 88, "spread_mm": 350.0,
                               "heading_spread_deg": 2.1, "n": 40, "n_heading": 12, "nearest_mm": 900, "dropped": 1,
                               "ok": False, "why": "position spread 350 mm, over 200", "role": "anchor"}}}
    for name, rep, want in (("an anchor pass (sd_mm, the 2026-11-13 KeyError)", ap, "1-sigma 25.1 mm"),
                            ("a Full map (spread_mm)", full, "spread 350.0 mm")):
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                map_session.print_report(rep)
            check(f"report: {name} prints", want in out.getvalue(), out.getvalue().splitlines()[1])
        except Exception as e:      # noqa: BLE001
            check(f"report: {name} prints", False, repr(e))


def test_replay():
    import replay_check_drive as R
    # a car pivoting at 60 deg/s: STs every 100 ms (sampled ST_LAG before robotd reads them), a POSE SET at 1240 ms
    # that wrote the heading of the 1100 ms ST (a stale one)
    rate, sts, sets = 60.0, [], []
    h_esp = 0.0
    for k in range(30):
        t_recv = 100 * k + R.ST_LAG
        sample = 100 * k
        sts.append({"t": t_recv, "x": 0.0, "y": 0.0, "h": round(h_esp), "hg": round(h_esp, 1), "gz": rate,
                    "vl": -200.0, "vr": 200.0, "el": 0, "er": 0, "hs": "gyro", "cmd": 1, "tpm": 2.062})
        h_next = h_esp + rate * 0.1
        if k == 12:                         # a set between this sample (1200) and the next (1300): lands at 1250
            set_h = sts[11]["hg"]           # the 1100 ms ST's heading
            land = 1240 + R.SET_LAND
            h_next = set_h + rate * (1300 - land) / 1000
            sets.append((1240, 0.0, 0.0, float(set_h)))
        h_esp = R.wrap(h_next)
    run = {"sts": sts, "sets": sets, "tpm": 2.062}
    odo = R.odometry(run)
    turn = sum(dh for _, _, _, dh, _ in odo)
    want = rate * (sts[-1]["t"] - sts[0]["t"]) / 1000
    check("replay odometry: a stale POSE SET in a pivot: the rebuilt turn is the real one (within 1 deg), the set's "
          "jump taken out", abs(turn - want) < 1.0, f"rebuilt {turn:.1f} deg, real {want:.1f} deg")
    if not (RUN / "bridge.log").exists() or not (SESSION / "session.json").exists():
        print(f"[skip] replay recorded: {RUN} or {SESSION} not on this Pi")
        return
    from robot import mapping
    run = R.read_run(RUN)
    sess = mapping.load_session(SESSION)
    t_end = sess["info"]["t_end"]
    old = R.simulate(run, policy="old", old_mod=R.load_old_filter(), t_end=t_end)
    ev_old = R.evaluate(R.replayed_session(sess, old), 10)
    fixed = R.simulate(run, policy="fixed", t_end=t_end)
    ev_fixed = R.evaluate(R.replayed_session(sess, fixed), 10)
    h_old = ev_old["heading_vs_home"][-1][1]
    check("replay recorded: the old replay reproduces the drive (over 90 deg against tag 10 at the end; robotd had "
          "114)", h_old > 90, f"{ev_old['heading_vs_home']}")
    lc = ev_fixed["loop_closure"]
    check("replay recorded: fixed, the loop closure within 300 mm and 15 deg (recorded: 2503 mm, 109 deg) and "
          "within 5 deg against tag 10 by the end of the visit",
          lc["reported"] and lc["dist_mm"] <= 300 and abs(lc["dh_deg"]) <= 15
          and abs(ev_fixed["heading_vs_home"][-1][1]) <= 5,
          f"{lc.get('dist_mm')} mm, {lc.get('dh_deg')} deg; per visit {ev_fixed['heading_vs_home']}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=("camera", "robotd", "report", "replay"))
    a = ap.parse_args(argv)
    for name, fn in (("camera", test_camera), ("robotd", test_robotd), ("report", test_report),
                     ("replay", test_replay)):
        if a.only in (None, name):
            fn()
    print()
    print("ALL OK" if not failures else f"{len(failures)} WRONG: " + "; ".join(failures))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
