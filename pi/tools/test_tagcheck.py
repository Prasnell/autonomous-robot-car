#!/usr/bin/env python3
"""Tests for pi/tools/tagcheck.py with a fake camera and a fake detector, no hardware. Run:
~/venvs/robot/bin/python pi/tools/test_tagcheck.py   (about 10 s)

  list       16 positions, grouped by tag (10, 11, 12, 13), each with a setup line and its pass mark
  rules      pass/fail per kind at and around the marks: head decode and distance, side decode, head-300 a bonus only
  reader     frames at the vision-loop rate through the detector; the nearest sighting when an id shows twice; the
             live view (ids, distance, bearing, decode share over the window, camera stalled)
  walk       Log, Skip, Back through a session with a scripted detector; results.csv and readings.csv; Finish summary
             and the re-tape hint for a tag that fails at 2.0 m
  http       the page, /state with the live view, a stale tap refused, unknown actions 404, Finish's table
  detector   tagcheck uses robotd's own TagDetector: a rendered tag 10 at 2.0 m reads 2000 mm within 2%
  busy       the camera held by robotd: snap.py's message naming tagcheck.py, exit 1
  no motion  nothing in tagcheck.py (or what it imports) can reach the ESP32
"""

import ast
import csv
import json
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tagcheck  # noqa: E402

failures = []
CRIT = tagcheck.load_criteria()


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


class T:
    """Stands in for robot.tags.Tag: the fields tagcheck reads."""

    def __init__(self, i, d, b=0.0, h=0.0, z=280.0):
        self.id, self.distance_mm, self.bearing_deg, self.heading_deg, self.height_mm = i, d, b, h, z


class FakeCamera:
    def __init__(self):
        self.n = 0
        self.info = {"device": "fake"}

    def get(self):
        self.n += 1
        return np.zeros((360, 640, 3), np.uint8), self.n, self.n * 33


class DeadCamera(FakeCamera):
    def get(self):
        return None, 0, None


class Script:
    """A detector that sees `tag` at `dist` on `share` of frames (evenly spread), and tag 99 far off always."""

    def __init__(self, tag=10, dist=1000.0, share=1.0):
        self.tag, self.dist, self.share, self.k = tag, dist, share, 0

    def detect(self, frame):
        self.k += 1
        out = [T(99, 4000.0, -20.0)]
        if int(self.k * self.share) != int((self.k - 1) * self.share):
            out.insert(0, T(self.tag, self.dist, 3.0))
        return out


def frames(tag, dist, k, n):
    """n frames, tag seen at dist on the first k."""
    return [(i * 0.1, {tag: tagcheck.reading(T(tag, dist))} if i < k else {}) for i in range(n)]


def test_list():
    es = tagcheck.make_entries()
    want = [f"t{t}-{p}" for t in (10, 11, 12, 13) for p in ("head-100", "head-200", "head-300", "side45-200")]
    check("16 positions, grouped by tag, in the asked order", [e.name for e in es] == want, str([e.name for e in es]))
    check("nominals 1.0, 2.0, 3.0 and 2.0 m", [e.nominal_mm for e in es[:4]] == [1000, 2000, 3000, 2000])
    s = [e.setup for e in es]
    check("every position has a one-line setup naming its tag", all(x and "\n" not in x and f"Tag {e.tag}" in x
                                                                    for x, e in zip(s, es)), s[0])
    check("head-on: front tyres 35 mm short of the lens distance", "front tyres on 965 mm" in s[0]
          and "front tyres on 1965 mm" in s[1] and "front tyres on 2965 mm" in s[2], s[0])
    check("side45: the 1414 mm side mark and front tyres on 1965 mm", "1414 mm out, 1414 mm along" in s[3]
          and "1965 mm" in s[3] and "45 degrees" in s[3], s[3])
    ws0 = tagcheck.wheels.active()
    tagcheck.wheels.set_active("B")
    b = tagcheck.lens_behind_front_mm()
    tagcheck.wheels.set_active("C")
    c = tagcheck.lens_behind_front_mm()
    tagcheck.wheels.set_active(ws0)
    check("lens behind the front tyres from the car's numbers, per wheel set (B 205 - 170 = 35, C 212 - 170 = 42)",
          (b, c) == (35, 42), f"{b} {c}")
    check("no em dash in setup lines or the page", not any("\u2014" in x for x in s) and "\u2014" not in tagcheck.PAGE)


def test_rules():
    es = {e.position: e for e in tagcheck.make_entries() if e.tag == 11}
    ev = tagcheck.evaluate

    def res(pos, dist, k, n=50):
        return ev(es[pos], frames(11, dist, k, n), CRIT)

    check("head-100: 45 of 50 (90%) at 1049 mm passes", res("head-100", 1049, 45)["result"] == "PASS")
    check("head-100: 44 of 50 (88%) fails on decode", res("head-100", 1000, 44)["result"] == "FAIL")
    check("head-100: 1051 mm (5.1% long) fails on distance", res("head-100", 1051, 50)["result"] == "FAIL")
    check("head-200: 1901 mm (4.95% short) passes, 1899 fails", res("head-200", 1901, 50)["result"] == "PASS"
          and res("head-200", 1899, 50)["result"] == "FAIL")
    check("head-200: never decoded fails, no distance", res("head-200", 2000, 0)["result"] == "FAIL"
          and res("head-200", 2000, 0)["dist_median_mm"] is None)
    check("side45-200: 40 of 50 (80%) passes at any distance, 39 fails",
          res("side45-200", 2500, 40)["result"] == "PASS" and res("side45-200", 2000, 39)["result"] == "FAIL")
    far_hi, far_lo = res("head-300", 3000, 25), res("head-300", 3000, 24)
    check("head-300: 50% is a BONUS, 48% NO BONUS, never FAIL",
          far_hi["result"] == "BONUS" and far_lo["result"] == "NO BONUS")
    r = res("head-200", 2100, 50)
    check("row: decode %, median distance, error %, pass mark", r["decode_pct"] == 100.0 and r["dist_median_mm"] == 2100
          and r["dist_err_pct"] == 5.0 and "5%" in r["pass_mark"] and r["tag"] == 11, str(r))
    check("only another tag in view does not count", ev(es["head-100"], frames(12, 1000, 50, 50), CRIT)["decoded"] == 0)
    check("re-tape hint only for a FAIL at 2.0 m", tagcheck.retape_hint(res("head-200", 2000, 10)) and
          tagcheck.retape_hint(res("side45-200", 2000, 10)) and not tagcheck.retape_hint(res("head-100", 1000, 10))
          and not tagcheck.retape_hint(res("head-200", 2000, 50)))


def test_reader():
    now = [100.0]
    rd = tagcheck.Reader(FakeCamera(), Script(12, 1500.0, 0.5), clock=lambda: now[0])
    for _ in range(30):
        now[0] += 0.1
        rd.step()
    lv = rd.live(3.0)
    ids = {t["id"]: t for t in lv["tags"]}
    check("live: both ids, the target at 50% and 1500 mm, the other at 100%", set(ids) == {12, 99}
          and ids[12]["decode_pct"] == 50 and ids[12]["dist_mm"] == 1500 and ids[99]["decode_pct"] == 100
          and ids[12]["bearing_deg"] == 3.0 and lv["frames"] == 30 and lv["camera"] == "ok", str(lv))
    check("live: unknown id 99 is flagged", ids[99]["known"] is False and ids[12]["known"] is True)
    rd2 = tagcheck.Reader(FakeCamera(), Script(), clock=lambda: now[0])
    rd2.add(now[0], [T(10, 2000.0), T(10, 1200.0)])
    check("an id twice in a frame keeps the nearest", rd2.window(0, 1e9)[0][1][10]["distance_mm"] == 1200.0)
    now[0] += 10
    check("live: no frames for a while says the camera stopped", "no camera frames" in rd.live(3.0)["camera"])
    cam = FakeCamera()
    rd3 = tagcheck.Reader(cam, Script())
    check("the same camera frame is processed once", rd3.step() and not (setattr(cam, "n", cam.n - 1) or rd3.step()))
    check("a dead camera gives no frames", not tagcheck.Reader(DeadCamera(), Script()).step())
    rd4 = tagcheck.Reader(FakeCamera(), Script(), period_s=0.1).start()
    time.sleep(1.05)
    rd4.stop()
    n = len(rd4.window(0, 1e12))
    check("the thread runs at the vision loop's rate (about 10 per second)", 9 <= n <= 12, str(n))
    check("the default rate is robotd's (robot/tagloop.py PERIOD_S)", tagcheck.Reader(None, None).period_s == 0.1)


def session(root, det, log_s=0.3):
    crit = dict(CRIT, log_s=log_s)
    rd = tagcheck.Reader(FakeCamera(), det, period_s=0.01).start()
    return tagcheck.Session(tagcheck.make_entries(), root / "tc", rd, crit), rd


def test_walk(root):
    det = Script(10, 1020.0, 1.0)
    s, rd = session(root, det)
    try:
        st = s.state()
        check("start: position 1 is t10-head-100, nothing logged, no folder yet",
              st["name"] == "t10-head-100" and st["logged"] == 0 and not s.dir.exists())
        try:
            s.finish()
            check("Finish with nothing logged is refused", False)
        except tagcheck.TagCheckError:
            check("Finish with nothing logged is refused", True)
        t0 = time.monotonic()
        row = s.log(0)
        took = time.monotonic() - t0
        check("Log records log_s of frames and moves on", row["entry"] == "t10-head-100" and row["result"] == "PASS"
              and s.i == 1 and 0.3 <= took < 0.8 and row["frames"] >= 15, f"{row['frames']} frames in {took:.2f} s")
        try:
            s.log(0)
            check("a Log for a position the list has left is refused", False)
        except tagcheck.TagCheckError as e:
            check("a Log for a position the list has left is refused", "moved on" in str(e) and s.i == 1)
        det.dist, det.share = 2000.0, 0.5             # head-200 at 50%: a 2.0 m fail
        row = s.log(1)
        st = s.state()
        check("head-200 at 50%: FAIL with the re-tape hint", row["result"] == "FAIL" and "re-tape" in st["hint"]
              and st["name"] == "t10-head-300", st["hint"])
        s.back(2)
        check("Back returns to t10-head-200, marked as already logged", s.state()["name"] == "t10-head-200"
              and s.state()["already"]["result"] == "FAIL")
        det.share = 1.0
        row = s.log(1)
        check("Log again overwrites it: now PASS", row["result"] == "PASS" and s.results["t10-head-200"]["result"] ==
              "PASS")
        s.skip(2)
        det.dist, det.share = 2000.0, 0.85
        row = s.log(3)
        check("side45-200 at 85% passes; the next position changes tag",
              row["result"] == "PASS" and s.state()["change"].startswith("CHANGE: move the tape to tag 11"),
              s.state()["change"])
        for _ in range(12):
            s.skip(s.i)
        check("Skip stops at the end of the list", s.state()["name"] is None and s.i == 16)
        s.finish()
        st = s.state()
        rows = list(csv.DictReader(open(s.dir / "results.csv")))
        check("results.csv: 16 rows in list order, logged ones with numbers, the rest 'not logged'",
              [r["entry"] for r in rows] == [e.name for e in s.entries] and rows[0]["result"] == "PASS"
              and rows[2]["result"] == "not logged" and rows[0]["dist_median_mm"] == "1020"
              and rows[0]["decode_pct"] == "100.0" and set(tagcheck.FIELDS) == set(rows[0]), str(rows[0]))
        reads = list(csv.DictReader(open(s.dir / "readings.csv")))
        check("readings.csv: every frame of every log, both logs of t10-head-200 kept",
              {r["entry"] for r in reads} == {"t10-head-100", "t10-head-200", "t10-side45-200"}
              and len({r["logged_at"] + r["t_s"] for r in reads if r["entry"] == "t10-head-200"}) >= 20
              and any(r["tag"] == "99" for r in reads))
        check("Finish: a summary for all 16 and an overall line naming the missing ones",
              st["finished"] and len(st["summary"]) == 16 and st["overall"].startswith("INCOMPLETE")
              and "Bonus at 3.0 m: 0 of 4" in st["overall"], st["overall"])
        txt = tagcheck.summary_text(s.entries, s.results)
        check("terminal summary has every position", all(e.name in txt for e in s.entries))
        res = {e.name: {"result": "PASS"} for e in s.entries}
        res["t12-head-300"] = {"result": "BONUS"}
        res["t13-head-300"] = {"result": "NO BONUS"}
        check("overall PASS when every graded position passes, NO BONUS is not a fail",
              tagcheck.overall(s.entries, res).startswith("PASS: all 12") and "1 of 4" in tagcheck.overall(s.entries, res))
        res["t13-side45-200"] = {"result": "FAIL"}
        check("overall FAIL names the failed position", "FAIL: 1 of 12 graded positions (t13-side45-200)"
              in tagcheck.overall(s.entries, res))
    finally:
        rd.stop()
    s2, rd2 = session(root / "dead", Script(), 0.2)
    rd2.stop()
    try:
        s2.reader = tagcheck.Reader(DeadCamera(), Script())
        try:
            s2.log(0)
            check("a Log with no camera frames logs nothing and says so", False)
        except tagcheck.TagCheckError as e:
            check("a Log with no camera frames logs nothing and says so", "no camera frames" in str(e)
                  and s2.i == 0 and not s2.results and s2.logging is None)
    finally:
        pass


def http(url, data=None, timeout=10):
    req = urllib.request.Request(url, data=None if data is None else json.dumps(data).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST" if data is not None else "GET")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


def test_http(root):
    s, rd = session(root, Script(10, 990.0, 1.0), log_s=0.5)
    srv = tagcheck.make_server(s, 0, "127.0.0.1")
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    u = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        code, body = http(u + "/")
        page = body.decode()
        check("page served with Log, Back, Skip, Finish and the live table", code == 200 and
              all(f'id="{b}"' in page for b in ("log", "back", "skip", "finish", "livebody")))
        time.sleep(0.2)
        code, body = http(u + "/state")
        st = json.loads(body)["state"]
        check("/state carries the live view and the position", code == 200 and st["name"] == "t10-head-100"
              and any(t["id"] == 10 and t["dist_mm"] == 990 for t in st["live"]["tags"]), str(st["live"])[:200])
        out = {}
        th = threading.Thread(target=lambda: out.update(r=http(u + "/action/log", {"expect": 0})))
        th.start()
        time.sleep(0.2)
        mid = json.loads(http(u + "/state")[1])["state"]
        code2, body2 = http(u + "/action/skip", {"expect": 0})
        check("while logging: /state answers with time left, other actions refused",
              mid["logging"] == "t10-head-100" and 0 < mid["logging_left_s"] <= 0.5 and code2 == 409
              and "still logging" in json.loads(body2)["error"], str(mid["logging_left_s"]))
        th.join()
        code, body = out["r"]
        st = json.loads(body)["state"]
        check("POST log", code == 200 and st["last"]["result"] == "PASS" and st["name"] == "t10-head-200")
        code, body = http(u + "/action/log", {"expect": 0})
        check("a repeat tap on the old position is refused", code == 409 and json.loads(body)["state"]["logged"] == 1)
        check("an unknown action gets 404", http(u + "/action/drive", {})[0] == 404)
        check("results.csv downloadable", http(u + "/results.csv")[0] == 200)
        code, body = http(u + "/action/finish", {"expect": 1})
        st = json.loads(body)["state"]
        check("POST finish gives the table", code == 200 and st["finished"] and st["summary"][0]["result"] == "PASS"
              and st["summary"][1]["result"] == "not logged" and st["folder"].endswith("tc"))
    finally:
        srv.shutdown()
        srv.server_close()
        rd.stop()


def test_busy():
    import snap
    dev = __file__
    m = snap.unavailable_message(dev, [(123, "python3 pi/robotd.py --tag demo --camera camera")], "tagcheck.py")
    check("busy camera: snap.py's message, naming tagcheck.py", "demo_down.sh" in m and "pid 123" in m
          and "tagcheck.py stopped nothing" in m, m.splitlines()[-1])
    seen = {}

    def busy(**kw):
        seen.update(kw)
        raise snap.CameraUnavailable(snap.unavailable_message(dev, [], kw.get("tool", "?")))
    real = tagcheck.open_snap_camera
    tagcheck.open_snap_camera = busy
    try:
        code = tagcheck.main(["--serve", "--tagchecks-dir", "/nonexistent-tagchecks"])
    finally:
        tagcheck.open_snap_camera = real
    check("busy camera: exit 1, nothing made, opened as tagcheck.py", code == 1 and seen.get("tool") == "tagcheck.py"
          and not Path("/nonexistent-tagchecks").exists())
    try:
        tagcheck.main([])
        check("no --serve: usage error", False)
    except SystemExit as e:
        check("no --serve: usage error", e.code == 2)


def test_detector():
    """tagcheck's numbers are robotd's: the same TagDetector class, on a rendered frame."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from test_vision import R_FACING, render_tag

    from robot.lens import Lens
    from robot.tagloop import CameraTagSource
    lens = Lens()
    t = np.array([0.0, lens.height_mm - 280.0, 2000.0])
    img = render_tag(lens, 10, 162.6, R_FACING, t, np.full((360, 640, 3), 128, np.uint8))

    class Still(FakeCamera):
        def get(self):
            self.n += 1
            return img, self.n, 0

    rd = tagcheck.Reader(Still(), tagcheck.TagDetector())
    rd.step()
    got = rd.window(0, 1e12)[0][1]
    d = got.get(10, {}).get("distance_mm")
    check("a rendered tag 10, 2.0 m head-on, 280 mm up: 2000 mm within 2%", d is not None and abs(d - 2000) <= 40,
          f"{d}")
    src = Path(sys.modules["robot.tagloop"].__file__).read_text()
    check("robotd's camera source builds the same detector (robot.tags.TagDetector())",
          "from robot.tags import TagDetector" in src and "self.detector = TagDetector()" in src
          and tagcheck.TagDetector.__module__ == "robot.tags" and CameraTagSource)


def test_no_motion():
    src = Path(tagcheck.__file__).read_text()
    mods = set()
    for node in ast.walk(ast.parse(src)):
        if isinstance(node, ast.Import):
            mods |= {a.name for a in node.names}
        elif isinstance(node, ast.ImportFrom):
            mods.add(node.module)
    banned = {m for m in mods if m.split(".")[0] == "serial" or m in ("robot.bridge", "robot.protocol", "robot.control",
                                                                      "socket_client")}
    check("tagcheck.py imports nothing that reaches the ESP32", not banned, str(sorted(mods)))
    check("robot.bridge, robot.control and pyserial are not loaded at all (tagcheck and everything it imports)",
          not {"robot.bridge", "robot.protocol", "robot.control", "serial"} & set(sys.modules))
    check("no serial port, no control socket in the source", "ttyAMA" not in src and "robotd.sock" not in src
          and "/dev/tty" not in src)
    check("the port is 8091 (8080 voice adapter, 8090 snap.py)", tagcheck.HTTP_PORT == 8091)


def main():
    test_list()
    test_rules()
    test_reader()
    with tempfile.TemporaryDirectory() as t:
        test_walk(Path(t))
    with tempfile.TemporaryDirectory() as t:
        test_http(Path(t))
    test_busy()
    test_no_motion()                # before test_detector: it imports robot.tagloop's camera source module only
    test_detector()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
