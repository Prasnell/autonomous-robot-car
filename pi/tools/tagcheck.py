#!/usr/bin/env python3
"""Anchor tag check: how well the driving camera reads tags 10 to 13 on their walls, from a phone page.

docs/anchor_tags_test_sheet.md. The car is placed by hand on tape marks with the motors off. This tool opens the
camera only: it never opens the serial port or robotd's control socket and imports nothing that can reach the ESP32,
so it cannot send a motion command. The camera is opened the way snap.py opens it (robot.camera, robotd's settings,
the same busy message), and the tags are read by robot.tags.TagDetector, the detector and distance math robotd's
vision loop uses, at the vision loop's rate (robot/tagloop.py PERIOD_S). So the numbers are the ones the car will use.

Distance: robot/tags.py distance_mm, the horizontal distance from the camera lens to the tag centre (the tag's height
taken out). Head-on, that is the tape from the wall under the tag to the lens; the lens is lens_behind_front_mm() behind
the front of the front tyres. Bearing: left positive.

Usage:
  python3 pi/tools/tagcheck.py --serve                  # phone page on port 8091, a new folder in ~/tagchecks
  python3 pi/tools/tagcheck.py --serve --wheels A       # the height column for wheel set A (default B, on the car)

The page: a live view (each tag id seen, distance, bearing, decode rate over the last live_window_s), then the
16 positions (tags 10, 11, 12, 13: head-100, head-200, head-300, side45-200) with Log (log_s of readings, then the
next position), Skip and Back, and Finish with a pass/fail table. Pass marks: pi/config/exit_criteria.yaml block
tagcheck. head-300 is a bonus, never a fail.

Output: ~/tagchecks/<YYYYMMDD-HHMMSS>/results.csv (one row per position, rewritten after each Log) and readings.csv
(every processed frame of every Log). Ctrl+C or kill also writes them and prints the summary.
"""

import argparse
import csv
import io
import json
import math
import os
import signal
import socket
import statistics
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from snap import CameraUnavailable, lan_ip, open_snap_camera  # noqa: E402  (also sets OPENCV_LOG_LEVEL)
from robot import wheels  # noqa: E402
from robot.tagloop import PERIOD_S  # noqa: E402
from robot.tags import TagDetector  # noqa: E402

CRITERIA = Path(__file__).resolve().parents[1] / "config" / "exit_criteria.yaml"
TAGCHECKS_DIR = Path.home() / "tagchecks"
HTTP_PORT = 8091                # 8080 is the voice adapter, 8090 snap.py


def lens_behind_front_mm():
    """Front of the front tyres to the lens on the --wheels set: 35 on set B, 42 on set C (robot/wheels.py)."""
    return wheels.camera_to_front_mm()
KEEP_S = 30.0                   # frames kept in memory for the live view and the log
FRAME_STALE_S = 3.0             # no processed frame for this long: the page says the camera stopped

TAGS = {10: "living room wall opposite the piano, next to the end table (home)",
        11: "living room front wall, facing the hallway",
        12: "family area wall beside the couch, facing the hallway",
        13: "kitchen island face toward the dining table"}
KINDS = (("head-100", 1000, "head"), ("head-200", 2000, "head"), ("head-300", 3000, "far"),
         ("side45-200", 2000, "side"))
SIDE_LEG_MM = round(2000 / math.sqrt(2))       # 1414: the side mark, out along the tape and then along the wall
FIELDS = ["entry", "tag", "position", "nominal_mm", "frames", "decoded", "decode_pct", "dist_median_mm",
          "dist_err_pct", "dist_sd_mm", "bearing_median_deg", "heading_median_deg", "height_median_mm",
          "pass_mark", "result", "logged_at"]


class TagCheckError(Exception):
    """Something the person at the phone or terminal can act on."""


def load_criteria(path=CRITERIA):
    return yaml.safe_load(Path(path).read_text())["tagcheck"]


# --- the position list ---

@dataclass(frozen=True)
class Entry:
    name: str           # t10-head-100
    tag: int
    position: str       # head-100
    nominal_mm: int     # camera lens to the tag centre, horizontal
    kind: str           # head, far (head-300, the bonus) or side

    @property
    def setup(self):
        return setup_line(self)


def make_entries(tags=TAGS):
    return [Entry(f"t{t}-{p}", t, p, d, k) for t in tags for p, d, k in KINDS]


def setup_line(e):
    """Where the car goes, in one line."""
    lens = f"lens {e.nominal_mm / 1000:.1f} m from the tag"
    front = round(e.nominal_mm - lens_behind_front_mm())
    if e.kind == "side":
        return (f"Tag {e.tag}, 45 degrees off, {lens}: swing the tape from the wall under the tag through the side mark "
                f"({SIDE_LEG_MM} mm out, {SIDE_LEG_MM} mm along the wall, either side); car on it, pointed at the "
                f"tag, front tyres on {front} mm.")
    return (f"Tag {e.tag}, head-on, {lens}: car on the tape, pointed straight at the tag, front tyres on "
            f"{front} mm.")


def pass_mark(e, crit):
    if e.kind == "head":
        return (f"decode {crit['head_decode_min']:.0%}+ and distance within "
                f"{crit['head_dist_tol_frac']:.0%} of {e.nominal_mm} mm")
    if e.kind == "side":
        return f"decode {crit['side_decode_min']:.0%}+"
    return f"bonus: decode {crit['far_decode_min']:.0%}+ (never a fail)"


# --- readings ---

def reading(tag):
    """What is kept of one robot.tags.Tag."""
    return {"distance_mm": float(tag.distance_mm), "bearing_deg": float(tag.bearing_deg),
            "heading_deg": float(tag.heading_deg),
            "height_mm": None if tag.height_mm is None else float(tag.height_mm)}


def summarize(frames, tag_id):
    """frames: [(t, {id: reading})]. The tag's share of frames and the medians of what it read."""
    got = [r[tag_id] for _, r in frames if tag_id in r]
    n, k = len(frames), len(got)

    def med(key):
        vals = [g[key] for g in got if g[key] is not None]
        return statistics.median(vals) if vals else None
    dist = [g["distance_mm"] for g in got]
    return {"frames": n, "decoded": k, "frac": k / n if n else 0.0, "dist_median_mm": med("distance_mm"),
            "dist_sd_mm": statistics.pstdev(dist) if len(dist) > 1 else None, "bearing_median_deg": med("bearing_deg"),
            "heading_median_deg": med("heading_deg"), "height_median_mm": med("height_mm")}


def grade(e, s, crit):
    """PASS or FAIL; head-300: BONUS or NO BONUS."""
    if e.kind == "far":
        return "BONUS" if s["frac"] >= crit["far_decode_min"] else "NO BONUS"
    if e.kind == "side":
        return "PASS" if s["frac"] >= crit["side_decode_min"] else "FAIL"
    d = s["dist_median_mm"]
    ok = (s["frac"] >= crit["head_decode_min"] and d is not None
          and abs(d - e.nominal_mm) <= crit["head_dist_tol_frac"] * e.nominal_mm)
    return "PASS" if ok else "FAIL"


def evaluate(e, frames, crit):
    """One results.csv row for entry e from the frames of its log."""
    s = summarize(frames, e.tag)
    d = s["dist_median_mm"]

    def r(v, nd=0):
        return None if v is None else round(v, nd) if nd else round(v)
    return {"entry": e.name, "tag": e.tag, "position": e.position, "nominal_mm": e.nominal_mm, "frames": s["frames"],
            "decoded": s["decoded"], "decode_pct": round(100 * s["frac"], 1), "dist_median_mm": r(d),
            "dist_err_pct": None if d is None else round(100 * (d - e.nominal_mm) / e.nominal_mm, 1),
            "dist_sd_mm": r(s["dist_sd_mm"]), "bearing_median_deg": r(s["bearing_median_deg"], 1),
            "heading_median_deg": r(s["heading_median_deg"], 1), "height_median_mm": r(s["height_median_mm"]),
            "pass_mark": pass_mark(e, crit), "result": grade(e, s, crit),
            "logged_at": datetime.now().astimezone().isoformat(timespec="seconds")}


def retape_hint(row):
    """The test sheet's rule for a tag that fails at 2.0 m."""
    if row and row["result"] == "FAIL" and row["nominal_mm"] == 2000:
        return (f"Tag {row['tag']} failed at 2.0 m: re-tape it to face the driving line more directly, then Back "
                "to this position and Log it again.")
    return ""


class Reader:
    """The camera read at robotd's vision-loop rate through robot.tags.TagDetector, in a thread. Keeps (t, {id:
    reading}) for every processed frame, the nearest sighting when an id shows twice.

    camera: anything with get() -> (frame, n, t); detector: anything with detect(frame) -> [robot.tags.Tag]."""

    def __init__(self, camera, detector, period_s=PERIOD_S, keep_s=KEEP_S, clock=time.monotonic):
        self.camera, self.detector, self.period_s, self.keep_s, self.clock = camera, detector, period_s, keep_s, clock
        self.frames = deque()
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()
        self.last_n = None
        self.error = None
        self.th = None

    def add(self, t, tags):
        r = {}
        for tag in tags:
            if tag.id not in r or tag.distance_mm < r[tag.id]["distance_mm"]:
                r[tag.id] = reading(tag)
        with self.lock:
            self.frames.append((t, r))
            while self.frames and self.frames[0][0] < t - self.keep_s:
                self.frames.popleft()

    def step(self):
        """Process the newest frame if it is new; True if one was processed."""
        frame, n, _ = self.camera.get()
        if frame is None or n == self.last_n:
            return False
        self.last_n = n
        self.add(self.clock(), self.detector.detect(frame))
        return True

    def run(self):
        while not self.stop_ev.is_set():
            t0 = time.monotonic()
            try:
                done = self.step()
                self.error = None
            except Exception as e:                  # noqa: BLE001  (shown on the page; the thread keeps going)
                self.error, done = f"{type(e).__name__}: {e}", False
            wait = self.period_s - (time.monotonic() - t0) if done else 0.005
            if wait > 0:
                self.stop_ev.wait(wait)

    def start(self):
        self.th = threading.Thread(target=self.run, daemon=True, name="tagcheck-reader")
        self.th.start()
        return self

    def stop(self):
        self.stop_ev.set()
        if self.th:
            self.th.join(timeout=2)

    def window(self, t0, t1):
        with self.lock:
            return [f for f in self.frames if t0 <= f[0] < t1]

    def newest_t(self):
        with self.lock:
            return self.frames[-1][0] if self.frames else None

    def live(self, window_s):
        """What the live view shows: frames in the last window_s and, per tag id seen, its medians and share."""
        now = self.clock()
        frames = self.window(now - window_s, now + 1)
        ids = sorted({i for _, r in frames for i in r})
        tags = []
        for i in ids:
            s = summarize(frames, i)
            tags.append({"id": i, "dist_mm": round(s["dist_median_mm"]), "bearing_deg": round(s["bearing_median_deg"], 1),
                         "height_mm": None if s["height_median_mm"] is None else round(s["height_median_mm"]),
                         "decode_pct": round(100 * s["frac"]), "known": i in TAGS})
        newest = self.newest_t()
        stale = newest is None or now - newest > FRAME_STALE_S
        return {"frames": len(frames), "fps": round(len(frames) / window_s, 1), "tags": tags,
                "camera": self.error or ("no camera frames: is it still plugged in?" if stale else "ok")}


# --- the session ---

def _write_atomic(path, text):
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text)
    os.replace(tmp, path)


def summary_text(entries, results):
    """The table printed at Finish, and the overall line."""
    lines = [f"{'position':<16} {'decode':>7} {'distance':>16}  result"]
    for e in entries:
        r = results.get(e.name)
        if r is None:
            lines.append(f"{e.name:<16} {'':>7} {'':>16}  not logged")
            continue
        dist = "none" if r["dist_median_mm"] is None else f"{r['dist_median_mm']} ({r['dist_err_pct']:+.1f}%)"
        lines.append(f"{e.name:<16} {r['decode_pct']:>6.1f}% {dist:>16}  {r['result']}")
    lines.append(overall(entries, results))
    return "\n".join(lines)


def overall(entries, results):
    graded = [e for e in entries if e.kind != "far"]
    fails = [e.name for e in graded if e.name in results and results[e.name]["result"] == "FAIL"]
    missing = [e.name for e in graded if e.name not in results]
    bonus = sum(1 for e in entries if e.kind == "far" and results.get(e.name, {}).get("result") == "BONUS")
    far = sum(1 for e in entries if e.kind == "far")
    if fails:
        head = f"FAIL: {len(fails)} of {len(graded)} graded positions ({', '.join(fails)})"
    elif missing:
        head = f"INCOMPLETE: {len(missing)} graded positions not logged ({', '.join(missing)})"
    else:
        head = f"PASS: all {len(graded)} graded positions"
    return f"{head}. Bonus at 3.0 m: {bonus} of {far}."


class Session:
    """The walk through the positions. Every action is safe from several threads; a Log waits log_s without
    holding the lock, so the live view keeps updating."""

    def __init__(self, entries, out_dir, reader, crit, clock=time.monotonic, sleep=time.sleep):
        self.entries, self.dir, self.reader, self.crit = list(entries), Path(out_dir), reader, crit
        self.clock, self.sleep = clock, sleep
        self.log_s = float(crit["log_s"])
        self.results = {}
        self.i = 0
        self.last = None                        # the entry logged last
        self.logging = None                     # (entry name, start time) while a Log runs
        self.finished = False
        self.lock = threading.RLock()

    def _check(self, expect):
        if self.logging:
            raise TagCheckError(f"still logging {self.logging[0]}: wait for it to finish")
        if expect is not None and expect != self.i:
            raise TagCheckError("The list had moved on. Check the position name, then tap again.")

    def log(self, expect=None):
        with self.lock:
            self._check(expect)
            if self.i >= len(self.entries):
                raise TagCheckError("the list is finished: Back to redo a position, or Finish")
            e = self.entries[self.i]
            t0 = self.clock()
            self.logging = (e.name, t0)
        try:
            while self.clock() < t0 + self.log_s:
                self.sleep(0.05)
            frames = self.reader.window(t0, t0 + self.log_s)
            if not frames:
                raise TagCheckError(f"no camera frames in the {self.log_s:g} s: is the camera still plugged in? "
                                    "Nothing was logged.")
            with self.lock:
                row = evaluate(e, frames, self.crit)
                self.results[e.name] = row
                self.last, self.finished = e.name, False
                self._write(e, frames, t0)
                self.i = min(self.i + 1, len(self.entries))
                return row
        finally:
            with self.lock:
                self.logging = None

    def skip(self, expect=None):
        with self.lock:
            self._check(expect)
            self.i = min(self.i + 1, len(self.entries))

    def back(self, expect=None):
        with self.lock:
            self._check(expect)
            self.i = max(self.i - 1, 0)

    def finish(self, expect=None):
        with self.lock:
            if self.logging:
                raise TagCheckError(f"still logging {self.logging[0]}: wait for it to finish")
            if not self.results:
                raise TagCheckError("nothing logged yet")
            self._write_results()
            self.finished = True
            print(f"\n{summary_text(self.entries, self.results)}\nResults: {self.dir / 'results.csv'}\n", flush=True)

    def _write_results(self):
        self.dir.mkdir(parents=True, exist_ok=True)
        buf = io.StringIO()
        w = csv.DictWriter(buf, FIELDS, lineterminator="\n")
        w.writeheader()
        for e in self.entries:
            w.writerow(self.results.get(e.name) or {"entry": e.name, "tag": e.tag, "position": e.position,
                                                    "nominal_mm": e.nominal_mm, "pass_mark": pass_mark(e, self.crit),
                                                    "result": "not logged"})
        _write_atomic(self.dir / "results.csv", buf.getvalue())

    def _write(self, e, frames, t0):
        """results.csv rewritten; this log's frames appended to readings.csv (a frame with no tag is one row)."""
        self._write_results()
        path = self.dir / "readings.csv"
        new = not path.exists()
        stamp = datetime.now().astimezone().isoformat(timespec="seconds")
        with open(path, "a", newline="") as f:
            w = csv.writer(f, lineterminator="\n")
            if new:
                w.writerow(["entry", "logged_at", "t_s", "tag", "distance_mm", "bearing_deg", "heading_deg",
                            "height_mm"])
            for t, r in frames:
                rows = [(i, r[i]) for i in sorted(r)] or [(None, None)]
                for i, g in rows:
                    w.writerow([e.name, stamp, f"{t - t0:.3f}", "" if i is None else i] +
                               (["", "", "", ""] if g is None else
                                [f"{g['distance_mm']:.0f}", f"{g['bearing_deg']:.1f}", f"{g['heading_deg']:.1f}",
                                 "" if g["height_mm"] is None else f"{g['height_mm']:.0f}"]))

    def state(self):
        with self.lock:
            n = len(self.entries)
            e = self.entries[self.i] if self.i < n else None
            prev = self.entries[self.i - 1] if 0 < self.i <= n else None
            change = (f"CHANGE: move the tape to tag {e.tag} ({TAGS.get(e.tag, '')})"
                      if e and prev and prev.tag != e.tag else "")
            last = self.results.get(self.last) if self.last else None
            here = self.results.get(e.name) if e else None
            left = None
            if self.logging:
                left = max(0.0, self.logging[1] + self.log_s - self.clock())
            return {"index": self.i, "total": n, "name": e.name if e else None,
                    "tag": e.tag if e else None, "place": TAGS.get(e.tag, "") if e else "",
                    "setup": e.setup if e else "", "pass_mark": pass_mark(e, self.crit) if e else "",
                    "change": change, "already": here, "logged": len(self.results),
                    "skipped": sum(1 for x in self.entries[:self.i] if x.name not in self.results),
                    "last": last, "hint": retape_hint(last),
                    "logging": self.logging[0] if self.logging else None,
                    "logging_left_s": None if left is None else round(left, 1), "log_s": self.log_s,
                    "live": self.reader.live(float(self.crit["live_window_s"])),
                    "live_window_s": float(self.crit["live_window_s"]),
                    "finished": self.finished, "folder": str(self.dir),
                    "summary": [self.results.get(x.name) or {"entry": x.name, "result": "not logged"}
                                for x in self.entries] if self.finished else None,
                    "overall": overall(self.entries, self.results) if self.finished else None,
                    "hints": [h for h in (retape_hint(self.results.get(x.name)) for x in self.entries) if h]
                    if self.finished else None}


# --- the phone page ---

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Tag check</title>
<style>
:root { color-scheme: dark; }
* { box-sizing: border-box; }
body { margin: 0 auto; max-width: 560px; padding: 12px 16px 32px; background: #15181c; color: #eef1f4;
       font: 17px/1.35 system-ui, sans-serif; }
#progress { display: flex; justify-content: space-between; color: #a9b3bd; }
#bar { height: 8px; background: #2c323a; border-radius: 4px; margin: 6px 0 14px; overflow: hidden; }
#fill { height: 100%; width: 0; background: #4fb477; }
#name { font-size: 34px; font-weight: 700; line-height: 1.15; overflow-wrap: anywhere; }
#place { color: #a9b3bd; }
#setup { color: #c6ced6; margin: 6px 0 4px; }
#mark { color: #a9b3bd; font-size: 15px; margin-bottom: 12px; }
.note { padding: 8px 12px; border-radius: 8px; margin: 0 0 10px; font-weight: 600; }
#change, #hint { background: #f2c14e; color: #15181c; }
#already { background: #2c323a; }
#error, #camera { background: #b3362f; color: #fff; }
#live { background: #1f242a; border-radius: 10px; padding: 8px 12px; margin-bottom: 12px; }
#live h2, #sum h2 { font-size: 15px; color: #a9b3bd; margin: 0 0 4px; font-weight: 600; }
table { width: 100%; border-collapse: collapse; font-variant-numeric: tabular-nums; }
td, th { padding: 3px 4px; text-align: right; }
th { color: #a9b3bd; font-weight: 600; font-size: 14px; }
td:first-child, th:first-child { text-align: left; }
.big td { font-size: 22px; font-weight: 600; }
.target { color: #7fd69d; }
button { width: 100%; min-height: 68px; border: 0; border-radius: 12px; font: 600 20px system-ui, sans-serif;
         color: #eef1f4; background: #39424c; touch-action: manipulation; }
button:disabled { opacity: .4; }
#log { min-height: 104px; font-size: 30px; background: #2f8f57; margin-bottom: 10px; }
#row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 14px; }
#lastres { margin: 0 0 14px; color: #c6ced6; }
#finish { background: #2a5d8f; }
#sum { margin-top: 14px; }
#sum td { font-size: 14px; }
.PASS, .BONUS { color: #7fd69d; font-weight: 700; }
.FAIL { color: #ff7b72; font-weight: 700; }
#overall { font-weight: 700; margin: 8px 0; }
#folder { color: #a9b3bd; font-family: ui-monospace, monospace; font-size: 13px; overflow-wrap: anywhere; user-select: all; }
[hidden] { display: none !important; }
</style></head><body>
<div id="progress"><b id="count"></b><span id="pos"></span></div>
<div id="bar"><div id="fill"></div></div>
<div class="note" id="camera" hidden></div>
<div id="live"><h2 id="livehead">Live</h2>
<table><thead><tr><th>tag</th><th>distance</th><th>bearing</th><th>height</th><th>decode</th></tr></thead>
<tbody id="livebody"></tbody></table></div>
<div id="name"></div>
<div id="place"></div>
<div id="setup"></div>
<div id="mark"></div>
<div class="note" id="change" hidden></div>
<div class="note" id="already" hidden></div>
<div class="note" id="error" hidden></div>
<button id="log">Log</button>
<div id="row"><button id="back">Back</button><button id="skip">Skip</button></div>
<div id="lastres" hidden></div>
<div class="note" id="hint" hidden></div>
<button id="finish">Finish</button>
<div id="sum" hidden><h2>Summary</h2><div id="overall"></div>
<table><thead><tr><th>position</th><th>decode</th><th>distance</th><th>result</th></tr></thead><tbody id="sumbody"></tbody></table>
<div class="note" id="hints" hidden></div>
<div id="folder"></div></div>
<script>
const $ = id => document.getElementById(id);
let s = null, busy = false;

function show(el, text) { el.textContent = text || ""; el.hidden = !text; }
function cell(tr, text, cls) { const td = document.createElement("td"); td.textContent = text; if (cls) td.className = cls; tr.appendChild(td); }
function signed(v) { return (v > 0 ? "+" : "") + v.toFixed(1); }
function rowText(r) {
  if (!r || r.result === "not logged") return "";
  const d = r.dist_median_mm === null ? "no distance" : r.dist_median_mm + " mm (" + signed(r.dist_err_pct) + "%)";
  return r.entry + ": decode " + r.decode_pct + "%, " + d + ", " + r.result;
}

function renderLive() {
  const L = s.live, body = $("livebody");
  $("livehead").textContent = "Live, last " + s.live_window_s + " s: " + L.frames + " frames (" + L.fps + "/s)";
  show($("camera"), L.camera === "ok" ? "" : "Camera: " + L.camera);
  body.textContent = "";
  if (!L.tags.length) { const tr = document.createElement("tr"); cell(tr, "no tag in view"); body.appendChild(tr); }
  L.tags.forEach(t => {
    const tr = document.createElement("tr");
    tr.className = "big" + (t.id === s.tag ? " target" : "");
    cell(tr, String(t.id));
    cell(tr, t.dist_mm + " mm");
    cell(tr, signed(t.bearing_deg) + "\\u00b0");
    cell(tr, t.height_mm === null ? "" : t.height_mm + "");
    cell(tr, t.decode_pct + "%");
    body.appendChild(tr);
  });
}

function render() {
  const end = s.name === null;
  $("count").textContent = s.logged + " / " + s.total + " logged";
  $("pos").textContent = (end ? "end of list" : "position " + (s.index + 1)) + (s.skipped ? ", " + s.skipped + " skipped" : "");
  $("fill").style.width = (100 * s.logged / s.total) + "%";
  renderLive();
  $("name").textContent = end ? "End of list" : s.name;
  $("place").textContent = end ? "" : "Tag " + s.tag + ": " + s.place;
  $("setup").textContent = end ? "Tap Finish for the table, or Back to redo a position." : s.setup;
  $("mark").textContent = end ? "" : "Pass mark: " + s.pass_mark;
  show($("change"), s.change);
  show($("already"), s.already ? "Already logged (" + rowText(s.already) + "). Log again overwrites it." : "");
  const logging = s.logging !== null;
  $("log").disabled = busy || end || logging;
  $("log").textContent = logging ? "Logging... " + Math.ceil(s.logging_left_s) + " s, keep still" : "Log " + s.log_s + " s";
  $("back").disabled = busy || logging || s.index === 0;
  $("skip").disabled = busy || logging || end;
  $("finish").disabled = busy || logging || s.logged === 0;
  show($("lastres"), s.last ? "Last: " + rowText(s.last) : "");
  show($("hint"), s.hint);
  $("sum").hidden = !s.finished;
  if (s.finished) {
    $("overall").textContent = s.overall;
    const body = $("sumbody");
    body.textContent = "";
    s.summary.forEach(r => {
      const tr = document.createElement("tr");
      cell(tr, r.entry);
      cell(tr, r.result === "not logged" ? "" : r.decode_pct + "%");
      cell(tr, r.result === "not logged" || r.dist_median_mm === null ? "" : r.dist_median_mm + " (" + signed(r.dist_err_pct) + "%)");
      cell(tr, r.result, r.result.replace(" ", ""));
      body.appendChild(tr);
    });
    show($("hints"), s.hints.join("\\n"));
    $("folder").textContent = s.folder + "/results.csv";
  }
}

async function call(path, options, ms) {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), ms || 5000);
  try {
    const r = await fetch(path, {...options, signal: ctl.signal});
    const body = await r.json();
    s = body.state;
    if (options) show($("error"), body.error);
    return true;
  } catch (e) {
    show($("error"), "No answer from the Pi. Check the Wi-Fi, then look at the position name before tapping again.");
    return false;
  } finally {
    clearTimeout(timer);
  }
}

async function act(name) {
  if (busy || !s) return;
  busy = true;
  render();
  await call("/action/" + name, {method: "POST", headers: {"Content-Type": "application/json"},
                                 body: JSON.stringify({expect: s.index})}, 1000 * (s.log_s + 10));
  busy = false;
  render();
}

async function poll() {
  if (!document.hidden && await call("/state") && s) render();
  setTimeout(poll, 500);
}

["log", "back", "skip", "finish"].forEach(a => $(a).addEventListener("click", () => act(a)));
poll();
</script></body></html>
"""

ACTIONS = ("log", "skip", "back", "finish")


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
        self._send(code, json.dumps({"state": self.session.state(), "error": error}).encode(), "application/json")

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/":
            return self._send(200, PAGE.encode(), "text/html; charset=utf-8")
        if path == "/state":
            return self._json(200)
        if path == "/results.csv" and (self.session.dir / "results.csv").exists():
            return self._send(200, (self.session.dir / "results.csv").read_bytes(), "text/csv; charset=utf-8")
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        action = self.path.removeprefix("/action/")
        if action not in ACTIONS:
            return self._send(404, b"not found", "text/plain")
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
        except ValueError:
            return self._json(400, "bad request")
        try:
            # expect: a second tap, or a page left open on an old position, must not log the wrong one
            getattr(self.session, action)(body.get("expect"))
        except TagCheckError as e:
            return self._json(409, str(e))
        self._json(200)


def make_server(session, port=HTTP_PORT, host="0.0.0.0"):
    handler = type("TagCheckHandler", (Handler,), {"session": session})
    return ThreadingHTTPServer((host, port), handler)


def urls(port):
    out = [f"http://{socket.gethostname()}.local:{port}"]
    ip = lan_ip()
    if ip:
        out.append(f"http://{ip}:{port}")
    return out


def serve(session, port):
    try:
        server = make_server(session, port)
    except OSError as e:
        raise TagCheckError(f"port {port} is not free ({e.strerror}): stop what uses it, or use --http-port") from None
    signal.signal(signal.SIGTERM, signal.default_int_handler)   # kill stops it like Ctrl+C: results still written
    print("SETUP: motors off, Pi on the power bank, daylight, car placed by hand. docs/anchor_tags_test_sheet.md")
    print(f"Distance is camera lens to tag centre, horizontal; the lens is {lens_behind_front_mm():.0f} mm behind the "
          "front tyres.")
    print(f"Output folder: {session.dir}  ({len(session.entries)} positions)")
    print("Open on the phone (same Wi-Fi):")
    for u in urls(port):
        print(f"  {u}")
    print("Ctrl+C here to stop. That also writes results.csv and prints the summary.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        try:
            session.finish()
        except TagCheckError as e:
            print(f"No results: {e}")


def new_session_dir(root=TAGCHECKS_DIR):
    """The folder's path only: made by the first Log, so a session with nothing logged leaves nothing behind."""
    return Path(root) / datetime.now().strftime("%Y%m%d-%H%M%S")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--serve", action="store_true", help="start the phone page (the only mode)")
    ap.add_argument("--http-port", type=int, default=HTTP_PORT)
    ap.add_argument("--wheels", choices=wheels.SETS, default="B",
                    help="the wheel set on the car, for the tag height column only (default B; distance does not "
                         "depend on it)")
    ap.add_argument("--tagchecks-dir", default=str(TAGCHECKS_DIR), help=argparse.SUPPRESS)
    args = ap.parse_args(argv)
    if not args.serve:
        ap.error("give --serve")
    try:
        crit = load_criteria()
        wheels.set_active(args.wheels)
        out_dir = new_session_dir(args.tagchecks_dir)
        camera = open_snap_camera(tool="tagcheck.py")
        reader = Reader(camera, TagDetector()).start()
        try:
            serve(Session(make_entries(), out_dir, reader, crit), args.http_port)
        finally:
            reader.stop()
            camera.close()
    except (TagCheckError, CameraUnavailable) as e:
        print(e, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
