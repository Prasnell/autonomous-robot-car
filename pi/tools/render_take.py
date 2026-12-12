#!/usr/bin/env python3
"""Turn a run folder into a car-eye MP4 for video editing. Reads files only: no car, no serial port, no YOLO.

Input: a run folder with frames/ (robotd --film runs, record.py runs). Per frame:
  picture    annotated/<t_pi>.jpg when that frame has one, else frames/<t_pi>.jpg with the YOLO boxes and tag outlines
             drawn from detections.jsonl by the same code that draws annotated frames (robot/vision.py annotate).
             detections.jsonl keeps no tag corners, so the outline is worked out from the logged distance, bearing,
             heading and height (tag_corners).
  heatmap    the nearest RX GRID in bridge.log, bottom right, raw mm, 0 to 1.5 m: red near, dark indigo at 1.5 m and beyond,
             grey for 0 (no target). All 8 rows; the line marks off row 7, which sees the floor (the firmware drops it).
  strip      the nearest ST (vl, vr) and TOF (c) in bridge.log, t_pi, and the latest behaviour event in controller.log.
  captions   the spoken lines in voice.log.
A sensor reading older than the MAX_AGE settings shows as "--": a stale number is worse than none.

Output: <run>/renders/<name>.mp4, 1280x720, plus <name>.srt beside it (cue times are video times; each cue's second
line is the t_pi the line starts). --out puts them elsewhere.

Timing. --from and --to are t_pi seconds, the clock of every log, so a take's t_start and t_end cut it; the tool lists
each take's values. The video runs at the recording's mean frame rate (10 fps; about 5.6 with YOLO, whose frames are
unevenly spaced) and each video frame shows the newest camera frame at that moment, so video time stays true to the
Pi clock. The exception: a pause in the frames over GAP_MS (the time between takes) is cut, and printed.

The sync point. voice.log's t_pi for a say line is written after aplay returns: it is the END of the line, 1 to 2.5 s
after the start. So a spoken line here starts at that t_pi minus the wav's length, good to about 0.2 s (the logged
file time plus synth_ms and aplay's start-up bracket it). Every time this tool prints or writes is that start, and it
prints the logged t_pi beside it.

Run:
  python3 pi/tools/render_take.py ~/runs/20261102-090100-s08rec
  python3 pi/tools/render_take.py 20261103-090000-demo --from 631.5 --to 654.3
  options: --no-heatmap, --no-text (no strip, no captions; text baked into annotated frames stays), --out file.mp4
"""

import argparse
import bisect
import json
import os
import re
import shutil
import subprocess
import sys
import wave
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import protocol  # noqa: E402

OUT_W, OUT_H = 1280, 720
GAP_MS = 2000                   # a pause in the frames longer than this is cut from the video
GRID_MAX_AGE_MS = 1000          # 5 Hz in a take, about 3 Hz in follow_path
TOF_MAX_AGE_MS = 500            # 10 Hz
ST_MAX_AGE_MS = 1500            # 10 Hz, but about 1 Hz at times in a take (robotd asks for it only when it needs it)
EVENT_HOLD_MS = 3000            # a behaviour event stays in the strip this long
HEAT_MAX_MM = 1500              # the far end of the heatmap's colours
CELL_PX = 26                    # one heatmap zone
PANEL_W = 8 * CELL_PX + 16
PANEL_H = 8 * CELL_PX + 44
NO_TARGET_BGR = (70, 70, 70)
STRIP_ALPHA = 0.55              # how dark the strip is: the picture shows through (a docked ball sits under it)
STRIP_ALPHA_BAKED = 0.9         # on annotated frames: hides the ToF line vision.annotate wrote at the same spot
FONT = cv2.FONT_HERSHEY_SIMPLEX
# The behaviour events the strip shows and the keys it keeps; the rest of controller.log is the 10 Hz control loop.
SHOW_EVENTS = {"start": ("label", "target", "direction"), "turn": ("pivot", "why"), "found": ("turned", "brg"),
               "back": ("mm",), "near": (), "tier0_recover": (), "measured": ("gap", "brg"),
               "object": ("label", "dist"), "handoff": ("gap",), "end": ("why", "gap")}


# ---------------- reading a run ----------------
def resolve_run(arg):
    d = Path(arg).expanduser()
    return d if d.is_dir() else Path.home() / "runs" / arg


def load_frames(run):
    """[(t_pi, path)] by time. The file name is the frame's t_pi in both robotd and record.py runs."""
    d = run / "frames"
    if not d.is_dir():
        return []
    return sorted((int(p.stem), p) for p in d.glob("*.jpg") if p.stem.isdigit())


def load_detections(run):
    """{t_pi: record} for the saved frames. Keyed by t_pi: robotd writes `frame` as 00068303.jpg, record.py as
    frames/00068303.jpg, and records with frame null are frames nobody saved."""
    out = {}
    path = run / "detections.jsonl"
    if path.exists():
        for line in path.read_text().splitlines():
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if rec.get("frame"):
                out[rec["t_pi"]] = rec
    return out


class Series:
    """Values by t_pi, looked up by the nearest time."""

    def __init__(self):
        self.t, self.v = [], []

    def add(self, t, v):
        self.t.append(t)
        self.v.append(v)

    def nearest(self, t, max_age_ms):
        if not self.t:
            return None
        i = bisect.bisect_left(self.t, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.t)), key=lambda j: abs(self.t[j] - t))
        return self.v[best] if abs(self.t[best] - t) <= max_age_ms else None

    def any_between(self, a, b):
        return bisect.bisect_left(self.t, a) < bisect.bisect_right(self.t, b)


def load_bridge(run):
    """(ST, TOF, GRID) Series from bridge.log's RX lines."""
    st, tof, grid = Series(), Series(), Series()
    path = run / "bridge.log"
    if not path.exists():
        return st, tof, grid
    for line in path.read_text(errors="replace").splitlines():
        parts = line.split(" ", 2)
        if len(parts) < 3 or parts[1] != "RX" or not parts[0].isdigit():
            continue
        m = protocol.parse_rx(parts[2])
        if m is None:
            continue
        t = int(parts[0])
        if m["type"] == "ST" and "vl" in m:
            st.add(t, (m["vl"], m["vr"]))
        elif m["type"] == "TOF":
            tof.add(t, m["c"])
        elif m["type"] == "GRID":
            grid.add(t, m["grid"])
    return st, tof, grid


def wav_ms(path):
    try:
        with wave.open(str(path)) as w:
            return int(round(w.getnframes() * 1000 / w.getframerate()))
    except (OSError, EOFError, wave.Error):
        return None


SAY = re.compile(r'^(\d+) say event=(\S+) text=(?:"(.*)"|(\S+)) file=(\S+) synth_ms=(\d+) played=(\d)')


def load_speech(run):
    """Every line said, by time: {"start", "end", "logged", "text", "played"}. start is what was heard first: see the
    header. Dropped phrases were never heard and are left out."""
    out = []
    path = run / "voice.log"
    if not path.exists():
        return out
    for line in path.read_text(errors="replace").splitlines():
        m = SAY.match(line)
        if not m:
            continue
        end, name, synth = int(m.group(1)), m.group(5), int(m.group(6))
        dur = wav_ms(run / "voice" / name)
        if dur is not None:
            start = end - dur
        else:                                   # no wav: the clip's file time is when synthesis began
            start = int(name[:8]) + synth if name[:8].isdigit() else end
        out.append({"start": start, "end": end, "logged": end, "text": m.group(3) or m.group(4),
                    "played": m.group(7) == "1"})
    return sorted(out, key=lambda s: s["start"])


def event_text(line):
    """(t_pi, text) for a controller.log line the strip shows, else None."""
    p = line.split()
    if len(p) < 3 or not p[0].isdigit():
        return None
    kv = dict(x.split("=", 1) for x in p[2:] if "=" in x)
    ev = kv.get("event")
    if ev == "evt":                             # a motion's end: only the unusual ones
        if kv.get("kind", "DONE") == "DONE":
            return None
        return int(p[0]), f"{p[1]} {kv.get('kind')} {kv.get('why', '')}".strip()
    if ev not in SHOW_EVENTS or (ev == "handoff" and "gap" not in kv):
        return None
    keep = " ".join(f"{k} {kv[k].replace('_', ' ')}" for k in SHOW_EVENTS[ev] if k in kv)
    return int(p[0]), f"{p[1]} {ev.replace('_', ' ')} {keep}".strip()


def load_events(run):
    """([t_pi], [text]) by time."""
    path = run / "controller.log"
    rows = []
    if path.exists():
        rows = [e for e in map(event_text, path.read_text(errors="replace").splitlines()) if e]
    rows.sort(key=lambda e: e[0])
    return [e[0] for e in rows], [e[1] for e in rows]


def load_takes(run):
    path = run / "takes.jsonl"
    if not path.exists():
        return []
    return [json.loads(x) for x in path.read_text().splitlines() if x.strip()]


# ---------------- the timeline ----------------
def frame_rate(ts, gap_ms=GAP_MS):
    """The recording's mean frame rate, frames per second, leaving out the pauses that get cut."""
    steps = [b - a for a, b in zip(ts, ts[1:]) if b - a <= gap_ms]
    return round(1000 * len(steps) / sum(steps), 2) if steps and sum(steps) else 10.0


def timeline(ts, fps, gap_ms=GAP_MS):
    """(ticks, segments). ticks: one (t_pi, index into ts) per video frame, the index being the newest frame at that
    moment. segments: one (t0, t1, video_s) per stretch of frames between cut pauses, video_s where it starts."""
    runs, first = [], 0
    for i in range(1, len(ts) + 1):
        if i == len(ts) or ts[i] - ts[i - 1] > gap_ms:
            runs.append((ts[first], ts[i - 1]))
            first = i
    ticks, segments = [], []
    for t0, t1 in runs:
        segments.append((t0, t1, len(ticks) / fps))
        for k in range(int(round((t1 - t0) / 1000 * fps)) + 1):
            t = t0 + k * 1000 / fps
            ticks.append((t, bisect.bisect_right(ts, t) - 1))
    return ticks, segments


def video_time(t, segments):
    """Video seconds of t_pi t, or None when t is not in the video."""
    for t0, t1, v in segments:
        if t0 <= t <= t1:
            return v + (t - t0) / 1000
    return None


def in_video(speech, segments):
    """The spoken lines heard in the video, as copies with v0 and v1 (video seconds). A line cut off by the start or
    the end of a segment is kept, clipped; clipped_start marks one whose first words are not in the video."""
    out = []
    for s in speech:
        for t0, t1, v in segments:
            if s["start"] < t1 and s["end"] > t0:
                a, b = max(s["start"], t0), min(s["end"], t1)
                out.append({**s, "v0": v + (a - t0) / 1000, "v1": v + (b - t0) / 1000,
                            "clipped_start": s["start"] < t0})
                break
    return out


def sync_point(lines):
    """The first line that can be matched to the phone's audio: played aloud and its start in the video."""
    return next((s for s in lines if s["played"] and not s["clipped_start"]), None)


def srt_time(s):
    ms = int(round(s * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def srt_text(lines):
    return "".join(f"{i}\n{srt_time(s['v0'])} --> {srt_time(s['v1'])}\n{s['text']}\nt_pi {s['start']}\n\n"
                   for i, s in enumerate(lines, 1))


# ---------------- drawing ----------------
def tag_corners(lens, rec, size_mm, height_mm):
    """The tag's outline in pixels (top-left, top-right, bottom-right, bottom-left, as robot/tags.py), from a
    detections.jsonl tag record, standing upright. See robot/tags.py for the angles' meanings."""
    d = rec["dist_mm"]
    b, h = np.radians(rec["bearing_deg"]), np.radians(rec["heading_deg"])
    centre = np.array([-d * np.sin(b), lens.height_mm - height_mm, d * np.cos(b)])     # level frame
    ux, uz = -centre[0] / d, -centre[2] / d                                            # tag towards the camera
    nx, nz = np.cos(h) * ux + np.sin(h) * uz, -np.sin(h) * ux + np.cos(h) * uz         # the tag's normal
    across, up = np.array([-nz, 0.0, nx]), np.array([0.0, -1.0, 0.0])
    s = size_mm / 2
    pts = [centre + s * (i * across + j * up) for i, j in ((-1, 1), (1, 1), (1, -1), (-1, -1))]
    return lens.project_level(np.array(pts))


class Annotator:
    """Draws a detections.jsonl record on a frame with the code that made the annotated frames. Loaded on first use:
    runs with annotated frames rarely need it."""

    def __init__(self):
        from robot.lens import Lens
        from robot.tags import load_config
        from robot.vision import Vision
        self.vision = Vision(lens=Lens())
        self.tags, cfg = load_config()
        self.default_size = float(cfg.get("default_size_mm", 0)) or None

    def draw(self, frame, rec):
        from robot.tags import Tag
        from robot.vision import Obj, Result
        res = Result(rec["t_pi"])
        for o in rec.get("objects") or []:
            res.objects.append(Obj(o["class"], o["conf"], o["box"], o["bearing_deg"], o.get("dist_mm"),
                                   o.get("dist_src"), o.get("ground_mm")))
        for t in rec.get("tags") or []:
            info = self.tags.get(t["id"], {})
            size = info.get("size_mm", self.default_size)
            height = t.get("height_mm", info.get("height_mm"))      # record.py's records have no height
            if size is None or height is None:
                continue
            res.tags.append(Tag(t["id"], t["role"], size, tag_corners(self.vision.lens, t, size, height),
                                t["dist_mm"], t["bearing_deg"], t["heading_deg"], tuple(t["pose"]), t["reproj_px"]))
        return self.vision.annotate(frame, res)


def heat_cells(grid):
    """The 8x8 GRID as an 8 x 8 x 3 BGR image: row 0 on top, column 0 on the left."""
    v = np.array(grid, dtype=np.float32).reshape(8, 8)
    level = (255 * (1 - np.clip(v, 0, HEAT_MAX_MM) / HEAT_MAX_MM)).astype(np.uint8)
    img = cv2.applyColorMap(level, cv2.COLORMAP_TURBO)
    img[v == 0] = NO_TARGET_BGR                 # 0 is no target, not touching
    return img


def shade(img, x, y, w, h, alpha=0.55):
    img[y:y + h, x:x + w] = (img[y:y + h, x:x + w] * (1 - alpha)).astype(np.uint8)


def draw_heatmap(img, grid):
    x0, y0 = OUT_W - PANEL_W - 12, OUT_H - PANEL_H - 12
    shade(img, x0, y0, PANEL_W, PANEL_H, 0.7)
    x, y, size = x0 + 8, y0 + 8, 8 * CELL_PX
    if grid is None:
        cv2.putText(img, "no ToF grid", (x + 50, y + size // 2), FONT, 0.5, (200, 200, 200), 1, cv2.LINE_AA)
    else:
        img[y:y + size, x:x + size] = cv2.resize(heat_cells(grid), (size, size), interpolation=cv2.INTER_NEAREST)
        cv2.line(img, (x, y + 7 * CELL_PX), (x + size - 1, y + 7 * CELL_PX), (255, 255, 255), 1)
    bar = np.linspace(255, 0, size).astype(np.uint8)[None, :]
    y += size + 6
    img[y:y + 8, x:x + size] = cv2.resize(cv2.applyColorMap(bar, cv2.COLORMAP_TURBO), (size, 8))
    cv2.putText(img, "0", (x, y + 23), FONT, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(img, f"{HEAT_MAX_MM / 1000:g} m", (x + size - 40, y + 23), FONT, 0.42, (255, 255, 255), 1, cv2.LINE_AA)


def wrap(text, width, scale, thick):
    """Word-wrap text to width pixels."""
    lines, cur = [], ""
    for w in text.split():
        trial = f"{cur} {w}".strip()
        if cur and cv2.getTextSize(trial, FONT, scale, thick)[0][0] > width:
            lines.append(cur)
            cur = w
        else:
            cur = trial
    return lines + [cur] if cur else lines


def ascii_text(s):
    """OpenCV's font has ASCII only; the strategist's lines can hold typographic quotes and dashes."""
    for a, b in (("\u2019", "'"), ("\u2018", "'"), ("\u201c", '"'), ("\u201d", '"'), ("\u2013", "-"), ("\u2014", "-")):
        s = s.replace(a, b)
    return s.encode("ascii", "replace").decode()


def draw_strip(img, text1, text2, width, alpha):
    y = OUT_H - 56
    shade(img, 0, y, width, 56, alpha)
    cv2.putText(img, ascii_text(text1), (12, y + 22), FONT, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(img, ascii_text(text2), (12, y + 46), FONT, 0.55, (130, 230, 255), 1, cv2.LINE_AA)


def draw_caption(img, text, width):
    lines = wrap(ascii_text(text), width - 80, 0.9, 2)
    y = OUT_H - 76 - 36 * (len(lines) - 1)
    for line in lines:
        w = cv2.getTextSize(line, FONT, 0.9, 2)[0][0]
        x = (width - w) // 2
        cv2.putText(img, line, (x, y), FONT, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, line, (x, y), FONT, 0.9, (255, 255, 255), 2, cv2.LINE_AA)
        y += 36


# ---------------- rendering ----------------
def read_picture(run, t, path, detections, annotator):
    """(picture, 640x360 BGR or None if the file cannot be read; True if it is a saved annotated frame)."""
    ann = run / "annotated" / path.name
    if ann.exists():
        img = cv2.imread(str(ann))
        if img is not None:
            return img, True
    img = cv2.imread(str(path))
    if img is None or t not in detections:
        return img, False
    rec = detections[t]
    if not rec.get("objects") and not rec.get("tags"):
        return img, False
    return annotator().draw(img, rec), False


def open_encoder(path, fps):
    return subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{OUT_W}x{OUT_H}",
         "-r", f"{fps:g}", "-i", "-", "-an", "-c:v", "libx264", "-preset", "veryfast", "-crf", "18",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(path)], stdin=subprocess.PIPE)


def default_name(run, a, b):
    return run.name if a is None and b is None else f"{run.name}_{a or 0:g}-{'end' if b is None else f'{b:g}'}"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Render a run folder to a car-eye MP4 and a .srt of the spoken lines.")
    ap.add_argument("run", help="run folder, or a run ID in ~/runs")
    ap.add_argument("--from", dest="t_from", type=float, help="start, t_pi seconds")
    ap.add_argument("--to", dest="t_to", type=float, help="end, t_pi seconds")
    ap.add_argument("--no-heatmap", action="store_true", help="no 8x8 ToF inset")
    ap.add_argument("--no-text", action="store_true", help="no text strip, no captions (the .srt is still written)")
    ap.add_argument("--out", help="output .mp4 (default <run>/renders/); the .srt goes beside it")
    args = ap.parse_args(argv)

    run = resolve_run(args.run)
    if not run.is_dir():
        sys.exit(f"no run folder {args.run}")
    if shutil.which("ffmpeg") is None:
        sys.exit("ffmpeg is not installed")
    if args.t_from is not None and args.t_to is not None and args.t_from >= args.t_to:
        sys.exit("--from must be before --to")
    frames = load_frames(run)
    if not frames:
        sys.exit(f"{run.name} has no saved frames (robotd needs --film, or use record.py)")
    takes = load_takes(run)
    for i, k in enumerate(takes, 1):
        print(f"take {i}: --from {k['t_start'] / 1000:.1f} --to {k['t_end'] / 1000:.1f}"
              f"  ({(k['t_end'] - k['t_start']) / 1000:.1f} s, {k['frames_saved']} frames, {k['why']})")
    lo = -1 if args.t_from is None else args.t_from * 1000
    hi = float("inf") if args.t_to is None else args.t_to * 1000
    frames = [f for f in frames if lo <= f[0] <= hi]
    if not frames:
        sys.exit("no frames between --from and --to (t_pi seconds)")

    ts = [f[0] for f in frames]
    fps = frame_rate(ts)
    ticks, segments = timeline(ts, fps)
    detections = load_detections(run)
    st, tof, grid = load_bridge(run)
    ev_t, ev_text = load_events(run)
    lines = in_video(load_speech(run), segments)
    heatmap = not args.no_heatmap and grid.any_between(ts[0] - GRID_MAX_AGE_MS, ts[-1] + GRID_MAX_AGE_MS)
    if not args.no_heatmap and not heatmap:
        print("no GRID lines in this stretch: no heatmap inset")

    out = Path(args.out).expanduser() if args.out else \
        run / "renders" / f"{default_name(run, args.t_from, args.t_to)}.mp4"
    out.parent.mkdir(parents=True, exist_ok=True)
    srt = out.with_suffix(".srt")
    srt.write_text(srt_text(lines))

    os.nice(10)                                 # the Pi may be running robotd: the heartbeat comes first
    ann = []

    def annotator():
        if not ann:
            ann.append(Annotator())
        return ann[0]

    enc = open_encoder(out, fps)
    shown, base, bad, baked = None, None, 0, False
    strip_w = OUT_W - PANEL_W - 24 if heatmap else OUT_W
    try:
        for t, i in ticks:
            if i != shown:
                shown = i
                pic, saved = read_picture(run, frames[i][0], frames[i][1], detections, annotator)
                if pic is None:
                    bad += 1                    # hold the last good frame
                else:
                    base, baked = cv2.resize(pic, (OUT_W, OUT_H), interpolation=cv2.INTER_CUBIC), saved
            img = np.zeros((OUT_H, OUT_W, 3), np.uint8) if base is None else base.copy()
            if heatmap:
                draw_heatmap(img, grid.nearest(t, GRID_MAX_AGE_MS))
            if not args.no_text:
                v = st.nearest(t, ST_MAX_AGE_MS)
                c = tof.nearest(t, TOF_MAX_AGE_MS)
                j = bisect.bisect_right(ev_t, t) - 1
                event = ev_text[j] if j >= 0 and t - ev_t[j] <= EVENT_HOLD_MS else ""
                draw_strip(img, f"L {v[0] if v else '--'}  R {v[1] if v else '--'} mm/s    "
                                f"ToF c {c if c is not None else '--'} mm    t_pi {t / 1000:.1f}", event, strip_w,
                           STRIP_ALPHA_BAKED if baked else STRIP_ALPHA)
                say = next((s for s in lines if s["start"] <= t < s["end"]), None)
                if say:
                    draw_caption(img, say["text"], strip_w)
            enc.stdin.write(img.tobytes())
        enc.stdin.close()
    except BrokenPipeError:
        pass
    if enc.wait():
        sys.exit(f"ffmpeg failed writing {out}")

    print(f"video: {out}  ({OUT_W}x{OUT_H}, {fps:g} fps, {len(ticks)} video frames from {len(ts)} camera frames, "
          f"{len(ticks) / fps:.1f} s; video 0:00 is t_pi {ts[0] / 1000:.3f} s)")
    for (a0, a1, _), (b0, _, v) in zip(segments, segments[1:]):
        print(f"cut: t_pi {a1 / 1000:.1f} to {b0 / 1000:.1f} s has no frames: left out at video {v:.1f} s")
    if bad:
        print(f"{bad} frames could not be read: the frame before each was held")
    print(f"captions: {srt}  ({len(lines)} spoken lines)")
    sync = sync_point(lines)
    if sync:
        print(f"sync point: t_pi {sync['start']} ms (voice.log's {sync['logged']} is the end of the line), "
              f"video {sync['v0']:.2f} s: \"{sync['text']}\"")
    else:
        print("sync point: none, no spoken line starts in this stretch")


if __name__ == "__main__":
    main()
