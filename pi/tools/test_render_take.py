#!/usr/bin/env python3
"""Tests for pi/tools/render_take.py on a made-up run folder. Run: python3 pi/tools/test_render_take.py"""

import json
import shutil
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import render_take as rt  # noqa: E402
from robot.lens import Lens  # noqa: E402
from robot.tags import TagDetector  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def make_wav(path, ms):
    with wave.open(str(path), "w") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(1000)
        w.writeframes(b"\0\0" * ms)


def make_run(d, robotd=True):
    """Two stretches of frames, 1000 to 3000 and 60000 to 61000 ms at 10 fps, as a robotd or a record.py run."""
    (d / "frames").mkdir(parents=True)
    (d / "voice").mkdir()
    ts = list(range(1000, 3001, 100)) + list(range(60000, 61001, 100))
    dets = []
    for t in ts:
        img = np.full((360, 640, 3), 90, np.uint8)
        cv2.imwrite(str(d / "frames" / f"{t:08d}.jpg"), img)
        dets.append({"schema": "detections/1", "t_pi": t, "frame": f"{t:08d}.jpg" if robotd else f"frames/{t:08d}.jpg",
                     "tof": None, "tags": [], "objects": [{"class": "sports ball", "conf": 0.7, "bearing_deg": 0.0,
                                                           "dist_mm": 900, "dist_src": "tof", "box": [300, 200, 340, 240]}]})
    dets.append({"t_pi": 500, "frame": None, "objects": [], "tags": []})
    (d / "detections.jsonl").write_text("\n".join(map(json.dumps, dets)) + "\n{truncated\n")
    grid = ",".join(["0"] + ["700"] * 63)
    bridge = [f"{t} RX GRID ms={t} {grid}" for t in range(1000, 3001, 200)]
    bridge += [f"{t} RX TOF ms={t} l=1 c=700 r=3" for t in range(1000, 3001, 100)]
    bridge += [f"{t} RX ST ms={t} mode=REMOTE cmd=0 x=0 y=0 h=0 vl=100 vr=120 preset=none dock=0 t0=150"
               for t in range(1000, 3001, 500)]
    (d / "bridge.log").write_text("\n".join(bridge + ["2000 RX GRID ms=1 1,2,3", "garbled"]) + "\n")
    make_wav(d / "voice" / "00001000_speak.wav", 1200)
    (d / "voice.log").write_text(
        '100 voice_on card=x\n'
        '900 say event=mode text="Remote mode. Ready." file=00000100_mode.wav synth_ms=5 played=1 wait_ms=0 '
        'since_event_ms=0\n'
        '1500 drop event=speak why=repeat text="Never heard."\n'
        '2400 say event=speak text="Heading home." file=00001000_speak.wav synth_ms=100 played=1 wait_ms=0 '
        'since_event_ms=0\n'
        '60500 say event=speak text=Done. file=00060200_speak.wav synth_ms=100 played=1 wait_ms=0 since_event_ms=0\n')
    (d / "controller.log").write_text(
        "1100 go_home event=start tag=10 target=home\n1200 go_home event=tick action=vel vl=1 vr=1\n"
        "1300 go_home event=evt cmd=TURN_7 seq=1 kind=DONE deg=6\n1400 go_home event=turn pose=0,0,0 pivot=+14 why=lane\n"
        "1500 go_home event=evt seq=2 kind=TIER0 deg=-1\n")
    return ts


def probe(path):
    r = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v", "-show_entries",
                        "stream=codec_name,width,height,r_frame_rate,nb_frames", "-of", "json", str(path)],
                       capture_output=True, text=True, check=True)
    return json.loads(r.stdout)["streams"][0]


def main():
    tmp = Path(tempfile.mkdtemp())
    run = tmp / "20260101-090000-demo"
    ts = make_run(run)

    speech = rt.load_speech(run)
    check("say lines only, dropped phrases left out", len(speech) == 3, str([s["text"] for s in speech]))
    line = speech[1]
    check("a line starts at its logged t_pi minus the wav", line["start"] == 1200 and line["end"] == 2400, str(line))
    check("without a wav: the file time plus synth_ms", speech[2]["start"] == 60300, str(speech[2]))

    check("frame names of both tools match by t_pi", 1000 in rt.load_detections(run))
    rec = tmp / "rec"
    make_run(rec, robotd=False)
    check("record.py's frames/ prefix too", 1000 in rt.load_detections(rec))

    st, tof, grid = rt.load_bridge(run)
    check("bad GRID lines are skipped", len(grid.t) == 11 and len(grid.v[0]) == 64, str(len(grid.t)))
    check("nearest takes the closer of two", tof.nearest(1049, 500) == 700 and st.nearest(1400, 500) == (100, 120))
    check("older than the limit is nothing", tof.nearest(9000, 500) is None)

    cells = rt.heat_cells([0] + [100] * 31 + [1500] * 31 + [4000])
    check("0 is no target, not near", tuple(int(v) for v in cells[0, 0]) == rt.NO_TARGET_BGR)
    check("near is red, far is blue", cells[1, 0][2] > cells[1, 0][0] and cells[6, 0][0] > cells[6, 0][2])
    check("past the range is the far colour", (cells[7, 7] == cells[6, 0]).all())
    left = rt.heat_cells([100 if i % 8 == 0 else 1500 for i in range(64)])
    check("column 0 is drawn on the left", left[3, 0][2] > left[3, 0][0] and left[3, 7][0] > left[3, 7][2])

    check("frame rate leaves out the pause", rt.frame_rate(ts) == 10.0, str(rt.frame_rate(ts)))
    uneven = [0, 100, 300, 400, 600, 700, 900, 1000]
    ticks, _ = rt.timeline(uneven, rt.frame_rate(uneven))
    check("uneven frames keep real time", abs(len(ticks) / rt.frame_rate(uneven) - 1.0) < 0.2, str(len(ticks)))
    check("a tick never shows a frame from its future", all(uneven[i] <= t for t, i in ticks))
    ticks, segs = rt.timeline(ts, 10.0)
    check("the pause is cut", len(segs) == 2 and len(ticks) == 32, f"{len(ticks)} {segs}")
    check("video time after a cut", abs(rt.video_time(60500, segs) - 2.6) < 1e-6, str(rt.video_time(60500, segs)))
    check("a time in the cut is not in the video", rt.video_time(30000, segs) is None)

    lines = rt.in_video(speech, segs)
    check("a line before the first frame is left out", [s["text"] for s in lines] == ["Heading home.", "Done."])
    sync = rt.sync_point(lines)
    check("the sync point is the first line's start", sync["start"] == 1200 and abs(sync["v0"] - 0.2) < 1e-6)
    cut = rt.in_video(speech, [(1500, 3000, 0.0)])
    check("a line with its start cut off is no sync point", cut[0]["clipped_start"] and rt.sync_point(cut) is None)
    played = [{**lines[0], "played": False}, lines[1]]
    check("a line never played is no sync point", rt.sync_point(played)["text"] == "Done.")
    srt = rt.srt_text(lines)
    check("srt cues in video time, with t_pi", "00:00:00,200 --> 00:00:01,400\nHeading home.\nt_pi 1200\n" in srt, srt[:60])
    check("srt hours and minutes", rt.srt_time(3723.5) == "01:02:03,500")

    t, e = rt.load_events(run)
    check("the strip's events", e == ["go_home start target home", "go_home turn pivot +14 why lane",
                                      "go_home TIER0"], str(e))

    lens = Lens()
    size, height = 162.6, 280.0
    for bearing, heading, dist in ((10.0, -20.0, 1200.0), (-25.0, 15.0, 700.0), (0.0, 0.0, 2000.0)):
        want = rt.tag_corners(lens, {"dist_mm": dist, "bearing_deg": bearing, "heading_deg": heading}, size, height)
        t = TagDetector(lens).solve(want, 10, "test_home", size)
        got = {"dist_mm": t.distance_mm, "bearing_deg": t.bearing_deg, "heading_deg": t.heading_deg}
        err = abs(t.distance_mm - dist) + abs(t.bearing_deg - bearing) + abs(t.heading_deg - heading)
        check(f"tag outline solves back to its numbers (brg {bearing:+.0f})", err < 1.0, str(got))

    out = tmp / "o" / "take.mp4"
    rt.main([str(run), "--out", str(out)])
    s = probe(out)
    check("mp4 size and codec", (s["codec_name"], s["width"], s["height"]) == ("h264", 1280, 720), str(s))
    check("mp4 frames and rate", s["r_frame_rate"] == "10/1" and int(s["nb_frames"]) == 32, str(s))
    check("srt beside it", out.with_suffix(".srt").read_text().startswith("1\n00:00:00,200"))
    frame = subprocess.run(["ffmpeg", "-loglevel", "error", "-i", str(out), "-frames:v", "1", "-f", "rawvideo",
                            "-pix_fmt", "bgr24", "-"], capture_output=True, check=True).stdout
    frame = np.frombuffer(frame, np.uint8).reshape(720, 1280, 3)
    check("the box from detections.jsonl is drawn", int(frame[400:480, 590:690, 1].max()) > 200)

    rt.main([str(run), "--no-heatmap", "--no-text", "--from", "1.5", "--to", "2.5"])
    plain = run / "renders" / f"{run.name}_1.5-2.5.mp4"
    check("--from / --to cut by t_pi seconds, default path", int(probe(plain)["nb_frames"]) == 11)

    empty = tmp / "empty"
    empty.mkdir()
    for argv, label in (([str(empty)], "no frames"), ([str(run), "--from", "5", "--to", "6"], "nothing in the window"),
                        ([str(run), "--from", "6", "--to", "5"], "--from after --to")):
        try:
            rt.main(argv)
            check(f"{label} is refused", False)
        except SystemExit as e:
            check(f"{label} is refused", bool(e.code), str(e.code))

    shutil.rmtree(tmp)
    print("PASS" if not failures else f"FAIL: {failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
