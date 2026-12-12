#!/usr/bin/env python3
"""Tests for pi/tools/ball_check.py on made-up detections.jsonl records, and its range ladder (the judge, the guided
capture on a fake camera and detector, and the Gemini step on a fake adapter: no camera, no YOLO, no network).
Run: python3 pi/tools/test_ball_check.py"""

import contextlib
import io
import json
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ball_check  # noqa: E402

CRIT = {"settle_s": 1.5, "bearing_max_deg": 10, "detect_min": 0.5, "dist_tol_frac": 0.2}
failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""))
    if not ok:
        failures.append(label)


def rows(seen):
    """30 s at 10 Hz; seen(k, t_s) -> [objects] for window k."""
    out = []
    for i in range(301):
        t = i / 10
        out.append({"t_pi": 5000 + i * 100, "objects": seen(min(3, int(t // 7.5)), t)})
    return out


def ball(dist, bearing=0.0, conf=0.5, cls="sports ball"):
    return {"class": cls, "conf": conf, "bearing_deg": bearing, "dist_mm": dist}


def main():
    want = [1035, 1535, 1035, 1535]
    r = ball_check.judge(rows(lambda k, t: [ball(want[k])]), CRIT)
    check("every window seen at the right distance: 4 PASS", len(r) == 4 and all(x[-1] for x in r), str(r))
    r = ball_check.judge(rows(lambda k, t: [ball(want[k])] if k != 3 or int(t * 10) % 3 == 0 else []), CRIT)
    check("the white ball at 1.5 m on a third of the frames: that window FAILs, the rest PASS",
          [x[-1] for x in r] == [True, True, True, False], str([x[3] for x in r]))
    r = ball_check.judge(rows(lambda k, t: [ball(want[k] * 1.3)]), CRIT)
    check("distance 30% long: FAIL", not any(x[-1] for x in r))
    r = ball_check.judge(rows(lambda k, t: [ball(want[k], bearing=25), ball(want[k], cls="orange")]), CRIT)
    check("off to the side or another class: not the ball on the mark", not any(x[-1] for x in r) and
          all(x[3] == 0 for x in r))
    check("no frames: nothing judged", ball_check.judge([], CRIT) == [])
    test_ladder()
    print("\nALL TESTS PASSED" if not failures else f"\nFAILED: {failures}")
    return 1 if failures else 0


LCRIT = yaml.safe_load(ball_check.CRITERIA.read_text())["ball_ladder"]


def ball_box(lens, ahead, left, err=0.0, half=8):
    """The YOLO box round a ball whose middle is on the mark (ahead / left of the front tyres), its range off by err."""
    f, l = ahead + ball_check.lens_behind_front_mm(), left
    u, v = lens.project_level([[-l * (1 + err), lens.height_mm, f * (1 + err)]])[0]
    return [u - half, v - 2 * half, u + half, v]


def ladder_rows(lens, seen):
    """60 frames per mark; seen(key, i) -> (err, cls) or None (not seen on frame i)."""
    out = []
    for key, _, ahead, left in ball_check.LADDER:
        for i in range(60):
            s = seen(key, i)
            objs = []
            if s is not None:
                box = ball_box(lens, ahead, left, s[0])
                objs.append({"class": s[1], "conf": 0.6, "box": box,
                             "bearing_deg": lens.bearing_deg((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)})
            out.append({"mark": key, "objects": objs})
    return out


class FakeCamera:
    def __init__(self):
        self.n = 0

    def get(self):
        self.n += 1
        return np.full((360, 640, 3), 128, np.uint8), self.n


def test_ladder():
    lens = ball_check.ladder_lens("B")
    res = ball_check.judge_ladder(ladder_rows(lens, lambda k, i: (0.0, "sports ball")), LCRIT, lens)
    check("ladder, every mark seen on its range: 7 PASS, errors under 1%", len(res) == 7 and all(r["ok"] for r in res)
          and all(abs(r["err_frac"]) < 0.01 for r in res), str([(r["mark"], r["err_frac"]) for r in res]))
    by = {r["mark"]: r for r in res}
    check("edge marks: bearing about +-39 deg, range 1528 mm", abs(by["l1500"]["want_bearing_deg"] - 39.2) < 0.2
          and abs(by["r1500"]["want_bearing_deg"] + 39.2) < 0.2 and by["l1500"]["want_mm"] == 1528, str(by["l1500"]))
    check("3.0 m: range given here, flagged as beyond live vision's MAX_GROUND_MM; 2.0 m not",
          by["d3000"]["live_range"] is False and by["d2000"]["live_range"] is True)
    res = {r["mark"]: r for r in ball_check.judge_ladder(ladder_rows(lens, lambda k, i: (0.2, "sports ball")), LCRIT,
                                                          lens)}
    check("20% long: FAIL at 1.5 m (near tolerance 15%), PASS at 3.0 m (far 30%)",
          not res["d1500"]["ok"] and res["d3000"]["ok"], f"{res['d1500']['err_frac']} {res['d3000']['err_frac']}")
    res = {r["mark"]: r for r in ball_check.judge_ladder(
        ladder_rows(lens, lambda k, i: (0.0, "sports ball") if i % 5 < 2 else None), LCRIT, lens)}
    check("ball on 40% of frames: FAIL at 2.0 m (needs 60%), PASS at 2.5 m (needs 30%)",
          not res["d2000"]["ok"] and res["d2500"]["ok"] and res["d2000"]["share"] == 0.4)
    rows = ladder_rows(lens, lambda k, i: (0.0, "sports ball") if k == "d1500" else None)
    for r in rows:                                          # the 1.5 m ball reported on the left edge mark instead
        if r["mark"] == "l1500":
            box = ball_box(lens, 1500, 0)
            r["objects"] = [{"class": "sports ball", "conf": 0.6, "box": box, "bearing_deg": 0.0}]
    res = {r["mark"]: r for r in ball_check.judge_ladder(rows, LCRIT, lens)}
    check("a ball at the wrong bearing is not the ball on the edge mark", res["l1500"]["hits"] == 0)
    check("a box touching the image's bottom edge gives no range", ball_check.floor_range(lens, [300, 300, 340, 359])
          is None and ball_check.floor_range(lens, [300, 300, 340, 300]) is not None)

    # The guided capture: a fake camera, a detector that puts the ball on whichever mark the last SETUP named.
    state = {"key": None}
    keys = iter([k for k, *_ in ball_check.LADDER])

    def ask(_):
        state["key"] = next(keys)
        return ""

    def detector(frame):
        mark = [m for m in ball_check.LADDER if m[0] == state["key"]][0]
        return [("sports ball", 0.7, tuple(ball_box(lens, mark[2], mark[3]))), ("person", 0.5, (0, 0, 20, 100))]

    crit = dict(LCRIT, capture_s=0.6, fps=20)
    with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()) as out:
        d = ball_check.capture_ladder("hardwood", "B", crit, source=FakeCamera(), detector=detector, ask=ask,
                                      runs_dir=tmp)
        lad = json.loads((d / "ladder.json").read_text())
        saved = sorted(p.name for p in (d / "ladder").iterdir())
        meta = json.loads((d / "meta.json").read_text())
        res2, good = ball_check.ladder_judge(d, LCRIT)

        # Gemini step on a fake adapter: an interactions-shaped reply boxing the ball where YOLO had it.
        class Fake:
            synthetic, identity, calls = True, "fake", 0

            def generate(self, image, prompt, cfg):
                Fake.calls += 1
                assert image.startswith(b"\xff\xd8") and "ball" in prompt
                key = [k for k, *_ in ball_check.LADDER][(Fake.calls - 1) % 7]
                mark = [m for m in ball_check.LADDER if m[0] == key][0]
                x1, y1, x2, y2 = ball_box(lens, mark[2], mark[3], 0.05)
                sx, sy = 1000 / (lens.size[0] - 1), 1000 / (lens.size[1] - 1)
                ans = {"found": True, "point": [(y1 + y2) / 2 * sy, (x1 + x2) / 2 * sx],
                       "box_2d": [y1 * sy, x1 * sx, y2 * sy, x2 * sx]}
                return {"status": "completed", "outputs": [{"type": "text", "text": json.dumps(ans)}]}
        dry = ball_check.ladder_gemini(d, LCRIT, adapter=Fake(), dry_run=True)
        g = ball_check.ladder_gemini(d, LCRIT, adapter=Fake(), sleep=lambda s: None)
        calls_first = Fake.calls
        g2 = ball_check.ladder_gemini(d, LCRIT, adapter=Fake(), sleep=lambda s: None)
        cached = sorted(p.name for p in (d / "gemini").iterdir())
    text = out.getvalue()
    check("capture: setup card, 7 SETUP lines, 7 marks PASS, one saved frame per mark, set B camera 90 mm in meta",
          "SETUP CARD" in text and text.count("SETUP ") >= 8 and len(lad["marks"]) == 7
          and all(r["ok"] for r in lad["marks"]) and saved == sorted(k + ".jpg" for k, *_ in ball_check.LADDER)
          and meta["camera_height_mm"] == 90.0, text[-600:])
    check("ladder-judge gives the capture's result again", good and [r["dist_mm"] for r in res2]
          == [r["dist_mm"] for r in lad["marks"]])
    check("gemini --dry-run sends nothing", dry is None and calls_first == 7)
    check("gemini: 7 replies cached, ranges about 5% long, AGREE with YOLO; a second run asks nothing",
          len(g) == 7 and all(o["agree"] and 0.03 < o["gemini_err_frac"] < 0.07 for o in g) and Fake.calls == 7
          and len(cached) == 7 and [o["gemini_mm"] for o in g2] == [o["gemini_mm"] for o in g],
          str([(o["mark"], o["gemini_err_frac"]) for o in g]))
    bad = {"status": "completed", "outputs": [{"type": "text", "text": '{"found": true, "box_2d": [1, 2, 3]}'}]}
    try:
        ball_check.parse_ball(bad)
        check("a malformed box is refused", False)
    except ValueError:
        check("a malformed box is refused", True)
    check("found false parses", ball_check.parse_ball(
        {"status": "completed", "outputs": [{"type": "text", "text": '```json\n{"found": false}\n```'}]})
        == {"found": False})


if __name__ == "__main__":
    sys.exit(main())
