#!/usr/bin/env python3
"""Ball check for "find the ball" (docs/find_ball_test_sheet.md part B): does YOLO (the model in
pi/config/vision.yaml) see each ball as sports ball at 1.0 and 1.5 m straight ahead?

The recording: pi/tools/vpython pi/tools/record.py --seconds 30 --vision --tag ballcheck, the car still, and the
balls moved at 0, 7.5, 15 and 22.5 s (a phone timer):

  window   0 to 7.5 s     yellow ball, middle 1000 mm ahead of the front tyres
           7.5 to 15 s    yellow ball, 1500 mm
           15 to 22.5 s   white pickleball, 1000 mm
           22.5 to 30 s   white pickleball, 1500 mm

Per window, after settle_s (the ball being placed): the share of frames with a sports ball within bearing_max_deg of
straight ahead, its median confidence and its median ground-plane distance (lens to the ball's middle; the mark is
from the front tyres, 35 mm ahead of the lens). PASS when the share is at least detect_min and the distance within
dist_tol_frac of the mark (pi/config/exit_criteria.yaml block ball_check).

Run: python3 pi/tools/ball_check.py <run folder or run ID>      (no YOLO needed: it reads detections.jsonl)

Range ladder (2026-11-15; from 2026-11-17 steps 1 and 2 of docs/stage7_nav_test_sheet.md), the car still, robotd down (the camera is
this tool's), one ball moved between marks measured from the front tyres' midpoint: straight ahead at 1.0, 1.5, 2.0,
2.5 and 3.0 m, then 1.5 m out at the left and the right image edges (LADDER). Guided: it prints the setup card, a
SETUP line per mark, waits for Enter, records ball_ladder.capture_s of frames with YOLO, and saves one frame per mark
(ladder/<mark>.jpg) for the Gemini step. Per mark: the share of frames with a sports ball within bearing_tol_deg of the
mark's bearing, the median range and its error. The range is the ground plane under the YOLO box's bottom edge at
the camera height of --wheels (vision.py's own estimate, but not cut off at lens.py MAX_GROUND_MM: live vision gives
no range beyond that, and the table says so). Thresholds: pi/config/exit_criteria.yaml block ball_ladder.

  pi/tools/vpython pi/tools/ball_check.py ladder --surface hardwood [--wheels B]    # capture and judge (YOLO)
  python3 pi/tools/ball_check.py ladder-judge <run>                                 # judge again, offline
  python3 pi/tools/ball_check.py ladder-gemini <run> [--dry-run]                    # optional, offline: Gemini

ladder-gemini asks Gemini Robotics-ER 2 (pi/config/labeling.yaml's model and endpoint, the same client and key file
as label_session.py; the key is never printed) to point at the ball in each saved frame and box it, and takes its
range from the box's bottom edge the same way, so the two ranges differ only by where each puts the ball. Replies are
cached in <run>/gemini/ (success only): a second run costs nothing. --dry-run: no key, no network.
"""

import argparse
import json
import math
import statistics
import subprocess
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

CRITERIA = Path(__file__).resolve().parents[1] / "config" / "exit_criteria.yaml"


def lens_behind_front_mm():
    """The lens behind the front tyres: 35 on set B, 42 on set C (robot/wheels.py; the ladder sets --wheels active)."""
    from robot import wheels
    return wheels.camera_to_front_mm()
MARKS = [("yellow ball", 1000), ("yellow ball", 1500), ("white pickleball", 1000), ("white pickleball", 1500)]


def judge(rows, crit, marks=MARKS):
    """[(label, mark_mm, frames, with_ball, conf, dist_mm, ok)] for the windows of a recording's detections."""
    if not rows:
        return []
    t0 = rows[0]["t_pi"]
    span = (rows[-1]["t_pi"] - t0) / len(marks)
    out = []
    for k, (label, mark) in enumerate(marks):
        a, b = t0 + k * span + crit["settle_s"] * 1000, t0 + (k + 1) * span
        win = [r for r in rows if a <= r["t_pi"] < b]
        hits = []
        for r in win:
            balls = [o for o in r["objects"] if o["class"] == "sports ball"
                     and abs(o["bearing_deg"]) <= crit["bearing_max_deg"]]
            if balls:
                hits.append(max(balls, key=lambda o: o["conf"]))
        dists = [o["dist_mm"] for o in hits if o.get("dist_mm")]
        conf = statistics.median(o["conf"] for o in hits) if hits else None
        dist = statistics.median(dists) if dists else None
        want = mark + lens_behind_front_mm()
        ok = bool(win) and len(hits) >= crit["detect_min"] * len(win) and dist is not None and \
            abs(dist / want - 1) <= crit["dist_tol_frac"]
        out.append((label, mark, len(win), len(hits), conf, dist, ok))
    return out


# ---------------- range ladder ----------------
# (key, what the sheet says, mm ahead of the front tyres' midpoint, mm to the left of the centre line)
# The edge marks: 1.5 m from the front tyres' midpoint at 40 deg (1150 ahead, 965 to the side), 39 deg from the lens,
# the ball's middle about 60 px in from the image's edge (lens calibration, set B).
LADDER = [("d1000", "1.0 m straight ahead", 1000, 0), ("d1500", "1.5 m straight ahead", 1500, 0),
          ("d2000", "2.0 m straight ahead", 2000, 0), ("d2500", "2.5 m straight ahead", 2500, 0),
          ("d3000", "3.0 m straight ahead", 3000, 0),
          ("l1500", "1.5 m at the left image edge", 1150, 965), ("r1500", "1.5 m at the right image edge", 1150, -965)]

CARD = """\
SETUP CARD: ball range ladder (docs/stage7_nav_test_sheet.md steps 1 and 2)
  Room: {surface}. Clear 3.5 m ahead and 1.2 m each side; nothing else round or ball-like in view.
  Car: still, power on, robotd DOWN (this tool owns the camera), wheel set {wheels} (camera {cam:.0f} mm up).
  Prop: one light-coloured ball (the yellow ball). Tape marks measured from the front tyres' midpoint:

              L 1.15 m ahead, 0.965 m left        3.0 m   2.5 m   2.0 m   1.5 m   1.0 m
                    x                               x       x       x       x       x
     [car]> ------------------------------------------------------------------------- centre line
                    x
              R 1.15 m ahead, 0.965 m right

  Per mark: put the ball's middle on the tape, step out of view (feet too), Enter. {cap} s each, about 4 min.
"""


def mark_expect(ahead_mm, left_mm):
    """(range, bearing) the lens should see for a ball whose middle is on this mark: the lens is
    lens_behind_front_mm() behind the front tyres, on the centre line."""
    f = ahead_mm + lens_behind_front_mm()
    return math.hypot(f, left_mm), math.degrees(math.atan2(left_mm, f))


def floor_range(lens, box):
    """Ground-plane range (mm) under the bottom middle of a box, not cut off at MAX_GROUND_MM; None when the bottom
    is at the image's edge (vision.py EDGE_PX) or at or above the horizon."""
    from robot.vision import EDGE_PX
    x1, _, x2, y2 = box
    if y2 >= lens.size[1] - EDGE_PX:
        return None
    xl, yl, zl = lens.ray_level((x1 + x2) / 2, y2)
    if yl <= 1e-6:
        return None
    k = lens.height_mm / yl
    return math.hypot(zl * k, xl * k)


def ladder_lens(wheel_set):
    from robot import wheels
    from robot.lens import Lens
    return Lens(height_mm=wheels.camera_height_mm(wheel_set))


def judge_ladder(rows, crit, lens):
    """One dict per LADDER mark with frames: rows are detections/1 records with a "mark" key."""
    from robot.lens import MAX_GROUND_MM
    out = []
    for key, desc, ahead, left in LADDER:
        win = [r for r in rows if r.get("mark") == key]
        if not win:
            continue
        want, brg = mark_expect(ahead, left)
        hits = []
        for r in win:
            balls = [o for o in r["objects"] if o["class"] == "sports ball"
                     and abs(o["bearing_deg"] - brg) <= crit["bearing_tol_deg"]]
            if balls:
                hits.append(max(balls, key=lambda o: o["conf"]))
        ranges = [d for d in (floor_range(lens, o["box"]) for o in hits) if d is not None]
        dist = statistics.median(ranges) if ranges else None
        far = want > crit["near_max_mm"]
        need = crit["detect_min_far" if far else "detect_min"]
        tol = crit["dist_tol_frac_far" if far else "dist_tol_frac"]
        share = len(hits) / len(win)
        err = None if dist is None else dist - want
        ok = share >= need and err is not None and abs(err) <= tol * want
        out.append({"mark": key, "desc": desc, "frames": len(win), "hits": len(hits), "share": round(share, 3),
                    "need": need, "conf": round(statistics.median(o["conf"] for o in hits), 3) if hits else None,
                    "bearing_deg": round(statistics.median(o["bearing_deg"] for o in hits), 1) if hits else None,
                    "want_bearing_deg": round(brg, 1), "want_mm": round(want), "dist_mm": None if dist is None
                    else round(dist), "err_mm": None if err is None else round(err),
                    "err_frac": None if err is None else round(err / want, 3), "tol_frac": tol,
                    "live_range": dist is not None and dist <= MAX_GROUND_MM, "ok": ok})
    return out


def print_ladder(res, head):
    print(head)
    print(f"  {'':4s} {'mark':30s} {'YOLO':>9s} {'conf':>5s} {'range':>6s} {'want':>6s} {'error':>12s}")
    for r in res:
        rng = "-" if r["dist_mm"] is None else str(r["dist_mm"])
        err = "-" if r["err_mm"] is None else f"{r['err_mm']:+d} {100 * r['err_frac']:+.1f}%"
        note = "" if r["live_range"] or r["dist_mm"] is None else "  (live vision: no range past MAX_GROUND_MM)"
        print(f"  {'PASS' if r['ok'] else 'FAIL'} {r['desc']:30s} {r['hits']:3d}/{r['frames']:<3d}{'':1s}"
              f" {r['conf'] if r['conf'] is not None else '-':>5} {rng:>6s} {r['want_mm']:6d} {err:>12s}"
              f"  (need {r['need']:.0%}, {r['tol_frac']:.0%}){note}")
    good = bool(res) and len(res) == len(LADDER) and all(r["ok"] for r in res)
    if res and len(res) < len(LADDER):
        print(f"  {len(LADDER) - len(res)} mark(s) not recorded")
    print(f"RESULT: {'PASS' if good else 'FAIL'}")
    return good


def robotd_running():
    r = subprocess.run(["pgrep", "-f", r"robotd\.py"], capture_output=True, text=True)
    return bool(r.stdout.split())


def capture_ladder(surface, wheel_set, crit, source=None, detector=None, ask=input, runs_dir=None, clock=None):
    """The guided capture. source: .get() -> (frame, n) like record.py's CameraSource; detector: YOLO, or any
    callable frame -> [(class, conf, box)]. Returns the run folder."""
    import cv2
    from robot.runs import PiClock, new_run
    from robot.vision import Vision
    lens = ladder_lens(wheel_set)
    cam = lens.height_mm
    print(CARD.format(surface=surface, wheels=wheel_set, cam=cam, cap=crit["capture_s"]))
    if source is None:
        if robotd_running():
            raise SystemExit("ball_check: robotd is running and owns the camera: pi/tools/demo_down.sh first")
        from record import CameraSource
        source = CameraSource()
    if detector is None:
        from robot.vision import Detector
        detector = Detector()
    vision = Vision(lens=lens, detector=detector)
    extra = {"tool": "ball_check ladder", "surface": surface, "wheel_set": wheel_set, "camera_height_mm": cam,
             "yolo": {"model": getattr(detector, "name", "custom")}}
    kw = {"runs_dir": runs_dir} if runs_dir else {}
    run_id, run_dir = new_run(f"ball_ladder_{surface}", extra, frames=True, **kw)
    (run_dir / "ladder").mkdir()
    print(f"run_id={run_id}  folder={run_dir}")
    clock = clock or PiClock()
    rows = []
    det_log = open(run_dir / "detections.jsonl", "w", buffering=1)
    try:
        for k, (key, desc, ahead, left) in enumerate(LADDER):
            side = "" if not left else f", {abs(left)} mm {'left' if left > 0 else 'right'} of the centre line"
            print(f"\nSETUP {k + 1}/{len(LADDER)}: ball's middle {ahead} mm ahead of the front tyres{side} ({desc}).")
            a = ask("  Out of view, then Enter (s skip, q stop): ").strip().lower()
            if a == "q":
                break
            if a == "s":
                continue
            got, last_n = [], None
            t_end = time.monotonic() + crit["capture_s"]
            while time.monotonic() < t_end:
                frame, n = source.get()
                if frame is None or n == last_n:
                    time.sleep(0.01)
                    continue
                last_n = n
                t = clock.ms()
                name = f"frames/{t:08d}.jpg"
                cv2.imwrite(str(run_dir / name), frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
                rec = vision.record(vision.process(frame, t), name, None)
                rec["mark"] = key
                det_log.write(json.dumps(rec) + "\n")
                got.append(rec)
                time.sleep(max(0.0, 1 / crit["fps"] - 0.005))
            if got:
                mid = got[len(got) // 2]["frame"]
                (run_dir / "ladder" / f"{key}.jpg").write_bytes((run_dir / mid).read_bytes())
            rows += got
            r = judge_ladder(got, crit, lens)
            if r:
                r = r[0]
                print(f"  {'PASS' if r['ok'] else 'FAIL'}: ball on {r['hits']}/{r['frames']} frames, range "
                      f"{r['dist_mm'] if r['dist_mm'] is not None else '-'} mm (want {r['want_mm']})")
    finally:
        det_log.close()
        if hasattr(source, "close"):
            source.close()
    res = judge_ladder(rows, crit, lens)
    (run_dir / "ladder.json").write_text(json.dumps({"surface": surface, "wheel_set": wheel_set, "marks": res},
                                                    indent=1) + "\n")
    print_ladder(res, f"\n{run_dir.name}: {surface}, wheel set {wheel_set}")
    return run_dir


def find_run(arg):
    d = Path(arg)
    return d if d.exists() else Path.home() / "runs" / arg


def ladder_judge(run_dir, crit):
    meta = json.loads((run_dir / "meta.json").read_text())
    rows = [json.loads(x) for x in (run_dir / "detections.jsonl").read_text().splitlines() if x.strip()]
    res = judge_ladder(rows, crit, ladder_lens(meta["wheel_set"]))
    good = print_ladder(res, f"{run_dir.name}: {meta.get('surface')}, wheel set {meta['wheel_set']}")
    return res, good


# ---------------- optional: Gemini Robotics-ER 2 on the saved frames ----------------
def gemini_prompt(height_mm):
    return ("This image is from a small robot's camera, about " + f"{height_mm / 10:g}" + " cm above the floor. "
            "The lens is wide-angle. Is there a ball on the floor? If there is, point to the centre of the ball and "
            "give its bounding box. Answer in json: {\"found\": true, \"point\": [y, x], "
            "\"box_2d\": [ymin, xmin, ymax, xmax]} or {\"found\": false}. Coordinates are normalized to 0-1000.")


def parse_ball(raw):
    """{found, point, box_2d} from a Gemini reply; ValueError when it is not that shape."""
    from robot import labeling
    data = json.loads(labeling.response_text(raw))
    if isinstance(data, list) and len(data) == 1:
        data = data[0]
    if not isinstance(data, dict) or not isinstance(data.get("found"), bool):
        raise ValueError("invalid_ball_answer")
    if not data["found"]:
        return {"found": False}

    def nums(v, n):
        return (isinstance(v, list) and len(v) == n
                and all(type(x) in (int, float) and math.isfinite(x) and 0 <= x <= 1000 for x in v))
    if not nums(data.get("box_2d"), 4) or not (data.get("point") is None or nums(data["point"], 2)):
        raise ValueError("invalid_ball_point_or_box")
    return {"found": True, "point": data.get("point"), "box_2d": data["box_2d"]}


def ladder_gemini(run_dir, crit, adapter=None, dry_run=False, sleep=time.sleep):
    from robot import labeling
    from robot.label_vlm import GeminiVLM, VLMError
    meta = json.loads((run_dir / "meta.json").read_text())
    lens = ladder_lens(meta["wheel_set"])
    cfg = labeling.load_config()
    frames = [(key, desc, run_dir / "ladder" / f"{key}.jpg") for key, desc, _, _ in LADDER
              if (run_dir / "ladder" / f"{key}.jpg").exists()]
    cache = run_dir / "gemini"
    todo = [f for f in frames if not (cache / f"{f[0]}.json").exists()]
    est = len(todo) * (cfg["estimated_input_tokens"] * cfg["input_usd_per_million"]
                       + cfg["estimated_output_tokens"] * cfg["output_usd_per_million"]) / 1e6
    print(f"{run_dir.name}: {len(frames)} saved frames, {len(frames) - len(todo)} cached, {len(todo)} to ask "
          f"{cfg['model']} (estimate ${est:.3f}, before retries)")
    if dry_run:
        print("DRY RUN: no key read, nothing sent")
        return None
    adapter = adapter or GeminiVLM(cfg)
    cache.mkdir(exist_ok=True)
    prompt = gemini_prompt(lens.height_mm)
    for key, desc, path in todo:
        for attempt in range(cfg["attempts"]):
            try:
                raw = adapter.generate(path.read_bytes(), prompt, cfg)
                parse_ball(raw)
            except VLMError as e:
                print(f"  {key}: {e.safe_message}")
                if e.fatal:
                    raise SystemExit(f"ball_check: Gemini refused ({e.safe_message}); nothing more sent")
            except ValueError as e:
                print(f"  {key}: reply not usable ({e})")
            else:
                (cache / f"{key}.json").write_text(json.dumps(raw))      # success only
                break
            sleep(cfg["backoff_s"] * (attempt + 1))
    yolo = {r["mark"]: r for r in judge_ladder(
        [json.loads(x) for x in (run_dir / "detections.jsonl").read_text().splitlines() if x.strip()], crit, lens)}
    out = []
    print(f"  {'mark':30s} {'YOLO':>6s} {'Gemini':>7s} {'want':>6s} {'Gemini err':>11s} {'vs YOLO':>8s}")
    for key, desc, _ in frames:
        f = cache / f"{key}.json"
        g = parse_ball(json.loads(f.read_text())) if f.exists() else None
        rng = None
        if g and g["found"]:
            ymin, xmin, ymax, xmax = g["box_2d"]
            sx, sy = (lens.size[0] - 1) / 1000, (lens.size[1] - 1) / 1000
            rng = floor_range(lens, (xmin * sx, ymin * sy, xmax * sx, ymax * sy))
        y = yolo.get(key, {})
        want = y.get("want_mm") or round(mark_expect(*[(a, l) for k, _, a, l in LADDER if k == key][0])[0])
        vs = None if rng is None or not y.get("dist_mm") else (rng - y["dist_mm"]) / y["dist_mm"]
        agree = vs is not None and abs(vs) <= crit["vlm_agree_frac"]
        out.append({"mark": key, "desc": desc, "asked": f.exists(), "found": bool(g and g["found"]),
                    "gemini_mm": None if rng is None else round(rng), "yolo_mm": y.get("dist_mm"), "want_mm": want,
                    "gemini_err_frac": None if rng is None else round((rng - want) / want, 3),
                    "vs_yolo_frac": None if vs is None else round(vs, 3), "agree": agree})
        o = out[-1]
        gerr = "-" if rng is None else f"{100 * o['gemini_err_frac']:+.1f}%"
        vtxt = "-" if vs is None else f"{100 * vs:+.1f}%"
        verdict = "AGREE" if agree else "DIFFER" if vs is not None else ("not found" if g else "not asked")
        print(f"  {desc:30s} {o['yolo_mm'] or '-':>6} {o['gemini_mm'] or '-':>7} {want:6d} {gerr:>11s} {vtxt:>8s} "
              f"{verdict}")
    (run_dir / "gemini.json").write_text(json.dumps({"model": cfg["model"], "marks": out}, indent=1) + "\n")
    return out


def main_ladder(argv):
    ap = argparse.ArgumentParser(prog="ball_check.py", description="ball range ladder")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("ladder", help="guided capture with YOLO, then the judge")
    c.add_argument("--surface", required=True, choices=["hardwood", "tile"])
    from robot import wheels
    c.add_argument("--wheels", default="B", choices=list(wheels.SETS), help="the wheel set on the car (camera height)")
    j = sub.add_parser("ladder-judge", help="judge a ladder run again, offline")
    j.add_argument("run")
    g = sub.add_parser("ladder-gemini", help="optional: Gemini Robotics-ER 2 on the saved frames, offline")
    g.add_argument("run")
    g.add_argument("--dry-run", action="store_true")
    args = ap.parse_args(argv)
    crit = yaml.safe_load(CRITERIA.read_text())["ball_ladder"]
    if args.cmd == "ladder":
        wheels.set_active(args.wheels)
        marks = json.loads((capture_ladder(args.surface, args.wheels, crit) / "ladder.json").read_text())["marks"]
        return 0 if len(marks) == len(LADDER) and all(r["ok"] for r in marks) else 1
    d = find_run(args.run)
    if args.cmd == "ladder-judge":
        return 0 if ladder_judge(d, crit)[1] else 1
    ladder_gemini(d, crit, dry_run=args.dry_run)
    return 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] in ("ladder", "ladder-judge", "ladder-gemini"):
        return main_ladder(argv)
    if len(argv) != 1:
        print(__doc__)
        return 2
    d = Path(argv[0])
    if not d.exists():
        d = Path.home() / "runs" / argv[0]
    crit = yaml.safe_load(CRITERIA.read_text())["ball_check"]
    rows = [json.loads(x) for x in (d / "detections.jsonl").read_text().splitlines() if x.strip()]
    meta = json.loads((d / "meta.json").read_text())
    print(f"{d.name}: {len(rows)} frames, YOLO {meta.get('yolo', {}).get('model', '?')}")
    res = judge(rows, crit)
    for label, mark, n, hit, conf, dist, ok in res:
        print(f"  {'PASS' if ok else 'FAIL'}  {label:17s} {mark} mm: sports ball on {hit}/{n} frames"
              + (f", conf {conf:.2f}, lens to middle {dist:.0f} mm (want {mark + lens_behind_front_mm():g})"
                 if hit else ""))
    good = bool(res) and all(r[-1] for r in res)
    print(f"RESULT: {'PASS' if good else 'FAIL'}")
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
